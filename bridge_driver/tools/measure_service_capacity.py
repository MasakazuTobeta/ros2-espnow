"""Measure request-only and response-only Service capacity with two bridge devices."""
import argparse
import json
import math
import os
from pathlib import Path
import queue
import subprocess
import time
import uuid

from service_capacity import (load_plot_results, marginal_growth, plot_boundary,
                              repeated_searches, trial_verdict)
from topic_capacity import (add_data_arguments, measurement_settings, payload_size, queue_growth,
                            setting_record, validate_data_arguments)


def carrier(mode, size):
    from rcl_interfaces.srv import ListParameters
    request, response = ListParameters.Request(), ListParameters.Response()
    target = request.prefixes if mode == 'request' else response.result.names
    # ROS generated sequence getters return mutable lists.
    if size:
        target.append('x' * size)
    return request, response


class Calls:
    """The publishing thread owns pending state; callbacks only post completions."""
    def __init__(self, client, mode, timeout):
        self.client, self.mode, self.timeout = client, mode, timeout
        self.pending = {}
        self.completed = queue.SimpleQueue()
        self.sent = self.received = self.invalid = self.expired = 0
        self.bytes = 0
        self.latencies = []
        self.started = []

    def send(self, size):
        request, _ = carrier(self.mode, size)
        began = time.monotonic()
        future = self.client.call_async(request)
        index = self.sent
        self.pending[index] = (future, began, size)
        future.add_done_callback(lambda value: self.completed.put((index, time.monotonic(), value)))
        self.sent += 1
        self.bytes += size
        self.started.append(began)

    def poll(self):
        while not self.completed.empty():
            index, end, future = self.completed.get_nowait()
            entry = self.pending.pop(index, None)
            if entry is not None:
                self.finish(entry, end, future)
        now = time.monotonic()
        for index, (future, began, _) in list(self.pending.items()):
            if now - began >= self.timeout:
                self.client.remove_pending_request(future)
                del self.pending[index]
                self.expired += 1

    def finish(self, entry, end, future):
        _, began, size = entry
        if end - began > self.timeout:
            self.expired += 1
            return
        response = future.result()
        expected = ['x' * size] if self.mode == 'response' and size else []
        if response.result.names != expected or response.result.prefixes:
            self.invalid += 1
            return
        self.received += 1
        self.latencies.append((end - began) * 1000)


class Experiment:
    def __init__(self, node, prefix, args):
        from rcl_interfaces.srv import ListParameters
        from std_srvs.srv import Trigger
        from measure_latency import wait_ready
        self.node, self.args = node, args
        self.mode, self.size, self.executions = 'request', 0, 0
        self.disconnect_counts = {}
        self.server = node.create_service(ListParameters, prefix + '/b/payload', self.respond)
        self.client = node.create_client(ListParameters, prefix + '/a/payload')
        self.diagnostics = {side: node.create_client(
            Trigger, prefix + '/' + side + '/espnow_driver/get_connection_state') for side in ('a', 'b')}
        for client in [self.client, *self.diagnostics.values()]:
            wait_ready(client.service_is_ready)
        self.trials = []

    def respond(self, request, response):
        self.executions += 1
        if self.mode == 'response' and self.size:
            response.result.names = ['x' * self.size]
        return response

    def states(self):
        from std_srvs.srv import Trigger
        from measure_latency import await_future
        states = {}
        for side, client in self.diagnostics.items():
            _, reply = await_future(client.call_async(Trigger.Request()), 5)
            states[side] = json.loads(reply.message)
            if not reply.success or not states[side]['connected']:
                raise RuntimeError('Bridge disconnected: ' + side)
            count = states[side]['disconnect_count']
            if count != self.disconnect_counts.setdefault(side, count):
                raise RuntimeError('Bridge reconnected: discard this run (' + side + ')')
        return states

    def drain(self):
        deadline = time.monotonic() + 10
        empty = 0
        while time.monotonic() < deadline:
            states = self.states()
            if all(state['tx_queue_depth'] == 0 and not state['tx_inflight'] for state in states.values()):
                empty += 1
                if empty == 2:
                    return states
            else:
                empty = 0
            time.sleep(0.1)
        raise TimeoutError('USB queues did not drain')

    def issue(self, calls, load, frequency, samplers, guards, duration=None):
        start = time.monotonic()
        end = start + (self.args.duration if duration is None else duration)
        while time.monotonic() < end:
            size = load if self.args.data_bytes is not None else payload_size(calls.sent, load, frequency)
            # Response size is fixed within a trial; integer rounding is recorded.
            size = size if self.mode == 'request' else self.size
            calls.send(size)
            calls.poll()
            for sampler in samplers.values():
                sampler.poll()
            stop = self.guard_reached(samplers, guards) or calls.expired
            deadline = min(start + calls.sent / frequency, end)
            time.sleep(max(0, deadline - time.monotonic()))
            if stop:
                break
        return time.monotonic() - start

    @staticmethod
    def guard_reached(samplers, guards):
        return any(sampler.samples and sampler.samples[-1]['depth'] >= guards[side]
                   for side, sampler in samplers.items())

    def trial(self, mode, load, frequency, duration=None):
        from measure_topic_capacity import QueueSampler
        self.drain()
        time.sleep(self.args.cooldown)
        before = self.states()
        self.mode, self.size, self.executions = mode, self.data_size(load, frequency), 0
        calls = Calls(self.client, mode, self.args.timeout)
        samplers = {side: QueueSampler(client, before[side].get('disconnect_count', 0))
                    for side, client in self.diagnostics.items()}
        guards = {side: min(self.args.queue_guard, state['tx_queue_capacity'] // 2)
                  for side, state in before.items()}
        elapsed = self.issue(calls, load, frequency, samplers, guards, duration)
        active_samples = {side: list(sampler.samples) for side, sampler in samplers.items()}
        while calls.pending:
            calls.poll()
            for sampler in samplers.values():
                sampler.poll()
            time.sleep(0.005)
        self.drain()
        samples = active_samples
        actual_hz = calls.sent / elapsed
        self.check_rate(calls, elapsed, load, frequency)
        result = dict(mode=mode, **setting_record(self.args, load), frequency_hz=frequency, actual_hz=actual_hz,
                      actual_B_sec=calls.bytes / elapsed, elapsed=elapsed,
                      sent=calls.sent, received=calls.received, expired=calls.expired,
                      invalid=calls.invalid, executions=self.executions, guards=guards,
                      samples=samples, growth={side: queue_growth(items) for side, items in samples.items()},
                      latencies_ms=calls.latencies, send_times=calls.started,
                      **self.sizes(mode, load, frequency))
        result.update(trial_verdict(samples, guards, calls.sent, calls.received,
                                    self.executions, calls.invalid))
        return self.record_trial(result, mode, load, frequency, duration)

    def record_trial(self, result, mode, setting, frequency, duration):
        repeat = duration is None and marginal_growth(result)
        result.update(requested_duration=self.args.duration if duration is None else duration,
                      retest_required=repeat)
        self.trials.append(result)
        (self.args.output / 'trials.json').write_text(json.dumps(self.trials, indent=2))
        print(json.dumps({key: value for key, value in result.items()
                          if key not in ('samples', 'latencies_ms', 'send_times')}), flush=True)
        if repeat:
            return self.trial(mode, setting, frequency, self.args.duration * 2)
        return result

    def check_rate(self, calls, elapsed, setting, frequency):
        if abs(calls.sent / elapsed / frequency - 1) > 0.03:
            raise RuntimeError('Call scheduler missed the requested frequency')
        if self.args.loads_kbytes_sec is not None and abs(calls.bytes / elapsed / setting - 1) > 0.03:
            raise RuntimeError('Data rounding or scheduling changed the offered byte rate')

    def direct_control(self, prefix):
        from rcl_interfaces.srv import ListParameters
        from measure_latency import wait_ready
        proxy = self.client
        self.client = self.node.create_client(ListParameters, prefix + '/b/payload')
        try:
            wait_ready(self.client.service_is_ready)
            for mode in ('request', 'response'):
                result = self.trial(mode, 1000 if self.args.data_bytes is not None else self.args.max_frequency * 1000,
                                    self.args.max_frequency)
                result['route'] = 'direct_control'
                if result['verdict'] != 'stable':
                    raise RuntimeError('Direct ROS control could not sustain the maximum test load')
            (self.args.output / 'direct-control.json').write_text(json.dumps(self.trials, indent=2))
            self.trials = []
        finally:
            self.node.destroy_client(self.client)
            self.client = proxy

    def data_size(self, setting, frequency):
        return setting if self.args.data_bytes is not None else round(setting / frequency)

    def sizes(self, mode, load, frequency):
        from rclpy.serialization import serialize_message
        size = self.data_size(load, frequency)
        request, response = carrier(mode, size)
        return dict(application_bytes=size, request_cdr_bytes=len(serialize_message(request)),
                    response_cdr_bytes=len(serialize_message(response)))


def start_drivers(args, prefix, processes, streams):
    from ament_index_python.packages import get_package_prefix
    driver = args.driver or Path(get_package_prefix('bridge_driver')) / 'lib/bridge_driver/driver'
    scope = 'service-capacity-' + uuid.uuid4().hex[:12]
    for index, side in enumerate(('a', 'b')):
        config = args.output / (side + '.yaml')
        config.write_text(json.dumps({'services': [dict(name='payload',
            type='rcl_interfaces/srv/ListParameters', role='client' if index == 0 else 'server')]}))
        stream = (args.output / ('driver-' + side + '.log')).open('w')
        streams.append(stream)
        processes.append(subprocess.Popen([str(driver), '--ros-args', '-r', '__ns:=' + prefix + '/' + side,
            '-p', 'port:=' + args.ports[index], '-p', 'config_file:=' + str(config),
            '-p', 'protocol_namespace:=' + scope, '-p', 'response_timeout_sec:=' + str(args.timeout)],
            stdout=stream, stderr=stream))


def measure(args):
    from measure_latency import (Runtime, cleanup_ports, environment, hold_ports,
                                 stop_processes, verify_devices)
    from spinel_cleanup import capture_radio_stats
    args.output.mkdir(parents=True, exist_ok=False)
    os.environ['ROS_DOMAIN_ID'] = str(args.domain)
    runtime = Runtime('service_capacity', args.domain, single=True)
    metadata = environment(args)
    metadata['clock'] = 'time.monotonic seconds; shared Linux host'
    metadata['executor'] = 'SingleThreadedExecutor; asynchronous calls from main thread'
    (args.output / 'environment.json').write_text(json.dumps(metadata, indent=2))
    prefix = '/capacity_' + uuid.uuid4().hex[:8]
    processes, streams = [], []
    result = dict(boundaries=[], complete=False, resolution_hz=args.resolution_hz,
                  search_mode='fixed_data_size' if args.data_bytes is not None else 'fixed_byte_rate',
                  repetitions=args.repetitions, duration=args.duration, timeout=args.timeout)
    checkpoint(args.output, result)
    try:
        start_drivers(args, prefix, processes, streams)
        verify_devices(runtime.node, args, prefix)
        time.sleep(3.5)
        experiment = Experiment(runtime.node, prefix, args)
        experiment.direct_control(prefix)
        for point in repeated_searches(measurement_settings(args),
                                       experiment.trial, args.repetitions, args.resolution_hz,
                                       args.max_frequency, fixed_size=args.data_bytes is not None):
            result['boundaries'].append(point)
            checkpoint(args.output, result)
            print('BOUNDARY ' + json.dumps(point), flush=True)
        result['complete'] = True
        checkpoint(args.output, result)
    finally:
        descriptors = hold_ports(args.ports)
        stop_processes(processes)
        capture_radio_stats(descriptors, args.ports, args.macs, args.output / 'radio-stats.json')
        cleanup_ports(descriptors, args.output)
        runtime.close()
        for stream in streams:
            stream.close()


def checkpoint(output, result):
    temporary = output / 'capacity.tmp'
    temporary.write_text(json.dumps(result, indent=2))
    temporary.replace(output / 'capacity.json')


def arguments():
    parser = argparse.ArgumentParser(description=__doc__)
    commands = parser.add_subparsers(dest='command', required=True)
    run = commands.add_parser('measure')
    run.add_argument('--ports', nargs=2, required=True)
    run.add_argument('--macs', nargs=2, required=True)
    run.add_argument('--output', type=Path, required=True)
    run.add_argument('--driver', type=Path)
    run.add_argument('--domain', type=int, default=0)
    run.add_argument('--timeout', type=float, default=2.5)
    run.add_argument('--cooldown', type=float, default=2.2)
    run.add_argument('--queue-guard', type=int, default=20,
                     help='Stop load when sampled queue depth reaches this threshold')
    add_data_arguments(run)
    run.add_argument('--duration', type=float, default=6)
    run.add_argument('--resolution-hz', type=float, default=2.5)
    run.add_argument('--repetitions', type=int, default=5)
    run.add_argument('--max-frequency', type=float, default=150)
    plot = commands.add_parser('plot')
    plot.add_argument('results', nargs='+', type=Path)
    plot.add_argument('--output', type=Path, required=True)
    args = parser.parse_args()
    if args.command == 'measure':
        validate_arguments(parser, args)
    return args


def validate_arguments(parser, args):
    from measure_latency import validate_macs
    validate_macs(parser, args.macs)
    if os.path.realpath(args.ports[0]) == os.path.realpath(args.ports[1]):
        parser.error('Select two distinct devices')
    validate_data_arguments(parser, args)
    if args.queue_guard < 5:
        parser.error('Queue guard must be at least five commands')
    validate_timing(parser, args)
    if args.loads_kbytes_sec is not None and args.max_frequency < max(args.loads_kbytes_sec):
        parser.error('Maximum frequency cannot carry loads in 1,000-byte messages')


def validate_timing(parser, args):
    values = [*(args.loads_kbytes_sec or []), args.duration, args.resolution_hz, args.max_frequency, args.timeout]
    if not all(math.isfinite(value) and value > 0 for value in values):
        parser.error('Measurement settings must be finite and positive')
    if args.repetitions < 1 or args.duration < 2 or not math.isfinite(args.cooldown) or args.cooldown < 2:
        parser.error('Use at least one repetition, two-second trials and two-second cooldown')
    if args.max_frequency < 5:
        parser.error('Maximum frequency must be at least 5 Hz')


if __name__ == '__main__':
    options = arguments()
    if options.command == 'measure':
        measure(options)
    else:
        plot_boundary(load_plot_results(options.results), options.output)
