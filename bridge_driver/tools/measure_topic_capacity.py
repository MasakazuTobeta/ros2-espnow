"""Find Topic frequency limits for fixed data sizes."""
import argparse
import json
import math
import os
from pathlib import Path
import time
import uuid

from topic_capacity import (add_data_arguments, measurement_settings, payload_size, plot_boundary,
                            queue_growth, repeated_boundaries, repeated_size_boundaries,
                            setting_record, validate_data_arguments, verdict)


class QueueSampler:
    def __init__(self, client, disconnect_count=None):
        self.client = client
        self.future = None
        self.next_request = 0
        self.request_time = 0
        self.samples = []
        self.disconnect_count = disconnect_count

    def poll(self):
        from std_srvs.srv import Trigger
        now = time.monotonic()
        if self.future is not None and self.future.done():
            info = json.loads(self.future.result().message)
            if not info['connected']:
                raise RuntimeError('Source bridge disconnected during measurement')
            self.check_disconnects(info)
            self.samples.append(dict(t=now, depth=info['tx_queue_depth']))
            self.future = None
        if self.future is not None and now - self.request_time > 2:
            raise TimeoutError('Queue sampler did not receive a ROS response')
        if self.future is None and now >= self.next_request:
            self.future = self.client.call_async(Trigger.Request())
            self.next_request = now + 0.1
            self.request_time = now

    def check_disconnects(self, info):
        count = info.get('disconnect_count', 0)
        if self.disconnect_count is None:
            self.disconnect_count = count
        if count != self.disconnect_count:
            raise RuntimeError('Bridge reconnected during measurement; discard this run')


class Experiment:
    def __init__(self, runtime, prefix, args):
        from std_msgs.msg import String
        from std_srvs.srv import Trigger
        from measure_latency import wait_ready
        self.node = runtime.node
        self.args = args
        self.received = 0
        self.publisher = self.node.create_publisher(String, prefix + '/a/state', 1000)
        self.subscription = self.node.create_subscription(String, prefix + '/b/state', self.receive, 1000)
        self.client = self.node.create_client(Trigger, prefix + '/a/espnow_driver/get_connection_state')
        wait_ready(self.client.service_is_ready)
        wait_ready(lambda: self.publisher.get_subscription_count() > 0)
        self.trials = []

    def receive(self, _):
        self.received += 1

    def state(self):
        from std_srvs.srv import Trigger
        from measure_latency import await_future
        _, response = await_future(self.client.call_async(Trigger.Request()), 5)
        info = json.loads(response.message)
        if not info['connected']:
            raise RuntimeError('Bridge is not connected')
        return info

    def drain(self):
        deadline = time.monotonic() + 10
        empty = 0
        while time.monotonic() < deadline:
            info = self.state()
            if info['tx_queue_depth'] == 0 and not info['tx_inflight']:
                empty += 1
                if empty >= 2:
                    return info
            else:
                empty = 0
            time.sleep(0.1)
        raise TimeoutError('Transmit queue did not drain')

    def probe(self):
        from std_msgs.msg import String
        for _ in range(10):
            self.publisher.publish(String(data='capacity-probe'))
            time.sleep(0.05)
        deadline = time.monotonic() + 5
        while self.received == 0 and time.monotonic() < deadline:
            time.sleep(0.01)
        if not self.received:
            raise RuntimeError('No bridge delivery during discovery probe')
        self.drain()

    def publish(self, load, frequency, sampler, guard, duration):
        from std_msgs.msg import String
        start = time.monotonic()
        end = start + duration
        sent = total_bytes = 0
        while time.monotonic() < end:
            size = load if self.args.data_bytes is not None else payload_size(sent, load, frequency)
            self.publisher.publish(String(data='x' * size))
            total_bytes += size
            sent += 1
            sampler.poll()
            if sampler.samples and sampler.samples[-1]['depth'] >= guard:
                break
            deadline = min(start + sent / frequency, end)
            time.sleep(max(0, deadline - time.monotonic()))
        return dict(sent=sent, published_bytes=total_bytes, elapsed=time.monotonic() - start)

    def trial(self, load, frequency, duration=None):
        seconds = self.args.duration if duration is None else duration
        before = self.drain()
        received_before = self.received
        sampler = QueueSampler(self.client, before.get('disconnect_count', 0))
        guard = min(100, before['tx_queue_capacity'] // 2)
        published = self.publish(load, frequency, sampler, guard, seconds)
        sampler.poll()
        after = self.drain()
        sampler.check_disconnects(after)
        if after['tx_topic_messages'] - before['tx_topic_messages'] != published['sent']:
            raise RuntimeError('ROS ingress dropped data; queue threshold is not valid')
        actual_load = published['published_bytes'] / published['elapsed']
        self.check_rate(load, frequency, published)
        received = self.received - received_before
        if received != published['sent']:
            raise RuntimeError('End-to-end delivery mismatch; repeat under healthy link conditions')
        result = dict(**setting_record(self.args, load), frequency_hz=frequency, actual_B_sec=actual_load,
                      received=received, samples=sampler.samples,
                      guard=guard, requested_duration=seconds, **published, **queue_growth(sampler.samples))
        result.update(self.serialized_sizes(load, frequency))
        result['verdict'] = verdict(sampler.samples, guard)
        self.trials.append(result)
        (self.args.output / 'trials.json').write_text(json.dumps(self.trials, indent=2))
        print(json.dumps({key: value for key, value in result.items() if key != 'samples'}), flush=True)
        slope = result['slope']
        if duration is None and slope is not None and 0.5 <= slope <= 2:
            return self.trial(load, frequency, self.args.duration * 2)
        return result


    def check_rate(self, setting, frequency, published):
        actual_hz = published['sent'] / published['elapsed']
        if self.args.data_bytes is not None:
            ratio = actual_hz / frequency
        else:
            ratio = published['published_bytes'] / published['elapsed'] / setting
        if abs(ratio - 1) > 0.02:
            raise RuntimeError('Publisher did not maintain the requested offered rate')

    def serialized_sizes(self, setting, frequency):
        from rclpy.serialization import serialize_message
        from std_msgs.msg import String
        size = setting if self.args.data_bytes is not None else setting / frequency
        lengths = [len(serialize_message(String(data='x' * length)))
                   for length in {math.floor(size), math.ceil(size)}]
        return dict(message_cdr_bytes_min=min(lengths), message_cdr_bytes_max=max(lengths))


def measure(args):
    from measure_latency import (Runtime, cleanup_ports, environment, hold_ports,
                                 start_drivers, stop_processes, verify_devices)
    args.output.mkdir(parents=True, exist_ok=False)
    os.environ['ROS_DOMAIN_ID'] = str(args.domain)
    runtime = Runtime('topic_capacity', args.domain, single=True)
    metadata = environment(args)
    metadata['clock'] = 'time.monotonic seconds; shared Linux host'
    metadata['executor'] = 'SingleThreadedExecutor; main thread publishes on absolute deadlines'
    (args.output / 'environment.json').write_text(json.dumps(metadata, indent=2))
    prefix = '/capacity_' + uuid.uuid4().hex[:8]
    processes, streams = [], []
    try:
        start_drivers(args, prefix, processes, streams)
        verify_devices(runtime.node, args, prefix)
        time.sleep(3.5)
        experiment = Experiment(runtime, prefix, args)
        experiment.probe()
        result = dict(boundaries=[], resolution_hz=args.resolution_hz,
                      search_mode='fixed_data_size' if args.data_bytes is not None else 'fixed_byte_rate',
                      duration=args.duration, minimum_growth=1.0,
                      repetitions=args.repetitions, complete=False)
        trial_start = 0
        search = repeated_size_boundaries if args.data_bytes is not None else repeated_boundaries
        searches = search(measurement_settings(args), experiment.trial, args.repetitions,
                          args.resolution_hz, args.max_frequency)
        for point in searches:
            point.update(trial_start=trial_start, trial_end=len(experiment.trials))
            trial_start = len(experiment.trials)
            result['boundaries'].append(point)
            checkpoint(args.output, result)
            print('BOUNDARY ' + json.dumps(point), flush=True)
        result['complete'] = True
        checkpoint(args.output, result)
    finally:
        descriptors = hold_ports(args.ports)
        stop_processes(processes)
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
    run.add_argument('--timeout', type=float, default=5)
    add_data_arguments(run)
    run.add_argument('--duration', type=float, default=8)
    run.add_argument('--resolution-hz', type=float, default=2.5)
    run.add_argument('--repetitions', type=int, default=5, help='Boundary searches per load')
    run.add_argument('--max-frequency', type=float, default=600)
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
    values = [*(args.loads_kbytes_sec or []), args.resolution_hz, args.duration, args.max_frequency]
    if not all(math.isfinite(value) and value > 0 for value in values):
        parser.error('Measurement settings must be finite and positive')
    if args.repetitions < 1:
        parser.error('Use at least one repetition')
    if args.duration < 2:
        parser.error('Use positive loads/resolution and at least two seconds per trial')
    if args.loads_kbytes_sec is not None and args.max_frequency < max(40, max(args.loads_kbytes_sec)):
        parser.error('Maximum frequency cannot carry the requested loads in 1,000-byte messages')


if __name__ == '__main__':
    options = arguments()
    if options.command == 'measure':
        measure(options)
    else:
        combined = {'boundaries': []}
        for path in options.results:
            combined['boundaries'].extend(json.loads(path.read_text())['boundaries'])
        plot_boundary(combined, options.output)
