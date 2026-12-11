#!/usr/bin/env python3
"""Compare direct ROS and one-to-many native Topic delivery on one host clock."""
import argparse
import functools
import json
import os
from pathlib import Path
import signal
import subprocess
import sys
import threading
import time
import uuid

from topic_fanout import measurement_status, receiver_selection, summarize_delivery, trial_health


def save(path, value):
    path.write_text(json.dumps(value, indent=2) + '\n')


def arguments():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--ports', nargs='+')
    parser.add_argument('--macs', nargs='+')
    parser.add_argument('--output', type=Path, required=True)
    parser.add_argument('--counts', nargs='+', type=int, default=[1, 2, 3, 4, 5])
    parser.add_argument('--repetitions', type=int, default=3)
    parser.add_argument('--profiles', nargs='+', default=['64:20:160', '1024:5:40'],
                        help='DATA_BYTES:FREQUENCY_HZ:SAMPLES')
    parser.add_argument('--warmup', type=int, default=5)
    parser.add_argument('--domain', type=int, default=0)
    parser.add_argument('--receiver-prefix', help=argparse.SUPPRESS)
    args = parser.parse_args()
    if args.receiver_prefix:
        return args
    validate(parser, args)
    return args


def validate(parser, args):
    if not args.ports or not args.macs or len(args.ports) != len(args.macs):
        parser.error('Specify corresponding source and receiver ports/MACs')
    try:
        macs = [bytes.fromhex(mac.replace(':', '')) for mac in args.macs]
        profiles = [profile(value) for value in args.profiles]
    except ValueError as error:
        parser.error(str(error))
    validate_devices(parser, args, macs)
    validate_counts(parser, args, profiles)


def validate_devices(parser, args, macs):
    ports = [os.path.realpath(port) for port in args.ports]
    if len(set(ports)) != len(ports) or len(set(macs)) != len(macs):
        parser.error('Ports and MACs must be distinct')
    if any(len(mac) != 6 for mac in macs):
        parser.error('MAC addresses must contain six bytes')


def validate_counts(parser, args, profiles):
    if not args.counts or min(args.counts) < 1 or max(args.counts) >= len(args.ports):
        parser.error('Each receiver count must fit the available devices')
    if len(set(args.counts)) != len(args.counts):
        parser.error('Receiver counts must be distinct')
    if args.repetitions < 1 or args.warmup < 0:
        parser.error('Use positive repetitions and nonnegative warmup')
    if len(set(args.profiles)) != len(profiles):
        parser.error('Profiles must be distinct')


def profile(value):
    import math
    size, frequency, samples = value.split(':')
    result = int(size), float(frequency), int(samples)
    if not (32 <= result[0] <= 1400 and math.isfinite(result[1]) and result[1] > 0 and result[2] > 0):
        raise ValueError('Use 32..1400 data bytes, a positive finite frequency and positive samples')
    return result


def receive(args):
    from measure_latency import Runtime
    from std_msgs.msg import String
    runtime = Runtime('fanout_receiver', args.domain, single=True)
    events, subscriptions = [], []
    stopping = threading.Event()
    signal.signal(signal.SIGTERM, lambda *_: stopping.set())
    signal.signal(signal.SIGINT, lambda *_: stopping.set())
    for receiver in args.counts:
        for route, name in [('direct', 'direct'), ('bridge', f'r{receiver}/state')]:
            callback = functools.partial(capture, events, receiver, route)
            subscriptions.append(runtime.node.create_subscription(
                String, args.receiver_prefix + '/' + name, callback, 1000))
    save(args.output / 'receiver-ready.json', True)
    try:
        stopping.wait()
    finally:
        runtime.close()
        save(args.output / 'receiver-events.json', events)


def capture(events, receiver, route, message):
    timestamp = time.monotonic_ns()
    events.append(dict(receiver=receiver, route=route, id=message.data.split('|', 1)[0], ns=timestamp))


class Topology:
    def __init__(self, args, count, repetition):
        from measure_latency import Runtime
        self.args, self.count = args, count
        self.directory = args.output / f'repeat-{repetition + 1}-subs-{count}'
        self.directory.mkdir()
        self.prefix = '/fanout_' + uuid.uuid4().hex[:8]
        self.selected = [0] + [index + 1 for index in receiver_selection(count, repetition, len(args.ports) - 1)]
        self.processes, self.streams, self.clients, self.records, self.trials = [], [], [], [], []
        self.runtime = Runtime('fanout_publisher', args.domain, single=True)
        signal.signal(signal.SIGTERM, interrupt)
        signal.signal(signal.SIGINT, interrupt)

    def start(self):
        from measure_latency import wait_ready
        radio_namespace = 'ros2-espnow-fanout-' + uuid.uuid4().hex[:12]
        self.receiver()
        for local, device in enumerate(self.selected):
            self.driver(local, device, radio_namespace)
        for local, device in enumerate(self.selected):
            self.verify(local, device)
        wait_ready(lambda: (self.directory / 'receiver-ready.json').exists())
        time.sleep(4)

    def receiver(self):
        command = [sys.executable, str(Path(__file__).resolve()), '--receiver-prefix', self.prefix,
                   '--output', str(self.directory), '--domain', str(self.args.domain),
                   '--counts', *map(str, range(1, self.count + 1))]
        self.processes.append(subprocess.Popen(command))

    def driver(self, local, device, radio_namespace):
        from ament_index_python.packages import get_package_prefix
        direction = 'tx' if local == 0 else 'rx'
        config = self.directory / f'driver-{local}.yaml'
        save(config, dict(topics=[dict(name='state', type='std_msgs/msg/String',
                                      directions=[direction], qos=dict(depth=1000))]))
        stream = (self.directory / f'driver-{local}.log').open('w')
        self.streams.append(stream)
        driver = Path(get_package_prefix('bridge_driver')) / 'lib/bridge_driver/driver'
        command = [str(driver), '--ros-args', '-r', f'__ns:={self.prefix}/r{local}',
                   '-p', 'port:=' + self.args.ports[device], '-p', 'config_file:=' + str(config),
                   '-p', 'protocol_namespace:=' + radio_namespace]
        self.processes.append(subprocess.Popen(command, stdout=stream, stderr=stream))

    def verify(self, local, device):
        from measure_latency import await_future, wait_ready
        from std_srvs.srv import Trigger
        client = self.runtime.node.create_client(
            Trigger, f'{self.prefix}/r{local}/espnow_driver/get_connection_state')
        self.clients.append(client)
        wait_ready(client.service_is_ready)
        def connected():
            _, response = await_future(client.call_async(Trigger.Request()), 5)
            info = json.loads(response.message)
            save(self.directory / f'identity-{local}.json', info)
            if not info['connected']:
                return False
            if info['mac'].replace(':', '').lower() != self.args.macs[device].replace(':', '').lower():
                raise RuntimeError('Unexpected device MAC')
            return True
        wait_ready(connected)

    def state(self):
        from measure_latency import await_future
        from std_srvs.srv import Trigger
        return [json.loads(await_future(client.call_async(Trigger.Request()), 5)[1].message)
                for client in self.clients]

    def trial(self, description, route):
        from measure_latency import wait_ready
        from measure_topic_capacity import QueueSampler
        from std_msgs.msg import String
        size, frequency, count = profile(description)
        topic = 'direct' if route == 'direct' else 'r0/state'
        publisher = self.runtime.node.create_publisher(String, self.prefix + '/' + topic, 1000)
        expected = self.count if route == 'direct' else 1
        wait_ready(lambda: publisher.get_subscription_count() == expected)
        before = self.state()
        sampler = QueueSampler(self.clients[0], before[0]['disconnect_count'])
        trial_id = uuid.uuid4().hex[:12]
        start = time.monotonic()
        for index in range(-self.args.warmup, count):
            key = f'{trial_id}-{index}'
            data = (key + '|').ljust(size, 'x')
            timestamp = time.monotonic_ns()
            publisher.publish(String(data=data))
            self.records.append(dict(id=key, ns=timestamp, warmup=index < 0,
                                     route=route, profile=description))
            sampler.poll()
            deadline = start + (index + self.args.warmup + 1) / frequency
            time.sleep(max(0, deadline - time.monotonic()))
        elapsed = time.monotonic() - start
        time.sleep(2)
        after = self.state()
        self.runtime.node.destroy_publisher(publisher)
        result = dict(id=trial_id, route=route, profile=description, data_bytes=size, frequency_hz=frequency,
                      samples=count, elapsed=elapsed, offered_hz=(count + self.args.warmup) / elapsed,
                      before=before, after=after, queues=sampler.samples)
        result['health_issues'] = trial_health(result, self.args.warmup)
        self.trials.append(result)
        save(self.directory / 'trials.json', self.trials)
        save(self.directory / 'publish-events.json', self.records)

    def close(self):
        from measure_latency import cleanup_ports, hold_ports, stop_processes
        descriptors = hold_ports([self.args.ports[index] for index in self.selected])
        stop_processes(self.processes[1:])
        stop_processes(self.processes[:1])
        cleanup_ports(descriptors, self.directory)
        self.runtime.close()
        save(self.directory / 'publish-events.json', self.records)
        for stream in self.streams:
            stream.close()

    def summary(self, repetition):
        events = json.loads((self.directory / 'receiver-events.json').read_text())
        rows = []
        for trial in self.trials:
            records = [record for record in self.records if record['id'].startswith(trial['id'] + '-')]
            row = summarize_delivery(records, events, list(range(1, self.count + 1)))
            row.update(trial, subscribers=self.count, repetition=repetition + 1,
                       devices=[self.args.macs[index] for index in self.selected])
            rows.append(row)
        save(self.directory / 'summary.json', rows)
        return rows


def measure(args):
    from measure_latency import environment
    args.output = args.output.resolve()
    args.output.mkdir(parents=True, exist_ok=False)
    save(args.output / 'status.json', dict(complete=False))
    os.environ['ROS_DOMAIN_ID'] = str(args.domain)
    metadata = environment(args)
    metadata['executor'] = 'Separate publisher/receiver processes; SingleThreadedExecutor, 1 ms spin wait'
    save(args.output / 'environment.json', metadata)
    prepare_devices(args)
    rows = []
    for repetition in range(args.repetitions):
        counts = args.counts if repetition % 2 == 0 else list(reversed(args.counts))
        for count in counts:
            topology = Topology(args, count, repetition)
            try:
                topology.start()
                for description in args.profiles:
                    routes = ['direct', 'bridge'] if repetition % 2 == 0 else ['bridge', 'direct']
                    for route in routes:
                        topology.trial(description, route)
            finally:
                topology.close()
            rows.extend(topology.summary(repetition))
            save(args.output / 'summary.json', rows)
            print(f'COMPLETED repetition={repetition + 1} subscribers={count}', flush=True)
    status = measurement_status(rows)
    save(args.output / 'status.json', dict(complete=True, **status))
    return 2 if any(status.values()) else 0


def prepare_devices(args):
    import tty
    from spinel_cleanup import disable_radio, exchange
    identities = []
    for port, mac in zip(args.ports, args.macs):
        descriptor = os.open(port, os.O_RDWR | os.O_NOCTTY | os.O_NONBLOCK)
        try:
            tty.setraw(descriptor)
            identity = exchange(descriptor, 2, 2000000)
            expected = bytes.fromhex(mac.replace(':', ''))
            if len(identity) != 12 or identity[2:8] != expected:
                raise RuntimeError('Unexpected preflight device identity: ' + port)
            disable_radio(descriptor)
            identities.append(dict(port=port, mac=identity[2:8].hex(':'), identity=identity.hex()))
        finally:
            os.close(descriptor)
    save(args.output / 'preflight-identities.json', identities)


def interrupt(*_):
    raise KeyboardInterrupt


if __name__ == '__main__':
    options = arguments()
    if options.receiver_prefix:
        receive(options)
    else:
        signal.signal(signal.SIGTERM, interrupt)
        sys.exit(measure(options))
