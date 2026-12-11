#!/usr/bin/env python3
"""Measure direct ROS and two-device bridge latency using one host clock."""
import argparse
import json
import math
import os
from pathlib import Path
import signal
import statistics
import subprocess
import sys
import threading
import time
import uuid


def discovery_environment():
    os.environ.pop('ROS_STATIC_PEERS', None)
    if os.environ.get('ROS_DISTRO') == 'humble':
        os.environ['ROS_LOCALHOST_ONLY'] = '1'
        os.environ.pop('ROS_AUTOMATIC_DISCOVERY_RANGE', None)
    else:
        os.environ.pop('ROS_LOCALHOST_ONLY', None)
        os.environ['ROS_AUTOMATIC_DISCOVERY_RANGE'] = 'LOCALHOST'


discovery_environment()
import rclpy
from ament_index_python.packages import get_package_prefix
from example_interfaces.action import Fibonacci
from example_interfaces.srv import AddTwoInts
from rclpy.action import ActionClient, ActionServer, CancelResponse
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor, SingleThreadedExecutor
from std_msgs.msg import String
from std_srvs.srv import Trigger

clock = time.monotonic_ns


def arguments():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--ports', nargs=2, metavar=('SOURCE', 'DESTINATION'))
    parser.add_argument('--macs', nargs=2, help='Expected device MACs, in source/destination order')
    parser.add_argument('--output', type=Path, required=True, help='New evidence directory')
    parser.add_argument('--driver', type=Path, help='Installed C++ driver executable')
    parser.add_argument('--direct-only', action='store_true', help='Check measurement baseline without hardware')
    parser.add_argument('--max-direct-p95-ms', type=float, default=10.0,
                        help='Reject baseline overhead metrics above this p95 limit')
    parser.add_argument('--domain', type=int, default=0)
    selection = parser.add_mutually_exclusive_group()
    selection.add_argument('--topic-only', action='store_true', help='Measure only Topic delivery')
    selection.add_argument('--service-only', action='store_true', help='Measure only Service RTT')
    parser.add_argument('--topic-samples', type=int, default=200)
    parser.add_argument('--service-samples', type=int, default=100)
    parser.add_argument('--service-interval', type=float, default=0.05,
                        help='Idle seconds after each Service trial, outside measured RTT')
    parser.add_argument('--action-samples', type=int, default=30)
    parser.add_argument('--action-interval', type=float, default=0.0,
                        help='Idle seconds after each Action trial, outside measured latency')
    parser.add_argument('--topic-interval', type=float, default=0.1)
    parser.add_argument('--topic-bytes', type=int, default=64, help='String UTF-8 bytes, minimum 32')
    parser.add_argument('--timeout', type=float, default=5)
    parser.add_argument('--warmup', type=int, default=5)
    parser.add_argument('--action-result-retention', type=float, default=1.0,
                        help='Test server result retention seconds; controls Status history size')
    parser.add_argument('--server', help=argparse.SUPPRESS)
    args = parser.parse_args()
    if not args.server and not args.direct_only and (not args.ports or not args.macs):
        parser.error('--ports and --macs are required; only idle dedicated devices may be used')
    validate_arguments(parser, args)
    return args


def validate_arguments(parser, args):
    if min(args.topic_samples, args.service_samples, args.action_samples, args.timeout, args.topic_interval) <= 0:
        parser.error('Sample counts, timeout and interval must be positive')
    if args.topic_bytes < 32 or args.topic_bytes > 1000 or args.warmup < 0:
        parser.error('Use 32..1000 Topic bytes and nonnegative warmup')
    validate_idle_interval(parser, 'Service', args.service_interval)
    validate_idle_interval(parser, 'Action', args.action_interval)
    if min(args.action_result_retention, args.max_direct_p95_ms) <= 0:
        parser.error('Action retention and direct baseline limit must be positive')
    if args.ports and os.path.realpath(args.ports[0]) == os.path.realpath(args.ports[1]):
        parser.error('Source and destination must be different devices')
    if args.macs:
        validate_macs(parser, args.macs)


def validate_idle_interval(parser, name, interval):
    if not math.isfinite(interval) or interval < 0:
        parser.error(f'{name} interval must be finite and nonnegative')


def validate_macs(parser, macs):
    try:
        values = [bytes.fromhex(value.replace(':', '')) for value in macs]
    except ValueError:
        parser.error('MAC addresses must contain six hexadecimal bytes')
    if any(len(value) != 6 for value in values) or values[0] == values[1]:
        parser.error('Specify two distinct six-byte MAC addresses')


class Runtime:
    def __init__(self, name, domain, initialize=True, single=False):
        self.owns_context = initialize
        if initialize:
            rclpy.init(domain_id=domain)
        self.node = rclpy.create_node(name)
        self.executor = SingleThreadedExecutor() if single else MultiThreadedExecutor(num_threads=4)
        self.executor.add_node(self.node)
        self.yield_workers = not single
        self.stopping = threading.Event()
        self.thread = threading.Thread(target=self.spin, daemon=True)
        self.thread.start()

    def spin(self):
        while not self.stopping.is_set():
            self.executor.spin_once(timeout_sec=0.001)
            if self.yield_workers:
                time.sleep(0)

    def close(self):
        self.stopping.set()
        self.executor.wake()
        self.thread.join(timeout=5)
        self.executor.shutdown()
        self.node.destroy_node()
        if self.owns_context and rclpy.ok():
            rclpy.shutdown()


def observe_future(future):
    event = threading.Event()
    captured = []

    def done(value):
        captured.append((clock(), value.result()))
        event.set()

    future.add_done_callback(done)
    return event, captured


def await_observation(observation, timeout):
    event, captured = observation
    if not event.wait(timeout):
        raise TimeoutError('ROS operation timed out')
    return captured[0]


def await_future(future, timeout):
    return await_observation(observe_future(future), timeout)


def wait_ready(predicate, timeout=20):
    deadline = time.monotonic() + timeout
    while time.monotonic() < deadline:
        if predicate():
            return
        time.sleep(0.05)
    raise TimeoutError('ROS discovery/configuration timed out')


class Server:
    def __init__(self, node, prefix, retention, topic_node):
        self.events = []
        self.actions = []
        self.entities = []
        for route in ('direct', 'b'):
            base = prefix + '/' + route
            group = ReentrantCallbackGroup()
            self.entities.append(topic_node.create_subscription(
                String, base + '/state', self.topic, 100))
            self.entities.append(node.create_service(
                AddTwoInts, base + '/sum', self.add, callback_group=group))
            self.actions.append(ActionServer(
                node, Fibonacci, base + '/fib', execute_callback=self.execute,
                cancel_callback=lambda _: CancelResponse.ACCEPT, callback_group=group, result_timeout=retention))

    def topic(self, message):
        self.events.append({'kind': 'topic', 'id': message.data.split('|')[0], 'ns': clock()})

    def add(self, request, response):
        self.events.append({'kind': 'service', 'id': request.a, 'ns': clock()})
        response.sum = request.a + request.b
        return response

    def execute(self, handle):
        key = bytes(handle.goal_id.uuid).hex()
        time.sleep(0.01)
        feedback = Fibonacci.Feedback()
        setattr(feedback, next(iter(feedback.get_fields_and_field_types())), [0, 1])
        self.events.append({'kind': 'feedback', 'id': key, 'ns': clock()})
        handle.publish_feedback(feedback)
        if handle.request.order < 0:
            self.finish_canceled(handle)
        else:
            time.sleep(0.01)
            handle.succeed()
        self.events.append({'kind': 'result', 'id': key, 'ns': clock()})
        return Fibonacci.Result(sequence=[0, 1])

    @staticmethod
    def finish_canceled(handle):
        deadline = time.monotonic() + 5
        while not handle.is_cancel_requested and time.monotonic() < deadline:
            time.sleep(0.002)
        if handle.is_cancel_requested:
            handle.canceled()
        else:
            handle.abort()


def run_server(args):
    runtime = Runtime('latency_server', args.domain)
    topics = Runtime('latency_topic_receiver', args.domain, initialize=False, single=True)
    server = Server(runtime.node, args.server, args.action_result_retention, topics.node)
    stop = threading.Event()
    signal.signal(signal.SIGTERM, lambda *_: stop.set())
    try:
        stop.wait()
    finally:
        for action in server.actions:
            action.destroy()
        topics.close()
        runtime.close()
        (args.output / 'server-events.json').write_text(json.dumps(server.events, indent=2))


class Measurements:
    def __init__(self, node, args):
        self.node = node
        self.args = args
        self.records = []
        self.errors = []
        self.feedback = []
        self.feedback_event = threading.Event()

    def record(self, route, metric, start, end, index, **extra):
        self.records.append(dict(route=route, metric=metric, start_ns=start,
                                 end_ns=end, index=index, warmup=index < 0, **extra))

    def run(self, route, base):
        groups = ('topics', 'services', 'actions')
        if self.args.topic_only:
            groups = ('topics',)
        elif self.args.service_only:
            groups = ('services',)
        for name in groups:
            print('MEASURING', route, name, flush=True)
            getattr(self, name)(route, base)

    def topics(self, route, base):
        publisher = self.node.create_publisher(String, base + '/state', 100)
        wait_ready(lambda: publisher.get_subscription_count() > 0)
        time.sleep(0.5)
        for index in range(-self.args.warmup, self.args.topic_samples):
            key = uuid.uuid4().hex[:24]
            message = String(data=key + '|' + 'x' * (self.args.topic_bytes - 25))
            start = clock()
            publisher.publish(message)
            self.record(route, 'topic', start, None, index, id=key)
            time.sleep(self.args.topic_interval)
        time.sleep(self.args.timeout)
        self.node.destroy_publisher(publisher)

    def services(self, route, base):
        client = self.node.create_client(AddTwoInts, base + '/sum')
        wait_ready(client.service_is_ready)
        for index in range(-self.args.warmup, self.args.service_samples):
            self.trial(self.service_trial, route, index, client)
            time.sleep(self.args.service_interval)
        self.node.destroy_client(client)

    def trial(self, function, route, index, *arguments):
        try:
            function(route, index, *arguments)
        except (TimeoutError, AssertionError) as error:
            self.errors.append(dict(route=route, index=index, operation=function.__name__,
                                    error=type(error).__name__ + ': ' + str(error)))
            print('FAILED TRIAL', self.errors[-1], flush=True)

    def service_trial(self, route, index, client):
        request_id = 2 * (index + self.args.warmup) + int(route == 'bridge')
        request = AddTwoInts.Request(a=request_id, b=1000)
        start = clock()
        end, reply = await_future(client.call_async(request), self.args.timeout)
        assert reply.sum == request.a + request.b
        self.record(route, 'service_rtt', start, end, index, id=request_id)

    def on_feedback(self, message):
        self.feedback.append({'id': bytes(message.goal_id.uuid).hex(), 'ns': clock()})
        self.feedback_event.set()

    def action_trial(self, route, index, client, cancel):
        self.feedback_event.clear()
        request = Fibonacci.Goal(order=-1 if cancel else 1)
        start = clock()
        accepted, goal = await_future(client.send_goal_async(
            request, feedback_callback=self.on_feedback), self.args.timeout)
        assert goal.accepted
        key = bytes(goal.goal_id.uuid).hex()
        self.record(route, 'goal_accept', start, accepted, index, id=key, cancel=cancel)
        result_observation = observe_future(goal.get_result_async())
        cancel_start = None
        if cancel:
            cancel_start = self.cancel_trial(goal, route, index, key)
        end, answer = await_observation(result_observation, self.args.timeout)
        assert answer.status == (5 if cancel else 4)
        assert list(answer.result.sequence) == [0, 1]
        self.record(route, 'action_total', start, end, index, id=key, cancel=cancel)
        if cancel:
            self.record(route, 'cancel_terminal', cancel_start, end, index, id=key)

    def cancel_trial(self, goal, route, index, key):
        if not self.feedback_event.wait(self.args.timeout):
            raise TimeoutError('Action feedback timed out')
        start = clock()
        end, reply = await_future(goal.cancel_goal_async(), self.args.timeout)
        assert reply.return_code == 0
        self.record(route, 'cancel_ack', start, end, index, id=key)
        return start

    def actions(self, route, base):
        client = ActionClient(self.node, Fibonacci, base + '/fib')
        wait_ready(client.server_is_ready)
        for cancel in (False, True):
            for index in range(-self.args.warmup, self.args.action_samples):
                self.trial(self.action_trial, route, index, client, cancel)
                if self.args.action_interval:
                    time.sleep(self.args.action_interval)
        client.destroy()


def start_drivers(args, prefix, processes, streams):
    driver = args.driver or Path(get_package_prefix('bridge_driver')) / 'lib/bridge_driver/driver'
    radio_namespace = 'ros2-espnow-latency-' + uuid.uuid4().hex[:12]
    for index, name in enumerate(('a', 'b')):
        body = {'topics': [{'name': 'state', 'type': 'std_msgs/msg/String',
                            'directions': ['tx' if index == 0 else 'rx']}],
                'services': [{'name': 'sum', 'type': 'example_interfaces/srv/AddTwoInts',
                              'role': 'client' if index == 0 else 'server'}],
                'actions': [{'name': 'fib', 'type': 'example_interfaces/action/Fibonacci',
                             'role': 'client' if index == 0 else 'server'}]}
        config = args.output / (name + '.yaml')
        config.write_text(json.dumps(body))
        stream = (args.output / ('driver-' + name + '.log')).open('w')
        streams.append(stream)
        command = [str(driver), '--ros-args', '-r', '__ns:=' + prefix + '/' + name,
                   '-p', 'port:=' + args.ports[index], '-p', 'config_file:=' + str(config),
                   '-p', 'protocol_namespace:=' + radio_namespace]
        processes.append(subprocess.Popen(command, stdout=stream, stderr=stream))


def verify_devices(node, args, prefix):
    identities = []
    for index, name in enumerate(('a', 'b')):
        client = node.create_client(Trigger, prefix + '/' + name + '/espnow_driver/get_connection_state')
        wait_ready(client.service_is_ready)
        def connected():
            _, response = await_future(client.call_async(Trigger.Request()), args.timeout)
            info = json.loads(response.message)
            identities.append(info)
            return response.success and info['connected']
        wait_ready(connected)
        actual = identities[-1]['mac'].replace(':', '').lower()
        assert actual == args.macs[index].replace(':', '').lower(), 'Unexpected device MAC'
        node.destroy_client(client)
    (args.output / 'identities.json').write_text(json.dumps(identities, indent=2))


def quantiles(values):
    ordered = sorted(values)
    return {'received': len(values), 'median_ms': statistics.median(values),
            'p95_ms': ordered[math.ceil(len(values) * 0.95) - 1], 'max_ms': max(values)}


def summarize(args, measurements):
    events = json.loads((args.output / 'server-events.json').read_text())
    by_kind = {}
    for event in events:
        by_kind.setdefault((event['kind'], event['id']), []).append(event['ns'])
    feedback = {}
    for entry in measurements.feedback:
        feedback.setdefault(entry['id'], []).append(entry['ns'])
    rows = {}
    for record in measurements.records:
        if not record['warmup']:
            add_record(rows, record, by_kind, feedback)
    result = {}
    for key, values in rows.items():
        times = values['times']
        result[key] = dict(quantiles(times) if times else {},
                           sent=values['sent'], missing=values['missing'], duplicates=values['duplicates'])
    (args.output / 'summary.json').write_text(json.dumps(result, indent=2))
    comparisons = compare_routes(result)
    (args.output / 'comparison.json').write_text(json.dumps(comparisons, indent=2))
    print(json.dumps(result, indent=2), flush=True)
    print('FAILED_TRIALS', len(measurements.errors), flush=True)
    status = measurement_status(result, measurements.errors, args.max_direct_p95_ms)
    (args.output / 'status.json').write_text(json.dumps(status, indent=2))
    return not any(status.values())


def measurement_status(result, errors, baseline_limit=None):
    failures = [item for item in errors if item['index'] >= 0]
    status = dict(failed_trials=len(failures),
                  missing=sum(row['missing'] for row in result.values()),
                  duplicates=sum(row['duplicates'] for row in result.values()))
    if baseline_limit is not None:
        status['baseline_limit_exceeded'] = baseline_failures(result, baseline_limit)
    return status


def baseline_failures(result, limit):
    checked = {key: row for key, row in result.items()
               if key.startswith('direct/') and 'action_total' not in key}
    return sum(row.get('p95_ms', float('inf')) > limit for row in checked.values())


def compare_routes(result):
    comparisons = {}
    for name, bridge in result.items():
        if not name.startswith('bridge/'):
            continue
        direct = result.get(name.replace('bridge/', 'direct/', 1), {})
        if 'median_ms' in bridge and 'median_ms' in direct:
            comparisons[name[7:]] = dict(
                direct_median_ms=direct['median_ms'], bridge_median_ms=bridge['median_ms'],
                added_median_ms=bridge['median_ms'] - direct['median_ms'])
    return comparisons


def add_value(rows, key, start, ends):
    row = rows.setdefault(key, dict(times=[], sent=0, missing=0, duplicates=0))
    row['sent'] += 1
    row['missing'] += int(not ends)
    row['duplicates'] += max(0, len(ends) - 1)
    if ends:
        row['times'].append((ends[0] - start) / 1e6)


def add_record(rows, record, events, feedback):
    route, metric = record['route'], record['metric']
    key = route + '/' + metric
    if metric == 'topic':
        add_value(rows, key, record['start_ns'], events.get(('topic', record['id']), []))
        return
    if metric == 'service_rtt':
        add_service_record(rows, key, record, events)
        return
    if metric in ('goal_accept', 'action_total'):
        key += '_cancel' if record['cancel'] else '_normal'
    add_value(rows, key, record['start_ns'], [record['end_ns']])
    if metric == 'action_total':
        add_action_details(rows, record, events, feedback)


def add_service_record(rows, key, record, events):
    executions = len(events.get(('service', record['id']), []))
    add_value(rows, key, record['start_ns'], [record['end_ns']] if executions else [])
    rows[key]['duplicates'] += max(0, executions - 1)


def add_action_details(rows, record, events, feedback):
    route, key = record['route'], record['id']
    if record['cancel']:
        return
    sent = events.get(('feedback', key), [])
    received = feedback.get(key, [])
    add_value(rows, route + '/feedback_delivery', sent[0] if sent else record['start_ns'],
              received if sent else [])
    done = events.get(('result', key), [])
    add_value(rows, route + '/result_delivery', done[0] if done else record['start_ns'],
              [record['end_ns']] if done else [])


def environment(args):
    return {'arguments': {key: str(value) if isinstance(value, Path) else value
                          for key, value in vars(args).items()},
            'clock': 'time.monotonic_ns; shared Linux host', 'ros_distro': os.getenv('ROS_DISTRO'),
            'rmw': rclpy.get_rmw_implementation_identifier(),
            'discovery': {key: os.getenv(key) for key in ('ROS_LOCALHOST_ONLY',
                         'ROS_AUTOMATIC_DISCOVERY_RANGE', 'ROS_STATIC_PEERS')},
            'interfaces': [path.name for path in Path('/sys/class/net').iterdir()],
            'executor': 'Topic receiver SingleThreadedExecutor; RPC/client MultiThreadedExecutor(4) with sleep(0); spin wait 1 ms'}


def stop_processes(processes):
    for process in reversed(processes):
        process.terminate()
        try:
            process.wait(timeout=10)
        except subprocess.TimeoutExpired:
            process.kill()
            process.wait()


def hold_ports(ports):
    descriptors = []
    for port in ports:
        try:
            descriptors.append((port, os.open(port, os.O_RDWR | os.O_NOCTTY | os.O_NONBLOCK)))
        except OSError as error:
            print('Could not hold device for cleanup:', port, error, file=sys.stderr)
    return descriptors


def cleanup_ports(descriptors, output):
    from spinel_cleanup import disable_radio
    results = []
    for port, descriptor in descriptors:
        try:
            disable_radio(descriptor)
            results.append({'port': port, 'advertising_disabled': True, 'peers_purged': True})
        except Exception as error:
            results.append({'port': port, 'error': str(error)})
        finally:
            os.close(descriptor)
    (output / 'cleanup.json').write_text(json.dumps(results, indent=2))


def run_client(args):
    args.output = args.output.resolve()
    args.output.mkdir(parents=True, exist_ok=False)
    os.environ['ROS_DOMAIN_ID'] = str(args.domain)
    runtime = Runtime('latency_client', args.domain)
    measurements = Measurements(runtime.node, args)
    prefix = '/latency_' + uuid.uuid4().hex[:8]
    processes, streams, descriptors = [], [], []
    metadata = environment(args)
    (args.output / 'environment.json').write_text(json.dumps(metadata, indent=2))
    print(json.dumps(metadata), flush=True)
    success = False
    quality_ok = False
    try:
        processes.append(subprocess.Popen([sys.executable, str(Path(__file__).resolve()),
                         '--server', prefix, '--domain', str(args.domain), '--output', str(args.output),
                         '--action-result-retention', str(args.action_result_retention)]))
        if not args.direct_only:
            start_drivers(args, prefix, processes, streams)
            verify_devices(runtime.node, args, prefix)
            time.sleep(3.5)
        routes = [('direct', 'direct')]
        if not args.direct_only:
            routes.append(('bridge', 'a'))
        for route, endpoint in routes:
            base = prefix + '/' + endpoint
            measurements.run(route, base)
        success = True
    finally:
        descriptors = [] if args.direct_only else hold_ports(args.ports)
        stop_processes(processes)
        cleanup_ports(descriptors, args.output)
        runtime.close()
        for stream in streams:
            stream.close()
        raw = {'completed': success, 'records': measurements.records, 'feedback': measurements.feedback, 'errors': measurements.errors}
        (args.output / 'client-events.json').write_text(json.dumps(raw, indent=2))
        if (args.output / 'server-events.json').exists():
            quality_ok = summarize(args, measurements)
    return 0 if quality_ok else 2


if __name__ == '__main__':
    options = arguments()
    if options.server:
        run_server(options)
    else:
        sys.exit(run_client(options))
