"""Regression expectations for delayed USB requests and multi-peer Action state."""
from contextlib import contextmanager
import os
import pty
import struct
import subprocess
import time
import zlib

import pytest
import rclpy
from action_msgs.msg import GoalStatus, GoalStatusArray
from example_interfaces.action import Fibonacci
from example_interfaces.srv import AddTwoInts
from rclpy.qos import DurabilityPolicy, QoSProfile
from rclpy.serialization import deserialize_message, serialize_message
from unique_identifier_msgs.msg import UUID

from peer_churn import Device, crc, radio

LOCAL, A, B = (bytes([2, 0, 0, 0, 0, n]) for n in range(3))
SEND = Fibonacci.Impl.SendGoalService
RESULT = Fibonacci.Impl.GetResultService
STATUS_QOS = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
ACTION = 'example_interfaces/action/Fibonacci'
SUM = 'example_interfaces/srv/AddTwoInts'


def hashes(name, typename):
    return struct.pack('>II', zlib.crc32(name.encode()), zlib.crc32(typename.encode()))


def descriptor(kind, name, typename):
    first, second = struct.unpack('>II', hashes(name, typename))
    return {kind: [{'name_hash': f'{first:08x}', 'type_hash': f'{second:08x}'}]}


def until(predicate, node=None, timeout=3):
    deadline = time.monotonic() + timeout
    while time.monotonic() < deadline:
        if predicate():
            return
        if node:
            rclpy.spin_once(node, timeout_sec=0.01)
        else:
            time.sleep(0.01)
    pytest.fail('Timed out waiting for ' + str(predicate))


class Radio(Device):
    def handshake(self, routed=True, rate=1000):
        tid, _ = self.expect(2, 2000000, timeout=5)
        self.reply(tid, 6, 2000000, struct.pack('<H6sHH', 1, LOCAL, 1470, 20))
        tid, _ = self.expect(3, 2000009)
        self.reply(tid, 6, 2000009, b'')
        tid, _ = self.expect(2, 2000006)
        self.reply(tid, 6, 2000006, b'\x03' if routed else b'\x02')
        tid, options = self.expect(3, 2000007)
        self.reply(tid, 6, 2000007, options)
        tid, rate_bytes = self.expect(3, 2000012)
        assert rate_bytes == struct.pack("<I", rate)
        self.reply(tid, 6, 2000012, rate_bytes)
        tid, config_bytes = self.expect(3, 2000002)
        self.initial_server = len(config_bytes) > 4
        self.reply(tid, 6, 2000002, config_bytes)
        return config_bytes

    def register(self, mac, advertisement):
        self.advertise(mac, advertisement)

    def inject(self, mac, operation, payload):
        domain = os.getenv('ROS_DOMAIN_ID', '0')
        wire = radio(operation, mac, payload, crc(('ros2-espnow-' + domain).encode()))
        self.deliver(mac, wire)

    def deliver(self, mac, wire):
        value = struct.pack('<I', self.handle(mac)) + mac + LOCAL + bytes([216])
        self.reply(0, 6, 2000006, value + struct.pack('<H', len(wire)) + wire)

    def selected(self, operation, payload):
        kind = 'services' if operation == 0x301 else 'actions'
        name, typename = struct.unpack('>II', payload[8:16])
        for mac, descriptor in self.descriptors.items():
            for item in descriptor.get(kind, []):
                if (item['name_hash'], item['type_hash']) == (f'{name:08x}', f'{typename:08x}'):
                    return mac
        raise AssertionError('The scripted NCP has no matching route')

    def outgoing(self, operation, acknowledge=True):
        tid, value = self.expect(3, 2000006)
        handle, = struct.unpack('<I', value[:4])
        wire = value[6:]
        assert int.from_bytes(wire[2:4], 'big') == operation
        payload = wire[12:-2]
        if not handle:
            mac = self.selected(operation, payload)
            notification = payload[:8] + mac + struct.pack('<IH', self.handle(mac), operation)
            self.reply(0, 6, 2000008, notification)
        else:
            mac = next(mac for mac, current in self.contexts.items() if current == handle)
        if acknowledge:
            self.reply(tid, 6, 0, bytes([0]))
        return tid, mac, payload


@contextmanager
def scripted_driver(tmp_path):
    rclpy.init()
    node = rclpy.create_node('review_reproduction')
    master, slave = pty.openpty()
    device = Radio(master)
    log = tmp_path / 'driver.log'
    driver = None

    def start(config_text, timeout=3.0):
        nonlocal driver
        config = tmp_path / 'bridge.yaml'
        config.write_text(config_text)
        with log.open('w') as output:
            driver = subprocess.Popen([
                '/tmp/ws/install/bridge_driver/lib/bridge_driver/driver', '--ros-args',
                '-p', 'port:=' + os.ttyname(slave), '-p', 'config_file:=' + str(config),
                '-p', f'response_timeout_sec:={timeout}', '-p', 'result_retention_sec:=0.3',
                '-p', 'discovery_timeout_sec:=30.0'], stderr=output)
        device.handshake()
        return driver

    try:
        yield node, device, start, log
    finally:
        try:
            if driver and driver.poll() is None:
                driver.terminate()
                try:
                    driver.wait(timeout=5)
                except subprocess.TimeoutExpired:
                    driver.kill()
                    driver.wait(timeout=5)
                    pytest.fail('Driver did not shut down within five seconds')
        finally:
            os.close(master)
            os.close(slave)
            node.destroy_node()
            rclpy.shutdown()


@pytest.fixture
def setup(tmp_path):
    with scripted_driver(tmp_path) as (node, device, start_driver, log):
        def start(kind, name, typename, role, timeout=3.0):
            config = f'{kind}: [{{name: {name}, type: {typename}, role: {role}}}]'
            return start_driver(config, timeout)

        yield node, device, start, log


def test_expired_request_is_removed_from_usb_queue(setup):
    node, device, start, log = setup
    client = node.create_client(AddTwoInts, '/sum')
    start('services', '/sum', SUM, 'client', timeout=0.2)
    device.register(A, descriptor('services', '/sum', SUM))
    assert client.wait_for_service(timeout_sec=3)
    client.call_async(AddTwoInts.Request(a=1))
    tid, _, first = device.outgoing(0x301, acknowledge=False)
    assert deserialize_message(first[16:], AddTwoInts.Request).a == 1
    client.call_async(AddTwoInts.Request(a=2))
    until(lambda: 'Call to /sum expired' in log.read_text(), timeout=1.5)
    # Allow the queued request's deadline to pass too. Repeated expiry logs
    # share the production throttle, so verify cancellation through the wire.
    time.sleep(0.25)
    assert log.read_text().count('Call to /sum expired') == 1
    device.reply(tid, 6, 0, bytes([0]))
    fresh = client.call_async(AddTwoInts.Request(a=3))
    _, dest, payload = device.outgoing(0x301)
    assert dest == A
    assert deserialize_message(payload[16:], AddTwoInts.Request).a == 3
    device.inject(A, 0x302, payload[:8] + serialize_message(AddTwoInts.Response(sum=3)))
    until(fresh.done, node)
    assert fresh.result().sum == 3


def goal_id(value):
    return UUID(uuid=[value] * 16)


def status_for(value):
    status = GoalStatus(status=2)
    status.goal_info.goal_id = goal_id(value)
    return status


def test_duplicate_goal_keeps_original_owner(setup):
    node, device, start, _ = setup
    calls = []
    def accept_first(request, response):
        calls.append(request.goal_id)
        response.accepted = len(calls) == 1
        return response
    node.create_service(SEND, '/fib/_action/send_goal', accept_first)
    publisher = node.create_publisher(GoalStatusArray, '/fib/_action/status', STATUS_QOS)
    start('actions', '/fib', ACTION, 'server')
    until(lambda: publisher.get_subscription_count() > 0)
    # Local server discovery may update the initial advertisement.
    if not device.initial_server:
        tid, value = device.expect(3, 2000002)
        device.reply(tid, 6, 2000002, value)
    device.register(A, {})
    device.register(B, {})
    payload = hashes('/fib', ACTION) + serialize_message(SEND.Request(goal_id=goal_id(1)))
    device.inject(A, 0x401, bytes([1]) * 8 + payload)
    # Leave the server callback pending while the driver receives a Status snapshot.
    time.sleep(0.05)
    status = GoalStatusArray(status_list=[status_for(1)])
    publisher.publish(status)
    with pytest.raises(TimeoutError):
        device.receive(time.monotonic() + 0.1)
    until(lambda: len(calls) == 1, node)
    _, dest, response = device.outgoing(0x402)
    assert dest == A and deserialize_message(response[8:], SEND.Response).accepted
    assert device.outgoing(0x411)[1] == A
    device.inject(B, 0x401, bytes([2]) * 8 + payload)
    # Keep the rejection in flight while publishing another update for A.
    tid, dest, response = device.outgoing(0x402, acknowledge=False)
    assert dest == B and response[:8] == bytes([2]) * 8
    assert not deserialize_message(response[8:], SEND.Response).accepted
    publisher.publish(status)
    status.status_list[0].status = GoalStatus.STATUS_CANCELING
    publisher.publish(status)
    device.reply(tid, 6, 0, bytes([0]))
    _, destination, update = device.outgoing(0x411)
    assert destination == A
    assert deserialize_message(update[8:], GoalStatus).status == GoalStatus.STATUS_CANCELING
    status.status_list[0].status = GoalStatus.STATUS_CANCELED
    publisher.publish(status)
    assert device.outgoing(0x411)[1] == A
    rclpy.spin_once(node, timeout_sec=0.2)
    assert len(calls) == 1, 'Duplicate SendGoal reached the local Action server'


def confirmed_call(node, device, client, request, operation, response):
    future = client.call_async(request)
    _, dest, payload = device.outgoing(operation)
    assert dest == A
    device.inject(A, operation + 1, payload[:8] + serialize_message(response))
    until(future.done, node)
    return future.result()


def test_status_excludes_expired_goals(setup):
    node, device, start, _ = setup
    send = node.create_client(SEND, '/fib/_action/send_goal')
    result = node.create_client(RESULT, '/fib/_action/get_result')
    updates = []
    node.create_subscription(GoalStatusArray, '/fib/_action/status', updates.append, STATUS_QOS)
    start('actions', '/fib', ACTION, 'client')
    device.register(A, descriptor('actions', '/fib', ACTION))
    assert send.wait_for_service(timeout_sec=3) and result.wait_for_service(timeout_sec=3)
    for value in (1, 2):
        accepted = confirmed_call(node, device, send, SEND.Request(goal_id=goal_id(value)),
                                  0x401, SEND.Response(accepted=True))
        assert accepted.accepted
        device.inject(A, 0x411, hashes('/fib', ACTION) + serialize_message(status_for(value)))
        until(lambda: updates and any(s.goal_info.goal_id == goal_id(value)
                                      for s in updates[-1].status_list), node)
        if value == 1:
            req = RESULT.Request(goal_id=goal_id(1))
            assert confirmed_call(node, device, result, req, 0x405, RESULT.Response(status=4)).status == 4
            time.sleep(0.5)
            expired = result.call_async(req)
            until(expired.done, node)
            assert expired.result().status == 0, 'Old goal must already be unknown'
            until(lambda: updates and not updates[-1].status_list, node)
    ids = [s.goal_info.goal_id.uuid[0] for s in updates[-1].status_list]
    assert ids == [2], f'Status contains {ids} after GetResult confirmed goal 1 is unknown'


def test_only_unsent_goal_reservation_is_released(setup):
    node, device, start, log = setup
    client = node.create_client(SEND, '/fib/_action/send_goal')
    start('actions', '/fib', ACTION, 'client', timeout=0.25)
    device.register(A, descriptor('actions', '/fib', ACTION))
    assert client.wait_for_service(timeout_sec=3)
    first = SEND.Request(goal_id=goal_id(1))
    second = SEND.Request(goal_id=goal_id(2), goal=Fibonacci.Goal(order=2))
    client.call_async(first)
    tid, _, payload = device.outgoing(0x401, acknowledge=False)
    assert deserialize_message(payload[16:], SEND.Request).goal_id == first.goal_id
    client.call_async(second)
    until(lambda: 'Call to /fib/_action/send_goal expired' in log.read_text(), timeout=1.5)
    # Allow the queued request's deadline to pass too. Repeated expiry logs
    # share the production throttle, so verify cancellation through the wire.
    time.sleep(0.3)
    assert log.read_text().count('Call to /fib/_action/send_goal expired') == 1
    device.reply(tid, 6, 0, bytes([0]))
    duplicate = client.call_async(first)
    until(duplicate.done, node)
    assert not duplicate.result().accepted
    second.goal.order = 3
    retry = client.call_async(second)
    _, dest, payload = device.outgoing(0x401)
    assert dest == A and deserialize_message(payload[16:], SEND.Request) == second
    device.inject(A, 0x402, payload[:8] + serialize_message(SEND.Response(accepted=True)))
    until(retry.done, node)
    assert retry.result().accepted


@contextmanager
def attached_radio(port):
    master, slave = pty.openpty()
    try:
        port.symlink_to(os.ttyname(slave))
        yield Radio(master)
    finally:
        port.unlink(missing_ok=True)
        os.close(master)
        os.close(slave)


def test_reconnect_replays_topic_configuration(tmp_path):
    port = tmp_path / 'bridge-port'
    config = tmp_path / 'bridge.yaml'
    config.write_text('topics: [{name: /state, type: std_msgs/msg/String, directions: [rx]}]')
    driver = None
    try:
        with attached_radio(port) as original:
            driver = subprocess.Popen([
                '/tmp/ws/install/bridge_driver/lib/bridge_driver/driver', '--ros-args',
                '-p', f'port:={port}', '-p', f'config_file:={config}'])
            expected = original.handshake()
            assert len(expected) == 13  # Advertisement header and one topic descriptor.
        port.touch()
        time.sleep(2.3)  # Allow the one-second reconnect timer to retry the non-TTY.
        port.unlink()
        with attached_radio(port) as replacement:
            assert replacement.handshake() == expected
    finally:
        if driver is not None:
            driver.terminate()
            driver.wait(timeout=5)


def test_request_before_advertisement_uses_ncp_registered_context(setup):
    node, device, start, _ = setup
    calls = []
    def add(request, response):
        calls.append(request.a)
        response.sum = request.a + request.b
        return response
    node.create_service(AddTwoInts, '/sum', add)
    start('services', '/sum', SUM, 'server')
    if not device.initial_server:
        tid, value = device.expect(3, 2000002)
        device.reply(tid, 6, 2000002, value)
    request_id = bytes.fromhex('0102030405060708')
    device.inject(A, 0x301, request_id + hashes('/sum', SUM) +
                  serialize_message(AddTwoInts.Request(a=5, b=7)))
    until(lambda: len(calls) == 1, node)
    _, destination, payload = device.outgoing(0x302)
    assert destination == A and payload[:8] == request_id
    assert deserialize_message(payload[8:], AddTwoInts.Response).sum == 12


def test_ncp_server_selection_overrides_stale_host_observation(setup):
    node, device, start, _ = setup
    client = node.create_client(AddTwoInts, '/sum')
    start('services', '/sum', SUM, 'client')
    device.register(A, descriptor('services', '/sum', SUM))
    assert client.wait_for_service(timeout_sec=3)
    device.selected = lambda *_: B  # The NCP has newer discovery information than Linux.
    future = client.call_async(AddTwoInts.Request(a=20, b=22))
    _, mac, payload = device.outgoing(0x301)
    assert mac == B
    device.inject(B, 0x302, payload[:8] + serialize_message(AddTwoInts.Response(sum=42)))
    until(future.done, node)
    assert future.result().sum == 42
