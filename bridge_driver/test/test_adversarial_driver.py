"""Verify that recoverable faults log an error and leave the driver operational."""
import json
import struct

import pytest
from example_interfaces.srv import AddTwoInts
from rcl_interfaces.srv import SetParametersAtomically
from rclpy.parameter import Parameter
from rclpy.serialization import deserialize_message, serialize_message
from std_msgs.msg import String
from std_srvs.srv import Trigger

from test_review_reproductions import (
    A, ACTION, SEND, SUM, confirmed_call, descriptor, goal_id, scripted_driver, until,
)
from test_topic_batch import TYPE, check_transfer


@pytest.fixture
def driver_pty(tmp_path):
    with scripted_driver(tmp_path) as session:
        yield session


def live(process, log):
    assert process.poll() is None, (process.returncode, log.read_text())


def expect_error(process, log, message, timeout=3):
    def observed():
        live(process, log)
        return any('[ERROR]' in line and message in line for line in log.read_text().splitlines())

    until(observed, timeout=timeout)


def connection_state(node):
    client = node.create_client(Trigger, '/espnow_driver/get_connection_state')
    try:
        assert client.wait_for_service(timeout_sec=3)
        future = client.call_async(Trigger.Request())
        until(future.done, node, timeout=3)
        assert future.result().success
        return json.loads(future.result().message)
    finally:
        node.destroy_client(client)


def service_client(node, device):
    device.register(A, descriptor('services', '/sum', SUM))
    client = node.create_client(AddTwoInts, '/sum')
    assert client.wait_for_service(timeout_sec=3)
    return client


def check_sum(node, device, client, value=7):
    reply = confirmed_call(node, device, client, AddTwoInts.Request(a=value), 0x301,
                           AddTwoInts.Response(sum=value))
    assert reply.sum == value


@pytest.mark.parametrize(('property_id', 'payload'), [
    pytest.param(2000006, b'\x01\x00', id='short-routed-header'),
    pytest.param(2000008, bytes(7), id='short-selected-request-id'),
    pytest.param(2000005, bytes(14), id='short-ack-timeout'),
    pytest.param(2000005, bytes(14) + b'\x02', id='invalid-ack-timeout-kind'),
])
def test_incomplete_notification_preserves_service(driver_pty, property_id, payload):
    node, device, start, log = driver_pty
    process = start(f'services: [{{name: /sum, type: {SUM}, role: client}}]')
    client = service_client(node, device)

    device.reply(0, 6, property_id, payload)

    expect_error(process, log, 'Discarding invalid NCP notification')
    check_sum(node, device, client)
    assert connection_state(node)['disconnect_count'] == 0
    live(process, log)


def test_repeated_receive_errors_are_throttled(driver_pty):
    node, device, start, log = driver_pty
    process = start(f'services: [{{name: /sum, type: {SUM}, role: client}}]')
    client = service_client(node, device)
    for _ in range(32):
        device.reply(0, 6, 2000008, bytes(7))

    message = 'Discarding invalid NCP notification'
    expect_error(process, log, message)
    check_sum(node, device, client)
    assert log.read_text().count(message) == 1
    assert connection_state(node)['disconnect_count'] == 0
    live(process, log)


def test_oversized_topic_does_not_block_next_sample(driver_pty):
    node, device, start, log = driver_pty
    process = start(f'topics: [{{name: /state, type: {TYPE}, directions: [tx]}}]')
    publisher = node.create_publisher(String, '/state', 10)
    until(lambda: publisher.get_subscription_count() == 1, node)
    publisher.publish(String(data='x' * 1470))

    expect_error(process, log, 'Oversized frame')
    valid = String(data='valid|~}')
    publisher.publish(valid)
    # The first radio datagram received must contain the valid sample.
    check_transfer(device, valid)
    assert connection_state(node)['disconnect_count'] == 0
    live(process, log)


def test_full_usb_queue_drops_one_topic_and_resumes(driver_pty):
    node, device, start, log = driver_pty
    process = start(f'topics: [{{name: /state, type: {TYPE}, directions: [tx], qos: {{depth: 512}}}}]')
    publisher = node.create_publisher(String, '/state', 512)
    until(lambda: publisher.get_subscription_count() == 1, node)
    capacity = connection_state(node)['tx_queue_capacity']
    publisher.publish(String(data='held transaction'))
    tid, _ = device.expect(3, 2000006)

    queued = String(data='queued')
    for _ in range(capacity + 1):
        publisher.publish(queued)
    expect_error(process, log, 'Dropping frame: USB queue full', timeout=1.5)

    device.reply(tid, 6, 0, b'\0')
    for _ in range(capacity):
        check_transfer(device, queued)
    valid = String(data='after the queue drains')
    publisher.publish(valid)
    check_transfer(device, valid)
    state = connection_state(node)
    assert state['disconnect_count'] == 0
    assert state['tx_queue_depth'] == 0
    live(process, log)


def test_rejected_phy_configuration_can_be_retried(driver_pty):
    node, device, start, log = driver_pty
    process = start('{}')
    client = node.create_client(SetParametersAtomically,
                                '/espnow_driver/set_parameters_atomically')
    assert client.wait_for_service(timeout_sec=3)
    parameter = Parameter('phy_rate_kbps', value=6000).to_parameter_msg()
    request = SetParametersAtomically.Request(parameters=[parameter])
    result = client.call_async(request)
    until(result.done, node)
    assert result.result().result.successful
    tid, value = device.expect(3, 2000012)
    assert value == struct.pack('<I', 6000)
    device.reply(tid, 6, 0, b'\x03')

    expect_error(process, log, 'ESP rejected PHY rate (status 3)')
    state = connection_state(node)
    assert state['applied_phy_rate_kbps'] == 1000
    assert state['requested_phy_rate_kbps'] == 6000
    # Apply a different valid policy on the same connection.
    parameter = Parameter('phy_rate_kbps', value=2000).to_parameter_msg()
    result = client.call_async(SetParametersAtomically.Request(parameters=[parameter]))
    until(result.done, node)
    assert result.result().result.successful
    tid, value = device.expect(3, 2000012)
    assert value == struct.pack('<I', 2000)
    device.reply(tid, 6, 2000012, value)
    until(lambda: connection_state(node)['applied_phy_rate_kbps'] == 2000, node)
    live(process, log)


@pytest.mark.parametrize(('kind', 'name', 'typename', 'rpc', 'operation', 'requests', 'replies'), [
    pytest.param('services', '/sum', SUM, AddTwoInts, 0x301,
                 [AddTwoInts.Request(a=1), AddTwoInts.Request(a=2)],
                 [AddTwoInts.Response(sum=-1), AddTwoInts.Response(sum=2)], id='service'),
    pytest.param('actions', '/fib', ACTION, SEND, 0x401,
                 [SEND.Request(goal_id=goal_id(1)), SEND.Request(goal_id=goal_id(2))],
                 [SEND.Response(accepted=False), SEND.Response(accepted=True)], id='send-goal'),
])
def test_missing_rpc_reply_drops_late_response(
        driver_pty, kind, name, typename, rpc, operation, requests, replies):
    node, device, start, log = driver_pty
    process = start(f'{kind}: [{{name: {name}, type: {typename}, role: client}}]', timeout=1.5)
    device.register(A, descriptor(kind, name, typename))
    path = name if kind == 'services' else name + '/_action/send_goal'
    client = node.create_client(rpc, path)
    assert client.wait_for_service(timeout_sec=3)

    stalled = client.call_async(requests[0])
    _, _, old_packet = device.outgoing(operation)
    expect_error(process, log, f'Call to {path} expired')

    fresh = client.call_async(requests[1])
    _, _, new_packet = device.outgoing(operation)
    assert old_packet[:8] != new_packet[:8]
    device.inject(A, operation + 1, old_packet[:8] + serialize_message(replies[0]))
    device.inject(A, operation + 1, new_packet[:8] + serialize_message(replies[1]))
    until(fresh.done, node)
    assert fresh.result() == replies[1]
    assert not stalled.done()
    assert connection_state(node)['disconnect_count'] == 0
    live(process, log)


def test_usb_timeout_recovers_without_restarting_driver(driver_pty):
    node, device, start, log = driver_pty
    process = start(f'services: [{{name: /sum, type: {SUM}, role: client}}]', timeout=5.0)
    client = service_client(node, device)
    old_handle = device.handle(A)
    stalled = client.call_async(AddTwoInts.Request(a=1))
    _, _, old_packet = device.outgoing(0x301, acknowledge=False)

    expect_error(process, log, 'Serial disconnected (USB timeout)', timeout=4)
    assert not stalled.done()
    device.handshake()
    device.contexts[A] = old_handle + 1
    device.register(A, descriptor('services', '/sum', SUM))
    until(lambda: connection_state(node)['connected'], node)
    assert client.wait_for_service(timeout_sec=3)
    fresh = client.call_async(AddTwoInts.Request(a=2))
    _, _, new_packet = device.outgoing(0x301)
    assert old_packet[:8] != new_packet[:8]
    assert deserialize_message(new_packet[16:], AddTwoInts.Request).a == 2
    device.reply(0, 6, 2000010, struct.pack('<I', old_handle) + A)
    device.inject(A, 0x302, old_packet[:8] + serialize_message(AddTwoInts.Response(sum=-1)))
    device.inject(A, 0x302, new_packet[:8] + serialize_message(AddTwoInts.Response(sum=2)))
    until(fresh.done, node)
    assert fresh.result().sum == 2
    assert not stalled.done()
    assert connection_state(node)['disconnect_count'] == 1
    check_sum(node, device, client, 3)
    live(process, log)


def test_radio_retry_exhaustion_has_a_driver_diagnostic(driver_pty):
    node, device, start, log = driver_pty
    process = start(f'services: [{{name: /sum, type: {SUM}, role: client}}]', timeout=5.0)
    client = service_client(node, device)
    pending = client.call_async(AddTwoInts.Request(a=4))
    _, _, wire = device.outgoing(0x301)

    # Exhausted radio ACKs describe the transport outcome, which can differ
    # from the application outcome. A valid response may still arrive.
    for _ in range(3):
        device.reply(0, 6, 2000005, A + wire[:8] + b'\0')
    diagnostic = f"Radio ACK timeout for request {wire[:8].hex()} to {A.hex(':')}"
    expect_error(process, log, diagnostic)
    device.inject(A, 0x302, wire[:8] + serialize_message(AddTwoInts.Response(sum=4)))
    until(pending.done, node)
    assert pending.result().sum == 4
    check_sum(node, device, client)
    assert connection_state(node)['disconnect_count'] == 0
    live(process, log)

    assert log.read_text().count(diagnostic) == 1
