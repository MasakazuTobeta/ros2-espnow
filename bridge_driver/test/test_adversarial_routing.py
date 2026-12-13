"""Verify route isolation and Action correlation under simulated peer faults."""
import json
import os
import struct
import time

import pytest
from action_msgs.srv import CancelGoal
from example_interfaces.srv import AddTwoInts
from rclpy.serialization import serialize_message
from std_msgs.msg import String

from peer_churn import crc, radio
from test_adversarial_driver import (
    check_sum, connection_state, driver_pty, expect_error, live, service_client,
)
from test_review_reproductions import (
    A, ACTION, B, RESULT, SEND, SUM, confirmed_call, descriptor, goal_id, hashes, until,
)
from test_topic_batch import TYPE, check_transfer

SERVICE_CONFIG = f'services: [{{name: /sum, type: {SUM}, role: client}}]'
ACTION_CONFIG = f'actions: [{{name: /fib, type: {ACTION}, role: client}}]'


@pytest.mark.parametrize('payload', [
    pytest.param(b'{"services":[', id='truncated-json'),
    pytest.param(b'{"services":{}}', id='wrong-group-type'),
    pytest.param(b'{"actions":[{"name_hash":42}]}', id='wrong-hash-type'),
    pytest.param(b'{"topics":[]}\x00{}', id='embedded-nul'),
    pytest.param(json.dumps({**descriptor('services', '/sum', SUM),
                             'actions': [{'name_hash': '1234', 'type_hash': '00000000'}]}).encode(),
                 id='invalid-after-valid-service'),
])
def test_invalid_advertisement_preserves_service(driver_pty, payload):
    node, device, start, log = driver_pty
    process = start(SERVICE_CONFIG)
    client = service_client(node, device)
    device.inject(B, 0x101, payload)
    expect_error(process, log, 'Discarding invalid NCP notification')
    # A partial registration from B would hide the existing proxy for A.
    check_sum(node, device, client)
    assert connection_state(node)['disconnect_count'] == 0
    live(process, log)


@pytest.mark.parametrize('fault', ['bad-crc', 'short-frame', 'short-body', 'short-stream-hashes'])
def test_corrupt_radio_payload_logs_and_recovers(driver_pty, fault):
    node, device, start, log = driver_pty
    process = start(SERVICE_CONFIG)
    client = service_client(node, device)
    domain = os.getenv('ROS_DOMAIN_ID', '0')
    scope = crc(('ros2-espnow-' + domain).encode())
    if fault == 'short-stream-hashes':
        device.inject(A, 0x201, bytes(4))
    elif fault == 'short-body':
        device.inject(A, 0x302, bytes(7))
    else:
        wire = radio(0x201, A, hashes('/state', TYPE) + serialize_message(String(data='test')),
                     scope)
        wire = wire[:-1] if fault == 'short-frame' else wire[:-1] + bytes([wire[-1] ^ 1])
        device.deliver(A, wire)

    expect_error(process, log, 'Discarding invalid NCP notification')
    check_sum(node, device, client)
    assert connection_state(node)['disconnect_count'] == 0
    live(process, log)


@pytest.mark.parametrize('fault', ['foreign-scope', 'source-mismatch', 'unknown-topic',
                                   'wrong-type', 'all-in-sequence'])
def test_unmatched_topics_do_not_leak_or_reflect(driver_pty, fault):
    node, device, start, log = driver_pty
    process = start(f'topics: [{{name: /state, type: {TYPE}, directions: [rx, tx]}}]')
    received = []
    node.create_subscription(String, '/state', lambda msg: received.append(msg.data), 10)
    publisher = node.create_publisher(String, '/state', 10)
    until(lambda: publisher.get_subscription_count() == 2 and
          node.count_publishers('/state') == 2, node)
    domain = os.getenv('ROS_DOMAIN_ID', '0')
    scope = crc(('ros2-espnow-' + domain).encode())

    def wire(mac, name='/state', typename=TYPE, tag=scope, data='filtered'):
        return radio(0x201, mac, hashes(name, typename) + serialize_message(String(data=data)), tag)

    def matched():
        if 'warmup' in received:
            return True
        device.deliver(A, wire(A, data='warmup'))
        return False

    until(matched, node)

    faults = {
        'foreign-scope': wire(A, tag=scope ^ 1),
        'source-mismatch': wire(B),
        'unknown-topic': wire(A, name='/other'),
        'wrong-type': wire(A, typename='std_msgs/msg/Int32'),
    }
    for packet in faults.values() if fault == 'all-in-sequence' else (faults[fault],):
        device.deliver(A, packet)
    valid = String(data='valid')
    device.inject(A, 0x201, hashes('/state', TYPE) + serialize_message(valid))
    until(lambda: valid.data in received, node)
    assert [data for data in received if data != 'warmup'] == [valid.data]

    # The bridge's own ROS publication must not loop back into the next USB packet.
    publisher.publish(valid)
    check_transfer(device, valid)
    until(lambda: received.count(valid.data) == 2, node)
    assert [data for data in received if data != 'warmup'] == [valid.data, valid.data]
    with pytest.raises(TimeoutError):
        device.receive(time.monotonic() + 0.1)
    live(process, log)


@pytest.mark.parametrize('fault', ['wrong-peer', 'wrong-operation', 'unknown-id', 'duplicate-response'])
def test_rpc_response_must_match_the_pending_exchange(driver_pty, fault):
    node, device, start, log = driver_pty
    process = start(SERVICE_CONFIG)
    client = service_client(node, device)
    check_sum(node, device, client)
    previous = client.call_async(AddTwoInts.Request(a=1))
    _, _, old_wire = device.outgoing(0x301)
    device.inject(A, 0x302, old_wire[:8] + serialize_message(AddTwoInts.Response(sum=1)))
    until(previous.done, node)

    fresh = client.call_async(AddTwoInts.Request(a=2))
    _, _, wire = device.outgoing(0x301)
    mac = B if fault == 'wrong-peer' else A
    code = 0x406 if fault == 'wrong-operation' else 0x302
    invalid_ids = {'unknown-id': bytes(8), 'duplicate-response': old_wire[:8]}
    device.inject(mac, code, invalid_ids.get(fault, wire[:8]) +
                  serialize_message(AddTwoInts.Response(sum=-1)))
    device.inject(A, 0x302, wire[:8] + serialize_message(AddTwoInts.Response(sum=2)))

    until(fresh.done, node)
    assert fresh.result().sum == 2
    assert previous.result().sum == 1
    assert connection_state(node)['disconnect_count'] == 0
    live(process, log)


def test_server_conflict_preserves_inflight_service(driver_pty):
    node, device, start, log = driver_pty
    process = start(SERVICE_CONFIG)
    client = service_client(node, device)
    first = client.call_async(AddTwoInts.Request(a=1))
    _, _, wire = device.outgoing(0x301)
    device.register(B, descriptor('services', '/sum', SUM))
    expect_error(process, log, 'Multiple remote servers for /sum')

    client.call_async(AddTwoInts.Request(a=99))
    with pytest.raises(TimeoutError):
        device.receive(time.monotonic() + 0.15)
    device.inject(A, 0x302, wire[:8] + serialize_message(AddTwoInts.Response(sum=1)))
    until(first.done, node)
    assert first.result().sum == 1
    until(lambda: not client.service_is_ready(), node)

    # Remove the conflicting peer after DDS observes proxy withdrawal.
    device.reply(0, 6, 2000010, struct.pack('<I', device.handle(B)) + B)
    assert client.wait_for_service(timeout_sec=3)
    check_sum(node, device, client, 2)
    live(process, log)


def test_action_conflict_keeps_cancel_and_result_bound_to_owner(driver_pty):
    node, device, start, log = driver_pty
    process = start(ACTION_CONFIG)
    device.register(A, descriptor('actions', '/fib', ACTION))
    send = node.create_client(SEND, '/fib/_action/send_goal')
    cancel = node.create_client(CancelGoal, '/fib/_action/cancel_goal')
    result = node.create_client(RESULT, '/fib/_action/get_result')
    for client in (send, cancel, result):
        assert client.wait_for_service(timeout_sec=3)
    accepted = confirmed_call(node, device, send, SEND.Request(goal_id=goal_id(1)),
                              0x401, SEND.Response(accepted=True))
    assert accepted.accepted

    device.register(B, descriptor('actions', '/fib', ACTION))
    expect_error(process, log, 'Multiple remote servers for /fib/_action/send_goal')
    second = send.call_async(SEND.Request(goal_id=goal_id(2)))
    until(second.done, node)
    assert not second.result().accepted
    with pytest.raises(TimeoutError):
        device.receive(time.monotonic() + 0.1)

    cancel_request = CancelGoal.Request()
    cancel_request.goal_info.goal_id = goal_id(1)
    canceled = confirmed_call(node, device, cancel, cancel_request, 0x403,
                              CancelGoal.Response(return_code=CancelGoal.Response.ERROR_NONE))
    assert canceled.return_code == CancelGoal.Response.ERROR_NONE
    reply = confirmed_call(node, device, result, RESULT.Request(goal_id=goal_id(1)),
                           0x405, RESULT.Response(status=5))
    assert reply.status == 5
    live(process, log)


@pytest.mark.parametrize(('fault', 'expected'), [
    ('all', CancelGoal.Response.ERROR_REJECTED),
    ('timestamp-only', CancelGoal.Response.ERROR_REJECTED),
    ('goal-with-timestamp', CancelGoal.Response.ERROR_REJECTED),
    ('unknown-goal', CancelGoal.Response.ERROR_UNKNOWN_GOAL_ID),
])
def test_ineligible_cancel_can_be_followed_by_single_goal_cancel(driver_pty, fault, expected):
    node, device, start, log = driver_pty
    process = start(ACTION_CONFIG)
    device.register(A, descriptor('actions', '/fib', ACTION))
    send = node.create_client(SEND, '/fib/_action/send_goal')
    cancel = node.create_client(CancelGoal, '/fib/_action/cancel_goal')
    assert send.wait_for_service(timeout_sec=3) and cancel.wait_for_service(timeout_sec=3)
    assert confirmed_call(node, device, send, SEND.Request(goal_id=goal_id(1)), 0x401,
                          SEND.Response(accepted=True)).accepted

    invalid = CancelGoal.Request()
    if fault in ('timestamp-only', 'goal-with-timestamp'):
        invalid.goal_info.stamp.sec = 1
    if fault in ('goal-with-timestamp', 'unknown-goal'):
        invalid.goal_info.goal_id = goal_id(1 if fault == 'goal-with-timestamp' else 2)
    rejected = cancel.call_async(invalid)
    until(rejected.done, node)
    assert rejected.result().return_code == expected
    assert not rejected.result().goals_canceling
    with pytest.raises(TimeoutError):
        device.receive(time.monotonic() + 0.1)

    valid = CancelGoal.Request()
    valid.goal_info.goal_id = goal_id(1)
    reply = confirmed_call(node, device, cancel, valid, 0x403, CancelGoal.Response())
    assert reply.return_code == CancelGoal.Response.ERROR_NONE
    live(process, log)
