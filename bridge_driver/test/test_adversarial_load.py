"""Exercise both ends of the RPC tables while the other endpoint is stalled."""
from collections import Counter

from example_interfaces.srv import AddTwoInts
from rclpy.qos import QoSProfile
from rclpy.serialization import deserialize_message, serialize_message
from std_msgs.msg import String

from test_adversarial_driver import check_sum, connection_state, driver_pty, expect_error, live
from test_review_reproductions import A, ACTION, SEND, SUM, descriptor, goal_id, hashes, until
from test_topic_batch import TYPE, check_transfer

CALL_LIMIT = 100


def test_mixed_rpc_saturation_keeps_topic_and_control_live(driver_pty):
    node, device, start, log = driver_pty
    process = start(f'''
services: [{{name: /sum, type: {SUM}, role: client, qos: {{depth: 128}}}}]
actions: [{{name: /fib, type: {ACTION}, role: client, qos: {{depth: 128}}}}]
topics: [{{name: /state, type: {TYPE}, directions: [tx]}}]
''', timeout=10.0)
    device.register(A, descriptor('services', '/sum', SUM) | descriptor('actions', '/fib', ACTION))
    service = node.create_client(AddTwoInts, '/sum', qos_profile=QoSProfile(depth=128))
    action = node.create_client(SEND, '/fib/_action/send_goal', qos_profile=QoSProfile(depth=128))
    publisher = node.create_publisher(String, '/state', 10)
    assert service.wait_for_service(timeout_sec=3) and action.wait_for_service(timeout_sec=3)
    until(lambda: publisher.get_subscription_count() == 1, node)

    pending = {}
    for index in range(CALL_LIMIT // 2):
        call = service.call_async(AddTwoInts.Request(a=index))
        _, destination, frame = device.outgoing(0x301)
        assert destination == A and frame[:8] not in pending
        pending[frame[:8]] = call, 0x302, AddTwoInts.Response(sum=index)
        goal = action.call_async(SEND.Request(goal_id=goal_id(index + 1)))
        _, destination, frame = device.outgoing(0x401)
        assert destination == A and frame[:8] not in pending
        pending[frame[:8]] = goal, 0x402, SEND.Response(accepted=True)

    rejected = service.call_async(AddTwoInts.Request(a=999))
    expect_error(process, log, 'Pending call table full')
    message = String(data='Topic still forwards with the RPC table full')
    publisher.publish(message)
    check_transfer(device, message)
    assert connection_state(node)['connected']

    # Deliberately complete requests in a different order from submission.
    for request_id, (_, code, reply) in reversed(pending.items()):
        device.inject(A, code, request_id + serialize_message(reply))
    until(lambda: all(call.done() for call, _, _ in pending.values()), node)
    assert all(call.result() == reply for call, _, reply in pending.values())
    assert not rejected.done()
    check_sum(node, device, service, 1000)
    assert connection_state(node)['disconnect_count'] == 0
    live(process, log)


def test_remote_call_saturation_releases_capacity_after_local_replies(driver_pty):
    node, device, start, log = driver_pty
    calls = []

    def add(request, response):
        calls.append(request.a)
        response.sum = request.a
        return response

    node.create_service(AddTwoInts, '/sum', add, qos_profile=QoSProfile(depth=128))
    process = start(f'services: [{{name: /sum, type: {SUM}, role: server, qos: {{depth: 128}}}}]',
                    timeout=10.0)
    if not device.initial_server:
        tid, config = device.expect(3, 2000002)
        device.reply(tid, 6, 2000002, config)
    device.register(A, {})

    # Hold the application's executor until the driver's incoming table fills.
    for index in range(CALL_LIMIT + 1):
        device.inject(A, 0x301, index.to_bytes(8, 'big') + hashes('/sum', SUM) +
                      serialize_message(AddTwoInts.Request(a=index)))
    expect_error(process, log, 'Remote call table full')

    until(lambda: len(calls) == CALL_LIMIT, node)
    delivered = Counter()
    for _ in range(CALL_LIMIT):
        _, destination, frame = device.outgoing(0x302)
        assert destination == A
        request_id = int.from_bytes(frame[:8], 'big')
        assert deserialize_message(frame[8:], AddTwoInts.Response).sum == request_id
        delivered[request_id] += 1
    assert delivered == Counter(range(CALL_LIMIT))

    accepted_id = CALL_LIMIT + 1
    device.inject(A, 0x301, accepted_id.to_bytes(8, 'big') + hashes('/sum', SUM) +
                  serialize_message(AddTwoInts.Request(a=accepted_id)))
    until(lambda: accepted_id in calls, node)
    _, destination, frame = device.outgoing(0x302)
    assert destination == A and int.from_bytes(frame[:8], 'big') == accepted_id
    assert deserialize_message(frame[8:], AddTwoInts.Response).sum == accepted_id
    assert Counter(calls) == Counter([*range(CALL_LIMIT), accepted_id])
    assert connection_state(node)['disconnect_count'] == 0
    live(process, log)
