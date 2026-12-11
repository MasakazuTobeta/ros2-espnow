"""Native Service and Action RPC reads must not depend on the maintenance timer."""
import time

from example_interfaces.action import Fibonacci
from example_interfaces.srv import AddTwoInts
from rcl_interfaces.msg import Parameter, ParameterType, ParameterValue
from rcl_interfaces.srv import SetParameters
from rclpy.serialization import deserialize_message, serialize_message

from test_review_reproductions import A, ACTION, B, SEND, SUM, descriptor, goal_id, hashes, setup, until


def slow_maintenance(node):
    client = node.create_client(SetParameters, '/espnow_driver/set_parameters')
    assert client.wait_for_service(timeout_sec=3)
    parameter = Parameter(name='maintenance_interval_us', value=ParameterValue(
        type=ParameterType.PARAMETER_INTEGER, integer_value=5000000))
    future = client.call_async(SetParameters.Request(parameters=[parameter]))
    until(future.done, node)
    assert future.result().results[0].successful
    # The committed parameter event resets the timer asynchronously.
    time.sleep(0.05)
    node.destroy_client(client)


def test_request_readiness_with_slow_maintenance(setup):
    node, device, start, _ = setup
    start('services', '/sum', SUM, 'client')
    device.register(A, descriptor('services', '/sum', SUM))
    client = node.create_client(AddTwoInts, '/sum')
    assert client.wait_for_service(timeout_sec=3)
    slow_maintenance(node)
    began = time.monotonic()
    future = client.call_async(AddTwoInts.Request(a=8))
    _, destination, payload = device.outgoing(0x301)
    assert time.monotonic() - began < 0.4
    assert destination == A
    assert deserialize_message(payload[16:], AddTwoInts.Request).a == 8
    device.inject(A, 0x302, payload[:8] + serialize_message(AddTwoInts.Response(sum=8)))
    until(future.done, node)
    assert future.result().sum == 8


def test_response_readiness_with_slow_maintenance(setup):
    node, device, start, _ = setup
    executions = []
    def respond(request, response):
        executions.append(request.a)
        response.sum = request.a + request.b
        return response
    node.create_service(AddTwoInts, '/sum', respond)
    start('services', '/sum', SUM, 'server')
    if not device.initial_server:
        tid, value = device.expect(3, 2000002)
        device.reply(tid, 6, 2000002, value)
    device.register(A, {})
    slow_maintenance(node)
    began = time.monotonic()
    body = hashes('/sum', SUM) + serialize_message(AddTwoInts.Request(a=11, b=12))
    device.inject(A, 0x301, bytes([1]) * 8 + body)
    until(lambda: bool(executions), node)
    _, destination, payload = device.outgoing(0x302)
    assert time.monotonic() - began < 0.4
    assert executions == [11] and destination == A
    assert deserialize_message(payload[8:], AddTwoInts.Response).sum == 23


def test_action_request_readiness_with_slow_maintenance(setup):
    node, device, start, _ = setup
    start('actions', '/fib', ACTION, 'client')
    device.register(A, descriptor('actions', '/fib', ACTION))
    client = node.create_client(SEND, '/fib/_action/send_goal')
    assert client.wait_for_service(timeout_sec=3)
    slow_maintenance(node)
    feedback = []
    node.create_subscription(
        Fibonacci.Impl.FeedbackMessage, '/fib/_action/feedback', feedback.append, 10)
    until(lambda: node.count_publishers('/fib/_action/feedback') == 1, node)
    began = time.monotonic()
    request = SEND.Request(goal_id=goal_id(1))
    future = client.call_async(request)
    _, destination, payload = device.outgoing(0x401)
    assert time.monotonic() - began < 0.4
    assert destination == A
    assert deserialize_message(payload[16:], SEND.Request).goal_id == request.goal_id
    device.inject(A, 0x402, payload[:8] + serialize_message(SEND.Response(accepted=True)))
    until(future.done, node)
    assert future.result().accepted
    for peer, value in ((B, 99), (A, 42)):
        update = Fibonacci.Impl.FeedbackMessage(
            goal_id=request.goal_id, feedback=Fibonacci.Feedback(sequence=[value]))
        device.inject(peer, 0x410, hashes('/fib', ACTION) + serialize_message(update))
    until(lambda: bool(feedback), node)
    assert [list(update.feedback.sequence) for update in feedback] == [[42]]


def test_action_response_readiness_with_slow_maintenance(setup):
    node, device, start, _ = setup
    executions = []

    def accept(request, response):
        executions.append(request.goal_id)
        response.accepted = True
        return response

    node.create_service(SEND, '/fib/_action/send_goal', accept)
    start('actions', '/fib', ACTION, 'server')
    if not device.initial_server:
        tid, value = device.expect(3, 2000002)
        device.reply(tid, 6, 2000002, value)
    device.register(A, {})
    slow_maintenance(node)
    began = time.monotonic()
    request = SEND.Request(goal_id=goal_id(1))
    body = hashes('/fib', ACTION) + serialize_message(request)
    device.inject(A, 0x401, bytes([1]) * 8 + body)
    until(lambda: bool(executions), node)
    _, destination, payload = device.outgoing(0x402)
    assert time.monotonic() - began < 0.4
    assert executions == [request.goal_id] and destination == A
    assert deserialize_message(payload[8:], SEND.Response).accepted
