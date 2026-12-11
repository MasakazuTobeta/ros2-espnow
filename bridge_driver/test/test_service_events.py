"""Native Service reads must not depend on the maintenance timer."""
import time

from example_interfaces.srv import AddTwoInts
from rcl_interfaces.msg import Parameter, ParameterType, ParameterValue
from rcl_interfaces.srv import SetParameters
from rclpy.serialization import deserialize_message, serialize_message

from test_review_reproductions import A, SUM, descriptor, hashes, setup, until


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
