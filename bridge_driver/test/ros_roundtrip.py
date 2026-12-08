"""Exercise real ROS topic, service and action APIs on one isolated host."""
import os
import signal
import sys
import time
import threading
import rclpy
from rclpy.action import ActionClient, ActionServer, CancelResponse
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from std_msgs.msg import String
from example_interfaces.srv import AddTwoInts
from action_tutorials_interfaces.action import Fibonacci
from action_msgs.srv import CancelGoal


def wait(future, seconds=20):
    deadline = time.monotonic() + seconds
    while not future.done() and time.monotonic() < deadline:
        time.sleep(0.02)
    assert future.done(), 'ROS future timed out'
    return future.result()


def serve(node):
    group = ReentrantCallbackGroup()
    commands = []
    node.create_subscription(String, '/command', lambda message: commands.append(message.data), 10)
    def sum_response(request, response):
        response.sum = request.a + request.b + len(commands)
        return response
    node.create_service(AddTwoInts, '/sum', sum_response, callback_group=group)
    publisher = node.create_publisher(String, '/state', 10)
    node.create_timer(0.3, lambda: publisher.publish(String(data='remote-server')))
    action = ActionServer(node, Fibonacci, '/fib', execute_callback=execute,
                          cancel_callback=lambda _: CancelResponse.ACCEPT,
                          callback_group=group)
    try:
        while rclpy.ok():
            time.sleep(0.1)
    finally:
        action.destroy()


def add(request, response):
    response.sum = request.a + request.b
    return response


def execute(handle):
    values = [0, 1]
    for _ in range(handle.request.order):
        if handle.is_cancel_requested:
            handle.canceled()
            return Fibonacci.Result(sequence=values)
        values.append(values[-1] + values[-2])
        feedback = Fibonacci.Feedback()
        setattr(feedback, next(iter(feedback.get_fields_and_field_types())), values)
        handle.publish_feedback(feedback)
        time.sleep(0.2)
    handle.succeed()
    return Fibonacci.Result(sequence=values)


def client(node):
    received = []
    node.create_subscription(String, '/state', lambda message: received.append(message.data), 10)
    service = node.create_client(AddTwoInts, '/sum')
    assert service.wait_for_service(timeout_sec=20)
    assert wait(service.call_async(AddTwoInts.Request(a=17, b=25))).sum == 42
    local = []
    node.create_subscription(String, '/command', lambda message: local.append(message.data), 10)
    command = node.create_publisher(String, '/command', 10)
    time.sleep(0.5)
    command.publish(String(data="unique-command"))
    time.sleep(0.6)
    assert wait(service.call_async(AddTwoInts.Request(a=17, b=25))).sum == 43
    assert local == ["unique-command"], "Topic reflected back to the originating host"
    action = ActionClient(node, Fibonacci, '/fib')
    assert action.wait_for_server(timeout_sec=20)
    feedback = []
    goal = wait(action.send_goal_async(Fibonacci.Goal(order=5),
                                      feedback_callback=lambda message: feedback.append(message)))
    assert goal.accepted
    result = wait(goal.get_result_async())
    assert result.status == 4
    assert result.result.sequence[-1] == 8
    assert feedback
    bulk = node.create_client(CancelGoal, '/fib/_action/cancel_goal')
    assert bulk.wait_for_service(timeout_sec=3)
    assert wait(bulk.call_async(CancelGoal.Request())).return_code == 1
    duplicate = wait(action.send_goal_async(Fibonacci.Goal(order=5), goal_uuid=goal.goal_id))
    assert not duplicate.accepted
    cached = node.create_client(Fibonacci.Impl.GetResultService, '/fib/_action/get_result')
    cached_request = Fibonacci.Impl.GetResultService.Request(goal_id=goal.goal_id)
    assert wait(cached.call_async(cached_request)).result.sequence[-1] == 8
    second = wait(action.send_goal_async(Fibonacci.Goal(order=30)))
    assert second.accepted
    time.sleep(0.3)
    cancel = wait(second.cancel_goal_async())
    assert cancel.return_code == 0
    assert wait(second.get_result_async()).status == 5
    check_offline_cache(cached, second.goal_id, service, int(sys.argv[2]))
    assert 'remote-server' in received
    print('PASS: ROS Topic, Service, Action feedback/result/cancel over UDP-NOW', flush=True)


def check_offline_cache(cached, goal_id, service, radio_pid):
    os.kill(radio_pid, signal.SIGTERM)
    deadline = time.monotonic() + 3
    while service.service_is_ready() and time.monotonic() < deadline:
        time.sleep(0.02)
    assert not service.service_is_ready(), 'Service proxy still online after USB loss'
    request = Fibonacci.Impl.GetResultService.Request(goal_id=goal_id)
    assert wait(cached.call_async(request), seconds=2).status == 5
    deadline = time.monotonic() + 6
    while cached.service_is_ready() and time.monotonic() < deadline:
        time.sleep(0.05)
    assert not cached.service_is_ready(), 'Cached Action proxy outlived retention'


def main():
    rclpy.init()
    node = rclpy.create_node('application_' + sys.argv[1])
    executor = MultiThreadedExecutor(num_threads=4)
    executor.add_node(node)
    thread = threading.Thread(target=executor.spin, daemon=True)
    thread.start()
    try:
        serve(node) if sys.argv[1] == 'server' else client(node)
    finally:
        executor.shutdown()
        node.destroy_node()
        rclpy.shutdown()
        thread.join(timeout=3)


if __name__ == '__main__':
    main()
