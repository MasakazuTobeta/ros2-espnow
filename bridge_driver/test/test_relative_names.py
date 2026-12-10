"""Two namespaced drivers share logical names while ROS endpoints stay distinct."""
import json
import select
import socket
import subprocess
import time

import rclpy
from example_interfaces.srv import AddTwoInts
from std_msgs.msg import String
from std_srvs.srv import Trigger


def wait(node, predicate, timeout=10):
    deadline = time.monotonic() + timeout
    while time.monotonic() < deadline:
        if predicate():
            return
        rclpy.spin_once(node, timeout_sec=0.01)
    raise AssertionError('Timed out waiting for relative-name bridge')


def test_namespaced_topic_and_service(tmp_path):
    rclpy.init()
    node = rclpy.create_node('relative_name_check')
    processes = []
    streams = []
    addresses = []
    for _ in range(2):
        with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as sock:
            sock.bind(('127.0.0.1', 0))
            addresses.append('127.0.0.1:' + str(sock.getsockname()[1]))
    try:
        start_pairs(tmp_path, addresses, processes, streams)
        samples = []
        node.create_subscription(String, '/relative_right/state', lambda msg: samples.append(msg.data), 10)
        publisher = node.create_publisher(String, '/relative_left/state', 10)
        node.create_service(AddTwoInts, '/relative_right/sum',
                            lambda request, response: add(request, response))
        client = node.create_client(AddTwoInts, '/relative_left/sum')
        wait(node, lambda: publisher.get_subscription_count() > 0)
        wait(node, client.service_is_ready)
        publisher.publish(String(data='relative-wire-once'))
        wait(node, lambda: len(samples) > 0)
        future = client.call_async(AddTwoInts.Request(a=5, b=7))
        wait(node, future.done)
        assert future.result().sum == 12
        for _ in range(20):
            publisher.publish(String(data='x' * 2000))
            time.sleep(0.02)
        end = time.monotonic() + 1
        while time.monotonic() < end:
            rclpy.spin_once(node, timeout_sec=0.01)
        assert samples == ['relative-wire-once']
        assert (tmp_path / 'driver0.log').read_text().count('Oversized frame') == 1
        for namespace in ('relative_left', 'relative_right'):
            status = node.create_client(Trigger, '/' + namespace + '/espnow_driver/get_connection_state')
            wait(node, status.service_is_ready)
            future = status.call_async(Trigger.Request())
            wait(node, future.done)
            assert json.loads(future.result().message)['connected']
    finally:
        for process in reversed(processes):
            process.terminate()
            process.wait(timeout=5)
        for stream in streams:
            stream.close()
        for log in tmp_path.glob("driver*.log"):
            print(log.name, log.read_text())
        node.destroy_node()
        rclpy.shutdown()


def add(request, response):
    response.sum = request.a + request.b
    return response


def start_pairs(path, addresses, processes, streams):
    for index, namespace in enumerate(('relative_left', 'relative_right')):
        radio = path / f'radio{index}.yaml'
        radio.write_text(f'protocol: spinel\nmac: "02:00:00:00:00:0{index+1}"\n'
                         f'bind: "{addresses[index]}"\npeers: ["{addresses[1-index]}"]\n')
        process = subprocess.Popen(['/tmp/udp-build/udp-now', str(radio)], stdout=subprocess.PIPE, text=True)
        processes.append(process)
        assert select.select([process.stdout], [], [], 5)[0]
        port = process.stdout.readline().strip()
        config = path / f'bridge{index}.yaml'
        role = 'client' if index == 0 else 'server'
        direction = 'tx' if index == 0 else 'rx'
        config.write_text(f'topics: [{{name: state, type: std_msgs/msg/String, directions: [{direction}]}}]\n'
                          f'services: [{{name: sum, type: example_interfaces/srv/AddTwoInts, role: {role}}}]\n')
        stream = (path / f'driver{index}.log').open('w')
        streams.append(stream)
        processes.append(subprocess.Popen([
            '/tmp/ws/install/bridge_driver/lib/bridge_driver/driver', '--ros-args',
            '-r', '__ns:=/' + namespace, '-p', 'port:=' + port,
            '-p', 'config_file:=' + str(config)], stdout=stream, stderr=stream))
