"""Run three emulator processes and actual ROS drivers over PTYs."""

import os
from pathlib import Path
import select
import socket
import subprocess
import tempfile
import time

from common_interface.msg import ByteArray
from communication.driver import CommunicationDriver
import rclpy
from rclpy.executors import SingleThreadedExecutor


def spin_for(executor, duration):
    deadline = time.monotonic() + duration
    while time.monotonic() < deadline:
        executor.spin_once(timeout_sec=0.01)


def reserve_endpoints(sockets):
    """Reserve distinct ports until the complete set has been chosen."""
    for _ in range(3):
        sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        sock.bind(('127.0.0.1', 0))
        sockets.append(sock)
    endpoints = ['127.0.0.1:' + str(s.getsockname()[1]) for s in sockets]
    for sock in sockets:
        sock.close()
    return endpoints


def cleanup(executor, drivers, observers, processes, sockets):
    """Release all test resources even after an assertion failure."""
    for node in drivers + observers:
        executor.remove_node(node)
        if hasattr(node, 'ser'):
            node.ser.close()
        node.destroy_node()
    executor.shutdown()
    rclpy.shutdown()
    for process in processes:
        process.terminate()
        process.communicate(timeout=5)
    for sock in sockets:
        sock.close()


def test_three_drivers():
    """Deliver once to both peers and keep reverse forwarding at zero."""
    binary = os.environ['UDP_NOW_BINARY']
    processes, drivers, observers = [], [], []
    rclpy.init()
    executor = SingleThreadedExecutor()
    sockets = []
    try:
        endpoints = reserve_endpoints(sockets)
        with tempfile.TemporaryDirectory() as directory:
            for index in range(3):
                config = Path(directory) / f'{index}.yaml'
                config.write_text('bind: ' + endpoints[index] + '\npeers: [' +
                                  ', '.join(e for e in endpoints if e != endpoints[index]) +
                                  ']\n')
                process = subprocess.Popen([binary, str(config)], stdout=subprocess.PIPE,
                                           stderr=subprocess.PIPE, text=True)
                processes.append(process)
                assert select.select([process.stdout], [], [], 5)[0], 'PTY startup timeout'
                port = process.stdout.readline().strip()
                assert port.startswith('/dev/pts/'), port
                driver = CommunicationDriver(port=port, cli_args=[
                    "--ros-args", "-r", f"__node:=driver_{index}",
                    "-r", f"/communication/message:=/test_{index}/message",
                    "-r", f"/communication/broadcast:=/test_{index}/broadcast"])
                drivers.append(driver)
                executor.add_node(driver)
            received = [[], [], []]
            publishers = []
            for index in range(3):
                observer = rclpy.create_node(f'observer_{index}')
                observers.append(observer)
                executor.add_node(observer)
                observer.create_subscription(
                    ByteArray, f'/test_{index}/message',
                    lambda msg, i=index: received[i].append(b''.join(msg.bytes)), 10)
                publishers.append(observer.create_publisher(
                    ByteArray, f'/test_{index}/broadcast', 10))
            spin_for(executor, 1)
            assert all(p.get_subscription_count() == 1 for p in publishers)
            for payload in (b'unique-one', bytes(range(256)), b'x' * 1490):
                received[:] = [[], [], []]
                publishers[0].publish(ByteArray(bytes=[bytes([v]) for v in payload]))
                spin_for(executor, 1)
                assert received == [[], [payload], [payload]]
            received[:] = [[], [], []]
            publishers[1].publish(ByteArray(bytes=[b'B']))
            spin_for(executor, 1)
            assert received == [[b'B'], [], [b'B']]
    finally:
        cleanup(executor, drivers, observers, processes, sockets)
