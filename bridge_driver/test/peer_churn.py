"""Check ROS availability from read-only NCP discovery observations."""
import json
import os
from pathlib import Path
import pty
import select
import struct
import subprocess
import sys
import tempfile
import time
import zlib

import rclpy
from example_interfaces.srv import AddTwoInts

sys.path.insert(0, '/src/udp_now/test')
from test_spinel import Host, crc, hdlc, packed, radio


class Master:
    def __init__(self, fd):
        self.fd = fd

    def read(self, size):
        if select.select([self.fd], [], [], 0.05)[0]:
            return os.read(self.fd, size)
        return b''


class Device(Host):
    def __init__(self, fd):
        self.port = Master(fd)
        self.buffer = bytearray()
        self.escape = False
        self.contexts = {}
        self.descriptors = {}

    def reply(self, tid, command, prop, value):
        os.write(self.port.fd, hdlc(bytes([0x80 | tid]) + packed(command) + packed(prop) + value))

    def handle(self, mac):
        if mac not in self.contexts:
            self.contexts[mac] = len(self.contexts) + 1
        return self.contexts[mac]

    def advertise(self, mac, payload):
        self.descriptors[mac] = payload
        domain = os.getenv('ROS_DOMAIN_ID', '0')
        scope = crc(('ros2-espnow-' + domain).encode())
        wire = radio(0x101, mac, json.dumps(payload).encode(), scope)
        self.reply(0, 6, 2000006, struct.pack("<I", self.handle(mac)) + mac + bytes([255] * 6 + [216]) + struct.pack('<H', len(wire)) + wire)

    def expect(self, command, prop, timeout=3):
        tid, actual, actual_prop, value = self.receive(time.monotonic() + timeout)
        assert (actual, actual_prop) == (command, prop), (actual, actual_prop, value)
        return tid, value


def check_peers(device, client):
    tid, _ = device.expect(2, 2000000)
    device.reply(tid, 6, 2000000, struct.pack('<H6sHH', 1, bytes(6), 1470, 20))
    tid, _ = device.expect(3, 2000009)
    device.reply(tid, 6, 2000009, b'')
    tid, _ = device.expect(2, 2000006)
    device.reply(tid, 6, 2000006, b'\x04')
    tid, options = device.expect(3, 2000007)
    device.reply(tid, 6, 2000007, options)
    tid, rate = device.expect(3, 2000012)
    assert rate == struct.pack("<I", 1000)
    device.reply(tid, 6, 2000012, rate)
    tid, cfg = device.expect(3, 2000002)
    device.reply(tid, 6, 2000002, cfg)
    descriptor = {'services': [{'name_hash': f'{zlib.crc32(b"/sum"):08x}',
                                'type_hash': f'{zlib.crc32(b"example_interfaces/srv/AddTwoInts"):08x}'}]}
    first, second = bytes([2, 0, 0, 0, 0, 1]), bytes([2, 0, 0, 0, 0, 2])
    device.advertise(first, descriptor)
    assert client.wait_for_service(timeout_sec=2), 'One observed server should expose the ROS proxy'
    device.advertise(second, descriptor)
    deadline = time.monotonic() + 1
    while client.service_is_ready() and time.monotonic() < deadline:
        time.sleep(0.05)
    assert not client.service_is_ready(), 'Competing servers should withdraw the ROS proxy'
    deadline = time.monotonic() + 2.5
    while time.monotonic() < deadline:
        device.advertise(first, descriptor)
        time.sleep(0.2)
    assert client.wait_for_service(timeout_sec=1), 'The remaining server should become available'
    try:
        command = device.receive(time.monotonic() + 0.1)
    except TimeoutError:
        return
    raise AssertionError('Driver must not issue peer add/remove commands: ' + repr(command))


def main():
    rclpy.init()
    node = rclpy.create_node('peer_churn_test')
    master, slave = pty.openpty()
    with tempfile.TemporaryDirectory() as directory:
        path = Path(directory) / 'bridge.yaml'
        path.write_text('services: [{name: /sum, type: example_interfaces/srv/AddTwoInts, role: client}]')
        driver = subprocess.Popen(['/tmp/ws/install/bridge_driver/lib/bridge_driver/driver',
                                   '--ros-args', '-p', 'port:=' + os.ttyname(slave), '-p',
                                   'config_file:=' + str(path), '-p', 'discovery_timeout_sec:=2.0'])
        try:
            check_peers(Device(master), node.create_client(AddTwoInts, '/sum'))
        finally:
            driver.terminate()
            driver.wait(timeout=5)
            os.close(master)
            os.close(slave)
            node.destroy_node()
            rclpy.shutdown()


if __name__ == '__main__':
    main()
