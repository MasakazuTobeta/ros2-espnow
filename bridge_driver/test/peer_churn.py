"""Exercise driver peer admission and expiry through a scripted Spinel PTY."""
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

    def reply(self, tid, command, prop, value):
        os.write(self.port.fd, hdlc(bytes([0x80 | tid]) + packed(command) + packed(prop) + value))

    def advertise(self, mac, payload):
        domain = os.getenv('ROS_DOMAIN_ID', '0')
        scope = crc(('ros2-espnow-' + domain).encode())
        wire = radio(0x101, mac, json.dumps(payload).encode(), scope)
        self.reply(0, 6, 2000004, mac + bytes([255] * 6 + [216]) + struct.pack('<H', len(wire)) + wire)

    def expect(self, command, prop, timeout=3):
        tid, actual, actual_prop, value = self.receive(time.monotonic() + timeout)
        assert (actual, actual_prop) == (command, prop), (actual, actual_prop, value)
        return tid, value


def check_peers(device, client):
    tid, _ = device.expect(2, 2000000)
    device.reply(tid, 6, 2000000, struct.pack('<H6sHH', 1, bytes(6), 1470, 20))
    tid, _ = device.expect(3, 2000001)
    device.reply(tid, 6, 2000001, b'')
    tid, cfg = device.expect(3, 2000002)
    device.reply(tid, 6, 2000002, cfg)
    peers = [bytes([2, 0, 0, 0, 0, i]) for i in range(21)]
    descriptor = {'services': [{'name_hash': f'{zlib.crc32(b"/sum"):08x}',
                                'type_hash': f'{zlib.crc32(b"example_interfaces/srv/AddTwoInts"):08x}'}]}
    for mac in peers[:-1]:
        device.advertise(mac, {})
        tid, value = device.expect(4, 2000001)
        assert value == mac
        device.reply(tid, 7, 2000001, mac)
    device.advertise(peers[-1], descriptor)
    assert not client.wait_for_service(timeout_sec=0.3), 'Full table exposed an unregistered route'
    removed = set()
    for _ in peers[:-1]:
        tid, mac = device.expect(5, 2000001)
        removed.add(mac)
        device.reply(tid, 8, 2000001, mac)
    assert removed == set(peers[:-1])
    device.advertise(peers[-1], descriptor)
    tid, mac = device.expect(4, 2000001)
    assert mac == peers[-1]
    assert not client.wait_for_service(timeout_sec=0.2), 'Route exposed before INSERTED'
    device.reply(tid, 6, 0, bytes([11]))
    device.advertise(mac, descriptor)
    tid, value = device.expect(4, 2000001)
    assert value == mac
    device.reply(tid, 7, 2000001, mac)
    assert client.wait_for_service(timeout_sec=1), 'Replacement route unavailable'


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
