"""The driver submits Topics once without selecting or registering destination MACs."""
import os
import pty
import struct
import subprocess
import time

import pytest
import rclpy
from rclpy.serialization import deserialize_message
from std_msgs.msg import String

from test_review_reproductions import A, B, Radio, descriptor, hashes, until

TYPE = 'std_msgs/msg/String'


@pytest.mark.parametrize('supported,count', [(True, 0), (True, 1), (True, 2), (False, 2)])
def test_topic_destination_selection_belongs_to_ncp(tmp_path, supported, count):
    rclpy.init()
    node = rclpy.create_node('topic_batch_test')
    master, slave = pty.openpty()
    device = Radio(master)
    config = tmp_path / 'topics.yaml'
    config.write_text('topics: [{name: /state, type: std_msgs/msg/String, directions: [tx]}]')
    with (tmp_path / 'driver.log').open('w') as log:
        process = subprocess.Popen([
            '/tmp/ws/install/bridge_driver/lib/bridge_driver/driver', '--ros-args',
            '-p', 'port:=' + os.ttyname(slave), '-p', 'config_file:=' + str(config)],
            stdout=log, stderr=log)
    try:
        device.handshake(routed=supported)
        for mac in [A, B][:count]:
            device.register(mac, descriptor('topics', '/state', TYPE))
        publisher = node.create_publisher(String, '/state', 10)
        until(lambda: publisher.get_subscription_count() == 1, node)
        message = String(data='batch|~}' * 100)
        publisher.publish(message)
        if supported:
            check_transfer(device, message)
        else:
            until(lambda: 'ESP-owned routing requires updated' in (tmp_path / 'driver.log').read_text(), node)
            with pytest.raises(TimeoutError):
                device.receive(time.monotonic() + 0.1)
    finally:
        process.terminate()
        process.wait(timeout=5)
        os.close(master)
        os.close(slave)
        node.destroy_node()
        rclpy.shutdown()


def check_transfer(device, message):
    tid, value = device.expect(3, 2000006)
    handle, length = struct.unpack('<IH', value[:6])
    assert handle == 0, 'Driver must ask the NCP to discover recipients'
    wire = value[6:]
    assert len(wire) == length
    assert int.from_bytes(wire[2:4], 'big') == 0x201
    assert wire[12:20] == hashes('/state', TYPE)
    assert deserialize_message(wire[20:-2], String).data == message.data
    device.reply(tid, 6, 0, b'\0')
