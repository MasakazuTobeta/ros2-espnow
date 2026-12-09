"""Exercise the startup port override with a Linux pseudoterminal."""

import os
import select

from common_interface.msg import ByteArray
from communication.driver import CommunicationDriver
import rclpy


def test_port_override_is_bidirectional():
    """Send and receive through the same configured PTY."""
    master, slave = os.openpty()
    try:
        rclpy.init(args=['--ros-args', '-p', 'port:=' + os.ttyname(slave)])
        try:
            node = CommunicationDriver()
            try:
                os.write(master, b'\x02A\x03')
                assert select.select([node.ser], [], [], 1)[0]
                assert node.receive_message_from_serial() == b'A'
                node.send_message_callback(ByteArray(bytes=[b'B']))
                assert select.select([master], [], [], 1)[0]
                assert os.read(master, 3) == b'\x02B\x03'
            finally:
                node.ser.close()
                node.destroy_node()
        finally:
            rclpy.shutdown()
    finally:
        os.close(slave)
        os.close(master)


def test_fragmented_escape_sequence():
    """Preserve escape state across reads, including escaped delimiters."""
    from communication.driver import add_escape_to_message

    class Input:

        def __init__(self):
            self.data = bytearray()

        @property
        def in_waiting(self):
            return len(self.data)

        def read(self, count):
            data = bytes(self.data[:count])
            del self.data[:count]
            return data

    driver = CommunicationDriver.__new__(CommunicationDriver)
    driver.ser = Input()
    driver.serial_read_buffer = bytearray()
    driver.serial_frame_active = False
    driver.serial_frame_escaped = False
    payload = b'\x02\x03\x1b'
    wire = add_escape_to_message(payload)
    for byte in wire[:-1]:
        driver.ser.data.append(byte)
        assert driver.receive_message_from_serial() is None
    driver.ser.data.append(wire[-1])
    assert driver.receive_message_from_serial() == payload
