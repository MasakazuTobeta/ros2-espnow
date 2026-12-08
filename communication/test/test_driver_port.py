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
