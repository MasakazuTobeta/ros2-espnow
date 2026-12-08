"""Start the emulator and C++ driver on the same isolated ROS host."""
import os
from pathlib import Path
import select
import subprocess
import sys
import socket
import tempfile
import time


def main():
    side, address, peer = sys.argv[1:]
    peer = socket.gethostbyname(peer)
    with tempfile.TemporaryDirectory() as directory:
        path = Path(directory)
        (path / 'radio.yaml').write_text(
            f'protocol: spinel\nmac: "02:00:00:00:00:0{side}"\n'
            f'bind: "{address}:47000"\npeers: ["{peer}:47000"]\n')
        role = 'client' if side == '1' else 'server'
        (path / 'bridge.yaml').write_text(
            'topics:\n'
            '  - {name: /state, type: std_msgs/msg/String, directions: [' +
            ('rx' if side == '1' else 'tx') + ']}\n'
            '  - {name: /command, type: std_msgs/msg/String, directions: [tx, rx]}\n'
            f'services:\n  - {{name: /sum, type: example_interfaces/srv/AddTwoInts, role: {role}}}\n'
            f'actions:\n  - {{name: /fib, type: action_tutorials_interfaces/action/Fibonacci, role: {role}}}\n')
        radio = subprocess.Popen(['/tmp/udp-build/udp-now', str(path / 'radio.yaml')],
                                 stdout=subprocess.PIPE, text=True)
        driver = None
        try:
            assert select.select([radio.stdout], [], [], 5)[0]
            port = radio.stdout.readline().strip()
            assert port.startswith("/dev/pts/"), "Emulator failed to create a PTY"
            driver = subprocess.Popen([os.environ.get('BRIDGE_BINARY', '/tmp/ws/install/bridge_driver/lib/bridge_driver/driver'),
                                       '--ros-args', '-p', 'port:=' + port, '-p',
                                       'config_file:=' + str(path / 'bridge.yaml'), '-p',
                                       'result_retention_sec:=4.0'])
            result = subprocess.call(['python3', '/src/bridge_driver/test/ros_roundtrip.py',
                                      role, str(radio.pid)])
            if driver.poll() is not None:
                raise RuntimeError('C++ driver exited')
            sys.exit(result)
        finally:
            if driver:
                driver.terminate()
                driver.wait(timeout=5)
            radio.terminate()
            radio.wait(timeout=5)


if __name__ == '__main__':
    main()
