"""Exercise deferred USB management services without attached hardware."""
import os
import json
from types import SimpleNamespace
from pathlib import Path
import pty
import select
import struct
import subprocess
import time

import pytest
import rclpy
from std_srvs.srv import SetBool, Trigger

from test_review_reproductions import Radio, until


@pytest.fixture
def usb(tmp_path, request):
    rclpy.init()
    node = rclpy.create_node('usb_service_test')
    master, slave = pty.openpty()
    radio = Radio(master)
    config = tmp_path / 'bridge.yaml'
    config.write_text('{}')
    tool = tmp_path / 'esptool test;tool.py'
    # argv is captured to verify that paths are passed without shell parsing.
    tool.write_text('''#!/usr/bin/env python3
from pathlib import Path
import sys, time
root = Path(__file__).parent
(root / 'argv').write_text(repr(sys.argv[1:]))
(root / 'pid').write_text(str(__import__('os').getpid()))
if (root / 'hang').exists():
    time.sleep(60)
time.sleep(0.4)
sys.exit(1 if (root / 'fail').exists() else 0)
''')
    tool.chmod(0o755)
    disconnected = getattr(request, 'param', '') == 'disconnected'
    port = str(tmp_path / 'missing-"device\\name\t') if disconnected else os.ttyname(slave)
    with (tmp_path / 'driver.log').open('w') as log:
        process = subprocess.Popen([
            '/tmp/ws/install/bridge_driver/lib/bridge_driver/driver', '--ros-args',
            '-p', 'port:=' + port, '-p', 'config_file:=' + str(config),
            '-p', 'esptool_path:=' + str(tool), '-p', 'mode_switch_timeout_sec:=2.0'],
            stdout=log, stderr=log)
    try:
        if not disconnected:
            radio.handshake()
        mode = node.create_client(SetBool, '/espnow_driver/set_bootloader')
        state = node.create_client(Trigger, '/espnow_driver/get_connection_state')
        assert mode.wait_for_service(timeout_sec=3)
        assert state.wait_for_service(timeout_sec=3)
        yield node, radio, mode, state, tmp_path, process
    finally:
        process.terminate()
        process.wait(timeout=5)
        os.close(master)
        os.close(slave)
        node.destroy_node()
        rclpy.shutdown()


def response(node, future):
    until(future.done, node, timeout=4)
    return future.result()


def status(usb):
    node, _, _, state, _, _ = usb
    result = response(node, state.call_async(Trigger.Request()))
    assert result.success
    return SimpleNamespace(**json.loads(result.message))


def test_boot_run_and_configuration_replay(usb):
    node, radio, mode, _, path, process = usb
    until(lambda: status(usb).connected, node)
    initial = status(usb)
    assert initial.connected and initial.mode == 'running'
    assert initial.port_available and not initial.switching
    assert initial.mac == '02:00:00:00:00:00'
    assert initial.bootloader is False and not initial.info_cached
    assert (initial.profile_version, initial.radio_payload_limit, initial.peer_limit) == (1, 1470, 20)
    boot = mode.call_async(SetBool.Request(data=True))
    until(lambda: (path / 'argv').exists(), node)
    assert status(usb).switching
    busy = response(node, mode.call_async(SetBool.Request(data=False)))
    assert not busy.success and 'progress' in busy.message
    assert response(node, boot).success
    boot_state = status(usb)
    assert boot_state.mode == 'bootloader' and not boot_state.connected
    assert boot_state.bootloader is True and boot_state.info_cached
    assert not boot_state.switching
    time.sleep(0.3)
    assert not select.select([radio.port.fd], [], [], 0)[0]
    run = mode.call_async(SetBool.Request(data=False))
    until(lambda: status(usb).switching, node)
    # Deferred responses allow the driver to reconnect while the request waits.
    radio.handshake()
    assert response(node, run).success
    assert status(usb).connected
    assert process.poll() is None
    assert 'usb_reset' in (path / 'argv').read_text()
    assert 'hard_reset' in (path / 'argv').read_text()


@pytest.mark.parametrize('failure', ['fail', 'hang', 'missing'])
def test_mode_failure_keeps_status_service_alive(usb, failure):
    node, _, mode, _, path, process = usb
    if failure == 'missing':
        (path / 'esptool test;tool.py').unlink()
    else:
        (path / failure).touch()
    result = response(node, mode.call_async(SetBool.Request(data=True)))
    assert not result.success
    current = status(usb)
    assert not current.connected and not current.switching
    assert current.mode == 'unknown' and current.last_error
    assert current.bootloader is None
    assert process.poll() is None


@pytest.mark.parametrize('usb', ['disconnected'], indirect=True)
def test_status_available_when_started_without_device(usb):
    current = status(usb)
    assert not current.port_available and not current.connected
    assert current.mode == 'disconnected' and current.last_error
    assert usb[-1].poll() is None


def test_run_response_waits_for_configuration_ack(usb):
    node, radio, mode, _, _, _ = usb
    assert response(node, mode.call_async(SetBool.Request(data=True))).success
    future = mode.call_async(SetBool.Request(data=False))
    tid, _ = radio.expect(2, 2000000, timeout=4)
    radio.reply(tid, 6, 2000000, struct.pack('<H6sHH', 1, bytes([2, 0, 0, 0, 0, 0]), 1470, 20))
    tid, _ = radio.expect(3, 2000001)
    radio.reply(tid, 6, 2000001, b'')
    tid, configuration = radio.expect(3, 2000002)
    current = status(usb)
    assert current.switching and not current.connected
    assert not future.done()
    radio.reply(tid, 6, 2000002, configuration)
    assert response(node, future).success
    assert status(usb).connected


def test_run_timeout_keeps_link_paused(usb):
    node, radio, mode, _, _, _ = usb
    assert response(node, mode.call_async(SetBool.Request(data=True))).success
    future = mode.call_async(SetBool.Request(data=False))
    radio.expect(2, 2000000, timeout=4)
    # No identity response. A successful tool exit alone cannot establish RUNNING.
    assert not response(node, future).success
    current = status(usb)
    assert current.mode == 'unknown' and not current.connected
    assert not current.switching and 'timed out' in current.last_error
