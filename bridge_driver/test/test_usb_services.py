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
    assert initial.disconnect_count == 0
    assert initial.port_available and not initial.switching
    assert initial.mac == '02:00:00:00:00:00'
    assert initial.bootloader is False and not initial.info_cached
    assert initial.tx_queue_depth == 0 and initial.tx_queue_capacity == 256
    assert not initial.tx_inflight and initial.tx_topic_messages == 0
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


def test_disconnect_counter_persists_after_fast_recovery(usb):
    node, radio, _, _, _, _ = usb
    until(lambda: status(usb).connected, node)
    before = status(usb).disconnect_count
    # An unsolicited error forces recovery before the next state query.
    radio.reply(0, 6, 0, b'\x01')
    radio.handshake()
    until(lambda: status(usb).connected, node)
    current = status(usb)
    assert current.disconnect_count == before + 1
    assert current.last_error == ''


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


def test_maintenance_interval_and_event_driven_usb(usb):
    from rcl_interfaces.srv import GetParameters, SetParametersAtomically
    from rclpy.parameter import Parameter
    node, radio, _, _, _, _ = usb
    until(lambda: status(usb).connected, node)
    read = node.create_client(GetParameters, '/espnow_driver/get_parameters')
    edit = node.create_client(SetParametersAtomically, '/espnow_driver/set_parameters_atomically')
    assert read.wait_for_service(timeout_sec=3)
    assert edit.wait_for_service(timeout_sec=3)
    current = response(node, read.call_async(GetParameters.Request(names=['maintenance_interval_us'])))
    assert current.values[0].integer_value == 1000

    def set_interval(value):
        request = SetParametersAtomically.Request(
            parameters=[Parameter('maintenance_interval_us', value=value).to_parameter_msg()])
        return response(node, edit.call_async(request)).result.successful

    assert set_interval(500000)
    assert not set_interval(0)
    assert not set_interval(-1)
    assert not set_interval(1.5)
    time.sleep(0.08)  # Let the committed parameter event reset the timer.
    identity = struct.pack('<H6sHH', 1, bytes([2, 0, 0, 0, 0, 0]), 1470, 20)
    start = time.monotonic()
    radio.reply(0, 6, 2000000, identity)
    tid, _ = radio.expect(3, 2000001)
    assert time.monotonic() - start < 0.15
    radio.reply(tid, 6, 2000001, b'')

    assert set_interval(1000)
    time.sleep(0.08)
    start = time.monotonic()
    radio.reply(0, 6, 2000000, identity)
    tid, _ = radio.expect(3, 2000001)
    assert time.monotonic() - start < 0.15
    radio.reply(tid, 6, 2000001, b'')


def test_high_send_queue_emits_one_warning(usb):
    node, radio, _, _, path, _ = usb
    until(lambda: status(usb).connected, node)
    identity = struct.pack('<H6sHH', 1, bytes([2, 0, 0, 0, 0, 0]), 1470, 20)
    # Each INFO requests peer reconciliation. Withhold the replies to fill the
    # normal USB command queue while keeping the serial transport writable.
    for _ in range(215):
        radio.reply(0, 6, 2000000, identity)
    message = 'USB send queue occupancy high'
    until(lambda: message in (path / 'driver.log').read_text(), node, timeout=1)
    assert (path / 'driver.log').read_text().count(message) == 1
