"""Exercise deferred USB management services without attached hardware."""
import contextlib
import os
import json
from types import SimpleNamespace
from pathlib import Path
import pty
import select
import socket
import struct
import subprocess
import time

import pytest
import rclpy
from example_interfaces.srv import AddTwoInts
from rclpy.callback_groups import MutuallyExclusiveCallbackGroup
from rclpy.task import Future
from std_srvs.srv import SetBool, Trigger
from rcl_interfaces.msg import Parameter, ParameterType, ParameterValue
from rcl_interfaces.srv import SetParametersAtomically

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
            '-p', 'fleet_key_dir:=' + str(tmp_path / 'keys'),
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


def key_request(path):
    value = ParameterValue(type=ParameterType.PARAMETER_STRING, string_value=str(path))
    return SetParametersAtomically.Request(parameters=[Parameter(name='path', value=value)])


def test_temporary_key_is_explicit_and_checked(usb):
    node, radio, _, _, root, _ = usb
    client = node.create_client(SetParametersAtomically, '/espnow_driver/reload_fleet_key')
    assert client.wait_for_service(timeout_sec=2)
    keys = root / 'keys'
    keys.mkdir()
    outside = root / 'outside.key'
    outside.write_bytes(os.urandom(32))
    (keys / 'link.key').symlink_to(outside)
    for invalid in ['', outside, '../outside.key', 'sub/file.key', keys / '..' / 'outside.key']:
        result = response(node, client.call_async(key_request(invalid))).result
        assert not result.successful
    for name, mode, size, status_code in [
            ('unsupported', None, 32, 2), ('short', 0, 31, 3), ('long', 0, 33, 3),
            ('link.key', 0, None, 3), ('busy', 0, 32, 12),
            ('a.key', 0, 32, 0), (keys / 'b.key', 1, 32, 0)]:
        key = os.urandom(size or 32)
        if size:
            (keys / name).write_bytes(key)
        future = client.call_async(key_request(name))
        tid, payload = radio.expect(2, 2000014)
        assert not payload
        if mode is None:
            radio.reply(tid, 6, 0, bytes([status_code]))
        else:
            radio.reply(tid, 6, 2000014, bytes([mode]))
            if size == 32:
                tid, payload = radio.expect(3, 2000014)
                assert payload == key
                radio.reply(tid, 6, 0, bytes([status_code]))
        result = response(node, future).result
        assert result.successful == (status_code == 0)
        assert key.hex() not in result.reason


def test_peer_state(usb):
    node, radio, _, _, _, _ = usb
    client = node.create_client(Trigger, '/espnow_driver/get_peer_state')
    assert client.wait_for_service(timeout_sec=2)

    def query(data, prop=2000015):
        future = client.call_async(Trigger.Request())
        tid, payload = radio.expect(2, 2000015)
        assert not payload
        radio.reply(tid, 6, prop, data)
        return response(node, future)

    assert not query(b'\x02', 0).success
    assert not query(b'bad').success
    assert not query(bytes(7) + b'\x03' + bytes(8)).success
    assert json.loads(query(b'').message) == {'peers': []}
    data = b''.join(struct.pack('<6sbBII', bytes([2, 0, 0, 0, 0, i]), -60 + i, i, 500 + i, i)
                    for i in range(3))
    result = query(data)
    assert result.success
    assert json.loads(result.message)['peers'] == [
        dict(mac=f'02:00:00:00:00:0{i}', rssi=-60 + i, key_status=label,
             last_seen_ms_ago=500 + i, ack_timeouts=i)
        for i, label in enumerate(['unknown', 'matched', 'mismatched'])]


def test_transport_peer_services_forward_management_over_spinel(usb):
    node, radio, _, _, _, _ = usb
    listing = node.create_client(Trigger, '/espnow_driver/get_transport_peers')
    editing = node.create_client(SetParametersAtomically, '/espnow_driver/edit_transport_peers')
    assert listing.wait_for_service(timeout_sec=2) and editing.wait_for_service(timeout_sec=2)
    endpoint = b'\xc0\xa8\x14\x1e' + struct.pack('>H', 47002)
    operation = listing.call_async(Trigger.Request())
    tid, query = radio.expect(2, 2000013)
    assert query == b''
    radio.reply(tid, 6, 2000013, struct.pack('<II', 5, 129) + endpoint * 128)
    tid, query = radio.expect(2, 2000013)
    assert query == struct.pack('<II', 5, 128)
    radio.reply(tid, 6, 2000013, struct.pack('<II', 5, 129) + endpoint)
    result = response(node, operation)
    assert result.success and json.loads(result.message)['peers'] == ['192.168.20.30:47002'] * 129

    for name, op in (('add', 1), ('remove', 2)):
        parameter = Parameter(name=name, value=ParameterValue(
            type=ParameterType.PARAMETER_STRING, string_value='192.168.20.30:47002'))
        operation = editing.call_async(SetParametersAtomically.Request(parameters=[parameter]))
        tid, payload = radio.expect(3, 2000013)
        assert payload == bytes([op]) + endpoint
        radio.reply(tid, 6, 0, b'\x00')
        assert response(node, operation).result.successful


def test_transport_peer_service_reports_unsupported_property(usb):
    node, radio, _, _, _, _ = usb
    listing = node.create_client(Trigger, '/espnow_driver/get_transport_peers')
    assert listing.wait_for_service(timeout_sec=2)
    operation = listing.call_async(Trigger.Request())
    tid, _ = radio.expect(2, 2000013)
    radio.reply(tid, 6, 0, b'\x02')
    result = response(node, operation)
    assert not result.success and 'does not support' in result.message


def test_transport_peer_services_update_a_running_udp_now(tmp_path):
    with contextlib.ExitStack() as cleanup:
        sockets = [cleanup.enter_context(socket.socket(socket.AF_INET, socket.SOCK_DGRAM))
                   for _ in range(3)]
        for sock in sockets:
            sock.bind(('127.0.0.1', 0))
        local, retained, added = ['127.0.0.1:' + str(sock.getsockname()[1]) for sock in sockets]
        sockets[0].close()
        sockets[1].close()
        starts = [start_udp_driver(cleanup, tmp_path, index, endpoint, peer)
                  for index, endpoint, peer in ((1, local, retained), (2, retained, local))]
        rclpy.init()
        cleanup.callback(rclpy.shutdown)
        node = rclpy.create_node('live_udp_peer_services')
        cleanup.callback(node.destroy_node)
        port = starts[0][0]
        check_live_peer_services(node, port, retained, added)
        assert all(process.poll() is None for _, *processes in starts for process in processes)


def start_udp_driver(cleanup, path, index, endpoint, peer):
    config = path / f'udp-{index}.yaml'
    config.write_text(f'protocol: spinel\nmac: "02:00:00:00:00:0{index}"\n'
                      f'bind: "{endpoint}"\npeers: ["{peer}"]\n')
    emulator = subprocess.Popen(['/tmp/udp-build/udp-now', str(config)], text=True,
                                stdout=subprocess.PIPE)
    cleanup.callback(stop_test_process, emulator)
    assert select.select([emulator.stdout], [], [], 3)[0]
    port = emulator.stdout.readline().strip()
    role = 'client' if index == 1 else 'server'
    config = path / f'bridge-{index}.yaml'
    config.write_text(f'services: [{{name: sum, type: example_interfaces/srv/AddTwoInts, role: {role}}}]')
    driver = subprocess.Popen(['/tmp/ws/install/bridge_driver/lib/bridge_driver/driver',
                               '--ros-args', '-r', f'__ns:=/side{index}', '-p',
                               f'port:={port}', '-p', f'config_file:={config}'])
    cleanup.callback(stop_test_process, driver)
    return port, emulator, driver


def stop_test_process(process):
    process.terminate()
    process.communicate(timeout=5)


def check_live_peer_services(node, port, retained, added):
    prefix = '/side1/espnow_driver/'
    state = node.create_client(Trigger, prefix + 'get_connection_state')
    listing = node.create_client(Trigger, prefix + 'get_transport_peers')
    editing = node.create_client(SetParametersAtomically, prefix + 'edit_transport_peers')
    proxy = node.create_client(AddTwoInts, '/side1/sum')
    requests = []
    release = Future()

    async def add(request, reply):
        requests.append(request.a)
        await release
        reply.sum = request.a + request.b
        return reply

    group = MutuallyExclusiveCallbackGroup()
    node.create_service(AddTwoInts, '/side2/sum', add, callback_group=group)
    assert all(client.wait_for_service(timeout_sec=8) for client in (state, listing, editing, proxy))
    peers = node.create_client(Trigger, prefix + 'get_peer_state')
    assert peers.wait_for_service(timeout_sec=3)
    reply = response(node, peers.call_async(Trigger.Request()))
    assert reply.success
    peer, = json.loads(reply.message)['peers']
    assert peer['mac'] == '02:00:00:00:00:02'
    assert peer['rssi'] == -40 and peer['key_status'] == 'unknown' and peer['ack_timeouts'] == 0
    old = connection_state(node, state)
    pending = proxy.call_async(AddTwoInts.Request(a=17, b=25))
    try:
        until(lambda: requests == [17], node)
        edit_unrelated_peer(node, listing, editing, retained, added)
        assert not pending.done()
    finally:
        release.set_result(None)
    assert response(node, pending).sum == 42
    assert response(node, proxy.call_async(AddTwoInts.Request(a=19, b=24))).sum == 43
    assert requests == [17, 19]
    current = connection_state(node, state)
    assert current['connected'] and current['port'] == port
    assert current['disconnect_count'] == old['disconnect_count']


def connection_state(node, client):
    return json.loads(response(node, client.call_async(Trigger.Request())).message)


def edit_unrelated_peer(node, listing, editing, retained, added):
    for name, expected in (('add', [retained, added]), ('remove', [retained])):
        parameter = Parameter(name=name, value=ParameterValue(
            type=ParameterType.PARAMETER_STRING, string_value=added))
        request = SetParametersAtomically.Request(parameters=[parameter])
        assert response(node, editing.call_async(request)).result.successful
        result = response(node, listing.call_async(Trigger.Request()))
        assert result.success and json.loads(result.message)['peers'] == expected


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
    tid, _ = radio.expect(3, 2000009)
    radio.reply(tid, 6, 2000009, b'')
    tid, _ = radio.expect(2, 2000006)
    radio.reply(tid, 6, 2000006, b'\x04')
    tid, options = radio.expect(3, 2000007)
    radio.reply(tid, 6, 2000007, options)
    tid, rate = radio.expect(3, 2000012)
    assert rate == struct.pack("<I", 1000)
    radio.reply(tid, 6, 2000012, rate)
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
    tid, _ = radio.expect(3, 2000009)
    assert time.monotonic() - start < 0.15
    radio.reply(tid, 6, 2000009, b'')
    tid, _ = radio.expect(2, 2000006)
    radio.reply(tid, 6, 2000006, b'\x04')
    tid, options = radio.expect(3, 2000007)
    radio.reply(tid, 6, 2000007, options)
    tid, rate = radio.expect(3, 2000012)
    assert rate == struct.pack("<I", 1000)
    radio.reply(tid, 6, 2000012, rate)
    tid, configuration = radio.expect(3, 2000002)
    radio.reply(tid, 6, 2000002, configuration)

    assert set_interval(1000)
    time.sleep(0.08)
    start = time.monotonic()
    radio.reply(0, 6, 2000000, identity)
    tid, _ = radio.expect(3, 2000009)
    assert time.monotonic() - start < 0.15
    radio.reply(tid, 6, 2000009, b'')
    tid, _ = radio.expect(2, 2000006)
    radio.reply(tid, 6, 2000006, b'\x04')
    tid, options = radio.expect(3, 2000007)
    radio.reply(tid, 6, 2000007, options)
    tid, rate = radio.expect(3, 2000012)
    assert rate == struct.pack("<I", 1000)
    radio.reply(tid, 6, 2000012, rate)
    tid, configuration = radio.expect(3, 2000002)
    radio.reply(tid, 6, 2000002, configuration)


def test_high_send_queue_emits_one_warning(usb):
    node, radio, _, _, path, _ = usb
    until(lambda: status(usb).connected, node)
    identity = struct.pack('<H6sHH', 1, bytes([2, 0, 0, 0, 0, 0]), 1470, 20)
    # Each INFO requests NCP synchronization. Withhold replies to fill the
    # normal USB command queue while keeping the serial transport writable.
    for _ in range(54):
        radio.reply(0, 6, 2000000, identity)
    message = 'USB send queue occupancy high'
    until(lambda: message in (path / 'driver.log').read_text(), node, timeout=1)
    assert (path / 'driver.log').read_text().count(message) == 1


def set_rate(usb, value, extra=None):
    from rcl_interfaces.srv import SetParametersAtomically
    from rclpy.parameter import Parameter
    node = usb[0]
    edit = node.create_client(SetParametersAtomically, '/espnow_driver/set_parameters_atomically')
    assert edit.wait_for_service(timeout_sec=3)
    parameters = [Parameter('phy_rate_kbps', value=value).to_parameter_msg()]
    if extra:
        parameters.append(Parameter('maintenance_interval_us', value=extra).to_parameter_msg())
    return response(node, edit.call_async(SetParametersAtomically.Request(parameters=parameters))).result


@pytest.mark.parametrize('rate', [250, 500, 1000, 5500, 6000, 24000])
def test_phy_rate_parameter_service_and_confirmed_state(usb, rate):
    node, radio, *_ = usb
    assert status(usb).applied_phy_rate_kbps == 1000
    assert set_rate(usb, rate).successful
    if rate != 1000:
        tid, value = radio.expect(3, 2000012)
        assert value == struct.pack('<I', rate)
        assert status(usb).applied_phy_rate_kbps == 1000
        radio.reply(tid, 6, 2000012, value)
    until(lambda: status(usb).applied_phy_rate_kbps == rate, node)
    assert status(usb).requested_phy_rate_kbps == rate
    assert status(usb).phy_rate_error == ''


def test_invalid_and_failed_atomic_parameters_do_not_change_radio(usb):
    node, radio, *_ = usb
    for invalid in [0, -1, 3000, 24001, 36000, 48000, 54000, 6.0, '6000']:
        assert not set_rate(usb, invalid).successful
    assert not set_rate(usb, 6000, extra=-1).successful
    time.sleep(.1)
    assert status(usb).requested_phy_rate_kbps == 1000
    assert not select.select([radio.port.fd], [], [], 0)[0]


def test_phy_rate_busy_retry_failure_and_reconnect_replay(usb):
    node, radio, *_ = usb
    assert set_rate(usb, 6000).successful
    tid, value = radio.expect(3, 2000012)
    radio.reply(tid, 6, 0, b'\x0c')
    tid, retry = radio.expect(3, 2000012)
    assert retry == value
    radio.reply(tid, 6, 0, b'\x01')
    until(lambda: bool(status(usb).phy_rate_error), node)
    assert status(usb).applied_phy_rate_kbps == 1000
    radio.reply(0, 6, 0, b'\x01')
    radio.handshake(rate=6000)
    until(lambda: status(usb).applied_phy_rate_kbps == 6000, node)


def test_phy_rate_supersedes_inflight_update(usb):
    node, radio, *_ = usb
    assert set_rate(usb, 6000).successful
    tid, _ = radio.expect(3, 2000012)
    assert set_rate(usb, 250).successful
    until(lambda: status(usb).requested_phy_rate_kbps == 250, node)
    time.sleep(.05)
    radio.reply(tid, 6, 0, b'\x01')
    tid, value = radio.expect(3, 2000012)
    assert value == struct.pack('<I', 250)
    radio.reply(tid, 6, 2000012, value)
    until(lambda: status(usb).applied_phy_rate_kbps == 250, node)
