"""Opt-in USB tests for the radio-disabled Spinel firmware.

Run explicitly with BRIDGE_TEST_PORT set to the verified device path.
"""
import importlib.util
import os
from pathlib import Path
import struct
import time

import pytest


source = Path(__file__).resolve().parents[2] / 'udp_now/test/test_spinel.py'
spec = importlib.util.spec_from_file_location('spinel_helpers', source)
helpers = importlib.util.module_from_spec(spec)
spec.loader.exec_module(helpers)


@pytest.fixture
def host():
    port = os.environ.get('BRIDGE_TEST_PORT')
    if not port:
        pytest.skip('Set BRIDGE_TEST_PORT to explicitly authorize serial access')
    connection = helpers.Host(port)
    connection.port.baudrate = 115200
    connection.port.dtr = False
    connection.port.rts = False
    time.sleep(1)
    connection.port.reset_input_buffer()
    yield connection
    connection.port.close()


def test_identity_and_repeated_queries(host):
    result = host.command(2, 2000000)
    assert result[:2] == (6, 2000000)
    assert len(result[2]) == 12
    assert struct.unpack('<H', result[2][:2])[0] == 1
    limit, peers = struct.unpack('<HH', result[2][8:])
    assert limit == 1470 and peers in (19, 20)
    for _ in range(100):
        assert host.command(2, 2000000) == result


def test_configuration_and_atomic_rejection(host):
    old = host.command(2, 2000002)[2]
    try:
        value = struct.pack('<BBHBII', 0, 3, 123, 0, 0x7d7e1113, 0xf8000203)
        assert host.command(3, 2000002, value) == (6, 2000002, value)
        assert host.command(2, 2000002)[2] == value
        assert host.command(3, 2000002, bytes([0, 12, 0, 0])) == (6, 0, b'\x03')
        assert host.command(2, 2000002)[2] == value
    finally:
        host.command(3, 2000002, old)


def test_peer_registration_removal_and_purge(host):
    mac = bytes.fromhex('0200007d7ef8')
    host.command(3, 2000001)
    try:
        assert host.command(4, 2000001, mac) == (7, 2000001, mac)
        assert host.command(2, 2000001)[2] == mac
        assert host.command(5, 2000001, mac) == (8, 2000001, mac)
        assert host.command(2, 2000001)[2] == b''
        host.command(4, 2000001, mac)
        assert host.command(3, 2000001) == (6, 2000001, b'')
        assert host.command(2, 2000001)[2] == b''
    finally:
        host.command(3, 2000001)


def test_bad_fcs_overflow_and_fragmentation(host):
    valid = helpers.hdlc(b'\x82' + helpers.packed(2) + helpers.packed(2000000))
    host.port.write(b'\x7e' + bytes(3000) + b'\x7e')
    host.port.write(b'\x7e\x82\x02\x00\x00\x00\x7e')
    for byte in valid:
        host.port.write(bytes([byte]))
        time.sleep(0.001)
    result = host.receive(time.monotonic() + 2)
    assert result[:3] == (2, 6, 2000000)
    assert host.command(2, 2000000)[:2] == (6, 2000000)


def test_invalid_request_and_recovery(host):
    assert host.command(2, 2000000, b'\x00') == (6, 0, b'\x03')
    assert host.command(2, 12345) == (6, 0, b'\x02')
    assert host.command(2, 2000000)[:2] == (6, 2000000)


def test_radio_failure_and_retry_timeout(host):
    """The harness must expose failure and expire reliable requests."""
    old = host.command(2, 2000002)[2]
    peer = bytes.fromhex('020000000001')
    mac = host.command(2, 2000000)[2][2:8]
    try:
        value = struct.pack('<BBH', 0, 1, 123)
        host.command(3, 2000002, value)
        host.command(3, 2000001)
        frame = helpers.radio(0x301, mac, b'12345678' + bytes(8))
        assert host.send(peer, frame) == (6, 0, b'\x0d')
        host.command(4, 2000001, peer)
        assert host.send(peer, frame) == (6, 0, b'\x01')
        assert host.event(2000005) == peer + b'12345678' + b'\x00'
    finally:
        host.command(3, 2000001)
        host.command(3, 2000002, old)


def test_core2_control_line_reset_clears_configuration(host):
    old = host.command(2, 2000002)[2]
    value = struct.pack('<BBH', 0, 7, 456)
    host.command(3, 2000002, value)
    port = host.port.port
    host.port.close()
    reopened = helpers.Host(port)
    reopened.port.baudrate = 115200
    reopened.port.dtr = False
    reopened.port.rts = False
    try:
        time.sleep(1)
        assert reopened.command(2, 2000002)[2] == struct.pack('<BBH', 0, 1, 0)
        assert reopened.command(2, 2000000)[:2] == (6, 2000000)
    finally:
        reopened.command(3, 2000002, old)
        reopened.port.close()
