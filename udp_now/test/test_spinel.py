"""Exercise the shared Spinel core through two PTYs and real UDP sockets."""

import contextlib
import json
import os
from pathlib import Path
import select
import socket
import struct
import subprocess
import tempfile
import time

import pytest
import serial


def packed(value):
    result = bytearray()
    while value >= 128:
        result.append((value & 127) | 128)
        value >>= 7
    result.append(value)
    return bytes(result)


def unpack(data, offset):
    value = 0
    shift = 0
    while True:
        byte = data[offset]
        offset += 1
        value |= (byte & 127) << shift
        if byte < 128:
            return value, offset
        shift += 7


def fcs(data):
    value = 65535
    for byte in data:
        value ^= byte
        for _ in range(8):
            value = (value >> 1) ^ (0x8408 if value & 1 else 0)
    return value


def hdlc(data):
    frame = data + struct.pack('<H', fcs(data) ^ 65535)
    result = bytearray(b'\x7e')
    for byte in frame:
        if byte in (0x7e, 0x7d, 0x11, 0x13, 0xf8):
            result.extend((0x7d, byte ^ 0x20))
        else:
            result.append(byte)
    return bytes(result) + b'\x7e'


def crc(data):
    import binascii
    return binascii.crc_hqx(data, 65535)


def radio(function, mac, payload, scope=123):
    frame = struct.pack('>HH', scope, function) + mac + struct.pack('>H', len(payload)) + payload
    return frame + struct.pack('>H', crc(frame))


class Host:
    def __init__(self, port):
        self.port = serial.Serial(port, timeout=0.05)
        self.buffer = bytearray()
        self.escape = False
        self.events = []

    def receive(self, deadline):
        while time.monotonic() < deadline:
            byte = self.port.read(1)
            if not byte:
                continue
            byte = byte[0]
            if byte == 126:
                result = bytes(self.buffer)
                self.buffer.clear()
                self.escape = False
                if len(result) >= 2 and fcs(result) == 0xf0b8:
                    command, offset = unpack(result, 1)
                    prop, offset = unpack(result, offset)
                    return result[0] & 15, command, prop, result[offset:-2]
            elif self.escape:
                self.buffer.append(byte ^ 32)
                self.escape = False
            elif byte == 125:
                self.escape = True
            else:
                self.buffer.append(byte)
        raise TimeoutError('Spinel response timeout')

    def command(self, command, prop, value=b''):
        self.port.write(hdlc(b'\x81' + packed(command) + packed(prop) + value))
        deadline = time.monotonic() + 2
        while True:
            result = self.receive(deadline)
            if result[0] == 1:
                return result[1:]
            self.events.append(result)

    def event(self, prop, timeout=2):
        deadline = time.monotonic() + timeout
        while True:
            for index, event in enumerate(self.events):
                if event[2] == prop:
                    return self.events.pop(index)[3]
            self.events.append(self.receive(deadline))

    def radio_event(self, function):
        deadline = time.monotonic() + 2
        while time.monotonic() < deadline:
            frame = self.event(2000004, timeout=max(0.01, deadline - time.monotonic()))[15:]
            if struct.unpack('>H', frame[2:4])[0] == function:
                return frame
        raise TimeoutError('Radio operation timeout')

    def send(self, destination, frame):
        return self.command(3, 2000004, destination + struct.pack('<H', len(frame)) + frame)


@contextlib.contextmanager
def hosts(count=2):
    with tempfile.TemporaryDirectory() as directory, contextlib.ExitStack() as stack:
        sockets = [socket.socket(socket.AF_INET, socket.SOCK_DGRAM) for _ in range(count)]
        for sock in sockets:
            stack.callback(sock.close)
            sock.bind(('127.0.0.1', 0))
        addresses = ['127.0.0.1:' + str(sock.getsockname()[1]) for sock in sockets]
        for sock in sockets:
            sock.close()
        result = []
        for index in range(count):
            path = Path(directory) / f'{index}.yaml'
            peers = json.dumps([address for offset, address in enumerate(addresses) if offset != index])
            path.write_text('protocol: spinel\nmac: "02:00:00:00:00:0' + str(index + 1) +
                            '"\nbind: "' + addresses[index] + '"\npeers: ' + peers + '\n')
            process = subprocess.Popen([os.environ['UDP_NOW_BINARY'], str(path)],
                                       stdout=subprocess.PIPE, stderr=subprocess.PIPE,
                                       text=True)
            stack.callback(stop, process)
            assert select.select([process.stdout], [], [], 3)[0]
            host = Host(process.stdout.readline().strip())
            stack.callback(host.port.close)
            result.append(host)
        yield result


def stop(process):
    process.terminate()
    process.communicate(timeout=3)


def configure(pair):
    macs = [bytes.fromhex('020000000001'), bytes.fromhex('020000000002')]
    # One topic, service and action descriptor, little-endian Spinel values.
    descriptors = b''.join(struct.pack('<BII', kind, 10 + kind, 20 + kind)
                           for kind in range(3))
    for host in pair:
        value = struct.pack('<BBH', 1, 3, 123) + descriptors
        assert host.command(3, 2000002, value) == (6, 2000002, value)
    for host in pair:
        frame = host.event(2000004)[15:]
        assert frame[2:4] == b'\x01\x01'
        assert set(json.loads(frame[12:-2])) == {'topics', 'services', 'actions'}
    for index, host in enumerate(pair):
        assert host.command(4, 2000001, macs[1-index])[0] == 7
    return macs


@pytest.mark.parametrize('operation', [0x301, 0x401, 0x403, 0x405])
def test_request_response_transport(operation):
    """Forward each Service/Action operation and suppress duplicate delivery."""
    with hosts() as pair:
        a, b = pair
        mac_a, mac_b = configure(pair)
        request_id = struct.pack('>II', 567, operation)
        payload = request_id + struct.pack('>II', 12, 22) + b'\x00\x7d\x7e\xff'
        frame = radio(operation, mac_a, payload)
        assert a.send(mac_b, frame) == (6, 0, b'\x00')
        assert b.radio_event(operation) == frame
        response = radio(operation + 1, mac_b, request_id + b'confirmed-result')
        assert b.send(mac_a, response) == (6, 0, b'\x00')
        assert a.radio_event(operation + 1) == response
        assert a.send(mac_b, frame) == (6, 0, b'\x00')
        # The duplicate receives an ACK but no repeated request reaches the PTY.
        deadline = time.monotonic() + 0.6
        while time.monotonic() < deadline:
            try:
                event = b.receive(deadline)
                assert event[2] != 2000004 or event[3][15:][2:4] == b'\x01\x01'
            except TimeoutError:
                break


def test_readback_and_timeout():
    """Verify readback, retry exhaustion and advertisement purge."""
    with hosts() as pair:
        a, b = pair
        mac_a, mac_b = configure(pair)
        info = a.command(2, 2000000)
        assert info[2][2:8] == mac_a
        assert a.command(2, 2000001)[2] == mac_b
        # Reject a host request with the wrong scope before radio submission.
        frame = radio(0x301, mac_a, b'12345678' + bytes(8), scope=456)
        assert a.send(mac_b, frame)[2] == b'\x03'
        # Keep B alive but disable its scope, ensuring ACKs cannot arrive.
        b.command(3, 2000002, struct.pack('<BBH', 0, 3, 456))
        frame = radio(0x301, mac_a, b'12345678' + bytes(8))
        assert a.send(mac_b, frame)[2] == b'\x00'
        assert a.event(2000005) == mac_b + b'12345678' + b'\x00'
        value = struct.pack('<BBH', 0, 3, 123)
        assert a.command(3, 2000002, value)[2] == value
        assert a.command(2, 2000002)[2] == value


def test_invalid_configuration_is_atomic():
    """Reject invalid channel and descriptor kind without changing readback."""
    with hosts() as pair:
        a, _ = pair
        configure(pair)
        old = a.command(2, 2000002)[2]
        assert a.command(3, 2000002, bytes([1, 12, 123, 0])) == (6, 0, b'\x03')
        assert a.command(2, 2000002)[2] == old
        assert a.command(3, 2000002, bytes([1, 3, 123, 0, 9]) + bytes(8))[2] == b'\x03'
        assert a.command(2, 2000002)[2] == old


def test_reply_routes_before_sender_advertisement():
    """Learn the return endpoint from a request even before its sender advertises."""
    with hosts() as pair:
        a, b = pair
        mac_a, mac_b = bytes.fromhex('020000000001'), bytes.fromhex('020000000002')
        for host, peer in ((a, mac_b), (b, mac_a)):
            host.command(3, 2000002, struct.pack('<BBH', 0, 3, 123))
            host.command(4, 2000001, peer)
        advertisement = radio(0x101, mac_b, b'{"topics":[],"services":[],"actions":[]}')
        assert b.send(bytes([255]) * 6, advertisement) == (6, 0, b'\x00')
        assert a.radio_event(0x101) == advertisement
        request_id = b'route001'
        request = radio(0x301, mac_a, request_id + bytes(8))
        assert a.send(mac_b, request) == (6, 0, b'\x00')
        assert b.radio_event(0x301) == request
        reply = radio(0x302, mac_b, request_id + b'result')
        assert b.send(mac_a, reply) == (6, 0, b'\x00')
        assert a.radio_event(0x302) == reply


def check_bounded_advertisement_load(hosts, macs):
    """Check that a third peer's repeated announcements leave ordinary traffic usable."""
    announcer, sender, receiver = hosts
    announcer_mac, sender_mac, receiver_mac = macs
    scope = 0x91B4
    config = struct.pack('<BBH', 0, 11, scope)
    for host in hosts:
        assert host.command(3, 2000002, config) == (6, 2000002, config)
    assert sender.command(4, 2000001, receiver_mac) == (7, 2000001, receiver_mac)
    assert receiver.command(4, 2000001, sender_mac) == (7, 2000001, sender_mac)
    broadcast = bytes([255]) * 6
    empty = b'{"topics":[],"services":[],"actions":[]}'
    for source, destination, mac in ((sender, receiver, sender_mac),
                                     (receiver, sender, receiver_mac)):
        wire = radio(0x101, mac, empty, scope)
        assert source.send(broadcast, wire) == (6, 0, b'\0')
        assert destination.radio_event(0x101) == wire

    def check_delivery(index):
        data = radio(0x201, sender_mac, struct.pack('>IIH', 1, 2, index), scope)
        assert sender.send(receiver_mac, data) == (6, 0, b'\0')
        assert receiver.radio_event(0x201) == data
        identity = receiver.command(2, 2000000)
        assert identity[:2] == (6, 2000000) and identity[2][2:8] == receiver_mac

    announcement = radio(0x101, announcer_mac, empty, scope)
    check_delivery(0)
    deadline = time.monotonic() + 8
    for index in range(1, 25):
        assert time.monotonic() < deadline
        assert announcer.send(broadcast, announcement) == (6, 0, b'\0')
        if index % 6 == 0:
            assert receiver.radio_event(0x101) == announcement
            check_delivery(index)
        time.sleep(0.1)
    check_delivery(25)


def test_bounded_advertisement_load_with_three_udp_peers():
    macs = [bytes((2, 0, 0, 0, 0, index)) for index in range(1, 4)]
    with hosts(count=3) as network:
        check_bounded_advertisement_load(network, macs)
