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
from concurrent.futures import ThreadPoolExecutor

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

    def radio_event(self, function, timeout=2):
        deadline = time.monotonic() + timeout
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
        assert struct.unpack('<H6sHH', info[2]) == (1, mac_a, 1470, 17)
        assert a.command(2, 2000001)[2] == mac_b
        # Reject a host request with the wrong scope before radio submission.
        frame = radio(0x301, mac_a, b'12345678' + bytes(8), scope=456)
        assert a.send(mac_b, frame)[2] == b'\x03'
        # Keep B alive but disable its scope, ensuring ACKs cannot arrive.
        b.command(3, 2000002, struct.pack('<BBH', 0, 3, 456))
        frame = radio(0x301, mac_a, b'12345678' + bytes(8))
        assert a.send(mac_b, frame)[2] == b'\x00'
        assert a.event(2000005) == mac_b + b'12345678' + b'\x00'
        peer = a.command(2, 2000015)[2]
        mac, rssi, verdict, age, failures = struct.unpack('<6sbBII', peer)
        assert (mac, rssi, verdict, failures) == (mac_b, -40, 0, 1)
        assert age < 5000
        assert a.send(mac_b, radio(0x202, mac_a, bytes(16)))[2] == b'\x00'
        time.sleep(0.1)
        assert struct.unpack('<6sbBII', a.command(2, 2000015)[2])[-1] == 2
        value = struct.pack('<BBH', 0, 3, 123)
        assert a.command(3, 2000002, value)[2] == value
        assert a.command(2, 2000002)[2] == value


def check_peer_capacity(host):
    peers = [bytes((2, 0, 0, 1, 0, i)) for i in range(18)]
    for mac in peers[:17]:
        assert host.command(4, 2000001, mac) == (7, 2000001, mac)
    assert host.command(4, 2000001, peers[-1]) == (6, 0, b'\x0b')
    assert host.command(2, 2000001)[2] == b''.join(peers[:17])
    assert host.command(5, 2000001, peers[0]) == (8, 2000001, peers[0])
    assert host.command(4, 2000001, peers[-1]) == (7, 2000001, peers[-1])


def test_peer_capacity():
    with hosts() as pair:
        check_peer_capacity(pair[0])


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


def test_discovered_topic_fanout_delivers_once_without_echo():
    with hosts(count=3) as network:
        publisher, *subscribers = network
        for host in network:
            config = struct.pack('<BBH', 1, 3, 123)
            if host in subscribers:
                config += struct.pack('<BII', 0, 10, 20)
            assert host.command(3, 2000002, config) == (6, 2000002, config)

        endpoint = struct.pack('>BII', 0, 10, 20)
        deadline = time.monotonic() + 3
        while True:
            command, prop, routes = publisher.command(2, 2000009, endpoint)
            assert (command, prop) == (6, 2000009)
            if routes[0] == len(subscribers):
                break
            assert time.monotonic() < deadline, 'Missing subscriber routes'
            time.sleep(0.02)

        payload = b'sample01' + endpoint[1:] + b'hello'
        frame = radio(0x202, bytes.fromhex('020000000001'), payload)
        routed = struct.pack('<IH', 0, len(frame)) + frame
        assert publisher.command(3, 2000006, routed) == (6, 0, b'\0')
        for host in subscribers:
            assert host.radio_event(0x202) == frame
        for host in network:
            with pytest.raises(TimeoutError):
                host.radio_event(0x202, timeout=0.1)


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


def assert_udp_frame(sock, frame):
    sock.settimeout(1)
    assert sock.recv(2048) == frame


def assert_udp_silent(sock):
    sock.settimeout(0.08)
    with pytest.raises(TimeoutError):
        sock.recv(2048)


def live_peer_endpoint(sock):
    return '127.0.0.1:' + str(sock.getsockname()[1])


def endpoint_bytes(sock):
    address, port = sock.getsockname()
    return socket.inet_aton(address) + struct.pack('>H', port)


def edit_live_peer(host, operation, sock, status=0):
    assert host.command(3, 2000013, bytes([operation]) + endpoint_bytes(sock)) == (6, 0, bytes([status]))


def send_sequence(sock, frames, destination):
    for frame in frames:
        sock.sendto(frame, destination)
        time.sleep(0.01)


def edit_during_traffic(host, peers, local_address, retained_mac, removed_mac, routes):
    retained, removed, added = peers
    ids = [struct.pack(">II", 1, i) for i in range(25)]
    frames = [radio(0x202, retained_mac, sample_id + bytes(8)) for sample_id in ids]
    with ThreadPoolExecutor(max_workers=1) as executor:
        sending = executor.submit(send_sequence, retained, frames, local_address)
        first = host.event(2000006)
        edit_live_peer(host, 1, added)
        edit_live_peer(host, 2, removed)
        assert host.event(2000010) == routes[removed_mac] + removed_mac
        assert not sending.done()
        samples = [first] + [host.event(2000006) for _ in frames[1:]]
        sending.result()
    assert [sample[19:] for sample in samples] == frames
    assert all(sample[:4] == routes[retained_mac] for sample in samples)
    for sample_id in ids:
        assert_udp_frame(retained, radio(0x503, bytes((2, 0, 0, 0, 0, 1)), sample_id))


def finish_exchange_after_peer_edits(host, retained, other, local_address, operation):
    local = bytes((2, 0, 0, 0, 0, 1))
    remote = bytes((2, 0, 0, 0, 0, 2))
    request_id = struct.pack('>II', 2, operation)
    request = radio(operation, local, request_id + bytes(8))
    assert host.send(remote, request) == (6, 0, b'\x00')
    assert_udp_frame(retained, request)
    edit_live_peer(host, 1, other)
    edit_live_peer(host, 2, other)
    # Leave the first request unacknowledged so the pending exchange must
    # survive both edits and retry to the retained endpoint.
    assert_udp_frame(retained, request)
    retained.sendto(radio(0x501, remote, request_id), local_address)
    reply = radio(operation + 1, remote, request_id + b'result')
    retained.sendto(reply, local_address)
    assert host.event(2000006)[19:] == reply
    assert_udp_frame(retained, radio(0x502, local, request_id))


def exercise_live_edit(host, peers, local_address):
    retained, removed, added = peers
    mac_local, mac_retained, mac_removed, mac_added = [
        bytes((2, 0, 0, 0, 0, index)) for index in range(1, 5)]
    assert host.command(3, 2000007, struct.pack('<IB', 5000, 1))[:2] == (6, 2000007)
    assert host.command(3, 2000002, struct.pack('<BBH', 0, 3, 123))[:2] == (6, 2000002)
    advertisement = b'{"topics":[],"services":[],"actions":[]}'
    for sock, mac in ((retained, mac_retained), (removed, mac_removed)):
        sock.sendto(radio(0x101, mac, advertisement), local_address)
    retained_route = host.event(2000006)
    removed_route = host.event(2000006)
    routes = {info[4:10]: info[:4] for info in (retained_route, removed_route)}
    assert set(routes) == {mac_retained, mac_removed}

    edit_live_peer(host, 3, added, status=3)
    broadcast = radio(0x101, mac_local, advertisement)
    assert host.send(bytes([255]) * 6, broadcast) == (6, 0, b'\x00')
    assert_udp_frame(retained, broadcast)
    assert_udp_frame(removed, broadcast)
    assert_udp_silent(added)

    edit_during_traffic(host, peers, local_address, mac_retained, mac_removed, routes)

    unicast = radio(0x201, mac_local, b'retained-without-rediscovery')
    assert host.send(mac_retained, unicast) == (6, 0, b'\x00')
    assert_udp_frame(retained, unicast)
    assert host.send(mac_removed, unicast) == (6, 0, b'\x0d')

    removed.sendto(radio(0x101, mac_removed, advertisement), local_address)
    retained.sendto(radio(0x101, mac_retained, advertisement), local_address)
    added.sendto(radio(0x101, mac_added, advertisement), local_address)
    received = [host.event(2000006) for _ in range(2)]
    assert {info[4:10] for info in received} == {mac_retained, mac_added}
    assert next(info[:4] for info in received if info[4:10] == mac_retained) == routes[mac_retained]
    assert host.send(mac_added, unicast) == (6, 0, b'\x00')
    assert_udp_frame(added, unicast)
    assert host.send(bytes([255]) * 6, broadcast) == (6, 0, b'\x00')
    for peer in (retained, added):
        assert_udp_frame(peer, broadcast)
    assert_udp_silent(removed)
    edit_live_peer(host, 2, retained)
    edit_live_peer(host, 2, added)
    assert {host.event(2000010)[4:] for _ in range(2)} == {mac_retained, mac_added}
    assert host.send(bytes([255]) * 6, broadcast) == (6, 0, b'\x00')
    assert_udp_silent(retained)
    assert_udp_silent(added)

    transport_peers = 2000013
    edit_live_peer(host, 1, retained)
    edit_live_peer(host, 1, added)
    _, prop, page = host.command(2, transport_peers)
    assert prop == transport_peers
    assert page[4:] == struct.pack('<I', 2) + endpoint_bytes(retained) + endpoint_bytes(added)
    edit_live_peer(host, 1, retained)
    edit_live_peer(host, 2, removed)
    assert host.command(2, transport_peers) == (6, transport_peers, page)
    retained.sendto(radio(0x101, mac_retained, advertisement), local_address)
    restored_route = host.event(2000006)[:4]
    assert restored_route != routes[mac_retained]
    edit_live_peer(host, 2, added)
    assert host.command(2, transport_peers, page[:4] + bytes(4)) == (6, 0, b'\x0c')
    assert host.send(mac_retained, unicast) == (6, 0, b'\x00')
    assert_udp_frame(retained, unicast)
    assert_udp_silent(added)
    for operation in (0x301, 0x401, 0x403, 0x405):
        finish_exchange_after_peer_edits(host, retained, added, local_address, operation)


@pytest.fixture
def live_radio(tmp_path, request):
    with contextlib.ExitStack() as stack:
        local, *peers = [stack.enter_context(socket.socket(socket.AF_INET, socket.SOCK_DGRAM))
                         for _ in range(4)]
        for sock in (local, *peers):
            sock.bind(('127.0.0.1', 0))
        local_address = local.getsockname()
        bind = getattr(request, 'param', local_address[0])
        settings = ('mac: "02:00:00:00:00:01"\n'
                    f'bind: "{bind}:{local_address[1]}"\n')
        local.close()
        config = tmp_path / 'live.yaml'
        config.write_text(settings + 'peers: ' + json.dumps([live_peer_endpoint(p) for p in peers[:2]]) + '\n')
        process = subprocess.Popen([os.environ['UDP_NOW_BINARY'], str(config)],
                                   stdout=subprocess.PIPE, stderr=subprocess.PIPE, text=True)
        stack.callback(stop, process)
        assert select.select([process.stdout], [], [], 3)[0]
        host = Host(process.stdout.readline().strip())
        stack.callback(host.port.close)
        yield host, peers, local_address


def test_edit_udp_peers_keeps_existing_pty_and_routes(live_radio):
    exercise_live_edit(*live_radio)


def check_radio_destinations(host, local, remote):
    broadcast = bytes([255]) * 6
    invalid = (6, 0, b'\x03')
    for code in (0x201, 0x202, 0x301, 0x302, 0x401, 0x402, 0x403, 0x404, 0x405, 0x406,
                 0x410, 0x411, 0x412, 0x501, 0x502, 0x503, 0xffff):
        assert host.send(broadcast, radio(code, local, bytes(32))) == invalid
    for code in (0x101, 0x407, 0xffff):
        wire = radio(code, local, b'{"topics":[]}')
        assert host.send(remote, wire) == invalid
        assert host.command(3, 2000006, struct.pack('<IH', 1, len(wire)) + wire) == invalid


@pytest.mark.parametrize('live_radio', ['0.0.0.0'], indirect=True)
def test_ip_broadcast_cannot_deliver_topic(live_radio):
    host, (peer, _, _), address = live_radio
    peer.setsockopt(socket.SOL_SOCKET, socket.SO_BROADCAST, 1)
    remote = bytes.fromhex('020000000002')
    wire = radio(0x201, remote, bytes(8), 0)
    peer.sendto(wire, ('127.255.255.255', address[1]))
    with pytest.raises(TimeoutError):
        host.event(2000004, timeout=0.1)
    assert struct.unpack_from('<I', host.command(2, 2000003)[2], 21)[0] == 1
    peer.sendto(wire, address)
    assert host.radio_event(0x201) == wire


def test_radio_destinations(live_radio):
    host, (peer, other, _), address = live_radio
    local = bytes.fromhex('020000000001')
    remote = bytes.fromhex('020000000002')
    assert host.command(3, 2000002, struct.pack('<BBH', 0, 3, 123))[:2] == (6, 2000002)
    peer.sendto(radio(0x101, remote, b'{"topics":[]}'), address)
    host.radio_event(0x101)
    check_radio_destinations(host, local, remote)
    assert_udp_silent(peer)
    assert_udp_silent(other)
    # An undefined function cannot change an existing MAC-to-IP route.
    other.sendto(radio(0x407, remote, bytes(32)), address)
    with pytest.raises(TimeoutError):
        host.event(2000004, timeout=0.1)
    assert struct.unpack_from('<I', host.command(2, 2000003)[2], 21)[0] == 1
    valid = radio(0x201, local, bytes(8))
    assert host.send(remote, valid) == (6, 0, b'\0')
    assert_udp_frame(peer, valid)


def test_feedback_retries_and_duplicate_acks(live_radio):
    host, (peer, other, _), address = live_radio
    local = bytes.fromhex('020000000001')
    remote = bytes.fromhex('020000000002')
    assert host.command(2, 2000006) == (6, 2000006, b'\x04')
    assert host.command(3, 2000007, struct.pack('<IB', 5000, 1))[:2] == (6, 2000007)
    assert host.command(3, 2000002, struct.pack('<BBH', 0, 3, 123))[:2] == (6, 2000002)
    peer.sendto(radio(0x101, remote, b'{"topics":[]}'), address)
    handle = host.event(2000006)[:4]
    sample = struct.pack('>IIII', 1, 2, 3, 4) + b'\x00\x01\x00\x00' + bytes(range(16)) + bytes(4)
    frame = radio(0x412, local, sample)
    assert host.command(3, 2000006, handle + struct.pack('<H', len(frame)) + frame) == (6, 0, b'\0')
    for _ in range(3):  # Withhold every ACK.
        assert_udp_frame(peer, frame)
    assert_udp_silent(peer)
    assert_udp_silent(other)
    incoming = radio(0x412, remote, sample)
    for _ in range(2):
        peer.sendto(incoming, address)
        assert_udp_frame(peer, radio(0x503, local, sample[:8]))
    assert host.event(2000006)[19:] == incoming
    with pytest.raises(TimeoutError):
        host.event(2000006, timeout=0.1)


def test_removed_protocol_is_rejected(tmp_path):
    config = tmp_path / 'unsupported.yaml'
    config.write_text('protocol: legacy\nmac: "02:00:00:00:00:01"\nbind: "127.0.0.1:47001"\n')
    result = subprocess.run([os.environ['UDP_NOW_BINARY'], str(config)], timeout=3,
                            capture_output=True, text=True)
    assert result.returncode != 0
    assert 'Expected protocol: spinel' in result.stderr
