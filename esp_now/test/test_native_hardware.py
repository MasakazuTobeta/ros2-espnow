"""Two-radio basic requirements, invoked by the root hardware pytest wrapper."""
import contextlib
import json
import os
from pathlib import Path
import struct
import subprocess
import sys
import time

import pytest

sys.path.insert(0, str(Path(__file__).resolve().parents[2] / 'udp_now/test'))
from test_spinel import Host, hdlc, packed, radio

EVIDENCE = Path('/evidence')


def probe(device):
    host = None
    try:
        host = Host(device['port'])
        host.port.dtr = False
        host.port.rts = False
        result = host.command(2, 2000000)
        assert result[:2] == (6, 2000000)
        version, mac, limit, peers = struct.unpack('<H6sHH', result[2])
        assert (version, limit, peers) == (1, 1470, 19)
        assert mac.hex(':') == device['mac']
        return device
    except (AssertionError, OSError, TimeoutError, struct.error):
        return None
    finally:
        if host is not None:
            host.port.close()


@pytest.fixture(scope='session')
def devices():
    candidates = json.loads(os.environ.get('ESP_NOW_TEST_DEVICES', '[]'))
    chosen = []
    for candidate in candidates:
        result = probe(candidate)
        if result:
            chosen.append(result)
        if len(chosen) == 2:
            break
    EVIDENCE.mkdir(parents=True, exist_ok=True)
    (EVIDENCE / 'selection.json').write_text(json.dumps(chosen if len(chosen) == 2 else [], indent=2))
    if len(chosen) != 2:
        pytest.skip('Two native Spinel radio profiles are required')
    return chosen


def restore(host, configuration, peers):
    disabled = b'\0' + configuration[1:4]
    assert host.command(3, 2000002, disabled) == (6, 2000002, disabled)
    assert host.command(3, 2000001) == (6, 2000001, b'')
    for offset in range(0, len(peers), 6):
        peer = peers[offset:offset + 6]
        assert host.command(4, 2000001, peer) == (7, 2000001, peer)
    assert host.command(3, 2000002, configuration) == (6, 2000002, configuration)


@pytest.fixture
def pair(devices):
    with contextlib.ExitStack() as stack:
        hosts = []
        for device in devices:
            host = Host(device['port'])
            stack.callback(host.port.close)
            configuration = host.command(2, 2000002)[2]
            peers = host.command(2, 2000001)[2]
            stack.callback(restore, host, configuration, peers)
            host.command(3, 2000002, struct.pack('<BBH', 0, 1, 123))
            host.command(3, 2000001)
            hosts.append(host)
        yield hosts, [bytes.fromhex(device['mac'].replace(':', '')) for device in devices]


def test_maximum_escaped_frame(pair):
    hosts, macs = pair
    assert hosts[0].command(4, 2000001, macs[1])[:2] == (7, 2000001)
    lengths = []
    for index in range(20):
        payload = struct.pack('<I', index) + bytes([0x7d]) * 1452
        wire = radio(0x201, macs[0], payload)
        value = macs[1] + struct.pack('<H', len(wire)) + wire
        encoded = hdlc(b'\x81' + packed(3) + packed(2000004) + value)
        assert len(wire) == 1470 and len(encoded) > 2048
        assert hosts[0].send(macs[1], wire) == (6, 0, b'\0')
        assert hosts[1].radio_event(0x201) == wire
        lengths.append(len(encoded))
    oversized = radio(0x201, macs[0], bytes([0x7d]) * 1457)
    assert hosts[0].send(macs[1], oversized) == (6, 0, b'\x03')
    assert hosts[0].command(2, 2000000)[:2] == (6, 2000000)
    (EVIDENCE / 'maximum-frame.json').write_text(
        json.dumps(dict(deliveries=20, oversized_rejected=True, usb_lengths=lengths)))


def test_periodic_advertisements(pair):
    hosts, _ = pair
    hosts[0].command(3, 2000002, struct.pack('<BBH', 1, 1, 123))
    times = []
    for _ in range(4):
        hosts[1].radio_event(0x101)
        times.append(time.monotonic())
    gaps = [b - a for a, b in zip(times, times[1:])]
    (EVIDENCE / 'advertisements.json').write_text(json.dumps(gaps))
    assert all(0.85 < gap < 1.15 for gap in gaps)


def test_ros_bridging(devices):
    tool = Path(__file__).resolve().parents[2] / 'bridge_driver/tools/measure_latency.py'
    command = [sys.executable, str(tool), '--ports', *(device['port'] for device in devices),
               '--macs', *(device['mac'] for device in devices), '--output', str(EVIDENCE / 'ros'),
               '--topic-samples', '30', '--service-samples', '5', '--action-samples', '3',
               '--warmup', '3', '--topic-interval', '0.02']
    subprocess.run(command, check=True, timeout=180)
