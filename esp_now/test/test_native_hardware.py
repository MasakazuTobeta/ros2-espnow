"""Two-radio basic requirements, invoked by the root hardware pytest wrapper."""
import contextlib
import json
import os
from pathlib import Path
import struct
import subprocess
import sys
import time
from types import SimpleNamespace

import pytest

sys.path.insert(0, str(Path(__file__).resolve().parents[2] / 'udp_now/test'))
from test_spinel import Host, check_bounded_advertisement_load, check_peer_capacity, check_radio_destinations, hdlc, packed, radio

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
        assert (version, limit, peers) == (1, 1470, 17)
        assert mac.hex(':') == device['mac']
        assert host.command(2, 2000006) == (6, 2000006, b'\x04')
        rate = host.command(2, 2000012)
        assert rate[:2] == (6, 2000012) and len(rate[2]) == 4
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


def set_phy_rate(host, value):
    deadline = time.monotonic() + 2
    while time.monotonic() < deadline:
        result = host.command(3, 2000012, value)
        if result == (6, 2000012, value):
            return
        assert result == (6, 0, b'\x0c'), result
        time.sleep(.01)
    raise TimeoutError('PHY rate remained BUSY')


def restore(host, configuration, peers, discovery, rate):
    disabled = b'\0' + configuration[1:4]
    assert host.command(3, 2000002, disabled) == (6, 2000002, disabled)
    assert host.command(3, 2000001) == (6, 2000001, b'')
    set_phy_rate(host, rate)
    for offset in range(0, len(peers), 6):
        peer = peers[offset:offset + 6]
        assert host.command(4, 2000001, peer) == (7, 2000001, peer)
    assert host.command(3, 2000007, discovery) == (6, 2000007, discovery)
    assert host.command(3, 2000002, configuration) == (6, 2000002, configuration)


@contextlib.contextmanager
def configured_hosts(devices):
    with contextlib.ExitStack() as stack:
        hosts = []
        for device in devices:
            host = Host(device['port'])
            stack.callback(host.port.close)
            configuration = host.command(2, 2000002)[2]
            peers = host.command(2, 2000001)[2]
            discovery = host.command(2, 2000007)[2]
            rate = host.command(2, 2000012)[2]
            stack.callback(restore, host, configuration, peers, discovery, rate)
            host.command(3, 2000002, struct.pack('<BBH', 0, 1, 123))
            host.command(3, 2000001)
            set_phy_rate(host, struct.pack('<I', 1000))
            hosts.append(host)
        yield hosts, [bytes.fromhex(device['mac'].replace(':', '')) for device in devices]


@pytest.fixture
def pair(devices):
    with configured_hosts(devices) as hosts:
        yield hosts


def test_bounded_advertisement_load_with_three_native_peers(devices):
    if os.environ.get('BRIDGE_TEST_ADVERTISEMENT_LOAD') != '1':
        pytest.skip('Enable the RF load check on an isolated bench with dedicated devices')
    used = {device['mac'] for device in devices}
    candidates = json.loads(os.environ.get('ESP_NOW_TEST_DEVICES', '[]'))
    third = next((verified for candidate in candidates if candidate['mac'] not in used
                  if (verified := probe(candidate))), None)
    if third is None:
        pytest.fail('Advertisement load requires three compatible native Spinel radios')
    participants = [*devices, third]
    with configured_hosts(participants) as (radios, macs):
        check_bounded_advertisement_load(radios, macs)
    (EVIDENCE / 'advertisement-load.json').write_text(json.dumps({'devices': participants}))



def test_configurable_phy_rates_and_lr_reception(pair):
    hosts, macs = pair
    source, receiver = hosts
    # Policy is installed before peer registration, then changed on the live peer.
    set_phy_rate(source, struct.pack('<I', 250))
    initial = radio(0x101, macs[0], b'{"topics":[]}')
    assert source.send(bytes([255]) * 6, initial) == (6, 0, b'\0')
    assert receiver.radio_event(0x101) == initial
    assert source.command(4, 2000001, macs[1])[:2] == (7, 2000001)
    assert receiver.command(4, 2000001, macs[0])[:2] == (7, 2000001)
    check_radio_destinations(source, macs[0], macs[1])
    # Keep automatic functional checks independent of high-rate RF margins.
    rates = [250, 500, 1000, 5500, 6000]
    deliveries = 0
    for rate in rates:
        value = struct.pack('<I', rate)
        set_phy_rate(source, value)
        assert source.command(2, 2000012) == (6, 2000012, value)
        for index in range(3):
            wire = radio(0x201, macs[0], struct.pack('<II', rate, index) + bytes(1024))
            assert source.send(macs[1], wire) == (6, 0, b'\0'), (rate, index)
            assert receiver.radio_event(0x201) == wire
            announcement = radio(0x101, macs[0], b'{"topics":[]}')
            assert source.send(bytes([255]) * 6, announcement) == (6, 0, b'\0')
            assert receiver.radio_event(0x101) == announcement
            # Reverse direction stays at 1 Mbps, including when source TX is LR.
            reverse = radio(0x201, macs[1], struct.pack('<II', rate, index))
            assert receiver.send(macs[0], reverse) == (6, 0, b'\0')
            assert source.radio_event(0x201) == reverse
            deliveries += 3
    assert source.command(3, 2000012, struct.pack('<I', 3000)) == (6, 0, b'\x03')
    assert source.command(2, 2000012)[2] == struct.pack('<I', 6000)
    source.command(3, 2000009)
    assert source.command(2, 2000012)[2] == struct.pack('<I', 6000)
    (EVIDENCE / 'phy-rates.json').write_text(json.dumps(dict(
        rates_kbps=rates, deliveries=deliveries, asymmetric_rates=True,
        policy_before_peer=True, broadcast_before_peer=True,
        common_broadcast_unicast_policy=True, invalid_rejected=True, purge_preserves_rate=True)))


def radio_counts(host):
    _, _, _, sent, failed, received, dropped, _ = struct.unpack('<BHH5I', host.command(2, 2000003)[2])
    return sent + failed, received, dropped


def test_feedback_replay_and_retry_limit(pair):
    (sender, receiver), (source, target) = pair
    assert sender.command(4, 2000001, target)[:2] == (7, 2000001)
    assert receiver.command(4, 2000001, source)[:2] == (7, 2000001)
    prefix = os.urandom(4) + struct.pack('>III', 1, 10, 20)
    body = b'\x00\x01\x00\x00' + os.urandom(16) + bytes(4)
    wire = radio(0x412, source, prefix + body)
    _, received, _ = radio_counts(sender)
    for attempt in (1, 2):
        assert sender.send(target, wire) == (6, 0, b'\0')
        if attempt == 1:
            assert receiver.radio_event(0x412) == wire
        time.sleep(0.06)
        assert radio_counts(sender)[1] >= received + attempt
    with pytest.raises(TimeoutError):
        receiver.event(2000004, timeout=0.1)

    # Keep the same RF channel. A different scope suppresses application ACKs.
    config = struct.pack('<BBH', 0, 1, 124)
    assert receiver.command(3, 2000002, config) == (6, 2000002, config)
    before = radio_counts(sender)
    fresh = radio(0x412, source, prefix[:4] + struct.pack('>I', 2) + prefix[8:] + body)
    assert sender.send(target, fresh) == (6, 0, b'\0')
    time.sleep(0.15)
    after = radio_counts(sender)
    delta = [end - start for start, end in zip(before, after)]
    (EVIDENCE / 'feedback.json').write_text(json.dumps(dict(
        replay_deliveries=1, missing_ack_attempts=delta[0], received=delta[1], drops=delta[2])))
    assert delta == [3, 0, 1]
    with pytest.raises(TimeoutError):
        receiver.event(2000004, timeout=0.1)


def test_maximum_escaped_frame(pair):
    hosts, macs = pair
    assert hosts[0].command(4, 2000001, macs[1])[:2] == (7, 2000001)
    assert hosts[1].command(4, 2000001, macs[0])[:2] == (7, 2000001)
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


def test_encrypted_peer_capacity(pair):
    hosts, _ = pair
    check_peer_capacity(hosts[0])


def test_peer_key_confirmation(pair):
    hosts, macs = pair
    for host in hosts:
        if host.command(2, 2000015) == (6, 0, b'\x02'):
            pytest.skip('Firmware predates peer diagnostics')
        host.command(3, 2000002, struct.pack('<BBH', 1, 1, 123))
    for i, host in enumerate(hosts):
        deadline = time.monotonic() + 5
        while time.monotonic() < deadline:
            records = struct.iter_unpack('<6sbBII', host.command(2, 2000015)[2])
            if any(mac == macs[1-i] and -110 < rssi < 0 and status == 1 and age < 3000
                   and failures == 0 for mac, rssi, status, age, failures in records):
                break
            time.sleep(0.1)
        else:
            pytest.fail('No recent matching fleet key proof')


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


@pytest.mark.parametrize('rate', [250, 500, 6000])
def test_common_phy_rate_autonomous_discovery(pair, rate):
    hosts, macs = pair
    for host in hosts:
        set_phy_rate(host, struct.pack('<I', rate))
    source_config = struct.pack('<BBH', 1, 1, 123)
    receiver_config = source_config + struct.pack('<BII', 0, 1, 2)
    hosts[0].command(3, 2000002, source_config)
    hosts[1].command(3, 2000002, receiver_config)
    # Both advertisements use the selected PHY, without periodic USB instructions.
    time.sleep(2.3)
    routes = hosts[0].command(2, 2000009, struct.pack('>BII', 0, 1, 2))[2]
    assert routes[0] == 1 and routes[1:7] == macs[1]
    presence = hosts[1].radio_event(0x101)
    assert presence[4:10] == macs[0]
    wire = radio(0x201, macs[0], struct.pack('>II', 1, 2) + struct.pack('<I', rate))
    value = struct.pack('<IH', 0, len(wire)) + wire
    assert hosts[0].command(3, 2000006, value) == (6, 0, b'\0')
    assert hosts[1].radio_event(0x201) == wire
    for host in hosts:
        host.command(3, 2000009)
        assert host.command(2, 2000012)[2] == struct.pack('<I', rate)
    (EVIDENCE / f'common-phy-discovery-{rate}.json').write_text(json.dumps(dict(
        rate_kbps=rate, autonomous_discovery=True, routed_delivery=True,
        purge_preserves_policy=True)))


def test_autonomous_topic_discovery_and_expiry_without_driver(pair):
    hosts, macs = pair
    source, receiver = hosts
    options = struct.pack('<IB', 5000, 0)
    for host in hosts:
        assert host.command(3, 2000007, options) == (6, 2000007, options)
    empty = struct.pack('<BBH', 1, 1, 123)
    descriptor = empty + struct.pack('<BII', 0, 1, 2)
    source.command(3, 2000002, empty)
    receiver.command(3, 2000002, descriptor)
    # No driver process or periodic USB command participates in learning.
    time.sleep(3.2)
    query = struct.pack('>BII', 0, 1, 2)
    routes = source.command(2, 2000009, query)[2]
    assert routes[0] == 1 and routes[1:7] == macs[1]
    wire = radio(0x201, macs[0], struct.pack('>II', 1, 2) + b'auto-route-once')
    value = struct.pack('<IH', 0, len(wire)) + wire
    assert source.command(3, 2000006, value) == (6, 0, b'\0')
    assert receiver.radio_event(0x201) == wire
    receiver.command(3, 2000002, empty)
    time.sleep(5.5)
    assert source.command(2, 2000009, query)[2] == b'\0'
    peers = source.command(2, 2000001)[2]
    assert macs[1] in [peers[index:index + 6] for index in range(0, len(peers), 6)]
    receiver.command(3, 2000002, b'\0' + empty[1:])
    time.sleep(5.5)
    assert source.command(2, 2000001)[2] == b''
    (EVIDENCE / 'autonomous-discovery.json').write_text(json.dumps(dict(
        learned_without_driver=True, routed_delivery=True,
        empty_ad_preserves_host_only=True, stopped_ad_expires_peer=True)))


def test_ros_bridging(devices):
    tool = Path(__file__).resolve().parents[2] / 'bridge_driver/tools/measure_latency.py'
    command = [sys.executable, str(tool), '--ports', *(device['port'] for device in devices),
               '--macs', *(device['mac'] for device in devices), '--output', str(EVIDENCE / 'ros'),
               '--topic-samples', '30', '--service-samples', '5', '--action-samples', '3',
               '--warmup', '3', '--topic-interval', '0.02']
    subprocess.run(command, check=True, timeout=180)


def edit_native_rate(topology, rate):
    from measure_latency import await_future, wait_ready
    from rcl_interfaces.srv import SetParametersAtomically
    from rclpy.parameter import Parameter
    client = topology.runtime.node.create_client(
        SetParametersAtomically, topology.prefix + '/r0/espnow_driver/set_parameters_atomically')
    wait_ready(client.service_is_ready)
    request = SetParametersAtomically.Request(parameters=[
        Parameter('phy_rate_kbps', value=rate).to_parameter_msg()])
    result = await_future(client.call_async(request), 5)[1]
    assert result.result.successful, result.result.reason
    wait_ready(lambda: topology.state()[0]['applied_phy_rate_kbps'] == rate)
    assert topology.state()[1]['applied_phy_rate_kbps'] == 1000


def test_ros_phy_rate_parameter_service(devices):
    sys.path.insert(0, str(Path(__file__).resolve().parents[2] / 'bridge_driver/tools'))
    from measure_topic_fanout import Topology
    output = EVIDENCE / 'ros-rate-changes'
    output.mkdir(exist_ok=True)
    args = SimpleNamespace(output=output, domain=0, warmup=2,
                           ports=[device['port'] for device in devices],
                           macs=[device['mac'] for device in devices])
    topology = Topology(args, 1, 0)
    try:
        topology.start()
        for rate in [6000, 250, 500, 1000]:
            edit_native_rate(topology, rate)
            for profile in ['64:10:8', '1024:5:8']:
                topology.trial(profile, 'bridge')
                topology.trials[-1]['phy_rate_kbps'] = rate
    finally:
        topology.close()
    rows = topology.summary(0)
    assert len(rows) == 8
    for row in rows:
        assert not row['health_issues'], row
        assert row['all_receivers']['missing'] == 0
        assert row['receivers'][0]['duplicates'] == 0
