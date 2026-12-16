"""Check latency aggregation and cleanup framing without attached hardware."""
from concurrent.futures import Future
import importlib.util
import os
from pathlib import Path

import pytest

TOOLS = Path(__file__).resolve().parents[1] / 'tools'


def test_radio_statistics_preserve_standard_and_measurement_layouts():
    import struct
    cleanup = module('spinel_cleanup')
    standard = struct.pack('<BHH5I', 1, 2, 3, 4, 5, 6, 7, 8)
    assert cleanup.parse_radio_stats(standard)['rx_drops'] == 8
    assert 'duplicate_capacity' not in cleanup.parse_radio_stats(standard)
    extended = standard + struct.pack('<5IQ', 2048, 1200, 0, 50000, 0, 2**32 + 1)
    parsed = cleanup.parse_radio_stats(extended)
    assert parsed['duplicate_peak'] == 1200
    assert parsed['minimum_free_heap'] == 50000
    assert parsed['uptime_ms'] == 2**32 + 1
    with pytest.raises(ValueError):
        cleanup.parse_radio_stats(extended[:-1])


def module(name):
    spec = importlib.util.spec_from_file_location(name, TOOLS / (name + '.py'))
    loaded = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(loaded)
    return loaded


@pytest.fixture
def latency():
    return module('measure_latency')


def test_nearest_rank_percentile(latency):
    assert latency.quantiles(list(range(1, 21))) == {
        'received': 20, 'median_ms': 10.5, 'p95_ms': 19, 'max_ms': 20}


def test_topic_missing_and_duplicate_are_not_zero_latency(latency):
    rows = {}
    record = dict(route='bridge', metric='topic', start_ns=1000000, id='tag')
    latency.add_record(rows, record, {}, {})
    latency.add_record(rows, record, {('topic', 'tag'): [4000000, 5000000]}, {})
    assert rows['bridge/topic'] == dict(times=[3.0], sent=2, missing=1, duplicates=1)


def test_action_result_timestamp_and_feedback_loss(latency):
    rows = {}
    record = dict(route='bridge', metric='action_total', start_ns=1000000,
                  end_ns=9000000, id='goal', cancel=False)
    events = {('feedback', 'goal'): [2000000], ('result', 'goal'): [6000000]}
    latency.add_record(rows, record, events, {})
    assert rows['bridge/result_delivery']['times'] == [3.0]
    assert rows['bridge/feedback_delivery']['missing'] == 1
    assert rows['bridge/action_total_normal']['times'] == [8.0]


def test_future_timestamp_is_captured_before_wait(latency, monkeypatch):
    future = Future()
    observation = latency.observe_future(future)
    monkeypatch.setattr(latency, 'clock', lambda: 123)
    future.set_result('answer')
    monkeypatch.setattr(latency, 'clock', lambda: 9999999)
    assert latency.await_observation(observation, 1) == (123, 'answer')


def test_comparison_subtracts_medians(latency):
    result = {'direct/topic': {'median_ms': 2}, 'bridge/topic': {'median_ms': 8}}
    assert latency.compare_routes(result)['topic']['added_median_ms'] == 6


def test_cleanup_escaping_crc_and_response():
    cleanup = module('spinel_cleanup')
    assert cleanup.fcs(b'123456789') == 0x6f91
    prefix = b'\x81\x06' + cleanup.packed(2000002)
    payload = b'\x01\x7d\x7e\x01'
    read_fd, write_fd = os.pipe()
    try:
        os.write(write_fd, cleanup.frame(prefix + payload))
        assert cleanup.response(read_fd, prefix) == payload
    finally:
        os.close(read_fd)
        os.close(write_fd)


def test_quality_status_excludes_warmup_failures(latency):
    errors = [{'index': -1}, {'index': 0}]
    result = {'bridge/topic': {'missing': 2, 'duplicates': 1}}
    assert latency.measurement_status(result, errors) == {
        'failed_trials': 1, 'missing': 2, 'duplicates': 1}


def test_absent_server_timestamps_are_reported_missing(latency):
    rows = {}
    record = dict(route='bridge', metric='action_total', start_ns=1000000,
                  end_ns=9000000, id='goal', cancel=False)
    latency.add_record(rows, record, {}, {})
    assert rows['bridge/feedback_delivery']['missing'] == 1
    assert rows['bridge/result_delivery']['missing'] == 1
    assert not rows['bridge/result_delivery']['times']


def test_baseline_quality_gate_excludes_application_work(latency):
    result = {'direct/topic': {'p95_ms': 15},
              'direct/action_total_normal': {'p95_ms': 1000},
              'bridge/topic': {'p95_ms': 1000}}
    for row in result.values():
        row.update(missing=0, duplicates=0)
    status = latency.measurement_status(result, [], baseline_limit=10)
    assert status['baseline_limit_exceeded'] == 1
    assert latency.baseline_failures(result, 20) == 0


def test_direct_only_needs_no_serial_devices(latency, monkeypatch, tmp_path):
    import sys
    monkeypatch.setattr(sys, 'argv', ['measure', '--direct-only', '--output', str(tmp_path)])
    args = latency.arguments()
    assert args.direct_only
    assert args.ports is None
    assert args.macs is None


def test_service_request_ids_separate_routes_and_warmup(latency):
    from types import SimpleNamespace
    captured = []
    def respond(request):
        captured.append(request.a)
        future = Future()
        future.set_result(SimpleNamespace(sum=request.a + request.b))
        return future
    measurements = latency.Measurements(None, SimpleNamespace(warmup=2, timeout=1))
    client = SimpleNamespace(call_async=respond)
    for route in ('direct', 'bridge'):
        for index in (-2, -1, 0):
            measurements.service_trial(route, index, client)
    direct = [r['id'] for r in measurements.records if r['route'] == 'direct']
    bridge = [r['id'] for r in measurements.records if r['route'] == 'bridge']
    assert set(direct).isdisjoint(bridge)
    assert len(set(captured)) == 6
    assert [r['id'] for r in measurements.records] == captured
    assert [r['warmup'] for r in measurements.records] == [True, True, False] * 2


@pytest.mark.parametrize('direct_count,bridge_count', [(1, 1), (1, 2), (2, 1), (1, 0)])
def test_service_execution_counts_control_run_quality(latency, tmp_path, direct_count, bridge_count):
    import json
    from types import SimpleNamespace
    server = latency.Server.__new__(latency.Server)
    server.events = []
    records = []
    for route, request_id, count in (('direct', 10, direct_count), ('bridge', 11, bridge_count)):
        for _ in range(count):
            server.add(SimpleNamespace(a=request_id, b=1000), SimpleNamespace(sum=0))
        records.append(dict(route=route, metric='service_rtt', index=0, warmup=False,
                            start_ns=1000000, end_ns=4000000, id=request_id))
    # A repeated warm-up execution must not contaminate retained results.
    for _ in range(3):
        server.add(SimpleNamespace(a=9, b=1000), SimpleNamespace(sum=0))
    records.append(dict(route='bridge', metric='service_rtt', index=-1, warmup=True,
                        start_ns=1000000, end_ns=4000000, id=9))
    (tmp_path / 'server-events.json').write_text(json.dumps(server.events))
    args = SimpleNamespace(output=tmp_path, max_direct_p95_ms=10)
    measurements = SimpleNamespace(records=records, feedback=[], errors=[])
    assert latency.summarize(args, measurements) == (direct_count == bridge_count == 1)
    result = json.loads((tmp_path / 'summary.json').read_text())
    status = json.loads((tmp_path / 'status.json').read_text())
    assert result['direct/service_rtt']['duplicates'] == max(0, direct_count - 1)
    assert result['bridge/service_rtt']['duplicates'] == max(0, bridge_count - 1)
    assert status['duplicates'] == max(0, direct_count - 1) + max(0, bridge_count - 1)
    assert status['missing'] == int(bridge_count == 0)
    assert result['direct/service_rtt']['median_ms'] == 3
    if bridge_count:
        assert result['bridge/service_rtt']['median_ms'] == 3
    else:
        assert 'median_ms' not in result['bridge/service_rtt']


@pytest.mark.parametrize('topic_only,service_only,expected', [
    (True, False, ['topics']),
    (False, True, ['services']),
    (False, False, ['topics', 'services', 'actions']),
])
def test_selected_workloads(latency, topic_only, service_only, expected):
    from types import SimpleNamespace
    measurements = latency.Measurements.__new__(latency.Measurements)
    measurements.args = SimpleNamespace(topic_only=topic_only, service_only=service_only)
    calls = []
    for name in ('topics', 'services', 'actions'):
        setattr(measurements, name,
                lambda route, base, name=name: calls.append((name, route, base)))
    measurements.run('bridge', '/test/a')
    assert calls == [(name, 'bridge', '/test/a') for name in expected]


def test_workload_flags_are_mutually_exclusive(latency, monkeypatch, tmp_path):
    import sys
    monkeypatch.setattr(sys, 'argv', ['measure', '--direct-only', '--topic-only',
                                    '--service-only', '--output', str(tmp_path)])
    with pytest.raises(SystemExit):
        latency.arguments()


def test_service_spacing_is_outside_the_timed_trial(latency, monkeypatch):
    from types import SimpleNamespace
    client = SimpleNamespace(service_is_ready=lambda: True)
    node = SimpleNamespace(create_client=lambda *args: client, destroy_client=lambda value: None)
    measurements = latency.Measurements(node, SimpleNamespace(warmup=1, service_samples=2,
                                                              service_interval=0.05))
    events = []
    monkeypatch.setattr(latency, 'wait_ready', lambda predicate: None)
    monkeypatch.setattr(measurements, 'trial', lambda fn, route, index, value: events.append(index))
    monkeypatch.setattr(latency.time, 'sleep', lambda seconds: events.append(seconds))
    measurements.services('bridge', '/test')
    assert events == [-1, 0.05, 0, 0.05, 1, 0.05]


@pytest.mark.parametrize('option', ['--service-interval', '--action-interval'])
@pytest.mark.parametrize('interval', ['-1', 'nan', 'inf'])
def test_invalid_idle_interval(latency, monkeypatch, tmp_path, option, interval):
    import sys
    monkeypatch.setattr(sys, 'argv', ['measure', '--direct-only', option,
                                    interval, '--output', str(tmp_path)])
    with pytest.raises(SystemExit):
        latency.arguments()


def test_action_spacing_is_outside_the_timed_trial(latency, monkeypatch):
    from types import SimpleNamespace
    client = SimpleNamespace(server_is_ready=lambda: True, destroy=lambda: None)
    measurements = latency.Measurements(None, SimpleNamespace(
        warmup=1, action_samples=1, action_interval=0.05))
    events = []
    monkeypatch.setattr(latency, 'ActionClient', lambda *args: client)
    monkeypatch.setattr(latency, 'wait_ready', lambda predicate: None)
    monkeypatch.setattr(measurements, 'trial', lambda fn, route, index, value, cancel:
                        events.append((index, cancel)))
    monkeypatch.setattr(latency.time, 'sleep', events.append)
    measurements.actions('bridge', '/test')
    assert events == [(-1, False), 0.05, (0, False), 0.05, (-1, True), 0.05, (0, True), 0.05]


def test_compare_topic_runs_with_missing_deliveries(tmp_path):
    compare = module('compare_topic_runs').compare
    first = tmp_path / 'first.json'
    second = tmp_path / 'second.json'
    lost = tmp_path / 'lost.json'
    first.write_text('{"bridge/topic":{"sent":10,"missing":0,"duplicates":2,"p95_ms":3}}')
    second.write_text('{"bridge/topic":{"sent":10,"missing":2,"duplicates":0,"p95_ms":5}}')
    lost.write_text('{"bridge/topic":{"sent":10,"missing":10,"duplicates":0}}')
    result = compare([first, second], [lost])
    assert result['before'] == dict(runs=2, sent=20, received=18, delivery_percent=90, median_p95_ms=4)
    assert result['after']['delivery_percent'] == 0
    assert result['after']['median_p95_ms'] is None
    assert result['p95_change_ms'] is None
