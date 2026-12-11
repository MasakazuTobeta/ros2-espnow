"""Capacity boundaries include missing replies, not only USB queue pressure."""
from concurrent.futures import Future
import importlib
from pathlib import Path
from types import SimpleNamespace

import pytest


@pytest.fixture
def capacity(monkeypatch):
    monkeypatch.syspath_prepend(str(Path(__file__).resolve().parents[1] / 'tools'))
    return importlib.import_module('service_capacity')


@pytest.fixture
def tool(capacity):
    return importlib.import_module('measure_service_capacity')


def observations(depth=0):
    return {side: [dict(t=index / 10, depth=depth) for index in range(41)] for side in ('a', 'b')}


def test_response_loss_is_capacity_failure_even_with_empty_usb_queues(capacity):
    result = capacity.trial_verdict(observations(), dict(a=100, b=100), 100, 99, 100)
    assert result == dict(verdict='growing', reasons=['missing_response'])


def test_fast_guard_hit_does_not_require_other_queue_to_have_five_samples(capacity):
    samples = dict(a=[dict(t=0.1, depth=20)], b=[])
    assert capacity.trial_verdict(samples, dict(a=20, b=20), 50, 50, 50) == dict(
        verdict='growing', reasons=['a_queue'])


def test_missing_response_is_evidence_even_without_complete_queue_observations(capacity):
    assert capacity.trial_verdict(dict(a=[], b=[]), dict(a=20, b=20), 2, 1, 2) == dict(
        verdict='growing', reasons=['missing_response'])
    with pytest.raises(ValueError, match='stable trial'):
        capacity.trial_verdict(dict(a=[], b=[]), dict(a=20, b=20), 2, 2, 2)


@pytest.mark.parametrize('side', ['a', 'b'])
def test_queue_guard_on_either_side_stops_trial(capacity, side):
    samples = observations()
    samples[side][-1]['depth'] = 100
    assert capacity.trial_verdict(samples, dict(a=100, b=100), 10, 10, 10)['reasons'] == [side + '_queue']


def test_slow_growth_without_loss_is_a_boundary(capacity):
    samples = observations()
    samples['b'] = [dict(t=index / 10, depth=index / 5) for index in range(81)]
    assert capacity.trial_verdict(samples, dict(a=100, b=100), 10, 10, 10)['reasons'] == ['b_queue']


def test_bad_responses_and_duplicate_execution_are_failures(capacity):
    assert capacity.trial_verdict(observations(), dict(a=100, b=100), 2, 2, 3, 1) == dict(
        verdict='growing', reasons=['duplicate_execution', 'invalid_response'])


def test_small_positive_slope_requires_a_longer_trial(capacity):
    result = dict(sent=100, received=100, invalid=0,
                  growth={'a': dict(slope=0.8), 'b': dict(slope=0)})
    assert capacity.marginal_growth(result)
    result['received'] = 99
    assert not capacity.marginal_growth(result)
    result['received'] = 100
    result['growth']['a']['slope'] = 0.1
    assert not capacity.marginal_growth(result)


def test_marginal_trial_uses_doubled_observation_before_deciding(tool, tmp_path):
    instance = tool.Experiment.__new__(tool.Experiment)
    instance.args = SimpleNamespace(duration=6, output=tmp_path)
    instance.trials = []
    repeats = []
    instance.trial = lambda *args: repeats.append(args) or dict(verdict='growing')
    result = dict(sent=100, received=100, invalid=0, verdict='stable',
                  growth={'a': dict(slope=0.8), 'b': dict(slope=0)})
    assert instance.record_trial(result, 'request', 1400, 48, None)['verdict'] == 'growing'
    assert repeats == [('request', 1400, 48, 12)]
    assert instance.trials[0]['retest_required'] is True


@pytest.mark.parametrize('threshold', [0, 25, 51.5, 1000])
def test_search_supports_service_cache_limit_and_censored_points(capacity, threshold):
    checked = []
    def trial(load, hz):
        checked.append(hz)
        assert load == 8000
        return dict(verdict='stable' if hz <= threshold else 'growing')
    point = capacity.find_boundary(8000, trial, 1.25, 150)
    if 8 <= threshold < 150:
        assert point['stable_hz'] <= threshold < point['growing_hz']
        assert point['growing_hz'] - point['stable_hz'] <= 1.25
    assert point['stable_hz'] in checked or point['stable_hz'] is None
    assert point['growing_hz'] in checked or point['growing_hz'] is None


def test_both_curves_are_searched_with_fresh_trials(capacity):
    calls = []
    def trial(mode, load, hz):
        calls.append((mode, load, hz))
        return dict(verdict='stable' if hz < (30 if mode == 'request' else 60) else 'growing')
    points = list(capacity.repeated_searches([8000, 16000], trial, 2, 2.5, 150))
    assert [(point['mode'], point['load_B_sec']) for point in points] == [
        ('request', 8000), ('response', 8000), ('request', 16000), ('response', 16000),
        ('response', 16000), ('request', 16000), ('response', 8000), ('request', 8000)]
    assert len(capacity.summaries(points)) == 4
    for point in points:
        assert (point['mode'], point['load_B_sec'], point['stable_hz']) in calls


def test_service_fixed_size_search_includes_empty_data(capacity):
    calls = []
    def trial(mode, size, hz):
        calls.append((mode, size, hz))
        return dict(verdict='stable' if hz <= 51.5 else 'growing')
    points = list(capacity.repeated_searches([0, 1400], trial, 2, 2.5, 150, fixed_size=True))
    assert {point['data_bytes'] for point in points} == {0, 1400}
    assert {point['mode'] for point in points} == {'request', 'response'}
    assert all(point['stable_hz'] <= 51.5 < point['growing_hz'] for point in points)
    assert {row['data_bytes'] for row in capacity.summaries(points)} == {0, 1400}


@pytest.mark.parametrize('threshold', [0, 20, 51.5, 149, 1000])
def test_stale_hint_cannot_be_accepted_without_fresh_measurements(capacity, threshold):
    checked = []
    def trial(_, hz):
        checked.append(hz)
        assert 8 <= hz <= 150
        return dict(verdict='stable' if hz <= threshold else 'growing')
    point = capacity.find_boundary(8000, trial, 1.25, 150, dict(stable_hz=50, growing_hz=52))
    assert point['stable_hz'] in checked or point['stable_hz'] is None
    assert point['growing_hz'] in checked or point['growing_hz'] is None
    if 8 <= threshold < 150:
        assert point['stable_hz'] <= threshold < point['growing_hz']


def test_plot_exports_each_curve_and_censored_searches(capacity, tmp_path):
    pytest.importorskip('matplotlib')
    points = [dict(mode=mode, repetition=repeat, load_B_sec=load,
                   stable_hz=50 + repeat, growing_hz=52 + repeat)
              for mode in ('request', 'response') for repeat in (1, 2) for load in (8000, 16000)]
    points.append(dict(mode='request', repetition=1, load_B_sec=40000,
                       stable_hz=None, growing_hz=40))
    output = tmp_path / 'capacity.png'
    capacity.plot_boundary({'boundaries': points}, output)
    assert output.stat().st_size > 0
    assert 'request' in output.with_suffix('.csv').read_text()
    assert 'response' in output.with_name('capacity-summary.csv').read_text()


@pytest.mark.parametrize('complete', [False, True])
def test_incomplete_plot_is_explicitly_labelled(capacity, tmp_path, monkeypatch, complete):
    plt = pytest.importorskip('matplotlib.pyplot')
    titles = []
    original = plt.Figure.savefig

    def save(figure, *args, **kwargs):
        titles.append(figure.axes[0].get_title())
        return original(figure, *args, **kwargs)

    monkeypatch.setattr(plt.Figure, 'savefig', save)
    points = [dict(mode=mode, repetition=1, data_bytes=64, stable_hz=100, growing_hz=102)
              for mode in ('request', 'response')]
    capacity.plot_boundary(dict(boundaries=points, complete=complete), tmp_path / 'preview.png')
    assert ('PRELIMINARY' in titles[0]) == (not complete)


def test_plot_loader_preserves_incomplete_status_and_firmware_profile(capacity, tmp_path):
    import json
    first = dict(complete=True, boundaries=[dict(data_bytes=64)],
                 method=dict(firmware_sha256='same', profile_note='measurement history 2048'))
    second = dict(first, complete=False, boundaries=[dict(data_bytes=128)])
    paths = [tmp_path / 'a.json', tmp_path / 'b.json']
    for path, value in zip(paths, [first, second]):
        path.write_text(json.dumps(value))
    combined = capacity.load_plot_results(paths)
    assert combined['complete'] is False
    assert combined['method'] == first['method']
    assert len(combined['boundaries']) == 2
    second['method'] = dict(firmware_sha256='different')
    paths[1].write_text(json.dumps(second))
    with pytest.raises(ValueError, match='same firmware'):
        capacity.load_plot_results(paths)


def test_carrier_empty_direction_and_cdr_size(tool):
    from rclpy.serialization import serialize_message
    request, response = tool.carrier('request', 1000)
    assert request.prefixes == ['x' * 1000] and response.result.names == []
    request, response = tool.carrier('response', 1000)
    assert request.prefixes == [] and response.result.names == ['x' * 1000]
    assert len(serialize_message(request)) + 30 < 1470
    assert len(serialize_message(response)) + 22 < 1470


def test_cli_defaults_and_size_limits(tool, monkeypatch):
    base = ['tool', 'measure', '--ports', '/a', '/b', '--macs',
            '02:00:00:00:00:01', '02:00:00:00:00:02', '--output', '/tmp/out']
    monkeypatch.setattr('sys.argv', base)
    assert tool.arguments().data_bytes == [0, 64, 128, 256, 512, 768, 896, 1024, 1152, 1280, 1400]
    monkeypatch.setattr('sys.argv', base + ['--data-bytes', '0', '1400'])
    assert tool.arguments().data_bytes == [0, 1400]
    monkeypatch.setattr('sys.argv', base + ['--data-bytes', '1401'])
    with pytest.raises(SystemExit):
        tool.arguments()

    monkeypatch.setattr('sys.argv', base + ['--data-bytes', '64', '--loads-kbytes-sec', '8'])
    with pytest.raises(SystemExit):
        tool.arguments()


def test_queue_sampling_rejects_recovery_between_snapshots(tool):
    sampler_type = importlib.import_module('measure_topic_capacity').QueueSampler
    sampler = sampler_type(None, disconnect_count=3)
    sampler.check_disconnects(dict(connected=True, disconnect_count=3))
    with pytest.raises(RuntimeError, match='reconnected'):
        sampler.check_disconnects(dict(connected=True, disconnect_count=4))


class Client:
    def __init__(self):
        self.futures = []
        self.removed = []

    def call_async(self, request):
        future = Future()
        self.futures.append(future)
        return future

    def remove_pending_request(self, future):
        self.removed.append(future)


def test_calls_are_concurrent_and_late_replies_do_not_hide_loss(tool, monkeypatch):
    now = [10.0]
    monkeypatch.setattr(tool.time, 'monotonic', lambda: now[0])
    client = Client()
    calls = tool.Calls(client, 'request', 2.5)
    calls.send(50)
    calls.send(50)
    assert len(calls.pending) == 2
    _, response = tool.carrier('request', 0)
    client.futures[1].set_result(response)
    calls.poll()
    assert calls.received == 1 and len(calls.pending) == 1
    now[0] = 12.5
    calls.poll()
    assert calls.expired == 1 and len(client.removed) == 1
    client.futures[0].set_result(response)
    calls.poll()
    assert calls.received == 1 and calls.sent == 2 and not calls.pending


def test_completion_timestamp_defines_deadline(tool, monkeypatch):
    now = [10.0]
    monkeypatch.setattr(tool.time, 'monotonic', lambda: now[0])
    client = Client()
    calls = tool.Calls(client, 'response', 2.5)
    calls.send(20)
    now[0] = 12.6
    _, response = tool.carrier('response', 20)
    client.futures[0].set_result(response)
    calls.poll()
    assert calls.received == 0 and calls.expired == 1


@pytest.mark.parametrize('mode', ['request', 'response'])
def test_service_scheduler_holds_data_size_fixed(tool, monkeypatch, mode):
    now = [10.0]
    monkeypatch.setattr(tool.time, 'monotonic', lambda: now[0])
    monkeypatch.setattr(tool.time, 'sleep', lambda seconds: now.__setitem__(0, now[0] + seconds))
    instance = tool.Experiment.__new__(tool.Experiment)
    instance.args = SimpleNamespace(duration=2, data_bytes=[1400])
    instance.mode, instance.size = mode, 1400
    sampler = SimpleNamespace(samples=[], poll=lambda: None)
    for frequency in (10, 20):
        calls = tool.Calls(Client(), mode, 2.5)
        assert instance.issue(calls, 1400, frequency, {'a': sampler}, {'a': 100}) == 2
        assert calls.sent == frequency * 2
        assert calls.bytes == 1400 * frequency * 2
