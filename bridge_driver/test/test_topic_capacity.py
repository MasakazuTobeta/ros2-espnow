"""Check byte-rate conservation and queue-growth boundary searches."""
import importlib.util
import importlib
from pathlib import Path
from types import SimpleNamespace

import pytest


@pytest.fixture
def capacity():
    path = Path(__file__).resolve().parents[1] / 'tools' / 'topic_capacity.py'
    spec = importlib.util.spec_from_file_location('topic_capacity', path)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


def test_payload_sizes_conserve_fixed_byte_rate(capacity):
    sizes = [capacity.payload_size(index, 24000, 187.5) for index in range(375)]
    assert set(sizes) == {128}
    assert sum(sizes) == 48000
    sizes = [capacity.payload_size(index, 24000, 190) for index in range(190)]
    assert set(sizes) == {126, 127}
    assert sum(sizes) == 24000


def test_growth_uses_late_window_and_rejects_bounded_jitter(capacity):
    samples = [dict(t=index / 10, depth=index / 5) for index in range(81)]
    assert capacity.queue_growth(samples)['slope'] == pytest.approx(2)
    assert capacity.verdict(samples, 100) == 'growing'
    jitter = [dict(t=index / 10, depth=index % 2) for index in range(81)]
    assert capacity.verdict(jitter, 100) == 'stable'
    assert capacity.verdict([dict(t=0, depth=100)], 100) == 'growing'


def test_boundary_search_keeps_load_constant(capacity):
    calls = []
    def trial(load, frequency):
        calls.append(load)
        return {'verdict': 'stable' if frequency <= 125 else 'growing'}
    result = capacity.find_boundary(16000, trial, resolution=2.5, maximum=600)
    assert result == dict(load_B_sec=16000, stable_hz=125, growing_hz=127.5)
    assert set(calls) == {16000}
    assert capacity.find_boundary(16000, lambda *_: {'verdict': 'stable'})['growing_hz'] is None


def test_repeated_searches_recheck_hints_and_alternate_load_order(capacity):
    calls = []
    def trial(load, frequency):
        calls.append((load, frequency))
        return dict(verdict='stable' if frequency <= 125 else 'growing')
    rows = list(capacity.repeated_boundaries([8000, 16000], trial, 3, 2.5, 600))
    assert [row['load_B_sec'] for row in rows] == [8000, 16000, 16000, 8000, 8000, 16000]
    assert [row['repetition'] for row in rows] == [1, 1, 2, 2, 3, 3]
    for row in rows:
        assert row['stable_hz'] <= 125 < row['growing_hz']
        assert row['growing_hz'] - row['stable_hz'] <= 2.5
    assert len(calls) > len(rows) * 2


@pytest.mark.parametrize('threshold', [45, 125, 590, 900, 0])
def test_hint_is_not_reused_as_a_verdict(capacity, threshold):
    checked = []
    def trial(_, frequency):
        checked.append(frequency)
        return dict(verdict='stable' if frequency <= threshold else 'growing')
    hint = dict(stable_hz=300, growing_hz=305)
    row = capacity.find_boundary(8000, trial, 2.5, 600, hint)
    assert row['stable_hz'] in checked or row['stable_hz'] is None
    assert row['growing_hz'] in checked or row['growing_hz'] is None
    if 40 <= threshold < 600:
        assert row['stable_hz'] <= threshold < row['growing_hz']
        assert row['growing_hz'] - row['stable_hz'] <= 2.5


def test_statistics_separate_search_width_from_observed_variation(capacity, tmp_path):
    rows = [dict(load_B_sec=8000, repetition=i + 1, stable_hz=low, growing_hz=low + 2)
            for i, low in enumerate([100, 110, 120])]
    rows.append(dict(load_B_sec=8000, repetition=4, stable_hz=600, growing_hz=None))
    summary, = capacity.boundary_statistics(rows)
    assert summary == dict(load_B_sec=8000, searches=4, bounded_n=3,
                          median_hz=111, min_hz=101, max_hz=121, sd_hz=10,
                          lower_hz=100, upper_hz=122)
    capacity.export_boundaries(rows, [summary], tmp_path / 'boundary.png')
    assert 'repetition' in (tmp_path / 'boundary.csv').read_text()
    assert 'bounded_n,median_hz' in (tmp_path / 'boundary-summary.csv').read_text()
    assert b'\r' not in (tmp_path / 'boundary.csv').read_bytes()
    assert b'\r' not in (tmp_path / 'boundary-summary.csv').read_bytes()


def test_single_and_unbounded_searches_do_not_invent_variance(capacity):
    rows = [dict(load_B_sec=8000, stable_hz=100, growing_hz=102),
            dict(load_B_sec=16000, stable_hz=None, growing_hz=40)]
    unbounded, single = capacity.boundary_statistics(rows)
    assert unbounded['bounded_n'] == 0 and unbounded['median_hz'] is None
    assert single['bounded_n'] == 1 and single['sd_hz'] is None
    with pytest.raises(ValueError):
        capacity.boundary_statistics([dict(load_B_sec=8000, stable_hz=200, growing_hz=100)])


def test_fixed_size_search_never_changes_data_size(capacity):
    calls = []
    def trial(size, hz):
        calls.append((size, hz))
        return dict(verdict='stable' if hz <= 100 - size / 100 else 'growing')
    points = list(capacity.repeated_size_boundaries([0, 64, 1400], trial, 2, 2.5, 600))
    assert [point['data_bytes'] for point in points] == [0, 64, 1400, 1400, 64, 0]
    assert {size for size, _ in calls} == {0, 64, 1400}
    for point in points:
        threshold = 100 - point['data_bytes'] / 100
        assert point['stable_hz'] <= threshold < point['growing_hz']
        assert point['growing_hz'] - point['stable_hz'] <= 2.5
    assert capacity.boundary_statistics(points)[0]['data_bytes'] == 0


def test_historical_coordinate_uses_each_endpoints_own_frequency(capacity):
    point = dict(load_B_sec=8000, stable_hz=100, growing_hz=110)
    assert capacity.data_coordinate(point, 100) == 80
    assert capacity.data_coordinate(point, 110) == pytest.approx(8000 / 110)
    assert capacity.data_coordinate(dict(data_bytes=64), 100) == 64
    assert capacity.data_coordinate(dict(data_bytes=64), 110) == 64


@pytest.mark.parametrize('size', [0, 64, 1400])
def test_topic_publisher_keeps_size_fixed_when_frequency_changes(monkeypatch, size):
    monkeypatch.syspath_prepend(str(Path(__file__).resolve().parents[1] / 'tools'))
    tool = importlib.import_module('measure_topic_capacity')
    instance = tool.Experiment.__new__(tool.Experiment)
    instance.args = SimpleNamespace(data_bytes=[size])
    values = []
    instance.publisher = SimpleNamespace(publish=lambda message: values.append(message.data))
    now = [10.0]
    monkeypatch.setattr(tool.time, 'monotonic', lambda: now[0])
    monkeypatch.setattr(tool.time, 'sleep', lambda seconds: now.__setitem__(0, now[0] + seconds))
    sampler = SimpleNamespace(samples=[], poll=lambda: None)
    for frequency in (10, 20):
        result = instance.publish(size, frequency, sampler, 100, 2)
        assert result['sent'] == frequency * 2
        assert result['published_bytes'] == size * frequency * 2
    assert {len(value) for value in values} == {size}
    assert instance.serialized_sizes(size, 20)['message_cdr_bytes_max'] == size + 9
