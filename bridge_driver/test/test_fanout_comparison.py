"""Require equivalent healthy experiments before reporting latency improvements."""
import copy
import importlib.util
from pathlib import Path

import pytest


@pytest.fixture
def comparison(monkeypatch):
    tools = Path(__file__).resolve().parents[1] / 'tools'
    monkeypatch.syspath_prepend(str(tools))
    spec = importlib.util.spec_from_file_location('fanout_comparison', tools / 'compare_topic_fanout.py')
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


def trials():
    rows = []
    for route, median in [('direct', 0.2), ('bridge', 5)]:
        rows.append(dict(route=route, repetition=1, subscribers=1, profile='64:20:2',
                         devices=['source', 'receiver'], health_issues=[], queues=[dict(depth=1)],
                         receivers=[dict(missing=0, duplicates=0)],
                         all_receivers=dict(sent=2, missing=0, median_ms=median, p95_ms=median + 1)))
    return rows


def test_comparison_uses_run_statistics_and_reports_reduction(comparison):
    before = trials()
    after = copy.deepcopy(before)
    after[1]['all_receivers']['median_ms'] = 4
    row, = comparison.compare(before, after)
    assert row['median_reduction_percent'] == pytest.approx(20)
    assert row['repetitions'] == 1 and row['publishes'] == 2
    assert row['before_min_median_ms'] == row['before_max_median_ms'] == 5


def test_loss_cannot_improve_the_comparison_by_dropping_slow_samples(comparison):
    before = trials()
    after = copy.deepcopy(before)
    after[1]['all_receivers'].update(missing=1, median_ms=0.1)
    after[1]['receivers'][0]['missing'] = 1
    with pytest.raises(ValueError, match='healthy'):
        comparison.compare(before, after)


def test_changed_receiver_and_reused_trials_are_rejected(comparison):
    before = trials()
    after = copy.deepcopy(before)
    after[1]['devices'][1] = 'another_receiver'
    with pytest.raises(ValueError, match='physical devices'):
        comparison.compare(before, after)
    with pytest.raises(ValueError, match='Duplicate'):
        comparison.compare(before * 2, before * 2)
