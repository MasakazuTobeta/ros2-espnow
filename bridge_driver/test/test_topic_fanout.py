"""Keep fan-out loss, duplicates and correlated completion statistics explicit."""
import importlib.util
from pathlib import Path

import pytest


@pytest.fixture
def fanout():
    path = Path(__file__).resolve().parents[1] / 'tools/topic_fanout.py'
    spec = importlib.util.spec_from_file_location('topic_fanout', path)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


def test_all_receivers_uses_last_first_delivery_and_reports_incomplete(fanout):
    records = [dict(id='a', ns=0, warmup=False), dict(id='b', ns=0, warmup=False)]
    events = [dict(id='a', receiver=1, ns=1000000), dict(id='a', receiver=1, ns=9000000),
              dict(id='a', receiver=2, ns=3000000), dict(id='b', receiver=1, ns=2000000)]
    result = fanout.summarize_delivery(records, events, [1, 2])
    assert result['all_receivers'] == dict(sent=2, missing=1, received=1,
                                          median_ms=3, p95_ms=3, max_ms=3)
    assert result['receivers'][0]['duplicates'] == 1
    assert result['receivers'][0]['median_ms'] == 1.5
    assert result['receivers'][1]['missing'] == 1
    assert result['first_receiver']['median_ms'] == 1.5
    assert result['first_receiver']['missing'] == 0


def test_warmup_and_unrelated_events_do_not_affect_loss(fanout):
    records = [dict(id='warm', ns=0, warmup=True), dict(id='lost', ns=0, warmup=False)]
    events = [dict(id='warm', receiver=1, ns=0), dict(id='other', receiver=1, ns=0)]
    result = fanout.summarize_delivery(records, events, [1])
    assert result['all_receivers'] == dict(sent=1, missing=1, received=0)
    assert 'median_ms' not in result['receivers'][0]


def test_receiver_rotation_preserves_distinct_devices_and_count(fanout):
    assert fanout.receiver_selection(2, 0, 5) == [0, 1]
    assert fanout.receiver_selection(2, 4, 5) == [4, 0]
    for count in range(1, 6):
        for repetition in range(3):
            selection = fanout.receiver_selection(count, repetition, 5)
            assert len(set(selection)) == count


def test_health_rejects_hidden_reconnect_ingress_loss_and_backlog(fanout):
    before = dict(connected=True, disconnect_count=1, tx_queue_depth=0,
                  tx_inflight=False, tx_topic_messages=100)
    after = dict(before, tx_topic_messages=115)
    trial = dict(offered_hz=20, frequency_hz=20, samples=10, route='bridge',
                 before=[before], after=[after])
    assert fanout.trial_health(trial, warmup=5) == []
    after.update(disconnect_count=2, tx_queue_depth=1, tx_topic_messages=114)
    assert fanout.trial_health(trial, warmup=5) == [
        'transport_disconnect', 'undrained_transmit_queue', 'ros_ingress_count_mismatch']


def test_summary_does_not_erase_loss_or_invent_repetitions(fanout):
    rows = []
    for median, loss in [(1, 0), (3, 1)]:
        rows.append(dict(profile='64:20:10', subscribers=2, route='bridge',
                         all_receivers=dict(median_ms=median, p95_ms=median + 1, sent=10, missing=loss),
                         receivers=[dict(duplicates=0), dict(duplicates=0)],
                         queues=[dict(depth=2)], health_issues=[]))
    row, = fanout.aggregate(rows)
    assert row['repetitions'] == 2
    assert row['missing'] == 1
    assert row['median_ms'] == 2
    assert row['min_median_ms'] == 1
    assert row['max_median_ms'] == 3
    assert row['max_queue_depth'] == 2


def test_status_rejects_loss_and_slow_direct_baseline(fanout):
    row = dict(route='direct', health_issues=[], all_receivers=dict(p95_ms=11),
               receivers=[dict(missing=2, duplicates=1)])
    assert fanout.measurement_status([row]) == dict(missing_deliveries=2,
        duplicate_deliveries=1, invalid_trials=0, baseline_limit_exceeded=1)
    row['route'] = 'bridge'
    row['health_issues'] = ['transport_disconnect']
    assert fanout.measurement_status([row])['baseline_limit_exceeded'] == 0
    assert fanout.measurement_status([row])['invalid_trials'] == 1
