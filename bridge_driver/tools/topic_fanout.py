"""Summarize correlated Topic deliveries without treating loss as zero latency."""
import math
import statistics


def distribution(values):
    if not values:
        return dict(received=0)
    ordered = sorted(values)
    return dict(received=len(values), median_ms=statistics.median(values),
                p95_ms=ordered[math.ceil(len(values) * 0.95) - 1], max_ms=max(values))


def receiver_selection(count, repetition, total):
    return [(repetition + offset) % total for offset in range(count)]


def delivery_index(events):
    result = {}
    for event in events:
        key = (event['id'], event['receiver'])
        result.setdefault(key, []).append(event['ns'])
    return result


def receiver_summary(records, index, receiver):
    values, missing, duplicates = [], 0, 0
    for record in records:
        received = index.get((record['id'], receiver), [])
        missing += int(not received)
        duplicates += max(0, len(received) - 1)
        if received:
            values.append((min(received) - record['ns']) / 1e6)
    return dict(receiver=receiver, sent=len(records), missing=missing,
                duplicates=duplicates, **distribution(values))


def summarize_delivery(records, events, receivers):
    records = [record for record in records if not record['warmup']]
    index = delivery_index(events)
    rows = [receiver_summary(records, index, receiver) for receiver in receivers]
    values, incomplete = [], 0
    for record in records:
        ends = [index.get((record['id'], receiver), []) for receiver in receivers]
        if all(ends):
            values.append((max(min(end) for end in ends) - record['ns']) / 1e6)
        else:
            incomplete += 1
    return dict(receivers=rows, first_receiver=first_arrival(records, index, receivers),
                all_receivers=dict(sent=len(records), missing=incomplete,
                                                **distribution(values)))


def first_arrival(records, index, receivers):
    values = []
    for record in records:
        ends = [end for receiver in receivers for end in index.get((record['id'], receiver), [])]
        if ends:
            values.append((min(ends) - record['ns']) / 1e6)
    return dict(sent=len(records), missing=len(records) - len(values), **distribution(values))


def trial_health(trial, warmup):
    issues = []
    if abs(trial['offered_hz'] / trial['frequency_hz'] - 1) > 0.02:
        issues.append('offered_frequency_mismatch')
    for before, after in zip(trial['before'], trial['after']):
        if not after['connected'] or after['disconnect_count'] != before['disconnect_count']:
            issues.append('transport_disconnect')
        if after['tx_queue_depth'] or after['tx_inflight']:
            issues.append('undrained_transmit_queue')
    source_before, source_after = trial['before'][0], trial['after'][0]
    expected = trial['samples'] + warmup if trial['route'] == 'bridge' else 0
    if source_after['tx_topic_messages'] - source_before['tx_topic_messages'] != expected:
        issues.append('ros_ingress_count_mismatch')
    return issues


def measurement_status(rows):
    receivers = [receiver for row in rows for receiver in row['receivers']]
    return dict(missing_deliveries=sum(receiver['missing'] for receiver in receivers),
                duplicate_deliveries=sum(receiver['duplicates'] for receiver in receivers),
                invalid_trials=sum(bool(row['health_issues']) for row in rows),
                baseline_limit_exceeded=baseline_failures(rows))


def baseline_failures(rows):
    direct = [row['all_receivers'] for row in rows if row['route'] == 'direct']
    return sum(row.get('p95_ms', float('inf')) > 10 for row in direct)


def group_trials(rows):
    grouped = {}
    for row in rows:
        key = row['profile'], row['subscribers'], row['route']
        grouped.setdefault(key, []).append(row)
    return grouped


def aggregate(rows):
    result = []
    for (profile, count, route), trials in sorted(group_trials(rows).items()):
        row = dict(profile=profile, subscribers=count, route=route, repetitions=len(trials),
                   missing=sum(trial['all_receivers']['missing'] for trial in trials),
                   duplicates=sum(receiver['duplicates'] for trial in trials for receiver in trial['receivers']),
                   sent=sum(trial['all_receivers']['sent'] for trial in trials),
                   max_queue_depth=max((sample['depth'] for trial in trials for sample in trial['queues']), default=0),
                   health_issues=sum(len(trial['health_issues']) for trial in trials))
        row.update(run_latencies(trials))
        result.append(row)
    return result


def run_latencies(trials):
    complete = [trial['all_receivers'] for trial in trials if 'median_ms' in trial['all_receivers']]
    if not complete:
        return {}
    medians = [trial['median_ms'] for trial in complete]
    result = dict(median_ms=statistics.median(medians), min_median_ms=min(medians), max_median_ms=max(medians),
                  p95_ms=statistics.median(trial['p95_ms'] for trial in complete))
    result.update(first_latencies(trials))
    return result


def first_latencies(trials):
    first = [trial['first_receiver']['median_ms'] for trial in trials
             if 'median_ms' in trial.get('first_receiver', {})]
    if first:
        return dict(first_median_ms=statistics.median(first))
    return {}


def export(rows, output):
    import csv
    import json
    summaries = aggregate(rows)
    output.with_suffix('.json').write_text(json.dumps(summaries, indent=2) + '\n')
    keys = list(dict.fromkeys(key for row in summaries for key in row))
    with output.with_suffix('.csv').open('w', newline='') as stream:
        writer = csv.DictWriter(stream, fieldnames=keys, lineterminator='\n')
        writer.writeheader()
        writer.writerows(summaries)
    plot(summaries, output)


def plot(rows, output):
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    profiles = sorted({row['profile'] for row in rows}, key=lambda value: int(value.split(':')[0]))
    figure, axes = plt.subplots(1, len(profiles), figsize=(6 * len(profiles), 4.5), squeeze=False)
    for axis, profile in zip(axes[0], profiles):
        plot_profile(axis, [row for row in rows if row['profile'] == profile])
        size, frequency, _ = profile.split(':')
        axis.set(title=f'{size} data bytes, {frequency} Hz', xlabel='Subscribing bridges',
                 ylabel='Publish to subscription callback (ms)', xticks=range(1, 6))
        axis.set_ylim(bottom=0)
        axis.grid(alpha=0.25)
        axis.legend(fontsize=8)
    figure.suptitle('One publishing bridge: Topic fan-out latency')
    figure.text(0.5, 0.015, 'Run medians and p95; shaded range: observed run medians. '
                'Missing deliveries are excluded from latency and counted separately.', ha='center', fontsize=8)
    figure.tight_layout(rect=(0, 0.05, 1, 0.95))
    figure.savefig(output, dpi=160)
    plt.close(figure)


def plot_profile(axis, rows):
    bridge = plotted_route(rows, 'bridge', 'median_ms')
    direct = plotted_route(rows, 'direct', 'p95_ms')
    counts = column(bridge, 'subscribers')
    axis.plot(counts, column(bridge, 'median_ms'), 'o-', label='Bridge, all: median')
    axis.fill_between(counts, column(bridge, 'min_median_ms'), column(bridge, 'max_median_ms'), alpha=0.16)
    axis.plot(counts, column(bridge, 'p95_ms'), 'o--', label='Bridge, all: p95')
    first = [row for row in bridge if 'first_median_ms' in row]
    axis.plot(column(first, 'subscribers'), column(first, 'first_median_ms'), 's-',
              color='tab:green', label='Bridge, first: median')
    axis.plot(column(direct, 'subscribers'), column(direct, 'p95_ms'),
              '.:', color='gray', label='Direct ROS, all: p95')


def column(rows, key):
    return [row[key] for row in rows]


def plotted_route(rows, route, metric):
    return sorted([row for row in rows if row['route'] == route and metric in row],
                  key=lambda row: row['subscribers'])


if __name__ == '__main__':
    import argparse
    import json
    from pathlib import Path
    parser = argparse.ArgumentParser(description='Render saved Topic fan-out trials')
    parser.add_argument('input', type=Path)
    parser.add_argument('output', type=Path)
    args = parser.parse_args()
    export(json.loads(args.input.read_text()), args.output)
