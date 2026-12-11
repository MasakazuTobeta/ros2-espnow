#!/usr/bin/env python3
"""Compare healthy, matching before/after Topic fan-out measurements."""
import argparse
import csv
import json
from pathlib import Path

from topic_fanout import aggregate, measurement_status


def healthy(rows):
    if not rows or any(measurement_status(rows).values()):
        raise ValueError('Comparison requires completed deliveries and a healthy direct baseline')


def conditions(rows):
    result = {(row['repetition'], row['subscribers'], row['profile'], row['route']): row['devices']
              for row in rows}
    if len(result) != len(rows):
        raise ValueError('Duplicate trial conditions cannot count as independent repetitions')
    return result


def bridge_statistics(rows):
    return {(row['profile'], row['subscribers']): row for row in aggregate(rows) if row['route'] == 'bridge'}


def compare(before, after):
    healthy(before)
    healthy(after)
    if conditions(before) != conditions(after):
        raise ValueError('Use matching profiles, repetitions, receiver counts and physical devices')
    original, routed = bridge_statistics(before), bridge_statistics(after)
    result = []
    for key, left in sorted(original.items()):
        right = routed[key]
        if (left['sent'], left['repetitions']) != (right['sent'], right['repetitions']):
            raise ValueError('Retained sample counts differ')
        result.append(comparison_row(left, right))
    return result


def comparison_row(before, after):
    size, frequency, _ = before['profile'].split(':')
    result = dict(data_bytes=int(size), frequency_hz=float(frequency), subscribers=before['subscribers'],
                  repetitions=before['repetitions'], publishes=before['sent'],
                  median_reduction_percent=100 * (1 - after['median_ms'] / before['median_ms']))
    for prefix, row in [('before', before), ('after', after)]:
        for key in ['median_ms', 'min_median_ms', 'max_median_ms', 'p95_ms', 'max_queue_depth']:
            result[prefix + '_' + key] = row[key]
    return result


def export(rows, output):
    output.with_suffix('.json').write_text(json.dumps(rows, indent=2) + '\n')
    with output.with_suffix('.csv').open('w', newline='') as stream:
        writer = csv.DictWriter(stream, fieldnames=list(rows[0]), lineterminator='\n')
        writer.writeheader()
        writer.writerows(rows)
    plot(rows, output)


def plot(rows, output):
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    profiles = sorted({(row['data_bytes'], row['frequency_hz']) for row in rows})
    figure, axes = plt.subplots(1, len(profiles), figsize=(6 * len(profiles), 4.6), squeeze=False)
    for axis, (size, frequency) in zip(axes[0], profiles):
        selected = sorted([row for row in rows if (row['data_bytes'], row['frequency_hz']) == (size, frequency)],
                          key=lambda row: row['subscribers'])
        for prefix, color, label in [('before', 'tab:blue', 'Before: USB per MAC'),
                                     ('after', 'tab:orange', 'After: ESP-owned routing')]:
            plot_series(axis, selected, prefix, color, label)
        axis.set(title=f'{size} data bytes, {frequency:g} Hz', xlabel='Subscribing bridges',
                 ylabel='Publish to all subscribers (ms)',
                 xticks=[row['subscribers'] for row in selected])
        axis.set_ylim(bottom=0)
        axis.grid(alpha=0.25)
        axis.legend(fontsize=8)
    figure.suptitle('Topic fan-out: one USB submission, ESP-owned destinations')
    figure.text(0.5, 0.015, 'Run medians (solid) and p95 (dashed); shaded observed run-median ranges '
                'are not confidence intervals.', ha='center', fontsize=8)
    figure.tight_layout(rect=(0, 0.05, 1, 0.95))
    figure.savefig(output, dpi=160)
    plt.close(figure)


def plot_series(axis, rows, prefix, color, label):
    counts = [row['subscribers'] for row in rows]
    axis.plot(counts, [row[prefix + '_median_ms'] for row in rows], 'o-', color=color, label=label)
    axis.plot(counts, [row[prefix + '_p95_ms'] for row in rows], '--', color=color, alpha=0.7)
    axis.fill_between(counts, [row[prefix + '_min_median_ms'] for row in rows],
                      [row[prefix + '_max_median_ms'] for row in rows], color=color, alpha=0.14)


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('before', type=Path)
    parser.add_argument('after', type=Path)
    parser.add_argument('output', type=Path)
    args = parser.parse_args()
    export(compare(json.loads(args.before.read_text()), json.loads(args.after.read_text())), args.output)
