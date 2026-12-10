"""Queue-growth analysis and capacity-boundary plotting."""
import csv
import math
from pathlib import Path
from statistics import median, stdev


def payload_size(index, load, frequency):
    return math.floor((index + 1) * load / frequency) - math.floor(index * load / frequency)


def queue_growth(samples):
    if len(samples) < 5:
        return dict(slope=None, delta=None)
    start = samples[0]['t']
    elapsed = samples[-1]['t'] - start
    retained = [sample for sample in samples if sample['t'] >= start + elapsed / 4]
    times = [sample['t'] - start for sample in retained]
    depths = [sample['depth'] for sample in retained]
    mean_time = sum(times) / len(times)
    mean_depth = sum(depths) / len(depths)
    variance = sum((value - mean_time) ** 2 for value in times)
    if variance == 0:
        raise ValueError('Queue timestamps must span a positive duration')
    slope = sum((time - mean_time) * (depth - mean_depth)
                for time, depth in zip(times, depths)) / variance
    width = max(1, len(depths) // 4)
    return dict(slope=slope, delta=median(depths[-width:]) - median(depths[:width]))


def verdict(samples, guard, minimum_growth=1.0):
    if max(sample['depth'] for sample in samples) >= guard:
        return 'growing'
    growth = queue_growth(samples)
    if growth['slope'] is None:
        raise ValueError('Not enough queue observations')
    if growth['slope'] >= minimum_growth and growth['delta'] >= 5:
        return 'growing'
    return 'stable'


def initial_bracket(load, maximum, hint):
    minimum = max(40.0, load / 1000)
    if not hint or hint['stable_hz'] is None or hint['growing_hz'] is None:
        return minimum, min(maximum, minimum * 2)
    center = (hint['stable_hz'] + hint['growing_hz']) / 2
    width = max(10.0, center * 0.05)
    return max(minimum, min(maximum, center - width)), min(maximum, center + width)


def find_boundary(load, trial, resolution=5.0, maximum=600.0, hint=None):
    minimum = max(40.0, load / 1000)
    low, high = initial_bracket(load, maximum, hint)
    while trial(load, low)['verdict'] != 'stable':
        if low <= minimum:
            return dict(load_B_sec=load, stable_hz=None, growing_hz=low)
        low = max(minimum, low / 2)
    if low >= maximum:
        return dict(load_B_sec=load, stable_hz=low, growing_hz=None)
    while trial(load, high)['verdict'] == 'stable':
        low = high
        if high >= maximum:
            return dict(load_B_sec=load, stable_hz=low, growing_hz=None)
        high = min(maximum, high * 2)
    while high - low > resolution:
        middle = (low + high) / 2
        if trial(load, middle)['verdict'] == 'stable':
            low = middle
        else:
            high = middle
    return dict(load_B_sec=load, stable_hz=low, growing_hz=high)


def repeated_boundaries(loads, trial, repetitions, resolution, maximum):
    hints = {}
    for index in range(repetitions):
        order = loads if index % 2 == 0 else list(reversed(loads))
        for load in order:
            boundary = find_boundary(load, trial, resolution, maximum, hints.get(load))
            hints[load] = boundary
            yield dict(repetition=index + 1, **boundary)


def bounded_points(points):
    return [point for point in points
            if point['stable_hz'] is not None and point['growing_hz'] is not None]


def summarize_load(load, points):
    bounded = bounded_points(points)
    centers = [(point['stable_hz'] + point['growing_hz']) / 2 for point in bounded]
    row = dict(load_B_sec=load, searches=len(points), bounded_n=len(bounded),
               median_hz=None, min_hz=None, max_hz=None, sd_hz=None,
               lower_hz=None, upper_hz=None)
    if not bounded:
        return row
    if any(point['stable_hz'] > point['growing_hz'] for point in bounded):
        raise ValueError('Stable endpoints must not exceed growing endpoints')
    row.update(median_hz=median(centers), min_hz=min(centers), max_hz=max(centers),
               sd_hz=stdev(centers) if len(centers) > 1 else None,
               lower_hz=min(point['stable_hz'] for point in bounded),
               upper_hz=max(point['growing_hz'] for point in bounded))
    return row


def boundary_statistics(points):
    groups = {}
    for point in points:
        groups.setdefault(point['load_B_sec'], []).append(point)
    return [summarize_load(load, group) for load, group in sorted(groups.items(), reverse=True)]


def export_boundaries(points, summaries, output):
    fields = ['load_B_sec', 'repetition', 'stable_hz', 'growing_hz']
    with output.with_suffix('.csv').open('w', newline='') as stream:
        writer = csv.DictWriter(stream, fieldnames=fields, extrasaction='ignore', lineterminator='\n')
        writer.writeheader()
        writer.writerows(points)
    with output.with_name(output.stem + '-summary.csv').open('w', newline='') as stream:
        writer = csv.DictWriter(stream, fieldnames=list(summaries[0]), lineterminator='\n')
        writer.writeheader()
        writer.writerows(summaries)


def draw_summary(axis, rows):
    x = [row['median_hz'] for row in rows]
    y = [row['load_B_sec'] / 1000 for row in rows]
    error = [[row['median_hz'] - row['min_hz'] for row in rows],
             [row['max_hz'] - row['median_hz'] for row in rows]]
    axis.fill_betweenx(y, [row['lower_hz'] for row in rows],
                       [row['upper_hz'] for row in rows], color='#236b8e', alpha=0.12,
                       label='Stable/growing search envelope')
    axis.errorbar(x, y, xerr=error, marker='o', capsize=5, linewidth=1.8, color='#236b8e',
                  label='Median and observed min–max', zorder=4)
    for row in rows:
        axis.annotate(f"N={row['bounded_n']}/{row['searches']}",
                      (row['upper_hz'], row['load_B_sec'] / 1000),
                      xytext=(7, 0), textcoords='offset points', va='center', fontsize=8)


def draw_repetitions(axis, points):
    points = bounded_points(points)
    axis.scatter([(point['stable_hz'] + point['growing_hz']) / 2 for point in points],
                 [point['load_B_sec'] / 1000 for point in points], marker='|', s=70,
                 color='0.3', alpha=0.65, label='Individual searches', zorder=3)


def plot_boundary(results, output):
    output = Path(output)
    output.parent.mkdir(parents=True, exist_ok=True)
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    summaries = boundary_statistics(results['boundaries'])
    rows = [row for row in summaries if row['bounded_n']]
    if not rows:
        raise ValueError('No bounded thresholds were measured')
    figure, axis = plt.subplots(figsize=(9, 6))
    draw_summary(axis, rows)
    draw_repetitions(axis, results['boundaries'])
    axis.margins(x=0.15)
    axis.legend(frameon=False, fontsize=9)
    axis.set(xlabel='Publish-frequency threshold (Hz)', ylabel='Fixed Topic payload rate (kB/s)',
             title='Onset of sustained transmit-queue growth')
    axis.grid(alpha=0.2)
    for spine in ('top', 'right'):
        axis.spines[spine].set_visible(False)
    figure.text(0.12, 0.025,
                'Bars show observed midpoint range, not a confidence interval. N = bounded/attempted searches.\n'
                'Growth criterion: at least 1 command/s with a 5-command net rise; finite trial windows.',
                fontsize=9, color='0.35')
    figure.tight_layout(rect=(0, 0.08, 1, 1))
    figure.savefig(output, dpi=180)
    plt.close(figure)
    export_boundaries(results['boundaries'], summaries, output)
