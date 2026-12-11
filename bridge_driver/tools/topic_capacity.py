"""Queue-growth analysis and capacity-boundary plotting."""
import csv
import math
from pathlib import Path
from statistics import median, stdev


def payload_size(index, load, frequency):
    return math.floor((index + 1) * load / frequency) - math.floor(index * load / frequency)


def add_data_arguments(parser):
    group = parser.add_mutually_exclusive_group()
    group.add_argument('--data-bytes', nargs='+', type=int,
                       help='Fixed ASCII data sizes per message, request or response')
    group.add_argument('--loads-kbytes-sec', nargs='+', type=float,
                       help='Legacy fixed-byte-rate search in decimal kB/s')


def validate_data_arguments(parser, args):
    if args.data_bytes is None and args.loads_kbytes_sec is None:
        args.data_bytes = [0, 64, 128, 256, 512, 768, 896, 1024, 1152, 1280, 1400]
    if args.data_bytes is not None and any(size < 0 or size > 1400 for size in args.data_bytes):
        parser.error('Data sizes must be between 0 and 1,400 bytes')
    if args.data_bytes is not None and args.max_frequency < 5:
        parser.error('Maximum frequency must be at least 5 Hz')


def measurement_settings(args):
    return args.data_bytes if args.data_bytes is not None else [load * 1000 for load in args.loads_kbytes_sec]


def setting_record(args, setting):
    key = 'data_bytes' if args.data_bytes is not None else 'load_B_sec'
    return {key: setting}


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


def frequency_bracket(minimum, maximum, resolution, hint):
    if hint and all(hint[key] is not None for key in ('stable_hz', 'growing_hz')):
        center = (hint['stable_hz'] + hint['growing_hz']) / 2
        width = max(2.5, resolution * 2)
        return max(minimum, min(maximum, center - width)), min(maximum, center + width)
    return minimum, min(maximum, minimum * 2 + resolution)


def frequency_boundary(setting, trial, resolution, maximum, minimum=5, hint=None):
    low, high = frequency_bracket(minimum, maximum, resolution, hint)
    while trial(setting, low)['verdict'] != 'stable':
        if low <= minimum:
            return dict(stable_hz=None, growing_hz=low)
        low = max(minimum, low / 2)
    if low >= maximum:
        return dict(stable_hz=low, growing_hz=None)
    while trial(setting, high)['verdict'] == 'stable':
        low = high
        if high >= maximum:
            return dict(stable_hz=low, growing_hz=None)
        high = min(maximum, high * 2)
    while high - low > resolution:
        middle = (low + high) / 2
        if trial(setting, middle)['verdict'] == 'stable':
            low = middle
        else:
            high = middle
    return dict(stable_hz=low, growing_hz=high)


def repeated_size_boundaries(sizes, trial, repetitions, resolution, maximum):
    hints, previous = {}, None
    for index in range(repetitions):
        order = sizes if index % 2 == 0 else list(reversed(sizes))
        for size in order:
            point = frequency_boundary(size, trial, resolution, maximum,
                                       hint=hints.get(size, previous))
            hints[size] = previous = point
            yield dict(data_bytes=size, repetition=index + 1, **point)


def bounded_points(points):
    return [point for point in points
            if point['stable_hz'] is not None and point['growing_hz'] is not None]


def summarize_load(load, points, setting='load_B_sec'):
    bounded = bounded_points(points)
    centers = [(point['stable_hz'] + point['growing_hz']) / 2 for point in bounded]
    row = dict(searches=len(points), bounded_n=len(bounded),
               median_hz=None, min_hz=None, max_hz=None, sd_hz=None,
               lower_hz=None, upper_hz=None)
    row = {setting: load, **row}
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
    setting = setting_key(points)
    for point in points:
        groups.setdefault(point[setting], []).append(point)
    return [summarize_load(value, group, setting) for value, group in sorted(groups.items(), reverse=setting == 'load_B_sec')]


def setting_key(points):
    return 'data_bytes' if points and 'data_bytes' in points[0] else 'load_B_sec'


def export_boundaries(points, summaries, output):
    fields = [setting_key(points), 'repetition', 'stable_hz', 'growing_hz']
    with output.with_suffix('.csv').open('w', newline='') as stream:
        writer = csv.DictWriter(stream, fieldnames=fields, extrasaction='ignore', lineterminator='\n')
        writer.writeheader()
        writer.writerows(points)
    with output.with_name(output.stem + '-summary.csv').open('w', newline='') as stream:
        writer = csv.DictWriter(stream, fieldnames=list(summaries[0]), lineterminator='\n')
        writer.writeheader()
        writer.writerows(summaries)


def data_coordinate(point, frequency):
    if 'data_bytes' in point:
        return point['data_bytes']
    return point['load_B_sec'] / frequency


def draw_envelope(axis, rows, color):
    lower = [(data_coordinate(row, row['lower_hz']), row['lower_hz']) for row in rows]
    upper = [(data_coordinate(row, row['upper_hz']), row['upper_hz']) for row in reversed(rows)]
    envelope = lower + upper
    axis.fill([point[0] for point in envelope], [point[1] for point in envelope],
              color=color, alpha=0.12)


def draw_ranges(axis, rows, color):
    for row in rows:
        x = [data_coordinate(row, row[key]) for key in ('min_hz', 'max_hz')]
        axis.plot(x, [row['min_hz'], row['max_hz']], color=color, linewidth=1.3,
                  marker='_', markersize=7)


def draw_boundary(axis, points, color, label, marker='o', style='-'):
    rows = [row for row in boundary_statistics(points) if row['bounded_n']]
    rows.sort(key=lambda row: data_coordinate(row, row['median_hz']))
    x = [data_coordinate(row, row['median_hz']) for row in rows]
    y = [row['median_hz'] for row in rows]
    axis.plot(x, y, marker=marker, linestyle=style, color=color, label=label, zorder=4)
    draw_envelope(axis, rows, color)
    draw_ranges(axis, rows, color)
    draw_searches(axis, points, color)


def draw_searches(axis, points, color):
    for point in points:
        low, high = point['stable_hz'], point['growing_hz']
        if low is None:
            axis.scatter(data_coordinate(point, high), high, marker='v', color=color)
        elif high is None:
            axis.scatter(data_coordinate(point, low), low, marker='^', color=color)
        else:
            middle = (low + high) / 2
            axis.scatter(data_coordinate(point, middle), middle, marker='|', color=color,
                         alpha=0.45, s=35, zorder=3)


def plot_note(points):
    rounds = len({point.get('repetition', 1) for point in points})
    note = (f'{rounds} search rounds. Ranges: observed min–max; shading: search envelope. '
            'Neither is a confidence interval.\n')
    if setting_key(points) == 'load_B_sec':
        return note + 'Historical fixed-byte-rate searches: bytes = (bytes/s) / Hz; size varies inside each bracket.'
    return note + 'Data size is the variable ASCII field, excluding ROS/bridge headers.'


def plot_boundary(results, output):
    output = Path(output)
    output.parent.mkdir(parents=True, exist_ok=True)
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    points = results['boundaries']
    if not points:
        raise ValueError('No thresholds were measured')
    figure, axis = plt.subplots(figsize=(10, 6))
    draw_boundary(axis, points, '#236b8e', 'Median threshold and observed range')
    axis.legend(frameon=False, fontsize=9)
    axis.set(xlabel='Data size per Topic message (bytes)', ylabel='Publish-frequency threshold (Hz)',
             title='Onset of sustained transmit-queue growth')
    axis.set_xlim(left=0)
    axis.set_ylim(bottom=0)
    axis.grid(alpha=0.2)
    for spine in ('top', 'right'):
        axis.spines[spine].set_visible(False)
    figure.text(0.1, 0.025, plot_note(points), fontsize=9, color='0.35')
    figure.tight_layout(rect=(0, 0.08, 1, 1))
    figure.savefig(output, dpi=180)
    plt.close(figure)
    export_boundaries(points, boundary_statistics(points), output)
