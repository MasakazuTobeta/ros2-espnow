"""Service capacity decisions, boundary searches and plots without ROS imports."""
import csv
import json
from pathlib import Path

from topic_capacity import (boundary_statistics, draw_boundary, frequency_boundary,
                            plot_note, verdict)


def trial_verdict(samples, guards, sent, received, executions, invalid=0):
    decisions = {side: queue_status(items, guards[side]) for side, items in samples.items()}
    reasons = growing_queues(decisions)
    if received != sent:
        reasons.append('missing_response')
    if executions > sent:
        reasons.append('duplicate_execution')
    if invalid:
        reasons.append('invalid_response')
    if not reasons and any(state is None for state in decisions.values()):
        raise ValueError('Not enough queue observations to establish a stable trial')
    return dict(verdict='growing' if reasons else 'stable', reasons=reasons)


def growing_queues(decisions):
    return [side + '_queue' for side, state in decisions.items() if state == 'growing']


def queue_status(observations, guard):
    if not observations:
        return None
    if len(observations) < 5 and max(item['depth'] for item in observations) < guard:
        return None
    return verdict(observations, guard)


def marginal_growth(result):
    if result['received'] != result['sent'] or result['invalid']:
        return False
    return any(value['slope'] is not None and 0.5 <= value['slope'] <= 2
               for value in result['growth'].values())


def find_boundary(load, trial, resolution, maximum, hint=None):
    point = frequency_boundary(load, trial, resolution, maximum,
                               minimum=max(1.0, load / 1000), hint=hint)
    return dict(load_B_sec=load, **point)


def repeated_searches(loads, trial, repetitions, resolution, maximum, fixed_size=False):
    hints, previous = {}, {}
    for repeat in range(repetitions):
        order = loads if repeat % 2 == 0 else list(reversed(loads))
        for load in order:
            modes = ('request', 'response') if repeat % 2 == 0 else ('response', 'request')
            for mode in modes:
                key = (mode, load)
                probe = lambda value, hz: trial(mode, value, hz)
                hint = hints.get(key, previous.get(mode))
                if fixed_size:
                    point = dict(data_bytes=load, **frequency_boundary(load, probe, resolution,
                                                                      maximum, hint=hint))
                else:
                    point = find_boundary(load, probe, resolution, maximum, hint)
                hints[key] = previous[mode] = point
                yield dict(mode=mode, repetition=repeat + 1, **point)


def summaries(points):
    rows = []
    for mode in ('request', 'response'):
        selected = [point for point in points if point['mode'] == mode]
        rows.extend(dict(mode=mode, **row) for row in boundary_statistics(selected))
    return rows


def plot_profile(result):
    method = result.get('method', {})
    fields = ('firmware_sha256', 'firmware_application_sha256', 'driver_binary_sha256',
              'image', 'ros_distribution', 'duplicate_cache', 'profile_note', 'overload_guard_commands')
    return (result.get('search_mode'), result.get('duration'), result.get('timeout'),
            {key: method.get(key) for key in fields})


def load_plot_results(paths):
    results = [json.loads(Path(path).read_text()) for path in paths]
    combined = dict(results[0])
    if any(plot_profile(result) != plot_profile(combined) for result in results):
        raise ValueError('Plot inputs must use the same firmware and measurement profile')
    combined['boundaries'] = [point for result in results for point in result['boundaries']]
    combined['complete'] = all(result.get('complete') is True for result in results)
    return combined



def plot_boundary(results, output):
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    output = Path(output)
    output.parent.mkdir(parents=True, exist_ok=True)
    points = results['boundaries']
    if not points:
        raise ValueError('No boundaries to plot')
    figure, axis = plt.subplots(figsize=(10, 6))
    for mode, color, marker, style in [('request', '#236b8e', 'o', '-'),
                                       ('response', '#c25b24', 's', '--')]:
        selected = [point for point in points if point['mode'] == mode]
        draw_boundary(axis, selected, color, mode.title() + ' data; opposite direction empty', marker, style)
    title = 'Service capacity: USB queue growth or missing response'
    if results.get('complete') is False:
        title = 'PRELIMINARY: incomplete measurement\n' + title
    axis.set(xlabel='Data size per request or response (bytes)',
             ylabel='Service call-frequency threshold (Hz)', title=title)
    axis.grid(alpha=0.2)
    axis.set_xlim(left=0)
    axis.legend(frameon=False)
    axis.set_ylim(bottom=0)
    figure.text(0.1, 0.02, plot_note(points), fontsize=9)
    profile_note = results.get('method', {}).get('profile_note')
    if profile_note:
        figure.text(0.1, 0.085, profile_note, fontsize=9)
    figure.tight_layout(rect=(0, 0.13 if profile_note else 0.07, 1, 1))
    figure.savefig(output, dpi=180)
    plt.close(figure)
    export(points, output.with_suffix('.csv'))
    export(summaries(points), output.with_name(output.stem + '-summary.csv'))


def export(rows, path):
    with path.open('w', newline='') as stream:
        writer = csv.DictWriter(stream, fieldnames=list(rows[0]), lineterminator='\n')
        writer.writeheader()
        writer.writerows(rows)
