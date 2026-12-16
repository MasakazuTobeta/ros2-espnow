#!/usr/bin/env python3
"""Compare bridge Topic delivery and latency across two sets of saved runs."""
import argparse
import json
from pathlib import Path
import statistics


def read_topic(path):
    row = json.loads(path.read_text())['bridge/topic']
    if not 0 <= row['missing'] <= row['sent'] or not row['sent']:
        raise ValueError(f'Invalid Topic counts in {path}')
    return row


def summarize(paths):
    rows = [read_topic(path) for path in paths]
    sent = sum(row['sent'] for row in rows)
    missing = sum(row['missing'] for row in rows)
    p95 = [row['p95_ms'] for row in rows if row['missing'] < row['sent']]
    delivery = statistics.mean(1 - row['missing'] / row['sent'] for row in rows)
    return dict(runs=len(rows), sent=sent, received=sent - missing,
                delivery_percent=100 * delivery,
                median_p95_ms=statistics.median(p95) if p95 else None)


def compare(before, after):
    baseline = summarize(before)
    candidate = summarize(after)
    change = None
    if baseline['median_p95_ms'] is not None and candidate['median_p95_ms'] is not None:
        change = baseline['median_p95_ms'] - candidate['median_p95_ms']
    return dict(before=baseline, after=candidate, p95_change_ms=change)


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--before', nargs='+', type=Path, required=True)
    parser.add_argument('--after', nargs='+', type=Path, required=True)
    args = parser.parse_args()
    print(json.dumps(compare(args.before, args.after), indent=2))
