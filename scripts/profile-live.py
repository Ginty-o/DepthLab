"""Check DepthLab live or pressure sidecars against a trace and report latency in milliseconds."""
import argparse
import csv
from pathlib import Path
import numpy as np


def read(path):
    with path.open(newline='') as f:
        return list(csv.DictReader(f))


def percentile(name, values):
    print(f'{name:22}', ' '.join(f'{v:8.3f}' for v in np.percentile(values,[50,95,99,100])))


def check(trace, reference):
    rows = read(trace)
    arrive = read(trace.with_suffix('.arrival.csv'))
    stages = read(trace.with_suffix('.stages.csv'))
    if not rows or not arrive or not stages:
        raise ValueError('incomplete run')
    if any(r['queue_drop'] not in ('true','false') for r in arrive):
        raise ValueError('bad drop flag')
    ids = [r['id'] for r in arrive if r['queue_drop']=='false']
    if ids != [r['id'] for r in rows] or ids != [r['id'] for r in stages]:
        raise ValueError('worker and ingress sequences differ')
    print(len(arrive), 'arrivals,', len(arrive)-len(ids), 'queue drops,',
          sum(bool(r['tx']) and r['active']=='true' for r in rows), 'active poses')
    print('milliseconds                 p50      p95      p99      max')
    if len(arrive)>1:
        intervals = np.diff([int(r['arrival_us']) for r in arrive])
        if np.any(intervals<0):
            raise ValueError('arrival reversal')
        percentile('interarrival',intervals/1000)
    columns = {k:np.array([int(r[k]) for r in stages]) for k in stages[0] if k.endswith('_us')}
    if np.any(columns['transfer_compute_us']>columns['stereo_us']):
        raise ValueError('transfer outside stereo stage')
    parts = sum(v for k,v in columns.items() if k not in ('total_us','transfer_compute_us'))
    if np.max(np.abs(parts-columns['total_us']))>7:
        raise ValueError('stage times inconsistent')
    for name, values in columns.items():
        percentile(name[:-3], values/1000)
    if reference:
        def without_latency(items):
            return [{k:v for k,v in r.items() if k!='processing_ms'} for r in items]
        if without_latency(rows)!=without_latency(read(reference)):
            raise ValueError('tracking trace changed')
        print('All non-timing trace fields match.')


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('trace',type=Path)
    parser.add_argument('--reference',type=Path)
    args = parser.parse_args()
    check(args.trace,args.reference)
