"""Score full Rapid takes. Pass SLOT_COUNT TRACE.csv pairs. Optional --run for fresh DLFRs."""
import argparse
import math
from pathlib import Path
import runpy
import subprocess

here = Path(__file__).parent
lib = runpy.run_path(str(here / 'regress-tracking.py'))


def score(path, slots):
    rows = lib['read'](path)
    first = int(rows[0]['id'])
    coverage = set()
    count = usable = 0
    previous = -1
    for row in rows:
        idx = (int(row['id']) - first) % 2**32
        if idx <= previous:
            raise ValueError('duplicate or reversed frame')
        previous = idx
        if row['visual'] != 'false' or int(row['matches']):
            raise ValueError('marker assistance found')
        if (row['active'] == 'true') != (35 <= idx < 35 + slots):
            raise ValueError('only untrimmed Rapid takes are comparable')
        if row['active'] == 'true':
            coverage.add(idx)
            strong = int(row['points']) >= 4000
            usable += strong
            if row['tx']:
                if not strong:
                    raise ValueError('pose without enough depth')
                lib['pose'](row)
                count += 1
    if previous < 34 + slots:
        raise ValueError('truncated recording')
    print(f'{path.name} {count}/{slots} ({count/slots:.4%}), {slots-len(coverage)} missing, '
          f'{len(coverage)-usable} weak, {usable-count} usable without pose')
    return count, usable


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--run', type=Path, help='Studio executable, requires --output')
    parser.add_argument('--output', type=Path, help='new directory')
    parser.add_argument('--detail', action='store_true', help='retry weak pairs with detailed stereo')
    parser.add_argument('--recovery', action='store_true', help='experimental sparse recovery, audit drift separately')
    parser.add_argument('--complete', action='store_true', help='process all recorded pairs without a clock deadline')
    parser.add_argument('pairs', nargs='+')
    args = parser.parse_args()
    if len(args.pairs)%2 or bool(args.run) != bool(args.output):
        parser.error('pass SLOT_COUNT FILE pairs and use --run with --output only')
    if args.complete and not args.run:
        parser.error('--complete needs --run')
    mode = '--score-complete' if args.complete else '--score-markerless'
    if args.recovery:
        if not args.run:
            parser.error('--recovery needs --run')
        mode = '--score-recovery' if args.complete else '--score-recovery-paced'
    if args.detail:
        if not args.run or (args.complete and not args.recovery):
            parser.error('--detail needs --run. Complete mode also requires --recovery')
        mode = '--score-detail-recovery' if args.complete else '--score-detail-paced'
        if not args.recovery:
            mode = '--score-detail-default-paced'
    if args.output:
        print("Replay mode", mode, flush=True)
        args.output.mkdir()
    total = tracked = good = 0
    seen = set()
    for n, item in zip(args.pairs[::2], args.pairs[1::2]):
        slots, path = int(n), Path(item).resolve(strict=True)
        if slots <= 0 or path in seen:
            parser.error('expected distinct files and positive slot counts')
        seen.add(path)
        if args.run:
            dst = args.output / (path.stem+'.csv')
            with dst.with_suffix('.log').open('x') as log:
                subprocess.run([args.run.resolve(), mode, path, dst],
                               stdout=log, stderr=subprocess.STDOUT, check=True)
            path = dst
        count, usable = score(path, slots)
        total += slots
        tracked += count
        good += usable
    print(f'Availability {tracked}/{total} = {tracked/total:.5%}, usable {good}, '
          f'additional poses needed for 99.9% = {max(0,math.ceil(total*.999)-tracked)}')
    return int(1000*tracked < 999*total)


if __name__ == '__main__':
    raise SystemExit(main())
