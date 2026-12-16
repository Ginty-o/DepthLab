"""Validate a DepthLab oriented PLY against the measured pose table.
Optionally select a ball (millimetres) and report its observation history.
"""
import argparse
import csv
import numpy as np

fields = [(name, '<f4') for name in 'x y z nx ny nz confidence'.split()]
fields += [(name, '<u4') for name in 'frame tick ray'.split()]
fields.append(('normal_valid', 'u1'))


def observations(path):
    with open(path, 'rb') as f:
        def line():
            return f.readline(256).decode('ascii').strip()
        if [line() for _ in range(3)] != [
                'ply', 'format binary_little_endian 1.0',
                'comment DepthLab observations v1 mm native left']:
            raise ValueError('expected DepthLab observation archive')
        element, kind, n = line().split()
        if (element, kind) != ('element', 'vertex') or not 0 < int(n) <= 50_000_000:
            raise ValueError('bad vertex count')
        for name, code in fields:
            expected = {'<f4':'float', '<u4':'uint', 'u1':'uchar'}[code]
            if line() != f'property {expected} {name}':
                raise ValueError('unexpected layout')
        if line() != 'end_header':
            raise ValueError('unexpected header')
        offset = f.tell()
        if f.seek(0, 2) != offset + int(n)*np.dtype(fields).itemsize:
            raise ValueError('incorrect payload length')
    return np.memmap(path, fields, mode='r', offset=offset)


def check(path, poses, ball):
    a = observations(path)
    with open(poses, newline='') as f:
        ticks = {int(r['id']):int(r['tick']) for r in csv.DictReader(f)
                 if r['status']=='ok' and r['take']=='1'}
    cuts = np.r_[0, np.flatnonzero(a['frame'][1:] != a['frame'][:-1])+1, len(a)]
    seen = set()
    selected = total = valid = 0
    for lo, hi in zip(cuts, cuts[1:]):
        b = a[lo:hi]
        frame = int(b['frame'][0])
        if frame in seen or frame not in ticks or np.any(b['tick'] != ticks[frame]):
            raise ValueError('frame mismatch')
        seen.add(frame)
        xyz = np.column_stack([b[k] for k in 'xyz'])
        norm = np.linalg.norm(np.column_stack([b['n'+k] for k in 'xyz']),axis=1)
        if (not np.isfinite(xyz).all() or np.any(b['normal_valid'] > 1)
                or not np.allclose(norm,b['normal_valid'],atol=1e-5)
                or not np.isfinite(b['confidence']).all()
                or np.any(b['ray'] >= 1536*1264)
                or len(np.unique(b['ray'])) != len(b)):
            raise ValueError(f'invalid observation in frame {frame}')
        valid += int(b['normal_valid'].sum())
        if ball:
            mask = np.linalg.norm(xyz-ball[:3],axis=1) <= ball[3]
            if mask.any():
                total += int(mask.sum())
                selected += 1
                print(frame, ticks[frame], mask.sum(), round(float(np.median(b['confidence'][mask])),4))
    print(len(a), 'observations', valid, 'normals', len(seen), 'contributing frames')
    if ball:
        print(total, 'samples in ball across', selected, 'frames')


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('archive')
    parser.add_argument('poses')
    parser.add_argument('--ball', nargs=4, type=float, metavar=('X','Y','Z','R'))
    args = parser.parse_args()
    check(args.archive, args.poses, args.ball)
