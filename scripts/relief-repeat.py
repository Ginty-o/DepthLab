"""Compare disjoint DepthLab relief rebuilds. NumPy, no best-fit registration."""
import argparse
import numpy as np


def grid(path, plane, bounds, pitch):
    with open(path) as f:
        if f.readline().strip() != 'ply' or not f.readline().startswith('format ascii'):
            raise ValueError('expected an ASCII DepthLab PLY')
        n = 0
        for line in f:
            if line.startswith('element vertex '):
                n = int(line.split()[-1])
            if line.strip() == 'end_header':
                break
        if not n:
            raise ValueError('no vertices')
        v = np.loadtxt(f, max_rows=n, usecols=(0, 1, 2), ndmin=2)
    normal = np.array(plane[3:])
    normal /= np.linalg.norm(normal)
    up = [0, 1, 0] if abs(normal[1]) < .98 else [1, 0, 0]
    u = np.cross(up, normal)
    u /= np.linalg.norm(u)
    x, y, z = ((v - plane[:3]) @ np.stack([u, np.cross(normal, u), normal]).T).T
    a, b, c, d = bounds
    col, row = (np.array([x - a, y - c]) / pitch)
    i, j = np.rint([row, col]).astype(int)
    out = np.full((int((np.float32(d)-np.float32(c))/np.float32(pitch))+1,
                   int((np.float32(b)-np.float32(a))/np.float32(pitch))+1), np.nan)
    if (not np.isfinite(v).all() or np.max(np.abs([i-row, j-col])) > .01
            or i.min() < 0 or j.min() < 0 or i.max() >= len(out) or j.max() >= out.shape[1]):
        raise ValueError('bounds, pitch or orientation disagree')
    out[i, j] = z
    if np.isfinite(out).sum() != n:
        raise ValueError('multiple surfaces in a column')
    return out


def compare(a, b, width):
    # Non-overlapping area averages require >=80% common support.
    mask = np.isfinite(a+b)
    h, w = np.array(a.shape)//width
    def blocks(x):
        return x[:h*width, :w*width].reshape(h, width, w, width).sum((1, 3))
    count = blocks(mask)
    ok = count >= .8*width**2
    diff = blocks(np.where(mask, a-b, 0))[ok]/count[ok]
    if not diff.size:
        print('No common support')
        return
    e = abs(diff)
    print(f'{width}x{width} cells, {len(e)}/{count.size} supported, signed median {np.median(diff):.5f} mm, '
          f'absolute median {np.median(e):.5f} p95 {np.percentile(e,95):.5f} mm, '
          f'within 0.05 mm {np.mean(e<=.05):.2%}')


if __name__ == '__main__':
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument('files', nargs=2)
    p.add_argument('--plane', type=float, nargs=6, required=True)
    p.add_argument('--bounds', type=float, nargs=4, required=True)
    p.add_argument('--pitch', type=float, required=True)
    args = p.parse_args()
    pair = [grid(f, args.plane, args.bounds, args.pitch) for f in args.files]
    for n in sorted({1, *[round(mm/args.pitch) for mm in (.25, .5, 1., 2.)]}):
        if n > 0:
            compare(*pair, n)
