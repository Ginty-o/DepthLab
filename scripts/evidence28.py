"""Independent binocular scores in local camera-facing patches. Geometry only."""
import sys
from concurrent.futures import ThreadPoolExecutor
import numpy as np
import cv2
import sweep25


def agreement(pair, size):
    a, b = pair.astype('f')
    mask = ((a > 1) & (a < 248) & (b > 1) & (b < 248)).astype('f')
    a, b = np.log1p(a), np.log1p(b)
    v = cv2.merge([mask, a*mask, b*mask, a*a*mask, b*b*mask, a*b*mask])
    w, x, y, xx, yy, xy = cv2.split(cv2.blur(v, (size, size)))
    va, vb = np.maximum(xx*w-x*x, 0), np.maximum(yy*w-y*y, 0)
    corr = (xy*w-x*y)/np.sqrt((va+.002)*(vb+.002))
    return corr.clip(-1, 1), (w > .85)*np.minimum(np.minimum(va,vb)/.012, 1)


def volume(data, baseline, x, y, base, pitch, heights, width):
    size = 2*round(width/(2*pitch))+1
    def layer(h):
        sums = np.zeros((3, 2, *x.shape), 'f')
        for i, f in enumerate(data):
            pair = sweep25.sample(f, baseline, x, y, base-h)
            c, w = agreement(pair, size)
            # Separate consecutive temporal blocks and keep a third fold for verification.
            s = sums[(i//4)%3]
            s[0] += c*w
            s[1] += w
        return sums
    with ThreadPoolExecutor(5) as pool:
        return np.stack(list(pool.map(layer, heights)), axis=2)


if __name__ == '__main__':
    cv2.setNumThreads(1)
    b, frames = sweep25.load(sys.argv[1])
    pitch, width = map(float, sys.argv[3:5])
    bounds = list(map(float, sys.argv[5:])) or [-64, 8, -16, 56]
    y, x = np.mgrid[bounds[0]:bounds[1]:pitch, bounds[2]:bounds[3]:pitch].astype('f')
    base = 314.4-.01*x+.16*y
    heights = np.arange(-2, 7.1, .2, dtype='f')
    with open(sys.argv[2], 'xb') as out:
        scores = volume(frames, b, x, y, base, pitch, heights, width)
        np.savez(out, x=x, y=y, base=base, heights=heights, scores=scores)
