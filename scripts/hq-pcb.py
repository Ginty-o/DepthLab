"""E135. Fixed mount-pattern approximation for the E133 take, no scale fit.
Do not feed any reference or comparison results into the reconstruction.
"""
from pathlib import Path
import runpy
import sys
import numpy as np
import cv2

tools = runpy.run_path(str(Path(__file__).with_name('detail-comparison.py')))


def read(path):
    return tools['mesh'](path)+[56,-23,312]


def evaluate(p, raster):
    # Estimate local substrate plane using the nominal bare region only.
    x,y,z = p.T
    ij = np.rint(np.c_[-(y+33.4)*np.hypot(1,.16),x-17.65]*20+[600,700]).astype(int)
    def zone(mask):
        interior = cv2.erode(mask.astype('uint8'),np.ones((31,31),'uint8'))
        cols,rows = ij.T
        return (abs(cols-600)<600)&(abs(rows-700)<700)&(interior[rows.clip(0,1400),cols.clip(0,1200)]>0)
    ids = raster['ids']
    heights = raster['z']
    substrate = zone(ids==97)
    design = np.c_[x,y,np.ones(len(x))]
    error = z - (314.4-.01*x+.16*y)
    for _ in range(5):
        valid = substrate & (abs(error)<.45)
        if valid.sum()<30:
            raise ValueError('insufficient substrate')
        beta = np.linalg.lstsq(design[valid],z[valid],rcond=None)[0]
        error = z-design@beta
    measured = -error / np.linalg.norm([*beta[:2],1])
    for solid in (97,23,61,44):
        peak = heights[ids==solid].max()
        sel = zone((ids==solid)&(heights>peak-.01)) & (abs(error)<8)
        # One median per 0.25 mm XY column, report scatter and sample count.
        cell = np.floor(ij[sel]/5).astype(int)
        _,order,num = np.unique(cell[:,0]+cell[:,1]*256,return_inverse=True,return_counts=True)
        if not len(num):
            print(solid,'unobserved')
            continue
        values = measured[sel][np.argsort(order.ravel())]
        samples = [np.median(s) for s in np.split(values,np.cumsum(num)[:-1])]
        print(solid,'nominal',round(peak-np.median(heights[ids==97]),4),
              'cells',len(samples),'p10/50/90',np.percentile(samples,[10,50,90]).round(4))


if __name__ == '__main__':
    cad = np.load(sys.argv[1])
    for path in sys.argv[2:]:
        print(path)
        evaluate(read(Path(path)),cad)
