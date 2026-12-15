"""Synthetic checks for D16. Run with python scripts/test-detail.py."""
import runpy
from pathlib import Path
import cv2
import numpy as np


def module(name):
    return runpy.run_path(str(Path(__file__).with_name(name+'.py')))


def registration():
    m = module("phase-photo")
    rng = np.random.default_rng(16)
    a = cv2.GaussianBlur(rng.integers(0,256,(420,480,3),np.uint8),(3,3),.8)
    offset = np.float32([7.25,-4.75])
    b = cv2.warpAffine(a,np.column_stack([np.eye(2),offset]),(480,420))
    b[120:180,200:300] = 0
    grid = np.indices(a.shape[:2],dtype='f')[::-1].transpose(1,2,0).copy()
    aligned,ok = m["register"](a,b,grid)
    e = np.linalg.norm(aligned-grid-offset,axis=2)[ok]
    print("alignment coverage, median and p95 pixels",ok.mean(),np.percentile(e,[50,95]))
    assert ok.mean()>.75 and np.percentile(e,95)<.2
    assert not ok[130:160,205:280].any()
    assert not m["register"](a,b*0,grid)[1].any()


def sampling():
    # Independently sampled shifted sinusoidal target above a single eye's Nyquist limit.
    take = module("phase-photo")["phase_sample"]
    grid = np.indices((128,128),dtype='f')[::-1].transpose(1,2,0)
    def signal(x):
        return 126+80*np.sin(2*np.pi*.31*x)
    truth = signal(grid[:,:,0])
    sums, weights = np.zeros_like(truth),np.zeros_like(truth)
    for x,y in [(0,0),(0,1),(1,0),(1,1)]:
        raw = signal(np.arange(64)*2+x)[None,:]+np.zeros((64,64))
        sample,w = take(raw[:,:,None],(grid-[x,y])/2)
        sums += sample[:,:,0]*w
        weights += w
        if x==y==0:
            baseline = np.mean(abs(cv2.resize(raw,(128,128))-truth))
    err = np.mean(abs(sums/weights-truth))
    print("ideal shifted sampling MAE single and combined",baseline,err)
    assert err < baseline*.5


def geometry():
    raster = module("pcb-reference")["raster"]
    tri = np.array([[[0.,0.,0.],[0,4,0],[4,0,0]],[[1,1,.05],[3,1,.05],[1,3,.05]]])
    h,ids = raster(tri,[8,9],(5,5))
    assert h[1,1]==.05 and ids[0,0]==8 and ids[4,4]==-1
    tiles = module("relief-tiles")
    mask = np.zeros((1240,1040),np.int8)
    for (a,b,c,d),box in tiles["tiles"]([-27,25,-32,30,-7.8,1.7],.05,2):
        mask[c:d,a:b] += 1
        assert box[1]-box[0]>26
    assert (mask==1).all()


if __name__=="__main__":
    registration()
    sampling()
    geometry()
