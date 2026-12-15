"""Estimate relative frame lag from horizontal chart motion. No geometry output."""
import sys
from pathlib import Path
import numpy as np
import cv2 as cv
root=Path(sys.argv[1])
raw=np.memmap(root/"ep83.bin",mode="r",dtype="u1")
rows=[l.split(",") for l in root.with_suffix(".txt").read_text(encoding="utf-8-sig").splitlines() if l.startswith("frame,")]
cv.setNumThreads(3)
signals={}
for ch in ("mono0","mono16","luma"):
    mono=ch!="luma"
    y,x=(1263,1536) if mono else (1200,1920)
    prev=None
    trace=[]
    for _,offset,c,idx,t,*_ in rows:
        if c!=ch:
            continue
        p=int(offset)+(1536 if mono else 64)
        a=raw[p:p+y*x].reshape(y,x)
        a=cv.resize(a,(x//3,y//3),interpolation=cv.INTER_AREA)
        a=cv.GaussianBlur(a,(5,5),0)
        lo,hi=np.percentile(a[::4,::4],[2,98])
        a=np.clip((a.astype(float)-lo)*220/max(hi-lo,1),0,255).astype('uint8')
        if prev is not None:
            q=cv.goodFeaturesToTrack(prev,200,0.01,10)
            if q is not None:
                f,ok,err=cv.calcOpticalFlowPyrLK(prev,a,q,None,winSize=(23,23),maxLevel=3)
                dx=(f-q)[(ok==1)&(err<25),0]
                if len(dx)>8:
                    trace.append((int(t),float(np.median(dx))))
        prev=a
    print(ch,len(trace))
    if len(trace)<20:
        raise ValueError("Insufficient texture for motion estimate")
    signals[ch]=np.array(trace)
ref=signals["mono0"]
print("reference velocity spread",np.percentile(ref[:,1],[5,95]))
for ch in ["mono16","luma"]:
    t,v=signals[ch].T
    grid=ref[4:-4,0]
    scores=np.array([np.corrcoef(ref[4:-4,1],np.interp(grid+d,t,v))[0,1] for d in range(-1500,1501,10)])
    print(ch,"peak lag ticks",np.argmax(scores)*10-1500,"peak correlation",round(max(scores),4),"whole-frame lag correlations",scores[::50].round(3))
