"""Read-only central 240 x 240 pixels, using the SDK's provisional full-range preview convention."""
import sys
import numpy as np
from pathlib import Path
def white(path):
    root=Path(path)
    b=np.memmap(root/"ep83.bin",mode="r",dtype="u1")
    offsets=[int(x[1])+64 for line in root.with_suffix(".txt").read_text(encoding="utf-8-sig").splitlines() if line.startswith("frame,") and (x:=line.split(","))[2]=="luma"]
    channels=[]
    for o in offsets[-40:]:
        y=b[o:o+2304000].reshape(1200,1920)[480:720,840:1080].astype(float)
        u,v=b[o+2304000:o+3456000].reshape(600,960,2)[240:360,420:540].astype(float).transpose(2,0,1)-128
        u,v=[a.repeat(2,0).repeat(2,1) for a in [u,v]]
        rgb=np.stack([y+359*v/256,y-(88*u+183*v)/256,y+454*u/256])
        clipped=(rgb>=255)|(rgb<=0)
        valid=~clipped.any(axis=0)
        channels.append([*rgb[:,valid].mean(axis=1),y.std(),clipped.mean()])
    print("frames",len(channels),"mean RGB, luma SD, clipped fraction",np.mean(channels,0).round(4))
    print("between-frame SD",np.std(channels,0).round(4))
    return np.asarray(channels)

if __name__=="__main__":
    white(sys.argv[1])
