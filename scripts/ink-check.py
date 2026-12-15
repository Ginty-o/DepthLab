"""Within-view ink contrast on a known matte printed plane using a saved color reference."""
from pathlib import Path
import sys
import runpy
import cv2
import numpy as np
from precision import load,fit

def inspect(samples,root,frame):
    _,_,photo=runpy.run_path(str(Path(__file__).with_name('phase-photo.py')))['read'](root,frame)
    rows=[]
    for i,t,z,s,p in load(samples):
        if len(p)<500:
            continue
        # Samples originate 4 mm in front of the reference map along the same normal.
        x,y,a,c=p.T
        h=4.-a
        b=fit(x,y,h-np.median(h))
        if b is None:
            continue
        d=h-(b[0]*x+b[1]*y)
        d-=np.median(d)
        xx,yy=np.rint(x*10+410).astype(int),np.rint(y*10+400).astype(int)
        color=cv2.cvtColor(photo,cv2.COLOR_BGR2GRAY)[yy,xx]
        dark=color<135
        white=color>200
        if min(dark.sum(),white.sum())<80:
            continue
        rows.append([i,z,np.median(h),np.median(d[dark])-np.median(d[white]),
                     np.median(abs(d[dark])),np.median(abs(d[white])),np.median(c[dark]),np.median(c[white])])
    r=np.array(rows)
    print(frame,len(r),'id range height dark-minus-white darkMAD whiteMAD darkQ whiteQ')
    print(np.percentile(r,[10,50,90],axis=0).round(4))


if __name__=="__main__":
    for frame in map(int,sys.argv[3:]):
        inspect(sys.argv[1],Path(sys.argv[2]),frame)
