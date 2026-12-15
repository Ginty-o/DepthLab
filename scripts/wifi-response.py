"""Compare wireless brightness before, during and after a supervised pulse."""
import cv2 as cv
import numpy as np
import sys
import struct
from pathlib import Path

for name in sys.argv[1:]:
    channels=[[],[],[]]
    with Path(name).open("rb") as f:
        while h:=f.read(64):
            kind,sensor,_,size,_=struct.unpack_from(">BBIII",h,2)
            if size>8*1024*1024: raise ValueError("Unsupported size")
            data=f.read(size)
            if kind==6:continue
            if len(data)!=size or data[-4:]!=bytes([254,1])*2:raise ValueError("Incomplete")
            y=cv.imdecode(np.frombuffer(data[:-4],np.uint8),cv.IMREAD_GRAYSCALE)
            if (kind,sensor)==(7,0):
                channels[2].append(y.mean())
            elif (kind,sensor)==(0,16):
                for i,v in enumerate(np.split(y,2)):channels[i].append(v.mean())
            else:raise ValueError("Unknown image")
    print(Path(name).stem)
    for v in channels:
        a=np.median(v[5:15])
        print("frames, baseline, peak, final, count above 1.5x",len(v),round(a,2),round(max(v[5:]),2),round(np.median(v[-10:]),2),sum(x>a*1.5 for x in v[5:]))
