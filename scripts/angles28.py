"""Separate short blocks of the sweep for visibility-dependent fusion."""
from concurrent.futures import ThreadPoolExecutor
import sys
import numpy as np
import cv2
from temporal28 import collect,load
from register28 import register


if __name__=='__main__':
    cv2.setNumThreads(1)
    b,frames=load(sys.argv[1])
    model=np.load(sys.argv[2])
    x,y,z=[model[k] for k in ('x','y','z')]
    base=314.4-.01*x+.16*y
    levels=np.arange(-2,7.1,.2,dtype='f')
    shifts=register(frames,b,x,y,z)
    def block(start):
        sub={i-start:v for i,v in shifts.items() if start<=i<start+12}
        return collect(frames[start:start+12],b,x,y,base,levels,shifts=sub)[0].astype('e')
    with open(sys.argv[3],'xb') as out, ThreadPoolExecutor(3) as pool:
        # Original validation blocks stay out.
        starts=[i for i in range(0,len(frames),12) if i//12%3!=2 and frames[i]['P'][2,2]>.5]
        print(starts)
        np.savez(out,blocks=np.stack(list(pool.map(block,starts))),starts=starts)
