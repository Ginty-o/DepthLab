"""All-fold derivative for visual inspection only. No withheld estimate."""
from pathlib import Path
import sys
import numpy as np
from phase25 import mesh
from finish28 import blur
from patch28 import peak,refine
from compare28 import save
import runpy


def finish(path,out):
    d=np.load(path)
    x,y=d['x'],d['y']
    scores=blur(d['scores'].sum(0),1.2)
    h,c=peak(scores,d['heights'],.6,.18)
    valid=np.isfinite(h)
    h=refine(h,valid,.2)
    mesh(dict(x=x,y=y,z=d['base']-h),valid,out,label='D29 all views mm')
    print('support',valid.mean())


def reframe(path,out,x,y,z):
    read=runpy.run_path(str(Path(__file__).with_name('hq-pcb.py')))['read']
    v=read(path)
    faces=np.loadtxt(path,skiprows=10+len(v),dtype=int)[:,1:]
    save(out,v-[x-18,y+32,z-310],faces)


if __name__=='__main__':
    path=Path(sys.argv[2])
    finish(sys.argv[1],path)
    reframe(path,path.with_suffix('.display.ply'),*map(float,sys.argv[3:6]))
