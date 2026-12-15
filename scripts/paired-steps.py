"""Compare paired, isolated two-land PLY exports in mm. Never fit scale."""
from pathlib import Path
import argparse
import runpy
import numpy as np

bench = runpy.run_path(str(Path(__file__).with_name("plane-bench.py")))


def summary(values, reference, uncertainty):
    h=np.asarray(values)
    if h.ndim!=2 or h.shape[1]!=2 or len(h)<3 or not np.isfinite(h).all():
        raise ValueError("need three or more complete, finite pairs")
    if not 0<=uncertainty<reference or not np.isfinite(reference):
        raise ValueError("supply a positive height and its reference uncertainty in mm")
    print("DepthLab and EXStar in mm, ordered by paired acquisition")
    print(h.round(5))
    print("median signed error", np.median(h-reference,axis=0).round(5))
    print("range",np.ptp(h,axis=0).round(5))
    print("paired absolute error difference, DepthLab minus EXStar",
          np.round(np.median(abs(h[:,0]-reference)-abs(h[:,1]-reference)),5))
    upper=abs(h-reference).max(axis=0)+uncertainty
    print("largest absolute error plus reference allowance",upper.round(5))
    print("inside 0.05 on every tested height",upper<=.05)
    return upper


def test():
    rng=np.random.default_rng(22)
    values=[]
    for shape in range(3):
        pair=[]
        for bias in (.012,.082):
            p=rng.uniform(-40,40,(9000,3))
            x,y,_=p.T
            upper=[x>0,x*x+y*y<600,abs(y)<15][shape]
            p[:,2]=upper*(4+bias)+rng.normal(0,.017,len(p))
            p=p@np.linalg.qr(rng.normal(size=(3,3)))[0]+111
            pair.append(bench['report'](p,4,.15))
        values.append(pair)
    a,b=summary(values,4,.01)
    assert a<.05<b
    assert np.max(abs(np.array(values)-[4.012,4.082]))<.006
    precision=runpy.run_path(str(Path(__file__).with_name("precision.py")))
    z=np.zeros((250,300))
    z[:,145:151]=.15
    z[20:30,20:30]=np.nan
    a=z+rng.normal(0,.012,z.shape)
    b=z+rng.normal(0,.012,z.shape)
    a[110:120,100:110]+=.4
    keep,edges=precision["edge_consensus"](a,b,(a+b)*.5,z)
    result=precision["stabilize"](keep,edges)
    assert np.array_equal(np.isnan(result),np.isnan(z))
    assert abs(np.median(result[:,145:151])-.15)<.005
    assert not edges[110:120,100:110].any()
    assert np.std(result[50:90,50:90])<np.std(keep[50:90,50:90])
    print("paired steps, narrow ridge, single-fold artifact and hole checks passed")


if __name__=="__main__":
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--pair",nargs=2,action="append",metavar=("DEPTHLAB","EXSTAR"))
    parser.add_argument("--step",type=float)
    parser.add_argument("--uncertainty",type=float)
    parser.add_argument("--tol",type=float,default=.25)
    args=parser.parse_args()
    if args.pair:
        paths=[Path(f).resolve(strict=True) for pair in args.pair for f in pair]
        if (len(set(paths))!=len(paths) or len(paths)<6 or args.uncertainty is None
                or args.step is None or not args.step>4*args.tol>0):
            parser.error("provide at least three unique pairs, step > 4x positive tolerance and uncertainty")
        summary([[bench["report"](bench["read"](f),args.step,args.tol)
                  for f in pair] for pair in args.pair],args.step,args.uncertainty)
    else:
        test()
