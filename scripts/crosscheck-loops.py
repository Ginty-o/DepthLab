"""Five-fold leave-link-out scoring across all feature sources, in millimeters."""
import csv
import runpy
from pathlib import Path
import subprocess
import sys
import tempfile
import numpy as np

audit=runpy.run_path(str(Path(__file__).with_name("closure.py")))


def check(exe,trace,links,out):
    _,ticks,base=audit['g']['trajectory'](trace)
    with open(links,newline='') as f:
        reader=csv.reader(f)
        header=next(reader)
        rows=list(reader)
    groups={}
    for row in rows:
        i,j,t,u=map(int,row[:4])
        if t!=ticks[i] or u!=ticks[j]:
            raise ValueError('link time mismatch')
        if u-t>30000:
            groups.setdefault((i,j),set()).add(tuple(map(float,row[4:10])))
    results=[]
    def residual(poses,i,j):
        a=np.asarray(sorted(groups[i,j]))
        err=audit['world'](poses,j,a[:,:3])-audit['world'](poses,i,a[:,3:])
        return np.median(np.linalg.norm(err,axis=1))
    with tempfile.TemporaryDirectory(dir='local') as tmp:
        for k in range(5):
            excluded=set(sorted(groups)[k::5])
            train=Path(tmp)/f'train{k}.csv'
            pose=Path(tmp)/f'pose{k}.csv'
            with train.open('x',newline='') as f:
                w=csv.writer(f)
                w.writerow(header)
                w.writerows(row for row in rows if tuple(map(int,row[:2])) not in excluded)
            run=subprocess.run([exe,'--close-loops',trace,train,pose],capture_output=True)
            candidate=base
            if run.returncode:
                print('fold',k,'abstained, raw retained',run.stderr.decode().strip())
            else:
                _,times,candidate=audit['g']['trajectory'](pose)
                if times!=ticks or candidate.keys()!=base.keys():
                    raise ValueError('trajectory support changed')
            for i,j in sorted(excluded):
                results.append([i,j,k,int(run.returncode==0),residual(base,i,j),residual(candidate,i,j)])
    with open(out,'x',newline='') as f:
        w=csv.writer(f)
        w.writerow(['i','j','fold','accepted','raw_mm','checked_mm'])
        w.writerows(results)
    arr=np.array(results)
    print(trace,len(results),'held-out links, corrected',int(arr[:,3].sum()),
          'improved',sum(arr[:,5]<arr[:,4]),'median/p90/max raw and candidate')
    print(np.percentile(arr[:,4:],[50,90,100],axis=0).round(4))


if __name__=='__main__':
    check(*sys.argv[1:])
