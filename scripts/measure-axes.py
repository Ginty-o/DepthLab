"""Owner-guided orientation observations. Use relative axes and retain raw units."""
from pathlib import Path
import numpy as np
import sys
root=Path(sys.argv[1])
b=np.fromfile(root/"motion.bin","u1").reshape(-1,240)
s=b[:,80:].copy().view("<u2").reshape(-1,8)
t=np.repeat(b[:,:8].copy().view("<u8").ravel(),10)/1e6
tick=s[:,0].astype("i8")*65536+s[:,1]
assert np.isin(np.diff(tick)%2**32,[12,13]).all()
v=s[:,2:].view("<i2").astype(float)
starts=[float(x.split()[0])/1000 for x in (root/"prompts.txt").read_text().splitlines()]
assert len(starts) in [7,10] and t[-1]>72
end=9.5 if len(starts)==7 else 6.6
for i,start in enumerate(starts):
    tail=v[(t>=start+end-2.1)&(t<start+end)]
    print(i,tail.mean(0).round(1),"sd",tail.std(0).round(1))
reference=np.median(v[(t>3)&(t<6),3:],axis=0)
for i,start in enumerate(starts):
    a=v[(t>=start-0.4)&(t<start+end-1.1),3:]-reference
    print(i,"integral raw sec",np.round(a.sum(0)*t[-1]/len(t),1))
