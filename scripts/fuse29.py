"""D29 local mode fusion. Uses native stereo samples, never CAD or Hub input."""
from pathlib import Path
import sys
import numpy as np
import cv2
from fit29 import grid,apply,display,raster
from phase25 import mesh


def select(rows):
    quality=rows[:,12]*rows[:,9]*(1-rows[:,1])*rows[:,3]/(.2+rows[:,11])
    good=(rows[:,9]>.72)&(rows[:,10]<.21)&(rows[:,11]<.72)&(rows[:,12]>.55)
    # Cap repeated dwell votes, reserve separate time blocks for validation.
    for i in range(0,len(rows),4):
        block=np.arange(i,min(i+4,len(rows)))
        candidates=block[good[block]]
        if len(candidates):
            yield int(candidates[quality[candidates].argmax()])


def views():
    for tag in 'ab':
        data,clouds=grid(tag)
        f=np.load('local/'+tag+'29fit.npz')
        rows=f['rows']
        ids=list(select(rows))
        print(tag,ids,'median original vs fit',np.median(rows[ids][:,[6,7,10,11]],0))
        for i in ids:
            yield tag,i,apply(f['align']@f['T'][i],clouds[i]).astype('f')


def modes(maps):
    # One vote per view per cell. Compare every local height hypothesis.
    a=np.sort(np.stack(maps),axis=0)
    best=np.zeros(a.shape[1:],np.int16)
    seed=np.full(best.shape,np.nan,'f')
    for z in a:
        count=(abs(a-z)<.24).sum(0)
        ok=count>best
        seed[ok]=z[ok]
        best[ok]=count[ok]
    ok=abs(a-seed)<.24
    mid=np.where(ok,a,0).sum(0)/np.maximum(1,best)
    second=np.zeros_like(best)
    for z in a:
        alt=np.where(abs(z-mid)>.55,(abs(a-z)<.24).sum(0),0)
        second=np.maximum(alt,second)
    return np.where((best>=3)&(best>second),mid,np.nan),best,second


def refine(seed,clouds,pitch):
    # Compact spatial kernel over original samples. Never use a filled hole as evidence.
    n=round(72/pitch)
    y,x=np.mgrid[:n,:n].astype('f')*pitch-36
    prior=cv2.remap(seed,x*5+200,y*5+200,cv2.INTER_NEAREST)
    total=np.zeros_like(x)
    weight=np.zeros_like(x)
    votes=np.zeros_like(x)
    sigma=.105
    for c in clouds:
        i,j=np.rint(c[:,:2].T*5+200).astype(int)
        near=seed[j.clip(0,399),i.clip(0,399)]
        err=c[:,2]-near
        k,l=np.rint((c[:,:2].T+36)/pitch).astype(int)
        ok=(k>=0)&(l>=0)&(k<n)&(l<n)&(abs(err)<.42)
        key=k[ok]+n*l[ok]
        w=(1-(err[ok]/.42)**2)**2
        def accum(v):
            a=np.bincount(key,weights=v,minlength=n*n).reshape(n,n).astype('f')
            return cv2.GaussianBlur(a,(0,0),sigma/pitch)
        count=accum(w)
        votes+=count>.03*(pitch/.1)**2
        total+=accum(w*c[ok,2])
        weight+=count
    z=total/np.maximum(.00001,weight)
    valid=(votes>=3)&(abs(z-prior)<.28)
    z=np.where(valid,z,np.nan)
    for _ in range(4):
        sums=np.zeros_like(z)
        count=np.zeros_like(z)
        pad=np.pad(z,1,constant_values=np.nan)
        for i,j in np.ndindex(3,3):
            delta=pad[i:i+n,j:j+n]-z
            w=np.maximum(0,1-(np.nan_to_num(delta,nan=1)/.25)**2)**2
            sums+=w*np.nan_to_num(delta)
            count+=w
        z+=sums/np.maximum(1,count)
    return x,y,z,votes


def export(path,surface):
    x,y,z,votes=surface
    valid=np.isfinite(z)
    print(path,'supported',valid.mean(),'votes',np.median(votes[valid]),flush=True)
    with path.with_suffix('.npz').open('xb') as f:
        np.savez_compressed(f,x=x,y=y,z=z,votes=votes)
    v=np.stack((x,y,z),axis=-1)@display[:3,:3].T+display[:3,3]
    mesh(dict(zip('xyz',v.transpose(2,0,1))),valid,path,label='E139 registered stereo mm')


def main(prefix):
    cv2.setNumThreads(1)
    selected=list(views())
    train=[c for tag,i,c in selected if i//12%3!=2]
    check=[c for tag,i,c in selected if i//12%3==2]
    print('split',len(train),len(check))
    seed,best,other=modes([raster(c) for c in train])
    held=modes([raster(c) for c in check])[0]
    err=abs(seed-held)[20:380,20:380]
    print('split overlap, p50/90, >.5',np.isfinite(err).mean(),np.nanpercentile(err,[50,90]),
          np.mean(err[np.isfinite(err)]>.5),flush=True)
    clouds=[c for _,_,c in selected]
    seed,best,other=modes([raster(c) for c in clouds])
    for pitch in (.2,.1,.05):
        export(Path(prefix+str(round(pitch*100))+'.ply'),refine(seed,clouds,pitch))


if __name__=='__main__':
    main(sys.argv[1])
