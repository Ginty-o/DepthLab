"""Robust rigid registration to an observed local relief map. Units mm."""
import numpy as np
import cv2
from cloud29 import display


def raster(v):
    a=np.full(400**2,np.nan,'f')
    x,y,z=v.T
    i,j=np.rint(v[:,:2]*5+200).astype(int).T
    ok=(i>=0)&(j>=0)&(i<400)&(j<400)&(z>-7)&(z<2)
    key=i[ok]+j[ok]*400
    ids,start,count=np.unique(np.sort(key),return_index=True,return_counts=True)
    a[ids]=z[ok][np.lexsort((z[ok],key))[start+count//2]]
    return a.reshape(400,400)


def pyramid(h):
    for sigma in (6,2.5,1):
        def blur(q):
            return cv2.GaussianBlur(q,(0,0),sigma)
        w=blur(np.isfinite(h).astype('f'))
        z=blur(np.nan_to_num(h))/np.maximum(.001,w)
        y,x=np.gradient(z,.2)
        yield np.stack((x,y,z,w),axis=-1)


def apply(t,v):
    return v@t[:3,:3].T+t[:3,3]


def fit(ref,v,init=None):
    t=np.eye(4) if init is None else init.copy()
    for level,img in enumerate(ref):
        for _ in range(12):
            pts=apply(t,v)
            ij=(pts[:,:2]*5+200).astype('f')
            a,b,h,w=cv2.remap(img,ij[:,None],None,cv2.INTER_LINEAR)[:,0].T
            ok=(w>.23)&(abs(pts[:,:2])<35).all(1)
            if ok.sum()<100:
                return t
            n=np.c_[-a[ok],-b[ok],np.ones(ok.sum())]
            xyz=pts[ok]
            err=xyz[:,2]-h[ok]
            weight=1/(1+(err/[1.2,.55,.25][level])**2)
            J=np.c_[np.cross(xyz,n),n]
            step=np.linalg.solve((J.T*weight)@J+np.eye(6)*.01,-J.T@(weight*err))
            move=np.eye(4)
            move[:3,:3]=cv2.Rodrigues(step[:3])[0]
            move[:3,3]=step[3:]
            t=move@t
            if np.linalg.norm(step)<.001:
                break
    return t


def metric(ref,v):
    i,j=np.rint(v[:,:2]*5+200).astype(int).T
    k=(i>=0)&(j>=0)&(i<400)&(j<400)
    h=ref[j[k],i[k]]
    e=abs(v[k,2]-h)
    good=np.isfinite(e)
    relief=good&(h<-.65)
    return [good.sum()/max(len(v),1),*(np.percentile(e[good],[50,90]) if good.any() else [99,99]),
            np.mean(e[relief]<.35) if relief.sum()>40 else 0]


def grid(tag):
    data=np.load('local/'+tag+'29cloud.npz')
    return data,[data[str(i)] for i in range(len(data['P']))]


def target():
    # D28 DepthLab evaluation frame, never the vendor or CAD mesh.
    a=np.load('local/update28.npz')
    v=np.stack([a[k] for k in 'xyz'],axis=-1)
    return apply(np.linalg.inv(display),v[np.isfinite(v).all(2)])


def main():
    cv2.setNumThreads(1)
    d,clouds=grid('a')
    anchor=np.vstack(clouds[:8])
    ref=raster(anchor)
    maps=list(pyramid(ref))
    old=target()
    align=fit(list(pyramid(raster(old))),anchor[::50])
    print('to D28',align)
    for tag in 'ab':
        d,clouds=grid(tag)
        transforms=[]
        rows=[]
        for i,c in enumerate(clouds):
            # Withhold every fifth sample from pose fit.
            v=c[::11]
            t=fit(maps,v[np.arange(len(v))%5!=0]) if len(v)>500 else np.eye(4)
            test=v[::5]
            transforms.append(t)
            rows.append([i,*d['stats'][i],*metric(ref,test),*metric(ref,apply(t,test)),*t[:3,3]])
        a=np.array(rows)
        print(tag,a[::10,5:].round(2))
        with open('local/'+tag+'29fit.npz','xb') as file:
            np.savez(file,T=transforms,align=align,rows=a)
        np.savetxt('local/'+tag+'29fit.csv',a,delimiter=',',header='index,clip,visible,sharp,contrast,before_overlap,before50,before90,before_feature,overlap,p50,p90,feature,tx,ty,tz')


if __name__=='__main__':
    main()
