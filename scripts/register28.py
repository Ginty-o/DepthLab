"""Image-plane alignment of log IR cues, trained and gated on distinct tiles."""
import numpy as np
import cv2
from sweep25 import sample


def contrast(image):
    a = cv2.GaussianBlur(image,(0,0),1.5)
    hp = a-cv2.GaussianBlur(a,(0,0),6)
    return np.clip(hp/np.sqrt(cv2.GaussianBlur(hp**2,(0,0),6)+.008),-2,2)


def register(data,b,x,y,surface):
    import concurrent.futures
    z=np.where(np.isfinite(surface),surface,314.4-.01*x+.16*y)
    use=[i for i,f in enumerate(data) if i//12%3!=2 and f['P'][2,2]>.5]
    def get(i):
        a=sample(data[i],b,x,y,z)
        return contrast(np.log1p(a.astype('f')).mean(0))
    with concurrent.futures.ThreadPoolExecutor(4) as pool:
        views=list(pool.map(get,use))
    target=np.median(views,axis=0)
    v,u=np.indices(x.shape,dtype='f')
    fit=((v//40+u//40)%2==0).astype('u1')
    held=(fit==0)&(v>14)&(v<len(x)-14)&(u>14)&(u<x.shape[1]-14)
    def score(a):
        return np.corrcoef(a[held],target[held])[0,1]
    def warp(a):
        try:
            _,m=cv2.findTransformECC(target,a,np.eye(2,3,dtype='f'),cv2.MOTION_EUCLIDEAN,
                (3,25,.0001),fit,3)
        except cv2.error:
            return None
        moved=cv2.warpAffine(a,m,x.shape[::-1],flags=cv2.INTER_LINEAR|cv2.WARP_INVERSE_MAP)
        dx,dy=[k*u+l*v+t for k,l,t in m]
        dx-=u
        dy-=v
        if score(moved)>max(.38,score(a)+.003) and np.hypot(dx,dy).max()<9:
            return dx*(x[0,1]-x[0,0]),dy*(y[1,0]-y[0,0])
    with concurrent.futures.ThreadPoolExecutor(4) as pool:
        result={i:w for i,w in zip(use,pool.map(warp,views)) if w is not None}
    print(len(result),'accepted of',len(use))
    return result
