"""Pool normalized stereo pattern agreement over independent exposures."""
import sys
import cv2
import numpy as np
from concurrent.futures import ThreadPoolExecutor
from sweep25 import load


def normalize(image):
    a = np.log1p(image.astype('f'))
    m = cv2.blur(a,(7,7))
    std = np.sqrt(np.maximum(0,cv2.blur(a*a,(7,7))-m*m)+.002)
    return cv2.merge([((a-m)/std).clip(-2,2), ((image>1)&(image<246))*np.minimum(1,std/.12)])


def zbuffer(col,row,depth):
    buf=np.full((1264,1536),1e5,'f')
    mask=(col>0)&(col<1535)&(row>0)&(row<1263)&(depth>0)
    np.minimum.at(buf,(np.rint(row[mask]).astype(int),np.rint(col[mask]).astype(int)),depth[mask])
    return cv2.erode(buf,np.ones((3,3),'u1'))


def collect(data,b,x,y,base,levels,seed=None,shifts=None,folds=None):
    # Score synchronized left/right texture only within a view.
    def block(index):
        acc = np.zeros((2,len(levels),*x.shape),'f')
        for i,f in enumerate(data):
            if (folds[i] if folds is not None else (i//12)%3)!=index:
                continue
            p=f['P']
            u,v,w=[a*x+c*y+d*base+e for a,c,d,e in p]
            if np.median(w)<120 or p[2,2]<.5:
                continue
            if shifts and i in shifts:
                dx,dy=shifts[i]
                u,v,w=[plane+a*dx+c*dy for plane,(a,c,_,_) in zip([u,v,w],p)]
            imgs=[normalize(a) for a in f['img']]
            if seed is not None and index!=2:
                dz=w-p[2,2]*seed
                sx=(u-p[0,2]*seed)*1320/dz+768
                sy=(v-p[1,2]*seed)*1320/dz+632
                buffers=[zbuffer(sx-k*b*1320/dz,sy,dz) for k in range(2)]
            for j,h in enumerate(levels):
                scale=1320/(w-p[2,2]*h)
                col=(u-p[0,2]*h)*scale+768
                row=(v-p[1,2]*h)*scale+632
                a,l=cv2.split(cv2.remap(imgs[0],col,row,cv2.INTER_LINEAR))
                c,r=cv2.split(cv2.remap(imgs[1],col-b*scale,row,cv2.INTER_LINEAR))
                weight=l*r
                if seed is not None and index!=2:
                    for k,buf in enumerate(buffers):
                        near=cv2.remap(buf,col-k*b*scale,row,cv2.INTER_NEAREST)
                        weight*=near+.55>=w-p[2,2]*h
                acc[0,j]+=weight*2*a*c
                acc[1,j]+=weight*(a*a+c*c+.08)
        return acc
    with ThreadPoolExecutor(3) as pool:
        return np.stack(list(pool.map(block,range(3))))


if __name__=='__main__':
    cv2.setNumThreads(1)
    b,frames=load(sys.argv[1])
    y,x=np.mgrid[-68:4:.2,-18:54:.2].astype('f')
    base=314.4-.01*x+.16*y
    heights=np.arange(-2,7.1,.2,dtype='f')
    with open(sys.argv[2],'xb') as out:
        seed=None
        shifts=None
        if len(sys.argv)>3 and sys.argv[3]=='--align':
            from register28 import register
            shifts=register(frames,b,x,y,np.load(sys.argv[4])['z'])
        elif len(sys.argv)>3:
            from patch28 import peak
            old=np.load(sys.argv[3])
            assert np.array_equal(x,old['x']) and np.array_equal(y,old['y'])
            smooth=np.stack([cv2.GaussianBlur(a,(0,0),1.2) for a in old['scores'][:2].sum(0).reshape(-1,*x.shape)])
            seed,confidence=peak(smooth.reshape(2,len(heights),*x.shape),heights,.55)
            seed[confidence<.36]=np.nan
        scores=collect(frames,b,x,y,base,heights,seed,shifts)
        np.savez(out,x=x,y=y,base=base,heights=heights,scores=scores)
