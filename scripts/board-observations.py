"""E70 upright board observations. Marker model inferred from this board only."""
import cv2 as cv,numpy as np

def frames(label):
 d='local/'+label
 b=np.memmap(d+'/ep83.bin',dtype='u1',mode='r')
 data={k:[] for k in ['mono0','mono16','luma']}
 for line in open(d+'.txt'):
  if not line.startswith('frame,'):continue
  _,offset,c,i,t,*_=line.split(',')
  o=int(offset)+(64 if c=='luma' else 1536)
  y,x=(1200,1920) if c=='luma' else (1263,1536)
  data[c].append(b[o:o+x*y].reshape(y,x)[::-1,::-1])
 return data

import sys

def rings(img,threshold):
 _,b=cv.threshold(img.astype('uint8'),threshold,255,cv.THRESH_BINARY)
 cs,h=cv.findContours(b,cv.RETR_TREE,cv.CHAIN_APPROX_NONE)
 centers=[]
 for i,c in enumerate(cs):
  if len(c)<60 or h[0,i,2]<0:continue
  (x,y),(w,d),_=cv.fitEllipse(c)
  if not 20<w<115 or w/d<.55:continue
  if abs(cv.contourArea(c)/(w*d*np.pi/4)-1)>.10:continue
  child=h[0,i,2]
  children=[]
  while child>=0:
   children.append(cs[child])
   child=h[0,child,0]
  z=max(children,key=cv.contourArea)
  if len(z)<25:continue
  (a,b),(u,v),_=cv.fitEllipse(z)
  if np.hypot(x-a,y-b)<3 and .36<u/w<.82:centers.append((x,y,w))
 return np.array(centers)

grid=np.float64([(x,y) for y in range(5) for x in sorted(list(range(7))+{1:[2.5,3.5],3:[1.5,2.5,4.5]}.get(y,[]))])
anchors=np.float32([[3,1],[1.5,3],[2.5,3],[4.5,3]])
def assign(q):
 if len(q)<30: return None
 large=q[q[:,2]>1.45*np.median(q[:,2])]
 if len(large)!=4:return None
 top=large[:,1].argmin()
 row=np.delete(large,top,axis=0)
 marks=np.vstack([large[top],row[row[:,0].argsort()]])[:,:2]
 h=cv.estimateAffine2D(anchors,marks.copy(),ransacReprojThreshold=25)[0]
 if h is None:return None
 pred=cv.transform(grid[None],h)[0]
 for limit in (65,28,12):
  dist=np.linalg.norm(pred[:,None,:]-q[None,:,:2],axis=2)
  ids=dist.argmin(1)
  good=dist.min(1)<limit
  if good.sum()<24 or np.unique(ids[good]).size!=good.sum():return None
  H,_=cv.findHomography(grid[good],q[ids[good],:2])
  pred=cv.perspectiveTransform(grid[None],H)[0]
 return good,q[ids,:2]

from pathlib import Path
def cam(root,name):
 a=np.fromfile(Path(root)/'FAST'/(name+'CCF_bin.txt'),'<f8')
 K=np.array([[a[0],0,a[2]],[0,a[1],a[3]],[0,0,1]])
 return K,a[5:10],a[13:22].reshape(3,3),a[10:13,None]

def pose(label):
    obs=[]
    for c,images in frames(label).items():
     a=np.mean(images[-20:],axis=0)
     sets=[assign(rings(cv.GaussianBlur(a,(5,5),1),k)) for k in (range(3,11) if c!='luma' else range(16,43,2))]
     candidates=[x for x in sets if x is not None]
     if not candidates:raise ValueError("No valid upright ring pattern")
     good=np.any([x[0] for x in candidates],axis=0)
     q=np.array([np.median([v[i] for mask,v in candidates if mask[i]],axis=0) if good[i] else [np.nan,np.nan] for i in range(len(grid))])
     print(c,good.sum(),grid[~good])
     if c!="luma" and not good.all():raise ValueError("Missing stereo markers")
     obs.append(([1919,1199] if c=='luma' else [1535,1263])-q)
    l,r,t=[cam('local/e49/after',name) for name in ('Left','Right','Tex')]
    P=np.column_stack((grid,np.zeros(len(grid))))
    ok,rot,tr=cv.solvePnP(P,obs[0],*l[:2])
    if not ok or tr[2,0]<=0:raise ValueError("Invalid board pose")
    def err(dest,target,pitch):
     R=dest[2]@l[2].T
     q=cv.projectPoints(P*pitch,R@cv.Rodrigues(rot)[0],R@(tr*pitch-l[3])+dest[3],*dest[:2])[0].reshape(-1,2)
     return np.sqrt(np.nanmean(((q-target)**2).sum(1)))
    pitch=min(np.arange(25.,38.,.01),key=lambda p:err(r,obs[1],p))
    print("pitch fitted to right",round(pitch,3),"RMS left right texture",*[round(err(d,q,pitch),3) for d,q in zip([l,r,t],obs)])
    print("fixed 32",*[round(err(d,q,32.),3) for d,q in zip([l,r,t],obs)])
    return cv.Rodrigues(rot)[0],tr.flatten()*32,np.array([err(d,q,32.) for d,q in zip([l,r,t],obs)])

if __name__=="__main__":
    pose(sys.argv[1])
