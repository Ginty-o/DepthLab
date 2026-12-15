import cv2 as cv, numpy as np

def frames(label):
 d='local/chart-'+label
 b=np.memmap(d+'/ep83.bin',dtype='u1',mode='r')
 data={k:[] for k in ['mono0','mono16','luma']}
 for line in open(d+'.txt'):
  if not line.startswith('frame,'):continue
  _,offset,c,i,t,*_=line.split(',')
  o=int(offset)+(64 if c=='luma' else 1536)
  y,x=(1200,1920) if c=='luma' else (1263,1536)
  data[c].append(b[o:o+x*y].reshape(y,x)[::-1,::-1])
 return data
def detect(data):
 hs={}
 for c,v in data.items():
  avg=np.mean(v[-16:],axis=0)
  l,h=np.percentile(avg,[2,98])
  a=np.clip((avg-l)*240/(h-l),0,255).astype('u1')
  ok,q=cv.findChessboardCornersSB(a,(9,6),flags=cv.CALIB_CB_NORMALIZE_IMAGE|cv.CALIB_CB_EXHAUSTIVE)

  if not ok:continue
  q=q.reshape(6,9,2)
  if q[0,:,1].mean()>q[-1,:,1].mean():q=q[::-1]
  if q[:,0,0].mean()>q[:,-1,0].mean():q=q[:,::-1]
  q=q.reshape(-1,2)
  p=np.float32([[70+11*i,52.5+11*j] for j in range(1,7) for i in range(1,10)])
  H,_=cv.findHomography(p,q)
  err=np.linalg.norm(cv.perspectiveTransform(p[None],H)[0]-q,axis=1)

  hs[c]=(H,q)
 return hs
from pathlib import Path
def cam(root,name):
 a=np.fromfile(Path(root)/'FAST'/(name+'CCF_bin.txt'),'<f8')
 K=np.array([[a[0],0,a[2]],[0,a[1],a[3]],[0,0,1]])
 return K,a[5:10],a[13:22].reshape(3,3),a[10:13,None]
P=np.float64([[i*11,j*11,0] for j in range(6) for i in range(9)])
for label in ['07','10','11','14','18','19']:
 hs=detect(frames(label))
 if len(hs)<3:print(label,list(hs));continue
 for phase in ['before','after']:
  root='local/e49/'+phase
  l,r,t=[cam(root,name) for name in ('Left','Right','Tex')]
  for swap in (0,1):
   for flip in (0,1):
    a,b=[hs[k][1].astype(float) for k in ['mono0','mono16']][::1-2*swap]
    c=hs['luma'][1].astype(float)
    if flip:a,b,c=[1535,1263]-a,[1535,1263]-b,[1919,1199]-c
    else:a[:,1]+=1;b[:,1]+=1
    ok,rot,tr=cv.solvePnP(P,a,*l[:2])
    def err(dest,target):
     R=dest[2]@l[2].T
     q=cv.projectPoints(P,R@cv.Rodrigues(rot)[0],R@(tr-l[3])+dest[3],*dest[:2])[0].reshape(-1,2)
     return np.sqrt(np.mean(((q-target)**2).sum(1)))
    print(label,phase,swap,flip,*np.round([tr[2,0],err(l,a),err(r,b),err(t,c)],3))
