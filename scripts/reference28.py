"""E137 EXStar export verification and approximate E131 PCB coordinates."""
import sys
import numpy as np

def reference(path):
    with open(path,'rb') as f:
        header=[next(f).strip() for _ in range(12)]
        assert header[-1]==b'end_header' and header[1]==b'format ascii 1.0'
        n,m=[int(header[i].split()[-1]) for i in (2,9)]
        raw=np.loadtxt(f,max_rows=n)
        faces=np.loadtxt(f,dtype=np.int32)
    assert raw.shape==(n,6) and faces.shape==(m,4)
    assert np.isfinite(raw).all() and (faces[:,0]==3).all()
    faces=faces[:,1:]
    assert faces.min()>=0 and faces.max()<n
    def rot(x,y):
        return np.array([[x,y],[-y,x]]) / np.hypot(x,y)
    q=raw[:,:3].copy()
    q[:,[0,2]]=q[:,[0,2]]@rot(.287,.958).T
    q-=[263,-28,0]
    q[:,:2]=q[:,:2]@rot(.916,.401).T
    v=q[:,[1,2,0]]-[-2,51,5]
    keep=(abs(v[:,:2])<43).all(1)&(abs(v[:,2])<18)
    patch=faces[keep[faces].all(1)]
    ids,idx=np.unique(patch,return_inverse=True)
    print(n,m,len(ids),len(patch),np.percentile(v[ids],[1,50,99],axis=0))
    return v[ids],idx.reshape(-1,3),raw[ids,3:]

if __name__=='__main__':
    v,f,c=reference(sys.argv[1])
    with open(sys.argv[2],'xb') as out:
        np.savez(out,v=v,f=f,c=c)
