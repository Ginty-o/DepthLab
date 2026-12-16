"""Face connectivity and boundary audit. Triangle counts include separate islands."""
from pathlib import Path
import sys
import numpy as np
from scipy.sparse import coo_matrix
from scipy.sparse.csgraph import connected_components


def audit(path):
    with path.open() as f:
        header=[next(f) for _ in range(10)]
        if header[-1].strip()!='end_header':
            raise ValueError('expected XYZ triangle PLY')
        vertices=np.loadtxt(f,max_rows=int(header[3].split()[-1]))
        faces=np.loadtxt(f,dtype=int,ndmin=2)[:,1:]
    if len(faces)!=int(header[7].split()[-1]) or faces.min()<0 or faces.max()>=len(vertices):
        raise ValueError('bad face table')
    x,y=faces[:,:2].ravel(),faces[:,1:].ravel()
    graph=coo_matrix((np.ones(len(x)),(x,y)),shape=(len(vertices),)*2)
    n,labels=connected_components(graph,directed=False)
    _,c=np.unique(labels[faces[:,0]],return_counts=True)
    e=faces[:,[[0,1],[1,2],[2,0]]].reshape(-1,2)
    signs=np.where(e[:,0]<e[:,1],1,-1)
    e.sort(axis=1)
    _,first,counts=np.unique(e[:,0]*len(vertices)+e[:,1],return_inverse=True,return_counts=True)
    winding=np.bincount(first.ravel(),weights=signs)
    length=np.linalg.norm(vertices[e[:,0]]-vertices[e[:,1]],axis=1)
    print(path.stem,'islands',n,'largest',c.max(),'boundary edges',sum(counts==1),
          'open mm',round(length[counts[first.ravel()]==1].sum(),2),
          'overused',sum(counts>2),'winding conflicts',sum((counts==2)&(winding!=0)))


if __name__=='__main__':
    for path in sys.argv[1:]:
        audit(Path(path))
