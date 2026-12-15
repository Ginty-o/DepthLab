"""Automatic plane evidence and a paired, scale-preserving step check on mm PLY exports."""
import argparse
import numpy as np


def read(path):
    fields = []
    with open(path,'rb') as f:
        if f.readline().strip()!=b'ply':
            raise ValueError('PLY required')
        n = None
        for _ in range(256):
            line = f.readline().decode('ascii').split()
            if not line:
                raise ValueError("short PLY")
            if line[0]=='format':
                fmt = line[1]
            elif line[:2]==['element','vertex']:
                n = int(line[2])
                vertex = True
            elif line[0]=='element':
                if n is None:
                    raise ValueError("export vertices first")
                vertex = False
            elif line[0]=='property' and vertex:
                fields.append((line[2],line[1]))
            elif line[0]=='end_header':
                break
        else:
            raise ValueError("invalid header")
        if not n or n<100:
            raise ValueError("too few points")
        types = dict(float='f4',double='f8',uchar='u1',uint='u4',int='i4',ushort='u2',
                     char='i1',short='i2',float32='f4',float64='f8')
        if fmt=='ascii':
            cols = list(dict(fields))
            p = np.loadtxt(f,max_rows=n,usecols=[cols.index(k) for k in 'xyz'])
        else:
            endian = {'binary_little_endian':'<','binary_big_endian':'>'}[fmt]
            data = np.fromfile(f,dtype=[(k,endian+types[v]) for k,v in fields],count=n)
            p = np.column_stack([data[k] for k in 'xyz']).astype(float)
    if len(p)!=n or not np.isfinite(p).all():
        raise ValueError('invalid points')
    return p


def fit(p):
    center = p.mean(0)
    vals,axes = np.linalg.eigh(np.cov(p.T))
    if vals[1]<4:
        raise ValueError("insufficient patch extent")
    return center,axes[:,0]


def planes(p, count, tol):
    rng = np.random.default_rng(2026)
    # Equalize sampling density. Keep original vertex locations.
    _,idx = np.unique(np.floor(p/.5).astype(np.int64),axis=0,return_index=True)
    q = p[idx].copy()
    rng.shuffle(q)
    train,check = q[::2],q[1::2]
    found = []
    for _ in range(count):
        if min(len(train),len(check))<80:
            break
        a,b,c = train[rng.integers(len(train),size=(3,384))]
        normals = np.cross(b-a,c-a)
        norms = np.linalg.norm(normals,axis=1)
        normals /= np.maximum(norms[:,None],1e-9)
        d = (a*normals).sum(1)
        num = (np.abs(train[:6000]@normals.T-d)<tol).sum(0)
        num[norms<4] = 0
        k = num.argmax()
        center,normal = a[k],normals[k]
        for _ in range(4):
            inside = np.abs((train-center)@normal)<tol
            if inside.sum()<60:
                return found
            center,normal = fit(train[inside])
        e = (check-center)@normal
        valid = np.abs(e)<tol
        if valid.sum()<40:
            break
        found.append((center,normal,check[valid]))
        train = train[np.abs((train-center)@normal)>2*tol]
        check = check[np.abs(e)>2*tol]
    return found


def report(p,step,tol):
    found = planes(p,2 if step else 5,tol)
    for center,normal,v in found:
        print("center",center.round(2),"normal",normal.round(4),"check",len(v),
              "in-band |mm| p50/95",np.percentile(abs((v-center)@normal),[50,95]).round(4))
    if not found:
        raise ValueError("no plane")
    s = np.linalg.svd(np.stack([h[1] for h in found]),compute_uv=False)
    print("translation directions constrained",sum(s>.1*s[0]),"of 3")
    if step is not None:
        if step<=4*tol or len(found)!=2:
            raise ValueError("need two separated lands and a known step > 4x tolerance")
        (c,n,a),(_,m,b) = found
        angle = np.degrees(np.arccos(np.clip(abs(n@m),0,1)))
        if angle>1 or len(a)+len(b)<.35*len(np.unique(np.floor(p/.5),axis=0)):
            raise ValueError("require isolated parallel lands covering 70% of the sample")
        height = abs(np.median((b-c)@n)-np.median((a-c)@n))
        print("angle deg",round(angle,4),"step mm",round(height,5),"signed error",round(height-step,5))
        return height


def test():
    rng = np.random.default_rng(20)
    p = rng.uniform(-45,45,(15000,3))
    p[:,2] = (p[:,0]>0)*3.04+rng.normal(0,.023,len(p))
    p = p@np.linalg.qr(rng.normal(size=(3,3)))[0]+123
    assert abs(report(p,3.,.15)-3.04)<.01
    try:
        report(p,.1,.15)
    except ValueError:
        return
    raise AssertionError("accepted unresolved step")


if __name__=='__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('files',nargs='*')
    parser.add_argument('--step',type=float)
    parser.add_argument('--tol',type=float,default=.5)
    args = parser.parse_args()
    if not args.files:
        test()
    for name in args.files:
        print(name)
        report(read(name),args.step,args.tol)
