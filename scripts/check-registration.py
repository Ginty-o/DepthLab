"""Offline D20 synthetic registration and PLY interoperability checks."""
from pathlib import Path
import runpy
import tempfile
import numpy as np
from scipy.spatial.transform import Rotation


def load(name):
    return runpy.run_path(str(Path(__file__).with_name(name+'.py')))


def main():
    graph = load("visual-graph")
    fit = load("rgb-links")['fit']
    bench = load("plane-bench")
    rng = np.random.default_rng(7)
    cloud = rng.uniform([-80,-60,270],[80,60,380],(200,3))
    r = Rotation.from_rotvec([.03,-.02,.09])
    t = np.array([2.,4.,-9.])
    other = r.apply(cloud)+t
    other[::5] = np.roll(other[::5],4,axis=0)
    est,shift,*_ = fit(cloud,other)
    assert np.linalg.norm(est-r.as_matrix())<1e-5 and np.linalg.norm(t-shift)<1e-5
    assert fit(cloud,rng.permutation(cloud)) is None
    line = np.repeat(cloud[:,:1],3,axis=1)
    assert fit(line,line) is None
    ids = list(range(7))
    drift = [cloud+[.35*i,-.2*i,.05*i] for i in ids]
    adj = [(i,i+1,np.zeros(3)) for i in ids[:-1]]
    links = [(i,j,drift[j],drift[i]) for j in ids for i in ids[:j]]
    v = graph['solve'](ids,links,adj)
    assert np.linalg.norm(v[0])<1e-4
    assert np.median(np.linalg.norm(graph['apply'](v[-1],drift[-1])-cloud,axis=1))<.35
    with tempfile.TemporaryDirectory() as tmp:
        p = Path(tmp)/'step.ply'
        for fmt in ['ascii','binary_little_endian','binary_big_endian']:
            with p.open('wb') as f:
                f.write(f'ply\nformat {fmt} 1.0\nelement vertex 200\nproperty float x\nproperty float y\nproperty float z\nend_header\n'.encode())
                if fmt=='ascii':
                    np.savetxt(f,cloud)
                else:
                    cloud.astype('<f4' if 'little' in fmt else '>f4').tofile(f)
            assert np.allclose(bench['read'](p),cloud)
    bench['test']()
    print("D20 synthetic checks passed")


if __name__=='__main__':
    main()
