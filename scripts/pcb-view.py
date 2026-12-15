"""Local-only STEP and scan viewer. Mesh buffers are embedded in the HTML."""
import json
from pathlib import Path
import runpy
import sys
import numpy as np


def package(xyz,c,f,summary):
    points = np.zeros((len(c),16),np.uint8)
    points[:,:12] = np.ascontiguousarray(xyz,dtype='<f4').view(np.uint8)
    points[:,12:15] = c
    return dict(v=encode(points), f=encode(f.astype('<u4')), n=len(c), k=f.size,
                span=34, summary=summary)


if __name__=='__main__':
    here = Path(__file__).parent
    encode = runpy.run_path(str(here/'relief-view.py'))['encode']
    tools = runpy.run_path(str(here/'relief-tiles.py'))
    step,stats,ply,out = map(Path,sys.argv[1:5])
    plane = np.array(sys.argv[5:11],float)
    finished = sys.argv[11:]==["--finished"]
    d = np.load(stats)
    _,v,f = tools['read'](ply)
    q = (v[:,:3]-plane[:3])@tools['basis'](plane)
    xy = (-q[:,:2]-d['center'])@d['r'].T
    h = -q[:,2]-xy@d['beta'][:2]-d['beta'][2]
    scan = package(np.column_stack([xy[:,0],-xy[:,1],h]),v[:,3:],f,
                   "1,199 views · 0.05 mm grid · blended color anchored to frame 1482" + (" · filtered relief" if finished else ""))
    src = np.load(step)
    tri = src['tri'].reshape(-1,3)
    xyz = np.stack([-tri[:,1]-110.45,tri[:,0]-131.675,tri[:,2]-1.4254],axis=1)
    ids = src['ids'].repeat(3)
    colors = np.full_like(xyz,[147,174,192])
    colors[ids==97] = [26,95,134]
    colors[np.isin(ids,[35,50,59,91])] = [233,163,92]
    cad = package(xyz,colors,np.arange(len(xyz)),
                  "STEP assembly · 98 solids · orange rings are clearance envelopes")
    template = (here/'relief-view.html').read_text(encoding='utf8')
    template = template.replace('D15','D18' if finished else 'D16').replace('PCB surface inspection','PCB inspection · scan and CAD')
    template = template.replace('>Board<','>Filtered scan<' if finished else '>Measured scan<').replace('>Component<','>STEP model<')
    template = template.replace('Photo overlay','Color').replace("reset()}","draw()}")
    a = template.index("$('info').textContent=d.n")
    b = template.index("draw()}",a)
    template = template[:a]+"$('info').textContent=(d.k/3).toLocaleString()+' triangles · '+d.summary\n"+template[b:]
    template = template.replace('estimated board plane.', 'estimated board plane. Switch models to compare the same view. Mounting-hole alignment is approximate. Some modeled connectors are absent from the physical assembly.')
    with out.open('x',encoding='utf8') as file:
        file.write(template.replace("PAYLOAD",json.dumps([scan,cad],allow_nan=False)))
