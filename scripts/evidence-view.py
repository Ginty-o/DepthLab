"""Standalone offline evidence viewer. Pass the source mesh corresponding to each CSV."""
import sys
import base64
import json
import runpy
from pathlib import Path
import numpy as np

here=Path(__file__).parent
read=runpy.run_path(str(here/'surface-check.py'))['read']


def encode(a):
    return base64.b64encode(a.tobytes()).decode('ascii')


def package(path,report):
    xyz,faces=read(Path(path))
    a,b,hidden,ambiguous,bad=np.loadtxt(report,delimiter=',',skiprows=1,dtype=int).T
    if len(a)!=len(xyz):
        raise ValueError("mesh and per-vertex report differ")
    # Native upside-down camera, positive depth away from camera.
    xyz=xyz*[-1,1,-1]
    color=np.full((len(a),3),[242,183,83],np.uint8)
    good=(a>=3)&(bad==0)
    color[good]=[57,207,176]
    color[bad==1]=[249,77,103]
    data=np.zeros((len(a),16),np.uint8)
    data[:,:12]=np.ascontiguousarray(xyz,dtype='<f4').view(np.uint8)
    data[:,12:15]=color
    print(path,len(a),good.sum(),bad.sum(),len(a)-good.sum()-bad.sum())
    return dict(v=data,f=encode(faces.astype('<u4')),k=faces.size,n=len(a),bad=int(bad.sum()),good=int(good.sum()))


if __name__=='__main__':
    first,one,second,two,dest=sys.argv[1:]
    groups=[package(first,one),package(second,two)]
    xyz=groups[0]['v'][:,:12].copy().view('<f4')
    center=np.median(xyz,axis=0)
    span=float(np.percentile(abs(xyz-center),99))
    for g in groups:
        v=g['v']
        v[:,:12]=np.ascontiguousarray(v[:,:12].copy().view('<f4')-center,dtype='<f4').view(np.uint8)
        g['v']=encode(v)
        g['span']=span
    t=(here/'relief-view.html').read_text(encoding='utf8')
    t=t.replace('DepthLab / PCB','DepthLab / View agreement').replace('D15','D19')
    t=t.replace('PCB surface inspection','Where do camera views disagree?')
    t=t.replace('>Board<','>Original poses<').replace('>Component<','>Refined poses<')
    t=t.replace('Photo overlay','View agreement').replace('>Height<',' hidden>Height<')
    t=t.replace('-v.z*.01','-v.z*.0005')
    i=t.index('<p><b>Drag')
    j=t.index('</main>',i)
    t=t[:i]+"""<p><b style="color:#39cfb0">Teal</b> · at least three supporting views &nbsp;
    <b style="color:#f2b753">Amber</b> · limited support &nbsp;
    <b style="color:#f94d67">Red</b> · conflicting depth</p>
    <p>Rotate by dragging, zoom with the wheel, and pan with Shift + drag. Switch poses at the same viewpoint.
    Inspect the untextured surface before removing anything. Colors summarize repeat observations, not dimensional accuracy.</p>"""+t[j:]
    i=t.index("$('info').textContent=d.n")
    j=t.index("function reset()",i)
    t=t[:i]+"""$('info').textContent=d.n.toLocaleString()+' vertices · '+(100*d.good/d.n).toFixed(1)+'% supported · '+(100*d.bad/d.n).toFixed(1)+'% conflicting · '+(100*(1-(d.good+d.bad)/d.n)).toFixed(1)+'% limited'
draw()}
"""+t[j:]
    with open(dest,'x',encoding='utf8') as out:
        out.write(t.replace("PAYLOAD",json.dumps(groups,allow_nan=False)))
