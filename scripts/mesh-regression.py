"""Compare E116 native-coordinate exports with the same orthographic camera."""
import argparse
import base64
import json
from pathlib import Path
import numpy as np


def load(file):
    with file.open() as f:
        if f.readline().strip() != "ply" or not f.readline().startswith("format ascii"):
            raise ValueError("expected ASCII mesh")
        n = 0
        for line in f:
            if line.startswith("element vertex"):
                n = int(line.split()[-1])
            if line.strip() == "end_header":
                break
        if n < 1:
            raise ValueError("empty mesh")
        a = np.loadtxt(f, max_rows=n, usecols=(0, 1, 2))
    x, y, z = a.T
    patch = (x > -90) & (x < -30) & (y > 0) & (y < 120) & (z > 170) & (z < 340)
    pcb = (x > 0) & (x < 90) & (y > -48) & (y < 0) & (z > 270) & (z < 355)
    cells = len(np.unique(np.floor(a[pcb, :2]), axis=0))
    print(file, n, int(patch.sum()), cells)
    quantized = np.rint(a*16).astype("<i2")
    return dict(vertices=n, patch=int(patch.sum()), cells=cells,
                data=base64.b64encode(quantized.tobytes()).decode())


HTML = """<!doctype html><meta charset=utf-8><title>DepthLab · PCB comparison</title>
<style>
body{background:#10171e;color:#e4eef3;font:16px system-ui;margin:4vw}
section{display:flex;gap:1vw} article{width:45vw} canvas{background:#081016;width:100%}
b{color:#ff9e62}p{color:#a8bcc8} input{width:36vw;vertical-align:middle;accent-color:#53cbbb}
h1{font-weight:500;letter-spacing:-1px} output{margin-left:1em}
</style>
<p>DEPTHLAB &nbsp; / &nbsp; D14 &nbsp; / &nbsp; PCB SWEEP</p>
<h1>Which surfaces survive a change of viewpoint?</h1>
<p>Both views use the same poses and scale. <b>Orange</b> marks vertices inside the suspect region.
The box may also contain real surfaces.</p>
<section><article><h3>Full mesh</h3><canvas width=860 height=680></canvas><p></p></article>
<article><h3>Multi-view check</h3><canvas width=860 height=680></canvas><p></p></article></section>
<label>Rotate both views &nbsp; <input type=range min=-80 max=80 value=0><output></output></label>
<p>Orthographic vertex projections. The PCB measure counts occupied 1 mm XY cells within a fixed volume.
It estimates coverage, not dimensional accuracy.</p>
<script>
const models=DATA, slider=document.querySelector('input');
models.forEach((m,i)=>{
  m.points=new Int16Array(Uint8Array.from(atob(m.data), c=>c.charCodeAt(0)).buffer);
  const article=document.querySelectorAll('article')[i];
  m.ctx=article.querySelector('canvas').getContext('2d');
  article.querySelector('p').textContent=[m.vertices.toLocaleString()+' vertices',
  m.patch.toLocaleString()+' in box', m.cells.toLocaleString()+' PCB cells'].join('  ·  ');
});
function paint(){
 const angle=slider.value*Math.PI/180, c=Math.cos(angle), s=Math.sin(angle);
 document.querySelector('output').textContent=slider.value+'°';
 for(const {ctx,points:p} of models){
  const image=ctx.createImageData(860,680), a=image.data, zbuf=new Float32Array(860*680).fill(Infinity);
  for(let i=0;i<p.length;i+=3){
   const x=p[i]/16,y=p[i+1]/16,z=p[i+2]/16;
   const u=Math.round(430-2.1*(c*x+s*(z-355))), v=Math.round(370-2.1*y);
   if(u<0||u>=860||v<0||v>=680)continue;
   const j=v*860+u,d=c*(z-355)-s*x;
   if(d>=zbuf[j])continue;
   zbuf[j]=d;
   const suspect=x>-90&&x< -30&&y>0&&y<120&&z>170&&z<340;
   const shade=Math.min(1,Math.max(.35,1-(z-320)/400));
   a[4*j]=suspect?255:85*shade;a[4*j+1]=suspect?151:222*shade;
   a[4*j+2]=suspect?81:216*shade;a[4*j+3]=255;
  }
  ctx.putImageData(image,0,0);
 }
}
slider.oninput=paint; paint();
</script>"""


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("full", type=Path)
    parser.add_argument("filtered", type=Path)
    parser.add_argument("output", type=Path)
    args = parser.parse_args()
    raw, clean = load(args.full), load(args.filtered)
    print("patch reduction", 1-clean["patch"]/raw["patch"], "PCB retained", clean["cells"]/raw["cells"])
    with args.output.open("x", encoding="utf8") as out:
        out.write(HTML.replace("DATA", json.dumps([raw, clean])))
