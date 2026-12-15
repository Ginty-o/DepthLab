"""Plot marker and independent gyro paths from a short, stationary-start USB test."""
import json
from pathlib import Path
import sys
import numpy as np

poses, motion, output = sys.argv[1:]
p = np.genfromtxt(poses, delimiter=",", skip_header=1)
imu = np.loadtxt(motion, delimiter=",", skiprows=1)
ok = np.isfinite(p[:, 6])
if not np.all(np.diff(p[:, 1]) > 0) or not np.all(np.diff(imu[:, 1]) > 0):
    raise ValueError("Expected increasing device ticks without wrap")
t = (p[:, 1] - p[0, 1]) / 10000
ti = (imu[:, 1] - p[0, 1]) / 10000
if ti[0] > 0 or ti[-1] < t[-1] or not ok[0]:
    raise ValueError("Need bracketed frames with first pose accepted")
g = imu[:, 5:8]
g -= np.median(g[(ti >= 0) & (ti < 1)], axis=0)
dt = np.diff(ti, prepend=ti[0])
a = np.cumsum(g * dt[:, None] * 0.00013335648, axis=0)
gyro = np.stack([np.interp(t, ti, col) for col in a.T], axis=1)
gyro = np.degrees(gyro - gyro[0])
# Approximate single-axis comparisons only. Not an inertial navigation solution.
visual = 2 * np.degrees(np.arcsin(np.clip(p[:, 9:12], -1, 1)))
for name, x, y in [('roll', visual[:, 2], gyro[:, 2]), ('pan', visual[:, 0], -gyro[:, 1])]:
    print(name, "correlation", np.corrcoef(x[ok], y[ok])[0, 1],
          "peak visual", np.nanmax(abs(x)), "gyro", abs(y).max())
rows = np.column_stack((t, p[:, 2], p[:, 6], visual[:, 2], gyro[:, 2], visual[:, 0], -gyro[:, 1]))
data = [[round(x, 4) if np.isfinite(x) else None for x in row] for row in rows]
html = """<!doctype html><meta charset=utf-8><title>DepthLab · Marker motion</title>
<style>body{margin:auto;padding:4vw;font:16px system-ui;background:#101923;color:#dce8f0;max-width:1080px}
h1{margin:0} small,p{color:#afc0cd}svg{width:100%;touch-action:pan-y}text{fill:#afc0cd;font-size:14px}output{font-variant-numeric:tabular-nums;color:#7be7cc}b{color:#7be7cc}i{color:#ffca80;font-style:normal}</style>
<small>DEPTHLAB  /  TEST A  /  AMBIENT STEREO</small><h1>Marker tracking and recovery</h1>
<p><b>Marker estimate</b> &nbsp; <i>Integrated gyro</i> &nbsp; Red bands show frames without a pose. Move across the timeline to inspect.</p>
<output id="read"></output>
<svg viewBox="0 0 1000 675" id="chart" role="img" aria-label="Marker count, lateral position, roll and pan by time"></svg>
<p>Marker position is relative to the first camera view. Angular traces use single-axis approximations and a stationary first second for gyro bias. The gaps are left unfilled. Neither trace is an external measurement of scanner position.</p>
<script>
const rows=ROWS,svg=document.getElementById('chart'),last=rows.at(-1)[0],X=t=>92+t*885/last;
let s='';
const scale=(i,v)=>[null,10,40,35,35,45,45][i];
const Y=(k,v)=>[0,141,245,402,402,559,559][k]-v*(k==1?105:67)/scale(k,v);
for(const row of rows)if(row[2]===null)s+='<rect x="'+(X(row[0])-0.9)+'" y="20" width="1.9" height="605" fill="#ff6565" opacity=".26"/>';
for(let j=0;j<=last;j+=2)s+='<path stroke="#2b3846" d="M'+X(j)+' 20V625"/><text x="'+X(j)+'" y="651" text-anchor="middle">'+j+' s</text>';
for(const [k,label] of [[1,'Stereo pairs of dots'],[2,'Lateral position · mm'],[3,'Roll · degrees'],[5,'Pan · degrees']]){
 s+='<text x="8" y="'+(k==1?18:Y(k,0)-77)+'">'+label+'</text>';
 for(const v of (k==1?[0,5,10]:[-20,0,20])){
 let y=Y(k,v);s+='<path stroke="#455363" d="M92 '+y+'H978"/><text x="75" y="'+(y+5)+'" text-anchor="end">'+v+'</text>';
 }}
for(const k of [1,2,4,6,3,5]){
 let d='',pen='M';
 for(const r of rows){if(r[k]===null){pen='M';continue}d+=pen+X(r[0])+' '+Y(k,r[k]);pen='L'}
 s+='<path fill="none" stroke="'+([4,6].includes(k)?'#ffca80':'#7be7cc')+'" stroke-width="2.2" d="'+d+'"/>';
}
svg.innerHTML=s+'<path stroke="#fff" id="cursor" opacity=".65"/>';
function inspect(i){let r=rows[i];document.getElementById('cursor').setAttribute('d','M'+X(r[0])+' 20V625');
document.getElementById('read').textContent='Frame '+i+'   ·   '+r[0].toFixed(2)+' s   ·   '+r[1]+' dots   ·   '+(r[2]===null?'No pose':'X '+r[2].toFixed(2)+' mm   ·   Roll '+r[3].toFixed(1)+'°   ·   Pan '+r[5].toFixed(1)+'°');}
svg.onpointermove=e=>{let b=svg.getBoundingClientRect();inspect(Math.min(rows.length-1,Math.max(0,Math.round(((e.clientX-b.left)/b.width*1000-92)/885*(rows.length-1)))))};
inspect(rows.length-1)
</script>"""
with Path(output).open("x", encoding="utf8") as stream:
    stream.write(html.replace("ROWS", json.dumps(data, allow_nan=False)))
