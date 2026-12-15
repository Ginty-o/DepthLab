"""Build a private offline timeline for paired 40 Hz Rapid tracking runs."""
import argparse
import csv
import html
from pathlib import Path


def report(sources, out):
    rows = []
    for label, path in sources:
        with path.open(newline='') as source:
            data = list(csv.DictReader(source))
        if rows and [(x['id'], x['tick'], x['active']) for x in rows[0][1]] != [
                (x['id'], x['tick'], x['active']) for x in data]:
            raise ValueError('expected identical frame and timing sequences')
        rows.append((html.escape(label), data))
    first = rows[0][1]
    active = [i for i,r in enumerate(first) if r['active']=='true']
    if not active or any(int(first[j]['id'])-int(first[i]['id'])!=1 for i,j in zip(active,active[1:])):
        raise ValueError('expected contiguous active interval')
    size = len(active)
    plot = []
    for label, data in rows:
        good = sum(bool(data[i]['tx']) for i in active)
        plot.append(f'<div class="labels"><b>{label}</b><span>{good:,} / {size:,}</span></div>')
        marks = []
        for j,i in enumerate(active):
            row = data[i]
            kind = 'pose' if row['tx'] else 'weak' if int(row['points'])<4000 else 'lost'
            if not marks or marks[-1][0]!=kind:
                marks.append([kind,j,1])
            else:
                marks[-1][-1]+=1
        bands = ''
        details = []
        for kind, j, n in marks:
            bands += f'<rect class="{kind}" x="{j}" y="0" width="{n}" height="12"/>'
            if kind!='pose':
                desc = 'weak or hidden' if kind=='weak' else 'no pose'
                details.append(f'{j/40:.3f}–{(j+n)/40:.3f} s {desc}')
        plot.append(f'<svg viewBox="0 0 {size} 12" preserveAspectRatio="none">{bands}</svg>')
        plot.append('<small>'+' &nbsp; · &nbsp; '.join(details)+'</small>')
    timeline = ''.join(plot)
    values = [[int(first[i]['id']),int(first[i]['points'])]+
              [2 if r[i]['tx'] else 1 if int(r[i]['points'])>=4000 else 0 for _,r in rows]
              for i in active]
    page = """<!doctype html><html lang="en"><meta charset="utf-8">
<meta name="viewport" content="width=device-width,initial-scale=1">
<title>DepthLab • Tracking replay</title>
<style>
*{box-sizing:border-box}body{background:#101923;color:#eef6fe;font:16px system-ui;margin:4vh auto;padding:0 5%;max-width:1120px}
h1{font-size:clamp(25px,4vw,42px);letter-spacing:-.04em;margin:10px 0}header{letter-spacing:.14em;color:#65dfc0;font-weight:700;font-size:13px}
p,small{color:#b4c5d2;line-height:1.55}section{background:#182635;padding:4%;border-radius:16px}
.labels{display:flex;justify-content:space-between;margin:22px 0 6px;gap:12px;font-variant-numeric:tabular-nums}
svg{width:100%;height:20px;border-radius:4px}.pose{fill:#59dcca;color:#59dcca}.weak{fill:#8194aa;color:#a0b1c7}.lost{fill:#f79f76;color:#f79f76}
#tracks{position:relative;cursor:crosshair}#line{position:absolute;top:0;bottom:0;width:2px;background:white;pointer-events:none;opacity:.7}
input{width:100%;margin:24px 0 8px;accent-color:#59dcca}output{font-variant-numeric:tabular-nums;line-height:1.7}
</style><header>DEPTHLAB &nbsp; / &nbsp; RAPID IR &nbsp; / &nbsp; 40 HZ</header>
<h1>Markerless tracking replay</h1>
<p>Each row follows the same camera sweep. The two interruption tests hide depth measurements while retaining the gyro. Counts include the hidden intervals in the total.</p>
<section><span class="pose">● Pose available</span> &nbsp; <span class="weak">● Weak or hidden depth</span> &nbsp; <span class="lost">● Tracking lost</span>
<div id="tracks">TIMELINE<div id="line"></div></div>
<input type="range" aria-label="Inspect frame" min="0" max="LIMIT" value="START"><output></output></section>
<p>Drag the slider or select a time on the chart. A pose indicates a measured registration. It does not establish alignment accuracy. Time is relative to the first scheduled frame.</p>
<script>
const frames=VALUES, bar=document.querySelector('input'), plot=document.querySelector('#tracks');
function show(){
 const i=+bar.value, [id,n,...status]=frames[i];
 document.querySelector('#line').style.left=100*(i+.5)/frames.length+'%';
 document.querySelector('output').textContent=(i/40).toFixed(3)+' s  ·  Frame '+id+'  ·  '+n.toLocaleString()+' depth points before masking  ·  '+status.map(v=>['Weak or hidden','Lost','Tracked'][v]).join(' / ');
}
plot.onclick=e=>{bar.value=Math.floor((e.clientX-plot.getBoundingClientRect().left)*frames.length/plot.clientWidth);show()};
bar.oninput=show;show();
</script></html>"""
    with out.open('x', encoding='utf-8') as dest:
        dest.write(page.replace('LIMIT',str(size-1)).replace('START',str(min(481,size-1)))
                   .replace('VALUES',str(values)).replace('TIMELINE',timeline))


if __name__=='__main__':
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('out',type=Path)
    p.add_argument('files',type=Path,nargs=4,metavar='TRACE')
    args=p.parse_args()
    report(zip(['Original live scan','Updated replay','Short interruption','Long interruption'],args.files), args.out)
