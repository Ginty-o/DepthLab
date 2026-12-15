"""Local only. Compare consecutive type 7 headers and saved full-frame input."""
from pathlib import Path
from collections import Counter
import os, re, struct
from datetime import datetime

def summarize(source,rows):
    for run in rows:
        if len(run)<3: continue
        dt=[(b[1]-a[1])%2**32 for a,b in zip(run,run[1:]) if (b[0]-a[0])%2**32==1]
        if len(dt)<2 or run[1][0] != run[0][0]+1: continue
        print(source,run[0][0],len(run),dt[:3],"later",Counter(dt[1:]),"nonconsecutive",len(run)-1-len(dt))

root=Path(os.environ['ProgramFiles'])/'Shining3d/EXStar Hub/syncservice/log'
for p in sorted(root.glob('*2026_12_14*.txt')):
    rows=[]
    for line in p.open(errors="ignore"):
        m=re.search(r'headData: "([0-9a-fA-F]{128})"',line)
        if not m:continue
        b=bytes.fromhex(m[1])
        if b[:4]!=b'=@\x07\x00' or b[56:]!=b'\xfe\x01'*4:continue
        now=datetime.fromisoformat(line[:23])
        frame,_,tick=struct.unpack_from('>III',b,4)
        if not rows or (now-last).total_seconds()>1 or frame<=rows[-1][-1][0]:rows.append([])
        rows[-1].append((frame,tick))
        last=now
    summarize(p.stem.split('_')[-3],rows)

counts=Counter()
for p in Path('local').glob('*/ep83.bin'):
    row=[]
    with p.open('rb') as f:
        while len(b:=f.read(64))==64 and b[:2]==b'=@' and b[56:]==b'\xfe\x01'*4:
            kind,sensor,frame,size,tick=struct.unpack_from('>BBIII',b,2)
            span={(0,0,1941441):1941504,(0,16,1941440):1941505,(7,0,1):3456065}.get((kind,sensor,size))
            if not span or f.tell()+span-64>p.stat().st_size:break
            if kind==7:row.append((frame,tick))
            f.seek(span-64,1)
    if len(row)>2 and row[1][0]==row[0][0]+1:
        dt=(row[1][1]-row[0][1])%2**32
        counts[dt]+=1
        if dt!=500:summarize(p.parent.name,[row])
print("Raw file first intervals",counts)
