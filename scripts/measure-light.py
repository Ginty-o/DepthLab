"""Measure last two seconds per owner-directed room light plateau."""
from pathlib import Path
from statistics import median,pstdev
import sys
lines=Path(sys.argv[1]).read_text(encoding="utf-8-sig").splitlines()
data=[(int(x[1]),float(x[3])) for l in lines if l.startswith("brightness,") and (x:=l.split(","))]
repeat=len(data)<800
for b in range(1 if repeat else 4):
    stats=[]
    for end in ([7000,19000,30000] if repeat else [6000,13500,20000]):
        t=b*20000+end
        values=[v for ms,v in data if t-2000<=ms<t]
        if len(values)<38:
            break
        stats.append([round(median(values),3),round(pstdev(values),3)])
    if len(stats)==3:
        print(b+1,stats,"return_delta_percent",round(100*(stats[2][0]/stats[0][0]-1),2))
