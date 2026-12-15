"""Only aggregate timing and state fields from local EXStar logs."""
from pathlib import Path
import statistics,re,os
from datetime import datetime
root=Path(os.environ["ProgramFiles"])/"Shining3d/EXStar Hub"
sync=max((root/"syncservice/log").glob("*.txt"),key=lambda p:p.stat().st_mtime)
scan=max((root/"log").glob("scanservice*.log"),key=lambda p:p.stat().st_mtime)
start=None
times=[]
for l in sync.open(errors="ignore"):
    if "concurrentCtrlIOTCP Send CMD Succes" in l:
        start=datetime.fromisoformat(l[:23])
    if 'TCP rev CMD Matched,CMD= "fa031030' in l and start:
        times.append((start,(datetime.fromisoformat(l[:23])-start).total_seconds()*1000))
        start=None
delta=[(b[0]-a[0]).total_seconds() for a,b in zip(times,times[1:])]
latency=sorted(t[1] for t in times)
if delta:
    print(len(times),"indication period",statistics.median(delta),"seconds. Adjacent send/reply log ms median, p95, max",statistics.median(latency),latency[int(len(times)*.95)],max(latency))
for l in scan.open(errors="ignore"):
    if "batteryPower =" in l:
        print(l[6:14],dict(re.findall(r"(griderTemp|batteryPower|chargeStatus|typeCStatus|usbType) = (\d+)",l)))
