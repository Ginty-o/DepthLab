from pathlib import Path
import re,statistics as stats,collections
for p in sorted(Path("local").glob("e5[56]*-*.txt")):
 lines=p.read_text(encoding="utf-8-sig").splitlines()
 cuts=[int(re.search("offset=(\\d+)",l)[1]) for l in lines if l.startswith(("change ","ae_step="))]+[10**10]
 for channel in ["mono0","mono16","luma"]:
  a=[(int(x[1]),float(x[5])) for l in lines if l.startswith("frame,") and (x:=l.split(","))[2]==channel]
  if a:
   print(p.name,channel, [round(stats.median([v for o,v in a if i<=o<j][-7:]),3) for i,j in zip(cuts,cuts[1:])])
lines=Path("local/camera-e52five.txt").read_text(encoding="utf-8-sig").splitlines()
for name in ["cpu","target","actual_raw","blocked","mipi","girder","retained_capacity"]:
 print(name,collections.Counter(m[1] for l in lines if (m:=re.search(name+"=(\\d+)",l))))
for src in ["chart","camera","steps"]:
 n=0
 hist=collections.Counter()
 for p in Path("local").glob(src+"-*.txt"):
  d=collections.defaultdict(list)
  for l in p.read_text(encoding="utf-8-sig",errors="ignore").splitlines():
   if l.startswith("frame,"):
    f=l.split(",")
    d[f[2]].append(int(f[4]))
  if d:
   n+=1
   for c,a in d.items():
    hist.update((c,(b-x)%2**32) for x,b in zip(a,a[1:]))
 print(src,n,hist.most_common(14))
