import re,os,collections,pathlib
root=pathlib.Path(os.environ['ProgramFiles'])/'Shining3d/EXStar Hub'
sync=max((root/'syncservice/log').glob('*.txt'),key=lambda p:p.stat().st_mtime)
scan=max((root/'log').glob('scanservice*.log'),key=lambda p:p.stat().st_mtime)
frames=collections.Counter();ops=collections.Counter();times=[]
for line in sync.open(errors="ignore"):
 t=line[11:23]
 m=re.search(r'pkt_type= (\d+) packet byte= (\d+) frame ID= (\d+) sensor info= (\d+)',line)
 if m:
  frames[(t[:8],m[1],m[2],m[4])]+=1
 if "param:" in line and 'cmd:  "' in line:
  name=line.split('cmd:  "')[1].split('"')[0]
  if re.search("LaserWorkMode|LaserLuminance|PlayAudio|CameraTrigger|Speckle|Fan|Temperature|ScanMode",name):
   ops[name]+=1
   if ops[name]<=8:times.append((t,name,re.findall(r'QVariant\((?:qlonglong|int|bool), (\d+|true|false)\)',line)[:2]))
print("ops",ops,"timeline",times[-18:])
counts=collections.Counter()
for (t,k,n,c),v in frames.items():counts[t,k,c]+=v
print("header counts by second, packet type and sensor",sorted(counts.items())[:40])
print("battery", [m[1] for line in scan.open(errors="ignore") if (m:=re.search(r"batteryPower = (\d+)",line))][-5:])
print("support temp",[m[1] for line in scan.open(errors="ignore") if (m:=re.search(r"griderTemp = (\d+)",line))][-5:])
groups=collections.Counter()
for (t,k,n,c),v in frames.items():groups[k,c]+=v
print("counts",groups)
props=collections.defaultdict(list)
for line in sync.open(errors="ignore"):
 m=re.search(r'setProperty start.*?cmd:  "(CameraExposure|CameraGain|LaserWorkMode|LaserLuminance)"',line)
 if m:
  args=tuple(map(int,re.findall(r'QVariant\(qlonglong, (\d+)\)',line)))
  if args:props[m[1]].append(args)
for k,v in props.items():print(k,len(v),sorted(set(v))[:32])
print("last header second",max((key[0] for key in counts),default="none"))
