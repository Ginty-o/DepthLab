"""Private offline evidence. Pass the EXStar syncservice/log folder as argument."""
from pathlib import Path
import collections, re, sys, hashlib, base64
import numpy as np

sounds = collections.Counter()
ops = collections.Counter()
bad = 0
sessions = 0
for p in Path(sys.argv[1]).glob("*.txt"):
    used = False
    for line in p.open(errors="ignore"):
        m = re.search(r'HID Senddata "30031032([a-fA-F0-9]{2,64})',line)
        if m:
            b = bytes.fromhex('031032'+m[1])
            n = b[3]
            if n < 6 or n > len(b) or sum(b[:n-1])%256 != b[n-1]:
                bad += 1
                continue
            sounds[b[4:n-1]] += 1
            used = True
        m = re.search(r'cmd:\s+"([A-Za-z]+)" , param:',line)
        if m and re.search('auto|audio|sound|beep|gain|gamma|exposure|shutter|buzzer',m[1],re.I):
            ops[m[1]] += 1
    sessions += used
print("sound sessions", sessions, "checksum failures",bad,sounds, ops)

for pattern in ["imu*.bin","motion*.bin"]:
    for p in sorted(Path("local").glob(pattern)):
        b=np.fromfile(p,"u1").reshape(-1,240)
        s=b[:,80:].copy().view("<u2").reshape(-1,8)
        t=b[:,:8].copy().view("<u8").ravel().astype("i8")
        d=np.diff(s[:,0].astype("i8")*65536+s[:,1])%2**32
        assert (np.diff(t)>=0).all() and np.isin(d,[12,13]).all()
        print(p.name,len(s),round(1e6*(len(s)-10)/(t[-1]-t[0]),3),
              "low wraps",sum(s[1:,1]<s[:-1,1]),"axis SD",s[:,2:].view("<i2").std(0).round(1))

for phase in ("before","after"):
    groups=collections.defaultdict(set)
    for p in (Path("local/e49")/phase).rglob("*"):
        if p.is_file() and (p.name.endswith("_bin.txt") or p.suffix==".bin"):
            b=p.read_bytes()
            if len(b)==256:
                b=base64.b64decode(b,validate=True)
            groups[p.name].add((len(b),hashlib.sha256(b).digest()))
    print(phase,[(k,len(v),sorted(set(x[0] for x in v))) for k,v in groups.items()])
