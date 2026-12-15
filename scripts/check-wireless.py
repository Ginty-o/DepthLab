"""Validate a direct scanner wireless capture without exporting private images."""
from collections import Counter
from pathlib import Path
import struct
import sys
import cv2 as cv
import numpy as np

def check(path):
    ids = [[], []]
    ticks = [[], []]
    means = [[], [], []]
    sizes = Counter()
    with Path(path).open("rb") as f:
        while h := f.read(64):
            if len(h) != 64 or h[:2] != b"=@" or h[56:] != bytes([254,1])*4:
                raise ValueError("invalid header")
            kind, sensor, frame, n, tick = struct.unpack_from(">BBIII", h, 2)
            k = {(0,16):0, (7,0):1}[kind,sensor]
            if not 8 <= n <= 8*1024*1024:
                raise ValueError("bad wireless size")
            b = f.read(n)
            if len(b)!=n or b[:2]!=bytes([255,216]) or b[-6:]!=bytes([255,217,254,1,254,1]):
                raise ValueError("incomplete image")
            img = cv.imdecode(np.frombuffer(b[:-4], np.uint8), cv.IMREAD_GRAYSCALE if not k else cv.IMREAD_COLOR)
            if img is None or img.shape != [(2528,1536),(800,1280,3)][k]:
                raise ValueError("unexpected dimensions")
            sizes[img.shape]+=1
            if k:
                means[2].append(img.mean())
            else:
                for side,view in enumerate(np.split(img,2)):
                    means[side].append(view.mean())
            ids[k].append(frame)
            ticks[k].append(tick)
    print(sizes)
    if len(ids[0]) != len(ids[1]) or len(ids[0])<55:
        raise ValueError("unbalanced or short")
    for seq,stamp in zip(ids,ticks):
        print("ID range",seq[0],seq[-1],"tick intervals",Counter(np.diff(stamp)))
        if any((b-a)%2**32!=1 for a,b in zip(seq,seq[1:])):
            raise ValueError("nonconsecutive ids")
    print("texture minus stereo ticks",Counter((v-u)%2**32 for u,v in zip(*ticks)))
    print("mean brightness after startup",np.mean(np.asarray(means)[:,1:],axis=1))
    if any(min(v[1:])<=0 or len(set(v[1:]))<2 for v in means):
        raise ValueError("blank or static channel")

for arg in sys.argv[1:]:
    check(arg)
