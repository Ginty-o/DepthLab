"""Aggregate saved vendor traffic only, never print identifiers or raw commands."""
import os
import re
from collections import Counter
from pathlib import Path

root = Path(os.environ['ProgramFiles']) / 'Shining3d/EXStar Hub/syncservice/log'
counts = Counter()
for path in sorted(root.glob('*2026_12_14*.txt')):
    log = path.read_text(errors='ignore')
    if 'concurrentCtrlIOTCP Send' not in log:
        continue
    for value in re.findall(r'(?:TCP rev CMD Matched|TCP Send CMD Success),CMD= "([a-f0-9]+)"',log):
        b = bytes.fromhex(value)
        index = 8 if b[0] == 250 else 3
        ok = b[index] == len(b) and sum(b[:-1]) % 256 == b[-1]
        counts['valid' if ok else 'excluded'] += 1
    print(path.stem.split('_')[-3], Counter(re.findall(r'Wireless Connect:.*?pkt_type= (\d+).*?sensor info= (\d+)',log)))
print(counts)
