"""Read-only audit of archived vendor IR property requests and their transaction evidence."""

import os
import re
import sys
from collections import Counter
from pathlib import Path


def audit(lines):
    # No raw packet output and no cross-log state. Match only the speckle property
    # between its setProperty start and finish, not unrelated camera calls.
    last = None
    pending = None
    period = None
    rows = []
    for line in lines:
        if "setProperty start" in line:
            pending = None
            m = re.search(
                r'cmd:  "(CameraExposure|SpeckleLuminance|ScanTriggerPeriod)"', line
            )
            if not m:
                continue
            values = list(map(int, re.findall(r"QVariant\(qlonglong, (\d+)\)", line)))
            time = line[:23]
            if m[1] == "CameraExposure" and len(values) == 2 and values[0] == 0:
                last = (time, values[1])
            if m[1] == "ScanTriggerPeriod" and len(values) == 1:
                period = values[0]
            if m[1] == "SpeckleLuminance" and len(values) == 1:
                pending = [time, values[0], last, period, False, False, False]
                rows.append(pending)
                last = None
        if pending is None:
            continue
        if "HID Senddata" in line:
            sent = re.search(r'HID Senddata "3003102307([\da-fA-F]{4})', line)
            if sent:
                pending[4] = int(sent[1], 16) == pending[1]
        if 'rev hid mes success,data= "03102306' in line and pending[4]:
            pending[5] = True
        if "setProperty finish" in line:
            pending[6] = bool(re.search(r"errCode:\s+0\b", line))
            pending = None
    return rows


def ms(t):
    return sum(
        int(x) * k
        for x, k in zip(
            re.split(r"[:.]", t[11:23]), [3600000, 60000, 1000, 1], strict=True
        )
    )


def report(folder):
    rows = []
    files = sorted(folder.glob("*.txt"))
    for f in files:
        with f.open(errors="ignore") as data:
            rows.extend(audit(data))
    pairs = Counter()
    for t, lv, ex, period, sent, reply, ok in rows:
        if (
            ex is not None
            and t[:10] == ex[0][:10]
            and 0 <= ms(t) - ms(ex[0]) <= 100
            and sent
            and reply
            and ok
        ):
            pairs[ex[1], lv] += 1
    if not rows:
        raise ValueError("no archived speckle requests")
    print(
        "files, requested, same-value TX, reply after TX, completed",
        len(files),
        len(rows),
        *[sum(r[i] for r in rows) for i in (4, 5, 6)],
    )
    print("period context", Counter(r[3] for r in rows))
    print(
        "confirmed transactions with adjacent mono request, equal",
        sum(pairs.values()),
        sum(n for (a, b), n in pairs.items() if a == b),
    )
    print("mono/speckle values and counts", sorted(pairs.items()))


if __name__ == "__main__":
    report(
        Path(sys.argv[1])
        if len(sys.argv) > 1
        else Path(os.environ["ProgramFiles"]) / "Shining3d/EXStar Hub/syncservice/log"
    )
