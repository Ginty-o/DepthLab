"""Count distinct supporting observations at fixed 3 mm pitch for E151."""

import struct
import sys
from pathlib import Path

import cv2
import numpy as np
from view3611 import label


def views(path):
    with path.open("rb") as f:
        if f.read(8) != b"DLCOVER1":
            raise ValueError("expected coverage audit")
        while True:
            header = f.read(12)
            if len(header) != 12:
                raise ValueError("incomplete coverage stream")
            fid, tick, n = struct.unpack("<III", header)
            if not n:
                if fid or tick or f.read(1):
                    raise ValueError("unexpected terminator")
                break
            if n > 768 * 632:
                raise ValueError("bad point count")
            v = np.fromfile(f, dtype="<f4", count=n * 3)
            if len(v) != 3 * n or not np.isfinite(v).all():
                raise ValueError("invalid points")
            yield fid, tick, v.reshape(-1, 3)


def votes(records):
    cells = []
    cloud = []
    ids = []
    raw = 0
    for frame, (_, _, points) in enumerate(records):
        raw += len(points)
        # Pack signed indices into three 21-bit fields, with Rust rounding for ties.
        idx = np.copysign(np.floor(abs(points / 3).astype("d") + 0.5), points).astype(
            "i8"
        )
        if (abs(idx) >= 2**20).any():
            raise ValueError("out of range")
        x, y, z = (idx + 2**20).T
        keys, k = np.unique(((x << 42) + (y << 21) + z)[::-1], return_index=True)
        cells.append(keys)
        cloud.append(points[-1 - k])
        ids.append(np.full(len(k), frame, np.int32))
    if not cells:
        raise ValueError("empty coverage stream")
    key = np.concatenate(cells)
    order = key.argsort(kind="stable")
    first = np.r_[0, np.flatnonzero(np.diff(key[order])) + 1]
    end = np.r_[first[1:], len(key)]
    last = order[end - 1]
    frames = np.concatenate(ids)
    return {
        "xyz": np.vstack(cloud)[last],
        "count": end - first,
        "start": frames[order[first]],
        "end": frames[last],
        "observations": raw,
        "views": len(ids),
    }


def side(xyz):
    # Project the side elevation, close to the operator's manually rotated view.
    x, y, z = xyz.T
    return 390 + 1.24 * (z - 300 - 0.01 * x), 243 - 1.24 * (y + 87 + 0.02 * x)


def windows(xyz):
    x, y = side(xyz)
    upper = ((x - 244) / 100) ** 2 + ((y - 139) / 102) ** 2 < 1
    lower = ((x - 449) / 109) ** 2 + ((y - 379 - 0.39 * (x - 449)) / 53) ** 2 < 1
    return upper, lower


def report(results, dst, filtered=None):
    xyz, count = results["xyz"], results["count"]
    x, y = side(xyz)
    palette = np.array(
        [
            [53.0, 74.0, 175.0],
            [35.0, 163.0, 217.0],
            [46.0, 222.0, 180.0],
            [243.0, 221.0, 112.0],
            [251.0, 133.0, 77.0],
        ]
    )[:, ::-1]
    f = np.clip((1 / xyz[:, 2].clip(1) - 1 / 750) / (1 / 180 - 1 / 750), 0, 0.9999) * 4
    color = np.stack([np.interp(f, np.arange(5), c) for c in palette.T], 1)
    sheet = np.full((720, 1610, 3), (37, 26, 17), "u1")
    label(sheet, 26, 46, "Which points repeat across frames?", 1.02, (251, 241, 228), 2)
    label(
        sheet,
        26,
        83,
        "Same recording and side view. Color indicates depth. Each 3 mm cell gets one vote per frame.",
        0.63,
        (211, 191, 165),
    )
    right = (
        (count >= 6, "Seen in at least six frames")
        if filtered is None
        else (filtered, "After checking other views")
    )
    for start, (visible, name) in [
        (25, (count >= 1, "All occupied cells")),
        (815, right),
    ]:
        u, v = np.rint(x).astype(int), np.rint(y).astype(int)
        k = np.where((u > 0) & (v > 0) & (u < 769) & (v < 485) & visible)[0]
        k = k[xyz[k, 0].argsort()[::-1]]
        page = sheet[156:642, start : start + 770]
        page[:] = (24, 16, 9)
        for dy in (0, 1):
            for dx in (0, 1):
                ii = k[u[k] + dx < 770]
                page[v[ii] + dy, u[ii] + dx] = color[ii]
        label(sheet, start, 134, name, 0.76, (184, 228, 97), 2)
        for cx, cy, a, b, angle in [(244, 139, 100, 102, 0), (449, 379, 118, 49, 22)]:
            cv2.ellipse(
                page, (cx, cy), (a, b), angle, 0, 360, (126, 126, 255), 1, cv2.LINE_AA
            )
    label(
        sheet,
        25,
        685,
        "The outlines approximate the two reported regions. Repeated observations can still contain systematic errors.",
        0.62,
        (220, 198, 181),
    )
    with dst.open("xb") as f:
        f.write(cv2.imencode(".png", sheet)[1].tobytes())
    for mask in windows(xyz):
        print(
            "window size, single-frame fraction and six-frame retention",
            int(mask.sum()),
            np.mean(count[mask] == 1),
            np.mean(count[mask] >= 6),
        )


if __name__ == "__main__":
    src, dst = map(Path, sys.argv[1:])
    results = votes(views(src))
    n = results["count"]
    print(results["views"], results["observations"], len(n), "distinct cells")
    print("views >= threshold, count, fraction")
    for k in [1, 2, 3, 4, 5, 8, 10, 20, 50, 100]:
        print(k, (n >= k).sum(), (n >= k).mean())
    with dst.open("xb") as f:
        np.savez(f, **results)
    report(results, dst.with_suffix(".png"))
