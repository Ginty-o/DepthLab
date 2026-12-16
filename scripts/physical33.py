"""D33 physical integration changes. Validate in both eyes before using any labels."""

import re
import sys
from pathlib import Path

import cv2
import numpy as np
from hdr33 import Pair, fuse
from plane32 import frames, maps

SEQ = [650, 2000, 4000, 2000] * 2


def infer(row, n, sign):
    # Isolate a step from a smooth ramp and require a unique local response.
    diff = np.diff(row[n - 5 : n + 9])
    r = (diff - np.median(diff)) * sign
    j = int(r.argmax())
    if r[j] < 0.65 or r[j] - np.partition(r, -2)[-2] < 0.45 or not 4 <= j <= 10:
        return None
    return n - 4 + j


def segment(means, commands):
    if (
        len(means) != 2
        or len(commands) != 8
        or not np.isfinite(means).all()
        or len(means[0]) < 174
    ):
        raise ValueError("incomplete schedule")
    raw = 2000
    edges = []
    for i, (n, value) in enumerate(commands):
        if value != SEQ[i] or n != 52 + 16 * i:
            raise ValueError("unexpected command")
        when = [infer(row, n, np.sign(value - raw)) for row in means]
        if None in when or when[0] != when[1]:
            raise ValueError(f"unverified change {n}: {when}")
        edges.append(when[0])
        raw = value
    if len(set(np.subtract(edges, [n for n, v in commands]))) > 1:
        raise ValueError("variable exposure timing")
    return edges


def rapid(name, save=None):
    data = frames(name, 250)
    text = Path("local/" + name + ".txt").read_text(encoding="utf-8-sig")
    if "idle=true quiet=true" not in text or "off_ack_ms=" not in text:
        raise ValueError("incomplete run")
    events = [
        tuple(map(int, m))
        for m in re.findall(
            r"bracket pairs=(\d+) request_us=(\d+) ack_us=(\d+) value=(\d+)", text
        )
    ]
    means = np.array([[v[-1].mean() for v in eye] for eye in data])
    on = np.flatnonzero(
        (means > 1.5 * means[:, 10:25].mean(1, keepdims=True) + 1).all(0)
    )
    if len(on) < 150 or (np.diff(on) != 1).any():
        raise ValueError("not a single lit segment")
    edges = segment(means, [(n, v) for n, t, u, v in events])
    if edges[0] <= on[0] or edges[-1] >= on[-1]:
        raise ValueError("unlit change")
    raw = np.zeros(len(data[0]), int)
    for lo, hi, val in zip(
        [on[0], *edges], [*edges, on[-1] + 1], [2000, *SEQ], strict=True
    ):
        raw[lo + 2 : hi - 2] = val
    times = np.array([u - t for _, t, u, _ in events])
    texture = np.array(
        [int(r.split(",")[4]) for r in text.splitlines() if ",luma," in r]
    )
    print(
        name,
        len(raw),
        "on",
        len(on),
        "usable",
        np.count_nonzero(raw),
        "edges",
        edges,
        "ack us",
        times.min(),
        times.max(),
        "texture dt",
        np.diff(texture),
    )
    if save:
        with open(save, "x") as f:
            print("index,id,tick,left,right,inferred_raw_or_0", file=f)
            for i, (j, t, *_) in enumerate(data[0]):
                print(i, j, t, *means[:, i], raw[i], sep=",", file=f)
    return data, raw


def rectified(data, indices):
    remaps = list(maps())
    for i in indices:
        yield tuple(
            cv2.remap(eye[i][-1], *m, cv2.INTER_LINEAR)
            for eye, m in zip(data, remaps, strict=True)
        )


def fixed(tags):
    first = None
    result = []
    for name, value in zip(tags, SEQ[:3], strict=True):
        if f"mono_exposure_request={value} gain=400" not in Path(
            "local/" + name + ".txt"
        ).read_text(encoding="utf-8-sig"):
            raise ValueError("profile mismatch")
        data = frames(name)
        with np.load("local/" + name + ".npz") as f:
            im = f["a"]
            if first is None:
                first = im
            shift, response = cv2.phaseCorrelate(first, im)
            if np.linalg.norm(shift) > 0.12 or response < 0.85:
                raise ValueError("target moved")
        for e, eye in enumerate(data):
            mu = np.array([t[-1].mean() for t in eye])
            on = np.where(mu > mu[5:12].mean() * 1.5 + 1)[0]
            if not np.array_equal(on, np.arange(18, 25)):
                raise ValueError("unexpected pulse")
            pixels = np.stack([eye[i][-1] for i in on])
            print(
                name,
                e,
                "ambient, IR increment, sat%, registration",
                np.round(
                    [
                        mu[5:12].mean(),
                        mu[on].mean() - mu[5:12].mean(),
                        100 * (pixels >= 248).mean(),
                        *shift,
                    ],
                    4,
                ),
            )
        result.append(data)
    return result


def pair(data, i, raw, images, pose):
    j, t, *_ = data[0][i]
    return Pair(j, t, raw, 400, True, pose, images, ((768, 632),) * 2)


def solve(groups, path):
    y, x = np.mgrid[-84:-16:0.25, 38:106:0.25].astype("f")
    levels = np.arange(-9, 10.1, 0.2, dtype="f")
    results = {}
    for name, subset in groups.items():
        z, score, _w = fuse(subset, x, y, levels, None)
        results[name] = z
        print(
            name,
            len(subset),
            "% valid, median score",
            round(100 * np.isfinite(z).mean(), 3),
            np.nanmedian(score[np.isfinite(z)]),
            flush=True,
        )
    with open(path, "xb") as f:
        np.savez(f, x=x, y=y, **results)
    when = ["650", "2000", "4000", "mixed"]
    common = np.isfinite(list(results.values())).all(0)
    for a in when:
        err = abs(results[a] - results[a + "b"])
        print(
            a,
            "common count / p50 p90 p95 mm / paired coverage and <=50um repeat over full crop",
            common.sum(),
            np.percentile(err[common], [50, 90, 95]).round(4),
            np.isfinite(err).mean(),
            (err <= 0.05).mean(),
        )


def stationary(name, path):
    data, raw = rapid(name)
    groups = {}
    pose = np.eye(3, 4, dtype="f")
    pose[2, 3] = 263
    # Six pairs per profile split into early and late three-pair subsets.
    for k, suffix in enumerate(["", "b"]):
        for value in sorted(set(SEQ)):
            ids = np.flatnonzero((raw == value) & (np.arange(len(raw)) // 114 == k))
            idx = ids[[1, len(ids) // 2, -2]]
            groups[str(value) + suffix] = [
                pair(data, i, value, im, pose)
                for i, im in zip(idx, rectified(data, idx), strict=True)
            ]
        groups["mixed" + suffix] = [
            groups[str(v) + suffix][j] for j, v in enumerate(SEQ[:3])
        ]
    solve(groups, path)


if __name__ == "__main__":
    cv2.setNumThreads(1)
    if sys.argv[1] == "fixed":
        fixed(sys.argv[2:])
    elif sys.argv[1] == "stationary":
        stationary(*sys.argv[2:])
    else:
        rapid(*sys.argv[1:])
