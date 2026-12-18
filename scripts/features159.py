"""Batch native metric feature extraction and bidirectional descriptor matches."""

import io
import struct
import subprocess

import cv2
import numpy as np


def call(studio, args, body):
    job = subprocess.run(
        [studio, *args], input=body.getbuffer(), stdout=subprocess.PIPE, check=True
    )
    return io.BytesIO(job.stdout)


def word(file):
    return struct.unpack("<I", file.read(4))[0]


def detect(left):
    gray = cv2.GaussianBlur(left, (0, 0), 2.2)
    kp, desc = cv2.SIFT_create(
        nfeatures=900, contrastThreshold=0.009, sigma=2.2
    ).detectAndCompute(gray, None)
    if not kp:
        return np.empty((0, 3), dtype="<f4"), None
    uv = np.asarray([p.pt for p in kp], dtype="<f4")
    x, y = np.rint(uv).astype(int).T
    return np.c_[uv, gray[y.clip(0, 631), x.clip(0, 767)]], desc


def infrared(studio, seq, frames, axes, path):
    body = io.BytesIO()
    body.write(struct.pack("<I", len(seq)))
    for f, (corner, _) in zip(frames, seq, strict=True):
        body.write(struct.pack("<III", f["id"], f["tick"], len(corner)))
        body.write(corner.astype("<f4", copy=False).tobytes())
    data = call(studio, ["--ir-landmarks", path], body)
    result = []
    for f, (corner, desc) in zip(frames, seq, strict=True):
        count = word(data)
        if not count:
            result.append(None)
            continue
        pick = np.frombuffer(
            data.read(8 * count), dtype=[("i", "<u4"), ("z", "<f4")], count=count
        )
        uv = corner[pick["i"], :2].astype(float)
        pts = np.c_[(uv + 0.25 - [384, 316]) / 660, np.ones(count)] * pick["z"][:, None]
        m = f["P"]
        result.append((((pts - m[:, 3]) @ m[:, :3]) @ axes.T, desc[pick["i"]]))
    if data.read(1):
        raise ValueError("extra IR features")
    return result


def associate(studio, seq, pairs, pool):
    from links38 import check, links

    normalized = []
    body = io.BytesIO()
    counts = [len(s[0]) if s else 0 for s in seq]
    pairs = [(i, j) for i, j in pairs if min(counts[i], counts[j]) >= 7]
    body.write(struct.pack("<II", len(seq), len(pairs)))
    for n, s in zip(counts, seq, strict=True):
        body.write(struct.pack("<I", n))
        if n:
            desc = s[1]
            body.write(desc.astype("<f4", copy=False).tobytes())
            normalized.append(
                (s[0], np.sqrt(desc / np.maximum(desc.sum(1, keepdims=True), 1)))
            )
        else:
            normalized.append(None)
    body.write(np.asarray(pairs, dtype="<u4").tobytes())
    results = []
    try:
        data = call(studio, ["--feature-pairs"], body)
        for i, j in pairs:
            k = word(data)
            hits = (
                None
                if k == 0xFFFFFFFF
                else np.frombuffer(data.read(8 * k), "<u4", count=2 * k).reshape(k, 2)
            )
            if hits is None or k >= 7:
                results.append((i, j, hits))
        if data.read(1):
            raise ValueError("extra matches")
    except subprocess.CalledProcessError:
        print("Feature GPU unavailable, using CPU correspondence", flush=True)
        return [
            v for v in pool.map(lambda p: links(normalized, p), pairs) if v is not None
        ]

    def verify(item):
        i, j, hits = item
        if hits is None:
            return links(normalized, (i, j))
        a = seq[i][0][hits[:, 0]]
        b = seq[j][0][hits[:, 1]]
        mask = check(a, b, i * 104729 + j)
        if mask is None:
            return None
        return np.column_stack(
            (np.repeat(i, mask.sum()), np.repeat(j, mask.sum()), a[mask], b[mask])
        )

    return [v for v in pool.map(verify, results) if v is not None]
