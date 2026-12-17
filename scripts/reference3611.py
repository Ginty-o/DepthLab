"""D36.11. Offline only. Use pixel ROIs to initialize matching without reference lengths."""

import sys
from pathlib import Path

import cv2
import numpy as np
from hdr33 import Pair
from plane32 import maps, signals
from rays32 import B, C, F
from rig31 import FAST, fast, matrix, rect
from stereo36 import match
from visibility36 import assess


def stereo_pose(left, right):
    # Use four corresponding approximate corners only to define the search region.
    uv = np.asarray(left, float) - C
    d = np.asarray(left, float)[:, 0] - right
    if min(d) < 80:
        raise ValueError("bad ROI disparity")
    p = np.column_stack([uv, np.full(4, F)]) * B / d[:, None]
    c = p.mean(0)
    _, _, v = np.linalg.svd(p - c, full_matrices=False)
    n = v[-1] * np.sign(v[-1, 2])
    x = (p[1] + p[2] - p[0] - p[3]) * 0.5
    x = x - n * (x @ n)
    x /= np.linalg.norm(x)
    y = np.cross(n, x)
    P = np.column_stack([x, y, n, c])
    corners = (p - c) @ P[:, :2]
    return P.astype("f"), corners


def images(tag):
    src = Path("local") / tag
    log = src.with_suffix(".txt").read_text(encoding="utf-8-sig")
    if "idle=true quiet=true" not in log or "off_ack_ms=" not in log:
        raise ValueError("unverified capture")
    data = list(signals(tag))
    if not np.array_equal(data[0][-1], data[1][-1]):
        raise ValueError("unsynchronized")
    ambient = tuple(
        cv2.remap(k[2], *m, cv2.INTER_LINEAR) for k, m in zip(data, maps(), strict=True)
    )
    raw = np.memmap(src / "ep83.bin", mode="r", dtype="u1")
    tex = []
    for line in log.splitlines():
        if not line.startswith("frame,") or ",luma," not in line:
            continue
        _, offset, _, id, t, *_ = line.split(",")
        pos = int(offset)
        if (
            raw[pos : pos + 4].tobytes() != bytes((61, 64, 7, 0))
            or int.from_bytes(raw[pos + 4 : pos + 8], "big") != int(id)
            or int.from_bytes(raw[pos + 12 : pos + 16], "big") != int(t)
        ):
            raise ValueError("texture packet mismatch")
        tex.append(raw[pos + 64 : pos + 64 + 1920 * 1200].reshape(1200, 1920))
    if len(tex) < 40:
        raise ValueError("short texture")
    return tuple(np.clip(k[0], 0, 255) for k in data), (
        *ambient,
        np.mean(tex[5:-4], axis=0, dtype="f"),
    )


def world(roi, im, centers, step=0.12, mode="wide"):
    p, uv = stereo_pose(*roi)
    low, high = uv.min(0), uv.max(0)
    bounds = ((*list(low - 9), -6), (*list(high + 9), 7))
    pair = Pair(0, 0, 2000, 400, True, p, im, ((768, 632),) * 2)
    a, b = [
        match(pair, eye, bounds, step, mode == "adaptive", False, split=mode == "split")
        for eye in (0, 1)
    ]
    valid, w, *_ = assess(a, b, centers)
    xyz = (a.points() - p[:, 3]) @ p[:, :3]
    good = valid & (w > 0.08) & np.all((xyz > bounds[0]) & (xyz < bounds[1]), axis=2)
    return p, uv, xyz[good], w[good]


def texture_pose():
    left, tex = [
        np.fromfile(FAST / (n + "CCF_bin.txt"), "<f8") for n in ("Left", "Tex")
    ]
    R = tex[13:22].reshape(3, 3) @ left[13:22].reshape(3, 3).T
    t = tex[10:13] - R @ left[10:13]
    return R @ rect(fast())[0].T, t, matrix(tex), tex[5:10]


# Approximate ROI in native rectified coordinates, clockwise. Last entry is
# the opposite-eye x coordinate of each corresponding corner.
A = ([[1249, 236], [1438, 232], [1410, 476], [1229, 478]], [516, 695, 704, 535])
ROIS = {
    "sd36a": A,
    "sd36b": A,
    "sd36c": ([[796, 672], [912, 674], [911, 830], [796, 826]], [324, 436, 440, 329]),
}


def surface(xyz, w, mask):
    # Independent robust disparity-derived fits in the interior and outer band.
    points = xyz[mask]
    w = w[mask]
    if len(points) < 150:
        raise ValueError("insufficient support")
    rng = np.random.default_rng(3611)
    a = np.c_[points[:, :2], np.ones(len(points))]
    ids = rng.integers(len(points), size=(500, 3))
    ids = ids[abs(np.linalg.det(a[ids])) > 12]
    if not len(ids):
        raise ValueError("collinear")
    candidates = np.linalg.solve(a[ids], points[ids, 2, None])[:, :, 0]
    sampled = rng.choice(len(a), min(len(a), 2500), replace=False)
    coef = candidates[
        (
            (abs(a[sampled] @ candidates.T - points[sampled, 2, None]) < 0.20)
            * w[sampled, None]
        )
        .sum(0)
        .argmax()
    ]
    for limit in [0.5, 0.32, 0.25, 0.22, 0.22]:
        residual = points[:, 2] - a @ coef
        weight = np.sqrt(w * np.maximum(0, 1 - (residual / limit) ** 2) ** 2)
        if np.count_nonzero(weight) < 100:
            raise ValueError("weak surface")
        coef = np.linalg.lstsq(a * weight[:, None], points[:, 2] * weight, rcond=None)[
            0
        ]
    residual = points[:, 2] - a @ coef
    take = abs(residual) < 0.25
    return coef, np.r_[len(a), take.sum(), np.percentile(abs(residual[take]), [50, 95])]


def estimate(uv, xyz, w, backed=True):
    outer = np.max(abs(uv), axis=0)
    gap = (abs(xyz[:, :2]) - outer).max(1)
    face, stats = surface(xyz, w, gap < -2.5)
    if not backed:
        return face, stats, np.full(3, np.nan), np.full(4, np.nan)
    base, stats2 = surface(xyz, w, (gap > 2.5) & (gap < 7.5))
    return face, stats, base, stats2


def chart(p, face):
    # Return a metric, orthonormal in-plane basis from the stereo fit.
    n = np.r_[-face[:2], 1.0]
    n /= np.linalg.norm(n)
    u = np.array([1.0, 0, face[0]])
    u /= np.linalg.norm(u)
    return np.column_stack(
        [
            p[:, :3] @ np.column_stack([u, np.cross(n, u), n]),
            p[:, 3] + p[:, 2] * face[2],
        ]
    )


def sample(img, eye, P, x, y):
    points = P[:, 3] + x[..., None] * P[:, 0] + y[..., None] * P[:, 1]
    if eye == 2:
        r, t, k, d = texture_pose()
        cam = points @ r.T + t
        uv = cv2.projectPoints(cam.reshape(-1, 3), np.zeros(3), np.zeros(3), k, d)[
            0
        ].reshape(*x.shape, 2)
    else:
        uv = (points[..., :2] - [eye * B, 0]) * (F / points[..., 2, None]) + C
    return cv2.remap(
        img, uv.astype("f"), None, cv2.INTER_CUBIC, borderValue=float("nan")
    )


ROIS["sd36d"] = (
    [[1188, 531], [1320, 532], [1313, 697], [1184, 695]],
    [687, 810, 809, 689],
)


def edge(im, eye, P, axis, sign, half, multiple=False):
    # Scan isolated contrast peaks normal to approximate boundaries. Use
    # a metric step of 0.025 to interpolate, never as a resolution claim.
    t = np.arange(-half[1 - axis] + 2, half[1 - axis] - 2, 0.10)
    s = np.arange(-2.3, 2.31, 0.025) + sign * half[axis]
    normal, along = np.meshgrid(s, t)
    x, y = (normal, along) if axis == 0 else (along, normal)
    v = sample(im, eye, P, x, y)
    v = cv2.GaussianBlur(v, (0, 0), 0.12 / 0.025, sigmaY=0.22 / 0.10)
    grad = sign * np.gradient(v, axis=1)
    if multiple:
        return supported(t, s, grad, eye, sign)
    k = grad.argmax(1).clip(1, len(s) - 2)
    a, b, c = [grad[np.arange(len(k)), k + d] for d in [-1, 0, 1]]
    peak = s[k] + 0.025 * 0.5 * (c - a) / np.maximum(1e-6, 2 * b - a - c)
    valid = (
        np.isfinite(peak)
        & (b > (0.45 if eye == 2 else 0.028))
        & (k > 10)
        & (k < len(s) - 11)
    )
    if valid.sum() < 30:
        return np.full(5, np.nan)
    rng = np.random.default_rng(411)
    # RANSAC handles a missing chamfer, lock switch, shadow or lettering.
    i, j = rng.choice(np.flatnonzero(valid), size=(2, 600))
    slope = (peak[i] - peak[j]) / np.where(abs(t[i] - t[j]) > 4, t[i] - t[j], np.nan)
    center = peak[i] - t[i] * slope
    errors = abs(peak[:, None] - center - slope * t[:, None])
    k = ((errors < 0.105) & valid[:, None] & (abs(slope) < 0.12)).sum(0).argmax()
    ok = valid & (errors[:, k] < 0.15)
    for limit in [0.17, 0.135, 0.11, 0.10]:
        if ok.mean() < 0.33 or np.ptp(t[ok]) < 0.45 * np.ptp(t):
            return np.full(5, np.nan)
        m, d = np.polyfit(t[ok], peak[ok], 1)
        residual = abs(m * t + d - peak)
        ok = valid & (residual < limit)
    if ok.mean() < 0.33:
        return np.full(5, np.nan)
    return np.array([m, d, ok.mean(), np.median(residual[ok]), np.median(b[ok])])


def supported(t, s, grad, eye, sign):
    # Look for a long straight transition shared across rows. Preserve
    # secondary peaks, since the exterior cast shadow can be much stronger.
    threshold = 0.42 if eye == 2 else 0.016
    r, k = np.nonzero(
        (grad == cv2.dilate(grad, np.ones((1, 13), "u1"))) & (grad > threshold)
    )
    keep = (k > 9) & (k < len(s) - 10)
    r, k = r[keep], k[keep]
    if len(k) < 35:
        return np.full(5, np.nan)
    a, b, c = [grad[r, k + d] for d in [-1, 0, 1]]
    peak = s[k] + 0.025 * 0.5 * (c - a) / np.maximum(1e-6, 2 * b - a - c)
    rng = np.random.default_rng(411)
    i, j = rng.integers(0, len(r), (2, 1200))
    delta = t[r[i]] - t[r[j]]
    slope = (peak[i] - peak[j]) / np.where(abs(delta) > 4, delta, np.nan)
    center = peak[i] - t[r[i]] * slope
    errors = abs(peak[:, None] - center - slope * t[r, None])
    n = ((errors < 0.1) & (abs(slope) < 0.12)).sum(0)
    if n.max() < 0.35 * len(t):
        return np.full(5, np.nan)
    # Prefer the first sustained transition out from the object when tied.
    score = n / len(t) - 0.07 * (center - s.mean()) * sign
    k = np.argmax(np.where(n >= n.max() * 0.85, score, -np.inf))
    ok = errors[:, k] < 0.12
    for limit in [0.12, 0.11, 0.095]:
        if ok.sum() < 0.33 * len(t) or np.ptp(t[r[ok]]) < 0.45 * np.ptp(t):
            return np.full(5, np.nan)
        m, d = np.polyfit(t[r[ok]], peak[ok], 1)
        residual = abs(m * t[r] + d - peak)
        ok = residual < limit
    return np.array(
        [m, d, ok.sum() / len(t), np.median(residual[ok]), np.median(b[ok])]
    )


def spans(lines):
    # Distances between fitted boundaries at the center cross sections.
    slope = lines[..., 0].mean(-1)
    return (lines[..., 1, 1] - lines[..., 0, 1]) / np.hypot(1, slope)


def solve(tag):
    im, imgs = images(tag)
    p, uv, xyz, w = world(ROIS[tag], im, np.load("local/rig34.npz")["centers"])
    face, s, base, t = estimate(uv, xyz, w, tag not in ["sd36a", "sd36b"])
    P = chart(p, face)
    half = abs(uv).max(0)
    lines = np.array(
        [
            [
                [edge(img, eye, P, axis, sign, half) for sign in (-1, 1)]
                for axis in (0, 1)
            ]
            for eye, img in enumerate(imgs)
        ]
    )
    print(tag, "z", P[2, 3], "top", face, s, "support", base, t)
    tilt = np.linalg.norm(base[:2] - face[:2])
    step = (base[2] - face[2]) / np.linalg.norm(np.r_[base[:2], 1.0])
    if tag in ("sd36a", "sd36b") or t[1] < t[0] * 0.65 or tilt > 0.06:
        step = np.nan
    print(
        "step",
        step,
        "tilt",
        tilt,
        "dimensions\n",
        spans(lines).round(4),
        "\nsupport",
        lines[..., 2].round(2).reshape(3, -1),
    )
    enhanced, fixed = silhouette(imgs, P, half, step)
    points = ((xyz @ p[:, :3].T + p[:, 3]) - P[:, 3]) @ P[:, :3]
    g = np.arange(-23, 23, 0.05, dtype="f")
    x, y = np.meshgrid(g, g)
    tex = sample(imgs[2], 2, P, x, y)
    return {
        "P": P,
        "corners": uv,
        "points": points,
        "w": w,
        "pose": p,
        "face": face,
        "base": base,
        "step": step,
        "lines": enhanced,
        "fixed": fixed,
        "strongest": lines,
        "sizes": spans(enhanced),
        "stats": np.stack([s, t]),
        "texture": tex,
    }


ROIS["sd36e"] = (
    [[1183, 522], [1357, 524], [1351, 649], [1177, 645]],
    [681, 846, 845, 680],
)


def correct(lines, centers, step):
    corrected = lines.copy()
    if not np.isfinite(step):
        return np.full_like(lines, np.nan)
    for i, (camera, edges) in enumerate(zip(centers, lines, strict=True)):
        for axis in (0, 1):
            for side, sign in enumerate((-1, 1)):
                m, c = edges[axis, side, :2]
                gap = camera[axis] - m * camera[1 - axis] - c
                if sign * gap > 0:
                    corrected[i, axis, side, 1] = c - gap * step / (-camera[2])
    return corrected


def silhouette(imgs, p, half, step):
    lines = np.array(
        [
            [
                [edge(im, i, p, j, sign, half, True) for sign in (-1, 1)]
                for j in range(2)
            ]
            for i, im in enumerate(imgs)
        ]
    )
    R, t, *_ = texture_pose()
    centers = (np.array([[0, 0, 0], [B, 0, 0], -R.T @ t]) - p[:, 3]) @ p[:, :3]
    return lines, correct(lines, centers, step)


ROIS["sd36f"] = (
    [[1109, 539], [1243, 542], [1240, 639], [1106, 636]],
    [721, 848, 847, 719],
)


def run(out):
    out = Path(out)
    out.mkdir(exist_ok=False)
    for tag in ROIS:
        result = solve(tag)
        with (out / (tag + ".npz")).open("xb") as f:
            np.savez_compressed(f, **result)
        for key in ["strongest", "lines", "fixed"]:
            value = spans(result[key])
            print(
                tag,
                key,
                value.round(4).ravel(),
                "median",
                np.array(
                    [
                        np.median(v[np.isfinite(v)])
                        if np.isfinite(v).sum() >= 2
                        else np.nan
                        for v in value.T
                    ]
                ).round(4),
            )


if __name__ == "__main__":
    run(*sys.argv[1:])
