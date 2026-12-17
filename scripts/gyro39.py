"""Integrate bracketed device gyro intervals. Estimate one bias per take in radians/s."""

import numpy as np
from graph38 import load_trace, matrix
from scipy.spatial.transform import Rotation


def integrate(tick, rate, edges):
    # Split each measured trapezoid at requested camera times.
    if (
        len(tick) < 2
        or len(edges) < 2
        or rate.shape != (len(tick), 3)
        or not all(np.isfinite(x).all() for x in [tick, rate, edges])
    ):
        raise ValueError("invalid gyro samples")
    if (
        np.any(np.diff(tick.astype(float)) <= 0)
        or np.any(np.diff(edges.astype(float)) <= 0)
        or edges[0] < tick[0]
        or edges[-1] > tick[-1]
    ):
        raise ValueError("unbracketed or unordered motion")
    t = np.union1d(tick, edges)
    w = np.stack([np.interp(t, tick, col) for col in rate.T], 1)
    q = Rotation.from_rotvec(
        0.5 * (w[:-1] + w[1:]) * (np.diff(t) / 1e4)[:, None]
    ).as_quat()
    # Parallel prefix product of quaternions, maintaining time order.
    stride = 1
    while stride < len(q):
        a, b = q[:-stride], q[stride:]
        q[stride:] = np.c_[
            a[:, 3:] * b[:, :3] + b[:, 3:] * a[:, :3] + np.cross(a[:, :3], b[:, :3]),
            a[:, 3] * b[:, 3] - np.sum(a[:, :3] * b[:, :3], axis=1),
        ]
        stride *= 2
    p = Rotation.from_quat(np.vstack(([0, 0, 0, 1], q))[np.searchsorted(t, edges)])
    gap = ~np.isin(np.diff(tick), [12, 13])
    left = np.searchsorted(tick, edges[:-1], side="right") - 1
    right = np.searchsorted(tick, edges[1:])
    gaps = np.r_[0, gap.cumsum()]
    good = (gaps[left] == gaps[right]) & (np.diff(edges) <= 3500)
    return p[:-1].inv() * p[1:], good


def motion(path, trace, ids, prior):
    imu = np.loadtxt(path, delimiter=",", skiprows=1, ndmin=2)
    if imu.shape[1] != 7 or not np.isfinite(imu).all():
        raise ValueError("invalid motion columns")
    trace_rows = load_trace(trace)
    rows = {int(r["id"]): r for r in trace_rows}
    if len(rows) != len(trace_rows) or any(i not in rows for i in ids):
        raise ValueError("missing or repeated pose IDs")
    ok = [int(r["id"]) for r in trace_rows if r["status"] == "ok"]
    if not ok or ids[0] - ok[0] > 160 or ok[-1] - ids[-1] > 160:
        raise ValueError("unsupported trajectory endpoint")
    if any(rows[i]["status"] != "ok" for i in ids):
        raise ValueError("need valid pose samples")
    ticks = np.array([int(rows[i]["tick"]) for i in ids])
    rate = imu[:, [5, 4, 6]] * [-1, 1, 1] * 0.00013335648
    pose = np.asarray([matrix(rows[i])[0] for i in ids])
    visual = Rotation.from_matrix(prior[:, :3, :3] @ pose)
    dt = np.diff(ticks) * 1e-4
    raw, valid = integrate(imu[:, 0], rate, ticks)
    residual = (raw.inv() * (visual[:-1].inv() * visual[1:])).as_rotvec()
    reliable = valid & (dt > 0.12)
    if reliable.sum() < 12 or np.mean(valid) < 0.9:
        raise ValueError("too little continuous gyro support")
    bias = np.median(-residual[reliable] / dt[reliable, None], axis=0)
    if np.linalg.norm(bias) > 0.018:
        raise ValueError("gyro bias outside supported range")
    gyro, valid = integrate(imu[:, 0], rate - bias, ticks)
    err = np.linalg.norm(
        (gyro.inv() * (visual[:-1].inv() * visual[1:])).as_rotvec(), axis=1
    )
    valid &= err < 0.012
    if valid.mean() < 0.85:
        raise ValueError("visual and angular movement disagree")
    print(
        "bias rad/s",
        bias.round(6),
        "intervals",
        valid.sum(),
        "of",
        len(valid),
        "residual mrad before / after",
        np.median(np.linalg.norm(residual[valid], axis=1)) * 1e3,
        np.median(err[valid]) * 1e3,
        flush=True,
    )
    return pose, gyro.as_matrix(), valid, bias
