"""Independent FAST read, D30 ray coordinates and full-board controls."""

from pathlib import Path

import cv2
import numpy as np

FAST = Path("local/e49/after/FAST")
GRID = np.array(
    [
        (x, y)
        for y in range(5)
        for x in sorted(list(range(7)) + {1: [2.5, 3.5], 3: [1.5, 2.5, 4.5]}.get(y, []))
    ]
)
SITES = np.c_[(np.array([3, 2]) - GRID) * 32, np.zeros(40)]


def read(path):
    rows = np.loadtxt(path, delimiter=",", skiprows=1)
    if rows.shape != (120, 6) or not np.isfinite(rows).all():
        raise ValueError(f"incomplete board {path}")
    a = rows[np.lexsort((rows[:, 1], rows[:, 0]))].reshape(3, 40, 6)
    if not (
        (a[:, :, 0] == np.arange(3)[:, None]).all()
        and (a[:, :, 1] == np.arange(40)).all()
        and (a[:, :, 2:4] == GRID).all()
    ):
        raise ValueError(f"bad IDs or sites {path}")
    size = np.array([[1536, 1264], [1536, 1264], [1920, 1200]])[:, None, :]
    if (a[:, :, 4:] < 0).any() or (a[:, :, 4:] >= size).any():
        raise ValueError("out of frame")
    return a[:, :, 4:].copy()


def group(tag):
    if tag == "old":
        paths = [
            Path("local") / p
            for p in (
                "e70a-final82.csv",
                "e70b-final82.csv",
                "e82c.csv",
                "e83b.csv",
                "e83c/pose-01.csv",
                "e106center.csv",
            )
        ]
    else:
        root = Path("local") / tag
        paths = [
            next(
                f
                for k in ["selected", "pose"]
                if (f := root / f"{k}-{i:02}.csv").exists()
            )
            for i in range(1, 16)
        ]
    return np.stack([read(p) for p in paths])


def fast():
    left, right = [
        np.fromfile(FAST / (n + "CCF_bin.txt"), "<f8") for n in ["Left", "Right"]
    ]
    if left.size != 23 or right.size != 23:
        raise ValueError("bad CCF")
    l, r = [a[13:22].reshape(3, 3) for a in (left, right)]
    R = r @ l.T
    t = right[10:13] - R @ left[10:13]
    return np.array([np.delete(a[:10], 4) for a in (left, right)]), R, t


def matrix(l):
    fx, fy, cx, cy = l[:4]
    return np.array([[fx, 0, cx], [0, fy, cy], [0, 0, 1.0]])


def rect(rig):
    _, r, t = rig
    x = -r.T @ t
    x /= np.linalg.norm(x)
    y = np.cross(np.array([0.0, 0, 1]) + r[2], x)
    y /= np.linalg.norm(y)
    axes = np.stack([x, y, np.cross(x, y)])
    return axes, axes @ r.T


def pixels(uv, l, r):
    p = cv2.undistortPoints(
        uv.reshape(-1, 1, 2).copy(),
        matrix(l),
        l[4:],
        None,
        r,
        None,
        (cv2.TERM_CRITERIA_COUNT, 16, 0),
    )
    return p.reshape(uv.shape) * 1320 + [768, 632]


def triangulate(views, rig):
    l, _r, t = rig
    a, b = rect(rig)
    u, v = pixels(views[:, 0], l[0], a), pixels(views[:, 1], l[1], b)
    disp = u[:, :, 0] - v[:, :, 0]
    if (disp <= 0).any():
        raise ValueError("invalid disparity")
    q = np.stack(
        [
            u[:, :, 0] - 768,
            (u[:, :, 1] + v[:, :, 1]) / 2 - 632,
            np.full_like(disp, 1320),
        ],
        2,
    )
    return (q * (np.linalg.norm(t) / disp[:, :, None])) @ a, u[:, :, 1] - v[:, :, 1]


def align(x, y):
    u, _, v = np.linalg.svd((x - x.mean(0)).T @ (y - y.mean(0)))
    r = v.T @ np.diag([1, 1, np.linalg.det(v.T @ u.T)]) @ u.T
    return r, y.mean(0) - r @ x.mean(0)


def metrics(views, rig):
    points, vertical = triangulate(views, rig)
    center = points - points.mean(1, keepdims=True)
    normal = np.linalg.svd(center, full_matrices=False)[2][:, -1]
    z = np.einsum("nij,nj->ni", center, normal)
    width = np.linalg.norm(
        points[:, [0, 7, 16, 23, 33]] - points[:, [6, 15, 22, 32, 39]], axis=2
    )
    return np.stack(
        [
            points[:, :, 2].mean(1),
            np.sqrt(np.mean(vertical**2, 1)),
            np.sqrt(np.mean(z * z, 1)),
            width.mean(1) - 192,
        ],
        1,
    )


if __name__ == "__main__":
    rig = fast()
    print("baseline", np.linalg.norm(rig[2]))
    for name in ["e84b", "e85a", "e86a", "old"]:
        v = group(name)
        m = metrics(v, rig)
        points, dy = triangulate(v, rig)
        print(
            name,
            len(v),
            "median depth/vertical rms/plane rms/span bias",
            np.median(m, 0).round(4),
            "dy",
            np.percentile(dy, [5, 50, 95]).round(3),
        )
