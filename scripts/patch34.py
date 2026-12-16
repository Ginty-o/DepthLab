"""Oriented metric charts and view-specific, two-eye visibility. World units mm."""

from dataclasses import dataclass

import cv2
import numpy as np
from rays32 import B, F


def unit(x):
    a = np.array(x, "f")
    s = np.linalg.norm(a)
    if a.shape != (3,) or not np.isfinite(s) or s < 1e-6:
        raise ValueError("degenerate axis")
    return a / s


@dataclass(frozen=True)
class Chart:
    base: np.ndarray  # [xyz,row,col], h grows towards the visible side
    axis: np.ndarray

    @classmethod
    def create(cls, center, normal, tangent, x, y):
        h = unit(normal)
        a = unit(tangent)
        u = unit(a - h * np.dot(a, h))
        v = np.cross(u, h)
        if x.shape != y.shape or x.ndim != 2 or not np.isfinite(x + y).all():
            raise ValueError("invalid chart grid")
        p = np.asarray(center, "f")
        if p.shape != (3,) or not np.isfinite(p).all():
            raise ValueError("invalid origin")
        return cls(
            (p[:, None, None] + u[:, None, None] * x + v[:, None, None] * y).astype(
                "f"
            ),
            h,
        )

    def world(self, height):
        return self.base + self.axis[:, None, None] * height

    def camera(self, pose):
        return (pose[:, :3] @ self.base.reshape(3, -1)).reshape(self.base.shape) + pose[
            :, 3, None, None
        ], (pose[:, :3] @ self.axis)[:, None, None]

    def local_pose(self, pose, pitch):
        # Rigid chart coordinates with local Z pointing into the surface.
        u = unit(self.base[:, 0, 1] - self.base[:, 0, 0])
        v = unit(self.base[:, 1, 0] - self.base[:, 0, 0])
        r = np.column_stack((u, v, -self.axis))
        if abs(np.linalg.det(r) - 1) > 0.0001 or pitch <= 0:
            raise ValueError("invalid chart orientation")
        y, x = np.indices(self.base.shape[1:], dtype="f")
        if (
            np.max(
                abs(
                    self.base
                    - self.base[:, 0:1, 0:1]
                    - pitch * (x * u[:, None, None] + y * v[:, None, None])
                )
            )
            > 0.001
        ):
            raise ValueError("need regular isotropic grid")
        return np.column_stack(
            (pose[:, :3] @ r, pose[:, :3] @ self.base[:, 0, 0] + pose[:, 3])
        ).astype("f")


def project(q, principal):
    x, y, z = q
    k = F / np.maximum(1, z)
    return [(k * (x - j * B) + u, k * y + v) for j, (u, v) in enumerate(principal)]


def zbuffer(u, v, d, shape):
    mask = (
        np.isfinite(u + v + d)
        & (d > 1)
        & (u >= 0)
        & (u < shape[1] - 0.5)
        & (v >= 0)
        & (v < shape[0] - 0.5)
    )
    buf = np.full(shape, 1e6, "f")
    np.minimum.at(
        buf, (np.rint(v[mask]).astype(int), np.rint(u[mask]).astype(int)), d[mask]
    )
    return cv2.erode(buf, np.ones((3, 3), "u1"))


def visibility(surfaces, coords, z):
    weight = np.ones_like(z, dtype="f")
    for buf, (u, v) in zip(surfaces, coords, strict=True):
        near = cv2.remap(buf, u, v, cv2.INTER_NEAREST, borderValue=1e6)
        weight = np.minimum(weight, np.clip(1 - (z - near - 0.22) / 0.55, 0.06, 1))
    return weight * (z > 1)


def select(chart, frames, seed, limit):
    # Tile-level ranking, retaining weight for incomplete coverage. Neither
    # the seed nor its colour are used as a source of measured height.
    if limit < 1 or not frames:
        raise ValueError("no views")
    if len({f.frame for f in frames}) != len(frames) or len(
        {f.tick for f in frames}
    ) != len(frames):
        raise ValueError("duplicate frame")
    scores = []
    shape = chart.base.shape[1:]
    small = (max(1, shape[1] // 24), max(1, shape[0] // 24))
    for f in frames:
        if not f.valid:
            raise ValueError("unverified frame")
        origin, axis = chart.camera(f.pose)
        q = origin + axis * np.nan_to_num(seed)
        cosine = np.ones(shape, "f")
        for j in (0, 1):
            r = q - np.array([j * B, 0, 0], "f")[:, None, None]
            cosine = np.minimum(
                cosine, -np.sum(r * axis, 0) / np.maximum(np.linalg.norm(r, axis=0), 1)
            )
        w = np.clip((cosine - 0.12) / 0.88, 0, 1) ** 2
        for im, (u, v) in zip(f.images, project(q, f.principal), strict=True):
            gray = cv2.remap(im, u, v, cv2.INTER_LINEAR).astype("f")
            w *= np.clip((gray - 1) / 9, 0, 1) * np.clip((252 - gray) / 30, 0, 1)
        scores.append(cv2.resize(w, small, interpolation=cv2.INTER_AREA))
    scores = np.stack(scores)
    k = min(len(scores), limit)
    best = np.argsort(-scores, axis=0, kind="stable")[:k]
    mask = np.zeros_like(scores)
    np.put_along_axis(mask, best, 1, axis=0)
    return [
        cv2.resize(m, shape[::-1], interpolation=cv2.INTER_LINEAR)
        for m in (mask * np.sqrt(scores))
    ]


def triangles(chart, height, maximum):
    # Each oriented chart has its own index space, including opposite sheets.
    xyz = chart.world(height).transpose(1, 2, 0)
    ids = np.arange(height.size).reshape(height.shape)
    a, b, c, d = [
        x.ravel() for x in (ids[:-1, :-1], ids[:-1, 1:], ids[1:, :-1], ids[1:, 1:])
    ]
    t = np.concatenate([np.stack([a, c, b], 1), np.stack([b, c, d], 1)])
    z = height.ravel()[t]
    good = np.isfinite(z).all(1) & (np.ptp(z, axis=1) < maximum)
    used, idx = np.unique(t[good], return_inverse=True)
    return xyz.reshape(-1, 3)[used], idx.reshape(-1, 3)


def write_mesh(path, charts, maximum=0.38):
    faces = []
    verts = []
    n = 0
    for chart, h in charts:
        pts, t = triangles(chart, h, maximum)
        faces.append(t + n)
        n += len(pts)
        verts.append(pts)
    if not n:
        raise ValueError("no supported faces")
    ts = np.concatenate(faces)
    with open(path, "x") as out:
        print(
            "ply\nformat ascii 1.0\ncomment D34 independent charts mm\nelement vertex",
            n,
            file=out,
        )
        print(
            "property float x\nproperty float y\nproperty float z\nelement face",
            len(ts),
            file=out,
        )
        print("property list uchar int vertex_indices\nend_header", file=out)
        np.savetxt(out, np.concatenate(verts), fmt="%.5f")
        np.savetxt(out, ts, fmt="3 %d %d %d")
    return n, len(ts)
