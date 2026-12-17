"""Synthetic width transfer. Same noisy rectified pairs for both stereo matchers."""

import cv2
import numpy as np
from cloud29 import stereo
from stereo39 import compute

WIDTHS = np.array([0.1, 0.2, 0.3, 0.5, 1.0, 2.0])
CENTERS = np.arange(-25, 26, 10)
B = 96.71636585
F = 1320.0


def pair(seed, axis=0, depth=300.0, height=1.0):
    # Front faces and a backing plane. Analytic ray intersections evaluated
    # at 4 subpixel offsets across each ridge. Texture lives on the surfaces.
    rng = np.random.default_rng(seed)
    tex = rng.normal(120, 48, (484, 484)).astype("f")
    tex = cv2.GaussianBlur(tex, (3, 3), 0.55)
    cam = np.eye(4)[:3]
    cam[:, 3] = [rng.uniform(-0.12, 0.12), rng.uniform(-0.12, 0.12), depth]
    images = np.zeros((2, 1264, 1536), "u1")
    for eye in range(2):
        x0 = round(768 - B * eye * F / depth) - 210
        v, u = np.mgrid[-210:210, x0 - 768 : x0 - 768 + 420].astype("f")
        dx = B * eye - cam[0, 3]
        dy = -cam[1, 3]
        uv = []
        for shift in [-0.375, -0.125, 0.125, 0.375]:
            x = u + shift * (axis == 0)
            y = v + shift * (axis == 1)
            top = (x if axis == 0 else y) * ((depth - height) / F) + (
                dx if axis == 0 else dy
            )
            mask = np.zeros_like(top, bool)
            for center, width in zip(CENTERS, WIDTHS, strict=True):
                mask |= abs(top - center) < width * 0.5
            scale = (depth - mask.astype("f") * height) / F
            a = 242 + (x * scale + dx) * F / depth
            b = 242 + (y * scale + dy) * F / depth
            uv.append(cv2.remap(tex, a.astype("f"), b.astype("f"), cv2.INTER_LINEAR))
        value = cv2.GaussianBlur(np.mean(uv, 0), (3, 3), 0.52) + rng.normal(
            0, 1.2, top.shape
        )
        images[eye, 422:842, x0 : x0 + 420] = value.clip(5, 245)
    return images, cam


def run(n=8):
    results = []
    for i in range(2 * n):
        axis = i % 2
        images, cam = pair(i, axis)
        base = stereo({"P": cam, "img": images}, B, np.eye(4))[0]
        detail = compute(images, cam, B, np.zeros((720, 720), "f"))[0]

        def score(cloud, axis=axis):
            x, y, z = cloud[:, [axis, 1 - axis, 2]].T

            # Height within the true footprint, count missed peaks as zero.
            def ridge(center, width):
                m = (abs(y) < 30) & (abs(x - center) <= width / 2)
                return -np.median(z[m]) if m.sum() >= 30 else 0.0

            return [ridge(c, w) for c, w in zip(CENTERS, WIDTHS, strict=True)]

        results.append([score(base), score(detail)])
    return np.asarray(results)


if __name__ == "__main__":
    cv2.setNumThreads(1)
    a = run()
    print("1 mm relief at widths", WIDTHS)
    for name, v in zip(["wide", "adaptive"], a.transpose(1, 0, 2), strict=True):
        print(
            name,
            "median",
            np.round(np.median(v, axis=0), 3),
            "within 0.2 mm",
            np.sum(abs(v - 1) < 0.2, axis=0),
            "/",
            len(v),
        )
        print(
            "vertical/horizontal",
            np.round(np.median(v.reshape(-1, 2, len(WIDTHS)), axis=0), 3),
        )
