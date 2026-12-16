"""D33 matched-budget comparisons. Measured pattern maps, simulated images."""

from dataclasses import replace

import cv2
import numpy as np
from hdr33 import fuse, recommend
from scene33 import optics, scene, surface


def evaluate(rig, seed, distance, moving=True, fixed_pulse=False):
    poses = [
        scene(rig, i, 2000, seed, distance, moving, fixed_pulse=fixed_pulse)
        for i in range(12)
    ]
    plan = recommend(poses[0].images, 2000, 0.4, True)
    print("seed", seed, "distance", distance, "motion", moving, "plan", plan)
    y, x = np.mgrid[-10:10:0.25, -24:24:0.25].astype("f")
    truth = np.where(surface(x, y), -1.35, 0)
    borders = (
        cv2.morphologyEx(truth.astype("f"), cv2.MORPH_GRADIENT, np.ones((7, 7), "u1"))
        > 0
    )
    flat = ~borders

    def summarize(z):
        err = abs(z - truth)

        def report(mask):
            delta = err[mask]
            return (
                [
                    round(float(t), 4)
                    for t in [
                        100 * np.isfinite(delta).mean(),
                        100 * (delta <= 0.05).mean(),
                        np.nanmedian(delta),
                        np.nanpercentile(delta, 90),
                    ]
                ]
                if np.isfinite(delta).any()
                else [0, 0, None, None]
            )

        print(
            "valid%, <=50um%, p50/90 mm",
            report(flat),
            "dark, bright, edge <=50um%",
            np.round(
                [
                    100 * (err[m] <= 0.05).mean()
                    for m in [flat & (x < -9), flat & (x > 9), borders]
                ],
                2,
            ),
        )

    for name, raw in [
        ("short", [650]),
        ("reference", [2000]),
        ("long", [4000]),
        ("mixed", plan),
    ]:
        frames = [
            poses[i]
            if raw[i % len(raw)] == 2000
            else scene(
                rig,
                i,
                raw[i % len(raw)],
                seed,
                distance,
                moving,
                fixed_pulse=fixed_pulse,
            )
            for i in range(12)
        ]
        depths = np.arange(-2.1, 0.81, 0.1, dtype="f")
        print(name, end=" ")
        summarize(fuse(frames, x, y, depths, None)[0])
    print("mixed broad", end=" ")
    summarize(fuse(frames, x, y, depths)[0])
    if moving:
        rng = np.random.default_rng(seed)

        def jitter(f):
            p = f.pose.copy()
            p[:, 3] += rng.normal(0, 0.1, 3)
            return replace(f, pose=p)

        print("mixed pose jitter", end=" ")
        summarize(fuse([jitter(f) for f in frames], x, y, depths, None)[0])
        print("ignore motion", end=" ")
        summarize(
            fuse([replace(f, pose=poses[0].pose) for f in frames], x, y, depths, None)[
                0
            ]
        )


def intensity(rig):
    # Numerical stress test only. No relation to a physical projector control.
    y, x = np.mgrid[-10:10:0.25, -24:24:0.25].astype("f")
    z = np.where(surface(x, y), -1.35, 0)
    flat = (
        cv2.morphologyEx(z.astype("f"), cv2.MORPH_GRADIENT, np.ones((7, 7), "u1")) == 0
    )
    for scale in (0.5, 1, 1.5):
        frames = [
            scene(rig, i, 2000, 1, 315, pattern_strength=scale) for i in range(12)
        ]
        estimate, _, _ = fuse(frames, x, y, np.arange(-2.1, 0.81, 0.1, dtype="f"), None)
        print(
            "relative simulated pattern intensity",
            scale,
            "flat,dark,bright <=50um%",
            np.round(
                [
                    100 * (np.abs(estimate[m] - z[m]) <= 0.05).mean()
                    for m in [flat, flat & (x < -9), flat & (x > 9)]
                ],
                2,
            ),
        )


if __name__ == "__main__":
    cv2.setNumThreads(1)
    model = optics()
    for seed, distance in enumerate([285, 315, 380]):
        evaluate(model, seed, distance)
    evaluate(model, 4, 315, False)
    intensity(model)
