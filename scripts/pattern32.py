"""Reconstruct two repeatable angular pattern maps from training planes only."""

import cv2
import numpy as np
from rays32 import candidates, evaluate, fit, norm, plane, project


def warp(a, b, center):
    q = np.array([[500.0, 300.0], [1300.0, 300.0], [1300.0, 950.0], [500.0, 950.0]])
    transform = cv2.getPerspectiveTransform(
        q.astype("f"), project(a, b, q, center).astype("f")
    )
    return lambda image: cv2.warpPerspective(
        image, transform, (1536, 1264), flags=cv2.INTER_LINEAR
    )


def region(a):
    mask = np.zeros(a["a"].shape, "u1")
    for x, y in a["m"][a["m"][:, 4] > 0, :2]:
        cv2.circle(mask, (round(x), round(y)), 25, 1, -1)
    return cv2.erode(mask, np.ones((29, 29), "u1")).astype("f")


def solve(train, centers, epochs=10):
    fields = np.zeros((len(centers), 1264, 1536), "f")
    work = []
    for a in train:
        fwd = [warp(train[0], a, c) for c in centers]
        back = [warp(a, train[0], c) for c in centers]
        work.append((fwd, back, norm(a["a"]), region(a)))
    for _ in range(epochs):
        changes = np.zeros_like(fields)
        for fwd, back, target, mask in work:
            diff = mask * (target - sum(f(k) for f, k in zip(fwd, fields, strict=True)))
            for layer, f in zip(changes, back, strict=True):
                layer += f(diff)
        fields = fields * 0.992 + changes * (0.95 / (len(train) * len(centers)))
    return fields


def predict(base, dest, centers, fields):
    return sum(warp(base, dest, c)(v) for c, v in zip(centers, fields, strict=True))


def compare(train, test, centers):
    ok = region(test) > 0
    for view in train:
        for c in centers:
            ok &= warp(view, test, c)(region(view)) > 0.9
    target = norm(test["a"])[ok]

    def score(v):
        return round(float(np.corrcoef(v[ok], target)[0, 1]), 4)

    print("test sites", ok.sum())
    for model in (centers.mean(0, keepdims=True), centers[:1], centers[1:], centers):
        f = solve(train, model)
        pred = predict(train[0], test, model, f)
        print(
            "model",
            model[:, 1].round(3),
            "NCC",
            score(pred),
            "shifted",
            score(np.roll(pred, 11, axis=1)),
        )
    return f


def main():
    cv2.setNumThreads(3)
    a, b, c, d = map(plane, "abcd")
    initial = fit(a, b, candidates(a, b))
    print("A+B -> C")
    evaluate(a, c, initial)
    compare([a, b], c, initial)
    # Larger separation for virtual center fitting, final blind check on D.
    centers = fit(a, c, candidates(a, c))
    print("A+C+B -> D")
    evaluate(a, d, centers)
    layers = compare([a, c, b], d, centers)
    print("alternative AB fit on D")
    evaluate(a, d, initial)
    print("same test after fitting D, diagnostic only")
    fit(a, d, candidates(a, d))
    return layers, centers


if __name__ == "__main__":
    main()
