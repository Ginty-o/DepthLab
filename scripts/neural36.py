"""Two-head stereo confidence and bounded height residual, trained on synthetic pixels only."""

import sys

import numpy as np
from bench36 import describe
from scipy.special import expit


def forward(net, X):
    x = np.clip((X - net["mean"]) / net["scale"], -4, 4)
    a = np.tanh(x @ net["A"] + net["a"])
    b = np.tanh(a @ net["B"] + net["b"])
    out = b @ net["C"] + net["c"]
    return x, a, b, expit(out[:, 0]), np.tanh(out[:, 1])


def predict(net, X):
    _, _, _, prob, r = forward(net, X)
    return prob, r * 0.09


def fit(X, y, epochs=16):
    if (
        len(X) != len(y)
        or X.ndim != 2
        or not np.isfinite(X).all()
        or not np.isfinite(y).all()
    ):
        raise ValueError("bad training data")
    rng = np.random.default_rng(3609)
    net = {"mean": X.mean(0), "scale": X.std(0).clip(0.01)}
    for k, n, m in [("A", X.shape[1], 24), ("B", 24, 16), ("C", 16, 2)]:
        net[k] = (rng.normal(size=(n, m)) / np.sqrt(n)).astype("f")
        net[k.lower()] = np.zeros(m, "f")
    first = {}
    second = {}
    t = 0
    for _ in range(epochs):
        order = rng.permutation(len(y))
        for start in range(0, len(y), 1024):
            idx = order[start : start + 1024]
            target = y[idx]
            x, a, b, p, r = forward(net, X[idx])
            z = np.stack(
                [
                    p - (abs(target) <= 0.15),
                    0.35 * np.clip(r - target / 0.09, -1, 1) * (1 - r * r),
                ],
                1,
            ) / len(idx)
            d = (z @ net["C"].T) * (1 - b * b)
            h = (d @ net["B"].T) * (1 - a * a)
            t += 1
            for key, grad in [
                ("C", b.T @ z),
                ("c", z.sum(0)),
                ("B", a.T @ d),
                ("b", d.sum(0)),
                ("A", x.T @ h),
                ("a", h.sum(0)),
            ]:
                first[key] = 0.9 * first.get(key, 0) + 0.1 * grad
                second[key] = 0.999 * second.get(key, 0) + 0.001 * grad**2
                net[key] -= (
                    0.002
                    * (first[key] / (1 - 0.9**t))
                    / (np.sqrt(second[key] / (1 - 0.999**t)) + 1e-7)
                )
    return net


def run(prefix, out):
    with np.load(prefix + "train.npz") as f:
        train = f["ids"]
        net = fit(f["X"], f["y"])
    with np.load(prefix + "test.npz") as f:
        if np.intersect1d(f["ids"], train).size:
            raise ValueError("leakage between scenes")
        ok = f["stats"][:, 2]
        p, d = predict(net, f["X"])
        y = f["y"]
        print("train test accepted", len(train), ok.sum())
        for label, e in [("no offset", y), ("offset", y - d)]:
            print(label, "all", describe(e, ok).round(6))
            for tag, weights in [
                ("analytic", f["w"]),
                ("learned", p),
                ("hybrid", p * f["w"]),
            ]:
                retained = ok & (weights >= np.quantile(weights[ok], 0.30))
                print(tag, "top70", describe(e, retained).round(6))
    with open(out, "xb") as f:
        np.savez(f, **net)


if __name__ == "__main__":
    run(*sys.argv[1:])
