"""D32 signal characterization and out-of-range phase checks. No device writes."""

import cv2
import numpy as np
from pattern32 import plane
from plane32 import maps, signals
from rays32 import B, F
from scipy.spatial import cKDTree


def characterize(tag):
    a = plane(tag)
    for eye, ((image, lit, pre, ids), (mx, my)) in enumerate(
        zip(signals("plane32" + tag), maps(), strict=True)
    ):
        # Plane support at known matched tiles only. Count native pixels once.
        m = a["m"]
        x, y, d = m[m[:, 4] > 0, :3].T
        j, i = np.rint(x - d * eye).astype(int), np.rint(y).astype(int)
        u, v = np.rint(mx[i, j]).astype(int), np.rint(my[i, j]).astype(int)
        mask = np.zeros_like(pre, "u1")
        for xx, yy in zip(u, v, strict=True):
            cv2.circle(mask, (xx, yy), 15, 1, -1)
        good = (mask > 0) & (lit.max(0) < 248)
        avg = lit.mean(0, dtype="f")
        var = lit.var(0, ddof=1, dtype="f")
        h = avg - pre
        hp = h - cv2.blur(h, (13, 13))
        peaks = (
            good
            & (hp == cv2.dilate(hp, np.ones((5, 5), "u1")))
            & (hp > np.sqrt(cv2.blur(hp * hp, (13, 13))))
        )
        pts = np.column_stack(np.where(peaks))
        nearest = cKDTree(pts).query(pts, k=2)[0][:, 1]
        # Pooled variance vs mean in five bins, large counts only.
        bins = np.arange(0, 241, 5)
        val = avg[good]
        keys = np.searchsorted(bins, val)
        n = np.bincount(keys)
        mean = np.bincount(keys, weights=val) / np.maximum(n, 1)
        vs = np.bincount(keys, weights=var[good]) / np.maximum(n, 1)
        use = (n >= 500) & (mean > 4)
        slope, intercept = np.polyfit(mean[use], vs[use], 1, w=np.sqrt(n[use]))
        print(
            tag,
            eye,
            "lit",
            ids.size,
            "peak count/nearest px",
            len(pts),
            np.median(nearest).round(3),
            "mean/sd/slope/intercept",
            np.round([val.mean(), np.sqrt(var[good].mean()), slope, intercept], 4),
        )
        # Combined optical, pattern and surface response, not a lens PSF.
        yy, xx = np.mgrid[:1263, :1536]
        zones = (xx < 512, (xx >= 512) & (xx < 1024), xx >= 1024)
        for k, zone in enumerate(zones):
            keep = good & zone
            if keep.sum() < 5000:
                continue
            widths = []
            for axis in (0, 1):
                ac = [1.0]
                for lag in range(1, 5):
                    use = keep & np.roll(keep, lag, axis)
                    ac.append(np.corrcoef(hp[use], np.roll(hp, lag, axis)[use])[0, 1])
                widths.append(
                    2
                    * np.interp(
                        0.5, np.minimum.accumulate(ac)[::-1], np.arange(5)[::-1]
                    )
                )
            print(
                "  region",
                k,
                "signal, HP, temporal SD, AC width Y X",
                np.round(
                    [
                        h[keep].mean(),
                        hp[keep].std(),
                        np.sqrt(var[keep].mean()),
                        *widths,
                    ],
                    3,
                ),
            )


def phase(p):
    theta = 2 * np.pi * p
    return np.stack((np.sin(theta), np.cos(theta)), axis=-1)


def test_phase(series):
    # Error of a template-derived depth against the same plane's fit.
    # Center the features within each plane to remove intercept confounding.
    def get(m):
        inside = m[:, 4] > 0
        pred = m[inside, 2] + m[inside, 5]
        x = phase(pred)
        return x - x.mean(0), -m[inside, 5]

    pairs = [get(m) for m in series]
    for i, (x, y) in enumerate(pairs):
        tx, ty = map(
            np.concatenate,
            zip(*(p for j, p in enumerate(pairs) if j != i), strict=True),
        )
        beta = np.linalg.lstsq(tx, ty, rcond=None)[0]
        yield beta, y, y - x @ beta


def main():
    cv2.setNumThreads(1)
    planes = [plane(k) for k in "abcd"]
    for tag, f, (beta, raw, fixed) in zip(
        "abcd", planes, test_phase([v["m"] for v in planes]), strict=True
    ):
        characterize(tag)
        scale = B * F / f["p"][2] ** 2
        print(
            "phase",
            tag,
            "coeff sin/cos",
            beta.round(4),
            "plane p50/p90 mm before/after",
            np.round(
                np.percentile(np.abs([raw, fixed]), [50, 90], axis=1).T * scale, 5
            ),
        )


if __name__ == "__main__":
    main()
