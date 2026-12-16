"""Offline E142. Associate one split's evidence with depth disagreement in another."""

import argparse
import base64
from pathlib import Path

import cv2
import numpy as np
from cloud29 import display
from phase31 import views
from sweep25 import sample


def neighborhood(z, width=7):
    finite = np.isfinite(z)
    k = np.ones((width, width), np.uint8)
    top = cv2.dilate(np.where(finite, z, -100), k)
    bottom = cv2.erode(np.where(finite, z, 100), k)
    return top - bottom > 0.30


def evidence(pairs, baseline, z):
    y, x = np.mgrid[-36:36:0.1, -36:36:0.1].astype("f")
    if z.shape != x.shape:
        raise ValueError("expected the D31 full 0.10 mm tile")
    # Count per-site conditions across synchronized pairs, excluding crop/padding.
    n, bright, dark, mismatch = np.zeros((4,) + z.shape, dtype="i")
    depth = np.nan_to_num(z)
    for f in pairs:
        u, v, w = (a * x + c * y + d * depth + e for a, c, d, e in f["P"])
        s = 1320 / w
        valid = (
            (w > 0)
            & (u * s < 767)
            & ((u - baseline) * s >= -768)
            & (v * s >= -632)
            & (v * s < 631)
        )
        l, r = sample(f, baseline, x, y, depth)
        # Zero can also indicate missing data after rectification. Exclude it.
        valid &= (l > 0) & (r > 0)
        hi = (l >= 248) | (r >= 248)
        low = (l <= 12) | (r <= 12)
        n += valid
        bright += valid & hi
        dark += valid & low
        mismatch += valid & (abs(l.astype("i") - r.astype("i")) >= 60)
    return n, bright, dark, mismatch


def report(base, other, pairs, baseline, labels):
    n, bright, dark, mismatch = evidence(pairs, baseline, base)
    sites = np.isfinite(base) & (2 * n >= len(pairs))
    common = sites & np.isfinite(other)
    err = abs(base - other)
    tail = common & (err > 0.5)
    edge = neighborhood(base)
    hot = bright * 4 >= n
    dim = dark * 4 >= n
    diff = mismatch * 4 >= n
    print(
        f"{len(pairs)} views, anchor {np.isfinite(base).sum()}, eligible {sites.sum()}, common {common.sum()}, >0.5 mm {tail.sum()}"
    )
    print(
        "group / % eligible / % missing other / median, p90 mm common / % common >0.5 mm / % of all >0.5 mm"
    )

    def row(label, mask):
        m = sites & mask
        c = m & common
        if not c.any():
            print(label, "no common sites")
            return
        print(
            label,
            round(100 * m.sum() / sites.sum(), 2),
            round(100 * (1 - c.sum() / m.sum()), 2),
            np.round(np.percentile(err[c], [50, 90]), 4),
            round(100 * tail[c].mean(), 2),
            round(100 * c[tail].mean(), 2) if tail.any() else "-",
        )

    for k, m in [
        ("all", sites),
        ("near clip", hot),
        ("dim", dim),
        ("bright or dim", hot | dim),
        ("remaining", ~(hot | dim)),
        ("ever near clip", bright > 0),
        ("intensity mismatch", diff),
        ("changing depth", edge),
        ("low span", ~edge),
        ("changing, midtones", edge & ~(hot | dim)),
        ("low span, midtones", ~edge & ~(hot | dim)),
        ("low span, bright or dim", ~edge & (hot | dim)),
    ]:
        row(k, m)
    for label, visible, steep in labels:
        if "7x7" in label:
            for flag, name in ((steep, "high"), (~steep, "low")):
                row(f"{label} {name} bright or dim", visible & flag & (hot | dim))
                row(f"{label} {name} remaining", visible & flag & ~(hot | dim))
    return sites, hot, dim


def hub_samples(shape):
    # Existing E137 rigid crop. Label the sites only after both depth maps are fixed.

    with open("local/hub28.ply") as f:
        header = [next(f) for _ in range(10)]
        if header[2].strip() != "comment E137 mm" or header[-1].strip() != "end_header":
            raise ValueError("expected E137 vendor crop")
        v = np.loadtxt(f, max_rows=int(header[3].split()[-1]))[:, :3]
    x, y, z = ((v - display[:3, 3]) @ display[:3, :3]).T
    i, j = np.rint((np.array([x, y]) + 36) * 10).astype(int)
    ok = (i >= 0) & (j >= 0) & (i < shape[1]) & (j < shape[0]) & (z > -7) & (z < 2)
    hi = np.full(shape, -100, "f")
    lo = -hi
    hits = np.zeros(shape, "f")
    ij = (j[ok], i[ok])
    np.maximum.at(hi, ij, z[ok])
    np.minimum.at(lo, ij, z[ok])
    np.add.at(hits, ij, 1)
    return hi, lo, hits


def independent_regions(shape):
    hi, lo, hits = hub_samples(shape)
    for k in (7, 13):
        kernel = np.ones((k, k), "u1")
        observed = (
            cv2.boxFilter(
                hits, -1, (k, k), normalize=False, borderType=cv2.BORDER_CONSTANT
            )
            >= 3
        )
        high = cv2.dilate(hi, kernel) - cv2.erode(lo, kernel) > 0.30
        yield f"Hub {k}x{k}", observed, high

    # Nominal design height map with E135 approximate in-plane transformation.
    # Map on the substrate, no depth from either D31 split used for assignment.
    with np.load("local/map16.npz") as cad:
        h = cad["z"].astype("f")
    yy, xx = np.mgrid[-36:36:0.1, -36:36:0.1]
    a, c = display[:2, 0], display[:2, 1]
    x, y = [p * xx + q * yy + t for p, q, t in zip(a, c, display[:2, 3], strict=True)]
    i = np.rint(-(y + 33.4) * np.hypot(1, 0.16) * 20 + 600).astype(int)
    j = np.rint((x - 17.65) * 20 + 700).astype(int)
    safe = (i >= 0) & (j >= 0) & (i < h.shape[1]) & (j < h.shape[0])
    heights = np.full(shape, np.nan, "f")
    heights[safe] = h[j[safe], i[safe]]
    for k in (7, 13):
        observed = (
            cv2.erode(
                np.isfinite(heights).astype("u1"),
                np.ones((k, k), "u1"),
                borderType=cv2.BORDER_CONSTANT,
                borderValue=0,
            )
            > 0
        )
        yield f"CAD {k}x{k}", observed, neighborhood(heights, k)


def missing(a, b, pairs, baseline, labels, offset):
    # Project at a separate mesh height to include regions where neither split
    # returned a depth. Restrict to low variation and nearby mesh support.
    hi, lo, hits = hub_samples(a.shape)
    _, visible, steep = labels[0]
    total = cv2.boxFilter(
        hits, -1, (5, 5), normalize=False, borderType=cv2.BORDER_CONSTANT
    )
    accum = cv2.boxFilter(
        (hi + lo) * 0.5 * hits,
        -1,
        (5, 5),
        normalize=False,
        borderType=cv2.BORDER_CONSTANT,
    )
    proxy = accum / np.maximum(1, total)
    n, bright, dark, _ = evidence(pairs, baseline, proxy + offset)
    keep = visible & ~steep & (total >= 1) & (n * 2 >= len(pairs))
    hot = bright * 4 >= n
    dim = dark * 4 >= n
    print(
        "Low-span Hub projection / count / % both missing / % one missing / % both measured"
    )
    for label, group in (
        ("mid", ~(hot | dim)),
        ("near clip", hot),
        ("dim", dim),
        ("either", hot | dim),
    ):
        ids = group & keep
        count = np.isfinite(a[ids]).astype(int) + np.isfinite(b[ids])
        if len(count):
            print(
                label,
                len(count),
                np.round(100 * np.bincount(count, minlength=3) / len(count), 2),
            )


def control(a, b, labels):
    err = abs(a - b)
    common = np.isfinite(err)
    print(
        "Independent labels / n common / % high span / % >0.5 high vs low / risk ratio / median mm high vs low"
    )
    for label, valid, high in labels:
        values = common & valid
        hi, lo = err[values & high], err[values & ~high]
        r1, r2 = (hi > 0.5).mean(), (lo > 0.5).mean()
        print(
            label,
            values.sum(),
            round(100 * high[values].mean(), 2),
            round(100 * r1, 2),
            round(100 * r2, 2),
            round(r1 / r2, 2),
            np.round([np.median(hi), np.median(lo)], 4),
        )


def write_report(path, a, b, flagged, labels):
    # Raw split differences and classifications only. No input photos embedded.
    if (
        path.suffix.lower() != ".html"
        or path.resolve().parent != Path("local").resolve()
    ):
        raise ValueError("choose a new HTML file directly under local/")
    sites, hot, dim = flagged
    _, visible, steep = labels[0]
    bits = (
        sites.astype("u1")
        + 2 * hot.astype("u1")
        + 4 * dim.astype("u1")
        + 8 * visible.astype("u1")
        + 16 * steep.astype("u1")
    )
    template = Path(__file__).with_suffix(".html").read_text(encoding="utf-8-sig")
    text = template.replace(
        "@MASK@", base64.b64encode(bits.tobytes()).decode()
    ).replace("@DIST@", base64.b64encode(abs(a - b).astype("<f4").tobytes()).decode())
    with path.open("x", encoding="utf-8") as f:
        f.write(text)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--report", type=Path, metavar="local/NAME.html")
    args = parser.parse_args()
    baseline, data = views()
    with np.load("local/phase31_0.npz") as raw:
        a, b = raw["a"], raw["b"]
    labels = list(independent_regions(a.shape))
    control(a, b, labels)
    for offset in (0, -0.25, 0.25):
        print("Proxy shift mm", offset)
        missing(a, b, data, baseline, labels, offset)
    for reverse in (False, True):
        pairs = [f for f in data if (f["fold"] == 2) == reverse]
        flags = report(
            b if reverse else a, a if reverse else b, pairs, baseline, labels
        )
        if not reverse and args.report:
            write_report(args.report, a, b, flags, labels)


if __name__ == "__main__":
    cv2.setNumThreads(1)
    main()
