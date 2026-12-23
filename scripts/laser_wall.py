"""Offline stationary-wall hypothesis test. No range prior, markers or EXStar."""

import argparse
from pathlib import Path

import cv2
import numpy as np
from laser_records import read_trial, require
from rig31 import fast, pixels, rect

FOCAL = 1320.0
CENTRE = np.array([768.0, 632.0])


def rows(xy):
    by_row = {}
    for i, y in enumerate(np.rint(xy[:, 1]).astype(int)):
        by_row.setdefault(y, []).append(i)
    require(all(len(v) <= 128 for v in by_row.values()), "too many lines in one row")
    return by_row


def candidates(left, right):
    """Keep observation indices for a mutual-uniqueness test after plane fitting."""
    l, r = rows(left), rows(right)
    parts = []
    for y in sorted(l.keys() & r.keys()):
        i, j = np.meshgrid(l[y], r[y])
        parts.append(np.column_stack((i.ravel(), j.ravel())))
    require(parts, "no common rows")
    i, j = np.concatenate(parts).T
    disparity = left[i, 0] - right[j, 0]
    rays = np.column_stack(((left[i] - CENTRE) / FOCAL, np.ones(len(i))))
    return rays, disparity, i, j


def peaks(d):
    """1.5 px moving count across the entire positive disparity range."""
    useful = d[(d > 1) & (d < 1536)]
    counts = np.bincount(np.rint(useful * 4).astype(int), minlength=6145)
    smooth = np.convolve(counts, np.ones(6, dtype=int), "same")
    out = []
    for _ in range(3):
        peak = int(smooth.argmax())
        out.append((peak / 4, int(smooth[peak])))
        smooth[max(0, peak - 16) : peak + 17] = 0
    return out


def unique(a, plane, band):
    rays, d, i, j = a
    ids = np.flatnonzero((d > 1) & (np.abs(rays @ plane - d) < band))
    # Count both eyes using the original mask to reject even chained ties.
    li, rj = i[ids], j[ids]
    return ids[(np.bincount(li)[li] == 1) & (np.bincount(rj)[rj] == 1)]


def fit(a):
    rays, d, _, _ = a
    modes = peaks(d)
    peak, count = modes[0]
    require(count >= 300 and count >= 1.25 * modes[1][1], "weak or ambiguous stripes")
    plane = np.array([0.0, 0.0, peak])
    for band in (1.5, 0.65, 0.65, 0.65, 0.65):
        ids = unique(a, plane, band)
        require(len(ids) >= 300, "too few one-to-one matches")
        plane, _, rank, _ = np.linalg.lstsq(rays[ids], d[ids], rcond=None)
        require(rank == 3 and plane[2] > 1, "degenerate plane")
    ids = unique(a, plane, 0.65)
    require(
        len(ids) >= 300 and np.all(np.ptp(rays[ids, :2], axis=0) > 0.08),
        "insufficient spread",
    )
    return plane, ids, modes


def triangulate(a, ids, fb):
    rays, d, _, _ = a
    return rays[ids] * (fb / d[ids, None])


def repeat(samples):
    """One observed median-depth sample per small ray cluster in a majority of frames."""
    obs = np.concatenate(
        [np.c_[p, np.full(len(p), idx)] for idx, p in enumerate(samples)]
    )
    xy = obs[:, :2] / obs[:, 2:3] * FOCAL + CENTRE
    y = np.rint(xy[:, 1])
    order = np.lexsort((xy[:, 0], y))
    keep = []
    k = 0
    while k < len(order):
        start = k
        first = order[start]
        while (
            k < len(order)
            and y[order[k]] == y[first]
            and xy[order[k], 0] - xy[first, 0] <= 2
        ):
            k += 1
        group = order[start:k]
        if len(group) <= len(samples) // 2 or len(set(obs[group, 3])) != len(group):
            continue
        z = obs[group, 2]
        keep.append(group[np.argmin(abs(z - np.median(z)))])
    require(len(keep) >= 300, "little repeated support")
    return obs[keep, :3]


def supported_stripes(cloud):
    # Reject isolated, repeating fragments. Only input points are returned.
    xy = cloud[:, :2] / cloud[:, 2:3] * FOCAL + CENTRE
    x, y = np.rint(xy.T).astype(int)
    x -= x.min()
    y -= y.min()
    require(x.max() < 4096 and y.max() < 4096, "invalid rectification")
    mask = np.zeros((y.max() + 1, x.max() + 1), np.uint8)
    mask[y, x] = 1
    _, labels = cv2.connectedComponents(cv2.dilate(mask, np.ones((5, 5), np.uint8)))
    ids = labels[y, x]
    return cloud[np.bincount(ids)[ids] >= 24]


def write_ply(path, xyz):
    header = "\n".join(
        [
            "ply",
            "format binary_little_endian 1.0",
            "comment mm in rectified left camera coordinates",
            f"element vertex {len(xyz)}",
            "property float x",
            "property float y",
            "property float z",
            "end_header",
            "",
        ]
    )
    with path.open("xb") as f:
        f.write(header.encode("ascii"))
        f.write(xyz.astype("<f4").tobytes())


def preview(mono, events):
    """The JPEG stream has no frame IDs. Check timing by observed brightness."""
    active = np.array([bool(e[2]) for e in events])
    require(len(mono) == len(events) and (~active).sum() >= 4, "preview count")
    images = [cv2.imdecode(np.frombuffer(jpeg, np.uint8), 0) for jpeg in mono]
    require(
        all(img is not None and img.shape == (632, 768) for img in images),
        "mono format",
    )
    images = np.stack(images).astype("f4")
    delta = images - np.median(images[~active], axis=0)
    energy = (delta > 8).mean((1, 2))
    require(
        energy[active].min() > max(0.001, 2 * energy[~active].max()),
        "mono timing mismatch",
    )
    scores = []
    for img, (_, _, eyes) in zip(delta[active], (e for e in events if e[2])):
        u, v = np.floor(eyes[0] / 2).astype(int).T
        good = u + 6 < img.shape[1]
        scores.append([img[v[good], u[good] + i].mean() for i in [0, 6]])
    print(
        "mono mean signal at decoded x and +6 preview pixels", np.mean(scores, axis=0)
    )
    return delta[active].mean(axis=0)


def solve(events):
    rig = fast()
    rr = rect(rig)
    fb = FOCAL * np.linalg.norm(rig[2])
    estimates = []
    samples = []
    test = []
    for frame, _, eyes in events:
        if not eyes:
            continue
        a = candidates(*(pixels(eye, rig[0][j], rr[j]) for j, eye in enumerate(eyes)))
        plane, ids, modes = fit(a)
        z = fb / plane[2]
        print(
            f"frame {frame}  L/R {len(eyes[0])}/{len(eyes[1])}  peaks {modes}  "
            f"unique {len(ids)}  centre {z:.2f} mm"
        )
        if not samples:
            reference = plane
        else:
            # Compare to the first fit using a deliberately wider stereo gate.
            xyz = triangulate(a, unique(a, reference, 2.5), fb)
            test.extend(abs(xyz @ reference - fb) / np.linalg.norm(reference))
        estimates.append(z)
        samples.append(triangulate(a, ids, fb))
    require(len(samples) >= 3 and len(test) >= 300, "insufficient frames")
    require(np.ptp(estimates) < 0.01 * np.median(estimates), "inconsistent plane range")
    print(
        "first plane vs later matches, 2.5 px gate",
        len(test),
        "p50/p90 mm",
        np.percentile(test, [50, 90]),
    )
    cloud = repeat(samples)
    print("majority support before fragment removal", len(cloud))
    cloud = supported_stripes(cloud)
    require(len(cloud) >= 300, "insufficient stripe continuity")
    errors = (cloud @ reference - fb) / np.linalg.norm(reference)
    print(
        "repeated points",
        len(cloud),
        "p50/p90 mm",
        np.percentile(abs(errors), [50, 90]),
    )
    print("median centre Z mm", np.median(estimates), "span mm", np.ptp(estimates))
    return cloud, errors, np.median(estimates)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("recording", type=Path)
    parser.add_argument("--out", type=Path, help="new directory for PLY and evidence")
    args = parser.parse_args()
    events, mono = read_trial(args.recording)
    lit = [i for i, e in enumerate(events) if e[2]]
    print("events", len(events), "line payloads at", lit)
    if not lit:
        require(args.out is None, "no illuminated frames to export")
        return
    require(
        lit == list(range(min(lit), max(lit) + 1))
        and min(lit) > 0
        and max(lit) + 1 < len(events),
        "unbounded or interrupted pulse",
    )
    signal = preview(mono, events)
    cloud, errors, z = solve(events)
    if args.out:
        args.out.mkdir(parents=True, exist_ok=False)
        write_ply(args.out / "wall.ply", cloud)
        np.savez(
            args.out / "evidence.npz", signal=signal, cloud=cloud, errors=errors, z=z
        )


if __name__ == "__main__":
    main()
