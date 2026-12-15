"""Inspect a cropped, near-upright partial cylinder in a DepthLab ASCII PLY.
Requires NumPy. Native units only. No reference diameter or mesh scaling.
"""
import argparse
import numpy as np


def fit(points):
    if len(points) < 100 or not np.isfinite(points).all():
        raise ValueError("Need at least 100 finite samples")
    p = points - [0, np.median(points[:, 1]), 0]
    x, y, z = p.T
    # Algebraic circle seed, then robust radial least squares with free tilt.
    mat = np.column_stack([2*x, 2*z, np.ones(len(x))])
    a, b, c = np.linalg.lstsq(mat, x*x+z*z, rcond=None)[0]
    t = np.array([a, b, 0., 0., np.sqrt(a*a+b*b+c)])

    def residual(params):
        a, b, u, v, radius = params
        axis = np.array([u, 1, v])
        axis /= np.linalg.norm(axis)
        q = p - [a, 0, b]
        return np.linalg.norm(q - (q @ axis)[:, None]*axis, axis=1) - radius

    for i in range(25):
        err = residual(t)
        jac = np.column_stack([(residual(t+d)-err)/1e-5 for d in np.eye(5)*1e-5])
        w = 1 / (1 + (err/max(.8, 8*.7**i))**2)
        step, _, rank, _ = np.linalg.lstsq(jac*w[:, None], err*w, rcond=None)
        if rank != 5:
            raise ValueError("Degenerate fit")
        t -= step
    err = np.abs(residual(t))
    ok = err < 2
    a, b, u, v, radius = t
    if radius <= 0 or ok.mean() < .7 or np.hypot(u, v) > .4:
        raise ValueError("Poor support or excessive tilt")
    angles = np.degrees(np.arctan2(x-a-u*y, b+v*y-z))[ok]
    arc = np.ptp(np.percentile(angles, [2, 98]))
    if not 60 <= arc <= 200:
        raise ValueError("Insufficient visible arc or ambiguous orientation")
    return 2*radius, ok.sum(), arc, np.median(err)


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("ply")
    parser.add_argument("bounds", nargs=6, type=float, help="xmin xmax ymin ymax zmin zmax")
    args = parser.parse_args()
    with open(args.ply, encoding="ascii") as f:
        n = 0
        for line in f:
            if line.startswith("element vertex "):
                n = int(line.split()[-1])
            if line.strip() == "end_header":
                break
        if not n:
            raise ValueError("Missing vertices")
        vertices = np.loadtxt(f, max_rows=n, usecols=(0, 1, 2))
    low, high = np.array(args.bounds).reshape(3, 2).T
    crop = vertices[((vertices > low) & (vertices < high)).all(axis=1)]
    diameter, count, arc, error = fit(crop)
    print(f"Diameter {diameter:.2f} native units, support {count}/{len(crop)}, "
          f"approx. arc {arc:.1f} deg, median radial error {error:.2f}")
