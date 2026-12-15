"""Offline E70/E71 fixture check. No scanner I/O or persistent calibration output."""
from pathlib import Path
import runpy
import numpy as np
import cv2 as cv

def load(name, key):
    return runpy.run_path(str(Path(__file__).with_name(name)))[key]

def main():
    pose = load("board-observations.py", "pose")
    white = load("measure-white.py", "white")
    a, ta, ea = pose("e70a")
    b, tb, eb = pose("e70b")
    residuals = np.stack((ea, eb))
    if not np.isfinite(residuals).all() or residuals.max() > 1.1:
        raise ValueError("Outside E70 regression envelope")
    print("Board relative rotation degrees", np.degrees(np.linalg.norm(cv.Rodrigues(b @ a.T)[0])))
    print("Board origin shift in left camera, native units", tb - ta)
    samples = np.stack([white("local/" + name) for name in ("e71a", "e71b")])
    print("Max clipped fraction", samples[:,:,4].max())
    if samples.shape != (2, 40, 5) or not np.isfinite(samples).all() or samples[:,:,4].max() > 0.001:
        raise ValueError("Incomplete, invalid or clipped reference")
    rgb = samples[:,:,:3].mean(axis=1)
    if rgb.min() <= 0:
        raise ValueError("Nonpositive channel")
    scale = rgb[0,1] / rgb[0]
    trial = rgb[1] * scale
    print("Preview-only scale from A", scale, "B adjusted ROI mean", trial)
    error = np.max(np.abs(trial / trial[1] - 1))
    print("B worst relative residual", error)
    if error > .02:
        raise ValueError("Reference not repeatable")
    print("Fixture passed. No sensor gains or calibration changes.")

if __name__ == "__main__":
    main()
