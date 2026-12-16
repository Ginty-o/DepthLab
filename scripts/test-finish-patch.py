"""Synthetic surface tests, no device or saved capture."""
from pathlib import Path
import runpy
import numpy as np

tools = runpy.run_path(str(Path(__file__).with_name("finish-patch.py")))
h = np.zeros((30, 96, 96), np.float32)
h[:,:,48:] = .6
h[:,:,15:18] = np.nan
h[3:,:,20] = np.nan
h[:6,:,25:35] += 2.
z = tools["fuse"](h)
assert np.isnan(z[:,15:18]).all() and np.isnan(z[:,20]).all()
assert np.max(abs(z[:,25:35])) < 1e-6
v,f = tools["triangulate"](z)
assert np.ptp(v[f,2],axis=1).max() < 1e-5
assert abs(np.ptp(v[:,2])-.6) < 1e-6
assert np.ptp(v[f,0],axis=1).max() <= .25
h[13] += .2
h[14] += 1.
h[15,:,::2] += .2
adjusted = tools["align"](h)
# A split anchor makes the tail worse. Decline the otherwise good shift.
assert np.array_equal(adjusted[13],h[13],equal_nan=True)
h[:6,:,25:35] -= 2.
adjusted = tools["align"](h)
assert np.nanmedian(abs(adjusted[13]-z)) < 1e-5
assert np.array_equal(adjusted[14],h[14],equal_nan=True)
assert np.nanmedian(abs(h[13]-z)) > .19
print("PASS step, blank, sparse, outliers, offset and source preservation")
