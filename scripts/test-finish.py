"""Surface finish checks, independent of STEP and scanner data."""
import runpy
from pathlib import Path
import numpy as np

finish = runpy.run_path(str(Path(__file__).with_name("relief-finish.py")))["finish"]
rng = np.random.default_rng(18)
y,x = np.indices((320,480))
plane = x*.00025 + y*.0001
raw = plane + rng.normal(0,.014,plane.shape)
raw[120:135,120:135] = np.nan
out = finish(raw)
assert np.array_equal(np.isnan(raw),np.isnan(out))
assert np.nanmax(abs(out-raw)) <= .100001
print("plane RMS",np.nanstd(raw-plane),np.nanstd(out-plane))
assert np.nanstd(out-plane)<.008
for width in (1,2,4,8):
    line = (x>=240)&(x<240+width)
    clean = plane + .05*line
    for broad in (False,True):
        a = finish(clean,broad)-plane
        h = np.median(a[line])
        print("broad",broad,"width mm",width*.05,"recovered mm",round(h,5))
        if not broad:
            assert abs(h-.05)<.002
step = (x>210)*.6
assert np.allclose(finish(step),step,atol=1e-6)
