"""E135. Same support and shading as E131 for every source."""
from pathlib import Path
import runpy
import sys
import cv2
import numpy as np

tools = runpy.run_path(str(Path(__file__).with_name('detail-comparison.py')))
standard, native, hq, optimized, full, hub, out = map(Path,sys.argv[1:])
panels = []
for file,title in [(standard,"Standard finish"),(native,"Native control"),
                   (hq,"HQ 600"),(optimized,"HQ 600 optimized"),(full,"HQ 1199")]:
    p = tools["mesh"](file)+[36,2,1]
    panels.append(tools["panel"](p,"DepthLab / "+title,-.01,.16))
panels.append(tools["panel"](tools["reference"](hub),"EXStar / Other take",.023,-.159))
img = np.vstack([np.hstack(panels[:3]),np.hstack(panels[3:])])
if out.exists() or out.suffix != ".png" or not cv2.imwrite(str(out),img):
    raise ValueError("choose a fresh PNG")
