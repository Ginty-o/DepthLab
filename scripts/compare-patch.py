"""E134 fixed comparison. See docs/d23.md for crop, scope and rendering."""
from pathlib import Path
import runpy
import sys
import cv2
import numpy as np

tools = runpy.run_path(str(Path(__file__).with_name("detail-comparison.py")))
standard, base, dense, hub, out = map(Path, sys.argv[1:])
panels = []
for path,title in [(standard,"Standard finish"),(base,"100 views"),(dense,"240 views")]:
    # Undo the E130 center and use the E133 crop.
    xyz = tools["mesh"](path)+[56,-23,312]-[20,-25,311]
    panels.append(tools["panel"](xyz,"DepthLab  /  "+title,-.01,.16))
panels.append(tools["panel"](tools["reference"](hub),"EXStar  /  Separate scan",.023,-.159))
image = np.vstack([np.hstack(panels[:2]),np.hstack(panels[2:])])
if out.exists() or out.suffix != ".png" or not cv2.imwrite(str(out),image):
    raise ValueError("choose a fresh PNG")
