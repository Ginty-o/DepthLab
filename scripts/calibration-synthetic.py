"""Independent OpenCV observations for E83 Rust CLI. Temporary files only."""
from pathlib import Path
from tempfile import TemporaryDirectory
import subprocess
import json
import numpy as np
import cv2 as cv
import runpy

grid = runpy.run_path(str(Path(__file__).with_name("board-observations.py")))["grid"]
points = np.c_[(np.array([3, 2]) - grid) * 32, np.zeros(40)]
exe = Path("target/release/depthlab-calibration.exe").resolve()
seed = "local/e49/after/FAST"
lenses = [(1300, 1302, 797, 622), (1314, 1315, 711, 631), (1505, 1504, 961, 598)]
dist = np.array([-.14, .11, .00018, -.00022, -.015])
transforms = [([0,0,0], [0.,0.,0.]), ([.001,.174,.002], [-96.,.1,8.3]),
              ([-.002,.13,-.001], [-72.,.06,3.])]
orient = [(0,-5),(-8,-5),(8,-5),(0,3),(0,-13)]
rng = np.random.default_rng(83)


def render(index, path, noise):
    a, b = orient[index//3] if index < 15 else (11, 4)
    rot = cv.Rodrigues(np.radians([a,b, (index%5-2)*1.7]))[0]
    pts = points @ rot.T + [13+(index*7%11-5)*5, (index*3%7-3)*7, [430,375,325][index%3]]
    with path.open("x") as stream:
        print("channel,id,grid_x,grid_y,u,v", file=stream)
        for k, ((r,t),(fx,fy,cx,cy)) in enumerate(zip(transforms,lenses)):
            intr = np.array([[fx,0,cx],[0,fy,cy],[0,0,1.]],float)
            xy = cv.projectPoints(pts,np.array(r,float),np.array(t,float),intr,dist)[0][:,0]
            xy += rng.normal(0,noise,xy.shape)
            for j, ((x,y),(u,v)) in enumerate(zip(grid,xy)):
                print(k,j,x,y,u,v,sep=",",file=stream)


with TemporaryDirectory(dir="local") as tmp:
    files = [Path(tmp)/f"pose-{i}.csv" for i in range(16)]
    for i,f in enumerate(files):
        render(i,f,.1 if i<15 else 0.)
    out = Path(tmp)/"candidate.json"
    subprocess.run([exe,"solve",seed,out,*files[:15]],check=True)
    subprocess.run([exe,"evaluate",out,files[-1]],check=True)
    rig = json.loads(out.read_text())["rig"]
    delta = np.array(rig["lenses"])[:,:4]-lenses
    print("Max absolute intrinsic errors",np.max(abs(delta),axis=0))
    err = np.linalg.norm(rig["extrinsics"][0][3:])-np.linalg.norm(transforms[1][1])
    print("Baseline error",err)
    if abs(err)>.2 or np.max(abs(delta))>8:
        raise ValueError("Independent calibration outside tolerance")
    assert subprocess.run([exe,"solve",seed,out,*files[:15]],capture_output=True).returncode != 0
    assert subprocess.run([exe,"solve",seed,Path(tmp)/"bad.json",*([files[0]]*15)],capture_output=True).returncode != 0
