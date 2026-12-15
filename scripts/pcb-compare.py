"""Rigid, no-scale, top-down comparison of the StepperPCB STEP raster and a relief."""
import sys
from pathlib import Path
import numpy as np
import cv2
import runpy
basis = runpy.run_path(str(Path(__file__).with_name("relief-tiles.py")))["basis"]

def holes(image,s=10):
 y,x=np.mgrid[-3:3.001:1/s,-3:3.001:1/s]
 template=(np.hypot(x,y)<2.15).astype(np.float32)
 out=[]
 for x,y in [( -19.45,-24.325),(19.45,-24.325),(-19.45,24.325),(19.45,24.325)]:
  i,j=np.rint([image.shape[1]/2+x*s,image.shape[0]/2+y*s]).astype(int)
  l=round(7*s)
  m=cv2.matchTemplate(image[j-l:j+l,i-l:i+l].astype(np.float32),template,cv2.TM_CCOEFF_NORMED)
  _,q,_,(u,v)=cv2.minMaxLoc(m)
  out.append([(i-l+u+3*s-image.shape[1]/2)/s,(j-l+v+3*s-image.shape[0]/2)/s,q])
 return np.array(out)


def compare(file, reference, plane, dest, fixed=None):
    with open(file) as f:
        for line in f:
            if line.startswith('element vertex'):
                n = int(line.split()[-1])
            if line.strip()=='end_header':
                break
        pts = np.loadtxt(f,max_rows=n,usecols=(0,1,2))
    x,y,z = (-(pts-plane[:3])@basis(plane)).T
    image = np.zeros((1800,1800),np.uint8)
    image[np.rint(y*20+900).astype(int),np.rint(x*20+900).astype(int)] = 255
    # Dilate only for finding approximate void centers in a sparse grid.
    if n < 600000:
        image = cv2.dilate(image,np.ones((3,3),np.uint8))
    det = holes(255-image,20)
    print('void observations',det.round(3))
    ref = np.array([[-19.45,-24.325],[19.45,-24.325],[-19.45,24.325],[19.45,24.325]])
    center = det[:,:2].mean(0)
    u,_,vt = np.linalg.svd(ref.T@(det[:,:2]-center))
    r = u@vt
    if np.linalg.det(r)<0 or det[:,2].min()<.2:
        raise ValueError("unreliable mounting hole alignment")
    print("center",center,"rotation deg",np.degrees(np.arctan2(r[0,1],r[0,0])),
          "anchor residuals",np.linalg.norm(ref@r+center-det[:,:2],axis=1).round(3))
    if fixed is not None:
        fit = np.load(fixed)
        center, r = fit["center"], fit["r"]
        print("using frozen XY and vertical datum",fixed)
    local = (np.column_stack([x,y])-center)@r.T
    i,j = np.rint(local*20+[600,700]).astype(int).T
    inside = (i>=0)&(i<1201)&(j>=0)&(j<1401)
    i,j,z,local = i[inside],j[inside],z[inside],local[inside]
    cad = np.load(reference)
    ids = cad['ids']
    zones = ids[j,i]
    # Robust local PCB datum on substrate only. Never align to component heights.
    mask = (zones==97)&(abs(z)<.6)
    design = np.column_stack([local,np.ones(len(z))])
    for _ in range(4):
        beta = np.linalg.lstsq(design[mask],z[mask],rcond=None)[0]
        diff = z-design@beta
        mask = (zones==97)&(abs(diff)<.25)
    if fixed is not None:
        beta=fit["beta"]
        diff=z-design@beta
    print('datum',beta)
    g = np.full(ids.shape,np.nan)
    g[j,i] = diff
    for k in [97,23,8,1,61,72,44,75,19]:
        target = ids==k
        top = np.max(cad['z'][target])
        topmask = target&(cad['z']>top-.08)
        patch = cv2.erode(topmask.astype('uint8'),np.ones((9,9),np.uint8))>0
        d = g[patch]
        d = d[np.isfinite(d)]
        if len(d):
            expected = top-np.max(cad['z'][ids==97])
            error = abs(d-expected)
            print(k,round(expected,3),len(d),patch.sum(),np.percentile(d,[10,50,90]).round(3),
                  'absolute error median and p95',np.percentile(error,[50,95]).round(3),
                  'within .05',round(np.mean(error<=.05),4))
    np.savez_compressed(dest,g=g,center=center,r=r,beta=beta)


if __name__=='__main__':
    compare(sys.argv[1],sys.argv[2],np.array(sys.argv[4:10],float),sys.argv[3],*sys.argv[10:])
