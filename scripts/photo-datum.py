"""Independent color landmark check on projected PCB frames, no scale fitting."""
import sys
from pathlib import Path
import runpy
import cv2
import numpy as np


def register(image):
    ref=np.array([[-19.45,-24.325],[19.45,-24.325],[-19.45,24.325],[19.45,24.325]])
    found=[]
    gray=cv2.cvtColor(image,cv2.COLOR_BGR2GRAY)
    for u,v in ref:
        x,y=np.rint([410+(u+1.5)*10,400+v*10]).astype(int)
        crop=gray[y-60:y+60,x-60:x+60]
        choices=[]
        for threshold in (65,90,115,140):
            for c in cv2.findContours((crop>threshold).astype("uint8"),cv2.RETR_EXTERNAL,cv2.CHAIN_APPROX_NONE)[0]:
                area=cv2.contourArea(c)
                if not 900<area<2100:
                    continue
                (i,j),(a,b),_=cv2.fitEllipse(c)
                if not 33<a<=b<54 or a/b<.78 or 4*np.pi*area/cv2.arcLength(c,True)**2 <.65:
                    continue
                choices.append([i+x-60,j+y-60])
        if not choices:
            return
        found.append((np.median(choices,axis=0)-[410,400])/10)
    found=np.asarray(found)
    center=found.mean(0)
    u,_,vt=np.linalg.svd(ref.T@(found-center))
    r=u@vt
    if np.linalg.det(r)<0:
        return
    return center,r,np.linalg.norm(ref@r+center-found,axis=1),found


if __name__=="__main__":
    root=Path(sys.argv[1])
    read=runpy.run_path(str(Path(__file__).with_name("phase-photo.py")))["read"]
    records=[]
    for file in sorted(root.glob("*.xy")):
        result=register(read(root,int(file.stem))[2])
        if result is None:
            continue
        c,r,e,a=result
        d=np.linalg.norm(a[[1,3,2,3]]-a[[0,2,0,1]],axis=1)
        records.append([*c,np.degrees(np.arctan2(*r[0,::-1])),*e,*d])
        if file.stem=="1482":
            print("1482",np.round(records[-1],4))
    print("views",len(records),"of",len(list(root.glob("*.xy"))))
    print(np.percentile(records,[10,50,90],axis=0).round(4))
