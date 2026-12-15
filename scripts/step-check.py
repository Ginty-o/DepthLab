"""Common-site step diagnostic on existing CAD evaluation rasters. No geometry editing."""
import sys
import numpy as np
import cv2


def check(reference,files):
    cad = np.load(reference)
    maps = [np.load(f)["g"] for f in files]
    valid = np.logical_and.reduce([np.isfinite(a) for a in maps])
    def patch(i):
        area = cad["ids"]==i
        z = cad["z"][area].max()
        mask = cv2.erode((area & (cad["z"]>z-.08)).astype("uint8"),np.ones((9,9),np.uint8))>0
        return z,mask & valid
    floor,base = patch(97)
    top,shield = patch(23)
    print("common substrate / top count",base.sum(),shield.sum(),"nominal",top-floor)
    if min(base.sum(),shield.sum())<100:
        raise ValueError("insufficient common support")
    for name,g in zip(files,maps):
        # Remove only the rigid tilt and offset of a robust reference plane, never the step.
        def design(mask):
            y,x=np.where(mask)
            return np.stack([x,y,np.ones(len(x))],axis=1)
        a=design(base)
        inliers=np.ones(len(a),bool)
        for _ in range(5):
            b=np.linalg.lstsq(a[inliers],g[base][inliers],rcond=None)[0]
            inliers=abs(g[base]-a@b)<.25
            if inliers.sum()<.5*len(a):
                raise ValueError("no stable datum")
        d=g[shield]-design(shield)@b
        print(name,"height / signed error / absolute p50,p95 / fraction within 0.05",
              round(np.median(d),5),round(np.median(d)-(top-floor),5),
              np.percentile(abs(d-(top-floor)),[50,95]).round(5),round(np.mean(abs(d-(top-floor))<=.05),4))


if __name__=='__main__':
    check(sys.argv[1],sys.argv[2:])
