"""Optical silhouette edge diagnostic in a common nominal substrate plane."""
import cv2
import numpy as np
from rescore29 import inputs
from sweep25 import sample


def lines(img):
    results=[]
    for a in (img,img.T):
        grad=cv2.Sobel(cv2.GaussianBlur(a,(0,0),1.6),cv2.CV_32F,1,0)
        rows=np.arange(160,700)
        fits=[]
        for lo,hi in [(30,120),(740,830)]:
            g=abs(grad[rows,lo:hi])
            j=np.argmax(g,axis=1)+lo
            left,peak,right=[abs(grad[rows,j+k]) for k in [-1,0,1]]
            x=j+np.clip(.5*(right-left)/np.maximum(.001,2*peak-left-right),-.5,.5)
            pts=np.c_[rows-430,x].astype('f')
            dx,dy,_,_=cv2.fitLine(pts,cv2.DIST_WELSCH,0,.001,.001).ravel()
            slope=dy/dx
            offset=np.median(x-slope*(rows-430))
            good=abs(x-slope*(rows-430)-offset)<3
            fits.append((offset,slope,good.mean()))
        l,r=fits
        results.append(((r[0]-l[0])*.1/np.hypot(1,(l[1]+r[1])/2),min(l[2],r[2]),abs(l[1]-r[1])))
    return np.array(results)


if __name__=='__main__':
    b,d=inputs()
    y,x=np.mgrid[-43:43:.1,-43:43:.1].astype('f')
    frames=np.stack([sample(f,b,x,y,x*0) for f in d])
    for name,subset in [('joint',frames),('Shift',frames[[f['tag']=='a' for f in d]]),('Arc',frames[[f['tag']=='b' for f in d]]),
                        ('left',frames[:,:1]),('right',frames[:,1:])]:
        img=np.log1p(np.median(subset,axis=(0,1)).astype('f'))
        print(name,lines(img).round(4))
