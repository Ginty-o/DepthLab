"""Side-by-side nominal height maps. Both panels use the same scale."""
import sys
import cv2
import numpy as np


def map_height(a):
    t = np.clip((np.nan_to_num(a,neginf=0)+.25)*32+16,0,255).astype('uint8')
    im = cv2.applyColorMap(t,cv2.COLORMAP_TURBO)
    im[~np.isfinite(a)] = (32,22,14)
    return im


def label(text,x,y,scale=.65,color=(228,237,246)):
    cv2.putText(canvas,text,(x,y),cv2.FONT_HERSHEY_SIMPLEX,scale,color,1,cv2.LINE_AA)


if __name__ == '__main__':
    ref = np.load(sys.argv[1])
    cad = ref['z']-ref['z'][ref['ids']==97].max()
    scan = np.load(sys.argv[2])['g']
    canvas = np.full((818,1152,3),(32,22,14),np.uint8)
    for x,a,title in [(26,cad,'01   STEP assembly'),(596,scan,'02   Measured IR relief')]:
        canvas[66:684,x:x+530] = cv2.resize(map_height(a),(530,618),interpolation=cv2.INTER_AREA)
        label(title,x+26,51,.82)
    canvas[63:680,575:577] = (77,59,40)
    canvas[712:727,100:1052] = map_height(np.linspace(0,7,952)[None,:])
    for i in range(8):
        label(str(i),94+136*i,751,.52)
    label('Height above board (mm)   /   Dark gaps are unsupported. Orange-red is higher.',95,791,.61)
    cv2.imwrite(sys.argv[3],canvas)
