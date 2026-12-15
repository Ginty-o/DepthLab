"""Reproject a registered plane photograph onto the original relief using the reference eye."""
import sys
import re
from pathlib import Path
import runpy
import cv2
import numpy as np


def texture(src, dest, image, frame, eye):
    tiles = runpy.run_path(str(Path(__file__).with_name('relief-tiles.py')))
    meta = Path(src+'.fine.txt').read_text()
    plane = np.fromstring(re.search(r'plane Some\(\[([^\]]+)\]',meta)[1],sep=',')
    header,v,f = tiles['read'](Path(src+'.photo.ply'))
    xyz = (v[:,:3]-plane[:3])@tiles['basis'](plane)
    z = xyz[:,2]-eye[2]
    xy = eye[:2]-(xyz[:,:2]-eye[:2])*eye[2]/z[:,None]
    uv = (np.array([410,400])-xy*10).astype('f')
    x,y = np.rint(uv).astype(int).T
    if np.any((x<0)|(x>=820)|(y<0)|(y>=800)|(z<=0)):
        raise ValueError('crop outside plane photo')
    front = np.full(image.shape[:2],np.inf)
    np.minimum.at(front,(y,x),z)
    good = z<=front[y,x]+.55
    v[:,3:] = 128
    for start in range(0,len(v),16000):
        s = slice(start,start+16000)
        rgb = cv2.remap(image,uv[s,None,:],None,cv2.INTER_LINEAR)[:,0,::-1]
        v[s,3:] = np.where(good[s,None],rgb,128)
    with open(dest+'.photo.ply','x') as out:
        out.writelines(header)
        np.savetxt(out,v,fmt='%.5f %.5f %.5f %d %d %d')
        np.savetxt(out,f,fmt='3 %d %d %d')
    with open(dest+'.fine.txt','x') as out:
        out.write(re.sub(r'Texture frame \d+',f'Texture frame {frame} with registered samples',meta))
    print(good.sum(),'visible vertices')


if __name__=='__main__':
    texture(sys.argv[1],sys.argv[2],cv2.imread(sys.argv[3]),int(sys.argv[4]),np.array(sys.argv[5:],float))
