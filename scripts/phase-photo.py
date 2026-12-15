"""Offline color-only phase sampling and registration from --photo-stack."""
from pathlib import Path
import sys
import cv2
import numpy as np


def gray(im):
    return cv2.cvtColor(im,cv2.COLOR_BGR2GRAY)


def read(root,f):
    xy = np.fromfile(root/f"{f}.xy","<f4").reshape(800,820,2)
    raw = np.fromfile(root/f"{f}.nv12",np.uint8).reshape(1800,1920)
    im = cv2.cvtColor(raw,cv2.COLOR_YUV2BGR_NV12)
    return im,xy,cv2.remap(im,xy,None,cv2.INTER_CUBIC)


def flow(a,b):
    return cv2.calcOpticalFlowFarneback(a,b,None,.5,5,25,5,7,1.5,0)


def remap(a,xy):
    return cv2.remap(a,xy,None,cv2.INTER_LINEAR,borderMode=cv2.BORDER_REPLICATE)


def phase_sample(raw,uv):
    # Weight actual sensor samples by their distance to the requested subpixel phase.
    i,j = np.rint(uv).astype(int).transpose(2,0,1)
    valid = (i>=0)&(i<raw.shape[1])&(j>=0)&(j<raw.shape[0])
    d2 = ((uv-np.rint(uv))**2).sum(2)
    return raw[j.clip(0,len(raw)-1),i.clip(0,raw.shape[1]-1)].astype('f'),valid*np.exp(-d2/.14)


def register(ref,source,grid):
    a,b = gray(ref),gray(source)
    sift = cv2.SIFT_create(nfeatures=1200)
    k,d = sift.detectAndCompute(a,None)
    l,e = sift.detectAndCompute(b,None)
    if d is None or e is None or len(e)<2:
        return grid,np.zeros_like(a,bool)
    good = [p for p,q in cv2.BFMatcher().knnMatch(d,e,k=2) if p.distance<.75*q.distance]
    if len(good)<10:
        return grid,np.zeros_like(a,bool)
    src = np.float32([k[p.queryIdx].pt for p in good])
    dst = np.float32([l[p.trainIdx].pt for p in good])
    mat,mask = cv2.estimateAffinePartial2D(src,dst,ransacReprojThreshold=2.)
    if mat is None or mask.sum()<10 or not .92<np.linalg.det(mat[:,:2])<1.08:
        return grid,np.zeros_like(a,bool)
    aligned = remap(b,cv2.transform(grid,mat))
    warped = grid+flow(a,aligned)
    reverse = remap(flow(aligned,a),warped)
    closure = np.linalg.norm(warped+reverse-grid,axis=2)
    xy = cv2.transform(warped,mat)
    err = cv2.absdiff(a,remap(b,xy))
    return xy,(closure<.85)&(err<35)&(np.linalg.norm(xy-grid,axis=2)<42)


def stack(root,frames,out):
    _,_,ref = read(root,frames[0])
    grid = np.indices(ref.shape[:2],dtype='f')[::-1].transpose(1,2,0).copy()
    sums = ref.astype('f')*.40
    weights = np.full(ref.shape[:2],.40,'f')
    votes = np.zeros_like(weights)
    for f in frames:
        raw,uv,im = read(root,f)
        if f==frames[0]:
            xy,ok = grid,np.ones_like(weights,bool)
        else:
            xy,ok = register(ref,im,grid)
        roi = np.s_[125:675,190:650]
        # Report ungated disagreement as well as coverage after vetoes.
        before = cv2.absdiff(gray(ref),gray(im))[roi]
        after = cv2.absdiff(gray(ref),remap(gray(im),xy))[roi]
        print(f,round(before.mean(),2),round(after.mean(),2),round(ok[roi].mean(),3))
        sample,w = phase_sample(raw,remap(uv,xy))
        w *= ok
        w *= np.exp(-np.mean(abs(ref.astype('f')-sample),axis=2)/55)
        weights += w
        votes += w>.15
        sums += w[:,:,None]*sample
    result = np.clip(sums/weights[:,:,None],0,255).astype(np.uint8)
    print('>=3 useful observations',round((votes[roi]>=3).mean(),3))
    cv2.imwrite(str(out)+'.png',result)
    cv2.imwrite(str(out)+'-before.png',ref)
    np.save(str(out)+'-votes.npy',votes)


if __name__=='__main__':
    stack(Path(sys.argv[1]),list(dict.fromkeys(map(int,sys.argv[3:]))),sys.argv[2])
