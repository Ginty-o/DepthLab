"""Show matched component top samples in two height maps under a frozen datum."""
import sys
import numpy as np
import cv2


def report(ref, original, filtered, dest):
    ids, z = ref["ids"], ref["z"]
    for k in ("center","r","beta"):
        if not np.array_equal(original[k],filtered[k]):
            raise ValueError("use a common registration")
    g,h = original["g"],filtered["g"]
    if not np.array_equal(np.isfinite(g),np.isfinite(h)):
        raise ValueError("support changed")
    canvas=np.full((780,1120,3),(34,24,14),np.uint8)
    def label(s,x,y,size=.55):
        cv2.putText(canvas,s,(x,y),cv2.FONT_HERSHEY_SIMPLEX,size,(244,240,226),1,cv2.LINE_AA)
    label("PCB  /  Absolute height error against STEP",30,39,.85)
    areas = [(97,"Substrate"),(23,"Shield"),(8,"5 mm package"),(1,"8 leads"),(61,"Long package")]
    colors = np.array([[172,211,42],[63,187,248],[91,82,248]],np.uint8)
    for x,a,title in [(30,g,"Original relief"),(580,h,"Edge-protected relief")]:
        view=np.zeros((*a.shape,3),np.uint8)
        view[:]=(34,24,14)
        view[np.isfinite(a)]=(66,53,40)
        label(title,x,81,.68)
        for k,name in areas:
            top = z[ids==k].max()
            mask = cv2.erode(((ids==k)&(z>top-.08)).astype(np.uint8),np.ones((9,9),np.uint8))>0
            mask &= np.isfinite(a)
            e = abs(a[mask]-(top-z[ids==97].max()))
            view[mask]=colors[np.digitize(e,[.05,.2],right=True)]
            print(title,name,len(e),"median, p95, percent within .05",*np.percentile(e,[50,95]).round(5),round(100*np.mean(e<=.05),3))
        canvas[100:695,x:x+510]=cv2.resize(view,(510,595),interpolation=cv2.INTER_AREA)
    for x,c,s in zip([30,302,577],colors,["Within 0.05 mm","0.05 to 0.20 mm","Above 0.20 mm"]):
        canvas[712:726,x:x+20]=c
        label(s,x+30,725)
    label("Gray areas excluded",850,725)
    label("Same measured sites and rigid alignment. The substrate defines the height reference.",30,759)
    if not cv2.imwrite(dest,canvas):
        raise IOError(dest)


if __name__=="__main__":
    report(*(np.load(p) for p in sys.argv[1:4]),sys.argv[4])
