import numpy as np
import sys

def inspect(path):
    with open(path, encoding="ascii") as f:
        for line in f:
            if line.startswith("element vertex "):
                n = int(line.split()[-1])
            if line.strip() == "end_header":
                break
        x,y,z = np.loadtxt(f, max_rows=n, usecols=(0,1,2)).T
    # Axis and radius from independent single pair 60 of the E103 fixture.
    dx = x - (26.48 + .027*(y+28))
    dz = 249.63 + .003*(y+28) - z
    a = np.degrees(np.arctan2(dx, dz))
    d = np.abs(np.hypot(dx,dz) - 32.80)
    def bins(lo,hi):
        keep = (d<3) & (y>=lo) & (y<hi) & (a>=-60) & (a<60)
        grid = np.histogram2d(a[keep], y[keep], bins=[30,(hi-lo)//2], range=[[-60,60],[lo,hi]])[0]
        return int((grid>0).sum()),grid.size
    print(path, "body",bins(-46,38),"upper",bins(-10,38),"lower",bins(-46,-10))

if __name__ == "__main__":
    for name in sys.argv[1:]:
        inspect(name)
