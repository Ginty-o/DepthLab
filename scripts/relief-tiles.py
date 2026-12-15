"""Run bounded Studio relief tiles and weld shared lattice samples, never fill gaps."""
import argparse
from pathlib import Path
import subprocess
import numpy as np


def tiles(bounds, pitch, count):
    x0, x1, y0, y1, z0, z1 = bounds
    for lo, hi in [(x0, x1), (y0, y1)]:
        if abs((hi-lo)/pitch-round((hi-lo)/pitch)) > 1e-4 or (hi-lo)/pitch < 4*count:
            raise ValueError("bounds must fit whole cells")
    def intervals(lo, hi):
        edges = np.rint(np.linspace(0, (hi-lo)/pitch, count+1)).astype(int)
        return zip(edges[:-1], edges[1:])
    for a, b in intervals(x0, x1):
        for c, d in intervals(y0, y1):
            # Two halo samples for local smoothing plus triangulation.
            yield (a,b,c,d), [x0+(a-2)*pitch, x0+(b+2.01)*pitch,
                               y0+(c-2)*pitch, y0+(d+2.01)*pitch, z0,z1]


def main():
    p = argparse.ArgumentParser(description=__doc__)
    for key in ('studio','take','poses','output'):
        p.add_argument(key, type=Path)
    p.add_argument('--plane', nargs=6, type=float, required=True)
    p.add_argument('--bounds', nargs=6, type=float, required=True)
    p.add_argument('--pitch', type=float, default=.05)
    p.add_argument('--stride', type=int, default=4)
    p.add_argument('--photo', type=int, required=True)
    p.add_argument('--count', type=int, default=2)
    p.add_argument('--merge-only', action='store_true')
    args = p.parse_args()
    if args.count < 1 or args.pitch <= 0 or args.stride <= 0:
        p.error('positive count, pitch and stride required')
    pieces = []
    for i, (cell, box) in enumerate(tiles(args.bounds,args.pitch,args.count)):
        base = str(args.output)+'-tile'+str(i)
        if not args.merge_only:
            subprocess.run([args.studio,'--relief',args.take,args.poses,base+'.ply',
                            str(args.pitch),'1024',str(args.stride),
                            *[str(round(x,7)) for x in box+args.plane],
                            '--photo',str(args.photo)],check=True)
        pieces.append((cell,Path(base+'.photo.ply')))
    merge(args,pieces)

def basis(plane):
    n = np.array(plane[3:], float)
    n /= np.linalg.norm(n)
    u = np.cross([0,1,0] if abs(n[1]) < .98 else [1,0,0], n)
    u /= np.linalg.norm(u)
    return np.stack([u,np.cross(n,u),n]).T


def read(path):
    with path.open() as f:
        header = []
        for line in f:
            header.append(line)
            if line.startswith('element vertex '):
                n = int(line.split()[-1])
            if line.strip() == 'end_header':
                break
        v = np.loadtxt(f, max_rows=n, ndmin=2)
        faces = np.loadtxt(f, dtype=int, ndmin=2)[:,1:]
    return header,v,faces


def merge(args,pieces):
    data, indices, triangles = [], [], []
    width = round((args.bounds[1]-args.bounds[0])/args.pitch)+1
    for (a,b,c,d), path in pieces:
        header,v,f = read(path)
        local = (v[:,:3]-args.plane[:3]) @ basis(args.plane)
        lattice = (local[:,:2]-np.array(args.bounds)[[0,2]])/args.pitch
        xy = np.rint(lattice).astype(int)
        if np.max(abs(lattice-xy)) > .01:
            raise ValueError("tile off grid")
        x,y = xy[f].min(1).T
        f = f[(x>=a)&(x<b)&(y>=c)&(y<d)]
        used, remap = np.unique(f.ravel(), return_inverse=True)
        triangles.append(remap.reshape(-1,3)+sum(map(len,data)))
        data.append(v[used])
        indices.append(xy[used,0]+width*xy[used,1])
    v = np.concatenate(data)
    _,first,inv = np.unique(np.concatenate(indices),return_index=True,return_inverse=True)
    seam = np.linalg.norm(v[:,:3]-v[first[inv],:3],axis=1)
    if seam.max() > args.pitch:
        raise ValueError("incompatible overlapping heights")
    faces = inv[np.concatenate(triangles)]
    print(len(v)-len(first),'shared samples, max difference',seam.max())
    v = v[first]
    meta = Path(str(pieces[0][1])[:-10]+'.fine.txt').read_text()
    meta = 'Tiled relief, pitch: '+str(args.pitch)+' plane Some('+str(args.plane)+')\n'+meta[meta.rfind('\n',0,meta.index(' views,'))+1:]
    meta = meta.split(' views,')[0]+' views, '+str(len(v))+' vertices, '+str(len(faces))+' triangles\nTexture frame '+str(args.photo)+'\n'
    with Path(str(args.output)+'.photo.ply').open('x') as f:
        for line in header:
            if line.startswith('element vertex '):
                line = f'element vertex {len(v)}\n'
            if line.startswith('element face '):
                line = f'element face {len(faces)}\n'
            f.write(line)
        np.savetxt(f,v,fmt='%.5f %.5f %.5f %d %d %d')
        np.savetxt(f,faces,fmt='3 %d %d %d')
    with Path(str(args.output)+'.fine.txt').open('x') as f:
        f.write(meta)


if __name__ == '__main__':
    main()
