"""Package two --relief --photo exports for local interactive comparison."""
import argparse
import base64
import json
from pathlib import Path
import re
import numpy as np


def encode(array):
    return base64.b64encode(array.tobytes()).decode('ascii')


def load(path):
    if not path.name.endswith('.photo.ply'):
        raise ValueError('provide a DepthLab .photo.ply')
    meta = path.with_name(path.name[:-10]+'.fine.txt').read_text()
    count = int(re.search(r'^([0-9]+)/[0-9]+ views', meta, re.M)[1])
    pitch = float(re.search(r'pitch: ([0-9.]+)', meta)[1])
    frame = int(re.search(r'Texture frame ([0-9]+)', meta)[1])
    plane = re.search(r'plane Some\(\[([^\]]+)\]', meta)
    with path.open() as f:
        if f.readline().strip() != 'ply' or not f.readline().startswith('format ascii'):
            raise ValueError('expected DepthLab ASCII PLY')
        n = 0
        for line in f:
            if line.startswith('element vertex '):
                n = int(line.split()[-1])
            if line.strip() == 'end_header':
                break
        if not n:
            raise ValueError('empty mesh')
        v = np.loadtxt(f, max_rows=n, ndmin=2)
        faces = np.loadtxt(f, dtype='<u4', ndmin=2)
    if faces.shape[1] != 4 or not np.all(faces[:, 0] == 3) or faces[:, 1:].max() >= n:
        raise ValueError('bad triangles')
    xyz = v[:, :3].copy()
    if plane:
        values = np.fromstring(plane[1], sep=',')
        normal = values[3:]
        normal /= np.linalg.norm(normal)
        up = [0, 1, 0] if abs(normal[1]) < .98 else [1, 0, 0]
        u = np.cross(up, normal)
        u /= np.linalg.norm(u)
        xyz = (xyz-values[:3]) @ np.stack([u, np.cross(normal, u), normal]).T
    else:
        xyz[:, 2] -= np.median(xyz[:, 2])
    xyz[:, :2] -= (xyz[:, :2].min(0)+xyz[:, :2].max(0))/2
    xyz *= [-1, 1, -1]
    vertices = np.zeros((n, 16), np.uint8)
    vertices[:, :12] = np.ascontiguousarray(xyz, dtype='<f4').view(np.uint8)
    vertices[:, 12:15] = v[:, 3:6]
    return dict(v=encode(vertices), f=encode(faces[:, 1:]), k=len(faces)*3,
                span=float(np.abs(xyz).max()*1.08), n=n, views=count, pitch=pitch, frame=frame)


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('files', type=Path, nargs=2)
    parser.add_argument('output', type=Path)
    args = parser.parse_args()
    template = Path(__file__).with_suffix('.html').read_text(encoding='utf8')
    payload = json.dumps([load(f) for f in args.files], allow_nan=False)
    with args.output.open('x', encoding='utf8') as dst:
        dst.write(template.replace('PAYLOAD', payload))
