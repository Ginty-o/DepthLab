"""Angular consistency diagnostic for verified unwrapped USB recordings.
Gyro data assists the solver so this cannot establish independent accuracy.
"""
from pathlib import Path
import argparse
import runpy
import numpy as np

lib = runpy.run_path(str(Path(__file__).with_name("regress-tracking.py")))


def audit(take, path):
    rows = lib["read"](path)
    motion, steps = [], []
    for a, b in zip(rows, rows[1:]):
        if not (a['tx'] and b['tx']) or (int(b['id'])-int(a['id'])) % 2**32 != 1:
            continue
        r, t = lib['pose'](a)
        q, u = lib['pose'](b)
        m = r.T @ q
        skew = (m-m.T)*.5
        w = skew[[2, 0, 1], [1, 2, 0]]
        angle = np.arccos(np.clip((np.trace(m)-1)/2, -1, 1))
        if angle > 1.e-5:
            w *= angle/np.sin(angle)
        motion.append((int(a['tick']),int(b['tick']),w))
        steps.append((int(b['id']), np.linalg.norm((q-r)@[60,40,320]+u-t),
                      np.linalg.norm(u-t), np.degrees(angle)))
    if not motion:
        raise ValueError("no adjacent poses")
    error = lib['gyro'](take, motion, 'adjacent pose rotations')
    norms = np.linalg.norm(error, axis=1)
    data = np.column_stack((steps,norms))
    print('frame, scene step mm, eye step mm, rotation deg, gyro disagreement deg')
    for title, k in [('largest scene step',1),('largest gyro residual',4)]:
        print(title, data[data[:,k].argmax()].round(4))
    print('gyro disagreement > 0.5 deg', int((norms > .5).sum()))


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('take', type=Path)
    parser.add_argument('trace', type=Path)
    args = parser.parse_args()
    audit(args.take, args.trace)
