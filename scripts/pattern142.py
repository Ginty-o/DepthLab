"""E142. Test persistence of high-frequency light changes on stationary E130 takes."""

import subprocess
from pathlib import Path

import cv2
import numpy as np


def crops(path):
    # Validate original records with Rust, then stream only the images required.
    subprocess.run(
        ["target/release/depthlab.exe", "sensor-replay", path],
        check=True,
        stdout=subprocess.DEVNULL,
    )
    sizes = {(0, 0, 1941441): 1941504, (0, 16, 1941440): 1941505, (7, 0, 1): 3456065}
    out = {0: [], 16: []}
    buf = bytearray()
    with path.open("rb") as stream:
        if stream.read(8) != b"DLFR0002":
            raise ValueError("expected USB session")
        while h := stream.read(22):
            size = int.from_bytes(h[18:], "little")
            if h[1] != 1:
                stream.seek(size + 8, 1)
                continue
            buf.extend(stream.read(size))
            stream.seek(8, 1)
            while len(buf) >= 64:
                if buf[:2] != b"=@" or buf[56:64] != b"\xfe\x01" * 4:
                    raise ValueError("corrupt packet")
                kind, eye = buf[2:4]
                n = sizes[kind, eye, int.from_bytes(buf[8:12], "big")]
                if n + 64 > len(buf):
                    break
                if kind == 0:
                    fid = int.from_bytes(buf[4:8], "big")
                    image = np.frombuffer(buf, np.uint8, 1536 * 1263, 1536).reshape(
                        1263, 1536
                    )
                    out[eye].append((fid, image[406:854, 512:1024].copy()))
                    del image
                del buf[:n]
                if min(len(v) for v in out.values()) >= 160:
                    a, b = [[x for x, _ in v[:160]] for v in out.values()]
                    if a != b or not np.all(np.diff(a) == 1):
                        raise ValueError("unmatched stereo")
                    return [np.stack([p for _, p in v[:160]]) for v in out.values()]
    raise ValueError("incomplete session")


def residual(frames):
    mean = np.mean(frames, axis=0, dtype="f")
    return mean - cv2.blur(mean, (9, 9))


def analyze(x):
    # Exclude dim, clipped and strongly textured ambient patches. Partition into
    # 32x32 cells to keep a handful of strong edges from dominating the score.
    pre = residual(x[:8])
    light = residual(x[40:48])

    def tiles(a):
        return a.reshape(14, 32, 16, 32).transpose(0, 2, 1, 3).reshape(-1, 32, 32)

    sel = (
        (tiles(pre).std((1, 2)) < 1)
        & (tiles(light).std((1, 2)) > 3)
        & (tiles(x[40]).max((1, 2)) < 248)
    )

    def corr(a, b):
        def normalize(h):
            v = tiles(h)[sel].reshape(sel.sum(), 1024)
            v = v - v.mean(1, keepdims=True)
            return v / np.maximum(0.0001, np.linalg.norm(v, axis=1, keepdims=True))

        return np.median((normalize(a) * normalize(b)).sum(1))

    if not sel.any():
        raise ValueError("no eligible patches")
    a, b = residual(x[8:16]), residual(x[20:28])
    stats = [corr(a, b)]
    for n in (1, 4, 8):
        # Separate dark averages for each window, and a shifted negative control.
        u = residual(x[60 : 60 + n]) - a
        v = residual(x[148 : 148 + n]) - b
        stats.extend([corr(u, v), corr(u, np.roll(v, 11, axis=1))])
    print(sel.sum(), "tiles", np.round(stats, 4))


def main():
    cv2.setNumThreads(1)
    print("Median correlations. Pre, then same and 11 px shifted for 1,4,8 frame means")
    for name, take in zip(
        ["A1", "A2"], ["1797380231334", "1797380486346"], strict=True
    ):
        for s, x in enumerate(crops(Path("local/preview-" + take + ".dlfr"))):
            print(name, s, end=" ")
            analyze(x)


if __name__ == "__main__":
    main()
