"""Offline repeatability across disjoint stationary E70 windows. No hardware access."""
from pathlib import Path
from tempfile import TemporaryDirectory
import numpy as np
import subprocess
import sys

exe = Path("target/release/depthlab.exe").resolve()
for key in ("e70a", "e70b", *sys.argv[1:]):
    rows = [line.split(",") for line in Path(f"local/{key}.txt").read_text().splitlines()
            if line.startswith("frame,")]
    windows = []
    with TemporaryDirectory(dir="local") as temp, open(f"local/{key}/ep83.bin", "rb") as f:
        for j in range(4):
            offset = int(rows[3+60*j][1])
            size = int(rows[63+60*j][1]) - offset
            f.seek(offset)
            raw = Path(temp) / f"{j}.bin"
            table = raw.with_suffix(".csv")
            raw.write_bytes(f.read(size))
            subprocess.run([exe, "board", raw, table], check=True, stdout=subprocess.DEVNULL)
            windows.append(np.loadtxt(table, delimiter=",", skiprows=1).reshape(3,40,6))
    data = np.stack(windows)
    np.testing.assert_array_equal(data[:, :, :, :4], np.broadcast_to(data[0, :, :, :4], (4,3,40,4)))
    d = np.linalg.norm(data[:, :, :, 4:] - data[0, :, :, 4:], axis=3)
    print(key, "max displacement from first stationary window", d.max(axis=(0,2)))
    if not np.all(d < 1):
        raise ValueError("unstable observations")
