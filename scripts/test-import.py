"""Synthetic recording audit. Only writes into a new temporary directory."""
import tempfile, subprocess, struct
from pathlib import Path
exe=Path("target/release/depthlab.exe").resolve()
with tempfile.TemporaryDirectory() as d:
    folder=Path(d)
    (folder/"frame0").mkdir()
    def run(ok,*args):
        result=subprocess.run([exe,*args],capture_output=True,text=True)
        assert (result.returncode==0)==ok,(result.stdout,result.stderr)
        return result.stdout
    meta=folder/"scan.proj"
    data=folder/"frame0/DepthImg_0.dat"
    def mode(name):
        meta.write_text(f"<Project><Count>2</Count><ScanMode>{name}</ScanMode><Path>frame0</Path></Project>")
    mode("far")
    data.write_bytes(bytes(640*512*4)+struct.pack("<f",100.)*(640*512))
    print(run(True,"audit",folder))
    png=folder/"one.png"
    run(True,"frame",folder,"1",png)
    assert png.read_bytes()[:8]==b"\x89PNG\r\n\x1a\n"
    run(False,"frame",folder,"2",folder/"bad.png")
    mode("near")
    run(False,"audit",folder)
    mode("far")
    data.write_bytes(data.read_bytes()[:-1])
    run(False,"audit",folder)
    print("import, export, bounds, mode, truncation passed")
