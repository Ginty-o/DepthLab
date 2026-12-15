"""Offline STEP tessellation. Preserve every assembly placement in millimeters."""
import sys
from pathlib import Path
import numpy as np
from OCP.STEPControl import STEPControl_Reader
from OCP.IFSelect import IFSelect_RetDone
from OCP.BRepMesh import BRepMesh_IncrementalMesh
from OCP.TopExp import TopExp_Explorer
from OCP.TopAbs import TopAbs_FACE, TopAbs_SOLID
from OCP.TopoDS import TopoDS
from OCP.TopLoc import TopLoc_Location
from OCP.BRep import BRep_Tool


def children(shape, kind):
    it = TopExp_Explorer(shape, kind)
    while it.More():
        yield it.Current()
        it.Next()


def load(path):
    reader = STEPControl_Reader()
    if reader.ReadFile(str(path)) != IFSelect_RetDone or not reader.TransferRoots():
        raise ValueError("invalid or empty STEP assembly")
    shape = reader.OneShape()
    mesh = BRepMesh_IncrementalMesh(shape, .01, False, .16, True)
    if not mesh.IsDone():
        raise ValueError("tessellation failed")
    points, ids = [], []
    for i, solid in enumerate(children(shape, TopAbs_SOLID)):
        for raw in children(solid, TopAbs_FACE):
            loc = TopLoc_Location()
            t = BRep_Tool.Triangulation_s(TopoDS.Face(raw), loc)
            if t is None:
                raise ValueError("missing face")
            tr = loc.Transformation()
            a = np.array([t.Node(j+1).Transformed(tr).Coord() for j in range(t.NbNodes())])
            for j in range(t.NbTriangles()):
                points.append(a[np.array(t.Triangle(j+1).Get())-1])
                ids.append(i)
    return np.array(points), np.array(ids)


if __name__ == "__main__":
    tri, ids = load(Path(sys.argv[1]))
    with open(sys.argv[2], "xb") as out:
        np.savez_compressed(out, tri=tri, ids=ids)
    print(len(tri), "triangles", len(np.unique(ids)), "solids")
    for i in np.unique(ids):
        a = tri[ids == i].reshape(-1, 3)
        if np.ptp(a, axis=0).max() > 4:
            print(i, a.min(0).round(3), a.max(0).round(3))
