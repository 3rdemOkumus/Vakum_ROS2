"""STEP montajını parça adlarıyla ve dünya konumlarıyla okur, mesh'e çevirir."""
from pathlib import Path
import numpy as np
import trimesh
import cadquery as cq
from OCP.STEPCAFControl import STEPCAFControl_Reader
from OCP.TDocStd import TDocStd_Document
from OCP.XCAFDoc import XCAFDoc_DocumentTool
from OCP.TCollection import TCollection_ExtendedString
from OCP.TDF import TDF_LabelSequence, TDF_Label
from OCP.TDataStd import TDataStd_Name
from OCP.XCAFApp import XCAFApp_Application
from OCP.IFSelect import IFSelect_RetDone


def _name(label):
    attr = TDataStd_Name()
    return attr.Get().ToExtString() if label.FindAttribute(TDataStd_Name.GetID_s(), attr) else "?"


def read_parts(path):
    """{parça adı: cadquery Shape (dünya koordinatında, mm)}"""
    app = XCAFApp_Application.GetApplication_s()
    doc = TDocStd_Document(TCollection_ExtendedString("XmlOcaf"))
    app.NewDocument(TCollection_ExtendedString("MDTV-XCAF"), doc)
    reader = STEPCAFControl_Reader()
    reader.SetNameMode(True)
    if reader.ReadFile(str(path)) != IFSelect_RetDone:
        raise RuntimeError(f"STEP okunamadı: {path}")
    reader.Transfer(doc)
    tool = XCAFDoc_DocumentTool.ShapeTool_s(doc.Main())
    roots = TDF_LabelSequence()
    tool.GetFreeShapes(roots)
    parts = {}

    def walk(label):
        comps = TDF_LabelSequence()
        if tool.GetComponents_s(label, comps) and comps.Length():
            for i in range(1, comps.Length() + 1):
                comp = comps.Value(i)
                ref = TDF_Label()
                if tool.GetReferredShape_s(comp, ref) and tool.IsAssembly_s(ref):
                    walk(ref)
                else:
                    parts[_name(ref)] = cq.Shape.cast(tool.GetShape_s(comp))
    for i in range(1, roots.Length() + 1):
        walk(roots.Value(i))
    return parts


def to_mesh(shape, tol=0.15, ang=0.3):
    """Shape -> trimesh (mm). Çok katılı parçalar tek mesh'te birleşir."""
    meshes = []
    for solid in shape.Solids() or [shape]:
        verts, tris = solid.tessellate(tol, ang)
        if not tris:
            continue
        meshes.append(trimesh.Trimesh(np.array([[v.x, v.y, v.z] for v in verts]), np.array(tris), process=True))
    return trimesh.util.concatenate(meshes)
