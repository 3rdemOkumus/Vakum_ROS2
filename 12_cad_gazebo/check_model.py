#!/usr/bin/env python3
"""Offline consistency checks; no ROS, FreeCAD or Gazebo required."""
import math
from pathlib import Path
import struct
import xml.etree.ElementTree as E

root = Path(__file__).resolve().parents[1]
pkg = root/"src/vacuum_cad_description"
u = E.parse(pkg/"urdf/vacuum_cad_v1.urdf").getroot()
s = E.parse(pkg/"model.sdf").getroot().find("model")
w = E.parse(root/"12_cad_gazebo/cad_lab.sdf").getroot().find("world")
assert w.find("include/uri").text == "model://"+pkg.name
assert E.parse(pkg/"model.config").getroot().findtext("sdf")=="model.sdf"
links = {l.attrib["name"]:l for l in u.findall("link")}
slinks = {l.attrib["name"]:l for l in s.findall("link")}
assert set(links)==set(slinks) and len(links)==10
joints={j.attrib["name"]:j for j in u.findall("joint")}
sjoints={j.attrib["name"]:j for j in s.findall("joint")}
assert set(joints)==set(sjoints) and len(joints)==9
children=set()
for name, j in joints.items():
    sj=sjoints[name]
    child=j.find("child").get("link")
    assert j.find("parent").get("link")==sj.findtext("parent")=="base_link"
    assert child==sj.findtext("child") and child not in children
    children.add(child)
    pose=list(map(float,slinks[child].findtext("pose").split()))[:3]
    assert pose==list(map(float,j.find("origin").get("xyz").split()))
    if j.get("type")=="continuous":
        assert j.find("axis").get("xyz")==sj.findtext("axis/xyz")=="0 1 0"
assert children==set(links)-{"base_link"}
wheels=[n for n,j in joints.items() if j.get("type")=="continuous"]
assert len(wheels)==4
p=s.find("plugin[@name='gz::sim::systems::DiffDrive']")
assert {j.text for j in p.findall("left_joint")+p.findall("right_joint")}==set(wheels)
assert float(p.findtext("wheel_separation"))==.347
assert float(p.findtext("wheel_radius"))==.038
for wheel in wheels:
    child=joints[wheel].find("child").get("link")
    assert float(slinks[child].findtext("collision/geometry/cylinder/radius"))==.038
refs=set()
bounds=[]
for name, l in links.items():
    pose=list(map(float,slinks[name].findtext("pose").split()))[:3]
    ui=l.find("inertial")
    mass=float(ui.find("mass").get("value"))
    assert mass>0 and math.isclose(mass,float(slinks[name].findtext("inertial/mass")))
    i=ui.find("inertia").attrib
    a,b,c,x,y,z=[float(i[k]) for k in ("ixx","iyy","izz","ixy","ixz","iyz")]
    assert a>0 and a*b-x*x>0 and a*b*c+2*x*y*z-a*z*z-b*y*y-c*x*x>0
    meshes={m.get("filename").split("/")[-1] for m in l.findall("visual/geometry/mesh")}
    assert meshes=={m.text.split("/")[-1] for m in slinks[name].findall("visual/geometry/mesh/uri")}
    for filename in meshes:
        assert filename not in refs
        refs.add(filename)
        blob=(pkg/"meshes"/filename).read_bytes()
        n=struct.unpack_from("<I",blob,80)[0]
        assert n>0 and len(blob)==84+50*n
        for tri in struct.iter_unpack("<12fH",blob[84:]):
            assert all(math.isfinite(v) for v in tri[:12])
            for k in (3,6,9):
                bounds.append(tuple(tri[k+i]+pose[i] for i in range(3)))
assert refs=={p.name for p in (pkg/"meshes").glob("*.stl")} and len(refs)==25
mins=[min(v[i] for v in bounds) for i in range(3)]
maxs=[max(v[i] for v in bounds) for i in range(3)]
assert -.038 < mins[2] < -.036 and maxs[2]>.13
assert .57 < maxs[0]-mins[0] < .59 and .40 < maxs[1]-mins[1] < .42
print(f"PASS: {len(links)} links, {len(joints)} joints, {len(wheels)} rotating joints, {len(refs)} STL files")
print("Visual size (m):",*[round(b-a,4) for a,b in zip(mins,maxs)])
print("Estimated mass (kg):",round(sum(float(l.find("inertial/mass").get("value")) for l in links.values()),3))
