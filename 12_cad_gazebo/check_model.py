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
assert s.find("plugin[@name='gz::sim::systems::DiffDrive']") is None
p=s.find("plugin[@name='gz::sim::systems::TrackedVehicle']")
assert float(p.findtext("tracks_separation"))==.347
assert float(p.findtext("track_height"))==.076
motor_plugins=s.findall("plugin[@name='gz::sim::systems::JointController']")
assert {e.findtext("joint_name") for e in motor_plugins}=={
    "left_rear_wheel_joint","right_rear_wheel_joint"}
track_plugins=s.findall("plugin[@name='gz::sim::systems::TrackController']")
assert len(track_plugins)==2
for side in ("left","right"):
    name=f"{side}_track"
    rear=f"{side}_rear_wheel_joint"
    front=f"{side}_front_wheel_joint"
    assert joints[front].find("mimic").get("joint")==rear
    assert sjoints[front].find("axis/mimic").get("joint")==rear
    assert joints[rear].find("mimic") is None
    assert float(joints[rear].find("origin").get("xyz").split()[0])==-.23
    assert float(joints[front].find("origin").get("xyz").split()[0])==.23
    assert not slinks[f"{side}_front_wheel"].findall("collision")
    assert not slinks[f"{side}_rear_wheel"].findall("collision")
    assert len(slinks[name].findall("collision"))==3
    tc=next(e for e in track_plugins if e.findtext("link")==name)
    cfg=p.find(f"{side}_track")
    assert cfg.findtext("link")==name
    assert cfg.findtext("velocity_topic")==f"/vacuum_sim/{side}_rear_target"
    assert tc.findtext("velocity_topic")==f"/vacuum_sim/{side}_track/cmd_vel"
    assert float(tc.findtext("max_command_age"))==.5
    assert tc.findtext("odometry_topic")==f"/vacuum_sim/{side}_track/odom"
    assert float(slinks[name].findtext("collision/geometry/box/size").split()[2])==.076
assert w.find("plugin[@name='gz::sim::systems::ApplyLinkWrench']") is not None
# Test the closed visual belt path at all transitions, forwards and backwards.
from track_motion import pad_pose, PERIMETER, HALF_LENGTH, PAD_RADIUS, PAD_COUNT
assert PAD_COUNT==44
straight=2*HALF_LENGTH
arc=math.pi*PAD_RADIUS
for d in (0,straight,straight+arc,2*straight+arc,PERIMETER):
    a=pad_pose(d-1e-8); b=pad_pose(d+1e-8)
    assert math.hypot(a[0]-b[0],a[1]-b[1])<1e-6
assert pad_pose(.1)==pad_pose(.1) and math.isclose(pad_pose(-.1)[0],pad_pose(PERIMETER-.1)[0])
assert math.isclose(pad_pose(0)[1], PAD_RADIUS)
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

print("PASS: rear-only motor control, front mimic, native track surfaces, 44 pads per side, vacuum wrench plugin")
