#!/usr/bin/env python3
"""Generate the CAD-derived URDF, SDF and meshes with FreeCAD Python.
Run in an environment where FreeCAD, Part and MeshPart can be imported.
"""
from pathlib import Path
import os
import math
import struct
import xml.etree.ElementTree as ET
import sys

sys.path.extend(p for p in ("/usr/lib/freecad/lib", "/usr/lib/freecad-python3/lib") if Path(p).is_dir())
import FreeCAD as App
import Part
import MeshPart

ROOT = Path(__file__).resolve().parents[1]
STEP = ROOT / "ROS2_Montaj_Deney/Montaj_V1.step.stp"
PACKAGE = ROOT / "src/vacuum_cad_description"
MESH = PACKAGE / "meshes"
MESH.mkdir(parents=True, exist_ok=True)
solids = Part.read(str(STEP)).Solids
assert len(solids) == 91, "CAD revision changed: re-inspect solid mapping."

# CAD in mm. +X in ROS faces the camera (towards CAD -X).
# +Y left, +Z up. Base origin at four pulley-axis height.
def xyz(point):
    return ((280 - point[0]) / 1000, (-146 - point[1]) / 1000, (point[2] + 34) / 1000)

def subtract(a, b):
    return tuple(x-y for x, y in zip(a, b))

def fmt(values):
    return " ".join(f"{v:.9g}" for v in values)

def elem(parent, tag, text=None, **attrs):
    child = ET.SubElement(parent, tag, attrs)
    if text is not None:
        child.text = str(text)
    return child

def save(root, path):
    ET.indent(root, space="  ")
    ET.ElementTree(root).write(path, encoding="utf-8", xml_declaration=True)

# Solid index groups: geometry from the actual STEP, not generic replacements.
# Density in kg/m^3 is an assumption, not a material specification from STEP.
AL, PETG, STEEL, RUBBER, MOTOR = 2700, 1270, 7850, 1100, 3800
gray = (0.64, 0.69, 0.74, 1)
dark = (0.17, 0.20, 0.23, 1)
green = (0.17, 0.44, 0.36, 1)
black = (0.09, 0.10, 0.11, 1)
blue = (0.18, 0.32, 0.5, 1)
metal = (0.48, 0.50, 0.53, 1)
# Each entry: (name, CAD solid indices, density, RGBA).
def group(name, ids, density, color):
    return (name, list(ids), density, color)

links = {}
def add_link(name, origin, groups, collisions=(), wheel=False):
    links[name] = dict(origin=origin, groups=groups, collisions=collisions, wheel=wheel)

add_link("base_link", (0,0,0), [
    group("chassis", [10], AL, gray),
    group("upper_shell", [70], PETG, blue),
    group("bearings", range(6,10), STEEL, metal),
    group("motors", [13,14], MOTOR, metal),
    group("hardware", list(range(28,36))+[i for i in range(38,87) if i != 70], STEEL, metal),
], [("box", (0,0,0.008), (.54,.284,.012)), ("box", (-.0,0,.055), (.52,.284,.05))])

# Two vacuum chambers with their own fixed frames.
for name,x,idx,adapter,fan in [
    ("vacuum_front", .125,20,36,89), ("vacuum_rear", -.125,24,37,87)
]:
    add_link(name, (x,0,.034), [
        group("cover", [idx], PETG, green),
        group("wall", [idx+1,idx+2], PETG, green),
        group("seal", [idx+3], RUBBER, black),
        group("adapter", [adapter], PETG, gray),
        group("fan", [fan,fan+1], PETG, dark),
    ], [("box", (0,0,-.0335), (.22,.22,.067)),
        ("box", (0,0,.065), (.07,.07,.06))])

add_link("camera_link", (.2727,0,.0705), [
    group("tower", [15], PETG, gray),
    group("fasteners", range(16,20), STEEL, metal),
], [("box", (0,0,0), (.076,.04,.101))])

# TrackController applies belt surface velocity to these capsule-shaped collision links.
# The original CAD belt mesh remains; the separately animated pads are visual only.
TRACK_RADIUS = .038
TRACK_COLLISIONS = [
    ("box", (0,0,0), (.46,.055,2*TRACK_RADIUS)),
    ("cylinder", (.23,0,0), (TRACK_RADIUS,.055)),
    ("cylinder", (-.23,0,0), (TRACK_RADIUS,.055)),
]
add_link("left_track", (0,.1735,0), [group("belt", [5], RUBBER, black)], TRACK_COLLISIONS)
add_link("right_track", (0,-.1735,0), [group("belt", [4], RUBBER, black)], TRACK_COLLISIONS)

# Axis at CAD x=50/510, z=-34; left is CAD y=-319.5.
# The actual pulley meshes rotate, but only track links contact the ground.
# Pulley pitch/surface radius is approximated by the 31.5 mm CAD cylinder.
RADIUS = .0315
SEPARATION = .347
for name, x, y, ids in [
    ("left_front_wheel", .230,.1735,[2]),
    ("left_rear_wheel", -.230,.1735,[0,12]),
    ("right_front_wheel", .230,-.1735,[1]),
    ("right_rear_wheel", -.230,-.1735,[3,11]),
]:
    groups = [group("pulley", ids[:1], PETG, dark)]
    if len(ids) > 1:
        groups.append(group("shaft", ids[1:], STEEL, metal))
    add_link(name, (x,y,0), groups, wheel=True)

all_indices = [i for l in links.values() for _,ids,_,_ in l["groups"] for i in ids]
assert sorted(all_indices) == list(range(91)), "Each solid must be represented once."

# Check the four pulley centers, so a reordered STEP fails rather than silently misplacing joints.
for name,l in links.items():
    if l["wheel"]:
        i=l["groups"][0][1][0]
        c=xyz(solids[i].CenterOfMass)
        assert max(map(abs,subtract(c,l["origin"]))) < .0001, (name,c,l["origin"])

def export_group(path, ids, origin):
    triangles = []
    for i in ids:
        mesh=MeshPart.meshFromShape(Shape=solids[i], LinearDeflection=.35, AngularDeflection=.28, Relative=False)
        for facet in mesh.Facets:
            pts = [subtract(xyz(p),origin) for p in facet.Points]
            a,b,c = map(lambda p: App.Vector(*p), pts)
            n=(b-a).cross(c-a)
            if n.Length < 1e-14:
                continue
            n.normalize()
            triangles.append(struct.pack("<12fH",*n,*pts[0],*pts[1],*pts[2],0))
    assert triangles, path
    with path.open("wb") as f:
        f.write(b"CAD STEP mesh in metres".ljust(80,b"\0"))
        f.write(struct.pack("<I",len(triangles)))
        for tri in triangles:
            f.write(tri)

# Estimate mass from volume and assumed material densities. Inertia uses
# per-solid bounding boxes and parallel-axis theorem; intentionally approximate.
def inertia(link):
    pieces=[]
    for _,ids,density,_ in link["groups"]:
        for i in ids:
            s=solids[i]; b=s.BoundBox
            m=s.Volume*1e-9*density
            c=subtract(xyz(s.CenterOfMass),link["origin"])
            dims=(b.XLength/1000,b.YLength/1000,b.ZLength/1000)
            pieces.append((m,c,dims))
    mass=sum(p[0] for p in pieces)
    com=tuple(sum(m*c[i] for m,c,d in pieces)/mass for i in range(3))
    I=[0.]*6
    for m,c,(a,b,d) in pieces:
        x,y,z=subtract(c,com)
        I[0]+=m*((b*b+d*d)/12+y*y+z*z)
        I[1]+=m*((a*a+d*d)/12+x*x+z*z)
        I[2]+=m*((a*a+b*b)/12+x*x+y*y)
        I[3]-=m*x*y
        I[4]-=m*x*z
        I[5]-=m*y*z
    return mass,com,I

robot=ET.Element("robot",name="vacuum_cad_v1")
sdf=ET.Element("sdf",version="1.11")
model=elem(sdf,"model",name="vacuum_cad_v1",canonical_link="base_link")
elem(model,"self_collide","false")
for name,l in links.items():
    ul=elem(robot,"link",name=name)
    sl=elem(model,"link",name=name)
    elem(sl,"pose",fmt((*l["origin"],0,0,0)))
    mass,com,I=inertia(l)
    ii=dict(zip(("ixx","iyy","izz","ixy","ixz","iyz"),(f"{x:.9g}" for x in I)))
    uin=elem(ul,"inertial")
    elem(uin,"origin",xyz=fmt(com),rpy="0 0 0")
    elem(uin,"mass",value=f"{mass:.9g}")
    elem(uin,"inertia",**ii)
    sin=elem(sl,"inertial")
    elem(sin,"pose",fmt((*com,0,0,0)))
    elem(sin,"mass",f"{mass:.9g}")
    it=elem(sin,"inertia")
    for k,v in ii.items(): elem(it,k,v)
    for label,ids,density,color in l["groups"]:
        meshname=f"{name}_{label}.stl"
        if "--reuse-meshes" not in sys.argv:
            export_group(MESH/meshname,ids,l["origin"])
        else:
            assert (MESH/meshname).is_file(), meshname
        uv=elem(ul,"visual",name=label)
        elem(elem(uv,"geometry"),"mesh",filename=f"package://vacuum_cad_description/meshes/{meshname}")
        elem(elem(uv,"material",name=f"{name}_{label}"),"color",rgba=fmt(color))
        sv=elem(sl,"visual",name=label)
        elem(elem(elem(sv,"geometry"),"mesh"),"uri",f"model://vacuum_cad_description/meshes/{meshname}")
        mat=elem(sv,"material"); elem(mat,"ambient",fmt(color)); elem(mat,"diffuse",fmt(color))
    for i,(shape,pos,dim) in enumerate(l["collisions"]):
        uc=elem(ul,"collision",name=f"collision_{i}")
        sc=elem(sl,"collision",name=f"collision_{i}")
        rpy=(math.pi/2,0,0) if shape=="cylinder" else (0,0,0)
        elem(uc,"origin",xyz=fmt(pos),rpy=fmt(rpy))
        elem(sc,"pose",fmt((*pos,*rpy)))
        ug=elem(uc,"geometry"); sg=elem(sc,"geometry")
        if shape=="box":
            elem(ug,"box",size=fmt(dim)); elem(elem(sg,"box"),"size",fmt(dim))
        else:
            elem(ug,"cylinder",radius=str(dim[0]),length=str(dim[1]))
            cyl=elem(sg,"cylinder"); elem(cyl,"radius",dim[0]); elem(cyl,"length",dim[1])
        if name.endswith("_track"):
            ode=elem(elem(elem(sc,"surface"),"friction"),"ode")
            elem(ode,"mu","0.8"); elem(ode,"mu2","3.0"); elem(ode,"fdir1","0 1 0")

    if name=="base_link": continue
    joint=name+"_joint"
    uj=elem(robot,"joint",name=joint,type="continuous" if l["wheel"] else "fixed")
    elem(uj,"parent",link="base_link"); elem(uj,"child",link=name)
    elem(uj,"origin",xyz=fmt(l["origin"]),rpy="0 0 0")
    sj=elem(model,"joint",name=joint,type="revolute" if l["wheel"] else "fixed")
    elem(sj,"parent","base_link"); elem(sj,"child",name)
    elem(sj,"pose","0 0 0 0 0 0",relative_to=name)
    if l["wheel"]:
        elem(uj,"axis",xyz="0 1 0")
        elem(uj,"limit",effort="10",velocity="30")
        elem(uj,"dynamics",damping="0.01")
        axis=elem(sj,"axis"); elem(axis,"xyz","0 1 0")
        lim=elem(axis,"limit")
        for k,v in (("lower","-1e16"),("upper","1e16"),("effort","10"),("velocity","30")):elem(lim,k,v)
        elem(elem(axis,"dynamics"),"damping","0.01")
        if "_front_" in name:
            # No motor on the front; a 1:1 ideal belt constraint turns the idler.
            leader=joint.replace("_front_","_rear_")
            elem(uj,"mimic",joint=leader,multiplier="1",offset="0")
            mimic=elem(axis,"mimic",joint=leader,axis="axis")
            for k,v in (("multiplier",1),("offset",0),("reference",0)): elem(mimic,k,v)

# Native track contact physics. TrackedVehicle routes the target to the rear
# motor; track_motion.py converts measured rear angular velocity to belt speed.
# This models the kinematic belt transmission, not torque-resolved chain dynamics.
p=elem(model,"plugin",filename="gz-sim-tracked-vehicle-system",name="gz::sim::systems::TrackedVehicle")
for side in ("left","right"):
    cfg=elem(p,f"{side}_track")
    elem(cfg,"link",f"{side}_track")
    elem(cfg,"velocity_topic",f"/vacuum_sim/{side}_rear_target")
for k,v in (("tracks_separation",SEPARATION),("track_height",2*TRACK_RADIUS),
    ("steering_efficiency",.65),("body_link","base_link"),
    ("topic","/vacuum_sim/cmd_vel"),("odom_topic","/vacuum_sim/odom"),
    ("tf_topic","/vacuum_sim/tf"),("frame_id","vacuum_sim/odom"),
    ("child_frame_id","vacuum_sim/base_link"),("odom_publish_frequency",30)):
    elem(p,k,v)
for tag,limit,accel in (("linear_velocity",.25,.35),("angular_velocity",1.5,2.0)):
    lim=elem(p,tag)
    for k,v in (("min_velocity",-limit),("max_velocity",limit),("min_acceleration",-accel),("max_acceleration",accel)): elem(lim,k,v)
for side in ("left","right"):
    track=elem(model,"plugin",filename="gz-sim-track-controller-system",name="gz::sim::systems::TrackController")
    for k,v in (("link",f"{side}_track"),("velocity_topic",f"/vacuum_sim/{side}_track/cmd_vel"),("odometry_topic",f"/vacuum_sim/{side}_track/odom"),
                ("odometry_publish_frequency",30),("min_velocity",-.65),("max_velocity",.65),
                ("min_acceleration",-1),("max_acceleration",1),("max_command_age",.5)):
        elem(track,k,v)
    motor=elem(model,"plugin",filename="gz-sim-joint-controller-system",name="gz::sim::systems::JointController")
    elem(motor,"joint_name",f"{side}_rear_wheel_joint")
    elem(motor,"topic",f"/vacuum_sim/{side}_rear_motor/cmd_vel")
elem(elem(model,"plugin",filename="gz-sim-joint-state-publisher-system",name="gz::sim::systems::JointStatePublisher"),"topic","/vacuum_sim/joint_states")
# Avoid collapsing the track links needed by the native Gazebo systems.
for name in ("left_track","right_track","vacuum_front","vacuum_rear"):
    elem(elem(robot,"gazebo",reference=name+"_joint"),"preserveFixedJoint","true")
# Gazebo URDF parsing can also preserve the model-level plugins.
import copy
for plugin in model.findall("plugin"):
    elem(robot,"gazebo").append(copy.deepcopy(plugin))
save(robot, PACKAGE/"urdf/vacuum_cad_v1.urdf")
save(sdf, PACKAGE/"model.sdf")
print("Mass estimate (kg):",round(sum(inertia(l)[0] for l in links.values()),3))
print("Links:",len(links),"Solids:",len(all_indices),"Meshes:",len(list(MESH.glob("*.stl"))))
