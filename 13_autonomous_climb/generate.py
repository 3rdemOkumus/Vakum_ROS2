"""Generate incline world from the original CAD SDF without changing it."""
from pathlib import Path
import xml.etree.ElementTree as ET
import math
import argparse
from dataclasses import asdict
from seal import WALL, WALL_START, SealConfig
import json
from battery import Battery
from physics import COURSE, SPANS, WIDTH, RADIUS, MU, TORQUE, OMEGA, START

HERE = Path(__file__).resolve().parent
ROOT = HERE.parent
OUT = HERE / '.runtime'

def add(parent, tag, text=None, **attrs):
    elem = ET.SubElement(parent, tag, attrs)
    if text is not None: elem.text = str(text)
    return elem

def course_segments():
    """Group straight plateaus, facet curves at <= 75 mm for robust DART collision."""
    i=0
    while i < len(COURSE)-1:
        a=COURSE[i]
        flat=abs(COURSE[i+1].theta-a.theta)<1e-10
        j=i+1
        while j<len(COURSE)-1:
            next_flat=abs(COURSE[j+1].theta-COURSE[j].theta)<1e-10
            if next_flat!=flat:
                break
            if not flat and COURSE[j+1].s-a.s>.07501:
                break
            j+=1
        yield a, COURSE[j]
        i=j

def add_course_tiles(link, isolated_wall=False):
    # Primitive boxes avoid DART's OBJ normal-count failure and invalid mesh AABB.
    # The visible surface and physical collision use exactly the same shapes.
    segments = [(SPANS[-1][0], SPANS[-1][1])] if isolated_wall else course_segments()
    for i,(a,b) in enumerate(segments):
        dx,dz=b.x-a.x,b.z-a.z
        length=math.hypot(dx,dz)
        th=math.atan2(dz,dx)
        x=(a.x+b.x)/2+.05*math.sin(th)
        z=(a.z+b.z)/2-.05*math.cos(th)
        for tag in ('collision','visual'):
            e=add(link,tag,name=f'tile_{i}_{tag}')
            add(e,'pose',f'{x:.9f} 0 {z:.9f} 0 {-th:.9f} 0')
            add(add(add(e,'geometry'),'box'),'size',f'{length+.001:.9f} {WIDTH} .10')
            if tag=='collision':
                friction(e)
            else:
                mat=add(e,'material')
                add(mat,'ambient','0.42 0.48 0.55 1')
                add(mat,'diffuse','0.53 0.60 0.67 1')

def friction(c):
    ode=add(add(add(c,'surface'),'friction'),'ode')
    add(ode,'mu',MU); add(ode,'mu2',MU)

def generate(rtf=1.,battery_ah=6.,soc=100.,seal=None,output_dir=OUT,joystick=None):
    if joystick is not None and not seal:
        raise ValueError("joystick requires seal configuration")
    Battery(battery_ah,soc)  # validate before writing config
    if not math.isfinite(rtf) or not .1 <= rtf <= 5.:
        raise ValueError("rtf must be between 0.1 and 5")
    output_dir.mkdir(exist_ok=True)
    battery = json.dumps(dict(capacity_ah=battery_ah,soc=soc))
    if not seal:
        (output_dir/"battery.json").write_text(battery)
    source=ET.parse(ROOT/'src/vacuum_cad_description/model.sdf').getroot().find('model')
    assert source is not None
    source.set('name','vacuum_climb')
    for p in source.findall('plugin'): source.remove(p)
    for link in source.findall('link'):
        name=link.get('name')
        if name.endswith('_track'):
            for collision in link.findall('collision'): link.remove(collision)
        if name.endswith('_wheel'):
            c=add(link,'collision',name='rolling_track_envelope')
            add(c,'pose','0 0 0 1.57079632679 0 0')
            cyl=add(add(c,'geometry'),'cylinder')
            add(cyl,'radius',RADIUS); add(cyl,'length',.055)
            friction(c)
    for joint in source.findall('joint'):
        if joint.get('type')=='revolute':
            limit=joint.find('axis/limit')
            limit.find('effort').text=str(2*TORQUE if "_rear_" in joint.get("name") else TORQUE)
            limit.find('velocity').text=str(OMEGA)
            # Jetty's DART engine does not implement mimic constraints.
            # A passive elastic transmission in climb_system replaces mimic.
            axis=joint.find('axis')
            for mimic in axis.findall('mimic'):
                axis.remove(mimic)
    if seal and seal.wall_only:
        # Start with both rolling envelopes touching the wall. No pin or pose servo.
        add(source, 'pose', f'{WALL.x-RADIUS} 0 {WALL.z+WALL_START-WALL.s} 0 {-math.pi/2} 0')
    else:
        add(source,'pose',f'0 0 {RADIUS+.001} 0 0 0')
    plugin=add(source,'plugin',filename='gz-sim-python-system-loader-system',name='gz::sim::systems::PythonSystemLoader')
    add(plugin,'module_name','climb_system')
    if seal:
        add(plugin, 'seal_test', json.dumps(asdict(seal)))
        add(plugin, 'seal_battery', battery)
        if joystick is not None:
            add(plugin, 'joystick', joystick)
    root=ET.Element('sdf',version='1.11')
    world=add(root,'world',name='vacuum_climb_course')
    add(world,'gravity','0 0 -9.81')
    phy=add(world,'physics',name='step',type='ignored')
    add(phy,'max_step_size',.001); add(phy,'real_time_factor',rtf)
    for system,name in [('physics','Physics'),('user-commands','UserCommands'),('scene-broadcaster','SceneBroadcaster')]:
        add(world,'plugin',filename=f'gz-sim-{system}-system',name=f'gz::sim::systems::{name}')
    scene=add(world,'scene'); add(scene,'ambient','0.65 0.65 0.65 1'); add(scene,'background','0.75 0.82 0.88 1')
    light=add(world,'light',name='sun',type='directional')
    add(light,'direction','-0.5 -0.3 -1'); add(light,'diffuse','0.9 0.9 0.9 1')
    course=add(world,'model',name='incline_course')
    add(course,'static','true'); link=add(course,'link',name='surface')
    add_course_tiles(link, isolated_wall=bool(joystick is not None and seal.wall_only))
    # Fall catch floor does not touch the ascending route.
    floor=add(world,'model',name='catch_floor')
    add(floor,'static','true'); add(floor,'pose','0 0 -2 0 0 0')
    link=add(floor,'link',name='floor')
    for tag in ('collision','visual'):
        e=add(link,tag,name=tag); add(add(add(e,'geometry'),'box'),'size','30 20 .1')
    world.append(source)
    ET.indent(root)
    output=output_dir/'climb.sdf'
    ET.ElementTree(root).write(output,encoding='utf-8',xml_declaration=True)
    return output

if __name__=='__main__':
    parser=argparse.ArgumentParser()
    parser.add_argument('--rtf',type=float,default=1.)
    parser.add_argument("--battery-ah",type=float,default=6.)
    parser.add_argument("--soc",type=float,default=100.,help="initial SOC percent")
    parser.add_argument("--seal-test", action="store_true", help="self-contained, full-speed fan experiment")
    parser.add_argument("--wall-only", action="store_true", help="start precharged on the vertical section")
    parser.add_argument("--reach-mm", type=float, help="extra compliant travel below the CAD lip (default 0)")
    parser.add_argument("--leak-mm2", type=float, help="extra hole area in EACH seal, Cd=0.62")
    parser.add_argument("--front-leak-mm2", type=float, help="override front opening")
    parser.add_argument("--rear-leak-mm2", type=float, help="override rear opening")
    parser.add_argument("--leak-on-wall", action="store_true", help="latch openings 0.52 m into the wall")
    parser.add_argument("--flow-scale", type=float, help="multiply fan flow by this factor in (0,1]")
    parser.add_argument("--f310", action="store_true", help="manual F310 control with the seal model")
    parser.add_argument("--joystick", help="explicit Linux evdev or joydev path for --f310")
    args=parser.parse_args()
    if args.joystick is not None and not args.f310:
        parser.error("--joystick requires --f310")
    seal = None
    if args.seal_test or args.f310:
        common = args.leak_mm2 if args.leak_mm2 is not None else 0.
        try:
            seal = SealConfig(
                reach_mm=args.reach_mm or 0.,
                front_mm2=common if args.front_leak_mm2 is None else args.front_leak_mm2,
                rear_mm2=common if args.rear_leak_mm2 is None else args.rear_leak_mm2,
                wall_only=args.wall_only, leak_on_wall=args.leak_on_wall,
                flow_scale=1. if args.flow_scale is None else args.flow_scale)
        except ValueError as exc:
            parser.error(str(exc))
    elif args.wall_only or args.leak_on_wall or any(x is not None for x in (
            args.reach_mm, args.leak_mm2, args.front_leak_mm2, args.rear_leak_mm2, args.flow_scale)):
        parser.error("seal options require --seal-test")
    joystick = (args.joystick or "auto") if args.f310 else None
    print(generate(args.rtf, args.battery_ah, args.soc, seal, joystick=joystick))
