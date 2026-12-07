"""Generate incline world from the original CAD SDF without changing it."""
from pathlib import Path
import xml.etree.ElementTree as ET
import math
import argparse
import json
from battery import Battery
from physics import COURSE, WIDTH, RADIUS, MU, TORQUE, OMEGA, START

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

def add_course_tiles(link):
    # Primitive boxes avoid DART's OBJ normal-count failure and invalid mesh AABB.
    # The visible surface and physical collision use exactly the same shapes.
    for i,(a,b) in enumerate(course_segments()):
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

def generate(rtf=1.,battery_ah=6.,soc=100.):
    Battery(battery_ah,soc)  # validate before writing config
    if not math.isfinite(rtf) or not .1 <= rtf <= 5.:
        raise ValueError("rtf must be between 0.1 and 5")
    OUT.mkdir(exist_ok=True)
    (OUT/"battery.json").write_text(json.dumps(dict(capacity_ah=battery_ah,soc=soc)))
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
    add(source,'pose',f'0 0 {RADIUS+.001} 0 0 0')
    plugin=add(source,'plugin',filename='gz-sim-python-system-loader-system',name='gz::sim::systems::PythonSystemLoader')
    add(plugin,'module_name','climb_system')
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
    add_course_tiles(link)
    # Fall catch floor does not touch the ascending route.
    floor=add(world,'model',name='catch_floor')
    add(floor,'static','true'); add(floor,'pose','0 0 -2 0 0 0')
    link=add(floor,'link',name='floor')
    for tag in ('collision','visual'):
        e=add(link,tag,name=tag); add(add(add(e,'geometry'),'box'),'size','30 20 .1')
    world.append(source)
    ET.indent(root)
    output=OUT/'climb.sdf'
    ET.ElementTree(root).write(output,encoding='utf-8',xml_declaration=True)
    return output

if __name__=='__main__':
    parser=argparse.ArgumentParser()
    parser.add_argument('--rtf',type=float,default=1.)
    parser.add_argument("--battery-ah",type=float,default=6.)
    parser.add_argument("--soc",type=float,default=100.,help="initial SOC percent")
    args=parser.parse_args()
    print(generate(args.rtf,args.battery_ah,args.soc))
