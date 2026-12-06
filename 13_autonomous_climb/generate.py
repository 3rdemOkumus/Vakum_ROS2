"""Generate incline world from the original CAD SDF without changing it."""
from pathlib import Path
import xml.etree.ElementTree as ET
import math
from physics import COURSE, WIDTH, RADIUS, MU, TORQUE, OMEGA, START

HERE = Path(__file__).resolve().parent
ROOT = HERE.parent
OUT = HERE / '.runtime'

def add(parent, tag, text=None, **attrs):
    elem = ET.SubElement(parent, tag, attrs)
    if text is not None: elem.text = str(text)
    return elem

def mesh_path():
    """Closed collision mesh, top surface normal points toward robot."""
    path=OUT/'course.obj'
    lines=['# SI units; tangent-continuous incline sampled at <=25 mm']
    for p in COURSE:
        nx,nz=-math.sin(p.theta),math.cos(p.theta)
        for y,d in [(-WIDTH/2,0),(WIDTH/2,0),(-WIDTH/2,-.10),(WIDTH/2,-.10)]:
            lines.append(f'v {p.x+d*nx:.8f} {y:.8f} {p.z+d*nz:.8f}')
    def faces(a,b,c,d):
        lines.extend([f'f {a} {b} {c}', f'f {a} {c} {d}'])
    for i in range(len(COURSE)-1):
        a=4*i+1; b=a+4
        faces(a,b,b+1,a+1)            # top +normal
        faces(a+2,a+3,b+3,b+2)        # bottom
        faces(a,a+2,b+2,b)            # left
        faces(a+1,b+1,b+3,a+3)        # right
    faces(1,2,4,3)
    a=4*(len(COURSE)-1)+1
    faces(a,a+2,a+3,a+1)
    path.write_text('\n'.join(lines)+'\n')
    return path

def friction(c):
    ode=add(add(add(c,'surface'),'friction'),'ode')
    add(ode,'mu',MU); add(ode,'mu2',MU)

def generate():
    OUT.mkdir(exist_ok=True)
    path=mesh_path()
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
            limit.find('effort').text=str(TORQUE)
            limit.find('velocity').text=str(OMEGA)
            # Preserve the existing 1:1 front/rear mimic; only rear joints get powered.
    add(source,'pose',f'0 0 {RADIUS+.001} 0 0 0')
    plugin=add(source,'plugin',filename='gz-sim-python-system-loader-system',name='gz::sim::systems::PythonSystemLoader')
    add(plugin,'module_name','climb_system')
    root=ET.Element('sdf',version='1.11')
    world=add(root,'world',name='vacuum_climb_course')
    add(world,'gravity','0 0 -9.81')
    phy=add(world,'physics',name='step',type='ignored')
    add(phy,'max_step_size',.001); add(phy,'real_time_factor',1)
    for system,name in [('physics','Physics'),('user-commands','UserCommands'),('scene-broadcaster','SceneBroadcaster')]:
        add(world,'plugin',filename=f'gz-sim-{system}-system',name=f'gz::sim::systems::{name}')
    scene=add(world,'scene'); add(scene,'ambient','0.65 0.65 0.65 1'); add(scene,'background','0.75 0.82 0.88 1')
    light=add(world,'light',name='sun',type='directional')
    add(light,'direction','-0.5 -0.3 -1'); add(light,'diffuse','0.9 0.9 0.9 1')
    course=add(world,'model',name='incline_course')
    add(course,'static','true'); link=add(course,'link',name='surface')
    for tag in ('collision','visual'):
        elem=add(link,tag,name='course_'+tag)
        add(add(add(elem,'geometry'),'mesh'),'uri',path.as_uri())
        if tag=='collision': friction(elem)
        else:
            mat=add(elem,'material'); add(mat,'ambient','0.42 0.48 0.55 1'); add(mat,'diffuse','0.53 0.60 0.67 1')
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

if __name__=='__main__': print(generate())
