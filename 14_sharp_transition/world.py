"""CAD SDF'sini değiştirmeden 30/60/90° keskin geçiş dünyası üretir."""
import argparse
import json
import math
import sys
import copy
import xml.etree.ElementTree as ET
from pathlib import Path

HERE = Path(__file__).resolve().parent
ROOT = HERE.parent
sys.path.insert(0, str(ROOT / "13_autonomous_climb"))
import importlib.util
from physics import MU, TORQUE, OMEGA, RADIUS
from course import ANGLES, WIDTH, profile, segments, start_x
from waist import articulate, total_mass, HINGE_EFFORT

# 13_autonomous_climb/generate.py yardımcıları; ad çakışmasın diye yoluyla yüklenir.
_spec = importlib.util.spec_from_file_location("climb_generate", ROOT / "13_autonomous_climb" / "generate.py")
_climb = importlib.util.module_from_spec(_spec)
_spec.loader.exec_module(_climb)
add, friction = _climb.add, _climb.friction

NOSES = ("cad", "kisa")
FRONT_SCALE = 1.0   # ön kasnak / arka kasnak yarıçap oranı
FRONT_ANGLE = 0.0   # paletin ön yüzünün yerle yaptığı açı, derece (0 = düz palet)
MID_X = 0.09        # ön yüz eğimliyken alt koşuyu düz tutan ara kasnak


def runtime_dir(angle, radius=0.0, nose="cad", mu=MU, front_scale=FRONT_SCALE, waist=False,
                front_angle=FRONT_ANGLE):
    return (HERE / ".runtime" / f"ramp{angle}_r{round(radius * 1000)}_{nose}_mu{round(mu * 100)}"
            f"_k{round(front_scale * 100)}_a{round(front_angle)}{'_mafsal' if waist else ''}")


def add_surface(link, segs, mu=MU):
    for i, (a, b, th) in enumerate(segs):
        length = math.hypot(b[0] - a[0], b[1] - a[1])
        x = (a[0] + b[0]) / 2 + 0.05 * math.sin(th)
        z = (a[1] + b[1]) / 2 - 0.05 * math.cos(th)
        color = "0.45 0.47 0.50 1" if abs(th) < 1e-9 else "0.55 0.63 0.75 1"
        for tag in ("collision", "visual"):
            e = add(link, tag, name=f"tile_{i}_{tag}")
            add(e, "pose", f"{x:.9f} 0 {z:.9f} 0 {-th:.9f} 0")
            add(add(add(e, "geometry"), "box"), "size", f"{length:.9f} {WIDTH} .10")
            if tag == "collision":
                friction(e)
                set_mu(e, mu)
            else:
                mat = add(e, "material")
                add(mat, "ambient", color)
                add(mat, "diffuse", color)


def set_mu(collision, mu):
    for tag in ("mu", "mu2"):
        collision.find("surface/friction/ode/" + tag).text = str(mu)


# Temas yalnız dört teker noktasında modellendiği için yanal direnç momenti gerçeğin iki katı
# çıkar (düzgün yayılmış palet: mu*N*L/4, uç noktalar: mu*N*L/2) ve robot hiç dönemez.
LATERAL_FACTOR = 0.5


def track_friction(collision, mu):
    """Boyuna sürtünme mu, yanal sürtünme mu*LATERAL_FACTOR (yönler gövdeye bağlı)."""
    ode = collision.find("surface/friction/ode")
    ode.find("mu").text = str(mu)
    ode.find("mu2").text = str(mu * LATERAL_FACTOR)
    fdir = add(ode, "fdir1", "1 0 0")
    fdir.set("xmlns:gz", "http://gazebosim.org/schema")
    fdir.set("gz:expressed_in", "base_link")


# Kaynak SDF'deki kamera çarpışma kutusu tek parça ve mesh'ten ~19 mm aşağıda; rampaya gerçekte
# olmayan bir temas yapıyordu. Kamera öne eğik ince bir direk olduğu için STL dilimlenerek
# çıkarılan kutular kullanılır: (x_min, x_max, y_yarım, z_min, z_max), camera_link'e göre.
CAMERA_SLICES = (
    (-0.0287, 0.0033, 0.016, -0.0385, -0.0225),   # vidalar
    (-0.0327, 0.0073, 0.020, -0.0315, -0.0189),   # taban
    (-0.0187, -0.0017, 0.008, -0.0189, -0.0063),
    (-0.0137, 0.0058, 0.006, -0.0063, 0.0064),
    (-0.0061, 0.0134, 0.006, 0.0064, 0.0190),
    (0.0015, 0.0211, 0.006, 0.0190, 0.0316),
    (0.0091, 0.0286, 0.006, 0.0316, 0.0442),
    (0.0167, 0.0363, 0.006, 0.0442, 0.0569),
    (0.0243, 0.0433, 0.006, 0.0569, 0.0695),
)


def fit_camera_collision(model):
    for link in model.findall("link"):
        if link.get("name") == "camera_link":
            for c in link.findall("collision"):
                link.remove(c)
            for i, (x0, x1, half, z0, z1) in enumerate(CAMERA_SLICES):
                c = add(link, "collision", name=f"camera_slice_{i}")
                add(c, "pose", f"{(x0 + x1) / 2:.5f} 0 {(z0 + z1) / 2:.5f} 0 0 0")
                add(add(add(c, "geometry"), "box"), "size", f"{x1 - x0:.5f} {2 * half} {z1 - z0:.5f}")


MAX_LIFT = 0.20     # ön kasnak milinin çıkabileceği azami yükseklik, m


def wedge_lift(angle_deg, scale, reach):
    """Paletin ön YÜZÜ istenen açıda olsun diye ön kasnak milinin yüksekliği.

    İki kasnağın ortak teğeti yüzü verir: sin(mil açısı - yüz açısı) = (r2-r1)/mil arası.
    Ön kasnağın x'i değişmez (şasi ve ön oda yerinde kalsın), yalnız yükselir.
    """
    target = math.radians(angle_deg)
    gap = (scale - 1) * RADIUS
    low, high = 0.0, 1.0
    for _ in range(80):                      # ikiye bölme: açı yükseklikle tek yönlü artar
        lift = (low + high) / 2
        distance = math.hypot(reach, lift)
        face = math.atan2(lift, reach) - math.asin(min(1.0, gap / distance))
        low, high = (lift, high) if face < target else (low, lift)
    return (low + high) / 2


def front_wedge(model, scale, angle_deg):
    """Ön kasnağı büyütür ve açı verilmişse yukarı kaldırıp paletin ön yüzünü rampa yapar.

    angle_deg = 0: mil yalnız (scale-1)*RADIUS kadar yükselir, palet altı düz kalır.
    angle_deg > 0: ön kasnak yerinde kalır ama yükselir; artık yere değmediği için
    alt koşuyu düz tutmak üzere her tarafa x = MID_X'te bir ara kasnak eklenir.
    Kütleyi değiştirmiyorum, dönme ataletini yarıçap karesiyle ölçekliyorum (varsayım).
    """
    links = {link.get("name"): link for link in model.findall("link")}
    joints = {joint.get("name"): joint for joint in model.findall("joint")}
    lift_front = True
    if angle_deg > 0:
        reach = 0.23 - MID_X                     # ara kasnak ile ön kasnak mili arası
        lift = wedge_lift(angle_deg, scale, reach)
        if lift > MAX_LIFT:
            raise ValueError(f"{angle_deg:.0f}° ön yüz için mil {lift * 1000:.0f} mm "
                             f"yükselmeli; sınır {MAX_LIFT * 1000:.0f} mm")
        template = links["left_rear_wheel"]
        wheel_joint = joints["left_rear_wheel_joint"]
        for side, y in (("left", 0.1735), ("right", -0.1735)):
            mid = copy.deepcopy(template)
            mid.set("name", f"{side}_mid_wheel")
            mid.find("pose").text = f"{MID_X} {y} 0 0 0 0"
            for visual in mid.findall("visual"):
                mid.remove(visual)
            model.append(mid)
            joint = copy.deepcopy(wheel_joint)
            joint.set("name", f"{side}_mid_wheel_joint")
            joint.find("child").text = f"{side}_mid_wheel"
            joint.find("pose").set("relative_to", f"{side}_mid_wheel")
            joint.find("pose").text = "0 0 0 0 0 0"
            for mimic in joint.findall("axis/mimic"):
                joint.find("axis").remove(mimic)
            model.append(joint)
            front = links[f"{side}_front_wheel"]
            front.find("pose").text = f"0.23 {y} {lift:.6f} 0 0 0"
        lift_front = False
    lift = (scale - 1) * RADIUS if lift_front else 0.0
    for link in model.findall("link"):
        name = link.get("name")
        if name.endswith("_track"):
            for v in link.findall("visual"):      # palet görseli bu kasnakla uyuşmuyor
                link.remove(v)
        if not name.endswith("_front_wheel"):
            continue
        pose = [float(v) for v in link.findtext("pose").split()]
        pose[2] += lift
        link.find("pose").text = " ".join(f"{v:.9f}" for v in pose)
        inertia = link.find("inertial/inertia")
        for tag in ("ixx", "iyy", "izz"):
            inertia.find(tag).text = str(float(inertia.findtext(tag)) * scale ** 2)
        for mesh in link.findall("visual/geometry/mesh"):
            add(mesh, "scale", f"{scale} 1 {scale}")


def shorten_nose(model):
    """'kisa': kamera kulesi ve şasi burnu paletin gerisine alınmış VARSAYIMSAL tasarım."""
    for link in model.findall("link"):
        if link.get("name") == "camera_link":
            for c in link.findall("collision"):
                link.remove(c)
            for v in link.findall("visual"):
                link.remove(v)
        if link.get("name") == "base_link":
            for c in link.findall("collision"):
                size = c.find("geometry/box/size")
                x, y, z = [float(v) for v in size.text.split()]
                size.text = f"{min(x, 0.51)} {y} {z}"


def generate(angle, radius=0.0, nose="cad", rtf=1.0, output=None, mu=MU, front_scale=FRONT_SCALE,
             waist=False, hinge_effort=HINGE_EFFORT, front_angle=FRONT_ANGLE):
    if nose not in NOSES:
        raise ValueError(f"nose must be one of {NOSES}")
    if not math.isfinite(rtf) or not 0 <= rtf <= 20:
        raise ValueError("rtf must be 0..20 (0 = as fast as possible)")
    if not 0.05 <= mu <= 2.0:
        raise ValueError("mu must be 0.05..2.0")
    if not 1.0 <= front_scale <= 4.0:
        raise ValueError("front_scale must be 1.0..4.0")
    if not 0.0 <= front_angle <= 75.0:
        raise ValueError("front_angle must be 0..75 degrees")
    if front_angle > 0 and waist:
        raise ValueError("eğimli ön yüz ile mafsal birlikte denenmedi")
    segs = segments(profile(angle, radius))
    out = Path(output) if output else runtime_dir(angle, radius, nose, mu, front_scale, waist, front_angle)
    out.mkdir(parents=True, exist_ok=True)
    (out / "course.json").write_text(json.dumps(dict(angle=angle, radius=radius, nose=nose, mu=mu,
                                          front_scale=front_scale, waist=waist,
                                          hinge_effort=hinge_effort, front_angle=front_angle,
                                          wedge=front_angle > 0)))

    model = ET.parse(ROOT / "src/vacuum_cad_description/model.sdf").getroot().find("model")
    model.set("name", "vacuum_climb")       # climb_pads.py hareketli pabuçları bu adla bulur
    for p in model.findall("plugin"):
        model.remove(p)
    for link in model.findall("link"):
        name = link.get("name")
        if name.endswith("_track"):
            for c in link.findall("collision"):
                link.remove(c)
        if name.endswith("_wheel"):
            scale = front_scale if name.endswith("_front_wheel") else 1.0
            c = add(link, "collision", name="rolling_track_envelope")
            add(c, "pose", "0 0 0 1.57079632679 0 0")
            cyl = add(add(c, "geometry"), "cylinder")
            add(cyl, "radius", RADIUS * scale)
            add(cyl, "length", 0.055)
            friction(c)
            track_friction(c, mu)
    for joint in model.findall("joint"):
        if joint.get("type") == "revolute":
            limit = joint.find("axis/limit")
            limit.find("effort").text = str(2 * TORQUE if "_rear_" in joint.get("name")
                                            else TORQUE * front_scale)
            limit.find("velocity").text = str(OMEGA)
            axis = joint.find("axis")
            for mimic in axis.findall("mimic"):
                axis.remove(mimic)
    fit_camera_collision(model)
    if waist:
        if not 1.0 <= hinge_effort <= 100.0:
            raise ValueError("hinge_effort must be 1..100 Nm")
        articulate(model, TORQUE, OMEGA, hinge_effort)
        print(f"mafsalli govde: {total_mass(model):.3f} kg", file=sys.stderr)
    if front_scale != 1.0 or front_angle > 0:
        front_wedge(model, front_scale, front_angle)
    if nose == "kisa":
        shorten_nose(model)
    add(model, "pose", f"{start_x(angle, radius)} 0 {RADIUS + 0.001} 0 0 0")
    plugin = add(model, "plugin", filename="gz-sim-python-system-loader-system",
                 name="gz::sim::systems::PythonSystemLoader")
    add(plugin, "module_name", "ramp_system")

    root = ET.Element("sdf", version="1.11")
    world = add(root, "world", name=f"ramp_{angle}")
    add(world, "gravity", "0 0 -9.81")
    physics = add(world, "physics", name="step", type="ignored")
    add(physics, "max_step_size", 0.001)
    add(physics, "real_time_factor", rtf)
    for system, name in [("physics", "Physics"), ("user-commands", "UserCommands"),
                         ("scene-broadcaster", "SceneBroadcaster")]:
        add(world, "plugin", filename=f"gz-sim-{system}-system", name=f"gz::sim::systems::{name}")
    scene = add(world, "scene")
    add(scene, "ambient", "0.65 0.65 0.65 1")
    add(scene, "background", "0.75 0.82 0.88 1")
    light = add(world, "light", name="sun", type="directional")
    add(light, "direction", "-0.5 -0.3 -1")
    add(light, "diffuse", "0.9 0.9 0.9 1")
    course = add(world, "model", name="incline_course")
    add(course, "static", "true")
    add_surface(add(course, "link", name="surface"), segs, mu)
    world.append(model)
    ET.indent(root)
    path = out / "ramp.sdf"
    ET.ElementTree(root).write(path, encoding="utf-8", xml_declaration=True)
    return path


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("angle", type=int, choices=ANGLES)
    parser.add_argument("--radius", type=float, default=0.0, help="köşe yarıçapı, m (0 = keskin)")
    parser.add_argument("--burun", choices=NOSES, default="cad",
                        help="cad: mevcut model; kisa: kamera/şasi burnu geri alınmış deneme")
    parser.add_argument("--rtf", type=float, default=1.0)
    parser.add_argument("--mu", type=float, default=MU, help="sürtünme katsayısı (ölçülmedi)")
    parser.add_argument("--on-kasnak", type=float, default=FRONT_SCALE, dest="front_scale",
                        help="ön kasnak yarıçapı arka kasnağın kaç katı (2 = iki kat)")
    parser.add_argument("--on-aci", type=float, default=FRONT_ANGLE, dest="front_angle",
                        help="paletin ön yüzünün yerle yaptığı açı, derece (60 = dik burun)")
    parser.add_argument("--mafsal", action="store_true",
                        help="gövdeyi ikiye bölüp aralarına motorlu menteşe koy")
    parser.add_argument("--mafsal-tork", type=float, default=HINGE_EFFORT, dest="hinge_effort",
                        help="menteşe servosunun tork sınırı, Nm")
    args = parser.parse_args()
    print(generate(args.angle, args.radius, args.burun, args.rtf, mu=args.mu, front_scale=args.front_scale,
                   waist=args.mafsal, hinge_effort=args.hinge_effort,
                   front_angle=args.front_angle))
