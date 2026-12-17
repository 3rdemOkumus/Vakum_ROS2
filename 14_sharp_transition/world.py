"""CAD SDF'sini değiştirmeden 30/60/90° keskin geçiş dünyası üretir."""
import argparse
import json
import math
import sys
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
FRONT_SCALE = 2.0   # ön (kamera tarafı) kasnak / arka kasnak yarıçap oranı


def runtime_dir(angle, radius=0.0, nose="cad", mu=MU, front_scale=FRONT_SCALE, waist=False):
    return (HERE / ".runtime" / f"ramp{angle}_r{round(radius * 1000)}_{nose}_mu{round(mu * 100)}"
            f"_k{round(front_scale * 100)}{'_mafsal' if waist else ''}")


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


BELT = 0.006        # palet kalınlığı (görsel), m
BELT_WIDTH = 0.056  # palet genişliği (görsel), m


def belt_piece(link, name, x, z, length, pitch=0.0):
    piece = add(link, "visual", name=name)
    add(piece, "pose", f"{x:.6f} 0 {z:.6f} 0 {-pitch:.9f} 0")
    add(add(add(piece, "geometry"), "box"), "size", f"{length:.6f} {BELT_WIDTH} {BELT}")
    material = add(piece, "material")
    add(material, "ambient", "0.09 0.1 0.11 1")
    add(material, "diffuse", "0.09 0.1 0.11 1")


def draw_belt(link, scale, span=0.46):
    """Farklı çaptaki iki kasnağın etrafına paleti çizer (yalnız görsel).

    Alt koşu yataydır: ön mil (scale-1)*RADIUS kadar yükseltildiği için iki
    kasnağın alt teğeti aynı hizada kalır. Üst koşu ise iki kasnağın ortak
    dış teğetidir ve öne doğru yükselir.
    """
    rear, front = RADIUS, RADIUS * scale
    lift = front - rear
    # Üst teğetin açısı: span*sin(a) - lift*cos(a) = front - rear
    reach = math.hypot(span, lift)
    angle = math.atan2(lift, span) + math.asin(min(1.0, lift / reach))
    normal = (-math.sin(angle), math.cos(angle))
    touch = [(x + r * normal[0], z + r * normal[1])
             for (x, z), r in ((((-span / 2), 0.0), rear), ((span / 2, lift), front))]
    length = math.dist(*touch)
    middle = [(a + b) / 2 + normal[i] * BELT / 2 for i, (a, b) in enumerate(zip(*touch))]
    belt_piece(link, "belt_top", middle[0], middle[1], length, angle)
    belt_piece(link, "belt_bottom", 0.0, -rear - BELT / 2, span)
    for name, x, radius in (("belt_rear_drum", -span / 2, rear), ("belt_front_drum", span / 2, front)):
        drum = add(link, "visual", name=name)
        add(drum, "pose", f"{x:.6f} 0 {lift if radius == front else 0.0:.6f} 1.57079632679 0 0")
        cylinder = add(add(drum, "geometry"), "cylinder")
        add(cylinder, "radius", f"{radius + BELT / 2:.6f}")
        add(cylinder, "length", BELT_WIDTH)
        material = add(drum, "material")
        add(material, "ambient", "0.09 0.1 0.11 1")
        add(material, "diffuse", "0.09 0.1 0.11 1")


def enlarge_front_pulley(model, scale, draw=True):
    """Ön kasnağı `scale` katına çıkarır; mili aynı oranda yükseltir ki palet altı düz kalsın.

    Böylece paletin ön yüzü eğimli bir rampa olur. Kütleyi değiştirmiyorum,
    yalnız dönme ataletini yarıçap karesiyle ölçekliyorum (varsayım).
    """
    lift = (scale - 1) * RADIUS
    for link in model.findall("link"):
        name = link.get("name")
        if name.endswith("_track"):
            for v in link.findall("visual"):      # tek parça CAD görseli bu kasnağa uymuyor
                link.remove(v)
            if draw:
                draw_belt(link, scale)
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
             waist=False, hinge_effort=HINGE_EFFORT):
    if nose not in NOSES:
        raise ValueError(f"nose must be one of {NOSES}")
    if not math.isfinite(rtf) or not 0 <= rtf <= 20:
        raise ValueError("rtf must be 0..20 (0 = as fast as possible)")
    if not 0.05 <= mu <= 2.0:
        raise ValueError("mu must be 0.05..2.0")
    if not 1.0 <= front_scale <= 4.0:
        raise ValueError("front_scale must be 1.0..4.0")
    if waist:
        # Ölçüldü: ön parçanın ucundaki 2× kasnak duvara contadan önce değiyor,
        # menteşeyi 110°'ye zorluyor ve conta 57 mm açıkta kalıyor. Mafsallı
        # gövdede her iki parçanın kasnakları eşit.
        front_scale = 1.0
    segs = segments(profile(angle, radius))
    out = Path(output) if output else runtime_dir(angle, radius, nose, mu, front_scale, waist)
    out.mkdir(parents=True, exist_ok=True)
    (out / "course.json").write_text(json.dumps(dict(angle=angle, radius=radius, nose=nose, mu=mu,
                                          front_scale=front_scale, waist=waist,
                                          hinge_effort=hinge_effort)))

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
    if front_scale != 1.0:
        enlarge_front_pulley(model, front_scale)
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
    parser.add_argument("--mafsal", action="store_true",
                        help="gövdeyi ikiye bölüp aralarına motorlu menteşe koy")
    parser.add_argument("--mafsal-tork", type=float, default=HINGE_EFFORT, dest="hinge_effort",
                        help="menteşe servosunun tork sınırı, Nm")
    args = parser.parse_args()
    print(generate(args.angle, args.radius, args.burun, args.rtf, mu=args.mu, front_scale=args.front_scale,
                   waist=args.mafsal, hinge_effort=args.hinge_effort))
