"""FAX montaj STEP'inden Gazebo SDF + ROS 2 URDF + mesh paketi üretir.

    python3 15_fax_tasarim/build_fax.py [--step cad/Montaj_duz.step]

Çıktı: src/vacuum_fax_description/{model.sdf, urdf/vacuum_fax_v1.urdf, meshes/*.stl, ozet.json}
Bağlantı ve eklem adları eski modelle aynıdır; simülasyon kodu bu yüzden değişmeden çalışır.
"""
import argparse
import json
import re
import xml.etree.ElementTree as ET
from pathlib import Path

import numpy as np
import trimesh

import tasarim as T
from stepoku import read_parts, to_mesh

HERE = Path(__file__).resolve().parent
OUT = HERE.parent / "src" / "vacuum_fax_description"
PKG = "vacuum_fax_description"

COLORS = {   # montaj_makro.py'deki renkler
    "Alt_sasi": (0.70, 0.72, 0.76), "Oda": (0.25, 0.55, 0.85), "Oda_conta": (0.10, 0.10, 0.10),
    "Fan": (0.95, 0.60, 0.15), "Tambur": (0.80, 0.30, 0.30), "Palet_bandi": (0.12, 0.12, 0.12),
    "Mil": (0.85, 0.85, 0.20), "Motor_36GP": (0.20, 0.65, 0.35), "Kasnak": (0.65, 0.40, 0.85),
    "Motor_braketi": (0.95, 0.80, 0.30), "Kayis_GT2": (0.05, 0.05, 0.05),
    "Ust_kapak": (0.60, 0.80, 0.95), "Kamera_kulesi": (0.95, 0.95, 0.95), "Kamera_modulu": (0.15, 0.60, 0.60),
}

# base_link çatısı dünya koordinatında (mm): x=0, y=0, z=AXLE_Z
BASE = np.array([0.0, 0.0, T.AXLE_Z])


def family(name):
    """'Tambur_tahrik_SAG' -> 'Tambur'; 'Oda_conta_A' -> 'Oda_conta'."""
    for key in sorted(list(T.PART_MATERIAL) + list(T.FIXED_MASS) + ["Fan"], key=len, reverse=True):
        if name.startswith(key):
            return key
    raise KeyError(name)


def link_of(name):
    """Parçanın bağlı olduğu sim bağlantısı."""
    side = "left" if name.endswith("SAG") else "right" if name.endswith("SOL") else None   # +Y = sol
    if name.startswith(("Oda_conta_", "Oda_", "Fan_")):
        return "vacuum_rear" if name.endswith("_A") else "vacuum_front"
    if name.startswith("Kamera"):
        return "camera_link"
    if name.startswith("Palet_bandi"):
        return f"{side}_track"
    if name.startswith(("Tambur_tahrik", "Mil_tahrik")) or name.startswith("Kasnak_36T"):
        return f"{side}_rear_wheel"
    if name.startswith(("Tambur_serbest", "Mil_arka")):
        return f"{side}_front_wheel"
    return "base_link"


def origins():
    """Bağlantı çatıları, base_link'e göre (m)."""
    o = {"base_link": np.zeros(3)}
    for side, s in (("left", 1), ("right", -1)):
        o[f"{side}_track"] = np.array([0, s * T.TRACK_Y, T.AXLE_Z]) - BASE
        o[f"{side}_front_wheel"] = np.array([T.DRUM_X, s * T.TRACK_Y, T.AXLE_Z]) - BASE
        o[f"{side}_rear_wheel"] = np.array([-T.DRUM_X, s * T.TRACK_Y, T.AXLE_Z]) - BASE
    ground = -(T.ROLL_R - T.AXLE_Z)                      # yer düzlemi, dünya z (mm) = -9
    lip = ground + T.CONTA_PAYI
    o["vacuum_front"] = np.array([T.CHAMBER_X, 0, lip]) - BASE
    o["vacuum_rear"] = np.array([-T.CHAMBER_X, 0, lip]) - BASE
    o["camera_link"] = np.array([236.0, 0, 55.0]) - BASE
    return {k: v * T.MM for k, v in o.items()}


def mass_props(name, shape, mesh):
    """(kütle kg, kütle merkezi m, atalet m·kg·m² merkezde) — mesh m cinsinden, dünya çatısında."""
    fam = family(name)
    body = mesh if mesh.is_watertight else mesh.convex_hull
    if fam in T.FIXED_MASS:
        mass = T.FIXED_MASS[fam]
    else:
        mass = T.DENSITY[T.PART_MATERIAL[fam]] * shape.Volume() * 1e-9
    unit = body.copy()
    unit.density = 1.0
    scale = mass / unit.mass
    return mass, np.array(unit.center_mass), np.array(unit.moment_inertia) * scale


def combine(items):
    mass = sum(m for m, _, _ in items)
    com = sum(m * c for m, c, _ in items) / mass
    inertia = np.zeros((3, 3))
    for m, c, i in items:
        d = c - com
        inertia += i + m * (np.dot(d, d) * np.eye(3) - np.outer(d, d))
    return mass, com, inertia


def slice_boxes(mesh, n=8):
    """z dilimlerine bölüp her dilimin x-y kutusunu verir (çarpışma için): [(merkez, boyut)] m."""
    lo, hi = mesh.bounds[:, 2]
    boxes = []
    for k in range(n):
        z0, z1 = lo + (hi - lo) * k / n, lo + (hi - lo) * (k + 1) / n
        v = mesh.vertices
        # dilimle kesişen üçgenlerin köşeleri
        tri = mesh.faces[(v[mesh.faces][:, :, 2].max(1) >= z0) & (v[mesh.faces][:, :, 2].min(1) <= z1)]
        if not len(tri):
            continue
        pts = v[np.unique(tri)]
        a, b = pts.min(0), pts.max(0)
        boxes.append((np.array([(a[0] + b[0]) / 2, (a[1] + b[1]) / 2, (z0 + z1) / 2]),
                      np.array([b[0] - a[0], b[1] - a[1], z1 - z0])))
    return boxes


def build(step):
    parts = read_parts(step)
    org = origins()
    links = {}
    for name, shape in parts.items():
        mesh = to_mesh(shape, 0.4 if name.startswith("Fan") else 0.15, 0.5 if name.startswith("Fan") else 0.3)
        mesh.apply_scale(T.MM)
        mesh.apply_translation(-BASE * T.MM)               # dünya (m) -> base_link çatısı
        links.setdefault(link_of(name), []).append((name, shape, mesh))

    props, report, meshes_out = {}, [], {}
    mesh_dir = OUT / "meshes"
    mesh_dir.mkdir(parents=True, exist_ok=True)
    for old in mesh_dir.glob("*.stl"):
        old.unlink()
    for link, items in links.items():
        infos = [(n,) + mass_props(n, s, m) for n, s, m in items]
        mass, com, inertia = combine([i[1:] for i in infos])
        props[link] = dict(mass=mass, com=com - org[link], inertia=inertia)   # com: bağlantı çatısında
        for n, s, m in items:
            local = m.copy()
            local.apply_translation(-org[link])
            fam = family(n)
            f = mesh_dir / f"{n}.stl"
            local.export(f)
            meshes_out.setdefault(link, []).append((n, f.name, COLORS.get(fam, (0.7, 0.7, 0.7))))
        report += [dict(parca=i[0], baglanti=link, kutle_kg=round(i[1], 4)) for i in infos]
    total = sum(p["mass"] for p in props.values())

    # çarpışma şekilleri: bağlantı çatısında (m)
    cam_mesh = trimesh.util.concatenate([m for _, _, m in links["camera_link"]])
    cam_mesh.apply_translation(-org["camera_link"])
    top = 117.0 * T.MM - (T.AXLE_Z * T.MM)
    bottom = -T.AXLE_Z * T.MM
    base_box = (np.array([0, 0, (top + bottom) / 2]), np.array([0.52, 0.284, top - bottom]))
    lip_z = org["vacuum_front"][2]
    cham_top = 51.0 * T.MM - T.AXLE_Z * T.MM
    h = cham_top - lip_z
    chamber_box = (np.array([0, 0, h / 2]), np.array([T.GASKET * T.MM, T.GASKET * T.MM, h]))
    collisions = {"base_link": [base_box], "vacuum_front": [chamber_box], "vacuum_rear": [chamber_box],
                  "camera_link": slice_boxes(cam_mesh)}

    # conta iç alanı (m²): dış kare - halka kesiti (prizmatik halka varsayımı: kesit = hacim / yükseklik)
    gshape = [sh for n, sh, _ in links["vacuum_front"] if n == "Oda_conta_B"][0]
    gb = gshape.BoundingBox()
    ring = gshape.Volume() / (gb.zmax - gb.zmin)
    area = ((gb.xmax - gb.xmin) * (gb.ymax - gb.ymin) - ring) * 1e-6
    ozet = dict(
        toplam_kutle_kg=round(total, 3),
        baglanti_kutlesi={k: round(v["mass"], 4) for k, v in props.items()},
        parcalar=report,
        conta_kesit_alani_m2=area,
        tambur_yaricapi_m=T.DRUM_R * T.MM, yuvarlanma_yaricapi_m=T.ROLL_R * T.MM, hatve_yaricapi_m=T.PITCH_R * T.MM,
        conta_yuksekligi_yerden_m=T.CONTA_PAYI * T.MM,
        varsayimlar="Kütleler ölçülmedi: baskı parçaları 1000 kg/m3 etkin yoğunluk, motor/fan/kamera sabit kütle (tasarim.py)")
    return props, meshes_out, collisions, org, ozet


def f(v):
    return " ".join(f"{x:.9g}" for x in v)


def inertia_attrs(i):
    return dict(ixx=i[0, 0], iyy=i[1, 1], izz=i[2, 2], ixy=i[0, 1], ixz=i[0, 2], iyz=i[1, 2])


JOINTS = []   # (ad, tür, ebeveyn, çocuk)


def joint_list():
    out = [("vacuum_front_joint", "fixed", "base_link", "vacuum_front"),
           ("vacuum_rear_joint", "fixed", "base_link", "vacuum_rear"),
           ("camera_link_joint", "fixed", "base_link", "camera_link")]
    for side in ("left", "right"):
        out.append((f"{side}_track_joint", "fixed", "base_link", f"{side}_track"))
    for side in ("left", "right"):
        for end in ("front", "rear"):
            out.append((f"{side}_{end}_wheel_joint", "revolute", "base_link", f"{side}_{end}_wheel"))
    return out


def write_sdf(props, meshes, collisions, org):
    sdf = ET.Element("sdf", version="1.11")
    model = ET.SubElement(sdf, "model", name="vacuum_fax_v1", canonical_link="base_link")
    ET.SubElement(model, "self_collide").text = "false"
    order = ["base_link", "vacuum_front", "vacuum_rear", "camera_link", "left_track", "right_track",
             "left_front_wheel", "left_rear_wheel", "right_front_wheel", "right_rear_wheel"]
    for name in order:
        link = ET.SubElement(model, "link", name=name)
        ET.SubElement(link, "pose").text = f(list(org[name]) + [0, 0, 0])
        p = props[name]
        inert = ET.SubElement(link, "inertial")
        ET.SubElement(inert, "pose").text = f(list(p["com"]) + [0, 0, 0])
        ET.SubElement(inert, "mass").text = f"{p['mass']:.9g}"
        inertia = ET.SubElement(inert, "inertia")
        for k, v in inertia_attrs(p["inertia"]).items():
            ET.SubElement(inertia, k).text = f"{v:.9g}"
        for n, file, color in meshes.get(name, []):
            vis = ET.SubElement(link, "visual", name=n)
            geo = ET.SubElement(vis, "geometry")
            ET.SubElement(ET.SubElement(geo, "mesh"), "uri").text = f"model://{PKG}/meshes/{file}"
            mat = ET.SubElement(vis, "material")
            c = " ".join(f"{x:.3f}" for x in color) + " 1"
            ET.SubElement(mat, "ambient").text = c
            ET.SubElement(mat, "diffuse").text = c
        for i, (center, size) in enumerate(collisions.get(name, [])):
            col = ET.SubElement(link, "collision", name=f"collision_{i}")
            ET.SubElement(col, "pose").text = f(list(center) + [0, 0, 0])
            ET.SubElement(ET.SubElement(ET.SubElement(col, "geometry"), "box"), "size").text = f(size)
    for jname, kind, parent, child in joint_list():
        j = ET.SubElement(model, "joint", name=jname, type=kind)
        ET.SubElement(j, "parent").text = parent
        ET.SubElement(j, "child").text = child
        ET.SubElement(j, "pose", relative_to=child).text = "0 0 0 0 0 0"
        if kind == "revolute":
            axis = ET.SubElement(j, "axis")
            ET.SubElement(axis, "xyz").text = "0 1 0"
            lim = ET.SubElement(axis, "limit")
            for k, v in (("lower", "-1e16"), ("upper", "1e16"), ("effort", "10"), ("velocity", "30")):
                ET.SubElement(lim, k).text = v
            ET.SubElement(ET.SubElement(axis, "dynamics"), "damping").text = "0.01"
            if "_front_" in jname:
                mim = ET.SubElement(axis, "mimic", joint=jname.replace("_front_", "_rear_"), axis="axis")
                for k, v in (("multiplier", "1"), ("offset", "0"), ("reference", "0")):
                    ET.SubElement(mim, k).text = v
    sep = 2 * T.TRACK_Y * T.MM
    plug = ET.SubElement(model, "plugin", filename="gz-sim-tracked-vehicle-system",
                         name="gz::sim::systems::TrackedVehicle")
    for side in ("left", "right"):
        tr = ET.SubElement(plug, f"{side}_track")
        ET.SubElement(tr, "link").text = f"{side}_track"
        ET.SubElement(tr, "velocity_topic").text = f"/vacuum_sim/{side}_rear_target"
    for k, v in (("tracks_separation", f"{sep:.4f}"), ("track_height", f"{2 * T.ROLL_R * T.MM:.4f}"),
                 ("steering_efficiency", "0.65"), ("body_link", "base_link"), ("topic", "/vacuum_sim/cmd_vel"),
                 ("odom_topic", "/vacuum_sim/odom"), ("tf_topic", "/vacuum_sim/tf"),
                 ("frame_id", "vacuum_sim/odom"), ("child_frame_id", "vacuum_sim/base_link"),
                 ("odom_publish_frequency", "30")):
        ET.SubElement(plug, k).text = v
    for tag, lo, hi, alo, ahi in (("linear_velocity", -0.25, 0.25, -0.35, 0.35),
                                  ("angular_velocity", -1.5, 1.5, -2.0, 2.0)):
        e = ET.SubElement(plug, tag)
        for k, v in (("min_velocity", lo), ("max_velocity", hi), ("min_acceleration", alo), ("max_acceleration", ahi)):
            ET.SubElement(e, k).text = str(v)
    for side in ("left", "right"):
        tc = ET.SubElement(model, "plugin", filename="gz-sim-track-controller-system",
                           name="gz::sim::systems::TrackController")
        for k, v in (("link", f"{side}_track"), ("velocity_topic", f"/vacuum_sim/{side}_track/cmd_vel"),
                     ("odometry_topic", f"/vacuum_sim/{side}_track/odom"), ("odometry_publish_frequency", "30"),
                     ("min_velocity", "-0.65"), ("max_velocity", "0.65"), ("min_acceleration", "-1"),
                     ("max_acceleration", "1"), ("max_command_age", "0.5")):
            ET.SubElement(tc, k).text = v
        jc = ET.SubElement(model, "plugin", filename="gz-sim-joint-controller-system",
                           name="gz::sim::systems::JointController")
        ET.SubElement(jc, "joint_name").text = f"{side}_rear_wheel_joint"
        ET.SubElement(jc, "topic").text = f"/vacuum_sim/{side}_rear_motor/cmd_vel"
    js = ET.SubElement(model, "plugin", filename="gz-sim-joint-state-publisher-system",
                       name="gz::sim::systems::JointStatePublisher")
    ET.SubElement(js, "topic").text = "/vacuum_sim/joint_states"
    ET.indent(sdf)
    ET.ElementTree(sdf).write(OUT / "model.sdf", encoding="utf-8", xml_declaration=True)


def write_urdf(props, meshes, collisions, org):
    robot = ET.Element("robot", name="vacuum_fax_v1")
    order = ["base_link", "vacuum_front", "vacuum_rear", "camera_link", "left_track", "right_track",
             "left_front_wheel", "left_rear_wheel", "right_front_wheel", "right_rear_wheel"]
    for name in order:
        link = ET.SubElement(robot, "link", name=name)
        p = props[name]
        inert = ET.SubElement(link, "inertial")
        ET.SubElement(inert, "origin", xyz=f(p["com"]), rpy="0 0 0")
        ET.SubElement(inert, "mass", value=f"{p['mass']:.9g}")
        ET.SubElement(inert, "inertia", **{k: f"{v:.9g}" for k, v in inertia_attrs(p["inertia"]).items()})
        for n, file, color in meshes.get(name, []):
            vis = ET.SubElement(link, "visual", name=n)
            ET.SubElement(ET.SubElement(vis, "geometry"), "mesh", filename=f"package://{PKG}/meshes/{file}")
            ET.SubElement(ET.SubElement(vis, "material", name=n), "color", rgba=" ".join(f"{x:.3f}" for x in color) + " 1")
        for center, size in collisions.get(name, []):
            col = ET.SubElement(link, "collision")
            ET.SubElement(col, "origin", xyz=f(center), rpy="0 0 0")
            ET.SubElement(ET.SubElement(col, "geometry"), "box", size=f(size))
    for jname, kind, parent, child in joint_list():
        j = ET.SubElement(robot, "joint", name=jname, type="continuous" if kind == "revolute" else "fixed")
        ET.SubElement(j, "parent", link=parent)
        ET.SubElement(j, "child", link=child)
        ET.SubElement(j, "origin", xyz=f(org[child]), rpy="0 0 0")
        if kind == "revolute":
            ET.SubElement(j, "axis", xyz="0 1 0")
            ET.SubElement(j, "limit", effort="10", velocity="30")
            ET.SubElement(j, "dynamics", damping="0.01")
            if "_front_" in jname:
                ET.SubElement(j, "mimic", joint=jname.replace("_front_", "_rear_"), multiplier="1", offset="0")
    ET.indent(robot)
    (OUT / "urdf").mkdir(exist_ok=True)
    ET.ElementTree(robot).write(OUT / "urdf" / "vacuum_fax_v1.urdf", encoding="utf-8", xml_declaration=True)


def write_package():
    (OUT / "model.config").write_text(
        '<?xml version="1.0"?>\n<model>\n  <name>Vacuum FAX V1</name>\n  <version>0.1.0</version>\n'
        '  <sdf version="1.11">model.sdf</sdf>\n'
        '  <description>FAX montaj STEP geometrisi (fanli, GT2 redüktörlü) — CAD\'den üretildi.</description>\n</model>\n')
    (OUT / "package.xml").write_text(
        '<?xml version="1.0"?>\n<package format="3">\n  <name>vacuum_fax_description</name>\n  <version>0.1.0</version>\n'
        '  <description>FAX vakumlu denetim robotu: CAD\'den üretilen ROS 2 / Gazebo Sim tanımı.</description>\n'
        '  <maintainer email="maintainer@example.invalid">Vakum ROS2 project</maintainer>\n'
        '  <license>Same as the parent project</license>\n  <buildtool_depend>ament_cmake</buildtool_depend>\n'
        '  <export>\n    <build_type>ament_cmake</build_type>\n  </export>\n</package>\n')
    (OUT / "CMakeLists.txt").write_text(
        "cmake_minimum_required(VERSION 3.8)\nproject(vacuum_fax_description)\nfind_package(ament_cmake REQUIRED)\n"
        "install(DIRECTORY urdf meshes DESTINATION share/${PROJECT_NAME})\n"
        "install(FILES model.sdf model.config DESTINATION share/${PROJECT_NAME})\nament_package()\n")


def main():
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("--step", default=str(HERE / "cad" / "Montaj_duz.step"))
    args = ap.parse_args()
    OUT.mkdir(parents=True, exist_ok=True)
    props, meshes, collisions, org, ozet = build(args.step)
    write_sdf(props, meshes, collisions, org)
    write_urdf(props, meshes, collisions, org)
    write_package()
    (OUT / "ozet.json").write_text(json.dumps(ozet, indent=1, ensure_ascii=False, default=float))
    print(json.dumps({k: ozet[k] for k in ("toplam_kutle_kg", "baglanti_kutlesi", "conta_kesit_alani_m2")},
                     indent=1, ensure_ascii=False, default=float))


if __name__ == "__main__":
    main()
