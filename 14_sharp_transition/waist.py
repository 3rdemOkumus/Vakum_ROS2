"""Gövdeyi ortadan ikiye bölüp aralarına motorlu menteşe koyar (VARSAYIMSAL tasarım).

Mevcut CAD dosyalarına dokunmaz; yalnız üretilen dünya SDF'si üzerinde çalışır.
Her parça kendi vakum odasını ve kendi paletini taşır:

    arka parça: base_link + arka oda + x = -0,09 (tahrikli) ve -0,23 (pasif) kasnakları
    ön parça  : front_body + ön oda + kamera + x = +0,09 (tahrikli) ve +0,23 (pasif)

Varsayımlar: dört motor (parça başına iki, mevcut NFP-36GP-3429-OEN ile aynı),
gövde kütlesi ve ataleti iki parçaya eşit bölündü, menteşe gövde merkezinde ve
kasnak mili yüksekliğinde (z = 0).
"""
import copy
import math
import xml.etree.ElementTree as ET

HINGE = "waist_joint"
FRONT_BODY = "front_body"
DRIVE_X = 0.09          # tahrikli kasnakların menteşeye uzaklığı
GAP = 0.01              # menteşe boşluğu: iki yarım gövde birbirine değmesin
HINGE_EFFORT = 12.0     # Nm, sonsuz vidalı servo varsayımı
HINGE_LOWER = -0.35     # rad, aşağı bükülme
HINGE_UPPER = 1.92      # rad, 110°


def _split_box(collision, keep_front):
    """Gövde çarpışma kutusunu menteşe düzleminden ikiye böler."""
    size = collision.find("geometry/box/size")
    pose = collision.find("pose")
    x, y, z = (float(v) for v in size.text.split())
    px, py, pz = (float(v) for v in pose.text.split()[:3])
    low, high = px - x / 2, px + x / 2
    low, high = (max(low, GAP), high) if keep_front else (low, min(high, -GAP))
    if high - low <= 0.01:
        return False
    size.text = f"{high - low:.6f} {y} {z}"
    pose.text = f"{(low + high) / 2:.6f} {py} {pz} 0 0 0"
    return True


def total_mass(model):
    return sum(float(link.findtext("inertial/mass")) for link in model.findall("link"))


def _halve_inertial(link, centre_x):
    inertial = link.find("inertial")
    mass = inertial.find("mass")
    mass.text = str(float(mass.text) / 2)
    pose = inertial.find("pose")
    values = [float(v) for v in pose.text.split()]
    values[0] = centre_x
    pose.text = " ".join(f"{v:.9g}" for v in values)
    for tag in ("ixx", "iyy", "izz", "ixy", "ixz", "iyz"):
        node = inertial.find("inertia/" + tag)
        if node is not None:
            node.text = str(float(node.text) / 2)


def _wheel(model, template, name, x, y):
    link = copy.deepcopy(template)
    link.set("name", name)
    link.find("pose").text = f"{x} {y} 0 0 0 0"
    for visual in link.findall("visual"):   # yeni kasnağın CAD görseli yok
        link.remove(visual)
    model.append(link)
    return link


def _joint(model, template, name, parent, child, effort, velocity):
    joint = copy.deepcopy(template)
    joint.set("name", name)
    joint.find("parent").text = parent
    joint.find("child").text = child
    joint.find("pose").set("relative_to", child)
    joint.find("pose").text = "0 0 0 0 0 0"
    limit = joint.find("axis/limit")
    limit.find("effort").text = str(effort)
    limit.find("velocity").text = str(velocity)
    for mimic in joint.findall("axis/mimic"):
        joint.find("axis").remove(mimic)
    model.append(joint)
    return joint


def articulate(model, torque, omega, hinge_effort=HINGE_EFFORT):
    """SDF model elemanını iki parçalı hale getirir. Sürülen eklem adlarını döndürür."""
    links = {link.get("name"): link for link in model.findall("link")}
    joints = {joint.get("name"): joint for joint in model.findall("joint")}
    base, wheel_joint = links["base_link"], joints["left_rear_wheel_joint"]

    front = copy.deepcopy(base)
    front.set("name", FRONT_BODY)
    for element in front.findall("pose"):
        front.remove(element)
    for body, keep_front, centre in ((base, False, -0.135), (front, True, 0.135)):
        for collision in list(body.findall("collision")):
            if not _split_box(collision, keep_front):
                body.remove(collision)
        _halve_inertial(body, centre)
    model.append(front)

    # Ön parçaya taşınanlar: ön oda, kamera, ön kasnaklar.
    for name in ("vacuum_front_joint", "camera_link_joint",
                 "left_front_wheel_joint", "right_front_wheel_joint"):
        joints[name].find("parent").text = FRONT_BODY
    # Palet ikiye bölünür: görseli bu gövdeye uymuyor, kütlesi iki parçaya paylaştırılır.
    fixed = joints["left_track_joint"]
    for name in ("left_track", "right_track"):
        link = links[name]
        for visual in link.findall("visual"):
            link.remove(visual)
        _halve_inertial(link, -0.115)
        half = copy.deepcopy(link)
        half.set("name", name + "_front")
        half.find("inertial/pose").text = half.find("inertial/pose").text.replace("-0.115", "0.115", 1)
        model.append(half)
        joint = copy.deepcopy(fixed)
        joint.set("name", name + "_front_joint")
        joint.find("parent").text = FRONT_BODY
        joint.find("child").text = name + "_front"
        joint.find("pose").set("relative_to", name + "_front")
        model.append(joint)

    hinge = _joint(model, wheel_joint, HINGE, "base_link", FRONT_BODY, hinge_effort, 1.5)
    hinge.find("axis/xyz").text = "0 -1 0"      # pozitif açı = ön parça yukarı
    hinge.find("pose").set("relative_to", "base_link")
    limit = hinge.find("axis/limit")
    limit.find("lower").text = str(HINGE_LOWER)
    limit.find("upper").text = str(HINGE_UPPER)
    damping = hinge.find("axis/dynamics/damping")
    if damping is not None:
        damping.text = "0.2"

    driven = []
    for side, y in (("left", 0.1735), ("right", -0.1735)):
        for segment, x, parent in (("rear", -DRIVE_X, "base_link"), ("front", DRIVE_X, FRONT_BODY)):
            name = f"{side}_{segment}_drive_wheel"
            _wheel(model, links[f"{side}_{segment}_wheel"], name, x, y)
            _joint(model, wheel_joint, name + "_joint", parent, name, 2 * torque, omega)
            driven.append(name + "_joint")
            # Dış kasnak artık pasif; tork sınırı tek kayış torku kadar.
            outer = joints[f"{side}_{segment}_wheel_joint"].find("axis/limit/effort")
            outer.text = str(torque)
    return driven
