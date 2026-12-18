"""FAX modelinin ve dünya üretiminin çevrimdışı testleri (Gazebo gerekmez)."""
import json
import sys
import tempfile
import unittest
import xml.etree.ElementTree as ET
from pathlib import Path

import numpy as np

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
sys.path.insert(0, str(HERE.parent / "13_autonomous_climb"))
import fax_physics as P
import tasarim as T
from world import generate
from course import LIP_Z, LIP_HALF

PKG = HERE.parent / "src" / "vacuum_fax_description"
LINKS = {"base_link", "vacuum_front", "vacuum_rear", "camera_link", "left_track", "right_track",
         "left_front_wheel", "left_rear_wheel", "right_front_wheel", "right_rear_wheel"}
JOINTS = {"vacuum_front_joint", "vacuum_rear_joint", "camera_link_joint", "left_track_joint", "right_track_joint",
          "left_front_wheel_joint", "left_rear_wheel_joint", "right_front_wheel_joint", "right_rear_wheel_joint"}


def model():
    return ET.parse(PKG / "model.sdf").getroot().find("model")


def pose(elem):
    return np.array([float(v) for v in elem.findtext("pose").split()])


class FaxModel(unittest.TestCase):
    def test_names_match_simulation_code(self):
        m = model()
        self.assertEqual({l.get("name") for l in m.findall("link")}, LINKS)
        self.assertEqual({j.get("name") for j in m.findall("joint")}, JOINTS)

    def test_mesh_files_exist(self):
        for uri in model().iter("uri"):
            self.assertTrue((PKG / "meshes" / uri.text.split("/")[-1]).exists(), uri.text)

    def test_inertia_is_physical(self):
        for link in model().findall("link"):
            mass = float(link.findtext("inertial/mass"))
            self.assertGreater(mass, 0)
            i = {k: float(link.findtext("inertial/inertia/" + k)) for k in ("ixx", "iyy", "izz", "ixy", "ixz", "iyz")}
            tensor = np.array([[i["ixx"], i["ixy"], i["ixz"]], [i["ixy"], i["iyy"], i["iyz"]], [i["ixz"], i["iyz"], i["izz"]]])
            w = np.linalg.eigvalsh(tensor)
            self.assertGreater(w.min(), 0, link.get("name"))
            self.assertLessEqual(w[2], w[0] + w[1] + 1e-12, link.get("name"))   # üçgen eşitsizliği

    def test_total_mass_matches_report(self):
        total = sum(float(l.findtext("inertial/mass")) for l in model().findall("link"))
        self.assertAlmostEqual(total, json.loads((PKG / "ozet.json").read_text())["toplam_kutle_kg"], places=3)

    def test_geometry_matches_cad(self):
        poses = {l.get("name"): pose(l) for l in model().findall("link")}
        self.assertAlmostEqual(poses["left_rear_wheel"][0], -0.220, places=6)
        self.assertAlmostEqual(poses["left_front_wheel"][0], 0.220, places=6)
        self.assertAlmostEqual(poses["left_front_wheel"][1], 0.1645, places=6)
        self.assertAlmostEqual(poses["right_front_wheel"][1], -0.1645, places=6)
        self.assertAlmostEqual(poses["vacuum_front"][0], 0.115, places=6)
        self.assertAlmostEqual(poses["vacuum_rear"][0], -0.115, places=6)
        self.assertAlmostEqual(P.RADIUS, 0.039)
        self.assertAlmostEqual(P.AREA, 0.0425, places=4)

    def test_chamber_lip_just_above_ground(self):
        link = [l for l in model().findall("link") if l.get("name") == "vacuum_front"][0]
        lip_world = pose(link)[2] + LIP_Z
        self.assertAlmostEqual(lip_world + P.RADIUS, T.CONTA_PAYI * T.MM, places=6)   # yer = -RADIUS
        self.assertEqual(LIP_HALF, 0.11)

    def test_speed_follows_pitch_radius(self):
        self.assertAlmostEqual(P.V_MAX, P.OMEGA * 0.037)

    def test_world_generation(self):
        for angle in (30, 60, 90):
            with tempfile.TemporaryDirectory() as tmp:
                path = generate(angle, output=tmp)
                root = ET.parse(path).getroot()
                wheels = [c for c in root.iter("collision") if c.get("name") == "rolling_track_envelope"]
                self.assertEqual(len(wheels), 4)
                for c in wheels:
                    self.assertAlmostEqual(float(c.findtext("geometry/cylinder/radius")), 0.039)
                    self.assertAlmostEqual(float(c.findtext("geometry/cylinder/length")), 0.045)
                self.assertEqual(json.loads((Path(tmp) / "course.json").read_text())["angle"], angle)

    def test_no_hinge_in_fax(self):
        with tempfile.TemporaryDirectory() as tmp:
            with self.assertRaises(NotImplementedError):
                generate(60, output=tmp, waist=True)


if __name__ == "__main__":
    unittest.main(verbosity=2)
