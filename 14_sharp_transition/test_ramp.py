"""Gazebo gerektirmeyen testler: geometri, sızdırmazlık, dünya üretimi, F310 eşlemesi."""
import math
import tempfile
import unittest
import xml.etree.ElementTree as ET

from course import profile, segments, chamber_seal, start_x, tangent_length, ANGLES, LIP_HALF
from drive import TrackMotor, belt_force, TORQUE, PITCH_RADIUS
from gamepad import Gamepad, detect_layout, V_MAX
from world import generate, wedge_lift, MAX_LIFT, MID_X, RADIUS, TORQUE


def pad_state(lb=0, l3=0, r3=0, ly=0.0, ry=0.0, dpad=0.0, rb=0):
    axes = [0.0] * 8
    buttons = [0] * 11
    axes[1], axes[4], axes[7] = ly, ry, dpad
    buttons[4], buttons[5], buttons[9], buttons[10] = lb, rb, l3, r3
    return axes, buttons


def pad_state_d(lb=0, l3=0, r3=0, ly=0.0, ry=0.0, dpad=0.0, rb=0):
    """D (DirectInput) modu: 6 eksen, 12 dugme; sag kol dikey eksen 3, D-pad eksen 5."""
    axes = [0.0] * 6
    buttons = [0] * 12
    axes[1], axes[3], axes[5] = ly, ry, -dpad
    buttons[4], buttons[5], buttons[10], buttons[11] = lb, rb, l3, r3
    return axes, buttons


def lips(x, z=0.005):
    return [(x + dx, 0.0, z) for dx in (-LIP_HALF, 0.0, LIP_HALF)]


class RampTests(unittest.TestCase):
    def test_sharp_and_rounded_profile(self):
        for angle in ANGLES:
            sharp = segments(profile(angle))
            self.assertEqual(len(sharp), 2)
            self.assertAlmostEqual(math.degrees(sharp[-1][2]), angle)
            round_ = segments(profile(angle, 0.3))
            self.assertGreater(len(round_), 3)
            self.assertAlmostEqual(math.degrees(round_[-1][2]), angle)
            self.assertLess(start_x(angle, 0.6), -tangent_length(angle, 0.6))
        with self.assertRaises(ValueError):
            profile(45)

    def test_seal_breaks_over_sharp_corner(self):
        segs = segments(profile(60))
        self.assertEqual(chamber_seal(segs, lips(-0.5), (0, 1))[0], 1.0)
        self.assertEqual(chamber_seal(segs, lips(-0.05), (0, 1))[0], 0.0)  # köşeye biniyor
        self.assertEqual(chamber_seal(segs, lips(-0.5, 0.06), (0, 1))[0], 0.0)  # havada

    def test_world(self):
        with tempfile.TemporaryDirectory() as folder:
            for angle in ANGLES:
                root = ET.parse(generate(angle, output=folder)).getroot()
                model = root.find("world/model[@name='vacuum_climb']")
                self.assertEqual(len(model.findall(".//collision[@name='rolling_track_envelope']")), 4)
                self.assertEqual(model.findtext("plugin/module_name"), "ramp_system")
                self.assertFalse(root.findall(".//mimic"))
            cad = ET.parse(generate(90, output=folder)).getroot()
            short = ET.parse(generate(90, nose="kisa", output=folder)).getroot()
            path = ".//link[@name='camera_link']/collision"
            self.assertTrue(cad.findall(path))
            self.assertFalse(short.findall(path))

    def test_bigger_front_pulley(self):
        with tempfile.TemporaryDirectory() as folder:
            root = ET.parse(generate(60, front_scale=2.0, output=folder)).getroot()
            model = root.find("world/model[@name='vacuum_climb']")
            front = model.find("link[@name='left_front_wheel']")
            rear = model.find("link[@name='left_rear_wheel']")
            self.assertAlmostEqual(float(front.findtext("collision/geometry/cylinder/radius")), 2 * RADIUS)
            self.assertAlmostEqual(float(rear.findtext("collision/geometry/cylinder/radius")), RADIUS)
            # Mil yükselir, palet altı düz kalır.
            self.assertAlmostEqual(float(front.findtext("pose").split()[2]), RADIUS)
            self.assertAlmostEqual(float(rear.findtext("pose").split()[2]), 0.0)
            self.assertEqual(front.findtext("visual/geometry/mesh/scale"), "2.0 1 2.0")
            self.assertAlmostEqual(
                float(model.find("joint[@name='left_front_wheel_joint']/axis/limit/effort").text),
                2 * TORQUE)
            self.assertFalse(model.findall("link[@name='left_track']/visual"))
        with self.assertRaises(ValueError):
            generate(60, front_scale=0.5)

    def test_wedge_lift_and_limit(self):
        reach = 0.23 - MID_X
        for angle in (20, 30, 45):
            lift = wedge_lift(angle, 2.0, reach)
            distance = math.hypot(reach, lift)
            face = math.atan2(lift, reach) - math.asin(RADIUS / distance)
            self.assertAlmostEqual(math.degrees(face), angle, places=2)
            self.assertLess(lift, MAX_LIFT)
        self.assertGreater(wedge_lift(60, 2.0, reach), MAX_LIFT)   # 60° bu açıklıkla kurulamıyor
        with tempfile.TemporaryDirectory() as folder:
            with self.assertRaises(ValueError):
                generate(60, front_scale=2.0, front_angle=60, output=folder)
            model = ET.parse(generate(60, front_scale=2.0, front_angle=30,
                                      output=folder)).getroot().find("world/model[@name='vacuum_climb']")
            # Ön kasnak yerinde kalır, yükselir; alt koşu için ara kasnak eklenir.
            pose = [float(v) for v in model.findtext("link[@name='left_front_wheel']/pose").split()]
            self.assertAlmostEqual(pose[0], 0.23)
            self.assertGreater(pose[2], 0.1)
            self.assertTrue(model.findall("joint[@name='left_mid_wheel_joint']"))
            self.assertEqual(model.findtext("link[@name='left_mid_wheel']/pose").split()[0], str(MID_X))

    def test_belt_force_scales_with_pulley_ratio(self):
        # 1:1'de eski modelle aynı tork; oran 2 iken ön kasnak yarım hızda döner.
        self.assertAlmostEqual(belt_force(0.1, 0.0, 0.0, 0.0) * PITCH_RADIUS, 2.0 * 0.1, places=6)
        self.assertEqual(belt_force(0.2, 0.1, 0.0, 0.0, 2.0), 0.0)
        self.assertGreater(belt_force(0.4, 0.1, 0.0, 0.0, 2.0), 0.0)
        for ratio in (1.0, 2.0, 3.0):
            self.assertLessEqual(abs(belt_force(50.0, 0.0, 0.0, 0.0, ratio)) * PITCH_RADIUS,
                                 TORQUE + 1e-9)

    def test_deadman_stops_tracks_and_keeps_vacuum(self):
        pad = Gamepad()
        pad.update(*pad_state())
        pad.update(*pad_state(ly=1.0, ry=1.0))
        self.assertEqual((pad.command()["left"], pad.command()["right"]), (0.0, 0.0))
        pad.update(*pad_state(lb=1, l3=1, ly=1.0, ry=-1.0))
        c = pad.command()
        self.assertAlmostEqual(c["left"], V_MAX)
        self.assertAlmostEqual(c["right"], -V_MAX)
        self.assertEqual((c["front"], c["rear"]), (True, False))
        pad.update(*pad_state(ly=1.0))
        self.assertEqual(pad.command(), dict(left=0.0, right=0.0, front=True, rear=False,
                                             waist=0.0, waist_soft=False))
        pad.disconnect()
        self.assertTrue(pad.command()["front"])

    def test_hinge_from_dpad(self):
        for state in (pad_state, pad_state_d):
            pad = Gamepad()
            pad.update(*state(lb=1))
            for _ in range(20):                      # D-pad yukarı 1 s basılı
                pad.update(*state(lb=1, dpad=1.0), dt=0.05)
            self.assertAlmostEqual(pad.command()["waist"], 0.5, places=2)
            for _ in range(60):                      # aşağı: alt sınırda durur
                pad.update(*state(lb=1, dpad=-1.0), dt=0.05)
            self.assertAlmostEqual(pad.command()["waist"], -0.35, places=2)
            pad.update(*state(dpad=1.0), dt=0.05)    # LB yokken kıpırdamaz
            self.assertAlmostEqual(pad.command()["waist"], -0.35, places=2)
            pad.update(*state(lb=1))
            pad.update(*state(lb=1, rb=1))
            self.assertTrue(pad.command()["waist_soft"])

    def test_stick_clicks_toggle_each_chamber(self):
        pad = Gamepad()
        pad.update(*pad_state(lb=1))
        pad.update(*pad_state(lb=1, r3=1))
        pad.update(*pad_state(lb=1, r3=1))  # basılı tutmak tekrar tetiklemez
        self.assertEqual((pad.front, pad.rear), (False, True))
        pad.update(*pad_state(lb=1))
        pad.update(*pad_state(lb=1, r3=1))
        self.assertFalse(pad.rear)
        pad.update(*pad_state(l3=1))  # LB yokken yok sayılır
        self.assertFalse(pad.front)

    def test_direct_input_mode_drives_right_track(self):
        pad = Gamepad()
        pad.update(*pad_state_d(lb=1, ly=1.0, ry=-1.0))
        self.assertEqual(pad.layout, "d")
        command = pad.command()
        self.assertAlmostEqual(command["left"], V_MAX)
        self.assertAlmostEqual(command["right"], -V_MAX)
        pad.update(*pad_state_d(lb=1))
        pad.update(*pad_state_d(lb=1, r3=1))
        self.assertTrue(pad.rear)
        self.assertFalse(pad.front)

    def test_layout_detection_and_override(self):
        self.assertEqual(detect_layout([0.0] * 8, [0] * 11), "x")
        self.assertEqual(detect_layout([0.0] * 6, [0] * 12), "d")
        forced = Gamepad(layout="x")
        forced.update(*pad_state_d(lb=1, ry=-1.0))
        self.assertEqual(forced.layout, "x")        # elle secilen mod degismez
        self.assertEqual(forced.command()["right"], 0.0)
        manual = Gamepad(right_axis=3)
        manual.update(*pad_state_d(lb=1, ry=-1.0))
        self.assertEqual(manual.layout, "d")
        self.assertAlmostEqual(manual.command()["right"], -V_MAX)
        with self.assertRaises(ValueError):
            Gamepad(layout="f310")

    def test_short_message_disables(self):
        pad = Gamepad()
        pad.update(*pad_state(lb=1, ly=1.0))
        pad.update([0.0, 1.0], [1])
        self.assertEqual(pad.command()["left"], 0.0)

    def test_motor_reaches_rated_torque_when_stalled(self):
        motor = TrackMotor()
        for _ in range(3000):
            torque = motor.update(V_MAX, 0.0, 0.001)
        self.assertAlmostEqual(torque, TORQUE)
        for _ in range(3000):
            torque = motor.update(0.0, 0.0, 0.001)
        self.assertLessEqual(abs(torque), TORQUE)
        self.assertGreater(PITCH_RADIUS, 0)


if __name__ == "__main__":
    unittest.main()
