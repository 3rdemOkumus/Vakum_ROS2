"""Offline regression tests for the optional full-speed fan experiment."""
import contextlib
import csv
import io
import json
import math
from pathlib import Path
import sys
from tempfile import TemporaryDirectory
import unittest
import xml.etree.ElementTree as ET

from generate import generate, course_segments, ROOT
from physics import AREA, ETA_NORMAL, GOAL, MASS, G, PRESSURE, RADIUS, START, limits
from policy import Policy
from seal import (RIM, LIP_Z, LEAK_START, WALL_START, WALL, SealConfig, distances,
                  fan_flow, flow_terms, leakage, hole_flow, pressure, wall_budget)
from seal_trial import SealTrial
from test_climb import state


class AirTests(unittest.TestCase):
    def test_curve(self):
        self.assertEqual([fan_flow(p) for p in (0, 5000, 6000)], [21, 10, 0])
        self.assertEqual(pressure(0), 6000)
        self.assertAlmostEqual(pressure(10/hole_flow(5000, 1)), 5000, places=3)

    def test_operating_points(self):
        prev = 6000.
        for area in (1, 25, 50, 60, 61, 62, 75, 150):
            p = pressure(area)
            self.assertAlmostEqual(fan_flow(p), hole_flow(p, area), places=4)
            self.assertLess(p, prev)
            prev = p
        self.assertLess(pressure(50, scale=.8), pressure(50))

    def test_implicit_balance(self):
        p = 0.
        for _ in range(400):
            new = pressure(50, previous=p, dt=.001)
            self.assertGreaterEqual(new, p-.001)
            p = new
        self.assertAlmostEqual(p, pressure(50), delta=.02)
        self.assertLess(pressure(100, previous=p, dt=.001), p)
        self.assertEqual(pressure(0, previous=p, dt=.001, speed=0), 0.)

    def test_microslit_and_large_gap(self):
        self.assertEqual(leakage(6000, 0., flow_terms([0.]*len(RIM))), 0.)
        q = [leakage(1000, 0., flow_terms([h]*len(RIM))) for h in (1e-5, 2e-5)]
        self.assertAlmostEqual(q[1]/q[0], 8., delta=.01)
        self.assertLess(pressure(0., flow_terms([.005]*len(RIM))), 4.)
        # A local defect and a perimeter leak coexist.
        slots = flow_terms([.00012]*len(RIM))
        self.assertLess(pressure(50., slots), pressure(0., slots))

    def test_hold_and_ascent_are_different(self):
        needed = limits(math.pi/2, 0, 0)["pressure_required"]
        self.assertAlmostEqual(needed, 4258.14, delta=.1)
        self.assertAlmostEqual(fan_flow(needed)/hole_flow(needed, 1.), 61.86, places=2)
        self.assertGreater(wall_budget(pressure(61), pressure(61))[1], 2.)
        self.assertLess(wall_budget(pressure(62), pressure(62))[1], 2.)
        hold, climb = wall_budget(pressure(65), pressure(65))
        self.assertGreater(hold, 2.)
        self.assertLess(climb, 2.)
        self.assertLess(wall_budget(pressure(150), pressure(150))[0], 1.)
        self.assertAlmostEqual(2*AREA*ETA_NORMAL*6000., 336.)

    def test_invalid_inputs(self):
        for kw in (dict(reach_mm=-1), dict(reach_mm=26), dict(rear_mm2=math.inf),
                   dict(front_mm2=math.nan), dict(flow_scale=0), dict(flow_scale=1.1)):
            with self.assertRaises(ValueError):
                SealConfig(**kw)


class TrialTests(unittest.TestCase):
    def setUp(self):
        temp = TemporaryDirectory()
        self.addCleanup(temp.cleanup)
        self.folder = Path(temp.name)

    def test_rigid_cad_gap(self):
        model = ET.parse(ROOT/"src/vacuum_cad_description/model.sdf").find("model")
        for side in ("front", "rear"):
            link = model.find(f"link[@name='vacuum_{side}']")
            joint = model.find(f"joint[@name='vacuum_{side}_joint']")
            self.assertEqual(joint.get("type"), "fixed")
            z = float(link.findtext("pose").split()[2])
            box = link.find("collision[@name='collision_0']")
            bottom = float(box.findtext("pose").split()[2])-float(box.findtext("geometry/box/size").split()[2])/2
            self.assertAlmostEqual(LIP_Z, bottom)
            self.assertAlmostEqual(RADIUS + z + bottom, .005)
        self.assertAlmostEqual(sum(float(l.findtext("inertial/mass")) for l in model.findall("link")), MASS, places=3)

    def test_world_opt_in_and_wall_pose(self):
        cfg = SealConfig(5.5, 50, 60, True, True)
        world = ET.parse(generate(seal=cfg, output_dir=self.folder))
        m = world.find("world/model[@name='vacuum_climb']")
        self.assertEqual(SealConfig(**json.loads(m.findtext("plugin/seal_test"))), cfg)
        x, _, z, _, pitch, _ = map(float, m.findtext("pose").split())
        self.assertAlmostEqual(WALL.x-x, RADIUS)
        self.assertAlmostEqual(z-WALL.z, WALL_START-WALL.s)
        self.assertAlmostEqual(pitch, -math.pi/2)
        self.assertIsNone(ET.parse(generate(output_dir=self.folder)).find(".//seal_test"))

    def test_f310_wall_has_only_the_vertical_collision(self):
        config = SealConfig(5.5, 50, 50, wall_only=True)
        root = ET.parse(generate(seal=config, output_dir=self.folder, joystick="auto"))
        self.assertEqual(root.findtext(".//plugin/joystick"), "auto")
        tiles = root.findall(".//model[@name='incline_course']/link/collision")
        self.assertEqual(len(tiles), 1)
        self.assertAlmostEqual(float(tiles[0].findtext("pose").split()[4]), -math.pi/2)
        trial = SealTrial(config, self.folder, manual=True)
        self.assertEqual(len(trial.planes), 1)
        trial.prepare(.1, WALL_START)
        self.assertFalse(trial.opened)
        trial.prepare(.1, WALL_START, toggle_leak=True)
        self.assertTrue(trial.opened)
        trial.prepare(.1, WALL_START, toggle_leak=True)
        self.assertFalse(trial.opened)

    @unittest.skipUnless(sys.platform.startswith("linux"), "requires Linux joydev")
    def test_f310_requires_a_new_centered_lb_press(self):
        from gamepad import Gamepad, AXIS, BUTTON, INIT
        pad = Gamepad()
        pad.enable_button, pad.leak_button = 1, 0
        pad.horizontal, pad.vertical = 1, 0
        pad.event(1, BUTTON | INIT, 1)
        pad.event(-32767, AXIS | INIT, 0)
        self.assertFalse(pad.enabled)
        pad.event(0, BUTTON, 1)
        pad.neutral_seen = True
        pad.event(1, BUTTON, 1)
        self.assertFalse(pad.enabled)
        pad.event(0, BUTTON, 1)
        pad.event(0, AXIS, 0)
        pad.event(1, BUTTON, 1)
        pad.event(-32767, AXIS, 0)
        self.assertTrue(pad.enabled)
        self.assertEqual(pad.y, -1.)
        pad.event(0, BUTTON, 1)
        self.assertFalse(pad.enabled)
        pad.event(1, BUTTON, 0)
        self.assertTrue(pad.toggle_leak)
        pad.event(1, BUTTON, 0)
        self.assertTrue(pad.toggle_leak)

    @unittest.skipUnless(sys.platform.startswith("linux"), "requires Linux input")
    def test_f310_directinput_identity_and_buttons(self):
        from gamepad import drive_buttons, f310_mode
        mode = f310_mode(0x046d, 0xc216, "Logitech Logitech Dual Action")
        self.assertEqual(mode, "D")
        self.assertEqual(drive_buttons(mode, range(0x120, 0x12c)), (0x124, 0x120))
        self.assertEqual(drive_buttons(mode, range(0x130, 0x13c)), (0x134, 0x130))
        self.assertEqual(drive_buttons("X", {0x133, 0x134, 0x136}), (0x136, 0x133))
        with self.assertRaises(ValueError):
            drive_buttons(mode, {0x136, 0x133})

    def test_rim_sees_roll_and_tiles(self):
        trial = SealTrial(SealConfig(), self.folder)
        for where, center, fw in ((START, (0, .005), (1, 0)),
                                  (WALL_START, (WALL.x-.005, WALL.z+.3), (0, 1))):
            gaps = distances(trial.planes, where, center, fw, (0, 0))
            self.assertTrue(all(abs(d-.005) < 1e-9 for d in gaps))
        roll = distances(trial.planes, START, (0, .005), (1, 0), (0, .02))
        self.assertAlmostEqual(max(roll)-min(roll), .0042)
        for a, b in course_segments():
            gap = distances(trial.planes, (a.s+b.s)/2,
                            ((a.x+b.x)/2, (a.z+b.z)/2), (0, 0), (0, 0))
            self.assertAlmostEqual(max(gap), 0., places=7)

    def test_holes_are_independent_and_latched(self):
        trial = SealTrial(SealConfig(5.5, 65, 0, True, True), self.folder)
        args = (WALL_START, (WALL.x-.005, 0, WALL.z+.3), (0, 0, 1), (-0., 1, 0))
        trial.prepare(.001, WALL_START)
        self.assertEqual(trial.chamber(0, *args, True, 0., .001, True), (6000., 1.))
        trial.prepare(.001, LEAK_START)
        self.assertAlmostEqual(trial.chamber(0, *args, True, 0., .001, True)[0], pressure(65))
        self.assertEqual(trial.chamber(1, *args, True, 0., .001, True), (6000., 1.))
        trial.prepare(.001, WALL_START)
        self.assertTrue(trial.opened)
        self.assertEqual(trial.chamber(0, *args, False, 5000., .001, True), (0., 0.))
        self.assertEqual(trial.chamber(1, *args, True, 5000., .001, False)[0], 0.)

    def test_wall_only_requires_hold_and_sufficient_grip(self):
        p = Policy(wall_only=True, finish_at_wall=True)
        p.update(state(0, WALL_START, 90))
        p.update(state(1, GOAL, 90))
        self.assertEqual(p.phase, "HOLD")
        self.assertEqual(p.update(state(5.9, GOAL, 90))["phase"], "HOLD")
        self.assertEqual(p.update(state(6., GOAL, 90, ratio=1.9))["phase"], "HOLD")
        self.assertEqual(p.update(state(7.1, GOAL, 90, ratio=1.9))["phase"], "FAIL")

    def test_start_slip_and_log(self):
        tr = SealTrial(SealConfig(wall_only=True), self.folder)
        with contextlib.redirect_stdout(io.StringIO()):
            for i in (0, 1):
                s = WALL_START-i*.1
                tr.prepare(.1, s)
                for j in (0, 1):
                    tr.chamber(j, s, (WALL.x-.005, 0, WALL.z+.3), (0, 0, 1),
                               (0, 1, 0), True, 0., .1, True)
                tr.record(state(i*.1, s, 90, .002, p_front=3., p_rear=3.,
                                effective_front=3., effective_rear=3., torque_left=0., torque_right=0.))
        report = json.loads(tr.path.with_suffix(".json").read_text())
        self.assertEqual(report["reason"], "WALL_START_SLIP")
        self.assertTrue(report["slid_over_8cm"])
        with tr.path.open() as f:
            self.assertEqual(len(list(csv.DictReader(f))), 2)


if __name__ == "__main__":
    unittest.main(verbosity=2)
