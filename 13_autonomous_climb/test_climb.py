"""Offline contracts; synthetic telemetry, NOT a Gazebo physics trial."""
import math
import unittest
import xml.etree.ElementTree as ET
from physics import *
from policy import Policy
from generate import generate, ROOT

def state(t=0,s=START,theta=0,ratio=3.,**overrides):
    a=dict(t=t,s=s,theta=theta,body_pitch=theta,y=0.,attached=True,
           ratio=ratio,quality_front=1.,quality_rear=1.,
           p_front=5000.,p_rear=5000.,v=0.)
    a.update(overrides)
    return a

class ClimbTests(unittest.TestCase):
    def test_budget(self):
        self.assertAlmostEqual(TORQUE,3.332)
        self.assertGreater(limits(math.pi/2,5000,5000)["safety_ratio"],2)
        self.assertLess(limits(math.pi/2,5000,0)["safety_ratio"],2)
        self.assertLess(limits(math.pi/2,5000,5000,.3)["safety_ratio"],2)
        self.assertLess(MOTOR_SAFETY*limits(math.pi/2,5000,5000)["axle_required"],TORQUE)
    def test_course(self):
        self.assertEqual(COURSE[0].theta,0)
        self.assertAlmostEqual(COURSE[-1].theta,math.pi/2)
        for a,b in zip(COURSE,COURSE[1:]):
            self.assertLessEqual(b.s-a.s,.02501)
            self.assertGreaterEqual(b.x+1e-10,a.x)
            self.assertGreaterEqual(b.z+1e-10,a.z)
        for p in COURSE[::30]:
            s,theta,gap,inside=project(p.x-.005*math.sin(p.theta),0,p.z+.005*math.cos(p.theta))
            self.assertAlmostEqual(gap,.005,places=4)
            self.assertTrue(inside)
        self.assertFalse(project(-2,0,.01)[3])
        self.assertFalse(project(0,1,.01)[3])
        self.assertEqual(seal_quality(.03,1,True),0)
        self.assertEqual(seal_quality(.005,.5,True),0)
    def test_world_contract(self):
        root=ET.parse(generate()).getroot()
        m=root.find("world/model[@name='vacuum_climb']")
        old=ET.parse(ROOT/'src/vacuum_cad_description/model.sdf').getroot().find("model")
        self.assertEqual(len(m.findall("link")),len(old.findall("link")))
        self.assertEqual(len(m.findall("joint")),len(old.findall("joint")))
        self.assertEqual([v.findtext("geometry/mesh/uri") for v in m.findall(".//visual")],
                         [v.findtext("geometry/mesh/uri") for v in old.findall(".//visual")])
        self.assertEqual(len(m.findall(".//collision[@name='rolling_track_envelope']")),4)
        self.assertEqual(len(m.findall("plugin")),1)
        self.assertEqual(root.findtext("world/gravity"),"0 0 -9.81")
        for j in m.findall("joint[@type='revolute']"):
            self.assertAlmostEqual(float(j.findtext("axis/limit/effort")),TORQUE)
    def test_dart_compatible_course(self):
        root=ET.parse(generate()).getroot()
        course=root.find("world/model[@name='incline_course']/link")
        collisions=course.findall('collision')
        visuals=course.findall('visual')
        self.assertGreater(len(collisions),4)
        self.assertLess(len(collisions),150)
        self.assertEqual(len(collisions),len(visuals))
        self.assertFalse(root.findall(".//mimic"))
        for c,v in zip(collisions,visuals):
            self.assertEqual(c.findtext('pose'),v.findtext('pose'))
            self.assertEqual(c.findtext('geometry/box/size'),v.findtext('geometry/box/size'))
            self.assertTrue(all(float(x)>0 for x in c.findtext('geometry/box/size').split()))
            self.assertIsNone(c.find('geometry/mesh'))
        from generate import course_segments
        segments=list(course_segments())
        self.assertEqual(segments[0][0],COURSE[0])
        self.assertEqual(segments[-1][1],COURSE[-1])
        for (a,b),(c,d) in zip(segments,segments[1:]):
            self.assertEqual(b,c)
            if abs(a.theta-b.theta)>1e-10:
                self.assertLessEqual(b.s-a.s,.07501)

    def test_policy_complete(self):
        p=Policy(1)
        self.assertEqual(p.update(state())["phase"],"ASCEND")
        # Synthetic ordered samples; NOT a dynamic simulation.
        for t,s,angle in [(1,START+.1,0),(4,4,30),(7,7,60),(10,GOAL,90)]:
            p.update(state(t,s,angle))
        self.assertEqual(p.phase,"HOLD")
        p.update(state(15,GOAL,90))
        self.assertEqual(p.phase,"DESCEND")
        p.update(state(20,START))
        self.assertEqual(p.phase,"BOTTOM")
        p.update(state(22,START))
        self.assertEqual(p.phase,"DONE")
        self.assertEqual(p.completed,1)
    def test_fault(self):
        p=Policy(fault="rear")
        p.update(state())
        a=p.update(state(2,9,85))
        self.assertEqual(a["p_rear"],0)
        a=p.update(state(3,9,85,ratio=1.1))
        self.assertEqual(a["v"],0)
        a=p.update(state(4.1,9,85,ratio=1.1))
        self.assertEqual(a["phase"],"FAIL")
        self.assertEqual(a["p_front"],5000)
        self.assertEqual(p.update(state(5,8,80))["p_rear"],0)
    def test_no_progress(self):
        p=Policy()
        p.update(state())
        self.assertEqual(p.update(state(9))["phase"],"FAIL")
    def test_surface_lost(self):
        p=Policy()
        p.update(state())
        self.assertEqual(p.update(state(1,attached=False))["phase"],"FAIL")
    def test_hold_slip(self):
        p=Policy()
        p.update(state())
        for t,s,angle in [(1,1,0),(2,4,30),(3,7,60),(4,GOAL,90)]:
            p.update(state(t,s,angle))
        self.assertEqual(p.update(state(5,GOAL-.1,90))["phase"],"FAIL")

if __name__=='__main__': unittest.main(verbosity=2)
