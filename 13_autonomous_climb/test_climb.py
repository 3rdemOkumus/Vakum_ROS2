"""Offline contracts; synthetic telemetry, NOT a Gazebo physics trial."""
import math
import unittest
import xml.etree.ElementTree as ET
from physics import *
from policy import Policy
from motor_control import MotorControl
from mission import Mission
from battery import Battery, MAX_INPUT_W, return_energy_wh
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
            self.assertAlmostEqual(float(j.findtext("axis/limit/effort")),2*TORQUE if "_rear_" in j.get("name") else TORQUE)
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

    def test_adaptive_pressure(self):
        targets=[pressure_targets(math.radians(a))[0] for a in (0,30,60,90)]
        self.assertEqual(targets[0],PRESSURE_MIN)
        self.assertTrue(all(a<b for a,b in zip(targets,targets[1:])))
        for deg,p in zip((0,30,60,90),targets):
            self.assertGreaterEqual(limits(math.radians(deg),p,p)["safety_ratio"],2.)
            self.assertLessEqual(p,PRESSURE)
        self.assertGreater(pressure_targets(math.pi/6,.8,1.)[0],targets[1])
        self.assertEqual(pressure_targets(math.pi/2,.2,1.)[0],PRESSURE)
        p=Policy(speed=.065)
        c=p.update(state(p_front=0,p_rear=0))
        self.assertEqual(c["phase"],"PRECHARGE")
        self.assertEqual(c["p_front"],PRESSURE_MIN)
        c=p.update(state(1,p_front=350,p_rear=350))
        self.assertEqual(c["phase"],"ASCEND")
        self.assertEqual(c["v"],.065)
        c=p.update(state(2,4,30))
        self.assertGreater(c["p_front"],1500)
    def test_belt_torque(self):
        self.assertEqual(belt_transfer(0,0,0,0),0.)
        self.assertGreater(belt_transfer(.1,0,1,0),0.)
        self.assertLess(belt_transfer(0,.1,0,1),0.)
        self.assertAlmostEqual(belt_transfer(math.pi,0,20,0),TORQUE)
        t=belt_transfer(.2,0,2,1)
        motor=1.5
        self.assertAlmostEqual((motor-t)+t,motor)
    def test_steering(self):
        self.assertEqual(wheel_targets(0,.2,.1),(0.,0.))
        l,r=wheel_targets(.06,.1,0)
        self.assertGreater(l,r)
        self.assertLessEqual(max(abs(l),abs(r)),V_MAX)
        l,r=wheel_targets(-.06,.1,0)
        self.assertLess(l,r)
    def test_rtf(self):
        r=ET.parse(generate(2.)).getroot()
        self.assertEqual(float(r.findtext("world/physics/real_time_factor")),2.)
        with self.assertRaises(ValueError): generate(6.)
        generate()
    def test_exact_projection(self):
        self.assertEqual(len(SPANS),7)
        for p in COURSE:
            x=p.x-.005*math.sin(p.theta)
            z=p.z+.005*math.cos(p.theta)
            s,theta,gap,inside=project(x,0,z)
            self.assertAlmostEqual(s,p.s,places=6)
            self.assertAlmostEqual(theta,p.theta,places=6)
            self.assertAlmostEqual(gap,.005,places=6)
            self.assertTrue(inside)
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
    def test_motor_rolling_surrogate(self):
        # Analytic rolling surrogate, NOT a Gazebo collision/traction trial.
        # Ramp 0->90°, allowing gravity feedforward to track the incline.
        m=MotorControl()
        v=0.
        dt=.001
        for i in range(18000):
            theta=math.pi/2*min(1,max(0,(i-2000)/10000))
            drag=12*(.07+.85*math.sin(theta))
            torque=m.update(.065,v,v/RADIUS,theta,drag,dt)
            self.assertLessEqual(abs(torque),TORQUE)
            v+=dt*(2*torque/RADIUS-MASS*G*math.sin(theta)-drag*math.tanh(v/.008))/MASS
        self.assertAlmostEqual(v,.065,places=3)
        self.assertEqual(m.update(.065,v,v/RADIUS,theta,drag,dt,False),0.)
    def test_motor_start_ramp(self):
        m=MotorControl()
        first=m.update(.065,0,0,0,.84,.001)
        self.assertGreater(first,0)
        self.assertLessEqual(first,MotorControl.SLEW*.001)
        self.assertLessEqual(m.update(.065,0,OMEGA+.1,0,.84,.001),0.)
    def test_steep_speed_and_margin(self):
        p=Policy(speed=.065)
        p.update(state())
        c=p.update(state(1,7.4,60,v=.039))
        self.assertAlmostEqual(c["v"],.039)
        self.assertGreater(c["p_front"],3602)
        self.assertLessEqual(c["p_front"],PRESSURE)
    def test_traction_recovery(self):
        p=Policy(speed=.065)
        p.update(state())
        # Replay the reported failure region with synthetic intervening samples.
        p.update(state(1,8.18,62.1,v=.039))
        p.update(state(1.2,8.20,62.3,v=.024,slip=.029))
        c=p.update(state(1.5,8.19,62.2,v=-.02,slip=.021))
        self.assertEqual(c["phase"],"RECOVER")
        self.assertEqual(c["v"],0.)
        self.assertEqual(c["p_front"],PRESSURE)
        self.assertEqual(c["retries"],1)
        c=p.update(state(3.1,8.14,61.5,v=.001))
        self.assertEqual(c["phase"],"ASCEND")
        self.assertEqual(c["v"],.025)
        self.assertEqual(c["p_front"],PRESSURE)
        c=p.update(state(4,8.8,70,v=.039))
        self.assertGreater(c["v"],.025)
        self.assertEqual(p.retries,1)
    def test_recovery_bounded(self):
        p=Policy()
        p.update(state())
        p.retries=2
        p.begin_recovery(state(2,8.2,62))
        self.assertEqual(p.reason,"TRACTION_RETRY_LIMIT")
        q=Policy()
        q.update(state())
        q.begin_recovery(state(2,8.2,62))
        c=q.update(state(3,7.99,60,v=-.04))
        self.assertEqual(c["phase"],"FAIL")
        self.assertEqual(q.reason,"RECOVERY_ROLLBACK")
    def test_battery_energy(self):
        b=Battery(6,100)
        self.assertAlmostEqual(b.capacity_wh,133.2)
        b.step(3600,(5000,5000),(TORQUE,TORQUE))
        self.assertTrue(b.empty)
        self.assertAlmostEqual(b.power_w,MAX_INPUT_W)
        b=Battery(6,100)
        b.step(60,(5000,0),(0,0))
        self.assertLess(b.soc,100.)
        self.assertAlmostEqual(b.fan_w,67.2)
        self.assertGreater(return_energy_wh(GOAL),return_energy_wh(START))
    def test_random_fault(self):
        a=Mission(fault_mode="random",seed=123)
        b=Mission(fault_mode="random",seed=123)
        self.assertIn(a.fault_side,("front","rear"))
        self.assertAlmostEqual(a.fault_angle,b.fault_angle)
        self.assertEqual(a.fault_side,b.fault_side)
        self.assertTrue(35<=a.fault_angle<=85)
        a.update(state())
        c=a.update(state(1,7,85))
        self.assertEqual(c["phase"],"FAULT_HOLD")
        self.assertEqual(c["p_"+a.fault_side],0)
    def test_single_chamber_try_and_retreat(self):
        m=Mission(fault_mode="rear",min_angle=85,max_angle=85)
        m.update(state())
        c=m.update(state(1,10.7,85))
        self.assertEqual(c["phase"],"FAULT_HOLD")
        self.assertEqual(c["p_rear"],0.)
        c=m.update(state(2.3,10.7,85,p_rear=0.,effective_rear=0.))
        self.assertEqual(c["phase"],"DEGRADED")
        self.assertGreater(c["v"],0.)
        self.assertEqual(c["p_front"],PRESSURE)
        m.update(state(3,10.7,85,p_rear=0.,slip=.03))
        c=m.update(state(3.4,10.7,85,p_rear=0.,slip=.03))
        self.assertEqual(c["phase"],"RETREAT")
        self.assertLess(c["v"],0.)
        c=m.update(state(4,START,0,p_rear=0.))
        self.assertEqual(c["phase"],"SAFE_RETURN")
        self.assertEqual(c["v"],0.)
    def test_double_manual_fault(self):
        m=Mission()
        m.update(state())
        m.inject("both")
        c=m.update(state(1,4,30))
        self.assertEqual(c["phase"],"EMERGENCY")
        self.assertEqual(c["v"],-V_MAX)
        self.assertEqual(c["p_front"],0.)
        self.assertEqual(c["p_rear"],0.)
        c=m.update(state(2,4,30,attached=False))
        self.assertEqual(c["phase"],"FAIL")
        self.assertEqual(c["v"],0.)
        self.assertEqual(m.reason,"SURFACE_LOST")
    def test_battery_return(self):
        m=Mission()
        m.update(state())
        c=m.update(state(1,4,30,battery_soc=24.,battery_wh=30.))
        self.assertEqual(c["phase"],"RETREAT")
        self.assertEqual(m.mission_reason,"BATTERY_RESERVE")
        c=m.update(state(2,START,0,battery_soc=22.,battery_wh=29.))
        self.assertEqual(c["phase"],"SAFE_RETURN")
        self.assertEqual(c["v"],0.)
    def test_battery_empty(self):
        m=Mission()
        c=m.update(state(battery_empty=True))
        self.assertEqual(c["phase"],"FAIL")
        self.assertEqual(c["p_front"],0.)
        self.assertEqual(c["v"],0.)
    def test_no_progress(self):
        p=Policy()
        p.update(state())
        c=p.update(state(9))
        self.assertEqual(c["phase"],"FAIL")
        self.assertEqual(c["v"],0.)
        self.assertEqual(c["p_front"],PRESSURE_MIN)
        self.assertEqual(c["p_rear"],PRESSURE_MIN)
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
