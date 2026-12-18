"""Regression checks for the mA grasp loop on fresh, signed SELF telemetry."""
import sys
import unittest
from pathlib import Path
from unittest.mock import patch

sys.path.insert(0,str(Path(__file__).resolve().parents[1]/"src"))
from a3_collision_detector import LINEAR_IQ_MA_PER_COUNT
from a3_graded_grasp import ContactBaseline, GradedGraspPlan
from a3_motion import IDS,default_recipe


class Stream:
    def configure_position(self,*args):pass
    def close_window(self):pass
    def record_command(self,values):pass


class GraspTests(unittest.TestCase):
    def setUp(self):
        self.t=10.
        clock=patch("a3_graded_grasp.time.perf_counter",side_effect=lambda:self.t)
        clock.start()
        self.addCleanup(clock.stop)
        initial=dict.fromkeys(IDS,0.)
        recipe=default_recipe()
        recipe["motors"]["S13"].update(selected=True,start=0.,end=8.)
        self.stream=Stream()
        self.plan=GradedGraspPlan(recipe,initial,self.stream,{},100,20,1500,.75)
        self.plan.phase="closing"
        self.plan.start_at=0
        self.plan.last_sent["S13"]=4.
        self.plan.measured["S13"]=4.
        self.stamp=10.
        self.seq=0
        self.state=dict(ready=True,position_ready=True,grasp_ready=True,grasp_fault=None,detecting=True,
            position_hit=None,positions={"S13":4.},readings={},frame=(0,0,10.),
            hit={"readings":{"S13":{"residual":100.}}})
        self.stream.snapshot=lambda:(self.stamp,{"index":self.state},None)

    def sample(self,residual_ma,repeat=False,measured_ma=None,dip_ma=None):
        self.t+=.01
        if not repeat:
            self.stamp=self.t
            self.seq+=1
        self.state["frame"]=(0,self.seq,self.stamp)
        measured_ma = -residual_ma if measured_ma is None else measured_ma
        self.state["readings"]={"S13":dict(measured=measured_ma/LINEAR_IQ_MA_PER_COUNT,
            predicted=(residual_ma+measured_ma)/LINEAR_IQ_MA_PER_COUNT,residual=residual_ma/LINEAR_IQ_MA_PER_COUNT)}
        if dip_ma is not None:
            self.state["readings"]["S11"]=dict(predicted=0.,measured=-dip_ma/LINEAR_IQ_MA_PER_COUNT,
                                                residual=dip_ma/LINEAR_IQ_MA_PER_COUNT)
        q=self.plan.evaluate(self.t-10)[0]
        self.plan.sent(q)
        self.state["positions"]["S13"]=q["S13"]
        if "S11" in self.state["positions"]:
            self.state["positions"]["S11"]=q["S11"]
        return q["S13"]

    def settle(self, residual):
        for _ in range(120):
            q=self.sample(residual)
            if self.plan.regulators:
                return q
        self.fail("baseline did not settle")

    def test_contact_reference_once_and_bidirectional_position_correction(self):
        q=self.settle(137.4)
        self.assertAlmostEqual(self.plan.regulators["index"]["base"],137.4)
        for _ in range(60):forward=self.sample(137.4)
        self.assertGreater(forward,q)
        self.assertAlmostEqual(self.plan.detail["index"]["goal_ma"],237.4)
        self.assertEqual(self.sample(137.4,repeat=True),forward)
        self.assertLess(self.sample(310.),forward)
        self.plan.set_level(0)
        for _ in range(40):self.sample(137.4)
        self.assertAlmostEqual(self.plan.detail["index"]["target_ma"],137.4)
        self.assertEqual(self.plan.detail["index"]["status"],"稳定抓持")

    def test_persistent_low_residual_holds_at_travel_limit_and_can_unload(self):
        self.plan.window=.05
        self.sample(137.4)
        for _ in range(200):
            self.assertLessEqual(self.sample(0.),4.05)
        self.assertIn("闭合微调边界",self.plan.detail["index"]["status"])
        self.assertFalse(self.plan.locks)
        self.assertLess(self.sample(300.),4.05)

    def test_endpoint_and_tracking_limit_have_distinct_reasons(self):
        self.plan.nominal.end["S13"]=4.04
        for _ in range(180):
            self.sample(137.4)
        self.assertIn("闭合目标",self.plan.detail["index"]["status"])
        self.assertFalse(self.plan.locks)

    def test_stationary_contact_requires_current_response_for_more_preload(self):
        self.sample(137.4)
        self.plan.set_level(300)
        for i in range(330):
            self.state["positions"]["S13"]=4.
            q=self.sample(137.4 if i<190 else 200., measured_ma=-137.4)
            self.assertLessEqual(q,4.55+1e-9)
        self.assertAlmostEqual(q,4.55)
        self.assertIn("等待电流响应",self.plan.detail["index"]["status"])
        self.assertFalse(self.plan.locks)
        for _ in range(100):
            self.state["positions"]["S13"]=4.
            q=self.sample(220.)
        self.assertAlmostEqual(q,4.65)
        self.plan.set_level(0)
        for _ in range(140):
            self.state["positions"]["S13"]=4.
            q=self.sample(220.)
        self.assertLess(q,4.65)
        self.assertFalse(self.plan.locks)

    def test_rigid_contact_reaches_higher_grade_beyond_old_lead_then_releases_pressure(self):
        q=self.sample(137.4)
        for level in (200,50):
            self.plan.set_level(level)
            for _ in range(600):
                self.state["positions"]["S13"]=4.
                q=self.sample(137.4+300*(q-4.))
            self.assertFalse(self.plan.locks)
            self.assertEqual(self.plan.detail["index"]["status"],"稳定抓持")
            self.assertLess(abs(300*(q-4.)-level),self.plan.tolerance)
            if level==200:self.assertGreater(q,4.55)
            else:self.assertLess(q,4.25)

    def test_impact_and_moving_or_noisy_feedback_cannot_set_the_baseline(self):
        self.state["hit"]["readings"]["S13"]["residual"]=400/LINEAR_IQ_MA_PER_COUNT
        self.assertEqual(self.sample(400),4.)
        for i in range(150):
            self.state["positions"]["S13"]=4.+.4*(i%2)
            self.assertEqual(self.sample(150.),4.)
        self.assertIn("S13 位置", self.plan.detail["index"]["status"])
        for i in range(150):
            self.assertEqual(self.sample(150.+140*(i%2)),4.)
        self.assertFalse(self.plan.regulators)
        self.assertIn("MCP 残差",self.plan.detail["index"]["status"])
        self.plan.set_level(0)
        self.assertEqual(self.settle(150.),4.)
        self.assertAlmostEqual(self.plan.regulators["index"]["base"],150.)
        for level in (100,200,400,500,600,700,800,0):
            self.plan.set_level(level)
            self.sample(150.)
            self.assertAlmostEqual(self.plan.detail["index"]["goal_ma"],150.+level)

    def test_stationary_finger_with_periodic_noise_and_spikes_can_grasp(self):
        self.sample(500)
        for i in range(150):
            self.state["positions"]["S13"]=4.+(.16 if i%13==0 else .01*(i%3-1))
            self.sample(150.+(100 if i%13==0 else 13*(i%3-1)))
            if self.plan.regulators:break
            self.assertEqual(self.plan.last_sent["S13"],4.)
        self.assertAlmostEqual(self.plan.regulators["index"]["base"],150.)
        self.assertAlmostEqual(self.plan.detail["index"]["goal_ma"],250.)

    def test_drift_other_joint_and_repeated_or_discontinuous_samples(self):
        base=ContactBaseline(("S13","S12"))
        base.sent_at=0.
        for i in range(170):
            t=.2+i*.01
            self.assertIsNone(base.observe(t,(0,i,t),(4.,2.+.2*t),150.))
        self.assertIn("S12 位置漂移",base.message)
        for i in range(170):
            t=2+i*.01
            self.assertIsNone(base.observe(t,(0,200+i,t),(4.,2.),150.+80*t))
        self.assertIn("MCP 残差漂移",base.message)
        for i in range(30):
            self.assertIsNone(base.observe(5+i*.01,(1,i,i*.01),(4.,2.),150.))
        for i in range(100):
            self.assertIsNone(base.observe(5.29+i*.01,(1,29,.29),(4.,2.),150.))
        self.assertIsNone(base.observe(7.,(1,100,1.),(4.,2.),150.))
        self.assertEqual(len(base.samples),1)

    def test_position_fault_precedes_current_latch_and_stale_data_pauses(self):
        self.state["position_hit"]=dict(reason="跟随误差",motor="S13")
        self.sample(137.4)
        self.assertFalse(self.plan.regulators)
        self.t+=.3
        self.plan.evaluate(.3)
        self.assertEqual(self.plan.phase,"paused")
        self.assertIn("遥测超时",self.plan.reason)

    def test_invalid_levels_rejected(self):
        for value in (-1,800.01,float("nan"),float("inf"),""):
            with self.assertRaises(ValueError):self.plan.set_level(value)
        self.assertEqual(self.plan.level,100)

    def test_selected_index_dip_uses_own_baseline_band_and_bidirectional_target(self):
        recipe=default_recipe()
        for mid in ("S13","S11","S12"):
            recipe["motors"][mid].update(selected=True,start=0.,end=8.)
        self.plan=GradedGraspPlan(recipe,dict.fromkeys(IDS,0.),self.stream,{},200,20,1500,.75)
        self.plan.phase="closing"
        for mid in ("S13","S11","S12"):
            self.plan.last_sent[mid]=self.state["positions"][mid]=4.
        for i in range(200):
            self.sample(150.,dip_ma=30.+(8. if i%5==0 else 0.))
        detail=self.plan.detail["index"]
        dip=detail["dip"]
        self.assertAlmostEqual(dip["contact_ma"],30.)
        self.assertAlmostEqual(dip["tolerance_ma"],8.)
        self.assertAlmostEqual(dip["target_ma"],50.)
        self.assertAlmostEqual(detail["target_ma"],350.)
        before=self.plan.last_sent["S11"]
        self.assertGreater(before,4.)
        self.assertEqual(self.plan.last_sent["S12"],4.)
        self.plan.set_level(0)
        for _ in range(80):
            self.sample(150.,dip_ma=55.)
        self.assertAlmostEqual(self.plan.detail["index"]["dip"]["target_ma"],30.)
        self.assertLess(self.plan.last_sent["S11"],before)
        self.sample(150.)
        self.assertIn("S11",self.plan.locks["index"])
