"""Contact signal orientation, continuity and single-stroke sender regressions."""
import sys
import time
import unittest
from pathlib import Path
sys.path.insert(0,str(Path(__file__).resolve().parents[1]/"src"))
from a3_collision_detector import FingerDetector, validate_profile, threshold
from a3_collision_motion import CollisionPlan
from a3_motion import IDS, default_recipe


class Fixed:
    finger="index"
    bundle={"motor_ids":["S13","S12","S11"]}
    p_min, p_max = [-10.]*3, [0.]*3
    t_min, t_max = [20.]*3, [45.]*3
    def predict(self,p,t):
        return dict(iq_raw=[-100]*3,within_position_support=all(-10<=x<=0 for x in p),
                    within_temperature_range=all(20<=x<=45 for x in t))

def profile():
    row=dict(position_mm=[-10.,0.],high_iq_raw=[100.,100.])
    return dict(tau_s=.02,hold_s=.06,max_gap_s=.03,assist=.65,tables={"S13":row,"S11":row})

def data(mcp=-210,dip=-100,position=-3):
    return {m:dict(pos_actual=position,temperature_c=35.,iq_meas=v,valid=True,
                   field_validity=dict(pos_actual=True,temperature_c=True,iq_meas=v is not None))
            for m,v in zip(Fixed.bundle["motor_ids"],(mcp,-100,dip))}

class Signal(unittest.TestCase):
    def test_thumb_pip_assist_and_mcp_only_profile(self):
        class Thumb(Fixed):
            finger="thumb"
            bundle={"motor_ids":["S16","S17"]}
        row=dict(position_mm=[-10.,0.],high_iq_raw=[100.,100.])
        for distal_table,mcp,pip,reason in (
            (True,-170,-210,"MCP+PIP"), (True,-150,-500,None),
            (True,-170,None,None), (True,-210,None,"MCP"),
            (False,-170,-500,None), (False,-210,-100,"MCP")):
            tables={"S17":row}
            if distal_table:
                tables["S16"]=row
            det=FingerDetector(Thumb(),dict(profile(),tables=tables))
            record=data(mcp=mcp,dip=pip)
            for i in range(7):
                state=det.step({"S16":record["S11"],"S17":record["S13"]},i*.01,i,0)
            self.assertEqual(state["hit"] and state["hit"]["reason"],reason)

    def test_sign_threshold_and_pair(self):
        for a,b,expected in ((-200,-100,None),(-99,-500,None),(-170,-210,"MCP+DIP"),(-210,None,"MCP")):
            engine=FingerDetector(Fixed(),profile())
            for idx in range(7):out=engine.step(data(a,b),idx*.01,idx,0)
            self.assertEqual(out["hit"] and out["hit"]["reason"],expected)
    def test_gap_support_and_latch(self):
        for interruption in ("sequence","epoch","time","temperature","current","position","disarm"):
            e=FingerDetector(Fixed(),profile())
            for i in range(6):e.step(data(),i*.01,i,0)
            r=data()
            if interruption=="temperature":r["S12"]["temperature_c"]=175
            if interruption=="current":r["S13"]["iq_meas"]=None
            if interruption=="position":r["S11"]["pos_actual"]=-20
            e.step(r,.12 if interruption=="time" else .06,15 if interruption=="sequence" else 6,
                   1 if interruption=="epoch" else 0,interruption!="disarm")
            self.assertIsNone(e.hit)
            for i in range(7,15):e.step(data(),i*.01,i,0)
            self.assertIsNotNone(e.hit)
            hit=e.hit
            self.assertIs(e.step(data(-80),.16,16,0)["hit"],hit)
    def test_threshold_bounds_and_gain(self):
        p=profile();p["tables"]["S11"]=dict(position_mm=[-5,0],high_iq_raw=[50,100],multiplier=2)
        r=validate_profile("index",p)["tables"]["S11"]
        self.assertEqual(threshold(r,-2.5),150)
        self.assertEqual(threshold(r,-6),100)
        self.assertEqual(threshold(r,0.2),200)
        p["tables"]["S11"]["position_mm"]=[0,0]
        with self.assertRaises(ValueError):validate_profile("index",p)

    def test_extrapolation_keeps_filter_confirmation_and_hit(self):
        for scenario in ("temperature", "posture", "endpoint", "combined"):
            engine=FingerDetector(Fixed(),profile())
            for i in range(7):
                frame=data(mcp=-222)
                if i>=3:
                    if scenario in ("temperature","combined"):frame["S12"]["temperature_c"]=46.
                    if scenario=="posture":frame["S12"]["pos_actual"]=-11.
                    if scenario in ("endpoint","combined"):frame["S13"]["pos_actual"]=.04
                state=engine.step(frame,i*.01,i,0)
                if i < 6:self.assertIsNone(state["hit"])
            self.assertIsNotNone(state["hit"],scenario)
            self.assertEqual(state["unknown"],0)
            self.assertEqual(state["extrapolated"],4)
            self.assertTrue(state["hit"]["notices"])
            self.assertEqual(state["readings"]["S13"]["endpoint"],scenario in ("endpoint","combined"))

    def test_external_coverage_does_not_create_contact_and_gaps_reset_time(self):
        engine=FingerDetector(Fixed(),profile())
        for i in range(12):
            frame=data(mcp=-100)
            frame["S12"]["temperature_c"]=50.
            state=engine.step(frame,i*.01,i,0)
        self.assertIsNone(state["hit"])
        self.assertEqual(state["extrapolated"],12)
        self.assertIn("温度外推",state["status"])
        self.assertIn("S12",state["coverage_detail"])
        for i in range(12,18):
            frame["S13"]["iq_meas"]=-300.
            state=engine.step(frame,i*.01,i,0)
        state=engine.step(frame,.19,19,0)
        self.assertIsNone(state["hit"])
        for i in range(20,26):state=engine.step(frame,i*.01,i,0)
        self.assertIsNotNone(state["hit"])

    def test_stalled_joint_off_nominal_path_from_first_frame(self):
        class Coupled(Fixed):
            distance_threshold=.075
            def predict(self,p,t):
                result=super().predict(p,t)
                distance=abs(p[0]-p[1])/10.
                result.update(within_position_support=distance<=self.distance_threshold,
                              position_support_distance=distance)
                return result
        engine=FingerDetector(Coupled(),profile())
        frame=data(mcp=-180,dip=-220)
        frame["S12"]["pos_actual"]=-1.
        for i in range(7):
            result=engine.step(frame,i*.01,i,0)
        self.assertEqual(result["hit"]["reason"],"MCP+DIP")
        self.assertEqual(result["extrapolated"],7)
        self.assertEqual(result["coverage"],"姿态外推")
        self.assertIn("0.200",result["coverage_detail"])
        self.assertEqual(result["covered"],0)
        self.assertEqual(result["unknown"],0)

class Stream:
    def __init__(self):
        self.grasp_current_limit_ma=None
        self.states={f:{"ready":True,"hit":None} for f in ("index","middle")}
        self.stale=False
        self.closed=False
        self.opened=None
    def configure_position(self,fingers,start,end,polarities):
        self.fingers=fingers
        for f,mids in fingers.items():
            self.states[f].update(positions={m:start[m] for m in mids},position_ready=True,lag_pending=False)
    def record_command(self,values):
        if self.opened is None:self.opened=time.perf_counter()
        for f,mids in self.fingers.items():
            self.states[f]["positions"]={m:values[m] for m in mids}
    def close_window(self):self.closed=True
    def arm_finger_return(self,f,origin,targets):
        self.states[f]["finger_releasing"]=True
        self.states[f]["position_hit"]=None
    def snapshot(self):return (time.perf_counter()-int(self.stale), self.states, None)

class Motion(unittest.TestCase):
    def plan(self,stop):
        current=dict.fromkeys(IDS,0.)
        current.update(S13=1.,S12=2.,S10=.5,S07=4.)
        recipe=default_recipe()
        for mid in ("S13","S12","S10"):
            recipe["motors"][mid].update(start=current[mid],end=9.,selected=True)
        return CollisionPlan(recipe,current,Stream(),stop)
    def test_two_behaviors_manual_return_and_other_finger(self):
        for stop in (True,False):
            p=self.plan(stop)
            def advance(t):
                values,context=p.evaluate(t)
                p.sent(values)
                return values
            self.assertEqual(advance(0),p.current)
            anchor=advance(p.close_s*.3)
            p.stream.states["index"]["hit"]={"reason":"MCP"}
            q=advance(p.close_s*.6)
            self.assertEqual((q["S13"],q["S12"])==(anchor["S13"],anchor["S12"]),stop)
            self.assertGreater(q["S10"],anchor["S10"])
            closed=advance(p.close_s)
            self.assertEqual(9,closed["S10"])
            self.assertEqual(anchor["S13"] if stop else 9,closed["S13"])
            self.assertEqual(p.phase,"closing")
            p.endpoint_sent-=.5
            self.assertEqual(advance(100),closed)
            self.assertEqual(p.phase,"closed")
            p.request_return()
            self.assertEqual(advance(101),closed)
            self.assertEqual(advance(101+p.return_s+1),p.current)
            self.assertEqual(p.phase,"returned")
    def test_missing_or_stale_input(self):
        p=self.plan(True)
        p.stream.stale=True
        self.assertEqual(p.evaluate(15)[0],p.current)
        self.assertEqual(p.phase,"waiting")
        p.stream.stale=False;p.evaluate(16)
        v,_=p.evaluate(17);p.sent(v)
        p.stream.stale=True
        hold=p.evaluate(18)[0];p.sent(hold)
        self.assertLessEqual(hold["S13"],v["S13"])
        self.assertEqual(p.phase,"paused")
        p.stream.stale=False
        self.assertEqual(p.evaluate(19)[0],hold)

    def test_auto_return_obstructed_keeps_other_finger_running(self):
        p=self.plan(True)
        p.auto_return=True
        def advance(t):
            q=p.evaluate(t)[0]
            p.sent(q)
            return q
        advance(0.)
        advance(2.)
        state=p.stream.states["index"]
        state["hit"]={"reason":"MCP"}
        start=advance(2.01)
        returning=advance(2.2)
        self.assertLess(returning["S13"],start["S13"])
        state["position_hit"]={"reason":"跟随误差","motor":"S13"}
        held=advance(2.3)
        self.assertIn("回位受阻",p.auto_status["index"])
        later=advance(2.6)
        self.assertEqual(later["S13"],held["S13"])
        self.assertGreater(later["S10"],held["S10"])
        self.assertFalse(p.auto_moves)

    def test_model_limit_only_stops_even_in_auto_return_mode(self):
        p=self.plan(True)
        p.auto_return=True
        p.sent(p.evaluate(0.)[0])
        state=p.stream.states["index"]
        state["position_hit"]={"reason":"超过模型行程","motor":"S12"}
        p.sent(p.evaluate(.1)[0])
        self.assertIn("index",p.holds)
        self.assertFalse(p.auto_moves)

    def test_stopped_return_uses_fresh_pose_and_original_selected_targets(self):
        p=self.plan(True)
        actual={**p.current,"S13":4.,"S12":3.,"S07":5.}
        stream=Stream()
        p.prepare_stopped_return(actual,stream,{})
        first,_=p.evaluate(0)
        self.assertEqual(first,actual)
        p.sent(first)
        end,_=p.evaluate(p.stopped_return.duration)
        self.assertEqual(end,{**p.current,"S07":5.})
        self.assertEqual(p.phase,"returning")
        stream.stale=True
        with self.assertRaisesRegex(RuntimeError,"回位遥测超时"):
            p.evaluate(p.stopped_return.duration+.1)
        stream.stale=False
        stream.states["index"]["position_hit"]={"motor":"S12","reason":"位置停滞"}
        with self.assertRaisesRegex(RuntimeError,"回位受阻.*S12"):
            p.evaluate(p.stopped_return.duration+.2)

    def test_position_backup_overrides_continue_and_pulls_target_to_feedback(self):
        p=self.plan(False)
        p.sent(p.evaluate(0)[0])
        p.sent(p.evaluate(p.close_s*.4)[0])
        state=p.stream.states['index']
        state.update(positions={'S13':2.8,'S12':2.3},position_hit={'reason':'位置停滞'})
        q,_=p.evaluate(p.close_s*.6)
        self.assertEqual((q['S13'],q['S12']),(2.8,2.3))
        self.assertGreater(q['S10'],p.last_sent['S10'])

if __name__=="__main__":unittest.main()
