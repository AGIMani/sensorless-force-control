"""Time and direction edge cases for the independent position guard."""
import sys
import unittest
from pathlib import Path
from types import SimpleNamespace
sys.path.insert(0,str(Path(__file__).resolve().parents[1]/"src"))
from a3_collision_detector import CollisionStream
from a3_position_guard import AxisGuard


class PositionProtection(unittest.TestCase):
    def test_only_regulated_grasp_joints_skip_stall_after_confirmed_contact(self):
        def run(mid, contact=True, graded=True, releasing=False, initial_lag=0.):
            base=SimpleNamespace(_self_motor_record=None)
            stream=CollisionStream(base,{}, {})
            stream.configure_position({"index":[mid]}, {mid:0.}, {mid:8.}, {})
            stream.detectors["index"]=SimpleNamespace(hit={"reason":"MCP"} if contact else None)
            stream.grasp_current_limit_ma=1500 if graded else None
            stream.release_frames=releasing
            direction=-1 if releasing else 1
            stream.guards["index"][mid].direction=direction
            motor=dict(valid=True,pos_actual=-4.,pos_ref=-4.,field_validity={"pos_actual":True,"pos_ref":True})
            for k in range(81):
                command=4.+direction*(initial_lag+k*.01)
                result=stream._position_states({mid:motor},k*.01,k,0,100+k*.01,{mid:command},True)
            return result["index"]["position_hit"]

        for mid in ("S13","S11"):
            self.assertIsNone(run(mid))
            for options in (dict(contact=False),dict(graded=False),dict(releasing=True)):
                self.assertEqual(run(mid,**options)["reason"],"位置停滞")
            self.assertEqual(run(mid,initial_lag=3.)["reason"],"跟随误差")
        self.assertEqual(run("S12")["reason"],"位置停滞")

    def test_stall_while_current_is_unavailable_and_lag_below_main_limit(self):
        guard = AxisGuard("S13", 0, 10)
        self.assertEqual(guard.position(-2,-2),2)
        hit = None
        for k in range(60):
            hit = guard.step(k*.01, 2+k*.015, 2)
            if hit:break
        self.assertEqual(hit["reason"],"位置停滞")
        self.assertLess(hit["error"],guard.limit)
        self.assertGreaterEqual(hit["source_s"],.3)

    def test_moving_motor_with_large_error_and_brief_transient(self):
        guard = AxisGuard("S12",0,10)
        for k in range(100):
            position = k*.03
            command = position + (2 if 10<=k<19 or k>=70 else .05)
            hit = guard.step(k*.01,command,position)
            if k<85:self.assertIsNone(hit)
        self.assertEqual(hit["reason"],"跟随误差")

    def test_signed_rotation_and_reset_on_feedback_gap(self):
        guard = AxisGuard("S15",4,-8)
        self.assertEqual(guard.position(-2,3),-2)
        for k in range(25):self.assertIsNone(guard.step(k*.01,4-k*.1,4))
        guard.reset()
        for k in range(25):self.assertIsNone(guard.step(1+k*.01,1.5-k*.1,4))
        for k in range(25,40):hit=guard.step(1+k*.01,1.5-k*.1,4)
        self.assertTrue(hit["safety"])
        self.assertEqual(hit["unit"],"°")

    def test_stationary_command_and_following_motion(self):
        guard = AxisGuard("S13",0,10)
        for k in range(100):
            self.assertIsNone(guard.step(k*.01,2,1.5))
        for k in range(100):
            self.assertIsNone(guard.step(1+k*.01,2+k*.01,1.5+k*.01))

    def test_repeated_frames_and_invalid_selected_position_interrupt(self):
        for duplicate in (True,False):
            base=type('Base',(),{'_self_motor_record':None})
            stream=CollisionStream(base,{},{})
            stream.configure_position({'index':['S13']},{'S13':0},{'S13':10},{})
            motor=dict(valid=True,pos_actual=-1.,pos_ref=-1.,field_validity={'pos_actual':True,'pos_ref':True})
            with self.assertRaisesRegex(ValueError,'遥测序号' if duplicate else '位置反馈失效'):
                for k in range(50):
                    motor['valid']=duplicate or k<3
                    seq=1 if duplicate else k
                    stream._position_states({'S13':motor},seq*.01,seq,0,100+k*.01,{'S13':1.},True)
