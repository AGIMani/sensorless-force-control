"""Independent thumb motion and measured arrival without a current model."""
import sys
import unittest
from pathlib import Path
from unittest.mock import patch
sys.path.insert(0, str(Path(__file__).resolve().parents[1]/"src"))
from a3_collision_motion import ThumbOppositionPlan
from a3_motion import IDS, default_recipe


class ThumbMotionTests(unittest.TestCase):
    def setUp(self):
        self.t = 0.
        clock = patch("a3_collision_motion.time.perf_counter", side_effect=lambda: 100+self.t)
        clock.start()
        self.addCleanup(clock.stop)
        self.current = dict.fromkeys(IDS, 2.)
        self.current.update(MIT0=-7., MIT1=3.)
        self.actual = dict(self.current)
        self.missing = set()
        self.plan = self.make_plan({"MIT0":-13., "MIT1":12.})

    def make_plan(self, targets):
        recipe = default_recipe()
        for mid, goal in targets.items():
            recipe["motors"][mid].update(selected=True, start=self.current[mid], end=goal)
        return ThumbOppositionPlan(recipe, self.current, self.measured)

    def measured(self, mids):
        return {mid:(self.actual[mid], self.stamp) for mid in mids if mid not in self.missing}

    def advance(self, t, follow=True, new_frame=True):
        self.t = t
        if new_frame:
            self.stamp = 100+t
        if follow:
            self.actual.update(self.plan.last_sent)
        values, context = self.plan.evaluate(t)
        self.assertEqual(context["phase"], self.plan.phase)
        for mid in set(IDS)-set(self.plan.selected):
            self.assertEqual(values[mid], self.current[mid])
        self.plan.sent(values)
        return values

    def test_only_selected_thumb_rotates_then_stops_after_measured_arrival(self):
        self.assertEqual(self.advance(0), self.current)
        halfway = self.advance(self.plan.approach_s/2)
        self.assertLess(halfway["MIT0"], -7.)
        self.assertGreater(halfway["MIT1"], 3.)
        end = self.plan.approach_s+.001
        self.advance(end)
        self.advance(end+.02)
        self.assertEqual(self.plan.phase, "opposing")
        final = self.advance(end+.14)
        self.assertEqual(self.plan.phase, "complete")
        self.assertEqual((final["MIT0"],final["MIT1"]),(-13.,12.))
        self.assertEqual(self.advance(end+20),final)

    def test_stalled_or_repeated_feedback_cannot_report_complete(self):
        self.advance(0)
        end = self.plan.approach_s+.001
        self.advance(end)
        self.advance(end+.02)
        self.advance(end+.2,new_frame=False)
        self.assertEqual(self.plan.phase,"opposing")
        self.actual["MIT1"]=3.
        final=self.advance(end+3.1,follow=False)
        self.assertEqual(self.plan.phase,"paused")
        self.assertEqual(final["MIT1"],3.)
        self.assertEqual(self.advance(end+4),final)

    def test_telemetry_loss_stops_progress_without_auto_restart(self):
        self.plan=self.make_plan({"MIT0":20.})
        self.advance(0)
        last=self.advance(.2)
        self.missing.add("MIT0")
        self.assertEqual(self.advance(.3),last)
        self.assertEqual(self.plan.phase,"paused")
        self.missing.clear()
        self.assertEqual(self.advance(8.),last)

    def test_invalid_axis_or_angle_and_already_at_target(self):
        for targets in ({},{"S13":5.},{"MIT1":181.},{"MIT0":float("nan")}):
            with self.subTest(targets=targets),self.assertRaises(ValueError):
                self.make_plan(targets)
        self.plan=self.make_plan({"MIT1":3.})
        self.advance(0)
        self.advance(.02)
        self.advance(.14)
        self.assertEqual(self.plan.phase,"complete")
