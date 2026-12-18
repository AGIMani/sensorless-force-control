"""Offline checks; never open serial/TCP hardware."""
import ast
import importlib.util
import json
import math
import struct
import sys
import tempfile
import threading
import time
import unittest
from unittest.mock import patch
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1] / "src"
sys.path.insert(0, str(ROOT))
spec = importlib.util.spec_from_file_location("legacy_a3", ROOT / "A3_USB_Downlink.pyw")
base = importlib.util.module_from_spec(spec)
sys.modules[spec.name] = base
spec.loader.exec_module(base)
from a3_motion import IDS, MotionPlan, default_recipe, reciprocation_recipe, validate_recipe, save_recipe
from a3_metadata import default_mapping, urdf_info
from a3_capture import PassiveCapture, now, recover
from a3_extensions import extended_app, SerialTap, temperature_tier


def telemetry(seq=1, tick=10, mask=(1<<18)-1, pos=2.):
    payload = struct.pack("<HHII", seq, 3, tick, mask)
    payload += b"".join(struct.pack("<5fhh", 0., pos, 15., 20., 3., 10, 3200) for _ in range(18))
    for idx in range(2):
        raw = bytearray(20)
        raw[0], raw[1] = (0x05 + idx*4, 0x05)
        struct.pack_into("<IHHHI", raw, 2, 0x80000000, 0x8000, 0x8000, 240, 0)
        raw[16] = 4
        payload += raw
    return base.pack_aa55(2, payload)


class OfflineChecks(unittest.TestCase):
    def frequency_recipe(self):
        r = default_recipe()
        r.update(linear_mode="frequency", linear_frequency_hz=.5,
                 rotary_mode="frequency", rotary_frequency_hz=.25, duration_s=5)
        for mid, end in (("S00", 10), ("S02", 20), ("S06", -30), ("MIT0", 60)):
            r["motors"][mid].update(selected=True, end=end)
        return r

    def test_independent_group_frequencies(self):
        r = self.frequency_recipe()
        p = MotionPlan(r, {mid: 0.0 for mid in IDS})
        self.assertEqual(p.groups["linear"]["cycle_s"], 2)
        self.assertEqual(p.groups["rotary"]["cycle_s"], 4)
        self.assertAlmostEqual(p.groups["linear"]["peak_speed"], math.pi * 20 * .5)
        self.assertAlmostEqual(p.groups["rotary"]["peak_speed"], math.pi * 60 * .25)
        self.assertEqual(p.groups["linear"]["run_s"], 6)
        self.assertEqual(p.groups["rotary"]["run_s"], 8)
        self.assertEqual(p.run_s, 8)
        values, ctx = p.evaluate(p.approach_s + 1)
        for mid, value in (("S00", 10), ("S02", 20), ("S06", -15), ("MIT0", 30)):
            self.assertAlmostEqual(values[mid], value)
        self.assertEqual(ctx["targets"]["S00"], 0)
        self.assertEqual(ctx["targets"]["MIT0"], 60)
        values, _ = p.evaluate(p.approach_s + 2)
        self.assertAlmostEqual(values["S00"], 0)
        self.assertAlmostEqual(values["S06"], -30)
        self.assertAlmostEqual(values["MIT0"], 60)
        values, ctx = p.evaluate(p.approach_s + 7)
        self.assertEqual(values["S00"], 0)
        self.assertEqual(ctx["group_motion"]["linear"]["phase"], "complete")
        self.assertAlmostEqual(values["MIT0"], 30)
        self.assertEqual(p.evaluate(p.total_s + .001)[1]["phase"], "complete")
        for j in range(401):
            t = p.approach_s + j * .02
            a, _ = p.evaluate(t)
            b, _ = p.evaluate(t + 1e-5)
            self.assertEqual(a["S17"], 0)
            for mid, speed in (("S00", math.pi * 10 * .5), ("S02", math.pi * 20 * .5),
                               ("S06", math.pi * 30 * .25), ("MIT0", math.pi * 60 * .25)):
                self.assertLessEqual(abs(b[mid] - a[mid]) / 1e-5, speed + 1e-3)

    def test_frequency_recipe_compatibility(self):
        r = self.frequency_recipe()
        for group in ("linear", "rotary"):
            del r[group + "_mode"]
            del r[group + "_frequency_hz"]
        restored = validate_recipe(r)
        self.assertEqual(restored["linear_mode"], "speed")
        self.assertAlmostEqual(restored["linear_frequency_hz"], 2 / (math.pi * 20))
        self.assertAlmostEqual(restored["rotary_frequency_hz"], 10 / (math.pi * 60))
        self.assertEqual(validate_recipe(restored), restored)
        with tempfile.TemporaryDirectory() as td:
            path = Path(td) / "分组频率.json"
            save_recipe(path, self.frequency_recipe())
            loaded = validate_recipe(json.loads(path.read_text(encoding="utf-8")))
            self.assertEqual(loaded["linear_frequency_hz"], .5)
            self.assertEqual(loaded["rotary_frequency_hz"], .25)
            self.assertEqual(loaded["linear_mode"], "frequency")

    def test_frequency_single_repeat_and_approach(self):
        r = self.frequency_recipe()
        r.update(cyclic=False, duration_s=60)
        current = {mid: 0.0 for mid in IDS}
        current["S00"] = -.03  # Initial feedback outside the recipe range remains allowed.
        p = MotionPlan(r, current)
        self.assertEqual(p.evaluate(0)[0]["S00"], -.03)
        self.assertAlmostEqual(p.evaluate(p.approach_s)[0]["S00"], 0)
        self.assertEqual(p.groups["linear"]["run_s"], 2)
        self.assertEqual(p.groups["rotary"]["run_s"], 4)
        self.assertEqual(p.run_s, 4)
        self.assertEqual(p.evaluate(p.approach_s+3)[0]["S00"], 0)
        r.update(cyclic=True, duration_s=0)
        p = MotionPlan(r, current)
        self.assertTrue(math.isinf(p.run_s))
        self.assertNotEqual(p.evaluate(100)[1]["phase"], "complete")
        r = default_recipe()
        r.update(linear_mode="frequency", linear_frequency_hz=.5)
        r["motors"]["S00"].update(selected=True, start=5, end=5)
        p = MotionPlan(r, current)
        self.assertAlmostEqual(p.approach_s, 1)
        self.assertEqual(p.evaluate(p.approach_s)[0]["S00"], 5)
        self.assertEqual(p.evaluate(10)[1]["phase"], "complete")

    def test_motion_frequency_ui(self):
        app = extended_app(base.A3UsbApp, base)()
        app.withdraw()
        try:
            app._apply_motion_recipe(validate_recipe(self.frequency_recipe()))
            app.nb.select(app.tab_motion)
            # Only geometry/state is asserted; periodic device/UI timers never drain.
            app.update_idletasks()
            self.assertEqual(app.rec_linear_frequency.get(), "0.5")
            self.assertEqual(app.rec_rotary_frequency.get(), "0.25")
            self.assertAlmostEqual(float(app.rec_linear.get()), 2 * 20 * .5, places=7)
            self.assertEqual(str(app._motion_entries["linear"]["speed"].cget("state")), "readonly")
            self.assertEqual(str(app._motion_entries["linear"]["frequency_hz"].cget("state")), "normal")
            app.rec_rows["S02"]["selected"].set(False)
            app.update_idletasks()
            self.assertAlmostEqual(float(app.rec_linear.get()), 2 * 10 * .5, places=7)
            self.assertEqual(app._recipe()["linear_frequency_hz"], .5)
            app.rec_linear_mode.set("speed")
            app._motion_mode_changed("linear")
            app.rec_linear.set("2")
            app.update_idletasks()
            self.assertAlmostEqual(float(app.rec_linear_frequency.get()), 2 / (2 * 10), places=9)
            self.assertEqual(str(app._motion_entries["linear"]["frequency_hz"].cget("state")), "readonly")
            self.assertEqual(app._recipe()["rotary_frequency_hz"], .25)
            app._apply_motion_recipe(validate_recipe(self.frequency_recipe()))
            self.assertEqual(app._recipe(), reciprocation_recipe(self.frequency_recipe()))
        finally:
            app._on_close()

    def test_motion(self):
        r=default_recipe();r["motors"]["S00"]["selected"]=True
        r["motors"]["S00"]["start"]=2;r["motors"]["S00"]["end"]=8
        p=MotionPlan(r,{mid:2. for mid in IDS})
        self.assertEqual(p.evaluate(0)[0]["S00"],2.)
        self.assertAlmostEqual(p.evaluate(p.approach_s+p.cycle_s/2)[0]["S00"],8.)
        self.assertEqual(p.evaluate(p.total_s)[0]["S00"],2.)
        for j in range(300):
            t=p.approach_s+j*p.cycle_s/300
            a=p.evaluate(t)[0];b=p.evaluate(t+1e-5)[0]
            self.assertLessEqual(abs(b["S00"]-a["S00"])/1e-5,r["linear_speed"]+1e-3)
            self.assertEqual(a["MIT0"],2.)
        r["motors"]["S00"]["end"]=float('nan')
        with self.assertRaises(ValueError): validate_recipe(r)

    def test_capture_and_recovery(self):
        model=urdf_info(ROOT)
        with tempfile.TemporaryDirectory() as td:
            cap=PassiveCapture(base,default_mapping(model),model)
            cap.start(td,"test",{"motors":{},"test_context":{}},"offline_fake")
            frame=base.pack_hand_batch(1,[2.]*18,[50.,100.],[0.,0.],[0.,0.])
            cap.sent(frame,True,None,now(),now(),"offline_test",bytes_written=len(frame))
            cap.raw_receive(telemetry(65535,0xFFFFFFF0),*now())
            cap.sent(frame,False,"injected_error",now(),now(),"offline_test")
            time.sleep(.025)
            cap.raw_receive(telemetry(0,15),*now())
            time.sleep(.025)
            cap.raw_receive(telemetry(1,1,mask=0,pos=float('nan')),*now())
            cap.raw_receive(base.pack_aa55(3,struct.pack("<HhhH",1,2500,2600,24000)),*now())
            cap.raw_receive(base.pack_aa55(6,bytes([0,1,1,0,0,0,0,0])),*now())
            path,err=cap.stop()
            self.assertIsNone(err)
            result=json.loads(path.read_text(encoding='utf-8'))
            self.assertEqual(result['spec_revision'],'2026-09-30-r2')
            self.assertEqual(len(result['samples']),3)
            self.assertEqual(len(result['samples'][0]['motors']),20)
            self.assertEqual(result['samples'][0]['motors']['S00']['latest_sent_command_id'],result['samples'][1]['motors']['S00']['latest_sent_command_id'])
            self.assertFalse(result['samples'][2]['motors']['S00']['field_validity']['pos_actual'])
            self.assertIsNone(result['samples'][2]['motors']['S00']['pos_actual'])
            self.assertEqual(result['samples'][0]['segment_id'],result['samples'][1]['segment_id'])
            self.assertNotEqual(result['samples'][1]['segment_id'],result['samples'][2]['segment_id'])
            self.assertEqual(result['summary']['sample_count'],len(result['samples']))
            self.assertEqual(result['summary']['event_count'],len(result['events']))
            self.assertFalse(result['summary']['naming_compliant'])
            self.assertEqual(result['commands'][0]['wire_frame_hex'],frame.hex())
            stop=next(e for e in result['events'] if e['type']=='capture_stop')
            self.assertEqual(result['summary']['duration_s'],stop['t_s'])
            recovered=recover(cap.jsonl)
            self.assertEqual(len(json.loads(recovered.read_text(encoding='utf-8'))['samples']),3)

    def test_capture_50hz(self):
        model=urdf_info(ROOT)
        with tempfile.TemporaryDirectory() as td:
            cap=PassiveCapture(base,default_mapping(model),model)
            cap.start(td,'50hz',{},None)
            for i in range(100):
                cap.raw_receive(telemetry(i,i*10),cap.origin+i*.01,time.time())
            path,error=cap.stop()
            self.assertIsNone(error)
            result=json.loads(path.read_text(encoding='utf-8'))
            self.assertEqual(len(result['samples']),50)
            self.assertEqual([s['seq'] for s in result['samples']],list(range(0,100,2)))
            self.assertEqual(result['summary']['telemetry_sampled_out_count'],50)
            self.assertEqual(result['summary']['source_seq_missing'],0)
            self.assertEqual(result['summary']['queue_dropped_count'],0)

    def test_capture_filters_before_queue(self):
        model = urdf_info(ROOT)
        with tempfile.TemporaryDirectory() as td:
            cap = PassiveCapture(base, default_mapping(model), model, queue_size=64)
            gate = threading.Event()
            writer = cap._writer
            def delayed_writer():
                gate.wait(2)
                writer()
            cap._writer = delayed_writer
            cap.start(td, 'prequeue', {}, None)
            try:
                for i in range(100):
                    cap.raw_receive(telemetry(i, i*10), cap.origin+i*.01, time.time())
                    cap.note_parameter({}, 'unchanged')
                self.assertEqual(cap._q.qsize(), 52)  # 50 frames and two initial MIT status edges.
                self.assertEqual(cap.dropped, 0)
            finally:
                gate.set()
            path, error = cap.stop()
            self.assertIsNone(error)
            result = json.loads(path.read_text(encoding='utf-8'))
            self.assertEqual(len(result['samples']), 50)
            self.assertEqual(result['summary']['parameter_count'], 1)
            self.assertLess(cap.jsonl.stat().st_size/50, 25000)
            self.assertIn('record_defaults', result)

    def test_tx_queue_drop_does_not_break_rx_framing(self):
        model = urdf_info(ROOT)
        with tempfile.TemporaryDirectory() as td:
            cap = PassiveCapture(base, default_mapping(model), model, queue_size=2)
            gate = threading.Event()
            writer = cap._writer
            def delayed_writer():
                gate.wait(2)
                writer()
            cap._writer = delayed_writer
            cap.start(td, 'tx_drop', {}, None)
            try:
                frame = base.pack_hand_batch(1, [0.]*18, [0.,0.], [0.,0.], [0.,0.])
                cap.sent(frame, True, None, now(), now(), 'offline')
                cap.sent(frame, True, None, now(), now(), 'offline')
                cap.sent(frame, True, None, now(), now(), 'offline')
                payload = bytearray(telemetry()[6:-2])
                struct.pack_into('<H', payload, 2, 0)
                wire = base.pack_aa55(2, payload)
                cap.raw_receive(wire[:100], *now())
                self.assertEqual(cap.drop_counts['tx'], 1)
            finally:
                gate.set()
            deadline = time.monotonic()+2
            while cap._q.qsize() and time.monotonic()<deadline:
                time.sleep(.005)
            cap.raw_receive(wire[100:], *now())
            path, error = cap.stop()
            self.assertIsNone(error)
            result = json.loads(path.read_text(encoding='utf-8'))
            self.assertEqual(len(result['samples']), 1)
            self.assertEqual(result['summary']['parse_error_count'], 0)
            self.assertFalse(any(e['type']=='recording_gap' for e in result['events']))

    def test_float_angle_is_not_open_spin(self):
        raw = bytearray(struct.pack('<5fhh', 1., 2., 3., 4., 5., 10, 8500))
        raw[0] = 1  # A valid normal angle whose low byte matches a state code.
        self.assertFalse(base.slot_is_open_spin(raw))
        result = base._self_motor_record(bytes(raw), True, None)
        self.assertEqual(result['temperature_c'], 85.)
        self.assertTrue(result['field_validity']['temperature_c'])
        angle = struct.unpack_from('<f', raw)[0]
        self.assertTrue(base.decode_homing_or_theta(angle).startswith('θ='))
        raw[:4] = bytes((1, 100, 0, 0))
        struct.pack_into('<f', raw, 20, .5)
        self.assertTrue(base.slot_is_open_spin(raw))
        self.assertIsNone(base._self_motor_record(bytes(raw), True, None)['temperature_c'])

    def test_empty_capture(self):
        model=urdf_info(ROOT)
        with tempfile.TemporaryDirectory() as td:
            cap=PassiveCapture(base,default_mapping(model),model);cap.start(td,'empty',{},None)
            path,err=cap.stop();self.assertIsNone(err)
            summary=json.loads(path.read_text(encoding='utf-8'))['summary']
            self.assertEqual(summary['sample_count'],0);self.assertIsNone(summary['actual_sample_hz'])

    def test_original_packet_functions_unchanged(self):
        # The UI/controller intentionally evolved after this snapshot. The
        # protected invariant is the wire codec, not equality of the entire app.
        import os
        baseline = Path(os.environ.get('A3_WIRE_BASELINE', ROOT.parent/'archive/backups/original_20261008_182705/A3_USB_Downlink.pyw'))
        if not baseline.is_file():
            self.skipTest('Wire baseline archive unavailable; set A3_WIRE_BASELINE to an independently saved baseline')
        before=ast.parse(baseline.read_text(encoding='utf-8'))
        after=ast.parse((ROOT/'A3_USB_Downlink.pyw').read_text(encoding='utf-8'))
        for tree in (before,after):
            protected = {'crc16_modbus', 'pack_aa55', 'pack_hand_batch', 'pack_hand_batch_into', 'pop_aa55_frames'}
            tree.body=[n for n in tree.body if isinstance(n,ast.FunctionDef) and n.name in protected]
            self.assertEqual({n.name for n in tree.body}, protected)
        self.assertEqual(ast.dump(before),ast.dump(after))

    def test_tk_pages_and_fake_io(self):
        app=extended_app(base.A3UsbApp,base)();app.withdraw()
        self.assertEqual(len(app.nb.tabs()),10)
        self.assertEqual(len(app.rec_rows),20)
        self.assertEqual(app._recipe()['rate_hz'],500)
        for tab in (app.tab_motion,app.tab_capture):
            app.nb.select(tab);app.update_idletasks()
        class FakeSerial:
            def __init__(self):self.frames=[]
            def write(self,data):self.frames.append(bytes(data));return len(data)
            def read(self,*args,**kwargs):return b''
        raw=FakeSerial();tap=SerialTap(raw,app)
        frame=base.pack_hand_batch(7,[2.]*18,[0.,0.],[0.,0.],[0.,0.])
        tap.write(frame);self.assertEqual(raw.frames,[frame]);self.assertEqual(app._last_wire_positions['S00'],2.)
        app._on_close()

    def test_temperature_monitor(self):
        app=extended_app(base.A3UsbApp,base)();app.withdraw()
        try:
            app.nb.select(app.tab_down)
            self.assertFalse(app._cap.active())
            def receive(temp):
                payload=bytearray(telemetry()[6:-2])
                struct.pack_into('<h',payload,12+17*24+22,temp)
                app._observe_receive(base.pack_aa55(2,payload))
            receive(8000)
            self.assertNotIn(17,app._hot_motors)
            receive(8001)
            self.assertEqual(app._hot_motors[17][0],80.01)
            app._temperature_tick()
            self.assertIn('CAN3 M2',app._temperature_tier_labels[80].cget('text'))
            for centi, expected in ((10000,80), (10001,100), (12000,100), (12001,120)):
                receive(centi)
                app._temperature_tick()
                self.assertEqual(temperature_tier(app._hot_motors[17][0])['threshold'], expected)
                self.assertIn('CAN3 M2',app._temperature_tier_labels[expected].cget('text'))
            receive(32767)
            self.assertIn(17,app._hot_motors)
            receive(8000)
            self.assertNotIn(17,app._hot_motors)
            self.assertIsNone(temperature_tier(80))
        finally:
            app._on_close()

    def test_start_only_requires_selected_feedback(self):
        app = extended_app(base.A3UsbApp, base)()
        app.withdraw()
        try:
            recipe = reciprocation_recipe()
            selected = ('S03', 'S04', 'S05', 'S07')
            for mid in selected:
                recipe['motors'][mid]['selected'] = True
            app._apply_motion_recipe(validate_recipe(recipe))
            app._client = object()  # No physical device.
            app._tap_client = lambda: None
            app._set_win_timer = lambda enabled: None
            plans = []
            app._motion_worker = lambda plan, client: plans.append(plan)
            app._snap_self = (7.,) + (0.,)*17
            app._snap_mit_pos = (-8., 6.)
            app._last_wire_positions = {'S01': 3., 'MIT1': 9.}
            mask = sum(1 << int(mid[1:]) for mid in selected)
            payload = bytearray(telemetry(mask=mask)[6:-2])
            struct.pack_into('<H', payload, 2, 0)  # No MIT feedback.
            app._observe_receive(base.pack_aa55(2, payload))
            with patch('a3_extensions.messagebox.showerror') as error:
                app._start_motion()
                self.assertFalse(error.called)
                app._motion_thread.join(timeout=1)
                self.assertEqual(len(plans), 1)
                plan = plans[0]
                self.assertEqual(plan.selected, list(selected))
                for mid, value in (('S00', 7.), ('S01', 3.), ('MIT0', -8.), ('MIT1', 9.)):
                    self.assertEqual(plan.current[mid], value)
                    self.assertEqual(plan.evaluate(plan.approach_s+1)[0][mid], value)
                # A missing selected motor still blocks startup.
                # A recent valid report survives a transient mask gap; expire
                # this axis first to exercise genuinely unavailable feedback.
                app._position_feedback['S05'] = (2., time.perf_counter()-1.01)
                struct.pack_into('<I', payload, 8, mask & ~(1 << 5))
                app._observe_receive(base.pack_aa55(2, payload))
                app._start_motion()
                self.assertTrue(error.called)
                self.assertIn('S05', error.call_args.args[1])
                self.assertEqual(len(plans), 1)
        finally:
            app._client = None
            app._on_close()


if __name__=='__main__':unittest.main(verbosity=2)
