"""Same-frame current display and the signal used by the collision detector."""
import struct
import unittest

from test_endurance import base, telemetry
from test_finger_collision import Fixed, profile
from a3_collision_detector import FingerDetector
from a3_collision_live import Current, display_motors, read_currents


INDEX = ("S13", "S12", "S11")
MIDDLE = ("S10", "S09", "S08")


def set_feedback(payload, motor, position, current, temperature=3500):
    offset = 12 + 24 * int(motor[1:])
    struct.pack_into("<5fhh", payload, offset, 0., position, current, 0., position, 0, temperature)


class CurrentDisplay(unittest.TestCase):
    def test_rows_follow_selected_fingers(self):
        self.assertEqual(display_motors(set()), INDEX + MIDDLE)
        self.assertEqual(display_motors({"S08", "S13"}), INDEX + MIDDLE)
        self.assertEqual(display_motors({"S09"}), MIDDLE)
        self.assertIn("MIT0", display_motors({"MIT0"}))

    def test_raw_sign_pip_and_filtered_signal(self):
        payload = bytearray(telemetry(pos=-3)[6:-2])
        model = Fixed()
        detector = FingerDetector(model, profile())
        for frame, mcp_iq in enumerate((-100, -240)):
            for mid, iq in zip(INDEX, (mcp_iq, -62, -103)):
                set_feedback(payload, mid, -3, iq)
            rows = read_currents(base, payload, INDEX, {"index": model})
            records = {}
            for mid in INDEX:
                off = 12 + 24 * int(mid[1:])
                records[mid] = base._self_motor_record(payload[off:off+24], True, None)
            gate = detector.step(records, frame / 100, frame, 0)
        self.assertEqual(rows["S13"], Current(-240., -100., 140., "有效", position=-3.))
        self.assertEqual(rows["S12"].difference, -38.)
        self.assertEqual(rows["S11"].difference, 3.)
        self.assertEqual(gate["readings"]["S13"]["predicted"], rows["S13"].predicted)
        self.assertGreater(gate["readings"]["S13"]["residual"], 0)
        self.assertLess(gate["readings"]["S13"]["residual"], rows["S13"].difference)

    def test_position_temperature_and_slot_order_from_one_packet(self):
        class Directional:
            def predict(self, pos, temp):
                return dict(iq_raw=[10*p + t for p,t in zip(pos,temp)],
                            within_position_support=True, within_temperature_range=True)
        payload = bytearray(telemetry()[6:-2])
        for mid, pos, temp, iq in zip(MIDDLE, (-3., -7., -2.), (3600, 3800, 3200), (50., -40., 10.)):
            set_feedback(payload, mid, pos, iq, temp)
        other = read_currents(base, payload, INDEX + MIDDLE, {"middle": Directional()})
        self.assertEqual([other[mid].position for mid in MIDDLE], [-3., -7., -2.])
        self.assertEqual([other[mid].predicted for mid in MIDDLE], [6., -32., 12.])
        self.assertEqual([other[mid].difference for mid in MIDDLE], [-44., 8., 2.])
        self.assertEqual(other["S13"], Current(15., None, None, "未加载该指模型", position=2.))

    def test_invalid_fields_do_not_substitute_old_or_zero_values(self):
        model = {"index": Fixed()}
        payload = bytearray(telemetry(pos=-3)[6:-2])
        set_feedback(payload, "S12", -3., float("nan"))
        rows = read_currents(base, payload, INDEX, model)
        self.assertEqual(rows["S12"], Current(None, -100., None, "实测缺失", position=-3.))
        self.assertIsNotNone(rows["S13"].difference)
        set_feedback(payload, "S12", -3., -110., base.MCU_TEMP_INVALID)
        rows = read_currents(base, payload, INDEX, model)
        self.assertEqual(rows["S12"], Current(-110., None, None, "模型输入缺失", position=-3.))
        self.assertTrue(all(row.predicted is None for row in rows.values()))
        set_feedback(payload, "S12", -13., -110.)
        extra = read_currents(base, payload, INDEX, model)["S12"]
        self.assertEqual(extra[:4], (-110., -100., 10., "位置外推"))
        self.assertIn("S12 -13.000 mm", extra.detail)
        struct.pack_into("<I", payload, 8, (1<<18)-1-(1<<12))
        rows = read_currents(base, payload, INDEX, model)
        self.assertIsNone(rows["S12"].measured)
        self.assertIsNone(rows["S12"].position)
        self.assertEqual(rows["S13"], Current(15., None, None, "模型输入缺失", position=-3.))

    def test_thumb_position_uses_current_feedback_without_a_model(self):
        payload = bytearray(telemetry()[6:-2])
        motors = ("S16", "S17")
        for p16, p17, expected_p16 in ((-2.125, -3.625, -2.125), (0., .25, 0.), (float("nan"), -8.75, None)):
            for mid, position in zip(motors, (p16, p17)):
                set_feedback(payload, mid, position, -80.)
                struct.pack_into("<f", payload, 12+24*int(mid[1:])+16, 9.)  # Different commanded position.
            rows = read_currents(base, payload, motors, {})
            self.assertEqual(rows["S16"].position, expected_p16)
            self.assertEqual(rows["S17"].position, p17)
            self.assertEqual(rows["S16"].measured, -80.)

    def test_unmodelled_rotary_currents(self):
        payload = bytearray(telemetry()[6:-2])
        struct.pack_into("<I", payload, 446, 0x80000000 + int(base.MIT_POS_COUNTS))
        rows = read_currents(base, payload, ("S07", "MIT0"), {})
        self.assertEqual(rows["S07"], Current(15., None, None, "无该轴模型", position=2.))
        expected = base._mit_motor_record(payload[444:464], True, None, 0)
        self.assertEqual(rows["MIT0"], Current(expected["iq_meas"], None, None, "无该轴模型",
                                              position=base.mit_motor_to_out(expected["pos_actual"])))
        absent = read_currents(base, payload[:444], ("MIT0",), {})["MIT0"]
        self.assertIsNone(absent.measured)
        self.assertIsNone(absent.position)

    def test_ring_dip_recorded_iq_drives_both_display_and_assisted_contact(self):
        class Ring(Fixed):
            finger = "ring"
            bundle = {"motor_ids": ["S05", "S04", "S03"]}

        model = Ring()
        mids = model.bundle["motor_ids"]
        config = profile()
        config["tables"] = dict(zip(("S05", "S03"), config["tables"].values()))
        detector = FingerDetector(model, config)
        payload = bytearray(telemetry(pos=-3)[6:-2])
        for mid, iq in zip(mids, (-178., -100., -225.)):
            set_feedback(payload, mid, -3, iq)
        dip_slot = 12 + 3*24
        struct.pack_into("<I", payload, dip_slot, 0x484c0001)
        records = {mid: base._self_motor_record(payload[12+24*int(mid[1:]):36+24*int(mid[1:])], True, None)
                   for mid in mids}
        self.assertFalse(records["S03"]["field_validity"]["iq_meas"])
        rows = read_currents(base, payload, mids, {"ring": model})
        self.assertEqual(rows["S03"].measured, -225.)
        self.assertEqual(rows["S03"].difference, 125.)
        for frame in range(7):
            gate = detector.step(records, frame/100, frame, 0)
        self.assertEqual(gate["hit"]["reason"], "MCP+DIP")
        self.assertEqual(gate["readings"]["S03"]["residual"], rows["S03"].difference)
        struct.pack_into("<I", payload, 8, (1<<18)-1-(1<<3))
        self.assertIsNone(read_currents(base, payload, mids, {"ring": model})["S03"].measured)
        struct.pack_into("<I", payload, 8, (1<<18)-1)
        struct.pack_into("<f", payload, dip_slot+8, float("nan"))
        self.assertIsNone(read_currents(base, payload, mids, {"ring": model})["S03"].measured)


if __name__ == "__main__":
    unittest.main()
