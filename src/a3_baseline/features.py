"""Strictly causal kinematics and labels; the model inputs never include current."""
from collections import deque
import math
from numbers import Real

import numpy as np

from .config import GROUPS, PreprocessConfig, feature_names


def finite(x):
    return isinstance(x, Real) and not isinstance(x, bool) and math.isfinite(x)


def deep_merge(base, override):
    result = dict(base)
    for key, value in override.items():
        result[key] = deep_merge(result[key], value) if isinstance(value, dict) and isinstance(result.get(key), dict) else value
    return result


def reading(record, field):
    value = record.get(field)
    valid = record.get("valid") is True and record.get("field_validity", {}).get(field) is True and finite(value)
    source = record.get("field_sources", {}).get(field, {}) or {}
    if source.get("fresh") is False:
        valid = False
    # -1 means unknown per-axis source age, not a claim of fresh sensor data.
    age = source.get("age_s")
    return (float(value) if valid else 0.0, bool(valid), float(age) if finite(age) and age >= 0 else -1.0)


class AxisHistory:
    def __init__(self, cfg):
        self.cfg = cfg
        self.history = deque(maxlen=cfg.derivative_points)
        self.direction = 0
        self.reversal_q = None
        self.reversal_t = None
        self.candidate = 0
        self.candidate_q = self.candidate_t = None
        self.hold_start = None

    def update(self, t, q):
        self.history.append((t, q))
        ready = len(self.history) >= self.cfg.derivative_points
        v = a = 0.0
        if ready:
            # Fit only the last five observations, evaluate at the newest one.
            h = np.asarray(self.history, dtype=np.float64)
            x = h[:, 0] - t
            design = np.column_stack((np.ones_like(x), x, x * x))
            coef = np.linalg.lstsq(design, h[:, 1] - q, rcond=None)[0]
            v, a = float(coef[1]), float(2 * coef[2])
        moving = ready and abs(v) >= self.cfg.direction_speed_mm_s
        sign = (1 if v > 0 else -1) if moving else 0
        if not moving:
            if self.hold_start is None:
                self.hold_start = t
            self.candidate = 0
        else:
            self.hold_start = None
            if sign != self.direction:
                if self.candidate != sign:
                    self.candidate, self.candidate_q, self.candidate_t = sign, q, t
                if t - self.candidate_t >= self.cfg.direction_confirm_s and abs(q - self.candidate_q) >= self.cfg.reversal_distance_mm:
                    self.direction = sign
                    self.reversal_q, self.reversal_t = self.candidate_q, self.candidate_t
                    self.candidate = 0
            else:
                self.candidate = 0
        hold = 0.0 if self.hold_start is None else max(0.0, t - self.hold_start)
        since = 0.0 if self.reversal_t is None else max(0.0, t - self.reversal_t)
        return v, a, ready, moving, hold, since


class FeatureBuilder:
    """One instance per finger and uninterrupted stream. Reset on a gap/invalid q.

    `source_s` is the unwrapped H7 clock in seconds. `host_s` and board.t_s are
    host receive times from the same capture origin. No current is read here.
    """
    def __init__(self, group, cfg=None):
        self.group, self.cfg = group, cfg or PreprocessConfig()
        self.spec = GROUPS[group]
        self.names = feature_names(group)
        self.reset()

    def reset(self):
        self.previous_t = self.segment_key = None
        self.count = 0
        self.axes = {mid: AxisHistory(self.cfg) for mid in self.spec["linear"] + self.spec["rotary"]}

    def step(self, source_s, host_s, motors, board=None, segment_key=None):
        if not finite(source_s) or not finite(host_s):
            self.reset()
            return None
        for mid in self.spec["linear"]:
            rec = motors.get(mid, {})
            state = rec.get("state", {}) or {}
            if not reading(rec, "pos_actual")[1] or state.get("enabled") is False or state.get("fault_status") not in (None, 0, False):
                self.reset()
                return None
            if rec.get("extra", {}).get("telemetry", {}).get("open_spin_freq_hz") is not None:
                self.reset()
                return None
        dt = source_s - self.previous_t if self.previous_t is not None else 1 / self.cfg.nominal_hz
        if self.segment_key != segment_key or dt <= 0 or dt > self.cfg.max_gap_s:
            self.reset()
            dt = 1 / self.cfg.nominal_hz
        reset = self.count == 0
        self.segment_key, self.previous_t = segment_key, source_s
        self.count += 1
        values, hold_weights, directions = [], [], []

        def put(value, valid=True, age=0.0):
            valid = bool(valid and finite(value))
            values.extend((float(value) if valid else 0.0, float(valid), min(120.0, max(-1.0, age)) if valid else -1.0))

        for mid in self.spec["linear"]:
            rec = motors[mid]
            q, ok, age = reading(rec, "pos_actual")
            state = self.axes[mid]
            v, a, ready, moving, hold, since = state.update(source_s, q)
            put(q, ok, age)
            put(v, ready, age)
            put(a, ready, age)
            put(*reading(rec, "temperature_c"))
            put(state.direction, state.direction != 0)
            put(state.reversal_q, state.reversal_q is not None)
            put(math.log1p(min(hold, self.cfg.elapsed_cap_s)), ready)
            put(math.log1p(min(since, self.cfg.elapsed_cap_s)), state.reversal_t is not None)
            hold_weights.append(not moving)
            directions.append(state.direction if moving else 0)
        for mid in self.spec["rotary"]:
            rec = motors.get(mid, {})
            q, ok, age = reading(rec, "pos_actual")
            put(q, ok, age)
            if ok:
                v, _, ready, _, _, _ = self.axes[mid].update(source_s, q)
                put(v, ready, age)
            else:
                self.axes[mid] = AxisHistory(self.cfg)
                put(0.0, False)
        board = board or {}
        age = host_s - board.get("t_s", host_s) if finite(board.get("t_s")) else -1.0
        good = board.get("valid") is True and 0 <= age <= self.cfg.board_max_age_s
        for field in ("vin24_v", "ntc_c_c"):
            value = board.get("data", {}).get(field)
            put(value, good, age)
        put(dt)
        return {"x": np.asarray(values, dtype=np.float32), "reset": reset,
                "hold": np.asarray(hold_weights, dtype=bool), "direction": np.asarray(directions, dtype=np.int8),
                "dt": dt, "ready": self.count >= self.cfg.window}


class CausalEMA:
    def __init__(self, tau_s=0.060):
        self.tau_s = tau_s
        self.value = None

    def reset(self):
        self.value = None

    def step(self, current, dt, reset=False):
        x = np.asarray(current, dtype=np.float64)
        if reset or self.value is None:
            self.value = x.copy()
        else:
            alpha = -math.expm1(-dt / self.tau_s)
            self.value += alpha * (x - self.value)
        return self.value.astype(np.float32, copy=True)
