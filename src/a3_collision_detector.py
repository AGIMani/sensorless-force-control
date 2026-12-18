"""Per-finger, source-frame contact detection for position/temperature model folders."""
from __future__ import annotations

import bisect
import hashlib
import json
import math
import queue
import struct
import threading
import time
from collections import deque
from pathlib import Path

from a3_motion import IDS, SDK_POSITION_LIMITS, WIRING
from a3_position_guard import AxisGuard, GAP_TIME
from finger_baseline.config import FINGERS, TEMPERATURE_MIN_C, TEMPERATURE_MAX_C

FINGER_MOTORS = {f: tuple(mid for mid, row in zip(IDS, WIRING) if row[0] == f) for f in FINGERS}
# Primary first. A model profile can omit the distal table for MCP-only detection.
CHANNELS = {f: (spec["ids"][0], spec["ids"][-1]) if f != "thumb" else ("S17","S16")
            for f, spec in FINGERS.items()}
INDEX_DIP = CHANNELS["index"][1]
# Feedback can overshoot the signed travel endpoints (up to +0.34 mm near home in the captures).
POSITION_FEEDBACK_MARGIN_MM = .5
# Linear_Motor_Ctrl_A32 app_current_sample.h: 0.001374 A/count. The H723
# copies gTlmIqMeas in the CAN slot unchanged. Only use this for SELF linear Iq.
LINEAR_IQ_MA_PER_COUNT = 1.374


def load_models(folder):
    from finger_baseline.predict import FingerModel
    base = Path(folder)
    for directory in (base, base / "models", base / "artifacts" / "models"):
        if any((directory / (f + ".json")).is_file() for f in FINGERS):
            break
    else:
        raise ValueError("所选文件夹中没有分指模型，例如 index.json、middle.json")
    models, hashes = {}, {}
    for finger in FINGERS:
        path = directory / (finger + ".json")
        if path.is_file():
            raw = path.read_bytes()
            model = FingerModel(json.loads(raw.decode("utf-8-sig")))
            if model.finger != finger:
                raise ValueError(f"{path.name} 的手指与文件名不符")
            models[finger] = model
            hashes[finger] = hashlib.sha256(raw).hexdigest()
    return directory, models, hashes


def presets(asset_root, hashes, model_dir=None):
    raw = json.loads((Path(asset_root) / "assets" / "collision_thresholds.json").read_text(encoding="utf-8"))
    profiles = {f: validate_profile(f, p) for f, p in raw["fingers"].items()
                if hashes.get(f) == p["model_sha256"]}
    local = Path(model_dir) / "collision_thresholds.json" if model_dir is not None else None
    if local is not None and local.exists():
        config = json.loads(local.read_text(encoding="utf-8-sig"))
        if config.get("schema") != "a3_finger_contact_thresholds_v1" or not isinstance(config.get("fingers"), dict):
            raise ValueError(f"模型目录阈值文件格式错误：{local}")
        for finger, profile in config["fingers"].items():
            if finger not in FINGERS:
                raise ValueError(f"阈值文件包含未知手指：{finger}")
            if finger not in hashes:
                continue
            if profile.get("model_sha256") != hashes[finger]:
                raise ValueError(f"{finger} 阈值与所选权重不匹配，请核对模型目录：{local}")
            profiles[finger] = validate_profile(finger, profile)
    return profiles


def validate_profile(finger, raw):
    p = dict(raw)
    for key in ("tau_s", "hold_s", "max_gap_s", "assist"):
        p[key] = float(p[key])
        if not math.isfinite(p[key]) or p[key] < 0:
            raise ValueError("时间和辅助比例须为有限非负数")
    if p["max_gap_s"] <= 0 or not 0 < p["assist"] <= 1:
        raise ValueError("最大帧间隔须大于零，MCP 辅助比例应在 (0, 1] 内")
    p["tables"] = {}
    for mid in CHANNELS[finger]:
        row = raw["tables"].get(mid)
        if not row and mid != CHANNELS[finger][0]:
            continue
        if not row:
            raise ValueError("须填写 MCP 位置门槛表")
        xs = list(map(float, row["position_mm"]))
        ys = list(map(float, row["high_iq_raw"]))
        if (len(xs) < 2 or len(xs) != len(ys) or not all(math.isfinite(x) for x in xs)
                or any(b <= a for a, b in zip(xs, xs[1:]))
                or not all(math.isfinite(v) and v > 0 for v in ys)):
            raise ValueError(f"{mid} 至少需要两个严格递增的位置，每个位置对应一个正的电流门槛")
        gain = float(row.get("multiplier", 1))
        if not math.isfinite(gain) or gain <= 0:
            raise ValueError(f"{mid} 的阈值倍率须大于零")
        p["tables"][mid] = dict(position_mm=xs, high_iq_raw=ys, multiplier=gain)
    return p


def threshold(row, position):
    """Interpolate inside the table and hold the nearest endpoint for valid feedback beyond it."""
    x, y = row["position_mm"], row["high_iq_raw"]
    position = min(max(position, x[0]), x[-1])
    i = max(1, bisect.bisect_left(x, position))
    u = (position - x[i-1]) / (x[i] - x[i-1])
    return (y[i-1] + u * (y[i] - y[i-1])) * row["multiplier"]


def field(rec, name):
    v = rec.get(name)
    if rec.get("valid") and rec.get("field_validity", {}).get(name) and isinstance(v, (int, float)) and math.isfinite(v):
        return v
    return None


def measured_current(mid, record):
    """S03 uses the signed recorded Iq, following the no-load model's training convention."""
    if mid == "S03":
        value = record.get("iq_meas")
        if record.get("valid") and isinstance(value, (int, float)) and math.isfinite(value):
            return value
        return None
    return field(record, "iq_meas")


def _outside_axes(mids, values, lower, upper, unit, digits):
    details = []
    for mid, value, lo, hi in zip(mids, values, lower, upper):
        if value < lo or value > hi:
            boundary, relation = (lo, "低于") if value < lo else (hi, "高于")
            details.append(f"{mid} {value:.{digits}f} {unit} {relation} {boundary:.{digits}f} {unit}")
    return details


def predict_feedback(model, mids, records, positions):
    """Return the unchanged model estimate and its domain diagnostics for this H7 frame."""
    temperatures = [field(record, "temperature_c") for record in records]
    if None in positions or None in temperatures:
        return None, "模型输入缺失", ""
    for mid, p, t in zip(mids, positions, temperatures):
        limit = getattr(model, "closing_position_max_mm", {}).get(mid)
        if limit is not None and abs(p) > limit + 1e-9:
            return None, "超过模型行程", f"{mid} 实测 {p:.3f} mm，该模型上限 {limit:g} mm"
        if not TEMPERATURE_MIN_C <= t <= TEMPERATURE_MAX_C:
            return None, "温度反馈异常", f"{mid} 温度反馈 {t:g} ℃"
        lo, hi = SDK_POSITION_LIMITS[mid]
        if not -hi-POSITION_FEEDBACK_MARGIN_MM <= p <= -lo+POSITION_FEEDBACK_MARGIN_MM:
            return None, "位置反馈超行程", f"{mid} 实测 {p:.3f} mm，标称反馈行程 {-hi:.2f} 至 {-lo:.2f} mm"
    result = model.predict(positions, temperatures)
    if result["within_position_support"] and result["within_temperature_range"]:
        return result, "有效", ""
    labels, details = [], []
    if not result["within_position_support"]:
        outside = _outside_axes(mids, positions, model.p_min, model.p_max, "mm", 3)
        if outside:
            labels.append("位置")
            details.extend(outside)
        distance = result.get("position_support_distance")
        if distance is not None and distance > model.distance_threshold:
            labels.append("姿态")
            details.append(f"位置组合距最近训练姿态 {distance:.3f}，训练覆盖界限 {model.distance_threshold:g}（归一化）")
        elif not outside:
            labels.append("姿态")
    if not result["within_temperature_range"]:
        labels.append("温度")
        details.extend(_outside_axes(mids, temperatures, model.t_min, model.t_max, "℃", 2))
    return result, "/".join(labels)+"外推", "，".join(details)


class FingerDetector:
    def __init__(self, model, profile):
        self.model = model
        self.profile = validate_profile(model.finger, profile)
        self.mids = model.bundle["motor_ids"]
        self.channels = CHANNELS[model.finger]
        self.filtered = {}
        self.previous = None
        self.since = None
        self.hit = None
        self.covered_frames = self.extrapolated_frames = self.unknown_frames = 0

    def step(self, motors, source_s, seq, epoch, detecting=True):
        recs = [motors.get(m, {}) for m in self.mids]
        positions = [field(r, "pos_actual") for r in recs]
        currents = [measured_current(mid, record) for mid, record in zip(self.mids, recs)]
        result, coverage, detail = predict_feedback(self.model, self.mids, recs, positions)
        mt = self.mids.index(self.channels[0])
        ready = bool(result is not None and currents[mt] is not None)
        status = "等待闭合" if ready else (coverage if result is None else "MCP 实测电流缺失")
        if self.previous is not None:
            prev_t, prev_seq, prev_epoch = self.previous
            dt = source_s - prev_t
            contiguous = 0 < dt <= self.profile["max_gap_s"] + 1e-9 and seq == (prev_seq+1) % 65536 and epoch == prev_epoch
        else:
            dt, contiguous = 0, False
        self.previous = (source_s, seq, epoch)
        if not (contiguous and ready and detecting):
            self.filtered.clear()
            self.since = None
        readings = {}
        if detecting and ready:
            for mid, row in self.profile["tables"].items():
                j = self.mids.index(mid)
                if currents[j] is None:
                    self.filtered.pop(mid, None)
                    continue
                predicted = float(result["iq_raw"][j])
                residual = predicted - currents[j]
                tau = self.profile["tau_s"]
                alpha = -math.expm1(-dt/tau) if mid in self.filtered and tau else 1.
                previous = self.filtered.get(mid, residual)
                self.filtered[mid] = previous + alpha * (residual-previous)
                high = threshold(row, positions[j])
                knots = row["position_mm"]
                readings[mid] = dict(position=positions[j], predicted=predicted, measured=currents[j],
                                     residual=self.filtered[mid], high=high,
                                     endpoint=not knots[0] <= positions[j] <= knots[-1])
            primary = readings[self.channels[0]]
            assist = readings.get(self.channels[-1], {}) if len(self.channels) == 2 else {}
            ratio = primary["residual"] / primary["high"]
            paired = bool(assist) and assist["residual"] > assist["high"]
            passed = ratio > 1 or (ratio > self.profile["assist"] and paired)
            self.since = (source_s if self.since is None else self.since) if passed else None
            status = "确认中" if passed else "检测中"
            notices = [coverage] if coverage != "有效" else []
            if any(r["endpoint"] for r in readings.values()):
                notices.append("端点阈值")
            if notices:
                status += " · " + " · ".join(notices)
                self.extrapolated_frames += 1
            else:
                self.covered_frames += 1
            if self.hit is None and self.since is not None and source_s - self.since + 1e-9 >= self.profile["hold_s"]:
                self.hit = {"source_s":source_s, "position":primary["position"], "readings":readings,
                            "confirmed_ms":round(1000*(source_s-self.since)), "assist": self.profile["assist"],
                            "reason":"MCP" if ratio > 1 else ("MCP+PIP" if self.model.finger=="thumb" else "MCP+DIP"),
                            "notices":notices}
        elif detecting:
            self.unknown_frames += 1
        return dict(ready=ready, status=status, hit=self.hit, readings=readings,
                    coverage=coverage, coverage_detail=detail, covered=self.covered_frames,
                    extrapolated=self.extrapolated_frames, unknown=self.unknown_frames)


class CollisionStream:
    """Receiver only enqueues. Evaluate every original H7 telemetry frame on one worker."""
    def __init__(self, base, models, profiles):
        self.decode = base._self_motor_record
        self.detectors = {f: FingerDetector(models[f], profile) for f, profile in profiles.items()}
        self.model_limits = {mid:v for f in profiles for mid,v in
                             getattr(models[f],"closing_position_max_mm",{}).items()}
        self.slots = {mid:int(mid[1:]) for detector in self.detectors.values() for mid in detector.mids}
        self.lock = threading.Lock()
        self.frames = queue.Queue(maxsize=128)
        self.stop_event = threading.Event()
        self.opened = self.closed = self.received = None
        self.states, self.error = {}, None
        self.guards = {}
        self.commands = deque(maxlen=2048)
        self.position_hits = {}
        self.last_sample = None
        self.last_good_clock = self.contiguous_since = None
        self.bad_since = {}
        self.grasp_current_limit_ma = None
        self.release_requested_at = None
        self.release_frames = False
        self.finger_return_requests = {}
        self.returning_fingers = set()
        self.grasp_faults = {}
        self.grasp_clock = None
        self.thread = threading.Thread(target=self.run, name="finger-collision-inference", daemon=True)

    def offer(self, frame, received):
        if self.stop_event.is_set() or frame[4:6] != b"\x03\x02" or len(frame) not in (452, 492):
            return
        try:
            self.frames.put_nowait((frame[6:-2], received))
        except queue.Full:
            # The next accepted source sequence restarts confirmation after dropped frames.
            pass

    def configure_position(self, fingers, start, end, polarities):
        # Configured once, before the receiver thread starts.
        self.guards = {f:{m:AxisGuard(m,start[m],end[m],polarities.get(m)) for m in mids}
                       for f,mids in fingers.items()}
        for group in self.guards.values():
            self.slots.update({m:int(m[1:]) for m in group})

    def record_command(self, values):
        with self.lock:
            stamp = time.perf_counter()
            if self.opened is None:
                self.opened = stamp
            self.commands.append((stamp, {m:values[m] for group in self.guards.values() for m in group}))

    def _position_states(self, motors, source_s, seq, epoch, received, commands, detecting):
        previous = self.last_sample
        self.last_sample = (source_s, seq, epoch)
        continuous = (previous is not None and epoch == previous[2] and seq == (previous[1]+1)%65536
                      and 0 < source_s-previous[0] <= GAP_TIME+1e-9)
        if not continuous:
            self.contiguous_since = received
        if not detecting or self.last_good_clock is None or (continuous and received-self.contiguous_since >= .06):
            self.last_good_clock = received
        if detecting and received-self.last_good_clock > .16:
            raise ValueError("位置保护暂停：遥测序号或设备时钟不连续")
        result = {}
        for finger, group in self.guards.items():
            positions = {}
            for mid, guard in group.items():
                motor = motors[mid]
                value = guard.position(field(motor,"pos_actual"), field(motor,"pos_ref"))
                if value is not None:
                    positions[mid] = value
                    self.bad_since.pop(mid, None)
                elif detecting and received-self.bad_since.setdefault(mid, received) >= .10:
                    raise ValueError(f"位置保护暂停：{mid} 位置反馈失效")
                if not continuous or not detecting or value is None:
                    guard.reset()
                if detecting and value is not None and finger not in self.position_hits:
                    limit = self.model_limits.get(mid)
                    if not self.release_frames and limit is not None and value > limit+1e-9:
                        self.position_hits[finger] = guard.hit("超过模型行程", source_s, commands[mid], value)
                        continue
                    # A regulated joint can build current against a stationary object.
                    # Keep gross tracking checks on every axis and restore stall checks on release.
                    regulating = (self.grasp_current_limit_ma is not None and not self.release_frames
                                  and mid in (CHANNELS[finger][0], INDEX_DIP)
                                  and self.detectors[finger].hit is not None and commands[mid] > value)
                    hit = guard.step(source_s, commands[mid], value, check_stall=not regulating)
                    if hit:
                        self.position_hits[finger] = hit
            result[finger] = dict(positions=positions, position_ready=len(positions)==len(group),
                                  lag_pending=any(g.lag_since is not None for g in group.values()),
                                  position_hit=self.position_hits.get(finger))
        return result

    def close_window(self):
        with self.lock:
            if self.closed is None:
                self.closed = time.perf_counter()

    def arm_grasp_release(self):
        with self.lock:
            self.release_requested_at = time.perf_counter()

    def arm_finger_return(self, finger, origin, targets):
        with self.lock:
            self.finger_return_requests[finger] = (time.perf_counter(), origin, targets)

    def _grasp_feedback(self, motors, states, detecting, source_s, seq, epoch):
        reset=self.grasp_clock is not None and (epoch!=self.grasp_clock[0]
              or source_s<self.grasp_clock[1] or source_s-self.grasp_clock[1]>.15)
        self.grasp_clock=(epoch,source_s)
        for finger, group in self.guards.items():
            raw = {m:field(motors[m], "iq_meas") for m in group}
            fault = None
            for mid, counts in raw.items():
                if counts is None:
                    fault = mid+" 电流反馈无效"
                elif abs(counts)*LINEAR_IQ_MA_PER_COUNT >= self.grasp_current_limit_ma:
                    fault = mid+" 实测电流达到上限"
                if fault:
                    break
            state = states[finger]
            if not self.release_frames and not state["ready"]:
                fault = fault or "模型输入或主轴电流无效"
            if detecting and not self.release_frames and INDEX_DIP in group and INDEX_DIP not in state["readings"]:
                fault = fault or f"{INDEX_DIP} DIP 电流残差无效"
            if not state["position_ready"]:
                fault = fault or "位置反馈无效"
            if detecting and reset:
                fault=fault or "设备时钟中断"
            if detecting and fault:
                self.grasp_faults.setdefault(finger, fault)
            state.update(frame=(epoch, seq, source_s), grasp_ready=not fault,input_problem=fault,
                         grasp_fault=self.grasp_faults.get(finger), detecting=detecting,
                         releasing=self.release_frames)

    def snapshot(self):
        with self.lock:
            return self.received, dict(self.states), self.error

    def stop(self):
        self.stop_event.set()

    def run(self):
        last_tick, wrap, epoch = None, 0, 0
        try:
            while not self.stop_event.is_set():
                try:
                    payload, received = self.frames.get(timeout=.05)
                except queue.Empty:
                    continue
                seq, _, tick, mask = struct.unpack_from("<HHII", payload)
                if last_tick is not None and tick < last_tick:
                    if last_tick > 0xf0000000 and tick < 0x10000000:
                        wrap += 1
                    else:
                        epoch += 1
                        wrap = 0
                last_tick = tick
                source_s = (tick + wrap * 2**32) / 1000
                with self.lock:
                    opened, closed = self.opened, self.closed
                    release_at = self.release_requested_at
                    for finger in tuple(self.finger_return_requests):
                        at, origin, targets = self.finger_return_requests[finger]
                        if received >= at:
                            del self.finger_return_requests[finger]
                            self.returning_fingers.add(finger)
                            self.position_hits.pop(finger, None)
                            for mid, guard in self.guards[finger].items():
                                guard.direction = (targets[mid]>origin[mid]) - (targets[mid]<origin[mid])
                                guard.reset()
                    while len(self.commands)>1 and self.commands[1][0]<=received:
                        self.commands.popleft()
                    command = self.commands[0][1] if self.commands and self.commands[0][0]<=received else None
                if closed is not None and received >= closed:
                    continue
                detecting = opened is not None and received >= opened
                motors = {mid:self.decode(payload[12+slot*24:36+slot*24], bool(mask & (1<<slot)), None)
                          for mid,slot in self.slots.items()}
                if detecting and command is None:
                    raise ValueError("位置保护暂停：缺少与反馈对应的已发指令")
                if not self.release_frames and release_at is not None and received>=release_at:
                    self.release_frames=True
                    self.position_hits.clear()
                    self.grasp_faults.clear()
                    for group in self.guards.values():
                        for guard in group.values():
                            guard.direction *= -1
                            guard.reset()
                position = self._position_states(motors, source_s, seq, epoch, received, command, detecting)
                states = {f:d.step(motors, source_s, seq, epoch, detecting and not self.release_frames) for f,d in self.detectors.items()}
                for finger, info in position.items():
                    states.setdefault(finger, {}).update(info)
                    states[finger]["finger_releasing"] = finger in self.returning_fingers
                    if info["position_hit"]:
                        states[finger]["hit"] = info["position_hit"]
                if self.grasp_current_limit_ma is not None:
                    self._grasp_feedback(motors, states, detecting, source_s, seq, epoch)
                with self.lock:
                    self.received, self.states = received, states
        except Exception as exc:
            with self.lock:
                self.error = str(exc)
