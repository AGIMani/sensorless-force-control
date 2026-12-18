"""Pure motion planning and portable, versioned recipes. No hardware I/O."""
from __future__ import annotations

import json
import math
import os
import random
import uuid
from pathlib import Path
from a3_feedforward import options as feedforward_options
from a3_hold_experiment import hold_options

IDS = tuple([f"S{i:02d}" for i in range(18)] + ["MIT0", "MIT1"])
ROTARY = frozenset(("S06", "S07", "S14", "S15", "MIT0", "MIT1"))
GROUPS = ("linear", "rotary")
GROUP_LABELS = {"linear": "直线", "rotary": "旋转"}
TRAJECTORY_LABELS = {"sine": "正弦下发", "s_smooth": "七阶多项式"}
SMOOTHING_LABELS = {"none": "不使用平滑", "septic": "七次多项式", "kalman_septic": "7次+卡尔曼滤波"}
SEND_MODE_LABELS = {"sdk_500": "SDK 500 Hz", "pseudo_500": "伪500 Hz（位置50 Hz）", "custom": "自定义频率"}
SDK_PACKET_HZ = 500.0
# A3 C++ SDK 1.1.17, Types.h. All MIT limits are OUTPUT-axis degrees.
SDK_POSITION_LIMITS = {
    **{f"S{i:02d}": (0.0, 12.437477) for i in (0, 3, 8, 11, 16)},
    "S01": (0.0, 11.761490),
    **{f"S{i:02d}": (0.0, 16.939022) for i in (4, 9, 12, 17)},
    **{f"S{i:02d}": (0.0, 19.627779) for i in (2, 5, 10, 13)},
    **{f"S{i:02d}": (-20.0, 20.0) for i in (6, 7, 14, 15)},
    "MIT0": (-180.0, 180.0), "MIT1": (-180.0, 180.0),
}
WIRING = (
    ("pinky", "小指", "DIP", 10), ("pinky", "小指", "PIP", 10), ("pinky", "小指", "MCP", 20),
    ("ring", "无名指", "DIP", 10), ("ring", "无名指", "PIP", 17), ("ring", "无名指", "MCP", 20),
    ("pinky", "小指", "SWING", None), ("ring", "无名指", "swing", None),
    ("middle", "中指", "DIP", 10), ("middle", "中指", "PIP", 17), ("middle", "中指", "MCP", 20),
    ("index", "食指", "DIP", 10), ("index", "食指", "PIP", 17), ("index", "食指", "MCP", 20),
    ("middle", "中指", "swing", None), ("index", "食指", "swing", None),
    ("thumb", "拇指", "PIP", 10), ("thumb", "拇指", "MCP", 17),
    ("thumb", "拇指", "rota_block", None), ("thumb", "拇指", "rotaback_joint2", None),
)
LABELS = {mid: f"{w[1]} {({'rota_block': '横摆 M1', 'rotaback_joint2': '向掌心 M2', 'SWING': '侧摆', 'swing': '侧摆'}.get(w[2], w[2]))} · {mid}"
          for mid, w in zip(IDS, WIRING)}


def finite(value, label):
    try:
        number = float(value)
    except (ValueError, TypeError):
        raise ValueError(f"{label} 必须是数字") from None
    if not math.isfinite(number) or abs(number) > 1e9:
        raise ValueError(f"{label} 必须是有限且合理的数字")
    return number


def default_recipe():
    return {"schema": "a3_reciprocation_v1", "name": "往复方案", "rate_hz": 100.0,
            "linear_speed": 2.0, "rotary_speed": 10.0, "duration_s": 60.0, "cyclic": True,
            "linear_mode": "speed", "rotary_mode": "speed",
            "linear_frequency_hz": None, "rotary_frequency_hz": None,
            "motors": {mid: {"selected": False, "start": 0.0, "end": float(w[3] or 0),
                             "min": 0.0 if w[3] else None, "max": w[3]}
                       for mid, w in zip(IDS, WIRING)}}


def kalman_parameters(raw=None):
    """Q is continuous white-acceleration intensity; R is position variance."""
    raw = {} if raw is None else raw
    if not isinstance(raw, dict):
        raise ValueError("卡尔曼参数须为对象")
    defaults = {
        "horizon_ms": 100.0, "replan_ms": 20.0, "jump_sigma": 5.0,
        "linear": {"q": 50.0, "r": .2, "v_max": 30.0, "a_max": 600.0, "j_max": 60000.0, "jump": 3.0},
        "rotary": {"q": 4000.0, "r": .04, "v_max": 60.0, "a_max": 600.0, "j_max": 60000.0, "jump": 5.0},
    }
    result = {}
    for key in ("horizon_ms", "replan_ms", "jump_sigma"):
        result[key] = finite(raw.get(key, defaults[key]), "卡尔曼 "+key)
    if not 20 <= result["horizon_ms"] <= 1000 or not 4 <= result["replan_ms"] <= 200:
        raise ValueError("规划前视须为 20～1000 ms，重规划间隔须为 4～200 ms")
    if result["horizon_ms"] < 2*result["replan_ms"]:
        raise ValueError("规划前视须至少为重规划间隔的两倍")
    if not 3 <= result["jump_sigma"] <= 20:
        raise ValueError("突变统计门限须为 3～20 sigma")
    for group in GROUPS:
        source = raw.get(group, {})
        if not isinstance(source, dict):
            raise ValueError("卡尔曼分组参数须为对象")
        result[group] = {}
        for key, default in defaults[group].items():
            value = finite(source.get(key, default), GROUP_LABELS[group]+" "+key)
            if not 0 < value <= 1e8:
                raise ValueError(GROUP_LABELS[group]+" 的 Q/R、v/a/jerk、突变阈值须为正数且不超过 1e8")
            result[group][key] = value
    return result


def custom_packet_hz(value):
    """Integer 1..500 Hz; cap high inputs without rounding fractional rates."""
    try:
        hz = float(value)
    except (ValueError, TypeError, OverflowError):
        raise ValueError("自定义发包频率须为 1～500 Hz 的整数") from None
    if isinstance(value, bool) or not math.isfinite(hz) or hz < 1:
        raise ValueError("自定义发包频率须为 1～500 Hz 的整数，不能低于 1 Hz")
    if hz > SDK_PACKET_HZ:
        return SDK_PACKET_HZ
    if not hz.is_integer():
        raise ValueError("自定义发包频率须为整数，步进 1 Hz")
    return hz


def reciprocation_recipe(raw=None):
    """Upgrade only the experiment page; other controllers retain their own rates."""
    recipe = default_recipe() if raw is None else raw
    if not isinstance(recipe, dict):
        raise ValueError("往复方案须为 JSON 对象")
    if recipe.get("trajectory_mode", "sine") not in (*TRAJECTORY_LABELS, "linear"):
        raise ValueError("未知旧轨迹形状")
    rate = custom_packet_hz(recipe.get("rate_hz")) if recipe.get("send_mode") == "custom" else SDK_PACKET_HZ
    recipe = {**recipe, "rate_hz": rate,
              "smoothing_mode": recipe.get("smoothing_mode", "septic" if recipe.get("trajectory_mode") == "s_smooth" else "none"),
              "smoothing_time_ms": recipe.get("smoothing_time_ms", 20.0),
              "kalman": kalman_parameters(recipe.get("kalman")),
              "motion_source": recipe.get("motion_source", "manual"),
              "trajectory_path": recipe.get("trajectory_path", ""),
              "trajectory_mode": "linear",
              "noise_enabled": recipe.get("noise_enabled", False),
              "noise_linear_sigma": recipe.get("noise_linear_sigma", 0.05),
              "noise_rotary_sigma": recipe.get("noise_rotary_sigma", 0.2),
              "send_mode": recipe.get("send_mode", "sdk_500")}
    recipe['feedforward'] = feedforward_options(recipe.get('feedforward'))
    if raw is None:
        for mid, row in recipe["motors"].items():
            lo, hi = SDK_POSITION_LIMITS[mid]
            for key in ("start", "end", "min", "max"):
                if row[key] is not None:
                    row[key] = min(hi, max(lo, row[key]))
    return validate_recipe(recipe)


def trajectory_factor(recipe):
    mode = recipe.get("trajectory_mode", "sine")
    if mode == "linear":
        return 2.0
    if mode not in TRAJECTORY_LABELS:
        raise ValueError("未知轨迹形状")
    # Full reciprocation: a half-stroke takes 1/(2*f) seconds.
    return 35.0 / 8.0 if mode == "s_smooth" else math.pi


def stroke_scale(u, mode="sine"):
    """Rest-to-rest position scale; septic has zero v/a/jerk at BOTH ends."""
    u = min(1.0, max(0.0, u))
    if u == 0.0 or u == 1.0:
        return u
    if mode == "sine":
        return (1.0 - math.cos(math.pi * u)) / 2.0
    if mode == "linear":
        return u
    if mode != "s_smooth":
        raise ValueError("未知下发逻辑")
    # Evaluate the nearer endpoint to avoid cancellation close to u=1.
    z = min(u, 1.0-u)
    value = z*z*z*z * (35.0 + z * (-84.0 + z * (70.0-20.0*z)))
    return value if u <= .5 else 1.0-value


def sdk_positions(values):
    """Same finite-input validation/clamping as SDK setters, before wire packing."""
    result = {}
    for mid in IDS:
        value = finite(values[mid], mid + " 下发位置")
        lo, hi = SDK_POSITION_LIMITS[mid]
        result[mid] = min(hi, max(lo, value))
    return result


def linear_feedback_polarity(actual, reference, previous=None):
    """Resolve the sign of an A3 linear encoder in command coordinates."""
    if not isinstance(reference, (int, float)) or not math.isfinite(reference):
        return previous
    sign = math.copysign(1., reference)
    if abs(reference) > .05:
        return sign
    # H723 negates nonnegative linear commands, including +0.0. A32 may
    # report -0.0 or a tiny negative filtered reference while holding home.
    # Use this clue only for a matching near-home encoder on this axis.
    if previous is None and sign < 0 and actual is not None and -1.0 <= actual < -.05:
        return -1.
    return previous


def command_frame_feedback(values, references=None, polarities=None):
    """Convert fresh measurements to command coordinates BEFORE range checks.

    Linear commands are nonnegative stroke. Some A3.2 motor firmware publishes
    both pos_act and pos_ref with the opposite sign (confirmed in the 2026-10-23
    capture). A nonzero pos_ref determines that firmware polarity, rather than
    taking abs(pos_act), which would hide an unknown zero/direction error.
    Rotary telemetry is already signed output angle and must not be inverted.
    """
    references, known = references or {}, dict(polarities or {})
    result = {}
    for mid, raw in values.items():
        value = finite(raw, mid+" 实际位置")
        if mid not in ROTARY:
            ref = references.get(mid)
            scale = linear_feedback_polarity(value, ref, known.get(mid))
            if scale is not None:
                known[mid] = scale
            if scale is None:
                if value < -.05:
                    ref_text = f"{ref:g} mm" if isinstance(ref, (int, float)) and math.isfinite(ref) else "缺失"
                    raise ValueError(f"{LABELS[mid]} 已收到实测位置 {value:g} mm，设备位置参考为 {ref_text}，"
                                     "尚不能确认反馈方向。请在“上行遥测”核对该轴位置与位置参考。")
                scale = 1.0
            value *= scale
        lo, hi = SDK_POSITION_LIMITS[mid]
        # Only tolerate small zero/quantization errors. Never turn an unknown
        # negative position or a large out-of-range measurement into a zero.
        if not lo-.05 <= value <= hi+.05:
            raise ValueError(f"{LABELS[mid]} 实际位置转换为 {value:g} 后超出 SDK 范围 [{lo:g}, {hi:g}]；未发送位置命令")
        result[mid] = min(hi, max(lo, value))
    return result, known


def validate_sdk_targets(recipe, endpoint_keys=("start", "end")):
    """Reject clipped experiment endpoints, which would distort the chosen curve."""
    for mid, row in recipe["motors"].items():
        if not row["selected"]:
            continue
        lo, hi = SDK_POSITION_LIMITS[mid]
        for key in endpoint_keys:
            if not lo <= row[key] <= hi:
                raise ValueError(f"{LABELS[mid]} {key} 超出 SDK 范围 [{lo:g}, {hi:g}]；请修正起终点后开始")


class CommandSampler:
    """Sample the chosen trajectory, then hold positions; NEVER smooth the hold."""
    def __init__(self, plan):
        self.plan = plan
        self.send_mode = plan.recipe.get("send_mode", "sdk_500")
        self.packet_hz = plan.recipe["rate_hz"]
        self.update_hz = 50.0 if self.send_mode == "pseudo_500" else self.packet_hz
        self.index = None
        self.cached = None

    def evaluate(self, elapsed):
        elapsed = max(0.0, finite(elapsed, "发送时间"))
        index = int(math.floor(elapsed*self.update_hz + 1e-9))
        updated = index != self.index
        if updated:
            self.cached = self.plan.evaluate(index/self.update_hz)
            self.index = index
        values, context = self.cached
        return values, {**context, "trajectory_mode": self.plan.recipe.get("trajectory_mode", "sine"),
            "send_mode": self.send_mode, "packet_rate_hz": self.packet_hz,
            "position_update_hz": self.update_hz, "position_sample_index": index,
            "position_sample_s": index/self.update_hz, "position_sample_updated": updated,
            "wall_elapsed_s": elapsed}


class PositionNoise:
    """Independent zero-mean Gaussian samples AFTER trajectory sampling, per packet.

    Only selected reciprocating axes are perturbed. Approach, start-position
    commands and user/final holds retain their original targets.
    """
    def __init__(self, recipe, rng=None):
        self.recipe = recipe
        self.enabled = recipe.get("noise_enabled", False)
        self.rng = rng if rng is not None else random.Random()

    def apply(self, values, context):
        if not self.enabled:
            return values, context
        result = dict(values)
        offsets, nominal = {}, {}
        if context.get("phase") not in ("approach", "hold", "complete"):
            for mid, row in self.recipe["motors"].items():
                group = "rotary" if mid in ROTARY else "linear"
                phase = context.get("group_motion", {}).get(group, {}).get("phase")
                sigma = self.recipe.get("noise_"+group+"_sigma", 0.0)
                if not row["selected"] or phase not in ("outbound", "return") or not sigma:
                    continue
                lo, hi = SDK_POSITION_LIMITS[mid]
                if row["min"] is not None:
                    lo = max(lo, row["min"])
                if row["max"] is not None:
                    hi = min(hi, row["max"])
                result[mid] = min(hi, max(lo, values[mid]+self.rng.gauss(0.0, sigma)))
                nominal[mid] = values[mid]
                offsets[mid] = result[mid]-values[mid]
        return result, {**context, "position_noise": {
            "enabled": True, "distribution": "gaussian", "mean": 0.0,
            "linear_sigma_mm": self.recipe.get("noise_linear_sigma", 0.0),
            "rotary_sigma_deg": self.recipe.get("noise_rotary_sigma", 0.0),
            "applied": bool(offsets), "nominal_targets": nominal, "offsets": offsets}}


class PacketClock:
    """Absolute monotonic deadlines and bounded O(1) timing statistics."""
    def __init__(self, origin, hz):
        self.origin, self.period = origin, 1.0/hz
        self.tick = self.sent = self.skipped = 0
        self.previous = None
        self.interval_min = self.interval_max = None
        self.interval_sum = self.jitter_squared_sum = self.lateness_max = 0.0

    @property
    def deadline(self):
        return self.origin + self.tick*self.period

    def observe(self, begin, end):
        self.lateness_max = max(self.lateness_max, max(0.0, begin-self.deadline))
        if self.previous is not None:
            interval = begin-self.previous
            self.interval_min = interval if self.interval_min is None else min(self.interval_min, interval)
            self.interval_max = interval if self.interval_max is None else max(self.interval_max, interval)
            self.interval_sum += interval
            self.jitter_squared_sum += (interval-self.period)**2
        self.previous = begin
        self.sent += 1
        # Only future deadlines survive an overrun. No queue of overdue packets.
        self.tick += 1
        self.defer_past(end)

    def defer_past(self, stamp):
        next_tick = max(self.tick, int(math.floor((stamp-self.origin)/self.period + 1e-9))+1)
        self.skipped += next_tick-self.tick
        self.tick = next_tick

    def snapshot(self):
        intervals = self.sent-1
        return {"packet_count": self.sent, "skipped_deadlines": self.skipped,
            "interval_min_ms": None if self.interval_min is None else self.interval_min*1000,
            "interval_max_ms": None if self.interval_max is None else self.interval_max*1000,
            "interval_mean_ms": self.interval_sum/intervals*1000 if intervals > 0 else None,
            "interval_jitter_rms_ms": math.sqrt(self.jitter_squared_sum/intervals)*1000 if intervals > 0 else None,
            "max_lateness_ms": self.lateness_max*1000}


def group_settings(recipe, group):
    """One frequency per motor type; speed is the longest stroke's peak speed."""
    factor = trajectory_factor(recipe)
    label = GROUP_LABELS[group]
    mode = recipe.get(f"{group}_mode", "speed")
    if mode not in ("speed", "frequency"):
        raise ValueError(f"{label}设置方式须为速度或频率")
    motors = recipe["motors"]
    selected = [mid for mid in IDS if motors[mid]["selected"] and (mid in ROTARY) == (group == "rotary")]
    stroke = max((abs(finite(motors[mid]["end"], f"{mid} 终点") - finite(motors[mid]["start"], f"{mid} 起点"))
                  for mid in selected), default=0.0)
    if mode == "speed":
        speed = finite(recipe.get(f"{group}_speed"), label + "峰值速度")
        if speed <= 0:
            raise ValueError(f"{label}峰值速度须大于 0")
        frequency = finite(speed / (factor * stroke), label + "往复频率") if stroke else None
    else:
        frequency = finite(recipe.get(f"{group}_frequency_hz"), label + "往复频率")
        if frequency <= 0:
            raise ValueError(f"{label}往复频率须大于 0")
        speed = finite(factor * stroke * frequency, label + "峰值速度")
    return {"mode": mode, "motor_ids": selected, "max_stroke": stroke,
            "peak_speed": speed, "frequency_hz": frequency,
            "cycle_s": 1 / frequency if frequency else None, "speed_factor": factor}


def validate_recipe(raw):
    if not isinstance(raw, dict) or raw.get("schema") != "a3_reciprocation_v1":
        raise ValueError("这不是 a3_reciprocation_v1 往复方案文件")
    if set(raw.get("motors", {})) != set(IDS):
        raise ValueError("方案必须包含当前 20 个协议槽；不能与 21 槽布局混用")
    result = {"schema": raw["schema"], "name": str(raw.get("name", "往复方案"))[:120]}
    if 'feedforward' in raw:
        result['feedforward'] = feedforward_options(raw['feedforward'])
    result['short_hold'] = hold_options(raw.get('short_hold'))
    if "smoothing_mode" in raw:
        if raw["smoothing_mode"] not in SMOOTHING_LABELS:
            raise ValueError("未知平滑逻辑")
        result["smoothing_mode"] = raw["smoothing_mode"]
        result["smoothing_time_ms"] = finite(raw.get("smoothing_time_ms", 20.0), "平滑过渡时间")
        if not 2 <= result["smoothing_time_ms"] <= 1000:
            raise ValueError("七次平滑过渡时间须为 2～1000 ms")
        result["motion_source"] = raw.get("motion_source", "manual")
        if result["motion_source"] not in ("manual", "file"):
            raise ValueError("未知轨迹来源")
        result["trajectory_path"] = str(raw.get("trajectory_path", ""))
        result["kalman"] = kalman_parameters(raw.get("kalman"))
    if "noise_enabled" in raw:
        if not isinstance(raw["noise_enabled"], bool):
            raise ValueError("高斯白噪声开关无效")
        result["noise_enabled"] = raw["noise_enabled"]
        for key, default in (("noise_linear_sigma", 0.05), ("noise_rotary_sigma", 0.2)):
            result[key] = finite(raw.get(key, default), "噪声标准差 σ")
            if result[key] < 0:
                raise ValueError("噪声标准差 σ 不得为负数")
    if "trajectory_mode" in raw:
        trajectory_factor(raw)
        result["trajectory_mode"] = raw["trajectory_mode"]
    if "send_mode" in raw:
        if raw["send_mode"] not in SEND_MODE_LABELS:
            raise ValueError("发送模式须为 SDK 500 Hz、伪500 Hz 或自定义频率")
        result["send_mode"] = raw["send_mode"]
    for key in ("rate_hz", "duration_s"):
        result[key] = custom_packet_hz(raw.get(key)) if key == "rate_hz" and result.get("send_mode") == "custom" else finite(raw.get(key), key)
    if not 1 <= result["rate_hz"] <= 1000:
        raise ValueError("发送频率须为 1～1000 Hz")
    if result.get("send_mode") in ("sdk_500", "pseudo_500") and result["rate_hz"] != SDK_PACKET_HZ:
        raise ValueError("SDK／伪500 Hz 模式均须每 2 ms 发包（500 Hz）")
    if result["duration_s"] < 0:
        raise ValueError("运行时间须大于等于 0")
    if not isinstance(raw.get("cyclic"), bool):
        raise ValueError("cyclic 必须是布尔值")
    result["cyclic"] = raw["cyclic"]
    result["motors"] = {}
    for mid in IDS:
        row = raw["motors"][mid]
        if not isinstance(row, dict) or not isinstance(row.get("selected"), bool):
            raise ValueError(f"{mid} 的选中状态无效")
        out = {"selected": row["selected"]}
        for key in ("start", "end", "min", "max"):
            out[key] = None if key in ("min", "max") and row.get(key) in (None, "") else finite(row.get(key), f"{mid} {key}")
        if out["min"] is not None and out["max"] is not None and out["min"] > out["max"]:
            raise ValueError(f"{mid} 最小位置大于最大位置")
        for key in ("start", "end"):
            if (out["min"] is not None and out[key] < out["min"]) or (out["max"] is not None and out[key] > out["max"]):
                raise ValueError(f"{LABELS[mid]} {key} 超出设定范围")
        result["motors"][mid] = out
    for group in GROUPS:
        settings = group_settings({**raw, "motors": result["motors"]}, group)
        result[f"{group}_mode"] = settings["mode"]
        result[f"{group}_speed"] = settings["peak_speed"]
        result[f"{group}_frequency_hz"] = settings["frequency_hz"]
    return result


def save_recipe(path, recipe):
    data = validate_recipe(recipe)
    path = Path(path)
    tmp = path.with_name(path.name + "." + uuid.uuid4().hex + ".tmp")
    try:
        tmp.write_text(json.dumps(data, ensure_ascii=False, indent=2, allow_nan=False), encoding="utf-8")
        os.replace(tmp, path)
    finally:
        if tmp.exists():
            tmp.unlink()


class PosePlan:
    """One smooth position move to recipe start/end, then continuous holding."""
    controller = "current_pose"
    source = "grasp_position"

    def __init__(self, recipe, current, action):
        if action not in ("start", "end"):
            raise ValueError("姿态动作须为 start 或 end")
        self.action = action
        self.recipe = validate_recipe(recipe)
        self.selected = [mid for mid in IDS if self.recipe["motors"][mid]["selected"]]
        if not self.selected:
            raise ValueError("姿态配置未选择电机")
        self.current = {mid: finite(current[mid], f"{mid} 当前保持位置") for mid in IDS}
        self.target = dict(self.current)
        for mid in self.selected:
            self.target[mid] = self.recipe["motors"][mid][action]
        self.groups = {group: group_settings(self.recipe, group) for group in GROUPS}
        self.groups = {g: settings for g, settings in self.groups.items() if settings['motor_ids']}
        # Share the selected sine/septic shape and its matching peak-speed factor.
        self.approach_s = MotionPlan._half_time(self, self.current, self.target)
        self.run_s = self.cycle_s = 0.0
        self.total_s = self.approach_s
        self.trajectory_id = "pose_" + uuid.uuid4().hex

    def evaluate(self, elapsed):
        t = max(0.0, finite(elapsed, "运动时间"))
        scale = stroke_scale(t/self.approach_s, self.recipe.get("trajectory_mode", "sine"))
        values = {mid: self.current[mid] + (self.target[mid]-self.current[mid])*scale for mid in IDS}
        phase = "approach" if t < self.approach_s else "complete"
        context = {"controller": self.controller, "pose_action": self.action,
            "trajectory_id": self.trajectory_id, "trajectory_segment_id": f"{self.action}:{phase}",
            "phase": phase, "cycle": 0, "elapsed_s": t,
            "group_motion": {g: {"phase": phase, "cycle": 0, "frequency_hz": None, "cycle_s": 0.0} for g in self.groups},
            "controlled_motor_ids": self.selected, "targets": {mid:self.target[mid] for mid in self.selected},
            "previous_targets": {mid:self.current[mid] for mid in self.selected},
            "position_frame": "host_ui_output_for_mit", "stop_policy": "hold_last_target_until_stop_sending"}
        return values, context


class StartPositionPlan(PosePlan):
    """Reciprocation-page move to configured starts, then keep sending holds."""
    controller = "reciprocation"
    source = "reciprocation_initial_position"

    def __init__(self, recipe, current):
        # Positioning is always a rest-to-rest septic move, even when the raw
        # playback recipe is linear. Never use the short noise-smoothing window
        # as the duration of a potentially large positioning move.
        super().__init__({**recipe, "trajectory_mode": "s_smooth"}, current, "start")
        self.trajectory_id = "recip_start_" + uuid.uuid4().hex

    def evaluate(self, elapsed):
        values, context = super().evaluate(elapsed)
        context.update(motion_action="go_to_start", stop_policy="hold_recipe_start_until_stop_sending")
        return values, context


class MotionPlan:
    """Grouped sine or C3 septic reciprocation; motor-type periods are independent."""
    def __init__(self, recipe, current):
        self.recipe = validate_recipe(recipe)
        self.trajectory_mode = self.recipe.get("trajectory_mode", "sine")
        self.selected = [mid for mid in IDS if self.recipe["motors"][mid]["selected"]]
        if not self.selected:
            raise ValueError("请至少勾选一个电机")
        self.current = {mid: finite(current[mid], f"{mid} 当前保持位置") for mid in IDS}
        self.start = dict(self.current)
        self.end = dict(self.current)
        for mid in self.selected:
            row = self.recipe["motors"][mid]
            self.start[mid], self.end[mid] = row["start"], row["end"]
            # Initial feedback may lie outside the recipe range; approach the start smoothly.
        duration = self.recipe["duration_s"]
        self.groups = {}
        for group in GROUPS:
            settings = group_settings(self.recipe, group)
            if not settings["motor_ids"]:
                continue
            if settings["max_stroke"] == 0:
                cycles, run_s = 0, 0.0
            else:
                update_hz = 50.0 if self.recipe.get("send_mode") == "pseudo_500" else self.recipe["rate_hz"]
                if settings["frequency_hz"] * 2 >= update_hz:
                    raise ValueError(f"{GROUP_LABELS[group]}往复频率过高；位置更新频率须大于往复频率的 2 倍")
                if not self.recipe["cyclic"]:
                    cycles = 1
                elif duration:
                    cycles = max(1, math.ceil(duration * settings["frequency_hz"] - 1e-10))
                else:
                    cycles = None
                run_s = cycles * settings["cycle_s"] if cycles is not None else math.inf
            self.groups[group] = {**settings, "cycles": cycles, "run_s": run_s}
        self.approach_s = self._half_time(self.current, self.start)
        # Retained as an aggregate for older callers; actual periods live in self.groups.
        self.cycle_s = max((g["cycle_s"] for g in self.groups.values() if g["max_stroke"]), default=0.0)
        self.min_cycle_s = self.cycle_s
        self.cycles = max((g["cycles"] or 0 for g in self.groups.values()), default=0)
        self.run_s = max(g["run_s"] for g in self.groups.values())
        self.total_s = self.approach_s + self.run_s
        self.trajectory_id = "traj_" + uuid.uuid4().hex

    def _half_time(self, a, b):
        times = [0.05, 2 / self.recipe["rate_hz"]]
        for settings in self.groups.values():
            distance = max(abs(b[mid] - a[mid]) for mid in settings["motor_ids"])
            if distance:
                # A zero-stroke frequency recipe can still approach its holding position.
                times.append(settings.get("speed_factor", math.pi) * distance / (2 * settings["peak_speed"])
                             if settings["peak_speed"] else settings["cycle_s"] / 2)
        if self.recipe.get('smoothing_mode') == 'kalman_septic':
            from a3_kalman_motion import rest_duration
            for mid in self.selected:
                group = 'rotary' if mid in ROTARY else 'linear'
                limits = self.recipe['kalman'][group]
                speed = self.groups[group]['peak_speed'] or limits['v_max']
                times.append(rest_duration(b[mid]-a[mid], min(speed, limits['v_max']), limits['a_max'], limits['j_max']))
        return max(times)

    def evaluate(self, elapsed):
        t = max(0.0, finite(elapsed, "运动时间"))
        group_motion = {}
        if t < self.approach_s:
            phase = "approach"
            u = min(1.0, t / self.approach_s)
            scale = stroke_scale(u, 's_smooth' if self.recipe.get('smoothing_mode') == 'kalman_septic' else self.trajectory_mode)
            values = {mid: self.current[mid] + (self.start[mid] - self.current[mid]) * scale for mid in IDS}
            target, previous = self.start, self.current
            for group, settings in self.groups.items():
                group_motion[group] = {"phase": phase, "cycle": 0,
                    "frequency_hz": settings["frequency_hz"], "cycle_s": settings["cycle_s"]}
        else:
            rt = t - self.approach_s
            values, target, previous = dict(self.start), dict(self.start), dict(self.end)
            for group, settings in self.groups.items():
                if rt >= settings["run_s"]:
                    group_phase, cycle = "complete", settings["cycles"]
                else:
                    cycle = int(rt / settings["cycle_s"])
                    u = (rt % settings["cycle_s"]) / settings["cycle_s"]
                    group_phase = "outbound" if u < 0.5 else "return"
                    scale = stroke_scale(2*u if u < .5 else 2*(1-u), self.trajectory_mode)
                    for mid in settings["motor_ids"]:
                        values[mid] = self.start[mid] + (self.end[mid] - self.start[mid]) * scale
                        if group_phase == "outbound":
                            target[mid], previous[mid] = self.end[mid], self.start[mid]
                group_motion[group] = {"phase": group_phase, "cycle": cycle,
                    "frequency_hz": settings["frequency_hz"], "cycle_s": settings["cycle_s"]}
            phases = {g["phase"] for g in group_motion.values()}
            phase = phases.pop() if len(phases) == 1 else "running"
        segment = "|".join(f"{group}:{g['cycle']}:{g['phase']}" for group, g in group_motion.items())
        context = {"trajectory_id": self.trajectory_id, "trajectory_segment_id": segment,
                   "phase": phase, "cycle": max(g["cycle"] for g in group_motion.values()),
                   "group_motion": group_motion, "elapsed_s": t, "controlled_motor_ids": self.selected,
                   "targets": {mid: target[mid] for mid in self.selected},
                   "previous_targets": {mid: previous[mid] for mid in self.selected},
                   "position_frame": "host_ui_output_for_mit", "stop_policy": "hold_last_target_until_stop_sending",
                   "trajectory_mode": self.trajectory_mode}
        return values, context


class GraspPlan(MotionPlan):
    """Use the complete JSON reciprocation contract on the grasp page."""
    controller = "current_pose"
    source = "grasp_position"
    action = "grasp"

    def __init__(self, recipe, current):
        super().__init__(recipe, current)
        self.target = dict(self.start)

    def evaluate(self, elapsed):
        values, context = super().evaluate(elapsed)
        context.update(controller=self.controller, pose_action=self.action)
        return values, context
