"""Recorded target playback and causal seventh-degree step smoothing.

No transport or Tk dependencies. File samples describe raw target positions,
before optional smoothing; repeated samples are intentional zero-order holds.
"""
from __future__ import annotations

from collections import deque
import hashlib
import json
import math
from pathlib import Path
import uuid

from a3_motion import (IDS, ROTARY, SDK_POSITION_LIMITS, finite, stroke_scale,
                       reciprocation_recipe)

SCHEMA = "a3_trajectory_v1"
MAX_FILE_BYTES = 64 * 1024 * 1024
MAX_SAMPLES = 300001


class TrajectoryData:
    def __init__(self, raw, path="", sha256=None):
        if not isinstance(raw, dict) or raw.get("schema") != SCHEMA:
            raise ValueError("请读取 a3_trajectory_v1 逐帧轨迹 JSON；往复方案不是逐帧轨迹")
        self.rate_hz = finite(raw.get("packet_rate_hz"), "轨迹发包频率")
        if not self.rate_hz.is_integer() or not 1 <= self.rate_hz <= 500:
            raise ValueError("轨迹发包频率必须是 1～500 Hz 的整数")
        self.duration_s = finite(raw.get("duration_s"), "轨迹时长")
        if self.duration_s <= 0:
            raise ValueError("轨迹时长须大于零")
        times = raw.get("time_s")
        if not isinstance(times, list) or not 2 <= len(times) <= MAX_SAMPLES:
            raise ValueError(f"轨迹须有 2～{MAX_SAMPLES} 个时间点")
        self.count = len(times)
        for i, value in enumerate(times):
            if abs(finite(value, f"第 {i} 帧时间") - i/self.rate_hz) > 1e-8:
                raise ValueError(f"第 {i} 帧时间必须为 {i/self.rate_hz:g} s；轨迹须从 0 按发包周期排列")
        if abs((self.count-1)/self.rate_hz-self.duration_s) > 1e-8:
            raise ValueError("轨迹末帧时间与 duration_s 不一致（末帧为终点，包含 0 秒帧）")
        positions, channels = raw.get("positions"), raw.get("channels")
        if (not isinstance(positions, dict) or not positions or not set(positions) <= set(IDS)
                or not isinstance(channels, dict) or set(channels) != set(positions)):
            raise ValueError("positions 和 channels 须包含相同的有效电机槽位，可只包含参与运动的轴")
        self.motor_ids = tuple(mid for mid in IDS if mid in positions)
        self.positions, self.channels = {}, {}
        for mid in self.motor_ids:
            info = channels[mid]
            unit = "deg" if mid in ROTARY else "mm"
            if not isinstance(info, dict) or info.get("unit") != unit:
                raise ValueError(f"{mid} 轨迹单位须为 {unit}（MIT 为输出轴角度）")
            lo, hi = finite(info.get("min"), mid+" 最小值"), finite(info.get("max"), mid+" 最大值")
            sdk_lo, sdk_hi = SDK_POSITION_LIMITS[mid]
            if not sdk_lo <= lo <= hi <= sdk_hi:
                raise ValueError(f"{mid} 轨迹范围超出 SDK 限制")
            values = positions[mid]
            if not isinstance(values, list) or len(values) != self.count:
                raise ValueError(f"{mid} 的位置数量与时间点不一致")
            clean = tuple(finite(x, f"{mid} 第 {i} 帧位置") for i, x in enumerate(values))
            if min(clean) < lo or max(clean) > hi:
                raise ValueError(f"{mid} 轨迹位置超出文件声明的范围 [{lo:g}, {hi:g}]；未加载")
            self.positions[mid] = clean
            self.channels[mid] = {**info, "min": lo, "max": hi}
        self.name = str(raw.get("name", "文件轨迹"))[:120]
        self.path, self.sha256 = str(path), sha256
        self.update_hz = finite(raw.get("effective_update_hz", self.rate_hz), "轨迹有效更新频率")
        if not 0 < self.update_hz <= self.rate_hz:
            raise ValueError("有效更新频率须大于零且不高于发包频率")
        self.measurement_ids = {}
        identifiers = raw.get("measurement_ids")
        if identifiers is not None:
            if not isinstance(identifiers, dict) or set(identifiers) != set(self.motor_ids):
                raise ValueError("measurement_ids 须为各参与轴的测量编号数组")
            for mid in self.motor_ids:
                items = identifiers[mid]
                if (not isinstance(items, list) or len(items) != self.count
                        or any(type(x) is not int or x < 0 for x in items)):
                    raise ValueError(mid+" 的测量编号须为与帧数一致的非负整数数组")
                for i in range(1, self.count):
                    if items[i] < items[i-1] or (items[i] == items[i-1] and self.positions[mid][i] != self.positions[mid][i-1]):
                        raise ValueError(mid+" 的测量编号须递增；同一测量编号不得改变位置")
                self.measurement_ids[mid] = tuple(items)
        self.approach_linear = finite(raw.get("approach_linear_speed_mm_s", 2.0), "预定位直线峰值速度")
        self.approach_rotary = finite(raw.get("approach_rotary_speed_deg_s", 10.0), "预定位旋转峰值速度")
        if self.approach_linear <= 0 or self.approach_rotary <= 0:
            raise ValueError("预定位峰值速度须大于零")

    @classmethod
    def load(cls, path):
        path = Path(path)
        if path.stat().st_size > MAX_FILE_BYTES:
            raise ValueError("轨迹文件超过 64 MiB")
        payload = path.read_bytes()
        return cls(json.loads(payload.decode("utf-8-sig")), path, hashlib.sha256(payload).hexdigest())

    def summary(self):
        return {"path": self.path, "sha256": self.sha256, "name": self.name,
                "packet_rate_hz": self.rate_hz, "effective_update_hz": self.update_hz,
                "duration_s": self.duration_s, "sample_count": self.count,
                "motor_ids": list(self.motor_ids)}


def file_recipe(data, path, smoothing_mode="none", smoothing_time_ms=20.0, kalman=None):
    """File metadata takes priority over EVERY manual motion/noise/rate input."""
    recipe = reciprocation_recipe()
    recipe.update(name=data.name, motion_source="file", trajectory_path=str(path),
                  smoothing_mode=smoothing_mode, smoothing_time_ms=smoothing_time_ms,
                  kalman=kalman if kalman is not None else recipe['kalman'],
                  rate_hz=data.rate_hz, send_mode="sdk_500" if data.rate_hz == 500 else "custom",
                  duration_s=data.duration_s, cyclic=False, noise_enabled=False,
                  linear_speed=data.approach_linear, rotary_speed=data.approach_rotary)
    for mid in data.motor_ids:
        values, info = data.positions[mid], data.channels[mid]
        recipe["motors"][mid].update(selected=True, start=values[0], end=values[-1],
                                      min=info["min"], max=info["max"])
    return reciprocation_recipe(recipe)


class FileTrajectoryPlan:
    controller = "reciprocation"
    source = "trajectory_file"
    uses_file_timing = True

    def __init__(self, recipe, current, data=None):
        self.recipe = reciprocation_recipe(recipe)
        self.data = data if data is not None else TrajectoryData.load(self.recipe["trajectory_path"])
        if self.recipe["rate_hz"] != self.data.rate_hz:
            raise ValueError("轨迹发包频率与播放方案不一致")
        self.current = {mid: finite(current[mid], mid+" 当前保持位置") for mid in IDS}
        self.selected = list(self.data.motor_ids)
        self.start = {**self.current, **{mid: self.data.positions[mid][0] for mid in self.selected}}
        times = [0.0]
        for mid in self.selected:
            speed = self.data.approach_rotary if mid in ROTARY else self.data.approach_linear
            times.append(35/16*abs(self.start[mid]-self.current[mid])/speed)
            if self.recipe.get('smoothing_mode') == 'kalman_septic' and self.start[mid] != self.current[mid]:
                from a3_kalman_motion import rest_duration
                limits = self.recipe['kalman']['rotary' if mid in ROTARY else 'linear']
                times.append(rest_duration(self.start[mid]-self.current[mid], min(speed, limits['v_max']), limits['a_max'], limits['j_max']))
        self.approach_s = max(times)
        if self.approach_s:
            self.approach_s = max(.05, 2/self.data.rate_hz, self.approach_s)
        self.run_s, self.cycle_s = self.data.duration_s, 0.0
        self.total_s = self.approach_s+self.run_s
        self.groups = {g: {"motor_ids": [mid for mid in self.selected if (mid in ROTARY) == (g == "rotary")],
                           "cycle_s": None, "frequency_hz": None, "run_s": self.run_s}
                       for g in ("linear", "rotary")}
        self.groups = {g: settings for g, settings in self.groups.items() if settings["motor_ids"]}
        self.trajectory_id = "file_"+uuid.uuid4().hex

    def rebase(self, current):
        return type(self)(self.recipe, current, self.data)

    def evaluate(self, elapsed):
        t = max(0.0, finite(elapsed, "播放时间"))
        values = dict(self.current)
        if t < self.approach_s:
            scale = stroke_scale(t/self.approach_s, "s_smooth")
            for mid in self.selected:
                values[mid] += (self.start[mid]-self.current[mid])*scale
            phase, index, file_time = "approach", None, 0.0
        else:
            file_time = min(self.run_s, max(0.0, t-self.approach_s))
            index = min(self.data.count-1, int(math.floor(file_time*self.data.rate_hz+1e-8)))
            for mid in self.selected:
                values[mid] = self.data.positions[mid][index]
            phase = "complete" if t >= self.total_s else "trajectory"
        context = {"controller": self.controller, "motion_source": "file",
                   "trajectory_id": self.trajectory_id, "trajectory_segment_id": "file:"+phase,
                   "phase": phase, "cycle": 0, "elapsed_s": t,
                   "source_frame_index": index, "source_time_s": file_time,
                   "source_duration_s": self.run_s, "source_sample_count": self.data.count,
                   "source_file": self.data.path, "source_sha256": self.data.sha256,
                   "effective_update_hz": self.data.update_hz,
                   "measurement_ids": ({mid: self.data.measurement_ids[mid][index] if mid in self.data.measurement_ids
                                        else int(math.floor(index*self.data.update_hz/self.data.rate_hz+1e-8)) if self.data.update_hz < self.data.rate_hz else None
                                        for mid in self.selected} if index is not None else {}),
                   "group_motion": {g: {"phase": phase, "cycle": 0, "frequency_hz": None, "cycle_s": 0.0}
                                    for g in self.groups},
                   "controlled_motor_ids": self.selected, "targets": {mid: values[mid] for mid in self.selected},
                   "previous_targets": {mid: self.start[mid] for mid in self.selected},
                   "position_frame": "host_ui_output_for_mit", "stop_policy": "hold_file_last_frame_until_stop_sending"}
        return values, context


class SepticTargetSmoother:
    """Causal superposition of finite-time septic step responses.

    y(t) = x_initial + sum(delta_x_i * S7((t-t_i)/window)).
    S7 and its first three derivatives match the constant portions at both ends.
    Every new increment adds a transition; it never restarts the previous one.
    Digital transport still samples this reference and cannot guarantee physical
    motor jerk continuity. No velocity/acceleration/jerk constraints are claimed.
    """
    def __init__(self, initial, window_s):
        self.window = finite(window_s, "平滑过渡时间")
        if self.window <= 0:
            raise ValueError("平滑过渡时间须大于零")
        self.previous, self.settled = dict(initial), dict(initial)
        self.events, self.last_t = deque(), None

    def apply(self, values, t):
        t = finite(t, "平滑时间")
        if self.last_t is not None and t < self.last_t:
            raise ValueError("平滑时间不得倒退")
        self.last_t = t
        while self.events and t-self.events[0][0] >= self.window-1e-12:
            _, delta = self.events.popleft()
            for mid, value in delta.items():
                self.settled[mid] += value
        delta = {mid: values[mid]-self.previous[mid] for mid in values if values[mid] != self.previous[mid]}
        if delta:
            self.events.append((t, delta))
        self.previous = dict(values)
        result = dict(self.settled)
        for start, delta in self.events:
            scale = stroke_scale((t-start)/self.window, "s_smooth")
            for mid, value in delta.items():
                result[mid] += value*scale
        # Exact DC endpoint avoids cumulative floating-point drift over long runs.
        if not self.events:
            self.settled = result = dict(values)
        return result
