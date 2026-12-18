"""Additive UI and I/O observation around the unchanged legacy application."""
from __future__ import annotations

import copy
import hashlib
import json
import math
import os
import struct
import sys
import threading
import time
import webbrowser
from pathlib import Path
import tkinter as tk
from tkinter import filedialog, messagebox, ttk

from a3_hold_experiment import HoldExperimentMixin

from a3_motion import (IDS, ROTARY, LABELS, GROUPS, GROUP_LABELS, MotionPlan, StartPositionPlan,
    reciprocation_recipe, group_settings, save_recipe,
    TRAJECTORY_LABELS, SEND_MODE_LABELS, SDK_PACKET_HZ, CommandSampler, PacketClock,
    sdk_positions, validate_sdk_targets, custom_packet_hz, PositionNoise, SMOOTHING_LABELS, kalman_parameters,
    command_frame_feedback, linear_feedback_polarity)
from a3_trajectory import TrajectoryData, FileTrajectoryPlan, SepticTargetSmoother, file_recipe
from a3_metadata import APP_VERSION, default_mapping, validate_mapping, urdf_info
from a3_capture import PassiveCapture, TELEMETRY_SAVE_HZ, TELEMETRY_SAVE_RATES, recover, now, iso
from a3_network_data import NetworkDataMixin
from a3_collision_ui import CollisionGraspMixin
from a3_feedforward_ui import FeedforwardUiMixin
from a3_feedforward import (FeedforwardSession, options as feedforward_options,
    validate_live_selection as validate_feedforward_selection, decode_capability,
    validate_rate as validate_feedforward_rate, extended_frame, FRESH_S, optional_position_for_history)
from a3_gravity_link import GravityMotorLink


POSITION_FEEDBACK_FRESH_S = 1.0  # SDK 1.1.17 kTelemetryStaleMs.


def position_feedback(payload, base):
    """Decode reported positions only; command caches are never measurements."""
    _, mit_mask, _, mask = struct.unpack_from("<HHII", payload)
    values, invalid = {}, set()
    for i, mid in enumerate(IDS):
        if i < 18 and mask & (1 << i):
            value = struct.unpack_from("<f", payload, 16+i*24)[0]
            if math.isfinite(value):
                values[mid] = value
            else:
                invalid.add(mid)
        elif i >= 18 and len(payload) >= 484 and mit_mask & (1 << (i-18)):
            raw = payload[444+(i-18)*20:464+(i-18)*20]
            if base.mit_ident_ok(raw, i-18):
                value = base.parse_mit_status20(raw)["pos_deg"] / base.MIT_GEAR_RATIO
                if math.isfinite(value):
                    values[mid] = value
                else:
                    invalid.add(mid)
            else:
                invalid.add(mid)
    return values, invalid


TEMPERATURE_TIERS = (
    {"threshold": 120, "label": "三级 >120°C", "bright": "#DC2626", "pale": "#FFF0F0", "text": "#B91C1C", "bright_text": "white"},
    {"threshold": 100, "label": "二级 >100°C（≤120°C）", "bright": "#EA580C", "pale": "#FFF3E8", "text": "#9A3412", "bright_text": "white"},
    {"threshold": 80, "label": "一级 >80°C（≤100°C）", "bright": "#FBBF24", "pale": "#FFFBEB", "text": "#92400E", "bright_text": "#422006"},
)


def temperature_tier(temperature):
    return next((tier for tier in TEMPERATURE_TIERS if temperature > tier["threshold"]), None)


class MotionDeadlineWaiter:
    """Worker-owned Windows high-resolution timer, with a portable fallback."""
    def __init__(self, stop):
        self.stop, self.kernel, self.timer = stop, None, None
        self.priority_changed = False
        self.previous_switch_interval = sys.getswitchinterval()
        if sys.platform == "win32":
            import ctypes
            self.ctypes = ctypes
            kernel = self.kernel = ctypes.WinDLL("kernel32", use_last_error=True)
            kernel.CreateWaitableTimerExW.argtypes = (ctypes.c_void_p, ctypes.c_wchar_p, ctypes.c_ulong, ctypes.c_ulong)
            kernel.CreateWaitableTimerExW.restype = ctypes.c_void_p
            kernel.SetWaitableTimer.argtypes = (ctypes.c_void_p, ctypes.POINTER(ctypes.c_longlong), ctypes.c_long, ctypes.c_void_p, ctypes.c_void_p, ctypes.c_int)
            kernel.SetWaitableTimer.restype = ctypes.c_int
            kernel.WaitForSingleObject.argtypes = (ctypes.c_void_p, ctypes.c_ulong)
            kernel.WaitForSingleObject.restype = ctypes.c_ulong
            kernel.CloseHandle.argtypes = (ctypes.c_void_p,)
            kernel.CloseHandle.restype = ctypes.c_int
            kernel.GetCurrentThread.argtypes = ()
            kernel.GetCurrentThread.restype = ctypes.c_void_p
            kernel.GetThreadPriority.argtypes = (ctypes.c_void_p,)
            kernel.GetThreadPriority.restype = ctypes.c_int
            kernel.SetThreadPriority.argtypes = (ctypes.c_void_p, ctypes.c_int)
            kernel.SetThreadPriority.restype = ctypes.c_int
            self.timer = kernel.CreateWaitableTimerExW(None, None, 0x2, 0x1F0003)
            self.due = ctypes.c_longlong()
            self.thread = kernel.GetCurrentThread()
            self.previous_priority = kernel.GetThreadPriority(self.thread)
            if self.previous_priority < 1:
                self.priority_changed = bool(kernel.SetThreadPriority(self.thread, 1))
        # 500 Hz recording adds a second CPU-bound worker. Allow it to yield
        # before a 2 ms send deadline; restore the process setting on exit.
        sys.setswitchinterval(min(self.previous_switch_interval, .0005))

    def wait(self, deadline):
        while not self.stop.is_set():
            remain = deadline-time.perf_counter()
            if remain <= 0:
                return
            if remain > .02:
                # Low-rate streams must remain promptly interruptible.
                self.stop.wait(min(.02, remain-.01))
                continue
            if self.timer and remain > .0002:
                self.due.value = -max(1, int((remain-.0001)*10_000_000))
                if self.kernel.SetWaitableTimer(self.timer, self.ctypes.byref(self.due), 0, None, None, 0):
                    self.kernel.WaitForSingleObject(self.timer, max(1, math.ceil(remain*1000)+2))
                    continue
            if remain > .0006:
                self.stop.wait(remain-.0004)

    def close(self):
        if self.timer:
            self.kernel.CloseHandle(self.timer)
            self.timer = None
        if self.priority_changed:
            self.kernel.SetThreadPriority(self.thread, self.previous_priority)
        sys.setswitchinterval(self.previous_switch_interval)


class SerialTap:
    """Transparent serial proxy: retains timeouts, partial-write counts and all OTA writes."""
    def __init__(self, serial, app):
        object.__setattr__(self, "raw", serial)
        object.__setattr__(self, "app", app)

    def __getattr__(self, key):
        return getattr(self.raw, key)

    def __setattr__(self, key, val):
        setattr(self.raw, key, val)

    def write(self, data):
        immutable = bytes(data)
        begin = now()
        n, error = None, None
        try:
            n = self.raw.write(data)
            return n
        except Exception as exc:
            error = str(exc)
            raise
        finally:
            ok = n == len(immutable) and error is None
            try:
                self.app._observe_send(immutable, ok, error or (f"partial_write:{n}/{len(immutable)}" if not ok else None), begin, now(), n)
            except Exception as exc:
                self.app._observer_error = str(exc)

    def read(self, *args, **kwargs):
        data = self.raw.read(*args, **kwargs)
        try:
            self.app._observe_receive(data)
        except Exception as exc:
            self.app._observer_error = str(exc)
        return data


def extended_app(BaseApp, base):
    class ExtendedApp(HoldExperimentMixin, FeedforwardUiMixin, CollisionGraspMixin, NetworkDataMixin, BaseApp):
        def __init__(self):
            self._ext_ready = False
            self._motion_thread = None
            self._manual_deadline_waiter = None
            self._motion_stop = threading.Event()
            self._motion_hold = threading.Event()
            self._motion_report = {"phase": "idle"}
            self._motion_guard = threading.RLock()
            self._audit_context = threading.local()
            self._observe_buf = bytearray()
            self._feedback_payload, self._feedback_at = None, 0.0
            self._position_feedback = {}
            self._ff_position_feedback = {}
            self._ff_optional_feedback = {}
            self._ff_feedback_tick = None
            self._ff_feedback_clock_error = None
            self._last_wire_positions = {}
            self._motion_feedback_polarities = {}
            self._motion_feedback_basis = {}
            self._motion_fw_reply = threading.Event()
            self._motion_firmware = None
            self._motion_fw_client = None
            self._ff_cap_client = None
            self._ff_cap_reply = threading.Event()
            self._ff_capability = None
            self._ff_cap_error = None
            self._saving_thread = None
            self._close_requested = False
            self._capture_dirty = False
            self._hot_motors = {}
            self._temperature_received_at = 0.0
            self._temperature_overlays = {}
            super().__init__()
            self.after(150, self._extension_tick)

        def _build_ui(self):
            super()._build_ui()
            self._model = urdf_info(base.APP_DIR)
            self._mapping = default_mapping(self._model)
            self._cap = PassiveCapture(base, self._mapping, self._model)
            source = Path(base.__file__)
            self._cap.app_source_sha256 = hashlib.sha256(source.read_bytes()).hexdigest() if source.is_file() else None
            self.tab_motion = ttk.Frame(self.nb)
            self.tab_capture = ttk.Frame(self.nb)
            self.nb.add(self.tab_motion, text="  往复运动  ")
            self.nb.add(self.tab_capture, text="  数据采集  ")
            motion_panel = self._scrollable_tab(self.tab_motion)
            self._build_motion(motion_panel)
            self._build_hold_experiment(motion_panel, base)
            self._build_capture(self._scrollable_tab(self.tab_capture))
            self.tab_network = ttk.Frame(self.nb)
            self.nb.add(self.tab_network, text="  network_data  ")
            self._build_when_shown(self.tab_network, lambda: self._build_network_data(self._scrollable_tab(self.tab_network)))
            self.tab_current = ttk.Frame(self.nb)
            self.nb.add(self.tab_current, text="  力控抓握·电流监测  ")
            self._build_current_monitor(self._scrollable_tab(self.tab_current), base)
            self._ext_ready = True
            for name, val in tuple(vars(self).items()):
                variables = val if isinstance(val, list) else [val]
                if name.startswith("var_") or name.startswith("rec_"):
                    for var in variables:
                        if isinstance(var, (tk.StringVar, tk.BooleanVar)) and "status" not in name:
                            var.trace_add("write", self._mark_capture_dirty)

        def _mark_capture_dirty(self, *_):
            self._capture_dirty = True

        def _build_uplink_tab(self, parent):
            super()._build_uplink_tab(parent)
            self._temperature_banner = tk.Label(
                parent, text="温度监测：等待有效电机温度；>80°C 一级、>100°C 二级、>120°C 三级（超过 80°C 时闪烁）",
                anchor="w", justify="left", bg="#EDF6FF", fg="#24567B",
                font=("Microsoft YaHei UI", 10, "bold"), padx=12, pady=8)
            self._temperature_banner.pack(fill=tk.X, padx=4, pady=(4, 0), before=self.uplink_tree.master)
            self._temperature_banner.bind("<Configure>", lambda e: self._temperature_banner.configure(wraplength=max(300, e.width-24)))
            self._temperature_tier_box = ttk.Frame(parent)
            self._temperature_tier_box.pack(fill=tk.X, padx=4, before=self.uplink_tree.master)
            self._temperature_tier_labels = {}
            for tier in TEMPERATURE_TIERS:
                label = tk.Label(self._temperature_tier_box, anchor="w", justify="left", bg=tier["pale"], fg=tier["text"],
                    font=("Microsoft YaHei UI", 10, "bold"), padx=12, pady=5)
                label.bind("<Configure>", lambda e, widget=label: widget.configure(wraplength=max(300, e.width-24)))
                self._temperature_tier_labels[tier["threshold"]] = label

        def _observe_temperature(self, payload, received_at):
            # Inspect every received frame, independently of recording and the selected tab.
            mask = struct.unpack_from("<I", payload, 8)[0]
            with self._motion_guard:
                for slot in range(18):
                    raw = payload[12+slot*24:36+slot*24]
                    if not (mask & (1 << slot)) or base.slot_is_open_spin(raw):
                        continue
                    centi = struct.unpack_from("<h", raw, 22)[0]
                    if centi == base.MCU_TEMP_INVALID:
                        continue
                    self._temperature_received_at = received_at
                    if centi > 8000:
                        self._hot_motors[slot] = (centi / 100.0, received_at)
                    else:
                        self._hot_motors.pop(slot, None)

        def _temperature_tick(self):
            with self._motion_guard:
                hot = dict(self._hot_motors)
                received_at = self._temperature_received_at
            stamp = time.perf_counter()
            bright = int(stamp / .4) % 2 == 0
            grouped = {tier["threshold"]: [] for tier in TEMPERATURE_TIERS}
            if hot:
                for slot, (temperature, at) in sorted(hot.items()):
                    m = self._mapping[f"S{slot:02d}"]
                    stale = stamp-at > 1.0 or self._client is None
                    tier = temperature_tier(temperature)
                    grouped[tier["threshold"]].append(f"{m['finger_name_zh']} {m['joint_name_zh']}（{m['bus']} M{m['local_id']} / S{slot:02d}）{temperature:.2f}°C" + ("［最后超温值，反馈未更新］" if stale else ""))
                highest = temperature_tier(max(value[0] for value in hot.values()))
                self._temperature_banner.configure(text=f"超温电机 {len(hot)} 台 · 超过 80°C 开始闪烁；各电机按当前最高档归类",
                    fg=highest["text"], bg=highest["pale"])
            else:
                status = "等待有效电机温度" if not received_at else "温度反馈未更新" if stamp-received_at > 1.0 or self._client is None else "当前有效温度未超过 80°C"
                self._temperature_banner.configure(text="温度监测：" + status + "；>80°C 一级、>100°C 二级、>120°C 三级", fg="#24567B", bg="#EDF6FF")
            # Repack in severity order when motors enter, leave or change tiers.
            for label in self._temperature_tier_labels.values():
                label.pack_forget()
            for tier in TEMPERATURE_TIERS:
                descriptions = grouped[tier["threshold"]]
                if descriptions:
                    label = self._temperature_tier_labels[tier["threshold"]]
                    label.configure(text=tier["label"] + "：" + "；".join(descriptions))
                    label.pack(fill=tk.X, pady=(0, 2))
            visible = self.nb.select() == str(self.tab_up)
            tree = self.uplink_tree
            for slot, label in self._temperature_overlays.items():
                if slot not in hot or not visible:
                    label.place_forget()
            if not visible:
                return
            for slot, (temperature, _) in hot.items():
                iid = self._uplink_iids[slot]
                bounds = tree.bbox(iid, "temp")
                label = self._temperature_overlays.get(slot)
                if not bounds:
                    if label is not None:
                        label.place_forget()
                    continue
                x, y, width, height = bounds
                left, right = max(0, x), min(tree.winfo_width(), x+width)
                if right <= left:
                    if label is not None:
                        label.place_forget()
                    continue
                if label is None:
                    label = tk.Label(tree, font=base.TELEM_FONT_BOLD, borderwidth=0, padx=0, pady=0)
                    label.bind("<Button-1>", lambda e, row=iid: tree.selection_set(row))
                    label.bind("<MouseWheel>", lambda e: tree.yview_scroll(int(-e.delta/120), "units"))
                    self._temperature_overlays[slot] = label
                tier = temperature_tier(temperature)
                label.configure(text=f"{temperature:.2f} °C", bg=tier["bright"] if bright else tier["pale"],
                    fg=tier["bright_text"] if bright else tier["text"])
                label.place(x=left, y=y, width=right-left, height=height)
                label.lift()

        def _build_motion(self, parent):
            card = ttk.LabelFrame(parent, text="往复运动 / 轨迹播放 · 可选七次多项式平滑", padding=12)
            card.pack(fill=tk.X, padx=4, pady=4)
            ttk.Label(card, text="手动往复产生分段直线位置目标；文件播放使用文件中的原始目标。先取得目标（含已设置的噪声），再按平滑选项处理。未参与运动的轴保持已有目标，每包发送全部 20 槽。", wraplength=1150).pack(anchor="w")
            controls = ttk.Frame(card)
            controls.pack(fill=tk.X, pady=10)
            self.rec_name = tk.StringVar(value="耐久往复")
            self.rec_linear = tk.StringVar(value="2")
            self.rec_rotary = tk.StringVar(value="10")
            self.rec_linear_mode = tk.StringVar(value="speed")
            self.rec_rotary_mode = tk.StringVar(value="speed")
            self.rec_linear_frequency = tk.StringVar(value="")
            self.rec_rotary_frequency = tk.StringVar(value="")
            self.rec_duration = tk.StringVar(value="60")
            self.rec_rate = tk.StringVar(value="500")
            self.rec_custom_rate = tk.StringVar(value="500")
            self.rec_trajectory_mode = tk.StringVar(value=SMOOTHING_LABELS["none"])
            self.rec_smoothing_ms = tk.StringVar(value="20")
            self._rec_kalman = self._load_kalman_defaults()
            self.rec_use_file = tk.BooleanVar(value=False)
            self.rec_trajectory_path = tk.StringVar(value="")
            self.rec_file_detail = tk.StringVar(value="未加载逐帧轨迹；加载文件不会自动运动。")
            self._trajectory_data = None
            self._motion_manual_widgets = []
            self.rec_send_mode = tk.StringVar(value=SEND_MODE_LABELS["sdk_500"])
            self.rec_cyclic = tk.BooleanVar(value=True)
            self.rec_noise_enabled = tk.BooleanVar(value=False)
            self.rec_noise_linear = tk.StringVar(value="0.05")
            self.rec_noise_rotary = tk.StringVar(value="0.2")
            for i, (label, var, width) in enumerate((("方案名", self.rec_name, 14),
                ("运行时间 s", self.rec_duration, 8))):
                ttk.Label(controls, text=label).grid(row=0, column=i*2, padx=(0, 5), sticky="w")
                entry = ttk.Entry(controls, textvariable=var, width=width)
                entry.grid(row=0, column=i*2+1, padx=(0, 12))
                if var is self.rec_duration:
                    self._motion_manual_widgets.append(entry)
            ttk.Label(controls, text="发包频率 Hz").grid(row=0, column=4, padx=(0, 5))
            ttk.Entry(controls, textvariable=self.rec_rate, width=7, state="readonly").grid(row=0, column=5)
            modes = ttk.Frame(card)
            modes.pack(fill=tk.X, pady=(0, 8))
            ttk.Label(modes, text="平滑逻辑").pack(side=tk.LEFT)
            self.rec_trajectory_combo = ttk.Combobox(modes, textvariable=self.rec_trajectory_mode,
                values=tuple(SMOOTHING_LABELS.values()), state="readonly", width=18)
            self.rec_trajectory_combo.pack(side=tk.LEFT, padx=(6, 20))
            ttk.Label(modes, text="发送模式").pack(side=tk.LEFT)
            self.rec_send_combo = ttk.Combobox(modes, textvariable=self.rec_send_mode,
                values=tuple(SEND_MODE_LABELS.values()), state="readonly", width=28)
            self.rec_send_combo.pack(side=tk.LEFT, padx=6)
            ttk.Label(modes, text="自定义 Hz").pack(side=tk.LEFT, padx=(12, 5))
            self.rec_custom_rate_entry = ttk.Spinbox(modes, textvariable=self.rec_custom_rate,
                from_=1, to=500, increment=1, width=8, state="disabled")
            self.rec_custom_rate_entry.pack(side=tk.LEFT)
            self.rec_custom_rate_entry.bind("<Return>", self._commit_custom_rate)
            ttk.Label(modes, text="整数 1～500；超过 500 自动取 500").pack(side=tk.LEFT, padx=8)
            source = ttk.Frame(card)
            source.pack(fill=tk.X, pady=(0, 8))
            self.rec_file_check = ttk.Checkbutton(source, text="根据轨迹运动", variable=self.rec_use_file,
                command=self._refresh_motion_preview)
            self.rec_file_check.pack(side=tk.LEFT)
            ttk.Entry(source, textvariable=self.rec_trajectory_path, state="readonly", width=52).pack(side=tk.LEFT, padx=8)
            self.btn_trajectory_load = ttk.Button(source, text="选择轨迹…", command=self._load_trajectory_file)
            self.btn_trajectory_load.pack(side=tk.LEFT)
            ttk.Label(source, text="平滑过渡 ms").pack(side=tk.LEFT, padx=(16, 6))
            self.rec_smoothing_entry = ttk.Spinbox(source, textvariable=self.rec_smoothing_ms,
                from_=2, to=1000, increment=2, width=7)
            self.rec_smoothing_entry.pack(side=tk.LEFT)
            self.btn_kalman_settings = ttk.Button(source, text="卡尔曼／运动约束…", command=self._kalman_dialog)
            self.btn_kalman_settings.pack(side=tk.LEFT, padx=10)
            ttk.Label(card, textvariable=self.rec_file_detail, wraplength=1150).pack(anchor="w", pady=(0, 6))
            self.rec_mode_hint = tk.StringVar()
            ttk.Label(card, textvariable=self.rec_mode_hint, wraplength=1150).pack(anchor="w", pady=(0, 6))
            noise = ttk.Frame(card)
            noise.pack(fill=tk.X, pady=(0, 8))
            noise_check = ttk.Checkbutton(noise, text="叠加高斯白噪声", variable=self.rec_noise_enabled,
                command=self._queue_motion_preview)
            noise_check.pack(side=tk.LEFT, padx=(0, 16))
            self._motion_manual_widgets.append(noise_check)
            self.rec_noise_entries = []
            for label, var in (("直线 σ mm", self.rec_noise_linear), ("旋转 σ °", self.rec_noise_rotary)):
                ttk.Label(noise, text=label).pack(side=tk.LEFT)
                entry = ttk.Entry(noise, textvariable=var, width=8, state="disabled")
                entry.pack(side=tk.LEFT, padx=(6, 16))
                self.rec_noise_entries.append(entry)
            ttk.Label(card, text="噪声 N(0, σ²)：仅往复阶段勾选轴每包独立叠加，受位置范围限幅；初始位置过渡和保持不加噪。参数在开始／保存时读取。",
                wraplength=1150).pack(anchor="w", pady=(0, 6))
            self._build_feedforward(card)
            rates = ttk.Frame(card)
            rates.pack(fill=tk.X, pady=(0, 8))
            self._motion_fields_updating = False
            self._motion_preview_pending = None
            self._motion_inputs, self._motion_entries = {}, {}
            self.rec_trajectory_mode.trace_add("write", self._queue_motion_preview)
            self.rec_send_mode.trace_add("write", self._queue_motion_preview)
            self.rec_custom_rate.trace_add("write", self._queue_motion_preview)
            self.rec_noise_linear.trace_add("write", self._queue_motion_preview)
            self.rec_noise_rotary.trace_add("write", self._queue_motion_preview)
            self.rec_smoothing_ms.trace_add("write", self._queue_motion_preview)
            for r, group in enumerate(GROUPS):
                inputs = {"mode": getattr(self, f"rec_{group}_mode"), "speed": getattr(self, f"rec_{group}"),
                          "frequency_hz": getattr(self, f"rec_{group}_frequency"), "preview": tk.StringVar()}
                self._motion_inputs[group] = inputs
                self._motion_entries[group] = {}
                ttk.Label(rates, text=GROUP_LABELS[group] + "电机", font=("Microsoft YaHei UI", 9, "bold")).grid(row=r, column=0, padx=(0, 12), pady=4, sticky="w")
                for c, key, mode, label in ((1, "speed", "speed", "峰值速度 " + ("mm/s" if group == "linear" else "°/s")),
                                             (3, "frequency_hz", "frequency", "往复频率 Hz")):
                    radio = ttk.Radiobutton(rates, text=label, variable=inputs["mode"], value=mode,
                        command=lambda g=group: self._motion_mode_changed(g))
                    radio.grid(row=r, column=c, padx=(0, 5), sticky="w")
                    self._motion_manual_widgets.append(radio)
                    entry = ttk.Entry(rates, textvariable=inputs[key], width=12)
                    entry.grid(row=r, column=c+1, padx=(0, 16))
                    self._motion_entries[group][key] = entry
                ttk.Label(rates, textvariable=inputs["preview"]).grid(row=r, column=5, sticky="w")
                for key in ("mode", "speed", "frequency_hz"):
                    inputs[key].trace_add("write", self._queue_motion_preview)
            ttk.Label(card, text="手动原始目标：峰值速度 = 2 × 同组选中轴最大行程 × 往复频率，同组同步。平滑选择不改变原始周期；七次平滑会带来有限滞后，不再用更换波形代替平滑。", wraplength=1150).pack(anchor="w", pady=(0, 6))
            cyclic = ttk.Checkbutton(card, text="周期运行（取消勾选＝单次完整往返）", variable=self.rec_cyclic)
            cyclic.pack(anchor="w")
            self._motion_manual_widgets.append(cyclic)
            ttk.Label(card, text="到达起点后计时；两组保持各自频率，到时各完成当前一轮后保持起点。时间 0：周期模式无限运行；单次模式各走一轮，不受运行时间影响。命令发送频率是每秒下发次数。", wraplength=1150).pack(anchor="w", pady=(4, 0))
            ttk.Label(card, text="位置单位 mm / °，MIT 为输出轴角度。文件模式忽略手动起终点、选中轴、速度、周期、运行时间、发送模式及噪声开关；先预定位，再按文件频率播放。普通七次平滑末尾另需一个过渡时间；卡尔曼模式按运动约束收敛，可能需要更长时间。", wraplength=1150).pack(anchor="w", pady=(4, 0))
            row = ttk.Frame(card)
            row.pack(fill=tk.X, pady=(10, 0))
            self.btn_motion_initial = ttk.Button(row, text="到达初始位置", command=self._go_motion_start)
            self.btn_motion_initial.pack(side=tk.LEFT, padx=(0, 8))
            self.btn_motion_start = ttk.Button(row, text="开始往复", command=self._start_motion, style="Accent.TButton")
            self.btn_motion_start.pack(side=tk.LEFT)
            self.btn_motion_hold = ttk.Button(row, text="停止往复 · 持续保持", command=self._hold_motion)
            self.btn_motion_hold.pack(side=tk.LEFT, padx=8)
            self.btn_motion_stop = ttk.Button(row, text="停止发送", command=self._stop_motion)
            self.btn_motion_stop.pack(side=tk.LEFT)
            ttk.Button(row, text="保存方案…", command=self._save_recipe).pack(side=tk.LEFT, padx=(24, 8))
            ttk.Button(row, text="读取方案…", command=self._load_recipe).pack(side=tk.LEFT)
            for text, selected in (("全部选择", True), ("全部取消", False)):
                button = ttk.Button(row, text=text, command=lambda v=selected: self._select_motion(v))
                button.pack(side=tk.RIGHT, padx=4)
                self._motion_manual_widgets.append(button)
            self.rec_status = tk.StringVar(value="就绪 · 到达初始位置＝勾选轴平滑前往表格起点后保持；不执行机械回零。加载方案不会自动运动。")
            ttk.Label(card, textvariable=self.rec_status, wraplength=1150).pack(anchor="w", pady=(10, 0))
            table = ttk.LabelFrame(parent, text="起点、终点与可编辑范围", padding=8)
            table.pack(fill=tk.X, padx=4, pady=6)
            self.rec_rows = {}
            self.rec_actual, self.rec_target = {}, {}
            for mid, cfg in reciprocation_recipe()["motors"].items():
                row = {key: tk.BooleanVar(value=val) if key == "selected" else tk.StringVar(value="" if val is None else str(val)) for key, val in cfg.items()}
                self.rec_rows[mid] = row
                for v in row.values():
                    v.trace_add("write", self._mark_capture_dirty)
                for key in ("selected", "start", "end"):
                    row[key].trace_add("write", self._queue_motion_preview)
                self.rec_actual[mid], self.rec_target[mid] = tk.StringVar(value="—"), tk.StringVar(value="—")
            self._build_when_shown(self.tab_motion, lambda: self._build_motor_table(table))
            self._refresh_motion_preview()

        def _build_motor_table(self, table):
            columns = ("运动", "手指 / 关节 / 槽位", "物理地址", "单位", "起点", "终点", "最小", "最大", "当前反馈", "正在下发")
            for c, title in enumerate(columns):
                ttk.Label(table, text=title, font=("Microsoft YaHei UI", 9, "bold")).grid(row=0, column=c, padx=7, pady=5, sticky="w")
            for r, (mid, row) in enumerate(self.rec_rows.items(), 1):
                m = self._mapping[mid]
                select = ttk.Checkbutton(table, variable=row["selected"])
                select.grid(row=r, column=0)
                self._motion_manual_widgets.append(select)
                ttk.Label(table, text=LABELS[mid]).grid(row=r, column=1, sticky="w", padx=7, pady=3)
                address = f"{m['bus']} M{m['local_id']}" + (f" / 0x{m['can_id']:03X}" if mid.startswith("MIT") else "")
                ttk.Label(table, text=address).grid(row=r, column=2, sticky="w", padx=7)
                ttk.Label(table, text=m["unit"]).grid(row=r, column=3, padx=7)
                for c, key in enumerate(("start", "end", "min", "max"), 4):
                    entry = ttk.Entry(table, textvariable=row[key], width=9)
                    entry.grid(row=r, column=c, padx=6)
                    self._motion_manual_widgets.append(entry)
                ttk.Label(table, textvariable=self.rec_actual[mid], width=10).grid(row=r, column=8, padx=7)
                ttk.Label(table, textvariable=self.rec_target[mid], width=10).grid(row=r, column=9, padx=7)
            self._motion_control_states = None
            self._sync_motion_input_states()

        def _motion_mode_changed(self, group):
            inputs = self._motion_inputs[group]
            key = "speed" if inputs["mode"].get() == "speed" else "frequency_hz"
            try:
                value = float(inputs[key].get())
                valid = math.isfinite(value) and value > 0
            except ValueError:
                valid = False
            if not valid:
                inputs[key].set("0.5" if key == "frequency_hz" else ("2" if group == "linear" else "10"))
            self._queue_motion_preview()

        def _queue_motion_preview(self, *_):
            if self._motion_fields_updating:
                return
            self._capture_dirty = True
            if self._motion_preview_pending is None:
                self._motion_preview_pending = self.after_idle(self._refresh_motion_preview)

        def _commit_custom_rate(self, *_):
            if self.rec_send_mode.get() != SEND_MODE_LABELS["custom"]:
                return
            try:
                self.rec_custom_rate.set(f"{custom_packet_hz(self.rec_custom_rate.get()):g}")
            except ValueError as exc:
                messagebox.showerror("自定义频率", str(exc))
            self._refresh_motion_preview()

        def _load_trajectory_file(self):
            path = filedialog.askopenfilename(title="读取逐帧轨迹", filetypes=[("JSON 轨迹", "*.json")])
            if not path:
                return
            try:
                data = TrajectoryData.load(path)
                self._trajectory_data = data
                self.rec_trajectory_path.set(str(path))
                self.rec_use_file.set(True)
                self._refresh_motion_preview()
                self.rec_status.set("轨迹已校验并加载到内存；点击开始才发送。文件包含的噪声不会再叠加。")
            except Exception as exc:
                messagebox.showerror("读取轨迹", str(exc))

        def _kalman_defaults_path(self):
            return base.DOWNLINK_INITIAL_CONFIG_PATH.with_name("kalman_defaults.json")

        def _load_kalman_defaults(self):
            path = self._kalman_defaults_path()
            try:
                with path.open(encoding="utf-8-sig") as stream:
                    document = json.load(stream)
                if not isinstance(document, dict) or document.get("schema") != "a3_kalman_defaults_v1":
                    raise ValueError("卡尔曼默认参数文件格式不正确")
                settings = kalman_parameters(document["parameters"])
            except FileNotFoundError:
                return kalman_parameters()
            except (OSError, ValueError, TypeError, KeyError, OverflowError) as exc:
                self._log(f"卡尔曼默认参数未加载，使用出厂参数：{path}；{exc}")
                return kalman_parameters()
            self._log(f"已加载卡尔曼默认参数：{path}")
            return settings

        def _save_kalman_defaults(self, parameters):
            settings = kalman_parameters(parameters)
            path = self._kalman_defaults_path()
            path.parent.mkdir(parents=True, exist_ok=True)
            temporary = path.with_name(f".{path.name}.{time.time_ns()}.tmp")
            try:
                with temporary.open("x", encoding="utf-8", newline="\n") as stream:
                    json.dump({"schema": "a3_kalman_defaults_v1", "parameters": settings}, stream,
                              ensure_ascii=False, allow_nan=False, indent=2)
                    stream.write("\n")
                    stream.flush()
                    os.fsync(stream.fileno())
                temporary.replace(path)
            finally:
                if temporary.exists():
                    temporary.unlink()
            return path

        def _kalman_dialog(self):
            if self._motion_active():
                return
            window = tk.Toplevel(self)
            window.title("7次+卡尔曼滤波：目标估计与运动约束")
            window.transient(self)
            body = ttk.Frame(window, padding=16)
            body.pack(fill=tk.BOTH, expand=True)
            ttk.Label(body, text="已选版本：预测上限40 ms，直线停止死区±0.5 mm；预测时间与基础规划时长独立。\n启停识别、自适应Q/R后生成连续七次参考；仅此模式生效。旋转轴不套用毫米死区。", wraplength=800).grid(row=0,column=0,columnspan=4,sticky="w",pady=(0,10))
            settings = kalman_parameters(self._rec_kalman)
            fields = {}
            for r,(key,label) in enumerate((("horizon_ms","基础规划时长 ms"),("replan_ms","最小重规划间隔 ms"),("jump_sigma","突变统计门限 σ")),1):
                ttk.Label(body,text=label).grid(row=r,column=0,sticky="w",pady=3)
                fields[key] = tk.StringVar(value=f"{settings[key]:g}")
                ttk.Entry(body,textvariable=fields[key],width=14).grid(row=r,column=1,sticky="w",padx=8)
            ttk.Label(body,text="参数").grid(row=4,column=0,sticky="w",pady=(14,4))
            ttk.Label(body,text="直线（mm、s）").grid(row=4,column=1)
            ttk.Label(body,text="旋转（输出轴 °、s）").grid(row=4,column=2)
            descriptions = (("q","过程噪声强度 q","Q(dt)=q·[[dt³/3, dt²/2], [dt²/2, dt]]"),
                ("r","初始测量位置方差 R","单位 mm²／°²；随后按可信静止／匀速段缓慢自适应"),
                ("v_max","参考最大速度","mm/s／°/s；独立于原始目标速度"),
                ("a_max","参考最大加速度","mm/s²／°/s²"),
                ("j_max","参考最大 jerk","mm/s³／°/s³"),
                ("jump","突变绝对门限","mm／°；超过绝对门限和统计门限才待确认"))
            for row,(key,label,hint) in enumerate(descriptions,5):
                ttk.Label(body,text=label).grid(row=row,column=0,sticky="w",pady=4)
                for col,group in enumerate(GROUPS,1):
                    fields[group,key] = tk.StringVar(value=f"{settings[group][key]:g}")
                    ttk.Entry(body,textvariable=fields[group,key],width=14).grid(row=row,column=col,padx=8)
                ttk.Label(body,text=hint,wraplength=390).grid(row=row,column=3,sticky="w",padx=10)
            ttk.Label(body,text="40 ms是预测上限，不是固定延迟；启停疑似时减小预测，停止需独立测量确认。死区在连续制动完成后锁定参考，可能保留小幅位置偏差。\n停止往复会完成已有合格轨迹及制动段后保持；停止发送立即结束发包。到达初始位置仍从新鲜实际位置平滑定位至精确目标。",wraplength=820).grid(row=11,column=0,columnspan=4,sticky="w",pady=14)
            ttk.Label(body,text="应用：仅本次使用；保存为默认：应用并保存，下次启动自动读取。恢复默认后需再次保存，才会覆盖已保存参数。",wraplength=820).grid(row=12,column=0,columnspan=4,sticky="w",pady=(0,10))
            buttons=ttk.Frame(body)
            buttons.grid(row=13,column=0,columnspan=4,sticky="e")
            def fill_defaults():
                defaults=kalman_parameters()
                for key,var in fields.items():
                    value=defaults[key[0]][key[1]] if isinstance(key,tuple) else defaults[key]
                    var.set(f"{value:g}")
            def apply(save_defaults=False):
                if self._motion_active():
                    messagebox.showerror("参数", "运动已开始，请先停止发送",parent=window)
                    return
                try:
                    raw={key:fields[key].get() for key in ('horizon_ms','replan_ms','jump_sigma')}
                    raw.update({group:{key:fields[group,key].get() for key,_,_ in descriptions} for group in GROUPS})
                    settings=kalman_parameters(raw)
                    if save_defaults:
                        path=self._save_kalman_defaults(settings)
                    self._rec_kalman=settings
                    self._refresh_motion_preview()
                    self._capture_dirty=True
                    window.destroy()
                    if save_defaults:
                        self._log(f"已保存卡尔曼默认参数：{path}")
                        messagebox.showinfo("保存默认参数",f"已应用并保存参数，下次启动将自动读取：\n{path}",parent=self)
                except (OSError, ValueError, TypeError, OverflowError) as exc:
                    messagebox.showerror("参数",str(exc),parent=window)
            ttk.Button(buttons,text="恢复默认",command=fill_defaults).pack(side=tk.LEFT,padx=8)
            ttk.Button(buttons,text="取消",command=window.destroy).pack(side=tk.LEFT,padx=8)
            ttk.Button(buttons,text="应用",command=apply).pack(side=tk.LEFT)
            ttk.Button(buttons,text="保存为默认",command=lambda: apply(True)).pack(side=tk.LEFT,padx=(8,0))
            window.grab_set()

        def _sync_motion_input_states(self):
            active = self._motion_active()
            file_mode = self.rec_use_file.get()
            controls = (active, file_mode, self.rec_noise_enabled.get(), self.rec_send_mode.get(),
                        self.rec_trajectory_mode.get(), tuple(row['mode'].get() for row in self._motion_inputs.values()),
                        len(getattr(self, '_ff_widgets', [])))
            if controls == getattr(self, '_motion_control_states', None):
                return
            self._motion_control_states = controls
            for widget in getattr(self, '_ff_widgets', []):
                widget.configure(state='disabled' if active else 'normal')
            manual = not active and not file_mode
            for widget in self._motion_manual_widgets:
                widget.configure(state="normal" if manual else "disabled")
            for group, entries in self._motion_entries.items():
                mode = self._motion_inputs[group]["mode"].get()
                for key, entry in entries.items():
                    state = "disabled" if not manual else "normal" if (key == "speed") == (mode == "speed") else "readonly"
                    entry.configure(state=state)
            for entry in self.rec_noise_entries:
                entry.configure(state="normal" if manual and self.rec_noise_enabled.get() else "disabled")
            self.rec_send_combo.configure(state="readonly" if manual else "disabled")
            self.rec_custom_rate_entry.configure(state="normal" if manual and self.rec_send_mode.get() == SEND_MODE_LABELS["custom"] else "disabled")
            self.rec_trajectory_combo.configure(state="disabled" if active else "readonly")
            self.rec_smoothing_entry.configure(state="normal" if not active and self.rec_trajectory_mode.get() == SMOOTHING_LABELS["septic"] else "disabled")
            self.btn_kalman_settings.configure(state="normal" if not active and self.rec_trajectory_mode.get() == SMOOTHING_LABELS["kalman_septic"] else "disabled")
            self.rec_file_check.configure(state="disabled" if active else "normal")
            self.btn_trajectory_load.configure(state="disabled" if active else "normal")
            self.btn_motion_start.configure(text="开始轨迹" if file_mode else "开始往复")
            self.btn_motion_hold.configure(text="停止往复 · 制动后保持" if self.rec_trajectory_mode.get() == SMOOTHING_LABELS['kalman_septic'] else "停止往复 · 持续保持")

        def _refresh_motion_preview(self):
            if self._motion_preview_pending is not None:
                self.after_cancel(self._motion_preview_pending)
                self._motion_preview_pending = None
            self._motion_fields_updating = True
            try:
                self._sync_motion_input_states()
                smoothing = self.rec_trajectory_mode.get() == SMOOTHING_LABELS["septic"]
                smooth_hint = (f"七次多项式对目标增量连续叠加，过渡 {self.rec_smoothing_ms.get()} ms；有限滞后，末尾继续收敛。"
                               if smoothing else "不使用平滑：直接发送采样后的原始目标（含轨迹自身噪声）。")
                if self.rec_trajectory_mode.get() == SMOOTHING_LABELS['kalman_septic']:
                    settings=self._rec_kalman
                    smooth_hint=(f"预测上限40 ms＋直线停止死区±0.5 mm；启停识别、自适应Q/R，重复包不重复校正。七次重规划继承 p/v/a/jerk，基础 {settings['horizon_ms']:g} ms、间隔 ≥{settings['replan_ms']:g} ms。"
                                 "连续制动后锁定死区，可能保留小幅位置偏差；定位仍到精确目标。参数见“卡尔曼／运动约束”。")
                if self.rec_use_file.get():
                    data = self._trajectory_data
                    if data is None:
                        self.rec_rate.set("—")
                        self.rec_file_detail.set("请先选择逐帧轨迹 JSON。手动运动和噪声设置不参与文件播放。")
                        self.rec_mode_hint.set("文件未加载；不能开始。"+smooth_hint)
                    else:
                        self.rec_rate.set(f"{data.rate_hz:g}")
                        self.rec_file_detail.set(f"{data.name} · {data.duration_s:g} s · {data.count} 帧（含末端点） · 发包 {data.rate_hz:g} Hz / 原始更新 {data.update_hz:g} Hz · {len(data.motor_ids)} 轴 · 已完整校验范围")
                        self.rec_mode_hint.set("按文件时间戳取原始帧，重复帧保持；不插值、不额外加噪。"+smooth_hint)
                    for inputs in self._motion_inputs.values():
                        inputs["preview"].set("文件模式：以下手动参数不参与运动")
                    return
                self.rec_file_detail.set("手动往复：根据下表产生分段直线目标。文件模式可使用任意符合格式的预设轨迹。")
                raw = {"motors": {mid: {k: v.get() for k, v in row.items()} for mid, row in self.rec_rows.items()},
                    "trajectory_mode": "linear"}
                custom = self.rec_send_mode.get() == SEND_MODE_LABELS["custom"]
                pseudo = self.rec_send_mode.get() == SEND_MODE_LABELS["pseudo_500"]
                self.rec_custom_rate_entry.configure(state="normal" if custom and not self._motion_active() else "disabled")
                for entry in getattr(self, "rec_noise_entries", ()):
                    entry.configure(state="normal" if self.rec_noise_enabled.get() and not self._motion_active() else "disabled")
                if custom:
                    try:
                        hz = custom_packet_hz(self.rec_custom_rate.get())
                        if float(self.rec_custom_rate.get()) > SDK_PACKET_HZ:
                            self.rec_custom_rate.set("500")
                        self.rec_rate.set(f"{hz:g}")
                        hint = f"自定义 {hz:g} Hz：每 {1000/hz:.6g} ms 发包并采样所选轨迹；运动周期不随发包频率缩放。"
                    except ValueError as exc:
                        self.rec_rate.set("—")
                        hint = "输入错误："+str(exc)+"；不能开始或保存方案。"
                else:
                    self.rec_rate.set("500")
                    hint = "每 2 ms 发包；原始位置" + ("每 20 ms 更新（正常约保持 10 包，50 Hz），之后按平滑选项处理。" if pseudo else "每 2 ms 更新（500 Hz）。")
                self.rec_mode_hint.set(hint+smooth_hint)
                for group, inputs in self._motion_inputs.items():
                    mode = inputs["mode"].get()
                    for key in ("mode", "speed", "frequency_hz"):
                        raw[f"{group}_{key}"] = inputs[key].get()
                    for key in ("speed", "frequency_hz"):
                        enabled = (key == "speed") == (mode == "speed")
                        self._motion_entries[group][key].configure(state="normal" if enabled else "readonly")
                    derived = "frequency_hz" if mode == "speed" else "speed"
                    try:
                        settings = group_settings(raw, group)
                        value = settings["frequency_hz" if mode == "speed" else "peak_speed"]
                        inputs[derived].set(f"{value:.10g}" if value is not None else "—")
                        if not settings["motor_ids"]:
                            preview = "勾选电机后显示行程与周期"
                        elif not settings["max_stroke"]:
                            preview = "起终点相同：到达起点后持续保持"
                        else:
                            unit = "mm" if group == "linear" else "°"
                            preview = f"最大行程 {settings['max_stroke']:.6g} {unit} · {settings['cycle_s']:.6g} s/轮"
                        inputs["preview"].set(preview)
                    except ValueError as exc:
                        inputs[derived].set("—")
                        inputs["preview"].set(str(exc))
            finally:
                self._motion_fields_updating = False
                self._sync_motion_input_states()

        def _build_capture(self, parent):
            box = ttk.LabelFrame(parent, text="独立采集 · 任意页面、任意运动均可记录", padding=16)
            box.pack(fill=tk.X, padx=4, pady=4)
            rates = "、".join(f"{hz} Hz（{1000 // hz} ms）" for hz in TELEMETRY_SAVE_RATES)
            ttk.Label(box, text=f"遥测采集可选 {rates}。按 H7 上报时钟每个周期最多保存一帧，保留真实收包时间。"
                      "先开始录制，再使用任意控制功能。命令、保护等事件完整记录，异常时保留 JSONL 恢复日志。",
                      wraplength=1050).pack(anchor="w")
            form = ttk.Frame(box)
            form.pack(fill=tk.X, pady=12)
            ttk.Label(form, text="保存目录").grid(row=0, column=0, sticky="w")
            ttk.Entry(form, textvariable=self.var_cap_dir, width=65).grid(row=0, column=1, sticky="ew", padx=10)
            ttk.Button(form, text="浏览…", command=self._on_cap_browse).grid(row=0, column=2)
            ttk.Label(form, text="采集名称").grid(row=1, column=0, sticky="w", pady=10)
            ttk.Entry(form, textvariable=self.var_cap_name, width=36).grid(row=1, column=1, sticky="w", padx=10)
            rate = ttk.Frame(form)
            rate.grid(row=1, column=2, sticky="e")
            ttk.Label(rate, text="采集频率 Hz").pack(side=tk.LEFT, padx=(0, 8))
            self.var_cap_hz = tk.StringVar(value=str(TELEMETRY_SAVE_HZ))
            self.capture_rate_combo = ttk.Combobox(rate, textvariable=self.var_cap_hz,
                values=tuple(str(hz) for hz in TELEMETRY_SAVE_RATES), width=8, state="readonly")
            self.capture_rate_combo.pack(side=tk.LEFT)
            form.columnconfigure(1, weight=1)
            context = ttk.Frame(box)
            context.pack(fill=tk.X)
            self.var_test_operator = tk.StringVar()
            self.var_test_load = tk.StringVar()
            self.var_test_note = tk.StringVar()
            for c, (label, var) in enumerate((("操作者", self.var_test_operator), ("载荷／装夹描述", self.var_test_load), ("备注", self.var_test_note))):
                ttk.Label(context, text=label).grid(row=0, column=c*2, padx=(0, 6))
                ttk.Entry(context, textvariable=var, width=23).grid(row=0, column=c*2+1, padx=(0, 16))
            row = ttk.Frame(box)
            row.pack(fill=tk.X, pady=14)
            self.btn_capture_start2 = ttk.Button(row, text="开始录制", command=self._on_cap_start, style="Accent.TButton")
            self.btn_capture_start2.pack(side=tk.LEFT)
            self.btn_capture_stop2 = ttk.Button(row, text="停止并保存", command=self._on_cap_stop)
            self.btn_capture_stop2.pack(side=tk.LEFT, padx=8)
            ttk.Button(row, text="记录标注", command=self._capture_annotation).pack(side=tk.LEFT)
            ttk.Button(row, text="打开数据查看网页", command=self._open_viewer).pack(side=tk.LEFT, padx=(24, 8))
            ttk.Button(row, text="恢复临时日志…", command=self._recover_capture).pack(side=tk.LEFT)
            ttk.Label(box, textvariable=self.var_cap_status, wraplength=1050, font=("Microsoft YaHei UI", 11, "bold")).pack(anchor="w", pady=8)
            self.var_capture_detail = tk.StringVar(value="20 槽：14 直线 + 6 旋转 · 待接收遥测")
            ttk.Label(box, textvariable=self.var_capture_detail, wraplength=1050).pack(anchor="w")
            identity = ttk.LabelFrame(parent, text="映射与数据质量", padding=16)
            identity.pack(fill=tk.X, padx=4, pady=8)
            ttk.Label(identity, text="CAN1：小指 DIP/PIP/MCP、无名指 DIP/PIP/MCP、小指侧摆、无名指侧摆\nCAN2：中指 DIP/PIP/MCP、食指 DIP/PIP/MCP、中指侧摆、食指侧摆\nCAN3：M1 拇指 PIP、M2 拇指 MCP；外置 MIT M1 横摆、M2 向掌心运动。", wraplength=1050).pack(anchor="w")
            ttk.Label(identity, text="左右手、实物装配编号与 URDF 绑定可在下方核验。固件未上报的驱动时钟、执行确认、保护门限等记 null；自研电流单位保留 unknown_raw。", wraplength=1050).pack(anchor="w", pady=8)
            self.var_mapping_status = tk.StringVar(value="当前：手型待确认 · 候选左手 URDF · 实物绑定未核验")
            ttk.Label(identity, textvariable=self.var_mapping_status).pack(anchor="w", pady=(0, 8))
            actions = ttk.Frame(identity)
            actions.pack(fill=tk.X)
            ttk.Button(actions, text="配置／核验电机映射…", command=self._mapping_dialog).pack(side=tk.LEFT)
            ttk.Button(actions, text="导出映射…", command=self._export_mapping).pack(side=tk.LEFT, padx=8)
            ttk.Button(actions, text="导入映射…", command=self._import_mapping).pack(side=tk.LEFT)

        def _recipe(self):
            smoothing = next(k for k, v in SMOOTHING_LABELS.items() if v == self.rec_trajectory_mode.get())
            if self.rec_use_file.get():
                if self._trajectory_data is None:
                    raise ValueError("请先选择并校验逐帧轨迹文件")
                recipe = file_recipe(self._trajectory_data, self.rec_trajectory_path.get(), smoothing, self.rec_smoothing_ms.get(), self._rec_kalman)
                recipe['feedforward'] = self._feedforward_options()
                recipe['short_hold'] = self._hold_options()
                return reciprocation_recipe(recipe)
            mode = next(k for k, v in SEND_MODE_LABELS.items() if v == self.rec_send_mode.get())
            rate = custom_packet_hz(self.rec_custom_rate.get()) if mode == "custom" else SDK_PACKET_HZ
            if mode == "custom" and float(self.rec_custom_rate.get()) > SDK_PACKET_HZ:
                self.rec_custom_rate.set("500")
            return reciprocation_recipe({"schema": "a3_reciprocation_v1", "name": self.rec_name.get(), "rate_hz": rate,
                "trajectory_mode": "linear", "smoothing_mode": smoothing, "smoothing_time_ms": self.rec_smoothing_ms.get(),
                "motion_source": "manual", "trajectory_path": "", "kalman": self._rec_kalman,
                "send_mode": mode,
                "feedforward": self._feedforward_options() if hasattr(self, 'rec_gravity_enabled') else feedforward_options(),
                "short_hold": self._hold_options(),
                "noise_enabled": self.rec_noise_enabled.get() if hasattr(self, "rec_noise_enabled") else False,
                "noise_linear_sigma": self.rec_noise_linear.get() if hasattr(self, "rec_noise_linear") else 0.05,
                "noise_rotary_sigma": self.rec_noise_rotary.get() if hasattr(self, "rec_noise_rotary") else 0.2,
                "linear_speed": self.rec_linear.get(), "rotary_speed": self.rec_rotary.get(), "duration_s": self.rec_duration.get(),
                "linear_mode": self.rec_linear_mode.get(), "rotary_mode": self.rec_rotary_mode.get(),
                "linear_frequency_hz": self.rec_linear_frequency.get(), "rotary_frequency_hz": self.rec_rotary_frequency.get(),
                "cyclic": self.rec_cyclic.get(), "motors": {mid: {k: v.get() for k, v in row.items()} for mid, row in self.rec_rows.items()}})

        def _select_motion(self, value):
            for row in self.rec_rows.values():
                row["selected"].set(value)

        def _save_recipe(self):
            try:
                recipe = self._recipe()
                path = filedialog.asksaveasfilename(title="保存往复方案", initialfile=recipe["name"] + ".json", defaultextension=".json", filetypes=[("JSON 方案", "*.json")])
                if path:
                    save_recipe(path, recipe)
                    self.rec_status.set("方案已保存：" + path)
            except Exception as exc:
                messagebox.showerror("保存方案", str(exc))

        def _load_recipe(self):
            path = filedialog.askopenfilename(title="读取往复方案", filetypes=[("JSON 方案", "*.json")])
            if not path:
                return
            try:
                raw = json.loads(Path(path).read_text(encoding="utf-8-sig"))
                recipe = reciprocation_recipe(raw)
                self._apply_motion_recipe(recipe)
                upgrade = ""
                if raw.get("send_mode") == "custom" and float(raw.get("rate_hz")) > SDK_PACKET_HZ:
                    upgrade = " · 自定义频率已限为 500 Hz"
                elif raw.get("send_mode") != "custom" and raw.get("rate_hz") != SDK_PACKET_HZ:
                    upgrade = " · 旧方案发包频率已统一为 500 Hz"
                if "smoothing_mode" not in raw:
                    upgrade += " · 旧波形选项已迁移：原始目标改为分段直线，平滑作为独立后处理"
                self.rec_status.set("已读取：" + path + upgrade + " · 点击开始才执行；运行中的方案不受编辑影响")
            except Exception as exc:
                messagebox.showerror("读取方案", str(exc))

        def _apply_motion_recipe(self, recipe):
            recipe = reciprocation_recipe(recipe)
            data = TrajectoryData.load(recipe["trajectory_path"]) if recipe.get("motion_source") == "file" else None
            self._motion_fields_updating = True
            try:
                self._apply_hold_options(recipe.get('short_hold'))
                self._apply_feedforward_options(recipe.get('feedforward'))
                for key, var in (("name", self.rec_name), ("rate_hz", self.rec_rate), ("linear_speed", self.rec_linear),
                                 ("rotary_speed", self.rec_rotary), ("linear_mode", self.rec_linear_mode),
                                 ("rotary_mode", self.rec_rotary_mode), ("linear_frequency_hz", self.rec_linear_frequency),
                                 ("rotary_frequency_hz", self.rec_rotary_frequency),
                                 ("duration_s", self.rec_duration), ("cyclic", self.rec_cyclic),
                                 ("noise_enabled", self.rec_noise_enabled), ("noise_linear_sigma", self.rec_noise_linear),
                                 ("noise_rotary_sigma", self.rec_noise_rotary)):
                    var.set("" if recipe[key] is None else recipe[key])
                for mid, row in recipe["motors"].items():
                    for key, value in row.items():
                        self.rec_rows[mid][key].set("" if value is None else value)
                self.rec_trajectory_mode.set(SMOOTHING_LABELS[recipe["smoothing_mode"]])
                self.rec_smoothing_ms.set(f"{recipe['smoothing_time_ms']:g}")
                self._rec_kalman=kalman_parameters(recipe.get('kalman'))
                self.rec_use_file.set(recipe.get("motion_source") == "file")
                self.rec_trajectory_path.set(recipe.get("trajectory_path", ""))
                self._trajectory_data = data
                self.rec_send_mode.set(SEND_MODE_LABELS[recipe["send_mode"]])
                if recipe["send_mode"] == "custom":
                    self.rec_custom_rate.set(f"{recipe['rate_hz']:g}")
            finally:
                self._motion_fields_updating = False
            self._refresh_motion_preview()

        def _motion_active(self):
            return self._motion_thread is not None and self._motion_thread.is_alive()

        def _feedback(self):
            with self._motion_guard:
                payload, at = self._feedback_payload, self._feedback_at
                history = dict(self._position_feedback)
            # Keep direct payload injection usable for offline tests. Every
            # cached axis retains its OWN original receive time across gaps.
            if payload is not None:
                latest, invalid = position_feedback(payload, base)
                history.update({mid: (value, at) for mid, value in latest.items()})
                for mid in invalid:
                    history.pop(mid, None)
            stamp = time.perf_counter()
            return {mid: value for mid, (value, received) in history.items()
                if 0 <= stamp-received <= POSITION_FEEDBACK_FRESH_S}

        def _start_motion(self):
            self._start_reciprocation()

        def _motion_feedback(self, selected):
            with self._motion_guard:
                raw = self._feedback()
                raw = {mid: raw[mid] for mid in selected if mid in raw}
                payload = getattr(self, "_feedback_payload", None)
                references = {}
                if payload is not None and len(payload) >= 444:
                    mask = struct.unpack_from("<I", payload, 8)[0]
                    references = {mid: struct.unpack_from("<f", payload, 28+i*24)[0]
                                  for i, mid in enumerate(IDS[:18]) if mask & (1 << i)}
                positions, polarities = command_frame_feedback(raw, references,
                    getattr(self, "_motion_feedback_polarities", {}))
                self._motion_feedback_polarities = polarities
                self._motion_feedback_basis = {"raw_actual_positions": raw,
                    "device_position_references": {mid: references[mid] for mid in raw if mid in references},
                    "command_frame_actual_positions": positions,
                    "linear_feedback_polarities": {mid: polarities.get(mid, 1.) for mid in raw if mid not in ROTARY},
                    "source": "fresh_measured_position_converted_to_command_frame"}
                return positions

        def _go_motion_start(self):
            self._start_reciprocation(move_to_start=True)

        def _start_reciprocation(self, move_to_start=False):
            active = self._motion_active()
            if active and (not move_to_start or self._motion_report.get("controller") == "current_pose"
                    or self._motion_report.get("phase") not in ("hold", "complete")):
                messagebox.showinfo("往复运动", "请先停止往复并进入保持，或停止发送，再到达初始位置／开始新方案")
                return
            if self._client is None or self._ota_busy or self._iap_busy:
                messagebox.showwarning("往复运动", "请先连接设备并结束固件升级")
                return
            if self._stream_thread and self._stream_thread.is_alive():
                messagebox.showwarning("往复运动", "下行控制正在连续发送，请先停止该页发送")
                return
            try:
                recipe = self._recipe()
                validate_sdk_targets(recipe, ("start",) if move_to_start else ("start", "end"))
                selected = [mid for mid in IDS if recipe["motors"][mid]["selected"]]
                validate_feedforward_selection(recipe['feedforward'], selected)
                feedback = self._motion_feedback(selected)
                missing = [mid for mid in selected if mid not in feedback]
                if missing:
                    raise ValueError("所选电机缺少有效反馈，无法平滑连接当前位置：" + "、".join(missing))
                if active:
                    self._stop_motion()
                    if self._motion_active():
                        raise RuntimeError("旧的位置发送尚未停止，未启动初始位置动作")
                # Unselected axes need a constant packet value, not live feedback.
                # Keep the existing downlink targets as the fallback for those slots.
                with self._lock:
                    current = {**dict(zip(IDS[:18], self._snap_self)),
                               **dict(zip(IDS[18:], self._snap_mit_pos))}
                with self._motion_guard:
                    current.update(self._last_wire_positions)
                current.update({mid: feedback[mid] for mid in selected})
                current = sdk_positions(current)
                if move_to_start:
                    plan = StartPositionPlan({**recipe, "trajectory_mode": "s_smooth"}, current)
                elif recipe.get("motion_source") == "file":
                    plan = FileTrajectoryPlan(recipe, current, self._trajectory_data)
                else:
                    plan = MotionPlan(recipe, current)
                plan.connect_from_last_command = False
                self._tap_client()
                self._motion_stop.clear()
                self._motion_hold.clear()
                self._tx_hz = 0.0
                self._motion_report = {"phase": "starting", "smoothing_mode": recipe["smoothing_mode"],
                    "send_mode": recipe["send_mode"], "motion_action": "go_to_start" if move_to_start else "reciprocation"}
                self._cap.note_parameter(self._capture_param_values(), "reciprocation_initial_position" if move_to_start else "reciprocation_start")
                self._cap.note_event("motion_go_to_start" if move_to_start else "motion_start", {"recipe": recipe, "trajectory_id": plan.trajectory_id,
                    "approach_s": plan.approach_s, "cycle_s": plan.cycle_s, "run_s": plan.run_s if math.isfinite(plan.run_s) else None,
                    "groups": {group: {**g, "run_s": g.get("run_s", 0.) if math.isfinite(g.get("run_s", 0.)) else None} for group, g in plan.groups.items()},
                    "file": plan.data.summary() if isinstance(plan, FileTrajectoryPlan) else None})
                self._set_win_timer(True)
                self._motion_thread = threading.Thread(target=self._motion_worker, args=(plan, self._client), name="a3-reciprocation", daemon=True)
                self._motion_thread.start()
                self._sync_action_buttons()
            except Exception as exc:
                messagebox.showerror("往复运动", str(exc))

        def _verify_motion_firmware(self, client):
            """SDK 1.1.17 FUN 0x01 handshake, on the worker before position TX."""
            self._motion_fw_client = client
            self._motion_firmware = None
            self._motion_fw_reply.clear()
            limit = time.perf_counter()+1.5
            next_query = 0.0
            request = base.pack_aa55(0x01, bytes((1, 1, 17, 1, 0, 0, 0, 0)))
            while not self._motion_stop.is_set():
                if self._client is not client or self._ota_busy or self._iap_busy:
                    raise RuntimeError("版本确认期间连接已切换或升级占用")
                stamp = time.perf_counter()
                if self._motion_fw_reply.is_set():
                    fw = self._motion_firmware
                    if fw["proto_major"] != 1 or fw["app_major"] != 1:
                        raise RuntimeError("固件与 SDK 不兼容：要求协议主版本 1、APP 主版本 1")
                    return fw
                if stamp >= limit:
                    raise RuntimeError("SDK 版本确认超时：H7 必须支持 FUN 0x01，未下发位置包")
                if stamp >= next_query:
                    client.send(request)
                    next_query = stamp+.2
                self._motion_fw_reply.wait(min(.02, max(0.0, limit-time.perf_counter())))
            return None

        def _wait_motion_deadline(self, deadline):
            waiter = getattr(self, "_motion_deadline_waiter", None)
            if waiter is not None:
                waiter.wait(deadline)
                return
            # Sleep most of the interval; the final <=0.4 ms spin avoids rounding
            # every 2 ms to a Windows timer tick. No Tk, file I/O or catch-up queue.
            while not self._motion_stop.is_set():
                remain = deadline-time.perf_counter()
                if remain <= 0:
                    return
                if remain > .0006:
                    self._motion_stop.wait(remain-.0004)

        def _verify_feedforward_capability(self, client, rate):
            self._ff_cap_client = client
            self._ff_capability = self._ff_cap_error = None
            self._ff_cap_reply.clear()
            deadline, next_query = time.perf_counter()+1.5, 0.
            while not self._motion_stop.is_set():
                if self._client is not client or self._ota_busy or self._iap_busy:
                    raise RuntimeError('前馈接口确认期间连接已切换或升级占用')
                if self._ff_cap_reply.is_set():
                    if self._ff_cap_error:
                        raise RuntimeError(self._ff_cap_error)
                    validate_feedforward_rate(self._ff_capability, rate)
                    return self._ff_capability
                stamp = time.perf_counter()
                if stamp >= deadline:
                    raise RuntimeError('H7 未应答 GLAB v2 前馈能力查询 (0x2B)，本次未发送运动或补偿电流。请更新配套 H723 和直线电机固件。')
                if stamp >= next_query:
                    client.send(base.pack_aa55(0x2B, b''))
                    next_query = stamp+.2
                self._ff_cap_reply.wait(.01)
            raise InterruptedError('前馈接口确认已停止')

        def _feedforward_snapshot(self, required, optional=()):
            # Per-axis receive times, never refreshed by another motor's packet.
            with self._motion_guard:
                history = dict(self._ff_position_feedback)
                optional_history = dict(getattr(self, '_ff_optional_feedback', {}))
                if self._ff_feedback_clock_error:
                    raise RuntimeError(self._ff_feedback_clock_error)
            stamp = time.perf_counter()
            missing = [mid for mid in required if mid not in history or not math.isfinite(history[mid][0])
                       or not 0 <= stamp-history[mid][1] <= FRESH_S]
            if missing:
                raise RuntimeError('重力计算必需关节的位置反馈缺失或超过 100 ms：'+'、'.join(missing))
            positions = {mid: history[mid][0] for mid in required}
            sources = dict.fromkeys(required, 'actual_feedback')
            held_positions = {}
            held_at = {}
            for mid in optional:
                if mid in history and math.isfinite(history[mid][0]) and 0 <= stamp-history[mid][1]:
                    positions[mid] = history[mid][0]
                    sources[mid] = 'actual_feedback' if stamp-history[mid][1] <= FRESH_S else 'held_feedback'
                if mid in optional_history and 0 <= stamp-optional_history[mid][1]:
                    held_positions[mid] = optional_history[mid][0]
                    held_at[mid] = optional_history[mid][1]
            return dict(positions=positions, position_sources=sources,
                        position_at={mid: history[mid][1] for mid in positions},
                        held_positions=held_positions, held_at=held_at,
                        feedback_at=min(history[mid][1] for mid in required))

        def _motion_worker(self, plan, client):
            hold_values, hold_context = None, None
            last_values = dict(plan.current)
            last_context = {}
            is_experiment = plan.recipe.get("send_mode") in SEND_MODE_LABELS and getattr(plan, "controller", None) != "current_pose"
            sampler, clock = None, None
            noise = None
            smoother = None
            first_packet = True
            force_event_index = 0
            force_complete_at = None
            firmware = None
            waiter = None
            ff = None
            ff_attempted = False
            ff_clear = None
            self._ff_motor_link = None
            try:
                ff_settings = feedforward_options(plan.recipe.get('feedforward'))
                if is_experiment:
                    validate_feedforward_selection(ff_settings, plan.selected)
                if is_experiment:
                    firmware = self._verify_motion_firmware(client)
                    if self._motion_stop.is_set():
                        return
                    if ff_settings['gravity_enabled']:
                        if firmware.get('hand_side') == 1 or any(m.get('hand') == 'right' for m in getattr(self, '_mapping', {}).values()):
                            raise ValueError('当前重力模型仅适用于左手，不能用于设备报告的右手')
                        capability = self._verify_feedforward_capability(client, plan.recipe['rate_hz'])
                        ff = FeedforwardSession(ff_settings, plan.selected, capability)
                        self._ff_feedback_clock_error = None
                        ff.start(self._motion_stop)
                        ff.prime(self._feedforward_snapshot(ff.required, ff.optional), self._motion_stop)
                        self._ff_motor_link = GravityMotorLink(client.send, base.pack_aa55,
                            cancelled=self._motion_stop.is_set,
                            connected=lambda: self._client is client and not self._ota_busy and not self._iap_busy,
                            record=self._cap.note_event)
                        ff_attempted = True
                        motor_status = self._ff_motor_link.arm(plan.selected)
                        # Recalculate after device handshakes so initial feedback is fresh.
                        ff.prime(self._feedforward_snapshot(ff.required, ff.optional), self._motion_stop)
                        self._cap.note_event('feedforward_ready', {'settings': ff_settings,
                            'capability': capability, 'model': ff.identity, 'motor_status': motor_status})
                    # The handshake can take several telemetry intervals. Latch
                    # fresh selected feedback now; keep all other wire targets.
                    feedback = self._motion_feedback(plan.selected)
                    missing = [mid for mid in plan.selected if mid not in feedback]
                    if missing:
                        raise RuntimeError("版本确认后所选轴缺少新鲜反馈："+"、".join(missing))
                    current = {**plan.current, **{mid: feedback[mid] for mid in plan.selected}}
                    trajectory_id = plan.trajectory_id
                    plan = plan.rebase(sdk_positions(current)) if hasattr(plan, "rebase") else type(plan)(plan.recipe, sdk_positions(current))
                    plan.trajectory_id = trajectory_id
                    plan.connect_from_last_command = False
                    sampler = CommandSampler(plan)
                    noise = PositionNoise(plan.recipe)
                    if plan.recipe.get("smoothing_mode") == "septic":
                        smoother = SepticTargetSmoother(plan.current, plan.recipe["smoothing_time_ms"]/1000)
                    elif plan.recipe.get('smoothing_mode') == 'kalman_septic':
                        from a3_kalman_motion import KalmanSepticProcessor
                        smoother = KalmanSepticProcessor(plan)
                    self._cap.note_event("motion_ready", {"trajectory_id": trajectory_id, "firmware": firmware,
                        "recipe": plan.recipe, "approach_s": plan.approach_s,
                        "position_update_hz": sampler.update_hz,
                        "initial_position_basis": self._motion_feedback_basis})
                    waiter = self._motion_deadline_waiter = MotionDeadlineWaiter(self._motion_stop)
                    self._cap.note_event("motion_timing_config", {"high_resolution_timer": bool(waiter.timer),
                        "python_switch_interval_s": sys.getswitchinterval(),
                        "worker_priority_raised": waiter.priority_changed})
                origin = hz_start = time.perf_counter()
                clock = PacketClock(origin, plan.recipe["rate_hz"])
                sent = 0
                last_values, last_context = dict(plan.current), plan.evaluate(0)[1]
                while not self._motion_stop.is_set():
                    self._wait_motion_deadline(clock.deadline)
                    if self._motion_stop.is_set():
                        break
                    elapsed = time.perf_counter() - origin
                    if first_packet:
                        # Always emit the exact connecting point first, even if
                        # the new worker was delayed before its first timeslice.
                        origin = hz_start = time.perf_counter()
                        clock = PacketClock(origin, plan.recipe["rate_hz"])
                        elapsed = 0.0
                    if getattr(plan, 'force_control', False) and plan.ready_at is not None:
                        if any(mid not in self._feedback() for mid in plan.selected):
                            plan.request_release('selected_motor_feedback_missing')
                    if hold_values is None and self._motion_hold.is_set() and not getattr(plan, 'force_control', False):
                        hold_values, hold_context = dict(last_values), dict(last_context)
                        hold_context.update(phase="hold", trajectory_segment_id="user_hold", targets={mid: hold_values[mid] for mid in plan.selected})
                        hold_context["group_motion"] = {group: {**g, "phase": "hold"} for group, g in hold_context["group_motion"].items()}
                    if hold_values is None:
                        values, context = sampler.evaluate(elapsed) if sampler else plan.evaluate(elapsed)
                    else:
                        values, context = hold_values, {**hold_context, "position_sample_updated": False,
                            "wall_elapsed_s": elapsed}
                    if self._client is not client or self._ota_busy or self._iap_busy:
                        raise RuntimeError("连接已切换或升级占用，已停止往复发送")
                    # A receive gap stops only this new controller. Never resume automatically.
                    if time.perf_counter() - self._feedback_at > 1.0:
                        raise RuntimeError("遥测超过 1 秒未更新，已停止往复发送")
                    if is_experiment:
                        values, context = noise.apply(values, context)
                        raw_values = values
                        if plan.recipe.get('smoothing_mode') == 'kalman_septic':
                            values, context = smoother.apply(raw_values, context, elapsed)
                        elif smoother is not None and hold_values is None:
                            values = smoother.apply(raw_values, elapsed)
                            if context.get("phase") == "complete" and smoother.events:
                                context = {**context, "phase": "settling"}
                        context = {**context, "smoothing_mode": plan.recipe.get("smoothing_mode", "none"),
                            "smoothing_time_ms": plan.recipe.get("smoothing_time_ms", 20.0),
                            "raw_targets": {mid: raw_values[mid] for mid in plan.selected}}
                        values = sdk_positions(values)
                    with self._lock:
                        seq = self._seq
                        self._seq = (seq + 1) & 255
                    frame = base.pack_hand_batch(seq, [values[mid] for mid in IDS[:18]],
                        [values[mid] * base.MIT_GEAR_RATIO for mid in IDS[18:]], [0., 0.], [0., 0.])
                    if ff is not None:
                        snapshot = self._feedforward_snapshot(ff.required, ff.optional)
                        ff_current, ff_detail = ff.output(snapshot, time.perf_counter())
                        ff_detail['motor_status'] = self._ff_motor_link.poll()
                        frame = extended_frame(base, frame, ff_current)
                        context = {**context, 'feedforward': ff_detail}
                    begin = time.perf_counter()
                    context = {**context, "packet_schedule_index": clock.tick,
                        "packet_lateness_ms": max(0.0, begin-clock.deadline)*1000,
                        "skipped_deadlines_before_packet": clock.skipped}
                    self._audit_context.value = {"source": getattr(plan, "source", "reciprocation"), "context": context, "requested": values}
                    if self._motion_stop.is_set():
                        break
                    ff_attempted = ff_attempted or ff is not None
                    if ff is not None:
                        self._ff_motor_link.before_frame()
                    client.send(frame)
                    if getattr(plan, 'controller', None) in ('finger_collision', 'thumb_opposition'):
                        plan.sent(values)
                    if ff is not None:
                        self._ff_motor_link.frame_sent()
                    tx_end = time.perf_counter()
                    clock.observe(begin, tx_end)
                    # Keep the shared downlink cache consistent with the last
                    # successfully sent full packet, including inactive axes.
                    with self._lock:
                        self._snap_self = tuple(values[mid] for mid in IDS[:18])
                        self._snap_mit_pos = tuple(values[mid] for mid in IDS[18:])
                        self._snap_mit_vel, self._snap_mit_iq = (0., 0.), (0., 0.)
                        self._downlink_last_sent = tuple(values[mid] for mid in IDS)
                    if getattr(plan, 'force_control', False):
                        self._current.publish_control(context, values, plan.events[force_event_index:])
                        force_event_index = len(plan.events)
                        if plan.complete:
                            if force_complete_at is None:
                                force_complete_at = time.perf_counter()
                            elif time.perf_counter()-force_complete_at >= .1:
                                self._current.stop()
                    first_packet = False
                    self._tx_ok += 1
                    last_values, last_context = dict(values), dict(context)
                    sent += 1
                    stamp = time.perf_counter()
                    if stamp - hz_start >= .5:
                        self._tx_hz = sent / (stamp-hz_start)
                        hz_start, sent = stamp, 0
                    with self._motion_guard:
                        self._motion_report = {**context, "values": dict(values), "elapsed_s": elapsed, "cycle_s": plan.cycle_s,
                            "approach_s": plan.approach_s, "rate_hz": self._tx_hz, "timing": clock.snapshot()}
                    if getattr(plan, 'controller', None) == 'finger_collision' and plan.phase == 'returned':
                        break
                    if getattr(plan, 'controller', None) == 'thumb_opposition' and plan.phase in ('complete', 'paused'):
                        break
                    clock.defer_past(time.perf_counter())
            except Exception as exc:
                self._tx_fail += 1
                with self._motion_guard:
                    self._motion_report = {"phase": "error", "error": str(exc), "controller": getattr(plan, "controller", "reciprocation")}
                self._cap.note_event("motion_error", {"error": str(exc), "trajectory_id": plan.trajectory_id})
            finally:
                if ff_attempted:
                    # Clear without moving, rehoming or disabling. A broken link
                    # cannot confirm delivery; GLAB's watchdog remains the fallback.
                    ff_clear = {'requested': True, 'send_ok': False, 'execution_confirmed': None}
                    try:
                        if self._client is not client or self._ota_busy or self._iap_busy:
                            raise RuntimeError('连接已切换或升级占用，未向新连接写入清零命令')
                        self._audit_context.value = {'source': 'reciprocation_feedforward_clear',
                            'context': {'trajectory_id': plan.trajectory_id, 'feedforward_clear': True}}
                        # Attempt all independent cleanup paths even after a transient send failure.
                        clear_errors = []
                        for stage in ('h7_first', 'motors', 'h7_final'):
                            try:
                                if stage == 'motors':
                                    if self._ff_motor_link is not None:
                                        ff_clear['execution_confirmed'] = self._ff_motor_link.clear()
                                else:
                                    if self._client is not client or self._ota_busy or self._iap_busy:
                                        raise RuntimeError('清零期间连接已切换或升级占用')
                                    client.send(base.pack_aa55(0x2C, b'\x00'))
                                ff_clear['send_ok'] = True
                            except Exception as clear_error:
                                clear_errors.append(str(clear_error))
                        if clear_errors:
                            ff_clear['warnings'] = clear_errors
                            if not ff_clear['execution_confirmed']:
                                raise RuntimeError('；'.join(clear_errors))
                    except Exception as exc:
                        ff_clear['error'] = str(exc)
                        with self._motion_guard:
                            self._motion_report = {**self._motion_report, 'phase': 'error',
                                'error': self._motion_report.get('error', '') + '；前馈清零未送达：'+str(exc)+'；依赖固件看门狗清零'}
                    self._cap.note_event('feedforward_clear', ff_clear)
                if ff is not None:
                    try:
                        ff.close()
                    except Exception as close_error:
                        self._cap.note_event('feedforward_process_cleanup_error', {'error': str(close_error)})
                        with self._motion_guard:
                            self._motion_report = {**self._motion_report, 'phase': 'error',
                                'error': self._motion_report.get('error', '') + '；' + str(close_error)}
                if getattr(plan, 'controller', None) == 'finger_collision':
                    plan.stream.stop()
                if getattr(plan, 'force_control', False):
                    self._current.publish_control(self._motion_report, last_values,
                        [{'kind':'sender_stopped','error':self._motion_report.get('error')}])
                    self._current.stop()
                self._audit_context.value = None
                timing = clock.snapshot() if clock else {}
                self._cap.note_event("motion_stop_sending", {"trajectory_id": plan.trajectory_id,
                    "stop_policy": "no_further_commands", "timing": timing,
                    "recipe": plan.recipe, "firmware": firmware,
                    "feedforward_clear": ff_clear,
                    "kalman_septic": last_context.get('kalman_septic')})
                self._motion_fw_client = None
                self._ff_cap_client = None
                self._ff_motor_link = None
                if waiter is not None:
                    waiter.close()
                    self._motion_deadline_waiter = None
                if not (self._stream_thread and self._stream_thread.is_alive()):
                    self._set_win_timer(False)

        def _hold_motion(self):
            if self._motion_active():
                if self._motion_report.get('controller') == 'finger_collision':
                    self.c_plan.hold_requested.set()
                    return
                if getattr(getattr(self, '_current_pose_plan', None), 'force_control', False) and self._motion_report.get('controller') == 'current_pose':
                    self._current_pose_plan.request_release('hold_requested')
                    return
                self._motion_hold.set()
                self._cap.note_event("motion_hold_requested", {})

        def _stop_motion(self):
            self._motion_stop.set()
            thread = self._motion_thread
            if thread and thread is not threading.current_thread():
                thread.join(timeout=1.0)
            if hasattr(self, "rec_status"):
                self.rec_status.set("已停止发送 · 未发送回零或断电命令")
            if self._ext_ready:
                self._sync_action_buttons()
            if not (self._stream_thread and self._stream_thread.is_alive()):
                self._set_win_timer(False)

        def _tap_client(self):
            client = self._client
            if client is None:
                return
            if isinstance(client, base.UsbLinkClient):
                if client.ser is not None and not isinstance(client.ser, SerialTap):
                    client.ser = SerialTap(client.ser, self)
            elif not getattr(client, "_a3_observed", False):
                original_send, original_recv = client.send, client.recv
                def send(data):
                    immutable, begin, error, ok = bytes(data), now(), None, False
                    try:
                        result = original_send(data)
                        ok = True
                        return result
                    except Exception as exc:
                        error = str(exc)
                        raise
                    finally:
                        try:
                            self._observe_send(immutable, ok, error, begin, now(), len(immutable) if ok else None)
                        except Exception as exc:
                            self._observer_error = str(exc)
                def recv(*args, **kwargs):
                    data = original_recv(*args, **kwargs)
                    try:
                        self._observe_receive(data)
                    except Exception as exc:
                        self._observer_error = str(exc)
                    return data
                client.send, client.recv, client._a3_observed = send, recv, True

        def _observe_receive(self, data):
            if not data or not self._ext_ready:
                return
            mono, unix = now()
            # Share verified framing with capture; live monitoring still sees EVERY frame.
            frames = self._cap.raw_receive(data, mono, unix, buffer=self._observe_buf)
            for frame in frames:
                self._hold_observe(frame, mono)
                self._current.observe(frame, mono, unix)
                collision = getattr(self, 'c_plan', None)
                if collision is not None:
                    collision.stream.offer(frame, mono)
                if frame[4] == 3 and frame[5] == 0x01 and len(frame) >= 16 and self._motion_fw_client is self._client:
                    payload = frame[6:-2]
                    self._motion_firmware = dict(zip(("proto_major", "proto_minor", "app_major",
                        "app_minor", "app_patch", "app_build"), payload[:6]))
                    self._motion_firmware['hand_side'] = payload[6]
                    self._motion_fw_reply.set()
                if frame[4] == 3 and frame[5] == 0x2B and getattr(self, '_ff_cap_client', None) is self._client and self._client is not None:
                    try:
                        self._ff_capability = decode_capability(frame[6:-2])
                    except Exception as exc:
                        self._ff_cap_error = str(exc)
                    self._ff_cap_reply.set()
                if frame[4] == 3 and frame[5] == 0x2D and getattr(self, '_ff_cap_client', None) is self._client and self._client is not None:
                    link = getattr(self, '_ff_motor_link', None)
                    if link is not None:
                        link.observe(frame[6:-2])
                if frame[4] == 3 and frame[5] == 2 and len(frame)-8 in (444, 484):
                    self._observe_temperature(frame[6:-2], mono)
                    values, invalid = position_feedback(frame[6:-2], base)
                    with self._motion_guard:
                        tick = struct.unpack_from('<I', frame, 10)[0]
                        previous_tick = getattr(self, '_ff_feedback_tick', None)
                        if tick != previous_tick:
                            if previous_tick is not None and tick < previous_tick and previous_tick-tick < 2**31:
                                self._motion_feedback_polarities.clear()
                                self._position_feedback.clear()
                                if getattr(self, '_ff_cap_client', None) is not None:
                                    self._ff_feedback_clock_error = 'H7 遥测时钟回退，可能重新启动；已停止前馈'
                                self._ff_position_feedback = {}
                                getattr(self, '_ff_optional_feedback', {}).clear()
                            if not hasattr(self, '_ff_position_feedback'):
                                self._ff_position_feedback = {}
                            self._ff_position_feedback.update({mid: (value, mono) for mid, value in values.items()})
                            if not hasattr(self, '_ff_optional_feedback'):
                                self._ff_optional_feedback = {}
                            for mid, value in values.items():
                                held = optional_position_for_history(mid, value, getattr(self, '_ff_settings', None))
                                if held is not None:
                                    self._ff_optional_feedback[mid] = (held, mono)
                            self._ff_feedback_tick = tick
                        for mid in invalid:
                            getattr(self, '_ff_position_feedback', {}).pop(mid, None)
                        self._feedback_payload, self._feedback_at = frame[6:-2], mono
                        self._position_feedback.update({mid: (value, mono) for mid, value in values.items()})
                        mask = struct.unpack_from("<I", frame, 14)[0]
                        for i, mid in enumerate(IDS[:18]):
                            if mid not in ROTARY and mask & (1 << i):
                                ref = struct.unpack_from("<f", frame, 34+i*24)[0]
                                sign = linear_feedback_polarity(values.get(mid), ref, self._motion_feedback_polarities.get(mid))
                                if sign is not None:
                                    self._motion_feedback_polarities[mid] = sign
                        for mid in invalid:
                            self._position_feedback.pop(mid, None)

        def _observe_send(self, frame, ok, error, begin, end, n):
            if not self._ext_ready:
                return
            context = getattr(self._audit_context, "value", None) or {}
            source = context.get("source") or ("ota" if self._ota_busy else "iap" if self._iap_busy else "legacy_control")
            if self._cap.active():
                self._cap.sent(frame, ok, error, begin, end, source, context.get("context"), context.get("requested"), n)
            if ok and ((len(frame) == 108 and frame[5] == 0x20) or (len(frame) == 180 and frame[5] == 0x2A)) and frame[:2] == b"\xaa\x55":
                vals = struct.unpack("<B18f2f2f2f3x", frame[6:106])
                with self._motion_guard:
                    self._last_wire_positions.update({mid: vals[i+1] for i, mid in enumerate(IDS[:18])})
                    self._last_wire_positions.update({mid: vals[19+i]/base.MIT_GEAR_RATIO for i, mid in enumerate(IDS[18:])})

        def _start_rx(self):
            self._tap_client()
            super()._start_rx()

        def _handoff_to_ota(self):
            ota = super()._handoff_to_ota()
            if not getattr(ota, "_a3_observed", False):
                for name in ("_send_payload", "arm_app_ota_session"):
                    original = getattr(ota, name)
                    def wrapper(*args, _original=original, **kwargs):
                        if ota.ser is not None and not isinstance(ota.ser, SerialTap):
                            ota.ser = SerialTap(ota.ser, self)
                        return _original(*args, **kwargs)
                    setattr(ota, name, wrapper)
                ota._a3_observed = True
            return ota

        def _send_one(self, dump_hex=False, buf=None):
            with self._lock:
                request = {"self_pos": dict(zip(IDS[:18], self._snap_self)), "mit_pos_output_deg": dict(zip(IDS[18:], self._snap_mit_pos)),
                    "mit_vel_output_rpm": dict(zip(IDS[18:], self._snap_mit_vel)), "mit_iq_a": dict(zip(IDS[18:], self._snap_mit_iq))}
            self._audit_context.value = {"source": "manual_once" if dump_hex else "stream", "requested": request}
            try:
                return super()._send_one(dump_hex, buf)
            finally:
                self._audit_context.value = None

        def _wait_until(self, deadline):
            waiter = self._manual_deadline_waiter
            if waiter is not None:
                return waiter.wait(deadline)
            return super()._wait_until(deadline)

        def _stream_loop(self, period_s, use_sine):
            waiter = self._manual_deadline_waiter = MotionDeadlineWaiter(self._stream_stop)
            try:
                return super()._stream_loop(period_s, use_sine)
            finally:
                self._manual_deadline_waiter = None
                waiter.close()

        def _on_send_once(self):
            if self._motion_active():
                messagebox.showinfo("发送互锁", "请先停止往复发送")
                return
            super()._on_send_once()

        def _on_stream_toggle(self):
            if self._motion_active():
                messagebox.showinfo("发送互锁", "请先停止往复发送")
                return
            super()._on_stream_toggle()

        def _sp_send_frames(self, frames, note):
            if self._motion_active():
                self._stop_motion()
            self._audit_context.value = {"source": "single_point", "requested": {"note": note}}
            try:
                return super()._sp_send_frames(frames, note)
            finally:
                self._audit_context.value = None

        def _stop_stream(self):
            self._stop_motion()
            super()._stop_stream()

        def _on_disconnect(self):
            if self._ext_ready:
                self._cap.note_link("link_down", "user_disconnect")
            super()._on_disconnect()
            self._clear_observation()

        def _handle_link_lost(self, reason=""):
            if "ClearCommError" in reason:
                reason += "；Windows 串口设备／句柄异常，请检查 H7 USB 连接并重新连接，本程序不会自动恢复运动"
            super()._handle_link_lost(reason)
            self._clear_observation()

        def _clear_observation(self):
            self.c_manually_stopped = False
            with self._motion_guard:
                self._feedback_payload, self._feedback_at = None, 0.0
                self._position_feedback.clear()
                self._ff_position_feedback.clear()
                getattr(self, '_ff_optional_feedback', {}).clear()
                self._ff_feedback_tick = None
                self._ff_feedback_clock_error = None
                self._last_wire_positions.clear()
                self._motion_feedback_polarities.clear()
                self._motion_feedback_basis.clear()
                self._observe_buf.clear()
                if hasattr(self, '_hold_controller'):
                    self._hold_disconnect()

        def _sync_action_buttons(self):
            super()._sync_action_buttons()
            if not self._ext_ready:
                return
            active = self._motion_active()
            if active:
                self.btn_once.configure(state=tk.DISABLED)
                self.btn_stream.configure(state=tk.DISABLED)
            self.btn_motion_start.configure(state=tk.DISABLED if active or not self._client or self._ota_busy or self._iap_busy else tk.NORMAL)
            available = bool(self._client) and not self._ota_busy and not self._iap_busy
            manual_stream = self._stream_thread is not None and self._stream_thread.is_alive()
            can_go = available and not manual_stream and (not active or
                (self._motion_report.get("controller") != "current_pose" and self._motion_report.get("phase") in ("hold", "complete")))
            self.btn_motion_initial.configure(state=tk.NORMAL if can_go else tk.DISABLED)
            self.btn_motion_hold.configure(state=tk.NORMAL if active else tk.DISABLED)
            self.btn_motion_stop.configure(state=tk.NORMAL if active else tk.DISABLED)
            self._sync_motion_input_states()

        def _capture_param_values(self):
            result = super()._capture_param_values()
            if not self._ext_ready:
                return result
            # Do not create thousands of parameter sets from interpolated snapshot values.
            for i, mid in enumerate(IDS):
                result["motors"][mid]["host_position_target"] = None
            result["attitude_source"] = {"selected": None, "fallback": "default_zero_yaw_pitch_roll", "unit": "deg", "coordinate_convention": None}
            result["host_control_ui"] = {"self_pos": [v.get() for v in self.var_self], "mit_pos_output_deg": [v.get() for v in self.var_mit_pos],
                "mit_velocity_output_rpm": [v.get() for v in self.var_mit_vel], "mit_iq_a": [v.get() for v in self.var_mit_iq],
                "wave": self.var_wave.get(), "mode": self.var_sine_mode.get(), "period_s": self.var_sine_period.get(), "rate_hz": self.var_rate.get()}
            try:
                result["reciprocation_recipe"] = self._recipe()
            except ValueError:
                result["reciprocation_recipe"] = {"valid": False, "reason": "UI_edit_in_progress"}
            result["test_context"] = {"operator": self.var_test_operator.get() or None, "load_description": self.var_test_load.get() or None,
                "note": self.var_test_note.get() or None, "ambient_temperature_c": None, "warm_start": None,
                "object_id": None, "payload_mass_kg": None, "fixture": None, "support": None,
                "hand_pose_source": "default", "contact_annotation_source": None}
            return result

        def _on_cap_start(self):
            if self._cap.active() or (self._saving_thread and self._saving_thread.is_alive()):
                return
            self._cap.mapping = copy.deepcopy(self._mapping)
            device = str(getattr(self._client, "port", "") or "") or None
            directory = Path(self.var_cap_dir.get().strip() or str(Path.home() / "A3_captures"))
            try:
                self._cap.start(directory, self.var_cap_name.get(), self._capture_param_values(), device,
                    telemetry_hz=int(self.var_cap_hz.get()))
            except Exception as exc:
                messagebox.showerror("采集", str(exc))
                return
            self.capture_rate_combo.configure(state=tk.DISABLED)
            for button in (self.btn_cap_start, self.btn_capture_start2):
                button.configure(state=tk.DISABLED)
            for button in (self.btn_cap_stop, self.btn_capture_stop2):
                button.configure(state=tk.NORMAL)
            self._capture_dirty = False
            self._capture_tick()

        def _on_cap_stop(self):
            if self._saving_thread and self._saving_thread.is_alive():
                return
            if not self._cap.active():
                return
            # Latch stop on the UI action time; background finalization never stops motion.
            with self._cap._lock:
                self._cap.stop_stamp = self._cap._stamp(*now())
                self._cap.stop_reason = "window_close" if self._close_requested else "user_stop"
                self._cap._running = False
                self._cap.status = "保存中"
                self._cap._stop_evt.set()
            self._saving_thread = threading.Thread(target=self._cap.stop, args=(self._cap.stop_reason,), name="a3-capture-save", daemon=False)
            self._saving_thread.start()

        def _capture_tick(self):
            if self._ext_ready and self._cap.status == "保存中":
                self.var_cap_status.set("后台封装 JSON 中 · 运动与串口接收继续运行 · 临时日志已保留")
                return
            super()._capture_tick()

        def _capture_annotation(self):
            if self._cap.active():
                self._cap.note_event("operator_annotation", {"operator": self.var_test_operator.get() or None,
                    "load_description": self.var_test_load.get() or None, "note": self.var_test_note.get(), "time_uncertainty_ms": None})

        def _open_viewer(self):
            path = base.DOWNLINK_INITIAL_CONFIG_PATH.parent.parent / "dist" / "A3_Data_Viewer.html"
            if not path.is_file():
                messagebox.showerror("数据查看网页",f"找不到数据查看网页：\n{path}",parent=self)
                return
            webbrowser.open(path.resolve().as_uri())

        def _recover_capture(self):
            if self._cap.active() or (self._saving_thread and self._saving_thread.is_alive()):
                messagebox.showinfo("恢复日志", "请在当前采集保存完成后恢复其他日志")
                return
            path = filedialog.askopenfilename(title="选择需要恢复的临时日志", filetypes=[("JSONL 日志", "*.jsonl")])
            if not path:
                return
            self._recovery_result = None
            def worker():
                try:
                    self._recovery_result = (str(recover(path)), None)
                except Exception as exc:
                    self._recovery_result = (None, str(exc))
            threading.Thread(target=worker, name="a3-recovery", daemon=False).start()
            self.var_cap_status.set("恢复日志中…")

        def _mapping_editable(self):
            if self._cap.active() or self._motion_active() or self._cap.status == "保存中":
                messagebox.showinfo("电机映射", "请在停止运动、保存采集后修改映射；每个采集文件保留不可变映射快照")
                return False
            return True

        def _export_mapping(self):
            path = filedialog.asksaveasfilename(title="导出电机映射", defaultextension=".json", initialfile="A3.2_motor_mapping.json")
            if path:
                Path(path).write_text(json.dumps({"schema": "a3_motor_mapping_v1", "urdf_sha256": self._model["sha256"], "motors": self._mapping}, ensure_ascii=False, indent=2), encoding="utf-8")

        def _import_mapping(self):
            if not self._mapping_editable():
                return
            path = filedialog.askopenfilename(title="导入电机映射", filetypes=[("映射 JSON", "*.json")])
            if path:
                try:
                    obj = json.loads(Path(path).read_text(encoding="utf-8-sig"))
                    if obj.get("schema") != "a3_motor_mapping_v1" or obj.get("urdf_sha256") != self._model["sha256"]:
                        raise ValueError("映射版本或 URDF hash 不匹配")
                    self._mapping = validate_mapping(obj["motors"], self._model)
                    self.var_mapping_status.set("已导入映射：" + Path(path).name)
                except Exception as exc:
                    messagebox.showerror("导入映射", str(exc))

        def _mapping_dialog(self):
            if not self._mapping_editable():
                return
            win = tk.Toplevel(self)
            win.title("电机身份与 URDF 核验")
            win.geometry("1080x820")
            body = self._scrollable_tab(win)
            hand = tk.StringVar(value={None: "未确认", "left": "左手", "right": "右手"}.get(self._mapping["S00"].get("hand"), "未确认"))
            top = ttk.Frame(body, padding=12)
            top.pack(fill=tk.X)
            ttk.Label(top, text="实际手型").pack(side=tk.LEFT)
            ttk.Combobox(top, textvariable=hand, values=("未确认", "左手", "右手"), state="readonly", width=8).pack(side=tk.LEFT, padx=8)
            ttk.Label(top, text="当前模型：左手 0908-2011；右手不能把左手模型绑定标为已核验。").pack(side=tk.LEFT)
            grid = ttk.Frame(body, padding=8)
            grid.pack(fill=tk.X)
            variables = {}
            for c, title in enumerate(("电机", "装配执行器编号", "URDF 原始 joint 名")):
                ttk.Label(grid, text=title).grid(row=0, column=c, sticky="w", padx=6)
            for r, mid in enumerate(IDS, 1):
                m = self._mapping[mid]
                actuator = tk.StringVar(value=m.get("actuator_id") or "")
                joint = tk.StringVar(value=m.get("urdf_joint") or "")
                variables[mid] = (actuator, joint)
                ttk.Label(grid, text=LABELS[mid], width=28).grid(row=r, column=0, sticky="w", pady=3)
                ttk.Entry(grid, textvariable=actuator, width=22).grid(row=r, column=1, padx=6)
                ttk.Combobox(grid, textvariable=joint, values=("", *self._model["joints"]), width=54, state="readonly").grid(row=r, column=2, padx=6)
            foot = ttk.Frame(body, padding=12)
            foot.pack(fill=tk.X)
            person, evidence = tk.StringVar(), tk.StringVar()
            verify = tk.BooleanVar(value=False)
            ttk.Checkbutton(foot, text="我已按实物／装配记录核对全部槽位、装配编号与上述 URDF 绑定", variable=verify).pack(anchor="w")
            for text, var in (("核验人", person), ("证据文件／装配记录引用", evidence)):
                row = ttk.Frame(foot); row.pack(fill=tk.X, pady=4)
                ttk.Label(row, text=text, width=24).pack(side=tk.LEFT)
                ttk.Entry(row, textvariable=var, width=70).pack(side=tk.LEFT)
            def apply():
                try:
                    mapping = copy.deepcopy(self._mapping)
                    h = {"左手": "left", "右手": "right"}.get(hand.get())
                    for mid, (actuator, joint) in variables.items():
                        m = mapping[mid]
                        m.update(hand=h, actuator_id=actuator.get().strip() or None, urdf_joint=joint.get() or None,
                            mapping_status="verified" if verify.get() else "configured", urdf_binding_status="matched" if verify.get() else "unverified",
                            verified_by=person.get().strip() or None if verify.get() else None,
                            verified_at=iso() if verify.get() else None, verification_method="operator_assembly_check" if verify.get() else None,
                            evidence_ref=evidence.get().strip() or None if verify.get() else None)
                        m["display_name"] = f"{hand.get()}·{m['finger_name_zh']}·{m['joint_name_zh']}·{mid}"
                    self._mapping = validate_mapping(mapping, self._model)
                    self.var_mapping_status.set(f"{hand.get()} · " + ("已核验全部电机身份" if verify.get() else "配置已应用，尚未核验"))
                    win.destroy()
                except Exception as exc:
                    messagebox.showerror("映射", str(exc), parent=win)
            ttk.Button(foot, text="应用配置", command=apply, style="Accent.TButton").pack(anchor="w", pady=10)

        def _extension_tick(self):
            if self.nb.select() == str(self.tab_up):
                self._temperature_tick()
            self._current_tick()
            if self._capture_dirty and self._cap.active():
                self._cap.note_parameter(self._capture_param_values(), "host_ui_changed")
                self._capture_dirty = False
            saving = bool(self._saving_thread and self._saving_thread.is_alive())
            active = self._cap.active()
            if hasattr(self, '_network_editors'):
                self._network_tick(active, saving)
            for button in (self.btn_cap_start, self.btn_capture_start2):
                button.configure(state=tk.DISABLED if active or saving else tk.NORMAL)
            for button in (self.btn_cap_stop, self.btn_capture_stop2):
                button.configure(state=tk.NORMAL if active else tk.DISABLED)
            st = self._cap.stats()
            self.capture_rate_combo.configure(state=tk.DISABLED if active or saving else "readonly")
            hz = st["telemetry_save_hz"] if st["status"] != "空闲" else self.var_cap_hz.get()
            actual = f"{st['actual_sample_hz']:.1f}" if st["actual_sample_hz"] is not None else "—"
            self.var_capture_detail.set(f"采集设置 {hz} Hz · 实存 {actual} Hz（主机收包时标） · 已写遥测 {st['samples']} 帧 · 命令 {st['commands']} 条 · 排队 {st['queued']} · 丢弃 {st['dropped']} · {st['status']}")
            if getattr(self, "_observer_error", None):
                self.var_capture_detail.set("采集旁路异常：" + self._observer_error)
            report = dict(self._motion_report)
            if self._motion_active():
                phases = {"approach": "前往首位置", "outbound": "起点 → 终点", "return": "终点 → 起点", "running": "分组往复中", "trajectory": "按轨迹播放", "settling": "末帧平滑收敛中", "complete": "已完成，持续保持末目标", "braking": "执行已规划轨迹并平滑制动", "hold": "持续保持"}
                phase = phases.get(report.get("phase"), "启动中")
                if report.get("motion_action") == "go_to_start":
                    phase = "前往初始位置" if report.get("phase") == "approach" else "已到初始位置，持续保持" if report.get("phase") == "complete" else phase
                details = []
                for group, state in report.get("group_motion", {}).items():
                    frequency = f"{state['frequency_hz']:.6g} Hz / {state['cycle_s']:.6g} s" if state.get("frequency_hz") else "定点保持"
                    progress = f"第 {state['cycle']+1} 轮" if state["phase"] in ("outbound", "return") else phases.get(state["phase"], "")
                    details.append(f"{GROUP_LABELS[group]} {frequency}（{progress}）")
                if report.get("motion_source") == "file":
                    details = [f"文件 {report.get('source_time_s', 0):.3f}/{report.get('source_duration_s', 0):g}s · 帧 {report.get('source_frame_index')} / {report.get('source_sample_count', 0)-1}"]
                logic = SMOOTHING_LABELS.get(report.get("smoothing_mode"), "")
                mode = SEND_MODE_LABELS.get(report.get("send_mode"), "")
                timing = report.get("timing", {})
                gap = timing.get("interval_max_ms")
                quality = f" · 最大间隔 {gap:.2f} ms · 漏周期 {timing.get('skipped_deadlines', 0)}" if gap is not None else ""
                kf=report.get('kalman_septic',{})
                if 'corrections' in kf:
                    quality+=f" · KF 校正 {kf['corrections']} / 重复 {kf['duplicates']} · 约束待重试 {kf['constraint_rejections']}"
                ff_report = report.get('feedforward')
                if ff_report:
                    nonzero = {mid: value for mid, value in ff_report['sent_a'].items() if abs(value) > 1e-8}
                    suspended = [mid for mid, status in ff_report.get('motor_status', {}).items() if status['status'] & 64]
                    quality += ' · 重力前馈目标 '+('，'.join(f'{mid} {v:+.4f} A' for mid, v in nonzero.items()) or '渐入中 0 A')
                    if suspended:
                        quality += ' · 短接暂停输出：'+'、'.join(suspended)
                    actual = ff_report.get('motor_status', {})
                    if actual:
                        quality += ' · 电机实加 '+ '，'.join(f"{mid} {v['applied_a']:+.4f} A" for mid,v in actual.items())
                    if ff_report['clipped']:
                        quality += ' · 已限幅：'+'、'.join(ff_report['clipped'])
                    for source, label in (('held_feedback', '沿用姿态'), ('reference_angle', '参考姿态')):
                        mids = [mid for mid, value in ff_report.get('pose_sources', {}).items() if value == source]
                        if mids:
                            quality += ' · '+label+'：'+'、'.join(mids)
                self.rec_status.set(f"{phase} · {logic} {mode} · {report.get('elapsed_s', 0):.2f}s · " + " · ".join(details) + f" · 实发 {report.get('rate_hz', 0):.1f} Hz" + quality)
            elif report.get("phase") == "error":
                self.rec_status.set("已停止：" + report["error"])
            feedback = self._feedback()
            for mid in IDS:
                self.rec_actual[mid].set(f"{feedback[mid]:.3f}" if mid in feedback else "—")
                values = report.get("values", {})
                self.rec_target[mid].set(f"{values[mid]:.3f}" if mid in values else "—")
            self._sync_action_buttons()
            result = getattr(self, "_recovery_result", None)
            if result:
                path, error = result
                self._recovery_result = None
                if error:
                    messagebox.showerror("恢复日志", error)
                else:
                    messagebox.showinfo("恢复日志", "已保存：" + path)
            if self._close_requested and not saving and not self._current.busy():
                super()._on_close()
                return
            self.after(200, self._extension_tick)

        def _on_close(self):
            self._close_requested = True
            self._current.stop()
            self._stop_motion()
            if self._cap.active():
                self._on_cap_stop()
            if not (self._saving_thread and self._saving_thread.is_alive()) and not self._current.busy():
                super()._on_close()

    return ExtendedApp
