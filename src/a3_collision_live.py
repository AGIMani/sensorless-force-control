"""Read-only, same-frame current feedback and trend view for collision experiments."""
from collections import deque
import math
import struct
import threading
import time
import tkinter as tk
from tkinter import ttk
from typing import NamedTuple

from a3_collision_detector import FINGERS, FINGER_MOTORS, field, measured_current, predict_feedback
from a3_motion import LABELS, ROTARY

FINGER_ORDER = ("index", "middle", "ring", "pinky", "thumb")
WINDOW_S = 6
SAMPLE_S = .02
STALE_S = .30
COLORS = ("#246398", "#B85D12", "#008069")


def display_motors(selected):
    fingers = [f for f in FINGER_ORDER if selected.intersection(FINGER_MOTORS[f])]
    result = []
    for finger in fingers or ("index", "middle"):
        linear = FINGERS[finger]["ids"]
        result.extend(linear)
        result.extend(m for m in FINGER_MOTORS[finger] if m in selected and m not in linear)
    return tuple(result)


class Current(NamedTuple):
    measured: float | None
    predicted: float | None
    difference: float | None
    status: str
    detail: str = ""
    position: float | None = None


class CurrentFrame(NamedTuple):
    received: float
    tick_ms: int
    readings: dict


def read_currents(base, payload, motor_ids, models):
    """Use the actual positions, driver temperatures and signed Iq from this one H7 payload."""
    _, mit_mask, _, mask = struct.unpack_from("<HHII", payload)
    readings = {}
    for finger, spec in FINGERS.items():
        mids = spec["ids"]
        if not any(mid in motor_ids for mid in mids):
            continue
        records = []
        for mid in mids:
            slot = int(mid[1:])
            start = 12 + slot*24
            records.append(base._self_motor_record(payload[start:start+24], bool(mask & (1 << slot)), None))
        model = models.get(finger)
        positions = [field(record, "pos_actual") for record in records]
        result = None
        status = "未加载该指模型"
        detail = ""
        if model is not None:
            try:
                result, status, detail = predict_feedback(model, mids, records, positions)
            except (ValueError, ArithmeticError):
                status = "预测异常"
        for j, mid in enumerate(mids):
            if mid in motor_ids:
                measured = measured_current(mid, records[j])
                predicted = float(result["iq_raw"][j]) if result is not None else None
                difference = predicted - measured if predicted is not None and measured is not None else None
                readings[mid] = Current(measured, predicted, difference, "实测缺失" if measured is None else status,
                                        detail, positions[j])

    # Rotary telemetry reports self-axis degrees and MIT motor-side degrees.
    for mid in motor_ids:
        if mid in readings:
            continue
        record = {}
        if mid.startswith("MIT"):
            i = int(mid[3:])
            raw = payload[444+i*20:464+i*20]
            if len(raw) == 20 and mit_mask & (1 << i) and base.mit_ident_ok(raw, i):
                record = base._mit_motor_record(raw, True, None, i)
        else:
            slot = int(mid[1:])
            start = 12 + slot*24
            record = base._self_motor_record(payload[start:start+24], bool(mask & (1 << slot)), None)
        measured = field(record, "iq_meas")
        position = field(record, "pos_actual")
        if mid.startswith("MIT") and position is not None:
            position = base.mit_motor_to_out(position)
        readings[mid] = Current(measured, None, None, "无该轴模型" if measured is not None else "实测缺失",
                                position=position)
    return readings


class CurrentSampler:
    """Sample the latest verified payload, independently of the motion / scoring threads."""
    def __init__(self, base, feedback, client, models, motor_ids):
        self.base, self.feedback, self.client = base, feedback, client
        self.models, self.motor_ids = models, motor_ids
        self.history = deque(maxlen=math.ceil(WINDOW_S/SAMPLE_S)+2)
        self.lock = threading.Lock()
        self.stopped = threading.Event()
        self.thread = threading.Thread(target=self.run, name="collision-current-preview", daemon=True)

    def snapshot(self):
        with self.lock:
            return tuple(self.history)

    def run(self):
        last_key = None
        last_frame = None
        while not self.stopped.is_set():
            payload, received = self.feedback(self.client)
            if payload is not None and time.perf_counter() - received <= STALE_S:
                seq, _, tick = struct.unpack_from("<HHI", payload)
                key = seq, tick
                if key != last_key:
                    readings = read_currents(self.base, payload, self.motor_ids, self.models)
                    frame = CurrentFrame(received, tick, readings)
                    with self.lock:
                        if last_frame and (tick <= last_frame.tick_ms or received-last_frame.received > STALE_S):
                            self.history.clear()
                        while self.history and tick-self.history[0].tick_ms > WINDOW_S*1000:
                            self.history.popleft()
                        self.history.append(frame)
                    last_key, last_frame = key, frame
            self.stopped.wait(SAMPLE_S)


def _unit(mid):
    return "A" if mid.startswith("MIT") else "Iq 码"


def _text(value, mid, signed=False):
    if value is None:
        return "—"
    precision = 3 if mid.startswith("MIT") else 2
    return format(value, ("+" if signed else "") + f".{precision}f")


class LiveCurrentPanel(ttk.LabelFrame):
    def __init__(self, parent, base, feedback):
        super().__init__(parent, text="实时电流", padding=(7, 3, 7, 5))
        self.base, self.feedback = base, feedback
        self.client = self.models = self.sampler = self.timer = None
        self.motor_ids = ()
        self.show_position_units = False
        self.last_rows = {}
        self.plot_key = None
        self.latest_frame = None

        self.columnconfigure(1, weight=1)
        left = ttk.Frame(self)
        left.grid(row=0, column=0, rowspan=2, sticky="nsew", padx=(0, 10))
        columns = ("motor", "position", "measured", "predicted", "difference", "unit", "status")
        self.table = ttk.Treeview(left, columns=columns, show="headings", selectmode="browse", height=6)
        for key, title, width in zip(columns, ("电机", "实测位置 (mm)", "实测", "预测", "预测−实测", "电流单位", "数据状态"),
                                     (140, 106, 62, 62, 82, 66, 125)):
            self.table.heading(key, text=title)
            self.table.column(key, width=width, minwidth=45, stretch=False,
                              anchor="e" if key in ("position", "measured", "predicted", "difference") else "w")
        scroll = ttk.Scrollbar(left, orient="vertical", command=self.table.yview)
        self.table.configure(yscrollcommand=scroll.set)
        self.table.pack(side="left", fill="both", expand=True)
        scroll.pack(side="left", fill="y")
        legend = ttk.Frame(self)
        legend.grid(row=0, column=1, sticky="ew")
        self.caption = ttk.Label(legend)
        self.caption.pack(side="left")
        for title, color in zip(("实测", "预测", "预测−实测"), COLORS):
            ttk.Label(legend, text=title, foreground=color).pack(side="left", padx=(10, 0))
        self.chart = tk.Canvas(self, width=295, height=145, background="white",
                               highlightthickness=1, highlightbackground="#D9E2E8")
        self.chart.grid(row=1, column=1, sticky="nsew")
        self.help_text = "点选电机查看最近 6 秒的曲线。闭合时按滤波差值和确认时长判断碰撞，外推帧也参与判断。"
        self.note = ttk.Label(self, text=self.help_text, wraplength=850, justify="left")
        self.note.grid(row=2, column=0, columnspan=2, sticky="w", pady=(3, 0))
        self.bind("<Map>", self._mapped)
        self.bind("<Unmap>", self._unmapped)
        self.bind("<Destroy>", self._unmapped)

    def configure_source(self, client, models, motor_ids):
        if self.client is client and self.models is models and self.motor_ids == motor_ids:
            return
        self._stop()
        self.client, self.models = client, models
        if self.motor_ids != motor_ids:
            self.show_position_units = not ROTARY.isdisjoint(motor_ids)
            self.table.heading("position", text="实测位置" if self.show_position_units else "实测位置 (mm)")
            chosen = self.table.selection()
            self.table.delete(*self.table.get_children())
            for mid in motor_ids:
                self.table.insert("", "end", iid=mid)
            if motor_ids:
                self.table.selection_set(chosen[0] if chosen and chosen[0] in motor_ids else motor_ids[0])
        self.motor_ids = motor_ids
        self.last_rows.clear()
        self.plot_key = None
        self._render(())
        if self.winfo_ismapped():
            self._start()

    def _start(self):
        if self.sampler is None and self.client is not None and self.motor_ids:
            self.sampler = CurrentSampler(self.base, self.feedback, self.client, self.models, self.motor_ids)
            self.sampler.thread.start()
        if self.timer is None:
            self._refresh()

    def _stop(self):
        self.latest_frame = None
        if self.timer is not None:
            self.after_cancel(self.timer)
            self.timer = None
        if self.sampler is not None:
            self.sampler.stopped.set()
            self.sampler = None

    def _mapped(self, event):
        if event.widget is self:
            self._start()

    def _unmapped(self, event):
        if event.widget is self:
            self._stop()

    def _refresh(self):
        self.timer = self.after(100, self._refresh)
        frames = self.sampler.snapshot() if self.sampler is not None else ()
        if frames and time.perf_counter()-frames[-1].received > STALE_S:
            frames = ()
        self._render(frames)

    def live_motor_text(self, mid):
        """Use the same fresh frame and units as the visible table for a stopped finger."""
        frame = self.latest_frame
        if self.client is None:
            return "未连接"
        if frame is None or time.perf_counter()-frame.received > STALE_S or mid not in frame.readings:
            return "等待遥测"
        row = frame.readings[mid]
        position_unit = "°" if mid in ROTARY else " mm"
        return (f"{mid} 实测位置 {_text(row.position, mid)}{position_unit}"
                f" · 电流 {_text(row.measured, mid)} {_unit(mid)}")

    def _render(self, frames):
        latest = frames[-1] if frames else None
        self.latest_frame = latest
        idle = "等待遥测" if self.client is not None else "未连接"
        title = f"实时电流 · 设备时间 {latest.tick_ms / 1000:.3f} s" if latest else f"实时电流 · {idle}"
        if self.cget("text") != title:
            self.configure(text=title)
        missing = Current(None, None, None, idle)
        for mid in self.motor_ids:
            row = latest.readings[mid] if latest else missing
            position = "—"
            if row.position is not None:
                position = f"{row.position:.2f}"
                if self.show_position_units:
                    position += "°" if mid in ROTARY else " mm"
            values = (LABELS[mid], position, _text(row.measured, mid), _text(row.predicted, mid),
                      _text(row.difference, mid, signed=True), _unit(mid), row.status)
            if self.last_rows.get(mid) != values:
                self.table.item(mid, values=values)
                self.last_rows[mid] = values
        selected = self.table.selection()
        mid = selected[0] if selected else None
        width, height = self.chart.winfo_width(), self.chart.winfo_height()
        key = (mid, latest.received if latest else None, latest.tick_ms if latest else None, width, height, idle)
        if key == self.plot_key or mid is None:
            return
        self.plot_key = key
        self.caption.configure(text=f"{LABELS[mid]}（{_unit(mid)}）")
        detail = latest.readings[mid].detail if latest else ""
        note = f"{LABELS[mid].split()[0]} · {detail}" if detail else self.help_text
        if self.note.cget("text") != note:
            self.note.configure(text=note)
        self.chart.delete("all")
        if width < 80 or height < 55:
            return
        if not frames:
            self.chart.create_text(width/2, height/2, text=idle, fill="#617683")
            return
        self._draw_trend(frames, mid, width, height)

    def _draw_trend(self, frames, mid, width, height):
        left, right = 53, width-8
        past = frames[-1].tick_ms-WINDOW_S*1000
        traces = [(f.tick_ms, f.readings[mid][:3]) for f in frames]
        # Measured and predicted share one scale. The difference has a separate, zero-referenced scale.
        split = int((height-19)*.57)
        for indices, top, bottom in (((0, 1), 7, split-5), ((2,), split+10, height-21)):
            vals = [row[i] for _, row in traces for i in indices if row[i] is not None]
            if not vals:
                continue
            if indices == (2,):
                vals.append(0.)
            low, high = min(vals), max(vals)
            margin = max((high-low)*.07, .001 if mid.startswith("MIT") else 1.)
            low, high = low-margin, high+margin
            def y(value):
                return bottom-(value-low)*(bottom-top)/(high-low)
            for value in (high, low):
                self.chart.create_line(left, y(value), right, y(value), fill="#E1E7EB")
                self.chart.create_text(left-4, y(value), anchor="e", text=f"{value:.3g}", fill="#536A79", font=("TkDefaultFont", 8))
            if low < 0 < high:
                self.chart.create_line(left, y(0), right, y(0), fill="#C2CDD3", dash=(3,3))
            for i in indices:
                points = []
                previous = None
                def draw_segment():
                    if len(points) >= 4:
                        self.chart.create_line(*points, fill=COLORS[i], width=2, dash=(5,3) if i==1 else ())
                    elif points:
                        x0, y0 = points
                        self.chart.create_oval(x0-1, y0-1, x0+1, y0+1, fill=COLORS[i], outline="")
                for tick, row in traces:
                    value = row[i]
                    if value is None or (previous is not None and tick-previous > STALE_S*1000):
                        draw_segment()
                        points = []
                    if value is not None:
                        x = left + (tick-past)*(right-left)/(WINDOW_S*1000)
                        points.extend((x, y(value)))
                    previous = tick
                draw_segment()
        for x, label in ((left, f"−{WINDOW_S} s"), (right, "现在")):
            self.chart.create_text(x, height-4, anchor="sw" if x==left else "se", text=label,
                                   fill="#536A79", font=("TkDefaultFont", 8))
