"""Passive recorder. Callbacks only timestamp/copy/enqueue; parsing and disk I/O run in a worker."""
from __future__ import annotations

import copy
import json
import math
import os
import queue
import re
import shutil
import struct
import threading
import time
import uuid
from collections import Counter
from datetime import datetime
from pathlib import Path

from a3_motion import IDS
from a3_metadata import APP_VERSION, PROTOCOL, PARSER, REVISION, STREAMS, digest, units, data_gaps, source_catalog

FIELDS = ("pos_actual", "pos_ref", "pos_error", "iq_meas", "iq_ref", "temperature_c", "velocity_actual", "velocity_ref")
TELEMETRY_SAVE_HZ = 50
TELEMETRY_SAVE_RATES = (50, 100, 500)
SOURCE_TIME = dict(clock_id=None, clock_epoch_id=None, seq=None, tick=None, unit=None, sample_cycle_id=None)
EXECUTION_KEYS = ("last_received_seq", "last_received_id", "last_accepted_seq", "last_accepted_id", "last_applied_seq", "last_applied_id",
                  "received_tick", "applied_tick", "accepted_target", "applied_target", "target_update_count", "reject_reason", "watchdog_state", "target_age_s")
PROTECTION_KEYS = ("fault_word_raw", "fault_decode_version", "active_fault_codes", "latched_fault_codes", "inhibit_reason", "trigger_source", "trigger_tick",
                   "recovery_tick", "clear_reason", "auto_recover_enabled", "recovery_count")


def now():
    return time.perf_counter(), time.time()


def iso(unix=None):
    return datetime.fromtimestamp(time.time() if unix is None else unix).astimezone().isoformat(timespec="milliseconds")


def clean(obj):
    if isinstance(obj, float):
        return obj if math.isfinite(obj) else None
    if isinstance(obj, dict):
        return {str(k): clean(v) for k, v in obj.items()}
    if isinstance(obj, (list, tuple)):
        return [clean(v) for v in obj]
    if isinstance(obj, (bytes, bytearray)):
        return bytes(obj).hex()
    return obj


def dump(obj):
    return json.dumps(clean(obj), ensure_ascii=False, allow_nan=False, separators=(",", ":"))


def motor_defaults(mid, base):
    """Move repeated absent-source descriptions into the header without losing values."""
    protection = dict.fromkeys(PROTECTION_KEYS)
    protection["thresholds"] = dict.fromkeys(("temperature_shutdown", "temperature_recovery", "hysteresis",
        "current_continuous", "current_peak", "undervoltage", "stall", "following_error", "delay_s", "derating"))
    state = base._blank_motor_state()
    state.update(control_mode=None, output_stage_enabled=None, fault_latched=None, homing_state=None)
    telemetry = dict.fromkeys(("gravity_iq", "home_state", "open_spin_freq_hz", "status_b_u32", "driver_auto_recover",
        "can_rx_error_count", "can_tx_error_count", "id_meas", "id_ref", "vd", "vq_cmd", "elec_angle_rad", "force_n", "slot_identity"))
    telemetry.update(protection=protection, command_execution=dict.fromkeys(EXECUTION_KEYS),
        temperature={"sensor_id": f"{mid}.mcu" if mid.startswith("S") else None,
            **dict.fromkeys(("raw_value", "raw_adc", "unfiltered_c", "filtered_c", "protection_used_c",
                            "sensor_fault", "sample_tick"))})
    return {"source_time": dict(SOURCE_TIME), "rx_count": None, "update_mask": None, "source_sequence_gap": None,
        "field_sources": {field: {"source_record_id": None, "source_time": None, "last_update_host_t_s": None,
            "age_s": None, "updated": None, "fresh": None, "reason": "no_per_axis_source_timestamp"} for field in FIELDS},
        "state": state, "extra": {"telemetry": telemetry, "derived": {}}}


def compact_defaults(value, defaults):
    result = {}
    for key, item in value.items():
        if key not in defaults:
            result[key] = item
        elif item != defaults[key]:
            result[key] = compact_defaults(item, defaults[key]) if isinstance(item, dict) and isinstance(defaults[key], dict) else item
    return result


class PassiveCapture:
    def __init__(self, base, mapping, urdf, queue_size=8192):
        self.base, self.mapping, self.urdf = base, copy.deepcopy(mapping), copy.deepcopy(urdf)
        self.queue_size = queue_size
        self._lock = threading.RLock()
        self._stop_lock = threading.Lock()
        self._running = False
        self._thread = None
        self.status, self.error = "空闲", None
        self.final_path = self.jsonl = None
        self.origin = 0.0
        self.telemetry_save_hz = TELEMETRY_SAVE_HZ
        self._reset()

    def _reset(self):
        self._q = queue.Queue(self.queue_size)
        self._stop_evt = threading.Event()
        self.stop_stamp = None
        self.dropped, self._drop_reported = 0, 0
        self._id = 0
        self.counts = Counter()
        self.input_counts, self.drop_counts = Counter(), Counter()
        self.observed = Counter()
        self.fields = {mid: {f: Counter() for f in FIELDS} for mid in IDS}
        self.axis_valid = Counter()
        self.last_cmd, self.last_state, self.stream_refs = {}, {}, {}
        self.param_id, self.mapping_id = None, "m001"
        self.segment_n = 1
        self.last_tick = self.last_seq = self.last_sample_t = None
        self._saved_window = None
        self._sampling_epoch = self._sampling_origin_tick = None
        self.telemetry_received = self.telemetry_sampled_out = 0
        self.tick_epoch, self.tick_wrap, self.seq_missing, self.seq_duplicate = 1, 0, 0, 0
        self.segments, self.stream_stats = {}, {}
        self.validation_errors = []
        self.parameter_hash = None
        self._rxbuf = bytearray()
        self._ingress_lock = threading.RLock()
        self._ingress_tick = self._ingress_seq = None
        self._ingress_epoch, self._ingress_wrap = 1, 0
        self._ingress_missing = self._ingress_duplicate = self._ingress_out_of_order = 0
        self._seen_missing = self._seen_duplicate = self._seen_out_of_order = 0
        self._worker_rx_dropped = 0
        self._ingress_mit = {}
        self._offered_parameter_hash = None
        self.max_gap = None
        self._first_t = self._last_t = None
        self.stop_reason = ""
        self.parse_errors = 0

    def active(self):
        return self._running

    def stats(self):
        with self._lock:
            n = self.counts["sample"]
            span = None if self._first_t is None else self._last_t-self._first_t
            return {"running": self._running, "samples": self.counts["sample"], "commands": self.counts["command"],
                    "dropped": self.dropped, "status": self.status, "path": self.final_path,
                    "origin": self.origin, "error": self.error, "queued": self._q.qsize(),
                    "telemetry_save_hz": self.telemetry_save_hz,
                    "actual_sample_hz": (n-1)/span if n > 1 and span and span > 0 else None,
                    "telemetry_received": self.telemetry_received,
                    "telemetry_sampled_out": self.telemetry_sampled_out}

    def start(self, directory, name, parameters, device_id, *, network=None, telemetry_hz=TELEMETRY_SAVE_HZ):
        with self._lock:
            if self._running or (self._thread and self._thread.is_alive()) or self.status == "保存中":
                raise RuntimeError("上一段采集仍在录制或保存")
            if isinstance(telemetry_hz, bool) or telemetry_hz not in TELEMETRY_SAVE_RATES:
                choices = "、".join(str(hz) for hz in TELEMETRY_SAVE_RATES)
                raise ValueError(f"遥测采集频率可选 {choices} Hz")
            if network and telemetry_hz != TELEMETRY_SAVE_HZ:
                raise ValueError(f"network_data 模型数据使用 {TELEMETRY_SAVE_HZ} Hz，其他采集频率请在数据采集页选择")
            self._reset()
            self.telemetry_save_hz = int(telemetry_hz)
            self.error = None
            self.status = "未开始"
            self.origin, unix = now()
            capture_id = datetime.now().strftime("%Y%m%dT%H%M%S") + "_" + uuid.uuid4().hex[:12]
            safe = re.sub(r'[<>:"/\\|?*\x00-\x1f]', "_", name.strip() or "capture").rstrip(". ")[:80] or "capture"
            directory = Path(directory)
            directory.mkdir(parents=True, exist_ok=True)
            self.network = copy.deepcopy(network) if network else None
            if self.network:
                split = self.network.get("split")
                index = self.network.get("index")
                if split not in ("train", "test") or not isinstance(index, int) or not 1 <= index <= 999999:
                    raise ValueError("network_data 必须选择 train/test，序号范围 1-999999")
                if not self.network.get("condition_id") or not self.network.get("normal_free_confirmed"):
                    raise ValueError("请填写固定工况标记并确认正常空载")
                self.final_path = directory / f"{split}_{index:03d}.json"
            else:
                self.final_path = directory / f"{safe}_{capture_id}.json"
            if self.final_path.exists():
                raise FileExistsError(f"文件已存在，请改用其他序号：{self.final_path.name}")
            self.jsonl = self.final_path.with_suffix(".jsonl")
            hand_set = {m.get("hand") for m in self.mapping.values()}
            hand = next(iter(hand_set)) if len(hand_set) == 1 else None
            profile = {"model": "A3.2", "handedness": hand, "profile_id": "A3.2-self18-MIT2", "revision": "2026-10-08",
                       "expected_linear_count": 14, "expected_rotary_count": 6, "expected_motor_ids": list(IDS),
                       "installed_motor_ids": [mid for mid, m in self.mapping.items() if m["installed"]], "telemetry_layout": "S00-S17+MIT0-MIT1"}
            profile["hash"] = digest(profile)
            session = {"capture_id": capture_id, "device_id": device_id, "hand_type": hand, "power_cycle_id": None,
                "firmware_version": None, "firmware_components": None, "app_version": APP_VERSION,
                "app_source_sha256": getattr(self, "app_source_sha256", None), "parser_version": PARSER, "protocol_version": PROTOCOL,
                "control_config_id": None, "control_config_hash": digest(parameters), "calibration_id": None,
                "started_at": iso(unix), "host_monotonic_origin_s": self.origin, "mapping_id": self.mapping_id,
                "hardware_profile": profile, "urdf": self.urdf, "kinematic_calibration": None,
                "test_context": copy.deepcopy(parameters.get("test_context", {})),
                "clock_definitions": {"host": {"clock": "perf_counter", "unit": "s", "unix_clock": "time.time"},
                    "h7": {"unit": "ms", "width": 32, "wrap": 4294967296, "epoch_source": "observed_reset_or_link_boundary",
                           "synchronization": None, "offset": None, "drift": None, "error_bound": None}},
                "source_tick_rule": "decrease from >0xF0000000 to <0x00100000 is wrap; other decreases start a new epoch",
                "recording_policy": {"telemetry_save_hz": self.telemetry_save_hz, "period_s": 1 / self.telemetry_save_hz,
                    "method": "complete_frame_h7_tick_window_before_queue", "sampling_clock": "h7_tick_ms",
                    "host_timestamps": "actual_receive_time_not_backfilled", "synthetic_frames": False,
                    "queue_item": "complete_CRC_verified_frame_not_serial_chunk",
                    "commands": "all_actual_sends", "external_streams": "original_source_rate"},
            }
            stamp = self._stamp(self.origin, unix)
            self.header = {"schema": "dexhand_state_capture_v1", "spec_revision": REVISION, "session": session,
                           "motor_mapping": copy.deepcopy(self.mapping), "units": units(self.mapping),
                           "mapping_sets": [{"id": self.mapping_id, **stamp, "source": "configured_mapping", "motors": copy.deepcopy(self.mapping)}]}
            if self.network:
                self.header["schema"] = "a3_network_capture_v1"
                self.header["compatible_schema"] = "dexhand_state_capture_v1"
                self.header["network_data"] = {**self.network, "version": 1,
                    "purpose": "normal_free_iq_baseline", "gravity_policy": "fixed_condition",
                    "raw_iq_preserved": True, "display_ema_tau_s": 0.060,
                    "ema_timebase": "h7_tick_unwrapped", "ema_max_gap_s": 0.060,
                    "split_policy": "whole_capture_no_random_frame_split"}
            self.header["record_defaults"] = {"encoding": "motor_shared_defaults_v1",
                "sample_motors": {mid: motor_defaults(mid, self.base) for mid in IDS},
                "rule": "Deep-merge per-motor defaults with sample overrides; explicit null overrides defaults. Actual readings, validity and wire bytes remain in each record."}
            # Fail at start, not several minutes later, if the destination cannot be opened.
            self._file = self.jsonl.open("x", encoding="utf-8", newline="\n", buffering=1024*1024)
            self._file.write(dump({"t": "header", "d": self.header}) + "\n")
            self._file.flush()
            self._running, self.status = True, "录制中"
            self._emit("event", self._record(stamp, type="capture_start", source="host", details={"path": str(self.final_path)}))
            self._process_parameter(parameters, "host_ui", stamp)
            self._offered_parameter_hash = self.parameter_hash
            self._thread = threading.Thread(target=self._writer, name="a3-passive-capture", daemon=False)
            self._thread.start()

    def _stamp(self, mono, unix):
        return {"t_s": mono - self.origin, "host_monotonic_s": mono, "host_unix_s": unix}

    def _record(self, stamp, **body):
        self._id += 1
        return {"id": f"r{self._id:09d}", **stamp, **body}

    def _offer(self, kind, value, mono=None, unix=None):
        if mono is None:
            mono, unix = now()
        with self._lock:
            if not self._running:
                return False
            self.input_counts[kind] += 1
            try:
                self._q.put_nowait((kind, value, self._stamp(mono, unix)))
                return True
            except queue.Full:
                self.dropped += 1
                self.drop_counts[kind] += 1
                self.drop_stamp = self._stamp(mono, unix)
                return False

    def raw_receive(self, data, mono, unix, buffer=None):
        """Assemble intact frames before queueing; retain all input for live monitoring."""
        if not data:
            return []
        with self._ingress_lock:
            stamp = self._stamp(mono, unix)
            buf = self._rxbuf if buffer is None else buffer
            frames = self._extract_frames(data, stamp, buf)
            if not self._running:
                return frames
            self.input_counts["rx_callbacks"] += 1
            for frame in frames:
                payload = frame[6:-2]
                meta = None
                if frame[4] == 3 and frame[5] == 2 and len(payload) in (444, 484):
                    seq, mit_mask, tick, _ = struct.unpack_from("<HHII", payload)
                    if self._ingress_tick is not None and tick < self._ingress_tick:
                        if self._ingress_tick > 0xF0000000 and tick < 0x00100000:
                            self._ingress_wrap += 1
                            self._offer("event", {"type": "tick_wrap", "source": "device", "details": {"old": self._ingress_tick, "new": tick}}, mono, unix)
                        else:
                            self._ingress_epoch += 1
                            self._ingress_wrap = 0
                            self._ingress_seq = None
                    missing = duplicate = out_of_order = 0
                    if self._ingress_seq is not None:
                        delta = (seq - self._ingress_seq) & 65535
                        duplicate, out_of_order = int(delta == 0), int(delta >= 32768)
                        missing = max(0, delta-1) if delta < 32768 else 0
                    self._ingress_missing += missing
                    self._ingress_duplicate += duplicate
                    self._ingress_out_of_order += out_of_order
                    self.seq_missing, self.seq_duplicate = self._ingress_missing, self._ingress_duplicate
                    self._ingress_seq, self._ingress_tick = seq, tick
                    self.telemetry_received += 1
                    for idx in range(2):
                        raw = payload[444+idx*20:464+idx*20]
                        if mit_mask & (1 << idx) and len(raw) == 20 and self.base.mit_ident_ok(raw, idx):
                            status = (int.from_bytes(raw[12:16], "little"), raw[16] == 4)
                            if self._ingress_mit.get(idx) != status:
                                if self._offer("mit_status", (idx, status), mono, unix):
                                    self._ingress_mit[idx] = status
                    # USB/TCP may deliver several genuine 2 ms frames in one
                    # read. Decimate on the reported clock, not callback time:
                    # otherwise selecting 500 Hz still drops burst arrivals.
                    source_tick = tick+self._ingress_wrap*4294967296
                    if self._sampling_epoch != self._ingress_epoch:
                        self._sampling_epoch = self._ingress_epoch
                        self._sampling_origin_tick = source_tick
                    window = (self._ingress_epoch,
                              (source_tick-self._sampling_origin_tick)//(1000//self.telemetry_save_hz))
                    if self._saved_window is not None and window <= self._saved_window:
                        self.telemetry_sampled_out += 1
                        continue
                    self._saved_window = window
                    meta = {"missing": self._ingress_missing, "duplicate": self._ingress_duplicate,
                            "out_of_order": self._ingress_out_of_order, "epoch": self._ingress_epoch, "wrap": self._ingress_wrap}
                self._offer("rx", (frame, meta, self.drop_counts["rx"]), mono, unix)
            return frames

    def sent(self, data, send_ok, error, begin, end, source, context=None, requested=None, bytes_written=None):
        self._offer("tx", {"frame": bytes(data), "send_ok": bool(send_ok), "error": error,
                    "begin": begin, "source": source, "context": copy.deepcopy(context),
                    "requested": copy.deepcopy(requested), "bytes_written": bytes_written}, *end)

    def note_event(self, typ, details):
        self._offer("event", {"type": typ, "details": copy.deepcopy(details), "source": "host"})

    def note_link(self, typ, detail):
        self._offer("link", {"type": typ, "detail": detail})

    def note_parameter(self, values, source):
        fingerprint = digest(clean(values))
        with self._lock:
            if fingerprint == self._offered_parameter_hash:
                return
            if self._offer("parameter", (copy.deepcopy(values), source)):
                self._offered_parameter_hash = fingerprint

    # Legacy callers remain intact. The actual transport observer records once, including IAP/OTA.
    def note_batch(self, *args, **kwargs): pass
    def note_wire(self, *args, **kwargs): pass
    def on_hand_telem(self, *args, **kwargs): pass
    def note_board(self, *args, **kwargs): pass
    def note_protect(self, *args, **kwargs): pass
    def note_touch(self, *args, **kwargs): pass

    def stop(self, reason="user_stop"):
        with self._stop_lock:
            with self._lock:
                if not self._running and self.status not in ("录制中", "保存中"):
                    return self.final_path, self.error
                if self.stop_stamp is None:
                    self.stop_stamp = self._stamp(*now())
                    self.stop_reason = reason
                self._running = False
                self.status = "保存中"
                self._stop_evt.set()
            if self._thread and self._thread is not threading.current_thread():
                self._thread.join()
            if not self.error:
                try:
                    self._finalize()
                    self.status = "已保存"
                except Exception as exc:
                    self.error, self.status = str(exc), "写盘失败"
            return self.final_path, self.error

    def _emit(self, kind, obj):
        if kind == "sample":
            defaults = self.header["record_defaults"]["sample_motors"]
            obj = {**obj, "motors": {mid: compact_defaults(rec, defaults[mid]) for mid, rec in obj["motors"].items()}}
        self._file.write(dump({"t": kind, "d": obj}) + "\n")
        self.counts[kind] += 1

    def _event(self, stamp, typ, details, source="host"):
        self._emit("event", self._record(stamp, type=typ, source=source, details=details))

    def _new_segment(self, stamp, typ, details):
        self.segment_n += 1
        self._event(stamp, typ, {**details, "segment_id": f"seg{self.segment_n:03d}"})
        self.last_tick = self.last_seq = self.last_sample_t = None
        # Host recording gaps do not imply that the device clock restarted.

    def _process_parameter(self, values, source, stamp):
        fingerprint = digest(clean(values))
        if fingerprint == self.parameter_hash:
            return
        obj = self._record(stamp, mapping_id=self.mapping_id, source=source, requested_t_s=stamp["t_s"],
                           effective_t_s=None, confirmed_fields=[], values=values, requested_values=values)
        self._emit("parameter", obj)
        self.parameter_hash, self.param_id = fingerprint, obj["id"]
        self._event(stamp, "parameter_changed", {"parameter_id": self.param_id, "confirmed": False})

    def _writer(self):
        last_flush = time.perf_counter()
        try:
            while True:
                if self.dropped != self._drop_reported:
                    self._event(self.drop_stamp, "queue_drop", {"total": self.dropped, "by_source": dict(self.drop_counts)})
                    self._drop_reported = self.dropped
                try:
                    kind, value, stamp = self._q.get(timeout=.05)
                except queue.Empty:
                    if self._stop_evt.is_set():
                        break
                    self._file.flush()
                    continue
                if kind == "rx":
                    frame, meta, rx_dropped = value
                    if rx_dropped != self._worker_rx_dropped:
                        self._new_segment(stamp, "recording_gap", {"reason": "complete_receive_frame_queue_drop",
                            "dropped_frames": rx_dropped-self._worker_rx_dropped})
                        self._worker_rx_dropped = rx_dropped
                    try:
                        self._frame(frame, stamp, meta)
                    except (ValueError, struct.error, IndexError, KeyError) as exc:
                        self.parse_errors += 1
                        self._event(stamp, "parse_error", {"reason": str(exc), "raw_hex": frame.hex()})
                elif kind == "mit_status":
                    idx, (fault, enabled) = value
                    self._edge(stamp, f"MIT{idx}", "fault", fault, "fault_enter" if fault else "fault_clear")
                    self._edge(stamp, f"MIT{idx}", "enabled", enabled, "driver_enabled" if enabled else "driver_disabled")
                elif kind == "tx":
                    self._command(value, stamp)
                elif kind == "parameter":
                    self._process_parameter(*value, stamp)
                elif kind == "link":
                    self._new_segment(stamp, value["type"], {"detail": value["detail"]})
                    self._stream("link", stamp, value)
                elif kind == "event":
                    self._emit("event", self._record(stamp, **value))
                if time.perf_counter() - last_flush >= 1.0:
                    self._file.flush()
                    last_flush = time.perf_counter()
            if self._rxbuf:
                self._event(self.stop_stamp, "partial_frame", {"raw_hex": self._rxbuf.hex()})
            self._event(self.stop_stamp, "capture_stop", {"stop_reason": self.stop_reason})
            self._file.flush()
            os.fsync(self._file.fileno())
        except Exception as exc:
            self.error, self.status, self._running = str(exc), "写盘失败", False
        finally:
            self._file.close()

    def _extract_frames(self, data, stamp, buf):
        buf.extend(data)
        frames = []
        def diagnostic(kind, details):
            if self._running:
                if kind == "parse_error":
                    self.parse_errors += 1
                self._offer("event", {"type": kind, "details": details, "source": "transport"}, stamp["host_monotonic_s"], stamp["host_unix_s"])
        while len(buf) >= 8:
            at = buf.find(b"\xaa\x55")
            if at < 0:
                keep = 1 if buf[-1] == 0xAA else 0
                cut = len(buf)-keep
                diagnostic("rx_unframed", {"raw_hex": bytes(buf[:cut]).hex(), "reason": "non_AA55_or_noise"})
                del buf[:cut]
                break
            if at:
                diagnostic("rx_unframed", {"raw_hex": bytes(buf[:at]).hex()})
                del buf[:at]
            if len(buf) < 8:
                break
            length = int.from_bytes(buf[2:4], "little")+8
            if length <= 8 or length > 2048:
                diagnostic("parse_error", {"reason": "length", "raw_hex": bytes(buf[:6]).hex()})
                del buf[:2]
                continue
            if len(buf) < length:
                break
            frame = bytes(buf[:length])
            if self.base.crc16_modbus(frame[:-2]) != int.from_bytes(frame[-2:], "little"):
                diagnostic("parse_error", {"reason": "crc16", "raw_hex": frame.hex()})
                del buf[:2]
                continue
            del buf[:length]
            frames.append(frame)
        return frames

    def _frame(self, frame, stamp, meta=None):
        fun, payload = frame[5], frame[6:-2]
        if frame[4] != 3:
            self._event(stamp, "other_device_frame", {"wire_hex": frame.hex()})
        elif fun == 2 and len(payload) in (444, 484):
            self._sample(payload, stamp, meta)
        elif fun == 3 and len(payload) >= 8:
            seq, c, b, v = struct.unpack_from("<HhhH", payload)
            self._stream("board", stamp, {"seq": seq, "ntc_c_centi": c, "ntc_b_centi": b, "vin24_mV": v,
                "ntc_c_c": c / 100 if c != 32767 else None, "ntc_b_c": b / 100 if b != 32767 else None,
                "vin24_v": v / 1000 if v != 65535 else None, "sensor_location": "H7_board", "raw_hex": payload.hex()}, seq=seq)
        elif fun == 6 and len(payload) >= 8:
            bus, node, ot, oc, slot = payload[:5]
            self._stream("protect", stamp, {"bus": bus, "local_id": node, "over_temp": ot, "over_current": oc,
                "slot": slot, "motor_id": f"S{slot:02d}" if slot < 18 else None, "raw_hex": payload.hex()}, valid=slot < 18 and ot <= 1 and oc <= 1)
            if slot < 18 and ot <= 1 and oc <= 1:
                self._edge(stamp, f"S{slot:02d}", "reported_protection", [ot, oc], "fault_enter" if ot or oc else "fault_clear")
        elif fun == 4 and len(payload) >= 6:
            src, bus, cmd, status, length = struct.unpack_from("<BBBBH", payload)
            parsed = self.base.parse_touch_data(cmd, payload[6:6+length])
            parsed.update(src=src, bus=bus, cmd=cmd, status=status, raw_hex=payload.hex(), sensor_id=f"touch_{src}",
                          calibration_id=None, contact_truth=False)
            self._stream("tactile", stamp, parsed, seq=parsed.get("seq"), tick=parsed.get("ts"), valid=length <= len(payload)-6)
        else:
            self._stream("link", stamp, {"fun": fun, "wire_hex": frame.hex(), "kind": "device_response"})

    def _edge(self, stamp, mid, field, value, event_type):
        key = (mid, field)
        old = self.last_state.get(key)
        if old != value:
            self._event(stamp, event_type, {"motor_id": mid, "mapping_id": self.mapping_id, "parameter_id": self.param_id,
                "field": field, "old": old, "new": value, "source_tick": None}, "device_feedback")
        self.last_state[key] = value

    def _sample(self, payload, stamp, meta):
        seq, mit_mask, tick, mask = struct.unpack_from("<HHII", payload)
        t = stamp["t_s"]
        if self.last_sample_t is not None and t - self.last_sample_t > .5:
            self._new_segment(stamp, "telemetry_gap", {"gap_s": t - self.last_sample_t, "threshold_s": .5})
        if meta["epoch"] != self.tick_epoch:
            self._new_segment(stamp, "tick_rollback", {"old": self.last_tick, "new": tick})
        self.tick_epoch, self.tick_wrap = meta["epoch"], meta["wrap"]
        missing = meta["missing"]-self._seen_missing
        duplicate = meta["duplicate"]-self._seen_duplicate
        out_of_order = meta["out_of_order"]-self._seen_out_of_order
        self._seen_missing, self._seen_duplicate, self._seen_out_of_order = meta["missing"], meta["duplicate"], meta["out_of_order"]
        segid = f"seg{self.segment_n:03d}"
        seg = self.segments.setdefault(segid, {"sample_count": 0, "start_s": t, "end_s": t, "first_tick": tick,
            "last_tick": tick, "source_seq_missing": 0, "source_seq_duplicate": 0, "source_seq_out_of_order": 0, "intervals": Counter()})
        # Source continuity is evaluated on ALL received frames, before recording downsampling.
        seg["source_seq_missing"] += missing
        seg["source_seq_duplicate"] += duplicate
        seg["source_seq_out_of_order"] += out_of_order
        self.last_tick, self.last_seq, self.last_sample_t = tick, seq, t
        if not seg["sample_count"]:
            seg.update(start_s=t, first_tick=tick + self.tick_wrap * 4294967296)
        if seg["sample_count"]:
            gap = t - seg["end_s"]
            seg["intervals"][max(0, round(gap * 10000))] += 1
        seg["sample_count"] += 1
        seg.update(end_s=t, last_tick=tick + self.tick_wrap * 4294967296)
        if self._last_t is not None:
            self.max_gap = max(self.max_gap or 0, t - self._last_t)
        self._first_t = t if self._first_t is None else self._first_t
        self._last_t = t
        motors = {}
        for i, mid in enumerate(IDS):
            cmd = self.last_cmd.get(mid)
            if i < 18:
                raw = payload[12+i*24:36+i*24]
                alive = bool(mask & (1 << i))
                rec = self.base._self_motor_record(raw, alive, cmd["id"] if cmd else None)
            else:
                raw = payload[444+(i-18)*20:464+(i-18)*20]
                alive = bool(mit_mask & (1 << (i-18))) and len(raw) == 20 and self.base.mit_ident_ok(raw, i-18)
                rec = self.base._mit_motor_record(raw, alive, cmd["id"] if cmd else None, i-18)
            rec["valid"] = alive
            rec["raw_payload_hex"] = raw.hex()
            rec["source_time"] = dict(SOURCE_TIME)
            rec.update(rx_count=None, update_mask=None, source_sequence_gap=None)
            rec["field_sources"] = {}
            for field in FIELDS:
                valid = bool(rec["field_validity"].get(field)) and alive and rec.get(field) is not None
                rec["field_validity"][field] = valid
                if not alive:
                    rec["invalid_reasons"][field] = "device_invalid" if raw else "not_in_frame"
                rec["field_sources"][field] = {"source_record_id": None, "source_time": None, "last_update_host_t_s": None,
                    "age_s": None, "updated": None, "fresh": None, "reason": "no_per_axis_source_timestamp"}
                self.fields[mid][field]["valid_count" if valid else "missing_count"] += 1
                self.fields[mid][field]["freshness_unknown_count"] += 1
                if valid:
                    self.observed[f"{mid}.{field}"] += 1
            if alive:
                self.axis_valid[mid] += 1
            state = rec["state"]
            state.update(control_mode=None, output_stage_enabled=None, fault_latched=None, homing_state=None)
            telem = rec["extra"]["telemetry"]
            state["homing_state"] = telem.get("home_state") if alive else None
            if alive and telem.get("hold_state"):
                state["control_mode"] = telem["hold_state"]
                self._edge(stamp, mid, "short_hold", [telem["hold_state"],telem["hold_event_mod256"],telem["hold_exit_reason"]], "hold_state_change")
            protection = dict.fromkeys(PROTECTION_KEYS)
            protection["thresholds"] = dict.fromkeys(("temperature_shutdown", "temperature_recovery", "hysteresis", "current_continuous", "current_peak", "undervoltage", "stall", "following_error", "delay_s", "derating"))
            telem["protection"] = protection
            telem["command_execution"] = dict.fromkeys(EXECUTION_KEYS)
            temp_raw = struct.unpack_from("<h", raw, 22)[0] if i < 18 and not self.base.slot_is_open_spin(raw) else None
            telem["temperature"] = {"sensor_id": f"{mid}.mcu" if i < 18 else None, "raw_value": temp_raw,
                "raw_adc": None, "unfiltered_c": None, "filtered_c": None, "protection_used_c": None, "sensor_fault": None, "sample_tick": None}
            if not alive:
                state["enabled"] = state["fault_status"] = None
            elif i >= 18:
                state["control_mode"] = telem.get("mode")
                protection.update(fault_word_raw=telem.get("fault"), fault_decode_version=PROTOCOL,
                                  active_fault_codes=[name for bit, name in self.base.MIT_FAULT_BITS if (telem.get("fault", 0) >> bit) & 1])
                self._edge(stamp, mid, "fault", state["fault_status"], "fault_enter" if state["fault_status"] else "fault_clear")
                self._edge(stamp, mid, "enabled", state["enabled"], "driver_enabled" if state["enabled"] else "driver_disabled")
                self.observed[f"{mid}.fault_status"] += 1
            if alive and telem.get("gravity_iq") is not None:
                self.observed[f"{mid}.gravity_iq"] += 1
            if cmd:
                state.update(cmd.get("state", {}))
                hold = state.get("command_hold_start_s")
                if hold is not None:
                    state["hold_elapsed_s"] = max(0.0, t - hold)
            motors[mid] = rec
        obj = self._record(stamp, segment_id=segid, parameter_id=self.param_id, mapping_id=self.mapping_id,
            seq=seq, tick_ms=tick, source_seq_missing=missing, source_seq_duplicate=bool(duplicate),
            source_time={"clock_id": "h7", "clock_epoch_id": f"h7_{self.tick_epoch}", "tick": tick,
                         "tick_unwrapped": tick + self.tick_wrap * 4294967296, "seq": seq, "unit": "ms"},
            frame_format="h7_fun02_" + str(len(payload)), hand_type=self.header["session"]["hand_type"], rx_mask=mask, mit_mask=mit_mask,
            imu={"imu_roll_deg": None, "imu_pitch_deg": None, "imu_yaw_deg": None, "imu_valid": False,
                 "imu_flag": None, "imu_ok_cnt": None, "imu_hdr_cnt": None, "source_age_s": None},
            attitude={"yaw_deg": 0.0, "pitch_deg": 0.0, "roll_deg": 0.0, "source": "default", "source_stream": None, "source_t_s": None, "age_s": None},
            contact={f: {"state": "unknown", "source": None, "confidence": None, "time_uncertainty_ms": None} for f in ("thumb", "index", "middle", "ring", "pinky")},
            motors=motors, stream_refs=[{"stream_id": sid, "record_id": ref[0], "age_s": t-ref[1]} for sid, ref in self.stream_refs.items() if ref[1] <= t])
        self._emit("sample", obj)

    def _stream(self, sid, stamp, data, seq=None, tick=None, valid=True):
        obj = self._record(stamp, stream_id=sid, source_time={**SOURCE_TIME, "seq": seq, "tick": tick, "unit": "ms" if tick is not None else None},
            valid=bool(valid), age_s=None, data=data)
        if not self.observed[sid]:
            self._event(stamp, "data_source_available", {"stream_id": sid})
        self._emit("stream", obj)
        self.observed[sid] += 1
        st = self.stream_stats.setdefault(sid, {"first_t_s": stamp["t_s"], "last_t_s": stamp["t_s"], "count": 0, "intervals": Counter()})
        if st["count"]:
            st["intervals"][max(0, round((stamp["t_s"] - st["last_t_s"]) * 10000))] += 1
        st["last_t_s"], st["count"] = stamp["t_s"], st["count"] + 1
        self.stream_refs[sid] = (obj["id"], stamp["t_s"])

    def _command(self, entry, stamp):
        frame = entry["frame"]
        values, mask, seq, kind = {}, [], None, "raw_transport"
        wire_axes = {}
        aa55 = len(frame) >= 8 and frame[:2] == b"\xaa\x55"
        payload = frame[6:-2] if aa55 else frame
        fun = frame[5] if aa55 else None
        if (fun == 0x20 and len(payload) == 100) or (fun == 0x2A and len(payload) == 172):
            packed = struct.unpack("<B18f2f2f2f3x", payload[:100])
            seq = packed[0]
            positions = {mid: packed[i+1] for i, mid in enumerate(IDS[:18])}
            mit = {f"MIT{i}": {"pos_deg_motor": packed[19+i], "vel_rpm_motor": packed[21+i], "iq_a": packed[23+i]} for i in range(2)}
            values = {"self_pos": positions, "mit": mit}
            if fun == 0x2A:
                values['self_feedforward_a'] = dict(zip(IDS[:18], struct.unpack_from('<18f', payload, 100)))
            wire_axes = {**positions, **{mid: m["pos_deg_motor"] for mid, m in mit.items()}}
            mask, kind = list(IDS), "position"
        else:
            values = {"fun": fun, "payload_hex": payload.hex()}
            if fun in (0x21, 0x22, 0x23, 0x24, 0x25) and len(payload) >= 2:
                mask = self.base._capture_targets(payload[0], payload[1])
                values.update(bus=payload[0], node=payload[1])
                kind = {0x21: "enable", 0x22: "homing", 0x23: "position_pid", 0x24: "current_pid", 0x25: "open_spin"}[fun]
                if fun == 0x21 and len(payload) == 4 and payload[2] in (3,4):
                    kind = "hold_experiment"
            elif fun in (0x40, 0x41, 0x42, 0x43, 0xF0) or entry["source"] == "ota":
                kind = "firmware_update"
        ctx = entry.get("context") or {}
        obj = self._record(stamp, mapping_id=self.mapping_id, parameter_id=self.param_id, source=entry["source"], type=kind,
            protocol_seq=seq, values=values, target_mask=mask, send_ok=entry["send_ok"], execution_confirmed=None, ack_t_s=None, error=entry["error"],
            host_requested_values=entry.get("requested"), wire_values=values, wire_payload_hex=payload.hex(), wire_frame_hex=frame.hex(),
            protocol_version=PROTOCOL + ('+GLAB-v1-fun2A-172' if fun == 0x2A else ''), wire_axis_values=wire_axes, command_clock="host_send_return",
            tx_begin_t_s=entry["begin"][0]-self.origin, tx_end_t_s=stamp["t_s"], retry_of=None,
            bytes_written=entry["bytes_written"], device_receipt=None, device_application=None,
            trajectory_id=ctx.get("trajectory_id"), trajectory_segment_id=ctx.get("trajectory_segment_id"),
            control_mode=kind, transition=ctx or None)
        self._emit("command", obj)
        if entry["send_ok"]:
            for mid in mask:
                old = self.last_cmd.get(mid, {})
                state = {}
                if mid in wire_axes:
                    val = wire_axes[mid]
                    previous = old.get("wire_position")
                    direction = None if previous is None else (1 if val > previous else -1 if val < previous else 0)
                    state["command_direction"] = direction
                    state["last_command_direction"] = direction if direction else old.get("state", {}).get("last_command_direction")
                    if direction == 0:
                        state["command_hold_start_s"] = old.get("state", {}).get("command_hold_start_s")
                        if state["command_hold_start_s"] is None:
                            state["command_hold_start_s"] = stamp["t_s"]
                    else:
                        state["command_hold_start_s"] = None
                        state["hold_elapsed_s"] = 0 if direction else None
                    factor = 50 if mid.startswith("MIT") else 1
                    state["target"] = ctx.get("targets", {}).get(mid)
                    state["previous_target"] = ctx.get("previous_targets", {}).get(mid)
                    for key in ("target", "previous_target"):
                        if state[key] is not None:
                            state[key] *= factor
                self.last_cmd[mid] = {"id": obj["id"], "state": state, "wire_position": wire_axes.get(mid, old.get("wire_position"))}
        if ctx:
            key = (ctx.get("trajectory_id"), ctx.get("trajectory_segment_id"))
            if self.last_state.get("trajectory_segment") != key:
                self._stream("runtime", stamp, ctx)
                self._event(stamp, "trajectory_segment", ctx)
                self.last_state["trajectory_segment"] = key

    @staticmethod
    def _periods(hist):
        total = sum(hist.values())
        result = {"p50_s": None, "p95_s": None, "p99_s": None, "max_s": None, "algorithm": "histogram_0.1ms"}
        if total:
            ordered = sorted(hist.items())
            for quantile, key in ((.5, "p50_s"), (.95, "p95_s"), (.99, "p99_s")):
                count = 0
                for value, n in ordered:
                    count += n
                    if count >= math.ceil(total * quantile):
                        result[key] = value / 10000
                        break
            result["max_s"] = ordered[-1][0] / 10000
        return result

    def _summary(self):
        n = self.counts["sample"]
        span = None if self._first_t is None else self._last_t - self._first_t
        hz = (n-1)/span if n > 1 and span and span > 0 else None
        gaps = data_gaps(self.mapping)
        segments = []
        for sid, raw in self.segments.items():
            seg = {k: v for k, v in raw.items() if k != "intervals"}
            duration = seg["end_s"] - seg["start_s"]
            seg.update(segment_id=sid, host_span_s=duration, source_span_s=(seg["last_tick"]-seg["first_tick"])/1000,
                       sample_hz=(seg["sample_count"]-1)/duration if duration > 0 else None, intervals=self._periods(raw["intervals"]))
            segments.append(seg)
        naming = not any(g["code"] == "identity_unverified" for g in gaps)
        ready = {}
        for purpose in ("raw_replay", "position_following", "joint_animation", "delay_estimation", "current_physical", "current_loop_diagnosis", "thermal_protection_diagnosis", "load_gravity_diagnosis"):
            missing = [g["code"] for g in gaps if purpose in g["affected_analyses"]]
            if purpose != "raw_replay" and not n:
                missing.append("no_samples")
            ready[purpose] = {"ready": (not self.validation_errors) if purpose == "raw_replay" else not missing,
                "missing_requirements": missing, "motor_ids": list(IDS), "time_range_s": [self._first_t, self._last_t],
                "limitations": ["完整文件不等于诊断充分；掉线与缺失保持原始值和有效性标志"]}
        return {"completed": True, "stop_reason": self.stop_reason, "duration_s": self.stop_stamp["t_s"] if self.stop_stamp else None,
            "observation_start_s": self._first_t, "observation_end_s": self._last_t, "observation_span_s": span,
            "sample_count": n, "command_count": self.counts["command"], "event_count": self.counts["event"], "parameter_count": self.counts["parameter"],
            "queue_dropped_count": self.dropped, "queue_dropped_by_source": dict(self.drop_counts), "received_callback_counts": dict(self.input_counts),
            "telemetry_save_hz": self.telemetry_save_hz, "telemetry_received_count": self.telemetry_received,
            "telemetry_sampled_out_count": self.telemetry_sampled_out,
            "sampling_note": f"Requested {self.telemetry_save_hz}Hz; one genuine frame per H7 tick window. Intentional downsampling is separate from queue drops and source sequence losses; host receive times are preserved; no frames are repeated.",
            "count_scope": "rx queue items are complete frames filtered before queue; rx_callbacks are raw read callbacks; source sequence losses measured before downsampling",
            "parse_error_count": self.parse_errors, "source_seq_missing": self.seq_missing, "source_seq_duplicate": self.seq_duplicate,
            "actual_sample_hz": hz, "overall_sample_hz": hz, "actual_sample_hz_algorithm": "(N-1)/(last_host_receive_t-first_host_receive_t)",
            "source_sample_hz": sum(s["sample_count"]-1 for s in segments if s["source_span_s"] > 0) /
                sum(s["source_span_s"] for s in segments if s["source_span_s"] > 0)
                if any(s["source_span_s"] > 0 for s in segments) else None,
            "max_gap_s": self.max_gap, "segments": segments, "axis_valid_rate": {mid: self.axis_valid[mid]/n if n else None for mid in IDS},
            "field_statistics": {mid: {f: {**dict(c), "stale_count": None, "observed_update_hz": None} for f, c in ff.items()} for mid, ff in self.fields.items()},
            "stream_statistics": {sid: {"count": st["count"], "observed_period_s": (st["last_t_s"]-st["first_t_s"])/(st["count"]-1) if st["count"] > 1 else None,
                                       "jitter_intervals": self._periods(st["intervals"]), "source_missing_count": None} for sid, st in self.stream_stats.items()},
            "naming_compliant": naming, "analysis_readiness": ready, "data_gaps": gaps, "validation_errors": self.validation_errors,
            "save_started_at": self.save_started_at, "save_finished_at": iso(), "save_duration_s": time.perf_counter()-self.save_origin}

    def _finalize(self):
        self.save_origin = time.perf_counter()
        self.save_started_at = iso()
        capabilities = {sid: self.observed[sid] > 0 for sid in STREAMS}
        capabilities.update(telemetry=self.counts["sample"] > 0, command_logging=True)
        header = {**self.header, "capabilities": capabilities, "signal_sources": source_catalog(self.mapping, self.observed)}
        assemble(self.jsonl, self.final_path, header, self._summary)
        # Only successful network captures remove their own journal. A failed save
        # keeps the only recoverable source; ordinary capture behavior is unchanged.
        if getattr(self, "network", None):
            try:
                self.jsonl.unlink()
            except OSError as exc:
                # The completed JSON is valid even if antivirus locks the journal.
                self.error = f"JSON 已保存，恢复日志暂未清除：{exc}"


def assemble(journal, final, header, summary_factory):
    """One-pass partition, bounded RAM, no quadratic rescanning of multi-hour recordings."""
    parts = Path(str(final) + ".parts")
    parts.mkdir(exist_ok=False)
    handles, numbers = {}, Counter()
    try:
        with Path(journal).open(encoding="utf-8") as src:
            for line in src:
                rec = json.loads(line)
                kind, data = rec["t"], rec["d"]
                if kind == "header":
                    continue
                key = "stream_" + data["stream_id"] if kind == "stream" else kind
                if key not in handles:
                    handles[key] = (parts / (key + ".part")).open("w", encoding="utf-8", newline="\n")
                if numbers[key]:
                    handles[key].write(",\n")
                handles[key].write(dump(data))
                numbers[key] += 1
        for handle in handles.values():
            handle.close()
        tmp = Path(str(final) + ".tmp")
        with tmp.open("x", encoding="utf-8", newline="\n") as out:
            def pair(key, obj):
                out.write("," + dump(key) + ":" + dump(obj))
            def array(key):
                out.write("[")
                path = parts / (key + ".part")
                if path.exists():
                    with path.open(encoding="utf-8") as fh:
                        shutil.copyfileobj(fh, out, 1024 * 1024)
                out.write("]")
            out.write("{")
            for i, (key, obj) in enumerate(header.items()):
                if i:
                    out.write(",")
                out.write(dump(key) + ":" + dump(obj))
            for key, kind in (("parameter_sets", "parameter"), ("commands", "command"), ("samples", "sample"), ("events", "event")):
                out.write("," + dump(key) + ":")
                array(kind)
            out.write(',"external_streams":[')
            for i, (sid, (source, expected_period)) in enumerate(STREAMS.items()):
                if i:
                    out.write(",")
                out.write(dump({"stream_id": sid, "source": source, "schema_version": PARSER, "available": bool(numbers["stream_"+sid]),
                    "units": {"vin24_mV": "mV", "ntc_c_centi": "centi_degC", "ntc_b_centi": "centi_degC"} if sid == "board" else {},
                    "coordinate_frame": None, "expected_period_s": expected_period})[:-1])
                out.write(',"records":')
                array("stream_"+sid)
                out.write("}")
            out.write("]")
            summary = summary_factory()
            for kind, key in (("sample", "sample_count"), ("command", "command_count"), ("parameter", "parameter_count"), ("event", "event_count")):
                if summary.get(key) != numbers[kind]:
                    summary.setdefault("validation_errors", []).append({"code": "count_mismatch", "field": key})
                summary[key] = numbers[kind]
            pair("summary", summary)
            out.write("}")
            out.flush()
            os.fsync(out.fileno())
        # UUID names are unique. Do not replace a user file that appeared meanwhile.
        if Path(final).exists():
            raise FileExistsError(f"目标文件已存在：{final}")
        os.rename(tmp, final)
    finally:
        for handle in handles.values():
            handle.close()
        # Only remove the explicitly created partition directory, never the recoverable journal.
        if parts.is_dir():
            for path in parts.iterdir():
                if path.is_file() and path.suffix == ".part":
                    path.unlink()
            parts.rmdir()


def recover(journal, destination=None):
    """Recover complete records from a crashed JSONL; preserve a truncated last line as a gap."""
    journal = Path(journal)
    final = Path(destination) if destination else journal.with_name(journal.stem + "_recovered_" + uuid.uuid4().hex[:8] + ".json")
    cleaned = final.with_suffix(".recover.jsonl")
    header, counts, first, last, stop, errors = None, Counter(), None, None, None, []
    with journal.open(encoding="utf-8") as src, cleaned.open("x", encoding="utf-8") as out:
        for line_no, line in enumerate(src, 1):
            try:
                rec = json.loads(line)
            except json.JSONDecodeError:
                errors.append({"code": "damaged_journal_record", "line": line_no})
                continue
            out.write(dump(rec) + "\n")
            kind, data = rec["t"], rec["d"]
            if kind == "header":
                header = data
            counts[kind] += 1
            if kind == "sample":
                first = data["t_s"] if first is None else first
                last = data["t_s"]
            if kind == "event" and data.get("type") == "capture_stop":
                stop = data["t_s"]
    if header is None:
        raise ValueError("日志缺少元数据，无法按规范恢复")
    if stop is None:
        errors.append({"code": "incomplete_stop"})
    header["signal_sources"] = source_catalog(header["motor_mapping"], {})
    header["capabilities"] = {sid: False for sid in STREAMS}
    header["capabilities"].update(telemetry=counts["sample"] > 0, command_logging=True)
    summary = {"completed": True, "recovered": True, "stop_reason": "journal_recovery", "duration_s": stop,
               "sample_count": counts["sample"], "command_count": counts["command"], "event_count": counts["event"], "parameter_count": counts["parameter"],
               "observation_start_s": first, "observation_end_s": last, "observation_span_s": last-first if first is not None else None,
               "telemetry_save_hz": header.get("session", {}).get("recording_policy", {}).get("telemetry_save_hz", TELEMETRY_SAVE_HZ),
               "actual_sample_hz": (counts["sample"]-1)/(last-first) if counts["sample"] > 1 and last > first else None,
               "naming_compliant": False, "validation_errors": errors, "data_gaps": data_gaps(header["motor_mapping"]),
               "analysis_readiness": {"raw_replay": {"ready": not errors, "missing_requirements": errors, "limitations": ["恢复文件；原日志仍保留"]}}}
    assemble(cleaned, final, header, lambda: summary)
    cleaned.unlink()
    return final
