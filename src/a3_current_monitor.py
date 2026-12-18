"""Current inference/recording service shared by passive and force-grasp pages."""
from __future__ import annotations

import copy
from collections import deque
import json
import math
import queue
import struct
import threading
import time
import uuid
import webbrowser
from datetime import datetime
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path
from urllib.parse import urlparse, parse_qs
import tkinter as tk
from tkinter import ttk, filedialog, messagebox

from a3_baseline.config import GROUPS
from a3_motion import LABELS, IDS, ROTARY, PosePlan, GraspPlan

DEFAULT_MODEL = ""
DEFAULT_POSE = str(Path.home() / "Downloads" / "network_data_capture.json")
DEFAULT_DIRECTORY = str(Path.home() / "A3_captures")


def atomic_json(path, document):
    path = Path(path)
    path.parent.mkdir(parents=True, exist_ok=True)
    temporary = path.with_name(path.name + '.' + uuid.uuid4().hex + '.tmp')
    try:
        temporary.write_text(json.dumps(document, ensure_ascii=False, allow_nan=False, separators=(',', ':')), encoding='utf-8')
        temporary.replace(path)
    finally:
        if temporary.exists():
            temporary.unlink()
    return str(path)


class CurrentMonitor:
    def __init__(self, base):
        self.base = base
        self.lock = threading.RLock()
        self.model = None
        self.loading = False
        self.active = False
        self.status = '请选择模型并加载；电流监测可独立开启，位置命令由上方按钮操作'
        self.samples = []
        self.session = {}
        self.dropped = 0
        self.last_path = ''
        self.worker = None
        self.save_threads = []
        self.server = None
        self.latest_prediction = None
        self.control_history = deque(maxlen=2048)

    def load(self, path):
        with self.lock:
            if self.active or self.loading or (self.worker and self.worker.is_alive()):
                raise ValueError('请先停止监测，再加载模型')
            self.loading = True
            self.status = '正在后台加载基准模型…'
        def work():
            try:
                from a3_baseline.inference import BaselineModel
                model = BaselineModel(path)
                with self.lock:
                    self.model = model
                    self.status = '模型已加载 · 50 Hz · 125 帧预热 · 可开始力控抓握或单独监测'
            except Exception as exc:
                with self.lock:
                    self.status = '模型加载失败：' + str(exc)
            finally:
                with self.lock:
                    self.loading = False
        threading.Thread(target=work, name='current-model-load', daemon=True).start()

    def start(self, pose, duration, directory):
        with self.lock:
            if self.active or self.loading or (self.worker and self.worker.is_alive()):
                raise ValueError('上次监测正在运行或保存，请稍候')
            if self.model is None:
                raise ValueError('请先加载训练好的模型')
            if not math.isfinite(duration) or duration < 0:
                raise ValueError('监测时间须为非负数，0 表示持续到手动停止')
            selected = {mid for mid, rec in pose.get('motors', {}).items() if rec.get('selected')}
            groups = [g for g, spec in GROUPS.items() if selected.intersection(spec['linear']) and g in self.model.groups]
            if not groups:
                raise ValueError('姿态配置中未选中模型支持的直线电机')
            Path(directory).mkdir(parents=True, exist_ok=True)
            self.origin = time.perf_counter()
            self.duration = duration if duration else math.inf
            self.frames = queue.Queue(maxsize=512)
            self.stop_event = threading.Event()
            self.last_offer = None
            self.offer_tick = None
            self.latest_prediction = None
            self.control_history.clear()
            self.samples = []
            self.dropped = 0
            self.last_path = ''
            self.model.reset()
            self.session = {'id': uuid.uuid4().hex, 'started_at': datetime.now().astimezone().isoformat(),
                'sample_hz': 50, 'duration_s': duration, 'groups': groups,
                'pose': copy.deepcopy(pose), 'model': self.model.metadata,
                'policy': 'passive_only_no_motor_commands', 'actual_filter': {'type':'causal_ema', 'tau_s':0.06},
                'unit': 'original_iq_unit', 'prediction_is_ema': True,
                'gap_policy': 'leave_missing_no_interpolation', 'source_clock': 'h7_ms',
                'prediction_axes': {g: GROUPS[g]['linear'] for g in groups}}
            self.destination = Path(directory) / ('current_monitor_' + datetime.now().strftime('%Y%m%dT%H%M%S') + '_' + self.session['id'][:12] + '.json')
            self.status = '正在监测 · 50 Hz · 等待遥测与 125 帧预热'
            self.active = True
            self.worker = threading.Thread(target=self._run, name='current-inference', daemon=False)
            self.worker.start()

    def follow_grasp(self, pose, plan, directory):
        """Capture the complete JSON trajectory when a model is available."""
        if self.model is None or self.loading:
            return
        if not self.active:
            self.start(pose, plan.total_s+.04 if math.isfinite(plan.total_s) else 0, directory)
        with self.lock:
            if self.stop_event.is_set():
                raise ValueError('监测正在保存，请保存完成后再开始抓握')
            elapsed = time.perf_counter()-self.origin
            self.duration = elapsed+plan.total_s+.04
            self.session.update(duration_s=self.duration if math.isfinite(self.duration) else 0,
                timing_source='json_grasp', grasp_trajectory_id=plan.trajectory_id,
                grasp_recipe_duration_s=plan.recipe['duration_s'])

    def observe(self, frame, mono, unix):
        # Called on the receiver thread. No inference, disk access or Tk here.
        with self.lock:
            if not self.active or self.stop_event.is_set() or frame[4] != 3:
                return
            fun, payload = frame[5], frame[6:-2]
            if fun == 2 and len(payload) in (444,484):
                # One REAL frame per H7 20 ms bin, independent of host USB bursts.
                # Never synthesize samples or fill a missing bin.
                tick = struct.unpack_from('<I', payload, 4)[0]
                bucket = tick // 20
                if self.offer_tick is not None and tick < self.offer_tick:
                    self.last_offer = None
                self.offer_tick = tick
                if bucket == self.last_offer:
                    return
                self.last_offer = bucket
            elif not ((fun == 3 and len(payload) == 8) or (fun == 6 and len(payload) == 8)):
                return
            try:
                self.frames.put_nowait((fun, payload, mono-self.origin))
            except queue.Full:
                self.dropped += 1

    def stop(self):
        with self.lock:
            if self.active:
                self.stop_event.set()
                self.status = '正在停止并保存监测数据…'

    def _run(self):
        board, faults, previous_tick, wrap, epoch = None, set(), None, 0, 0
        try:
            while True:
                if time.perf_counter()-self.origin >= self.duration:
                    self.stop_event.set()
                if self.stop_event.is_set() and self.frames.empty():
                    break
                try:
                    fun, payload, host_s = self.frames.get(timeout=.05)
                except queue.Empty:
                    continue
                if host_s > self.duration:
                    continue
                if fun == 3:
                    _, c, b, v = struct.unpack('<HhhH', payload)
                    board = {'t_s':host_s, 'valid':True, 'data':{
                        'ntc_c_c':c/100 if c != 32767 else None,
                        'ntc_b_c':b/100 if b != 32767 else None,
                        'vin24_v':v/1000 if v != 65535 else None}}
                    continue
                if fun == 6:
                    # H7 protection state slots match the self-motor global IDs.
                    bus, node, ot, oc, slot = payload[:5]
                    if slot < 18:
                        mid = f'S{slot:02d}'
                        if ot or oc: faults.add(mid)
                        else: faults.discard(mid)
                    continue
                seq, mit_mask, tick, mask = struct.unpack_from('<HHII', payload)
                if previous_tick is not None and tick < previous_tick:
                    if previous_tick > 0xf0000000 and tick < 0x10000000:
                        wrap += 1
                    else:
                        epoch += 1
                        wrap = 0
                        self.model.reset()
                previous_tick = tick
                motors = {}
                for slot in range(18):
                    motors[f'S{slot:02d}'] = self.base._self_motor_record(payload[12+slot*24:36+slot*24], bool(mask & (1<<slot)), None)
                for i in range(2):
                    raw = payload[444+i*20:464+i*20]
                    alive = len(raw)==20 and bool(mit_mask & (1<<i)) and self.base.mit_ident_ok(raw,i)
                    rec = self.base._mit_motor_record(raw, alive, None, i)
                    rec['valid'] = alive
                    motors[f'MIT{i}'] = rec
                source_s = (tick + wrap*4294967296)/1000
                result = self.model.step(source_s, host_s, motors, board, epoch, faults, self.session['groups'])
                fingers = {}
                for group, r in result.items():
                    values = []
                    for i, mid in enumerate(GROUPS[group]['linear']):
                        rec = motors[mid]
                        def item(key):
                            value = rec.get(key)
                            return value if rec['valid'] and rec['field_validity'].get(key) and isinstance(value,(float,int)) and math.isfinite(value) else None
                        values.append({'id':mid,'label':LABELS[mid], 'actual_raw':item('iq_meas'),
                            'actual_ema':r.get('measured_ema_iq',[None]*len(GROUPS[group]['linear']))[i],
                            'predicted':r.get('predicted_ema_iq',[None]*len(GROUPS[group]['linear']))[i],
                            'residual':r.get('residual_iq',[None]*len(GROUPS[group]['linear']))[i],
                            'position':item('pos_actual'), 'temperature_c':item('temperature_c')})
                    fingers[group] = {'ready':r['ready'],'reason':r['reason'],'frames':r['frames'],
                        'out_of_training_range':r.get('out_of_training_range',[]), 'motors':values}
                sample = {'t_s':host_s,'source_s':source_s,'epoch':epoch,'seq':seq,'queue_dropped':self.dropped,'fingers':fingers}
                with self.lock:
                    self.latest_prediction = {'host_mono': self.origin+host_s, 'source_s': source_s,
                        'epoch': epoch, 'axes': {m['id']: {'ready': g['ready'], 'iq_c': m['residual'],
                            'actual_raw': m['actual_raw']} for g in fingers.values() for m in g['motors']}}
                    matching = next((c for stamp,c in reversed(self.control_history) if stamp <= self.origin+host_s), None)
                    if matching is not None:
                        sample['control'] = matching
                    self.samples.append(sample)
                    limit = f'{self.duration:g}' if math.isfinite(self.duration) else '持续'
                    self.status = f'监测中 {host_s:.1f} / {limit} s · {len(self.samples)} 帧 · 丢弃 {self.dropped}'
        except Exception as exc:
            with self.lock:
                self.status = '监测已停止：' + str(exc)
                self.session['error'] = str(exc)
        finally:
            with self.lock:
                self.active = False
                self.latest_prediction = None
                self.session['ended_at'] = datetime.now().astimezone().isoformat()
            try:
                path = atomic_json(self.destination, self.document())
                with self.lock:
                    self.last_path = path
                    self.status = f'已保存 {len(self.samples)} 帧 · ' + path + (' · ' + self.session['error'] if 'error' in self.session else '')
            except Exception as exc:
                with self.lock:
                    self.status = '自动保存失败（数据仍在内存，可另存）：' + str(exc)

    def document(self):
        with self.lock:
            return {'schema':'a3_current_monitor_v1','session':copy.deepcopy(self.session),
                'summary':{'sample_count':len(self.samples),'queue_dropped':self.dropped,'active_snapshot':self.active},
                'samples':list(self.samples)}

    def control_snapshot(self):
        with self.lock:
            if not self.active or self.latest_prediction is None:
                return None
            return {**copy.deepcopy(self.latest_prediction),
                    'age_s': max(0,time.perf_counter()-self.latest_prediction['host_mono'])}

    def publish_control(self, context, values, events):
        with self.lock:
            if not self.active:
                return
            stamp = time.perf_counter()
            self.control_history.append((stamp, {**copy.deepcopy(context), 'commanded_positions': dict(values)}))
            for event in events:
                self.session.setdefault('force_events', []).append({'t_s': stamp-self.origin, **event})

    def save_as(self, path):
        snapshot = self.document()
        def work():
            try:
                saved = atomic_json(path, snapshot)
                with self.lock:
                    self.last_path = saved
                    if not self.active: self.status = '已另存：' + saved
            except Exception as exc:
                with self.lock: self.status = '另存失败：' + str(exc)
        thread = threading.Thread(target=work, name='current-save', daemon=False)
        self.save_threads = [t for t in self.save_threads if t.is_alive()] + [thread]
        thread.start()

    def live_data(self, since, run):
        with self.lock:
            if run != self.session.get('id'): since = 0
            since = max(0,min(since,len(self.samples)))
            return {'session':self.session,'active':self.active,'status':self.status,'start':since,
                'next':min(since+500,len(self.samples)), 'total':len(self.samples),
                'samples':self.samples[since:since+500]}

    def open_viewer(self, html):
        if self.server is None:
            owner = self
            html_bytes = Path(html).read_bytes()
            class Handler(BaseHTTPRequestHandler):
                def do_GET(self):
                    url = urlparse(self.path)
                    if url.path in ('/','/A3_Data_Viewer.html'):
                        data, mime = html_bytes, 'text/html; charset=utf-8'
                    elif url.path == '/api/current':
                        args = parse_qs(url.query)
                        try: since = int(args.get('since',['0'])[0])
                        except ValueError: since = 0
                        data = json.dumps(owner.live_data(since,args.get('run',[''])[0]),ensure_ascii=False,allow_nan=False).encode('utf-8')
                        mime = 'application/json; charset=utf-8'
                    else:
                        self.send_error(404)
                        return
                    self.send_response(200)
                    self.send_header('Content-Type',mime)
                    self.send_header('Content-Length',str(len(data)))
                    self.send_header('Cache-Control','no-store')
                    self.send_header('X-Content-Type-Options','nosniff')
                    self.end_headers()
                    self.wfile.write(data)
                def log_message(self,*args): pass
            self.server = ThreadingHTTPServer(('127.0.0.1',0),Handler)
            self.server.daemon_threads = True
            threading.Thread(target=self.server.serve_forever,name='current-viewer',daemon=True).start()
        webbrowser.open(f'http://127.0.0.1:{self.server.server_port}/?view=current&live=1')

    def busy(self):
        return bool((self.worker and self.worker.is_alive()) or any(t.is_alive() for t in self.save_threads))


# Keep the service import stable; the new page is isolated from legacy tabs.
from a3_grasp_ui import ForceGraspMixin as CurrentMonitorMixin
