"""Reciprocation feedforward: verified GLAB v2 transport and isolated gravity math.

Only the existing motion sender owns the link. The spawned numerical process
has no device handles and never sends commands. All public currents are amperes.
"""
from __future__ import annotations

import hashlib
from functools import lru_cache
import json
import math
import multiprocessing
from pathlib import Path
import struct
import time

MODEL_IDS = ('S13', 'S15', 'S12', 'S11', 'S10', 'S14', 'S09', 'S08',
             'S05', 'S07', 'S04', 'S03', 'S02', 'S06', 'S01', 'S00',
             'MIT0', 'MIT1', 'S17', 'S16')
WIRE_IDS = tuple(f'S{i:02d}' for i in range(18)) + ('MIT0', 'MIT1')
ROTARY_IDS = ('S15', 'S14', 'S07', 'S06', 'MIT0', 'MIT1')
FINGER_LINEAR_IDS = tuple(mid for mid in MODEL_IDS[:16] if mid not in ROTARY_IDS)
REFERENCE_IDS = MODEL_IDS[:16]
ROOT = Path(__file__).resolve().parent
FRESH_S = .10


@lru_cache(maxsize=1)
def reference_angle_limits():
    model = json.loads((ROOT / 'gravity_model.json').read_text(encoding='utf-8'))
    return {mid: (math.degrees(model['lower'][MODEL_IDS.index(mid)]),
                  math.degrees(model['upper'][MODEL_IDS.index(mid)])) for mid in REFERENCE_IDS}


@lru_cache(maxsize=1)
def optional_position_limits():
    """Exported model stroke spans in telemetry units; no numerical work in RX."""
    model = json.loads((ROOT / 'gravity_model.json').read_text(encoding='utf-8'))
    config = json.loads((ROOT / 'gravity_config.json').read_text(encoding='utf-8'))
    limits = {}
    for mid in REFERENCE_IDS:
        i = MODEL_IDS.index(mid)
        motor = model['motors'][i]
        lo, hi = motor['strokeRange']
        if motor['type'] == 'linear':
            limits[mid] = tuple(sorted((0., (hi-lo)*1000./config['motors'][i]['feedback_scale'])))
        else:
            limits[mid] = (math.degrees(lo), math.degrees(hi))
    return limits


def optional_position_for_history(mid, value, settings=None):
    if mid not in REFERENCE_IDS or value is None or not math.isfinite(value):
        return None
    lo, hi = optional_position_limits()[mid]
    settings = settings or {}
    tolerance = settings.get('tolerance_deg', .5) if mid in ROTARY_IDS else settings.get('tolerance_mm', .1)
    if lo-tolerance-1e-8 <= value <= hi+tolerance+1e-8:
        return min(hi, max(lo, value))
    return None


def options(raw=None):
    raw = {} if raw is None else raw
    if not isinstance(raw, dict):
        raise ValueError('前馈设置必须是对象')
    result = {}
    for key in ('gravity_enabled', 'cogging_enabled'):
        value = raw.get(key, False)
        if type(value) is not bool:
            raise ValueError('前馈开关必须为布尔值')
        result[key] = value
    def number(value, lo, hi, label):
        if isinstance(value, bool):
            raise ValueError(label + '必须为有限数值')
        try:
            value = float(value)
        except (ValueError, TypeError, OverflowError):
            raise ValueError(label + '必须为有限数值') from None
        if not math.isfinite(value) or not lo <= value <= hi:
            raise ValueError(f'{label}须在 {lo:g}～{hi:g} 之间')
        return value
    pose = raw.get('pose_deg', [0., 90., 0.])
    if not isinstance(pose, (list, tuple)) or len(pose) != 3:
        raise ValueError('手腕姿态需要 yaw、pitch、roll 三个角度')
    result['pose_deg'] = [number(x, -3600, 3600, '手腕角度') for x in pose]
    convention = raw.get('pose_convention', 'A2')
    if convention not in ('A2', 'ZYX'):
        raise ValueError('手腕姿态约定须为 A2 或 ZYX')
    result['pose_convention'] = convention
    reference = raw.get('missing_pose_deg', {})
    if not isinstance(reference, dict) or any(mid not in REFERENCE_IDS for mid in reference):
        raise ValueError('缺失姿态参考仅支持四指的 MCP、侧摆、PIP、DIP 角度')
    result['missing_pose_deg'] = {mid: number(reference.get(mid, 0.), lo, hi, mid + ' 参考角度')
                                for mid, (lo, hi) in reference_angle_limits().items()}
    for key, default, lo, hi, label in (
            ('gain', 1., 0., 1., '重力补偿比例'),
            ('limit_a', .5, .001, 1., '前馈总电流限幅 A'),
            ('slew_a_s', 1., .01, 5., '电流变化率 A/s'),
            ('ramp_s', .5, .2, 10., '启动渐入时间 s'),
            ('model_hz', 50., 20., 100., '模型计算频率 Hz'),
            ('tolerance_mm', .1, 0., .5, '模型端点容差 mm'),
            ('tolerance_deg', .5, 0., 2., '模型旋转端点容差 °')):
        result[key] = number(raw.get(key, default), lo, hi, label)
    rotary = raw.get('rotary_k', {})
    if not isinstance(rotary, dict) or set(rotary) - set(ROTARY_IDS):
        raise ValueError('旋转轴力矩系数的槽位无效')
    result['rotary_k'] = {}
    for mid, value in rotary.items():
        if value in (None, ''):
            continue
        value = number(value, -1000., 1000., mid + ' 带符号 N·m/A')
        if abs(value) < 1e-6:
            raise ValueError(mid + ' 力矩系数不能为零')
        result['rotary_k'][mid] = value
    return result


def validate_selection(settings, selected):
    if settings['cogging_enabled']:
        raise ValueError('齿槽力补偿算法尚未提供；请取消该选项后开始。重力补偿可独立使用。')
    if settings['gravity_enabled']:
        missing = [mid for mid in selected if mid in ROTARY_IDS and mid not in settings['rotary_k']]
        if missing:
            raise ValueError('所选旋转轴缺少带符号输出轴力矩系数 N·m/A：' + '、'.join(missing) + '；请在前馈设置中填写或取消这些轴。')


def pose_feedback(selected):
    groups = {MODEL_IDS.index(mid) // 4 for mid in selected}
    return tuple(mid for i, mid in enumerate(MODEL_IDS) if i // 4 in groups)


def required_feedback(selected):
    selected = tuple(selected)
    if selected and set(selected) <= set(FINGER_LINEAR_IDS):
        return tuple(mid for mid in FINGER_LINEAR_IDS if mid in selected)
    return pose_feedback(selected)


def validate_live_selection(settings, selected):
    validate_selection(settings, selected)
    if settings['gravity_enabled']:
        from a3_gravity_link import motor_address
        for mid in selected:
            motor_address(mid)


def decode_capability(payload):
    if len(payload) != 16:
        raise ValueError('GLAB 前馈能力应答长度错误')
    tag, version, nself, nmit, flags, timeout, hz, limit = struct.unpack('<4s4BHHf', payload)
    if tag != b'GLAB' or version != 2 or (nself, nmit) != (18, 2) or flags & 11 != 11:
        raise ValueError('设备未提供兼容的 GLAB v2 前馈、电机确认及看门狗接口；请更新 H723 固件')
    if not 20 <= timeout <= 1000 or not 10 <= hz <= 1000 or not math.isfinite(limit) or not 0 < limit <= 10:
        raise ValueError('GLAB 前馈能力参数无效')
    return dict(version=version, flags=flags, watchdog_ms=timeout, max_hz=hz, max_ff_a=min(1., limit))


def validate_rate(capability, rate):
    if rate > capability['max_hz']:
        raise ValueError(f"固件前馈上限 {capability['max_hz']} Hz，当前 {rate:g} Hz。请选择自定义频率≤此上限；轨迹文件须采用支持的频率。本次未下发运动。")
    if 1. / rate >= .7 * capability['watchdog_ms'] / 1000.:
        raise ValueError('发送间隔过长，会触发前馈看门狗；请提高发送频率')


def extended_frame(base, legacy_frame, currents):
    """Keep legacy position/velocity bytes exactly; never negate current again."""
    if len(legacy_frame) != 108 or legacy_frame[5] != 0x20:
        raise ValueError('前馈需要原 100 B 位置载荷')
    if set(currents) != set(WIRE_IDS) or any(not math.isfinite(v) or abs(v) > 1.0000001 for v in currents.values()):
        raise ValueError('前馈电流无效或超过 GLAB ±1 A 硬限制')
    if any(currents[mid] != 0. for mid in ROTARY_IDS):
        raise ValueError('旋转轴固件尚未核验，不能写入重力前馈电流')
    payload = bytearray(legacy_frame[6:-2])
    struct.pack_into('<2f', payload, 89, currents['MIT0'], currents['MIT1'])
    payload.extend(struct.pack('<18f', *(currents[mid] for mid in WIRE_IDS[:18])))
    return base.pack_aa55(0x2A, bytes(payload))


class GravityCalculator:
    """Same native model, signs, wrist convention and K as the offline analyzer."""
    def __init__(self, settings, selected):
        import numpy as np
        from a3_gravity_model import Model
        self.np = np
        self.settings = options(settings)
        validate_selection(self.settings, selected)
        self.selected = tuple(selected)
        self.required = required_feedback(selected)
        self.dependencies = pose_feedback(selected)
        self.optional = tuple(mid for mid in self.dependencies if mid not in self.required)
        self.model = Model(ROOT / 'gravity_model.json')
        self.config = json.loads((ROOT / 'gravity_config.json').read_text(encoding='utf-8'))
        if self.model.data['model_id'] != self.config['model_id']:
            raise ValueError('重力模型与推力系数版本不匹配')
        reference_q = np.zeros(20)
        for mid in self.optional:
            reference_q[MODEL_IDS.index(mid)] = math.radians(self.settings['missing_pose_deg'][mid])
        self.reference_x = self.model.from_angles(reference_q)
        self._last_optional_x = {}
        self._last_optional_at = {}
        self.constants = {}
        for mid in selected:
            i = MODEL_IDS.index(mid)
            p = self.config['motors'][i]
            if p['name'] != self.model.names[i]:
                raise ValueError('重力模型电机顺序不匹配')
            value = self.settings['rotary_k'].get(mid) if mid in ROTARY_IDS else p['force_constant']
            if value is None or not math.isfinite(value) or abs(value) < 1e-6:
                raise ValueError(mid + ' 没有有效的带符号推力/力矩系数')
            self.constants[mid] = value
        self.identity = dict(model_id=self.config['model_id'],
            model_sha256=hashlib.sha256((ROOT/'gravity_model.json').read_bytes()).hexdigest(),
            calibration_sha256=hashlib.sha256((ROOT/'gravity_config.json').read_bytes()).hexdigest(),
            force_constants=self.constants, required_feedback=list(self.required),
            optional_feedback=list(self.optional),
            missing_pose_deg={mid: self.settings['missing_pose_deg'][mid] for mid in self.optional},
            feedback_policy='selected_linear_with_pose_fallback' if self.optional else 'full_finger_feedback',
            position_source='actual_feedback_with_optional_fallback' if self.optional else 'actual_feedback',
            current_formula='Ig = dU/dx / signed_K',
            mass_kg=sum(p['mass'] for p in self.model.parts),
            pose_deg=self.settings['pose_deg'], pose_convention=self.settings['pose_convention'])

    def _input_coordinate(self, mid, value):
        m, cfg = self.model, self.settings
        i = MODEL_IDS.index(mid)
        if value is None or not math.isfinite(value):
            raise ValueError(mid + ' 实测位置缺失')
        if m.linear[i]:
            value = value * self.config['motors'][i]['feedback_scale'] / 1000.
            tolerance = cfg['tolerance_mm'] / 1000.
        else:
            # MIT output angles have already been divided by the gear ratio.
            value = math.radians(value * (-1. if i == 17 else 1.))
            tolerance = math.radians(cfg['tolerance_deg'])
        lo, hi = m.xlower[i], m.xupper[i]
        if value < lo - tolerance or value > hi + tolerance:
            raise ValueError(f'{mid} 实测位置超出重力模型范围，不能继续前馈')
        return min(hi, max(lo, value)), value < lo or value > hi

    def calculate(self, snapshot):
        np, m, cfg = self.np, self.model, self.settings
        x = self.reference_x.copy()
        endpoints = []
        sources = {}
        for mid in self.dependencies:
            i = MODEL_IDS.index(mid)
            value = snapshot['positions'].get(mid)
            try:
                x[i], clamped = self._input_coordinate(mid, value)
                if clamped:
                    endpoints.append(mid)
                sources[mid] = snapshot.get('position_sources', {}).get(mid, 'actual_feedback')
                if mid in self.optional:
                    self._last_optional_x[mid] = x[i]
                    self._last_optional_at[mid] = snapshot.get('position_at', {}).get(mid, snapshot['feedback_at'])
            except (ValueError, TypeError, OverflowError):
                if mid in self.required:
                    raise
                held_at = snapshot.get('held_at', {}).get(mid, snapshot['feedback_at'])
                if (mid in snapshot.get('held_positions', {}) and
                        held_at >= self._last_optional_at.get(mid, -math.inf)):
                    try:
                        held, _ = self._input_coordinate(mid, snapshot['held_positions'][mid])
                        self._last_optional_x[mid] = held
                        self._last_optional_at[mid] = held_at
                    except (ValueError, TypeError, OverflowError):
                        pass
                # Never substitute a missing selected axis. Only unselected poses
                # may use the last valid model coordinate or configured reference.
                if mid in self._last_optional_x:
                    x[i] = self._last_optional_x[mid]
                    sources[mid] = 'held_feedback'
                else:
                    sources[mid] = 'reference_angle'
        q = m.from_inputs(x)
        result = m.evaluate(q, cfg['pose_deg'], cfg['pose_convention'])
        currents = {mid: float(result['effort'][MODEL_IDS.index(mid)] / k) for mid, k in self.constants.items()}
        if not all(math.isfinite(v) for v in currents.values()):
            raise ValueError('重力模型产生非有限电流')
        return dict(gravity_a=currents, feedback_at=snapshot['feedback_at'],
                    raw_positions=dict(snapshot['positions']), endpoint_clamped=endpoints,
                    pose_sources=sources,
                    model_angles_deg={mid: math.degrees(q[MODEL_IDS.index(mid)]) for mid in self.dependencies})


def _calculate_process(pipe, settings, selected):
    try:
        from threadpoolctl import threadpool_limits
        calculator = GravityCalculator(settings, selected)
        with threadpool_limits(limits=1):
            pipe.send(dict(ready=True, identity=calculator.identity))
            while True:
                snapshot = pipe.recv()
                if snapshot is None:
                    break
                begin = time.perf_counter()
                try:
                    result = calculator.calculate(snapshot)
                    result.update(calculated_at=time.perf_counter(), calculation_ms=(time.perf_counter()-begin)*1000.)
                    pipe.send(result)
                except Exception as exc:
                    pipe.send(dict(error=str(exc)))
    except (EOFError, BrokenPipeError):
        pass
    except Exception as exc:
        try:
            pipe.send(dict(error=str(exc)))
        except (EOFError, BrokenPipeError, OSError):
            pass
    finally:
        pipe.close()


class FeedforwardSession:
    def __init__(self, settings, selected, capability):
        self.settings = options(settings)
        validate_selection(self.settings, selected)
        self.selected = tuple(selected)
        self.required = required_feedback(selected)
        self.optional = tuple(mid for mid in pose_feedback(selected) if mid not in self.required)
        self.capability = capability
        self.process = self.pipe = None
        self.result = self.identity = None
        self.pending = False
        self.next_calculation = 0.
        self.previous = dict.fromkeys(WIRE_IDS, 0.)
        self.last_sent_at = self.start_at = None

    def _wait_result(self, stop, timeout=10.):
        end = time.perf_counter() + timeout
        while not stop.is_set():
            if self.pipe.poll(.01):
                result = self.pipe.recv()
                if result.get('error'):
                    raise RuntimeError(result['error'])
                return result
            if not self.process.is_alive():
                raise RuntimeError('重力计算进程已退出')
            if time.perf_counter() >= end:
                raise TimeoutError('重力模型初始化或计算超时')
        raise InterruptedError('前馈准备已停止')

    def start(self, stop):
        ctx = multiprocessing.get_context('spawn')
        self.pipe, child = ctx.Pipe()
        self.process = ctx.Process(target=_calculate_process, args=(child, self.settings, self.selected), daemon=True)
        self.process.start()
        child.close()
        self.identity = self._wait_result(stop)['identity']

    def prime(self, snapshot, stop):
        self.pipe.send(snapshot)
        self.result = self._wait_result(stop)
        self.next_calculation = time.perf_counter() + 1. / self.settings['model_hz']

    def output(self, snapshot, stamp):
        """One calculation in flight; never queue/replay outdated positions."""
        if not self.process.is_alive():
            raise RuntimeError('重力计算进程已退出')
        if self.pending and self.pipe.poll():
            result = self.pipe.recv()
            self.pending = False
            if result.get('error'):
                raise RuntimeError(result['error'])
            self.result = result
        if not self.pending and stamp >= self.next_calculation:
            self.pipe.send(snapshot)
            self.pending = True
            self.next_calculation = stamp + 1. / self.settings['model_hz']
        # The child can complete after the caller sampled `stamp`, while poll/
        # recv runs. Check age against time AFTER IPC, also catching time spent
        # descheduled or blocked sending the next snapshot.
        return self.limited_output(self.result, time.perf_counter())

    def limited_output(self, result, stamp):
        if result is None:
            raise TimeoutError('尚无可用的重力计算结果，已停止前馈发送')
        feedback_age = stamp - result['feedback_at']
        calculation_age = stamp - result['calculated_at']
        ages = (f"姿态数据年龄 {feedback_age*1000.:.1f} ms，"
                f"计算结果年龄 {calculation_age*1000.:.1f} ms，"
                f"单次计算耗时 {result['calculation_ms']:.1f} ms，"
                f"等待新结果：{'是' if self.pending else '否'}")
        if any(not math.isfinite(age) or age < 0 for age in (feedback_age, calculation_age)):
            raise TimeoutError('重力计算时间戳异常：'+ages+'；已停止前馈发送')
        if feedback_age > FRESH_S or calculation_age > FRESH_S:
            raise TimeoutError('重力前馈超过 100 ms 新鲜度限制：'+ages+'；已停止前馈发送')
        if self.last_sent_at is not None and stamp - self.last_sent_at >= .7*self.capability['watchdog_ms']/1000.:
            raise TimeoutError('前馈发送间隔超过看门狗裕量，已停止；不会自动恢复')
        if self.start_at is None:
            self.start_at = stamp
        dt = 0. if self.last_sent_at is None else max(0., stamp-self.last_sent_at)
        alpha = min(1., (stamp-self.start_at)/self.settings['ramp_s'])
        limit = min(self.settings['limit_a'], self.capability['max_ff_a'])
        step = self.settings['slew_a_s']*dt
        sent, requested, clipped = dict.fromkeys(WIRE_IDS, 0.), {}, []
        for mid in self.selected:
            ig = result['gravity_a'][mid]
            if not math.isfinite(ig):
                raise ValueError('重力电流无效')
            wanted = ig*self.settings['gain']*alpha
            requested[mid] = wanted
            limited = min(limit, max(-limit, wanted))
            if limited != wanted:
                clipped.append(mid)
            sent[mid] = self.previous[mid] + min(step, max(-step, limited-self.previous[mid]))
        self.previous, self.last_sent_at = sent, stamp
        detail = dict(gravity_enabled=True, cogging_enabled=False, gravity_a=result['gravity_a'],
            cogging_a=dict.fromkeys(self.selected, 0.), requested_a=requested, sent_a=sent,
            ramp_fraction=alpha, limit_a=limit, clipped=clipped,
            feedback_age_ms=feedback_age*1000., calculation_age_ms=calculation_age*1000.,
            calculation_ms=result['calculation_ms'], calculation_pending=self.pending,
            endpoint_clamped=result['endpoint_clamped'], model_angles_deg=result['model_angles_deg'],
            pose_sources=result.get('pose_sources', {}))
        return sent, detail

    def close(self):
        if self.pipe is not None:
            try:
                self.pipe.send(None)
            except (OSError, BrokenPipeError):
                pass
        stop_error = None
        try:
            if self.process is not None and self.process.pid is not None:
                # Numerical workers may need time to unload native libraries on Windows.
                # Hardware has already been cleared by the caller before this wait.
                self.process.join(2.)
                if self.process.is_alive():
                    try:
                        self.process.terminate()
                    except OSError as exc:
                        stop_error = exc
        finally:
            if self.pipe is not None:
                self.pipe.close()  # Also releases a child blocked sending its last result.
                self.pipe = None
        if self.process is not None:
            if self.process.pid is not None:
                self.process.join(1.)
                if self.process.is_alive():
                    raise RuntimeError('重力计算进程退出未确认') from stop_error
            self.process.close()
            self.process = None


def offline_self_test(destination):
    """Frozen-build smoke test; no UI, serial, TCP, device discovery or writes."""
    import threading
    report = {'offline_only': True, 'device_io': False}
    cap = decode_capability(struct.pack('<4s4BHHf', b'GLAB', 2, 18, 2, 11, 150, 500, 1.))
    session = FeedforwardSession(options({'gravity_enabled': True}), ['S05'], cap)
    stop = threading.Event()
    def sample():
        return {'positions': {'S05': -5.}, 'feedback_at': time.perf_counter()}
    try:
        session.start(stop)
        session.prime(sample(), stop)
        max_feedback_ms = max_result_ms = max_calculation_ms = 0.
        # Exercise repeated asynchronous completions, not just the first result.
        for _ in range(1200):
            currents, detail = session.output(sample(), time.perf_counter())
            max_feedback_ms = max(max_feedback_ms, detail['feedback_age_ms'])
            max_result_ms = max(max_result_ms, detail['calculation_age_ms'])
            max_calculation_ms = max(max_calculation_ms, detail['calculation_ms'])
            time.sleep(.002)
        assert session.required == ('S05',)
        assert detail['pose_sources']['S07'] == 'reference_angle'
        report.update(ok=True, model=session.identity, current_a=currents['S05'], detail=detail,
                      samples=1200, max_feedback_age_ms=max_feedback_ms,
                      max_calculation_age_ms=max_result_ms, max_calculation_ms=max_calculation_ms)
    except Exception as exc:
        report.update(ok=False, error=str(exc))
    finally:
        session.close()
    Path(destination).write_text(json.dumps(report, ensure_ascii=False, indent=2), encoding='utf-8')
    return 0 if report.get('ok') else 1
