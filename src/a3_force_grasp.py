"""Per-axis current-residual admittance outside the unchanged position protocol.

No device I/O or GUI here. All controller clocks use monotonic seconds. A
latched first contact starts ONE hand-wide deadline, independent of settling.
"""
from __future__ import annotations

import copy
import math
import uuid
from a3_motion import IDS, ROTARY, LABELS, MotionPlan, default_recipe, finite, validate_recipe

LINEAR_IDS = tuple(mid for mid in IDS if mid not in ROTARY)


def default_settings():
    return {
        'schema': 'a3_force_grasp_v1', 'recipe': default_recipe(),
        'hold_s': 5.0, 'confirm_s': 0.0, 'fresh_s': .15, 'warmup_timeout_s': 12.0,
        'fast_kp': .02, 'fast_kd': .001, 'fast_speed': 5.0,
        'fine_kp': .005, 'fine_kd': .0005, 'fine_speed': 1.0,
        'acceleration': 20.0, 'derivative_tau_s': .1, 'target_ramp_s': .3,
        'open_window_pct': 10.0, 'close_window_pct': 15.0,
        'axes': {mid: {'enabled': False, 'threshold': 100.0, 'target': 120.0,
                       'tolerance': 10.0, 'raw_limit': 0.0} for mid in LINEAR_IDS}}


def validate_settings(raw, require_control=False):
    result = default_settings()
    if raw.get('schema') != result['schema']:
        raise ValueError('力控参数版本不匹配')
    result['recipe'] = validate_recipe(raw['recipe'])
    for key in result.keys() - {'schema', 'recipe', 'axes'}:
        result[key] = finite(raw.get(key, result[key]), key)
        if result[key] < 0:
            raise ValueError(key + ' 不得为负数')
    if not .02 <= result['fresh_s'] <= .5:
        raise ValueError('预测有效期须为 0.02～0.5 s')
    if result['warmup_timeout_s'] <= 0 or result['acceleration'] <= 0:
        raise ValueError('预热超时和百分比加速度须大于 0')
    for mid in LINEAR_IDS:
        row = {**result['axes'][mid], **raw.get('axes', {}).get(mid, {})}
        if not isinstance(row['enabled'], bool):
            raise ValueError(mid + ' 检测开关无效')
        for key in ('threshold', 'target', 'tolerance', 'raw_limit'):
            row[key] = finite(row[key], f'{mid} {key}')
        if row['tolerance'] <= 0 or row['raw_limit'] < 0:
            raise ValueError(mid + ' 容差须大于 0，原始电流上限不得为负')
        if row['enabled'] and result['recipe']['motors'][mid]['selected']:
            if row['threshold'] == 0 or row['threshold'] * row['target'] <= 0:
                raise ValueError(LABELS[mid] + ' 碰撞阈值非零，维稳目标须与阈值同号')
            if result['recipe']['motors'][mid]['end'] == result['recipe']['motors'][mid]['start']:
                raise ValueError(LABELS[mid] + ' 起点与终点相同，无法调节进程百分比')
        result['axes'][mid] = row
    if require_control and not any(result['recipe']['motors'][m]['selected'] and result['axes'][m]['enabled'] for m in LINEAR_IDS):
        raise ValueError('请至少选择一个直线电机，并开启它的碰撞检测')
    return result


class ForceGraspPlan:
    controller = 'current_pose'  # Share the existing exclusive position sender.
    source = 'force_grasp'
    action = 'force_grasp'
    force_control = True

    def __init__(self, settings, current, snapshot):
        self.settings = validate_settings(settings, require_control=True)
        self.recipe = self.settings['recipe']
        self.nominal = MotionPlan(self.recipe, current)
        self.current = dict(self.nominal.current)
        self.selected = self.nominal.selected
        self.target = dict(self.nominal.start)
        self.approach_s = self.nominal.approach_s
        self.cycle_s = self.nominal.cycle_s
        self.run_s = self.nominal.run_s
        self.total_s = math.inf
        self.trajectory_id = 'force_' + uuid.uuid4().hex
        self.snapshot = snapshot
        self.detected = [m for m in LINEAR_IDS if m in self.selected and self.settings['axes'][m]['enabled']]
        self.axes = {m: {'contact': False, 'candidate': None, 'pct': 0.0, 'velocity': 0.0,
                         'derivative': 0.0, 'last_iq': None, 'last_source': None,
                         'iq_c': None, 'stable': False, 'mode': 'waiting'} for m in self.detected}
        self.ready_at = None
        self.contact_at = None
        self.release_at = None
        self.release_reason = None
        self.last_t = 0.0
        self.last_values = dict(self.current)
        self.events = []
        self.post_contact = {}
        self.release_requested = False
        self.complete = False
        self.last_sample_key = None
        self.last_epoch = None

    def _pct(self, mid, value):
        row = self.recipe['motors'][mid]
        return 100 * (value - row['start']) / (row['end'] - row['start']) if row['end'] != row['start'] else 0.0

    def _event(self, kind, t, **data):
        self.events.append({'kind': kind, 'elapsed_s': t, **data})

    def request_release(self, reason='user_release'):
        # Set from the GUI; mutation of trajectory state stays in the sender.
        self.release_requested = reason

    def _begin_release(self, t, reason):
        if self.release_at is not None:
            return
        self.release_at, self.release_reason = t, reason
        self.release_origin = dict(self.last_values)
        self.release_s = MotionPlan._half_time(self.nominal, self.release_origin, self.nominal.start)
        self._event('release_started', t, reason=reason, duration_s=self.release_s)

    def _context(self, t, phase):
        return {'controller': self.controller, 'force_control': True, 'pose_action': self.action,
                'trajectory_id': self.trajectory_id, 'trajectory_segment_id': phase,
                'phase': phase, 'elapsed_s': t, 'cycle': 0, 'group_motion': {},
                'controlled_motor_ids': self.selected, 'contact_elapsed_s': None if self.contact_at is None else t-self.contact_at,
                'remaining_s': None if self.contact_at is None else max(0, self.settings['hold_s']-(t-self.contact_at)),
                'release_reason': self.release_reason, 'axes': copy.deepcopy(self.axes),
                'targets': {m: self.nominal.start[m] for m in self.selected},
                'position_frame': 'host_ui_output_for_mit', 'stop_policy': 'smooth_release_then_hold_start'}

    def evaluate(self, elapsed):
        t = max(self.last_t, finite(elapsed, '控制时间'))
        dt = min(.05, max(0, t-self.last_t))
        self.last_t = t
        # The deadline precedes ALL prediction/telemetry/stability decisions.
        if self.release_requested:
            self._begin_release(t, self.release_requested)
        if self.contact_at is not None and t-self.contact_at >= self.settings['hold_s'] - 1e-9:
            self._begin_release(t, 'collision_deadline')
        if self.release_at is None:
            sample = self.snapshot() or {}
            axes = sample.get('axes', {})
            fresh = sample.get('age_s', math.inf) <= self.settings['fresh_s']
            healthy = fresh and all(axes.get(m, {}).get('ready') and all(
                isinstance(axes[m].get(k), (float, int)) and math.isfinite(axes[m][k])
                for k in ('iq_c', 'actual_raw')) for m in self.detected)
            if self.ready_at is None:
                if healthy:
                    self.ready_at = t
                    self.last_epoch = sample.get('epoch')
                    self._event('prediction_ready', t)
                elif t >= self.settings['warmup_timeout_s']:
                    # No closing command has been sent; remain at the connecting point.
                    raise RuntimeError('基准预测未完成预热或数据无效，未开始闭合')
            elif not healthy or sample.get('epoch') != self.last_epoch:
                self._begin_release(t, 'prediction_invalid_or_stale')
            if self.ready_at is not None and self.release_at is None:
                motion_t = t-self.ready_at
                values, context = self.nominal.evaluate(motion_t)
                if self.contact_at is not None:
                    # Stop nominal cycling after contact. Uncontacted linears finish
                    # the current closing half-cosine; rotations hold their last target.
                    values = dict(self.post_contact_rotations)
                    for mid, state in self.post_contact.items():
                        u = min(1.0, state['u'] + (t-self.contact_at)/state['cycle_s'])
                        p = (1-math.cos(2*math.pi*min(.5,u)))*50
                        row = self.recipe['motors'][mid]
                        values[mid] = row['start']+(row['end']-row['start'])*p/100
                key = (sample.get('epoch'), sample.get('source_s'))
                new_sample = key != self.last_sample_key
                if new_sample:
                    self.last_sample_key = key
                for mid, state in self.axes.items():
                    cfg = self.settings['axes'][mid]
                    observed = axes[mid]
                    iq = float(observed['iq_c'])
                    state['iq_c'] = iq
                    if cfg['raw_limit'] and abs(observed['actual_raw']) >= cfg['raw_limit']:
                        self._begin_release(t, 'raw_current_limit:'+mid)
                        break
                    if not state['contact']:
                        group = context.get('group_motion', {}).get('linear', {})
                        closing = self.contact_at is not None or group.get('phase') == 'outbound'
                        sign = 1 if cfg['threshold'] > 0 else -1
                        crossed = closing and sign*iq >= abs(cfg['threshold'])
                        if new_sample:
                            if crossed:
                                if state['candidate'] is None:
                                    state['candidate'] = t
                                if t-state['candidate'] >= self.settings['confirm_s']-1e-9:
                                    p = self._pct(mid, self.last_values[mid])
                                    state.update(contact=True, pct=p, contact_pct=p, contact_iq=iq, contact_at=t,
                                                 lo=max(0,p-self.settings['open_window_pct']), hi=min(100,p+self.settings['close_window_pct']),
                                                 velocity=0.0, mode='fast')
                                    self._event('motor_contact', t, motor=mid, iq_c=iq, pct=p)
                                    if self.contact_at is None:
                                        self.contact_at = t
                                        self.post_contact_rotations = dict(self.last_values)
                                        values = dict(self.last_values)
                                        for m in self.selected:
                                            if m not in ROTARY:
                                                period = self.nominal.groups['linear']['cycle_s'] or 1.0
                                                pct = min(100,max(0,self._pct(m,self.last_values[m])))
                                                u = math.acos(max(-1,min(1,1-pct/50)))/(2*math.pi)
                                                self.post_contact[m] = {'u':u,'cycle_s':period}
                                    # Anchor to the last successful command, not lagged feedback.
                                    values[mid] = self.last_values[mid]
                                    state['last_source'] = sample.get('source_s')
                                    state['last_iq'] = sign*iq
                            else:
                                state['candidate'] = None
                        if not state['contact']:
                            state.update(pct=self._pct(mid,values[mid]),mode='closing' if closing else 'open_loop')
                            continue
                        # First collision tick: no position change.
                        if state['contact_at'] == t:
                            continue
                    sign = 1 if cfg['threshold'] > 0 else -1
                    target_u = min(1.0, (t-state['contact_at'])/self.settings['target_ramp_s']) if self.settings['target_ramp_s'] else 1.0
                    target = state['contact_iq']+(cfg['target']-state['contact_iq'])*target_u
                    error = sign*(target-iq)
                    state['effective_target'] = target
                    if new_sample:
                        source_dt = sample['source_s']-state['last_source'] if state['last_source'] is not None else 0
                        if 0 < source_dt <= self.settings['fresh_s']:
                            derivative = (sign*iq-state['last_iq'])/source_dt
                            alpha = source_dt/(self.settings['derivative_tau_s']+source_dt)
                            state['derivative'] += alpha*(derivative-state['derivative'])
                        state['last_source'],state['last_iq'] = sample['source_s'],sign*iq
                    state['stable'] = abs(sign*(cfg['target']-iq)) <= cfg['tolerance']
                    fine = abs(error) <= 3*cfg['tolerance']
                    mode = 'fine' if fine else 'fast'
                    kp,kd,vmax = (self.settings[mode+'_'+k] for k in ('kp','kd','speed'))
                    pterm = 0 if abs(error) <= cfg['tolerance'] else kp*error
                    # Oriented current grows with closing progress. Derivative is
                    # damping, never an unnormalised positive-feedback term.
                    desired = max(-vmax,min(vmax,pterm-kd*state['derivative']))
                    change = self.settings['acceleration']*dt
                    state['velocity'] += max(-change,min(change,desired-state['velocity']))
                    p = max(state['lo'],min(state['hi'],state['pct']+state['velocity']*dt))
                    if (p == state['lo'] and state['velocity'] < 0) or (p == state['hi'] and state['velocity'] > 0):
                        state['velocity'] = 0.0
                    state.update(pct=p,mode='stable' if state['stable'] else mode)
                    row = self.recipe['motors'][mid]
                    values[mid] = row['start']+(row['end']-row['start'])*p/100
                if self.contact_at is not None and self.settings['hold_s'] == 0:
                    self._begin_release(t, 'collision_deadline')
                if self.contact_at is None and context['phase'] == 'complete':
                    self._begin_release(t, 'no_contact_motion_complete')
                if self.release_at is None:
                    self.last_values = dict(values)
                    phase = 'regulating' if self.contact_at is not None else context['phase']
                    return values,self._context(t,phase)
        if self.release_at is not None:
            u = min(1.0,max(0,(t-self.release_at)/self.release_s))
            scale = (1-math.cos(math.pi*u))/2
            self.last_values = {m:self.release_origin[m]+(self.nominal.start[m]-self.release_origin[m])*scale for m in IDS}
            if u >= 1 and not self.complete:
                self.complete = True
                self._event('release_complete', t)
            return dict(self.last_values),self._context(t,'complete' if self.complete else 'releasing')
        return dict(self.last_values),self._context(t,'warmup')
