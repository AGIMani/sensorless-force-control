"""Single closing stroke with latched per-finger contacts and explicit return."""
import math
import threading
import time

from a3_collision_detector import FINGER_MOTORS
from a3_motion import ROTARY, SDK_POSITION_LIMITS, MotionPlan, PosePlan, stroke_scale, validate_sdk_targets
from a3_position_guard import STALL_TIME


THUMB_AXES = ("MIT1", "MIT0")
GRASP_FEEDBACK_AGE_S = .15
GRASP_ANGLE_TOLERANCE_DEG = 2.
GRASP_POSITION_TOLERANCE_MM = .5


class CollisionPlan:
    controller = "finger_collision"
    source = "finger_collision"

    def __init__(self, recipe, current, stream, stop_on_contact, polarities=None, *, auto_return=False):
        validate_sdk_targets(recipe)
        self.nominal = MotionPlan(recipe, current)
        self.recipe = self.nominal.recipe
        self.current = dict(current)
        self.selected = self.nominal.selected
        self.closing_limits = {mid:self.recipe["motors"][mid]["max"] for mid in self.selected
                               if self.recipe["motors"][mid]["max"] is not None
                               and self.recipe["motors"][mid]["max"] < SDK_POSITION_LIMITS[mid][1]}
        self.groups = self.nominal.groups
        self.fingers = {f:[m for m in ids if m in self.selected]
                        for f, ids in FINGER_MOTORS.items() if set(ids).intersection(self.selected)}
        self.stream = stream
        stream.configure_position(self.fingers, current, self.nominal.end, polarities or {})
        self.auto_return = auto_return
        self.stop_on_contact = stop_on_contact or auto_return
        self.auto_moves = {}
        self.auto_status = {}
        self.auto_hits = {}
        self.pending_guards = set()
        self.last_sent = dict(current)
        self.holds = {}
        self.measured = {mid:current[mid] for mid in self.selected}
        self.endpoint_sent = None
        self.trajectory_id = self.nominal.trajectory_id
        self.cycle_s = self.nominal.cycle_s
        self.approach_s = 0.
        self.close_s = self.cycle_s/2
        if self.close_s <= 0:
            raise ValueError("所选电机的闭合目标均等于当前位置")
        self.phase = "waiting"
        self.start_at = self.return_at = None
        self.return_requested = threading.Event()
        self.hold_requested = threading.Event()
        self.reason = ""
        self.stopped_return = None
        self.closing_states = None

    def request_return(self):
        self.return_requested.set()

    def prepare_stopped_return(self, current, stream, polarities):
        targets = {mid:self.current[mid] for mid in self.selected}
        duration = self.nominal._half_time(current, self.current)
        stream.configure_position(self.fingers, current, targets, polarities)
        stream.grasp_current_limit_ma = self.stream.grasp_current_limit_ma
        stream.release_frames = True
        if self.closing_states is None:
            self.closing_states = self.stream.snapshot()[1]
        self.stopped_return = _MeasuredMove(0., current, targets, duration,
            linear_tolerance=.35 if stream.grasp_current_limit_ma is not None else GRASP_POSITION_TOLERANCE_MM)
        self.stream, self.last_sent = stream, dict(current)
        self.return_at = None
        self.phase, self.reason = "returning", ""
        self.hold_requested.clear()
        self.return_requested.clear()

    def _stopped_return_values(self, t, received, states, error):
        move = self.stopped_return
        if error or self.hold_requested.is_set():
            raise RuntimeError(error or "已停止回位")
        if received is None and t < GRASP_FEEDBACK_AGE_S:
            return dict(self.last_sent)
        if received is None or time.perf_counter()-received > GRASP_FEEDBACK_AGE_S:
            raise RuntimeError("回位遥测超时")
        measured = {}
        for finger in self.fingers:
            state = states.get(finger, {})
            if not state.get("position_ready"):
                raise RuntimeError("回位缺少所选电机的位置反馈")
            if state.get("position_hit"):
                hit = state["position_hit"]
                raise RuntimeError(f"回位受阻 · {hit['motor']} {hit['reason']}")
            fault = state.get("grasp_fault") or state.get("input_problem")
            if fault:
                raise RuntimeError("回位已停止 · "+fault)
            measured.update({mid:(pos,received) for mid,pos in state["positions"].items()})
        if self.return_at is None:
            self.return_at = move.start_t = t
        if move.settled(measured):
            self.phase = "returned"
        elif t > move.start_t + move.duration + 2.:
            raise RuntimeError("回位实测到位超时")
        return {**self.last_sent, **move.commands(t)}

    def sent(self, values):
        self.last_sent = dict(values)
        if self.stopped_return is not None:
            self.stream.record_command(values)
            self.stopped_return.sent(values)
            return
        if self.phase == "closing":
            self.stream.record_command(values)
            for f in self.pending_guards:
                move = self.auto_moves[f]
                self.stream.arm_finger_return(f, move.origin, move.targets)
            self.pending_guards.clear()
            for move in self.auto_moves.values():
                move.sent(values)
            if self.endpoint_sent is None and all(f in self.holds or all(
                    abs(values[m]-self.nominal.end[m]) < 1e-8 for m in mids) for f,mids in self.fingers.items()):
                self.endpoint_sent = time.perf_counter()

    def _measured_hold(self, mids):
        values = {}
        for mid in mids:
            lo, hi = SDK_POSITION_LIMITS[mid]
            actual = min(hi, max(lo, self.measured[mid]))
            # Never increase the issued target in the direction of travel at a stop.
            if self.nominal.end[mid] > self.current[mid]:
                values[mid] = min(self.last_sent[mid], actual)
            elif self.nominal.end[mid] < self.current[mid]:
                values[mid] = max(self.last_sent[mid], actual)
            else:
                values[mid] = self.last_sent[mid]
        return values

    def _begin_return(self, t):
        self.stream.close_window()
        self.return_at, self.phase = t, "returning"
        self.return_origin = dict(self.last_sent)
        self.return_s = self.nominal._half_time(self.return_origin, self.current)

    def _return_values(self, t):
        values = dict(self.last_sent)
        u = min(1., max(0., (t-self.return_at)/self.return_s))
        s = stroke_scale(u)
        for mid in self.selected:
            values[mid] = (self.current[mid] if u == 1 else self.return_origin[mid] +
                           (self.current[mid]-self.return_origin[mid])*s)
        if u == 1:
            self.phase = "returned"
        return values

    def _auto_return_step(self, finger, t, received, state):
        move = self.auto_moves[finger]
        failed = ""
        if not state.get("position_ready"):
            failed = "回位位置反馈无效"
        elif not state.get("finger_releasing"):
            if t-move.start_t <= GRASP_FEEDBACK_AGE_S:
                return
            failed = "回位保护未就绪"
        elif state.get("position_hit"):
            failed = "回位受阻 · "+state["position_hit"]["reason"]
        else:
            measured = {m:(state["positions"][m],received) for m in move.targets}
            if move.settled(measured):
                self.auto_status[finger] = "已回到初始位置"
                self.holds[finger] = dict(move.targets)
                del self.auto_moves[finger]
                return
            if t <= move.start_t + move.duration + 2.:
                self.holds[finger] = move.commands(t)
                return
            failed = "回位实测到位超时"
        self.auto_status[finger] = failed+" · 已停指"
        self.holds[finger] = {m:self.last_sent[m] for m in move.targets}
        if state.get("position_ready"):
            for m in move.targets:
                lo,hi = sorted((move.origin[m],move.targets[m]))
                self.holds[finger][m] = min(hi,max(lo,state["positions"][m]))
        del self.auto_moves[finger]

    def _close_values(self, t, received, states, error):
        values = dict(self.last_sent)
        fresh = received is not None and time.perf_counter()-received <= .15
        if fresh:
            for state in states.values():
                self.measured.update(state["positions"])
        if self.phase in ("waiting","closing"):
            if error or self.hold_requested.is_set() or (self.phase == "closing" and not fresh):
                self.phase = "paused"
                self.reason = error or ("已请求保持" if self.hold_requested.is_set() else "遥测超时")
                self.stream.close_window()
                values.update(self._measured_hold(self.selected))
            elif self.phase == "waiting" and fresh and all(states.get(f,{}).get("ready")
                    and states[f]["position_ready"] for f in self.fingers):
                self.phase, self.start_at = "closing", t
        if self.phase == "closing":
            elapsed = max(0., t-self.start_at)
            for f, mids in self.fingers.items():
                state = states.get(f,{})
                if f not in self.holds and (state.get("position_hit") or (self.stop_on_contact and state.get("hit"))):
                    self.holds[f] = self._measured_hold(mids)
                    hit = state.get("position_hit") or state["hit"]
                    if self.auto_return and state.get("position_ready") and hit["reason"] != "超过模型行程":
                        origin = self.holds[f]
                        targets = {m:self.current[m] for m in mids}
                        duration = self.nominal._half_time({**self.current, **origin},self.current)
                        self.auto_moves[f] = _MeasuredMove(t, origin, targets, duration)
                        self.auto_status[f] = "正在自动回位"
                        self.auto_hits[f] = hit
                        self.pending_guards.add(f)
                elif f in self.auto_moves:
                    self._auto_return_step(f, t, received, state)
            for group in self.groups.values():
                half = (group["cycle_s"] or 0.)/2
                p = stroke_scale(elapsed/half) if half else 1.
                for mid in group["motor_ids"]:
                    values[mid] = self.current[mid]+(self.nominal.end[mid]-self.current[mid])*p
            for held in self.holds.values():
                values.update(held)
            # Allow a final lag/stall to confirm after the endpoint actually went on the wire.
            settled = (self.endpoint_sent is not None and received-self.endpoint_sent >= STALL_TIME+.06
                       and all(f in self.holds or (states[f]["position_ready"] and not states[f]["lag_pending"])
                               for f in self.fingers))
            if not self.auto_moves and (settled or len(self.holds) == len(self.fingers)):
                all_returned = all(self.auto_status.get(f)=="已回到初始位置" for f in self.fingers)
                self.phase = "returned" if all_returned else "closed"
                self.stream.close_window()
        return values

    def _limit_closing_targets(self, values):
        # A measured hold or a return can start from feedback beyond the allowed command.
        for mid, limit in self.closing_limits.items():
            values[mid] = min(values[mid], limit)

    def evaluate(self, t):
        received, states, error = self.stream.snapshot()
        if self.stopped_return is not None:
            values = self._stopped_return_values(t, received, states, error)
        else:
            if self.return_requested.is_set():
                self.return_requested.clear()
                if self.return_at is None or self.phase == "paused":
                    self._begin_return(t)
            values = self._return_values(t) if self.return_at is not None else self._close_values(t, received, states, error)
        self._limit_closing_targets(values)
        return values, {"controller":self.controller, "phase":self.phase, "trajectory_id":self.trajectory_id,
                        "trajectory_segment_id":self.phase, "group_motion":{}, "elapsed_s":t,
                        "controlled_motor_ids":self.selected, "collision_fingers":states, "reason":self.reason,
                        "targets":{mid:values[mid] for mid in self.selected}}


class _MeasuredMove:
    """Advance only after fresh feedback has settled following an actual endpoint transmission."""
    def __init__(self, t, origin, targets, duration, *, linear_tolerance=GRASP_POSITION_TOLERANCE_MM):
        self.start_t, self.duration = t, duration
        self.linear_tolerance = linear_tolerance
        self.targets = dict(targets)
        self.origin = {mid: origin[mid] for mid in targets}
        self.sent_at = self.settled_since = None

    def commands(self, t):
        if t >= self.start_t + self.duration:
            return self.targets
        s = stroke_scale((t - self.start_t) / self.duration)
        return {mid: start + (self.targets[mid]-start)*s for mid, start in self.origin.items()}

    def sent(self, values):
        if self.sent_at is None and all(values[mid] == goal for mid, goal in self.targets.items()):
            self.sent_at = time.perf_counter()

    def settled(self, measured):
        stamp = min(measured[mid][1] for mid in self.targets)
        if (self.sent_at is None or stamp < self.sent_at
                or any(abs(measured[mid][0]-goal) > (GRASP_ANGLE_TOLERANCE_DEG if mid in ROTARY else self.linear_tolerance)
                       for mid, goal in self.targets.items())):
            self.settled_since = None
            return False
        if self.settled_since is None:
            self.settled_since = stamp
        return stamp - self.settled_since >= .10


class ThumbOppositionPlan(PosePlan):
    """One independent thumb rotation with measured arrival and no model dependency."""
    controller = "thumb_opposition"
    source = "thumb_opposition"

    def __init__(self, recipe, current, read_positions):
        validate_sdk_targets(recipe)
        super().__init__(recipe, current, "end")
        if set(self.selected) - set(THUMB_AXES):
            raise ValueError("对掌动作仅支持 MIT0 和 MIT1")
        self.read_positions = read_positions
        self.last_sent = dict(current)
        self.phase, self.reason = "opposing", ""
        targets = {mid: self.target[mid] for mid in self.selected}
        self.move = _MeasuredMove(0., current, targets, self.approach_s)

    def sent(self, values):
        self.last_sent = dict(values)
        self.move.sent(values)

    def evaluate(self, t):
        values = dict(self.last_sent)
        if self.phase == "opposing":
            measured = self.read_positions(self.selected)
            missing = [mid for mid in self.selected if mid not in measured]
            if missing:
                self.phase, self.reason = "paused", "缺少新鲜角度反馈："+"、".join(missing)
            else:
                values.update(self.move.commands(t))
                if self.move.settled(measured):
                    self.phase = "complete"
                elif t > self.approach_s + 3.:
                    self.phase, self.reason = "paused", "等待实测角度到位超时"
                    for mid, (position, _) in measured.items():
                        lo, hi = SDK_POSITION_LIMITS[mid]
                        if math.isfinite(position) and lo <= position <= hi:
                            values[mid] = position
        return values, {"controller": self.controller, "phase": self.phase, "reason": self.reason,
                        "trajectory_id": self.trajectory_id, "trajectory_segment_id": self.phase,
                        "group_motion": {}, "controlled_motor_ids": self.selected,
                        "targets": {mid: self.target[mid] for mid in self.selected}}
