"""Position-command grasp with MCP and optional index DIP load feedback in mA."""
import math
import time
from collections import deque
from statistics import median

from a3_collision_detector import CHANNELS, INDEX_DIP, LINEAR_IQ_MA_PER_COUNT
from a3_collision_motion import CollisionPlan
from a3_motion import ROTARY, SDK_POSITION_LIMITS, stroke_scale
from a3_position_guard import LAG_LIMIT


GRASP_LEVELS_MA = (0, 50, 100, 200, 300, 400, 500, 600, 700, 800)
INDEX_DIP_FRACTION = .10
DIP_MIN_BAND_MA = 5.
NORMAL_LEAD_MM = .45
PRELOAD_STEP_MM = .10
CURRENT_RESPONSE_MA = 10.
RESPONSE_CONFIRM_S = .10


class ContactBaseline:
    """Collect distinct device samples after this finger's hold command went out."""
    BLOCK_S = .20
    WINDOW_S = 4 * BLOCK_S

    def __init__(self, motors):
        self.motors = tuple(motors)
        self.sent_at = None
        self.frame = None
        self.samples = deque()
        self.checked_at = None
        self.restart_reason = ""
        self.message = "等待停指指令发出"
        self.dip_base = None
        self.dip_band = None

    @staticmethod
    def _variation(values, blocks):
        ordered = sorted(values)
        trim = len(ordered)//10
        spread = ordered[-1-trim] - ordered[trim]
        centers = [median(values[start:end]) for start,end in blocks]
        # Include the recent tail so a new level near the end of a block is
        # not hidden by the older majority in that block.
        tail_start, tail_end = blocks[-1]
        if tail_end-tail_start >= 6:
            centers.append(median(values[(tail_start+tail_end)//2:tail_end]))
        return max(centers)-min(centers), spread

    def observe(self, received, frame, positions, residual, dip_residual=None):
        if self.sent_at is None:
            return None
        if received-self.sent_at < .15:
            self.message = "等待停指瞬态衰减"
            return None
        if frame == self.frame:
            return None
        stamp = frame[2]
        if self.frame is not None and (frame[0] != self.frame[0] or not 0 < stamp-self.frame[2] <= .12):
            self.samples.clear()
            self.checked_at = None
            self.restart_reason = "遥测间断，重新采样 · "
        self.frame = frame
        samples = self.samples
        samples.append((stamp, positions, residual, dip_residual))
        while len(samples) >= 2 and stamp-samples[1][0] >= self.WINDOW_S:
            samples.popleft()
        if self.checked_at is not None and stamp-self.checked_at < .05:
            return None
        self.checked_at = stamp
        span = stamp-samples[0][0]
        if span+1e-9 < self.WINDOW_S:
            self.message = f"{self.restart_reason}有效采样 {int(span*1000)}/800 ms"
            return None
        self.restart_reason = ""
        # Partition by device time so slower or skipped host updates do not
        # silently change the length of a stability window.
        start = stamp-self.WINDOW_S
        counts = [0]*4
        for t, *_ in samples:
            i = max(0, min(3, int((t-start)/self.BLOCK_S)))
            counts[i] += 1
        if min(counts) < 2:
            self.message = "等待连续有效采样"
            return None
        blocks = []
        offset = 0
        for count in counts:
            blocks.append((offset,offset+count))
            offset += count
        currents = [row[2] for row in samples]
        drift, spread = self._variation(currents,blocks)
        checks = [(drift/25.,f"MCP 残差漂移 {drift:.0f}/25 mA"),
                  (spread/100.,f"MCP 残差波动 {spread:.0f}/100 mA")]
        if dip_residual is not None:
            distal = [row[3] for row in samples]
            drift, spread = self._variation(distal, blocks)
            checks.extend(((drift/25., f"DIP 残差漂移 {drift:.0f}/25 mA"),
                           (spread/100., f"DIP 残差波动 {spread:.0f}/100 mA")))
        for mid, axis in zip(self.motors,zip(*(row[1] for row in samples))):
            drift, spread = self._variation(axis,blocks)
            checks.extend(((drift/.08,f"{mid} 位置漂移 {drift:.3f}/0.080 mm"),
                           (spread/.25,f"{mid} 位置波动 {spread:.3f}/0.250 mm")))
        ratio, detail = max(checks,key=lambda item:item[0])
        if ratio > 1.:
            self.message = detail
            return None
        if dip_residual is not None:
            self.dip_base = median(distal)
            deviation = sorted(abs(value-self.dip_base) for value in distal)
            self.dip_band = max(DIP_MIN_BAND_MA, deviation[math.ceil(.90*len(deviation))-1])
        return median(currents)


class ContactPreload:
    """Bound each extra increment of MCP position error by measured load response."""

    def __init__(self, mid, window):
        self.maximum = min(window, LAG_LIMIT[mid] - PRELOAD_STEP_MM)
        self.lead = min(NORMAL_LEAD_MM, self.maximum)
        self.reference = None
        self.response_s = 0.

    def closing_lead(self, requested_lead, residual, closing_current, dt):
        if requested_lead <= NORMAL_LEAD_MM:
            self.lead = min(NORMAL_LEAD_MM, self.maximum)
            self.reference = None
            self.response_s = 0.
        elif self.lead < self.maximum:
            if self.reference is None:
                self.reference = residual, closing_current
                self.lead = min(self.maximum, NORMAL_LEAD_MM + PRELOAD_STEP_MM)
            residual_gain = residual - self.reference[0]
            current_gain = closing_current - self.reference[1]
            if min(residual_gain, current_gain) >= CURRENT_RESPONSE_MA:
                self.response_s += dt
            else:
                self.response_s = 0.
            if requested_lead >= self.lead and self.response_s >= RESPONSE_CONFIRM_S:
                self.reference = residual, closing_current
                self.lead = min(self.maximum, self.lead + PRELOAD_STEP_MM)
                self.response_s = 0.
        return self.lead


def bounded(value, low, high):
    return min(high, max(low, value))


def parameter(value, label, low, high):
    try:
        value = float(value)
    except (TypeError, ValueError):
        raise ValueError(f"{label}须为数字") from None
    if not math.isfinite(value) or not low <= value <= high:
        raise ValueError(f"{label}范围为 {low:g}～{high:g}")
    return value


def grasp_level_ma(value):
    return parameter(value, "追加电流 mA", 0, GRASP_LEVELS_MA[-1])


class GradedGraspPlan(CollisionPlan):
    source = "graded_current_grasp"

    def __init__(self, recipe, current, stream, polarities, level, tolerance, limit, window):
        super().__init__(recipe,current,stream,True,polarities)
        self.set_level(level)
        self.tolerance = parameter(tolerance,"残差容差 mA",1,150)
        self.current_limit = parameter(limit,"实测电流上限 mA",100,2000)
        self.window = parameter(window,"接触后单向微调行程 mm",.05,2)
        self.stream.grasp_current_limit_ma = self.current_limit
        self.regulators = {}
        self.baselines = {}
        self.locks = {}
        self.detail = {}
        self.release_settled = None
        self.release_failed = False
        self.release_armed = False
        for f,mids in self.fingers.items():
            primary = CHANNELS[f][0]
            if primary not in mids or self.nominal.end[primary]<=current[primary]:
                raise ValueError(f"{primary} MCP 须参与抓握且闭合目标大于当前位置")
            if INDEX_DIP in mids and self.nominal.end[INDEX_DIP]<=current[INDEX_DIP]:
                raise ValueError(f"{INDEX_DIP} 食指 DIP 参与调节时，闭合目标须大于当前位置")
        if any(m in ROTARY for m in self.selected):
            raise ValueError("抓持仅使用直线关节，请先独立对掌")

    def set_level(self, level):
        self.level = grasp_level_ma(level)

    def _lock(self,f,reason):
        if f not in self.locks:
            self.locks[f]=reason
            self.holds[f]=self._measured_hold(self.fingers[f])
        self.detail[f]={**self.detail.get(f,{}),"status":"保护停指 · "+self.locks[f]}

    def _regulate(self,f,state,received):
        mid=CHANNELS[f][0]
        frame=state["frame"]
        axes = (mid, INDEX_DIP) if INDEX_DIP in self.fingers[f] else (mid,)
        readings = state["readings"]
        for axis in axes:
            if axis not in readings:
                self._lock(f, f"{axis} 电流残差无效")
                return
        if f not in self.regulators:
            if f not in self.baselines:
                self.holds[f]=self._measured_hold(self.fingers[f])
                self.baselines[f]=ContactBaseline(self.fingers[f])
            positions=tuple(state["positions"][m] for m in self.fingers[f])
            window=self.baselines[f]
            residual=readings[mid]["residual"]*LINEAR_IQ_MA_PER_COUNT
            distal=readings[INDEX_DIP]["residual"]*LINEAR_IQ_MA_PER_COUNT if INDEX_DIP in axes else None
            base=window.observe(received,frame,positions,residual,distal)
            if base is None:
                self.detail[f]=dict(status="等待抓持稳定 · "+window.message,
                                    residual_ma=residual,position_mm=self.measured[mid])
                return
            del self.baselines[f]
            self.regulators[f]=self._axis_start(mid,base,self.holds[f][mid],frame,self.tolerance)
            if INDEX_DIP in axes:
                self.regulators[f]["dip"]=self._axis_start(INDEX_DIP,window.dip_base,self.holds[f][INDEX_DIP],
                                                          frame,window.dip_band)
        reg=self.regulators[f]
        level=self.level
        details,stop=self._adjust_axis(f,mid,reg,readings[mid],frame,received,level,1.)
        if INDEX_DIP in axes and not stop:
            dip,stop=self._adjust_axis(f,INDEX_DIP,reg["dip"],readings[INDEX_DIP],frame,received,level,INDEX_DIP_FRACTION)
            details["dip"]=dip
            if stop:
                stop=f"{INDEX_DIP} DIP · "+stop
        self.detail[f]=details
        if stop:
            self._lock(f,stop)

    def _axis_start(self,mid,base,anchor,frame,tolerance):
        return dict(base=base,target=base,anchor=anchor,frame=frame,tolerance=tolerance,
                    blocked=None,adjusting=False,preload=ContactPreload(mid,self.window),status="基准已锁定")

    def _adjust_axis(self,f,mid,reg,measured,frame,received,level,fraction):
        actual=self.measured[mid]
        residual=measured["residual"]*LINEAR_IQ_MA_PER_COUNT
        goal=reg["base"]+level*fraction
        dt=frame[2]-reg["frame"][2]
        fresh_step=frame[0]==reg["frame"][0] and 0<dt<=.06
        if frame != reg["frame"] and not fresh_step:
            reg["preload"].response_s=0.
        reg["frame"]=frame
        status="抓持"
        stop_reason=None
        if fresh_step:
            # Ramp the setpoint, including when the operator changes the grade.
            ramp=300*dt*fraction
            reg["target"]+=bounded(goal-reg["target"],-ramp,ramp)
            error=reg["target"]-residual
            # Resume outside the band and stop inside it so noise at the edge
            # does not keep reversing the motor.
            if abs(error)>reg["tolerance"]:
                reg["adjusting"]=True
            elif abs(error)<=reg["tolerance"]*.5:
                reg["adjusting"]=False
            delta=error if reg["adjusting"] else 0.
            # Positive host stroke closes. Negative error therefore unloads the object.
            velocity=bounded(.003*delta,-.5,.5)
            lo=max(self.current[mid],reg["anchor"]-self.window)
            hi=min(self.nominal.end[mid],reg["anchor"]+self.window)
            last=self.last_sent[mid]
            q=bounded(last+velocity*dt,lo,hi)
            if velocity>0:
                closing_current = -measured["measured"] * LINEAR_IQ_MA_PER_COUNT
                lead = reg["preload"].closing_lead(q-actual, residual, closing_current, dt)
                q=min(q,max(last,actual+lead))
            elif velocity<0:
                q=max(q,min(last,actual-NORMAL_LEAD_MM))
            if velocity<=0:
                reg["preload"].response_s=0.
            self.holds[f][mid]=q
            status="微退减压" if velocity<0 else "微调闭合" if velocity>0 else "稳定抓持"
            saturated=abs(velocity)>1e-8 and abs(q-last)<1e-8
            # Closing saturation holds the last command and keeps the current loop live.
            # A sustained inability to open under excess load remains a protective stop.
            reg["blocked"]=(reg["blocked"] or received) if saturated and velocity<0 else None
            if saturated and velocity>0:
                if last>=hi-1e-8:
                    boundary="闭合目标" if self.nominal.end[mid]<=reg["anchor"]+self.window else "闭合微调边界"
                elif lead>=reg["preload"].maximum-1e-8:
                    boundary="允许位置差已达上限"
                else:
                    boundary="等待电流响应"
                status=f"限幅抓持 · {boundary} · 残差 {residual:.0f} / 目标 {reg['target']:.0f} mA"
            if reg["blocked"] is not None and received-reg["blocked"]>=.5:
                if last<=lo+1e-8:
                    boundary="抓前位置" if self.current[mid]>=reg["anchor"]-self.window else "回松微调边界"
                else:
                    boundary="指令与实测位置差限幅"
                stop_reason=(f"{boundary} · 指令 {last:.2f} / 实测 {actual:.2f} mm"
                             f" · 残差 {residual:.0f} / 目标 {reg['target']:.0f} mA")
        else:
            status=reg["status"]
        reg["status"]=status
        return dict(status=status, contact_ma=reg["base"], target_ma=reg["target"], tolerance_ma=reg["tolerance"],
                            goal_ma=goal, residual_ma=residual, measured_ma=measured["measured"]*LINEAR_IQ_MA_PER_COUNT,
                            predicted_ma=measured["predicted"]*LINEAR_IQ_MA_PER_COUNT, position_mm=actual),stop_reason

    def sent(self,values):
        if self.stopped_return is not None:
            return super().sent(values)
        self.last_sent=dict(values)
        if self.phase=="closing":
            for baseline in self.baselines.values():
                if baseline.sent_at is None:
                    baseline.sent_at=time.perf_counter()
        if self.phase in ("closing","returning","paused","closed"):
            self.stream.record_command(values)
        if self.phase=="returning" and not self.release_armed:
            self.stream.arm_grasp_release()
            self.release_armed=True
        if self.phase=="closing" and self.endpoint_sent is None and all(f in self.holds or all(
                abs(values[m]-self.nominal.end[m])<1e-8 for m in mids) for f,mids in self.fingers.items()):
            self.endpoint_sent=time.perf_counter()

    def _pause(self,reason):
        opening=self.phase=="returning"
        if opening:
            self.release_failed=True
        self.phase,self.reason="paused",reason
        for f in self.fingers:
            self._lock(f,reason)
        hold=self._measured_hold(self.selected)
        if opening:
            hold={m:bounded(self.measured[m],*SDK_POSITION_LIMITS[m]) for m in self.selected}
        return {**self.last_sent,**hold}

    def _move(self,t,received,states,error):
        values=dict(self.last_sent)
        fresh=received is not None and 0<=time.perf_counter()-received<=.15
        if fresh:
            for s in states.values():
                self.measured.update(s["positions"])
        if self.phase=="paused" and not self.return_requested.is_set():
            return values
        if error or self.hold_requested.is_set() or (self.phase!="waiting" and not fresh):
            self.hold_requested.clear()
            self.return_requested.clear()
            return self._pause(error or ("遥测超时" if not fresh else "手动保持"))
        if self.return_requested.is_set():
            self.return_requested.clear()
            if self.release_failed or not fresh or not all(states.get(f,{}).get("position_ready") for f in self.fingers):
                return self._pause("松手需要有效的位置反馈")
            self.return_origin={**values,**{m:bounded(self.measured[m],*SDK_POSITION_LIMITS[m]) for m in self.selected}}
            self.phase,self.reason,self.return_at="returning","",t
            self.return_s=self.nominal._half_time(self.return_origin,self.current)
            return dict(self.return_origin)
        if self.phase=="returning":
            for f in self.fingers:
                s=states[f]
                if not s["releasing"]:
                    return dict(self.return_origin)
                if s["grasp_fault"] or s["position_hit"]:
                    self.release_failed=True
                    return self._pause(s["grasp_fault"] or "松手受阻")
            u=bounded((t-self.return_at)/self.return_s,0,1)
            for m in self.selected:
                values[m]=self.return_origin[m]+(self.current[m]-self.return_origin[m])*stroke_scale(u)
            arrived=u==1 and all(abs(self.measured[m]-self.current[m])<=.35 for m in self.selected)
            self.release_settled=(self.release_settled or received) if arrived else None
            if self.release_settled is not None and received-self.release_settled>=.10:
                self.phase="returned"
                self.stream.close_window()
            elif t-self.return_at>self.return_s+2:
                self.release_failed=True
                return self._pause("松手到位超时")
            return values
        if self.phase=="waiting":
            if not fresh or not all(states.get(f,{}).get("grasp_ready") for f in self.fingers):
                if t>3:
                    why=next((s.get("input_problem") for s in states.values() if s.get("input_problem")),None)
                    return self._pause(why or "等待有效模型、电流或位置反馈超时")
                return values
            self.start_at,self.phase=t,"closing"
        for f,mids in self.fingers.items():
            s=states[f]
            if s["position_hit"] or s["grasp_fault"]:
                fault=s["position_hit"]
                self._lock(f,(fault["motor"]+" "+fault["reason"]) if fault else s["grasp_fault"])
            elif f not in self.locks and s["detecting"]:
                if s["hit"]:
                    self._regulate(f,s,received)
                elif f not in self.holds:
                    for mid in mids:
                        scale=stroke_scale((t-self.start_at)/self.close_s)
                        values[mid]=self.current[mid]+(self.nominal.end[mid]-self.current[mid])*scale
                    self.detail[f]={"status":"接近物体"}
                    if self.endpoint_sent is not None and received-self.endpoint_sent>=.40:
                        self._lock(f,"行程结束，未检出接触")
                        self.detail[f]["status"]="行程结束，未检出接触"
            if f in self.holds:
                values.update(self.holds[f])
        if len(self.locks)==len(self.fingers):
            self.phase="closed"
        return values

    def evaluate(self,t):
        if self.stopped_return is not None:
            return super().evaluate(t)
        received,states,error=self.stream.snapshot()
        values=self._move(t,received,states,error)
        self._limit_closing_targets(values)
        return values,dict(controller=self.controller,source=self.source,phase=self.phase,
            trajectory_id=self.trajectory_id,trajectory_segment_id=self.phase,group_motion={},
            elapsed_s=t,controlled_motor_ids=self.selected,reason=self.reason,
            grasp={f:dict(row) for f,row in self.detail.items()},level_ma=self.level,
            targets={m:values[m] for m in self.selected})
