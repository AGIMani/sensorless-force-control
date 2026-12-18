"""Online target estimation and C3, bounded seventh-degree references.

No transport, Tk, look-ahead into file samples, or nominal/noise oracle.
NumPy is used for small coefficient bounds and regressions on a bounded history.
The KF, Hermite coefficients and fixed-window statistics have C equivalents on H7.
"""
from __future__ import annotations

import math
from collections import deque
import numpy as np

from a3_motion import ROTARY, SDK_POSITION_LIMITS, finite, kalman_parameters


def rest_duration(distance, velocity, acceleration, jerk):
    """Conservative rest-to-rest septic duration; supports all three limits."""
    d = abs(distance)
    return max(2.5*d/velocity, math.sqrt(8*d/acceleration), (60*d/jerk)**(1/3), .02)


def _bound_matrix(degree):
    # Four subinterval Bernstein hulls: bounding every coefficient bounds the
    # entire continuous polynomial, rather than checking only packet samples.
    rows = []
    for part in range(4):
        a, width = part/4, .25
        for j in range(degree+1):
            rows.append([sum(math.comb(i,k)*a**(i-k)*width**k*math.comb(j,k)/math.comb(degree,k)
                             for k in range(min(i,j)+1)) for i in range(degree+1)])
    return np.asarray(rows, dtype=float)


BOUND_MATRICES = tuple(_bound_matrix(degree) for degree in range(8))


class SepticSegment:
    """Seventh-degree Hermite interpolant of p/v/a/j at BOTH endpoints."""
    def __init__(self, start, end, duration):
        self.start, self.end, self.duration = tuple(start), tuple(end), float(duration)
        if self.duration <= 0 or not all(math.isfinite(x) for x in (*start,*end,duration)):
            raise ValueError("七次边界状态或规划时长无效")
        t = self.duration
        c0,c1,c2,c3 = start[0], start[1]*t, start[2]*t*t/2, start[3]*t*t*t/6
        dp = end[0]-(c0+c1+c2+c3)
        dv = end[1]*t-(c1+2*c2+3*c3)
        da = end[2]*t*t-(2*c2+6*c3)
        dj = end[3]*t*t*t-6*c3
        self.coefficients = (c0,c1,c2,c3,35*dp-15*dv+2.5*da-dj/6,
            -84*dp+39*dv-7*da+dj/2,70*dp-34*dv+6.5*da-dj/2,-20*dp+10*dv-2*da+dj/6)
        derivative = self.coefficients
        self.derivatives = []
        for order in range(4):
            self.derivatives.append(tuple(x/t**order for x in derivative))
            derivative = tuple((i+1)*derivative[i+1] for i in range(len(derivative)-1))

    def evaluate(self, t):
        if t <= 0:return self.start
        if t >= self.duration:return self.end
        u = t/self.duration
        result = []
        for coefficients in self.derivatives:
            value = coefficients[-1]
            for coefficient in reversed(coefficients[:-1]):value = value*u+coefficient
            result.append(value)
        return tuple(result)

    def bounds(self):
        result = []
        for coefficients in self.derivatives:
            hull = BOUND_MATRICES[len(coefficients)-1] @ coefficients
            result.append((float(hull.min()),float(hull.max())))
        return tuple(result)

    def feasible(self, limits, lo, hi):
        bounds = self.bounds()
        tol = 1e-7
        okay = bounds[0][0] >= lo-tol and bounds[0][1] <= hi+tol
        for order,key in ((1,'v_max'),(2,'a_max'),(3,'j_max')):
            okay = okay and max(abs(x) for x in bounds[order]) <= limits[key]*(1+1e-8)
        return okay,bounds


class CVKalman:
    """[position, velocity], continuous white-acceleration process intensity q.

    Q(dt) = q [[dt^3/3, dt^2/2], [dt^2/2, dt]]. Joseph covariance correction.
    One correction per independent measurement; repeats ONLY predict.
    """
    def __init__(self, position, parameters, jump_sigma=5.):
        self.parameters = parameters
        self.q,self.r = parameters['q'],parameters['r']
        self.p,self.v = float(position),0.
        self.p00,self.p01,self.p11 = self.r,0.,(parameters['v_max']/2)**2
        self.jump_sigma = jump_sigma
        self.last_id,self.last_value,self.last_measurement = None,None,None
        self.corrections = self.duplicates = self.jumps = self.outliers = 0
        self.pending_jump = None

    def predict(self, dt):
        if dt < 0 or not math.isfinite(dt):raise ValueError("卡尔曼时间不得倒退")
        self.p += self.v*dt
        self.p00 += 2*dt*self.p01+dt*dt*self.p11+self.q*dt**3/3
        self.p01 += dt*self.p11+self.q*dt*dt/2
        self.p11 += self.q*dt

    def correct(self, value, measurement_id, stamp):
        value = finite(value,'卡尔曼目标测量')
        repeated = self.last_value is not None and value == self.last_value and (measurement_id is None or measurement_id == self.last_id)
        if repeated:
            self.duplicates += 1
            return 'duplicate'
        self.last_id,self.last_value = measurement_id,value
        innovation, variance = value-self.p,self.p00+self.r
        threshold = max(self.parameters['jump'],self.jump_sigma*math.sqrt(max(variance,0.)))
        if abs(innovation) > threshold:
            previous = self.pending_jump
            coherent = previous is not None and previous[1]*innovation > 0 and abs(value-previous[0]) <= (
                self.parameters['v_max']*max(0.,stamp-previous[2])+3*math.sqrt(self.r))
            if coherent:
                velocity = (value-previous[0])/max(1e-6,stamp-previous[2])
                self.p,self.v = value,max(-self.parameters['v_max'],min(self.parameters['v_max'],velocity))
                self.p00,self.p01,self.p11 = self.r,0.,(self.parameters['v_max']/2)**2
                self.pending_jump = None
                self.last_measurement = stamp
                self.corrections += 1;self.jumps += 1
                return 'jump'
            self.pending_jump = (value,innovation,stamp)
            self.outliers += 1
            return 'suspected_jump'
        self.pending_jump = None
        a,b,d = self.p00,self.p01,self.p11
        k0,k1 = a/variance,b/variance
        self.p += k0*innovation
        self.v += k1*innovation
        self.v = max(-self.parameters['v_max'],min(self.parameters['v_max'],self.v))
        self.p00 = max(1e-15,(1-k0)**2*a+k0*k0*self.r)
        self.p01 = (1-k0)*(b-k1*a)+k0*k1*self.r
        self.p11 = max(1e-15,d-2*k1*b+k1*k1*(a+self.r))
        self.last_measurement = stamp
        self.corrections += 1
        return 'corrected'


class ReferenceBundle:
    """A certified main segment plus a C3 braking tail, never extrapolation."""
    def __init__(self, stamp, main, tail=None):
        self.stamp,self.main,self.tail = stamp,main,tail
        self.end_at = stamp+main.duration+(tail.duration if tail else 0.)

    def evaluate(self, stamp):
        local = stamp-self.stamp
        if local <= self.main.duration:return self.main.evaluate(local)
        return self.tail.evaluate(local-self.main.duration) if self.tail else self.main.end


PREDICTION_S = .040
LINEAR_STOP_DEADZONE_MM = .5


class AdaptiveTarget:
    """Independent-sample start/stop detection, adaptive noise, and short lead.

    Only accepted independent observations enter the trend/noise history;
    repeated packets advance prediction without adding detection evidence.
    """
    def __init__(self, position, limits, deadzone, jump_sigma=5.):
        self.limits=limits
        self.kf=CVKalman(position,dict(limits),jump_sigma)
        self.history=deque(maxlen=128)
        self.mode='static'
        self.anchor=position
        self.deadzone=deadzone
        self.last_id=self.last_value=None
        self.last_fresh=None
        self.period=.05
        self.last_stats=-math.inf
        self.last_model_change=0.
        self.start_candidate=self.stop_candidate=None
        self.last_innovation=0.
        self.opposite_streak=0
        self.suspect_until=-math.inf
        self.transient_until=-math.inf
        self.r=limits['r']
        self.stats=None
        self.corrections=self.duplicates=self.transitions=0
        self.locked=bool(deadzone)
        self.hold_latched=bool(deadzone)
        self.last_z=position

    def predict(self, dt, stamp):
        q=self.limits['q']*(.1 if self.mode=='static' else 8. if stamp<self.transient_until else 1.)
        self.kf.q=q;self.kf.r=self.r
        if self.mode!='static':
            self.kf.predict(dt)
            return
        # A stationary-mode transition damps velocity rather than assuming a
        # constant nonzero velocity indefinitely. F and covariance agree.
        a=math.exp(-dt/.025);g=.025*(1-a)
        p00,p01,p11=self.kf.p00,self.kf.p01,self.kf.p11
        self.kf.p+=g*self.kf.v;self.kf.v*=a
        self.kf.p00=p00+2*g*p01+g*g*p11+q*dt**3/3
        self.kf.p01=a*(p01+g*p11)+q*dt*dt/2
        self.kf.p11=a*a*p11+q*dt

    @staticmethod
    def fit(history, stamp, r):
        n=len(history)
        if n<3:return None
        t=np.fromiter((item[0]-stamp for item in history),float,n)
        z=np.fromiter((item[1] for item in history),float,n)
        mt,mz=float(t.mean()),float(z.mean())
        centered=t-mt;ss=float(centered@centered)
        if ss<1e-9:return None
        slope=float(centered@(z-mz))/ss
        residual=z-(mz+slope*centered)
        return dict(n=n,span=float(t[-1]-t[0]),mean=mz,now=mz-slope*mt,slope=slope,
                    se=math.sqrt(r/ss),position_se=math.sqrt(r*(1/n+mt*mt/ss)),
                    mean_se=math.sqrt(r/n),variance=float(residual@residual)/max(1,n-2))

    def observe(self, z, identifier, stamp, dt):
        self.predict(dt,stamp)
        duplicate=self.last_value is not None and z==self.last_value and (identifier is None or identifier==self.last_id)
        if duplicate:
            self.duplicates+=1
            self.kf.duplicates+=1
            return 'duplicate'
        if self.last_fresh is not None:
            gap=stamp-self.last_fresh
            self.period=.85*self.period+.15*min(.2,max(.002,gap))
        self.last_fresh=stamp;self.last_id=identifier;self.last_value=z
        innovation=z-self.kf.p
        variance=self.kf.p00+self.r
        opposite=(abs(self.kf.v)>1. and innovation*self.kf.v<0 and abs(innovation)>.7*math.sqrt(variance))
        self.opposite_streak=self.opposite_streak+1 if opposite else 0
        if self.opposite_streak>=2:
            self.suspect_until=stamp+.10
            self.transient_until=stamp+.08
        self.last_innovation=innovation
        self.last_z=z
        outcome=self.kf.correct(z,identifier,stamp)
        if outcome == 'suspected_jump':return outcome
        self.history.append((stamp,z))
        while len(self.history)>3 and self.history[0][0]<stamp-.35:
            self.history.popleft()
        if outcome in ('corrected','jump'):self.corrections+=1
        # Classification uses independent data only and runs at most 100 Hz.
        if stamp-self.last_stats<.01-1e-9:return outcome
        stats=self.fit(self.history,stamp,self.r)
        stats_dt=stamp-self.last_stats if math.isfinite(self.last_stats) else .01
        self.last_stats=stamp
        if stats is None or stats['span']<.06:return outcome
        self.stats=stats
        fast=[item for item in self.history if item[0]>=stamp-.105]
        recent=self.fit(fast,stamp,self.r) or stats
        move_significant=abs(stats['slope'])>max(.7,2.2*stats['se'])
        offset=abs(stats['mean']-self.anchor)
        offset_significant=offset>max(.10,2.5*stats['mean_se'])
        outside_zone=abs(stats['now']-self.anchor)>self.deadzone if self.deadzone else True
        if self.mode=='static':
            start=outside_zone and ((move_significant and abs(stats['now']-self.anchor)>max(.10,1.5*stats['position_se'])) or offset_significant)
            if start:
                if self.start_candidate is None:self.start_candidate=stamp
                if stamp-self.start_candidate>=min(.04,max(.012,self.period)) -1e-9:
                    self.mode='moving';self.locked=False;self.hold_latched=False;self.transitions+=1
                    self.last_model_change=stamp;self.transient_until=stamp+.10
                    # Causal model-change initialization, deliberately retaining
                    # conservative covariance. It does not reset the reference.
                    self.kf.p=stats['now'];self.kf.v=max(-self.limits['v_max'],min(self.limits['v_max'],stats['slope']))
                    self.kf.p00=max(self.r,self.kf.p00)
                    self.kf.p01=0.;self.kf.p11=max(self.kf.p11,4*stats['se']**2)
                    self.start_candidate=None
            else:self.start_candidate=None
        else:
            quiet=abs(stats['slope'])<max(.55,1.2*stats['se']) and abs(recent['slope'])<max(.8,1.5*recent['se'])
            if quiet and stamp-self.last_model_change>.12:
                if self.stop_candidate is None:self.stop_candidate=stamp
                self.suspect_until=stamp+.10
                if stamp-self.stop_candidate>=max(.035,min(.08,self.period)) -1e-9:
                    self.mode='static';self.transitions+=1;self.last_model_change=stamp
                    observations=[item[1] for item in self.history]
                    self.anchor=float(np.mean(observations))
                    self.kf.p=self.anchor;self.kf.v=0.
                    self.kf.p00=max(.0004,self.r/max(1,len(observations)))
                    self.kf.p01=0.;self.kf.p11=.04
                    self.locked=bool(self.deadzone)
                    self.hold_latched=False
                    self.stop_candidate=None
            else:self.stop_candidate=None
        # Learn noise slowly only when a constant-position/velocity fit is
        # plausible. Do not convert a coherent acceleration into measurement R.
        margin=2*math.sqrt(self.r)
        interior=self.limits['position_min']+margin<stats['mean']<self.limits['position_max']-margin
        if stats['n']>=5 and stats['span']>=.12 and stamp>self.transient_until and interior:
            consistent=abs(recent['slope']-stats['slope'])<3*math.hypot(recent['se'],stats['se'])
            if self.mode=='static' or consistent:
                target=min(.6,max(.0004,stats['variance']))
                gain=min(.15,max(.002,stats_dt/(.6+stats_dt)))
                self.r=(1-gain)*self.r+gain*target
        return outcome

    def goal(self, stamp, prediction_s):
        if self.mode=='static':
            return (self.anchor if self.deadzone and self.locked else self.kf.p),0.,True,0.
        v=self.kf.v
        # Smooth confidence weighting replaces the prior one-sigma hard switch.
        sigma=math.sqrt(max(self.kf.p11,1e-9))
        confidence=v*v/(v*v+sigma*sigma+1e-9)
        weight=confidence
        if stamp<self.suspect_until or self.stop_candidate is not None:weight*=.05
        tau=prediction_s*weight
        return self.kf.p+v*tau,v*weight,False,tau


class BoundedReference:
    """Certify a C3 main segment and braking tail before replacing the future."""
    def __init__(self, position, limits, lo, hi, planning_s=.1, replan_s=.02):
        self.rest=(position,0.,0.,0.)
        self.limits=limits;self.lo=lo;self.hi=hi;self.planning_s=planning_s
        self.replan_s=replan_s
        self.bundle=None;self.last_plan=-math.inf;self.last_goal=None
        self.replans=self.rejections=self.extensions=0
        self.committed_stop=None
        self.shape_fallbacks=0

    def evaluate(self, stamp):
        return self.bundle.evaluate(stamp) if self.bundle else self.rest

    def endpoint(self, p, v):
        p=min(self.hi,max(self.lo,p))
        space=max(0.,self.hi-p if v>0 else p-self.lo)
        vmax=min(self.limits['v_max'],2*space/.02,math.sqrt(2*space*self.limits['a_max']/2.5),((2*space)**2*self.limits['j_max']/8)**(1/3))*.98
        return (p,max(-vmax,min(vmax,v)),0.,0.)

    def tail(self, end):
        p,v,_,_=end
        if abs(v)<1e-9:return None
        duration=max(.02,2.5*abs(v)/self.limits['a_max'],math.sqrt(8*abs(v)/self.limits['j_max']))
        return SepticSegment(end,(p+v*duration/2,0,0,0),duration)

    def plan(self, stamp, goal, velocity, stop, fixed=False):
        if stamp-self.last_plan<self.replan_s-1e-9:return
        state=self.evaluate(stamp)
        goal=min(self.hi,max(self.lo,goal))
        if fixed and self.committed_stop==goal:return
        if max(abs(state[0]-goal),abs(state[1]),abs(state[2]),abs(state[3]),abs(velocity))<1e-8:
            return
        if self.last_goal is not None:
            same=abs(goal-self.last_goal[0])<1e-4 and abs(velocity-self.last_goal[1])<1e-3
            not_expired=self.bundle and stamp<self.bundle.stamp+self.bundle.main.duration-self.replan_s/2
            if same and (fixed or not_expired):return
        self.last_plan=stamp
        distance=abs(goal-state[0]);vmax=self.limits['v_max'];amax=self.limits['a_max'];jmax=self.limits['j_max']
        minimum=rest_duration(distance,vmax,amax,jmax)
        base=max(self.planning_s,minimum)
        durations=sorted(set([max(.035,base*x) for x in (.65,.8,1,1.2,1.45,1.8,2.3,3,4,6)])) if stop else [base*x for x in (1,1.2,1.45,1.8,2.3,3,4,6)]
        best=None;best_score=math.inf
        for attempt,duration in enumerate(durations):
            end=self.endpoint(goal,0. if stop or duration>.25 else velocity)
            segment=SepticSegment(state,end,duration)
            valid,bounds=segment.feasible(self.limits,self.lo,self.hi)
            tail=self.tail(end)
            if not valid or tail is not None and not tail.feasible(self.limits,self.lo,self.hi)[0]:continue
            excess=max(0.,min(state[0],goal)-bounds[0][0],bounds[0][1]-max(state[0],goal))
            if not stop or excess<1e-6:
                best=(segment,tail,attempt);best_score=math.inf;break
            # If zero overshoot is not feasible from inherited v/a/jerk,
            # retain the feasible candidate with the smallest excursion.
            score=excess+.005*duration
            if score<best_score:best=(segment,tail,attempt);best_score=score
        if best is None:
            self.rejections+=1
            return
        segment,tail,attempt=best
        if stop and best_score<math.inf:self.shape_fallbacks+=1
        self.bundle=ReferenceBundle(stamp,segment,tail)
        self.last_goal=segment.end;self.replans+=1;self.extensions+=attempt
        self.committed_stop=goal if fixed else None


class RollingAxis:
    """One adaptive target estimator and one certified C3 reference.

    Prediction lead is independent of the polynomial planning horizon. The
    0.5 mm stationary deadzone is only applied to linear motors by the caller.
    """
    def __init__(self, position, parameters, lo, hi, settings, deadzone=.5):
        self.parameters, self.lo, self.hi, self.settings = parameters, lo, hi, settings
        limits = {**parameters, 'position_min': lo, 'position_max': hi}
        self.estimator = AdaptiveTarget(position, limits, deadzone, settings['jump_sigma'])
        self.filter = self.estimator.kf
        self.reference = BoundedReference(position, limits, lo, hi,
                                          settings['horizon_ms']/1000, settings['replan_ms']/1000)
        self.last_source = position
        self.final_target = self.final_raw = None
        self.holding = self.pending = False
        self.prediction_s = PREDICTION_S
        self.effective_prediction_s = 0.
        self.stale = False

    @property
    def bundle(self):
        return self.reference.bundle

    @property
    def replans(self):
        return self.reference.replans

    @property
    def rejected(self):
        return self.reference.rejections

    @property
    def duration_extensions(self):
        return self.reference.extensions

    def evaluate(self, stamp):
        return self.reference.evaluate(stamp)

    def observe(self, value, token, stamp, dt):
        self.last_source = value
        return self.estimator.observe(value, token, stamp, dt)

    def finish(self, value):
        # Commit once: a repeated EOF packet must not slide the stop deadline
        # or pull a stationary output around inside its selected deadzone.
        if self.final_raw != value:
            estimator = self.estimator
            self.final_raw = value
            self.final_target = (estimator.anchor if estimator.deadzone and estimator.mode == 'static'
                                 and abs(value-estimator.anchor) <= estimator.deadzone else value)
            self.pending = True

    def update_reference(self, stamp):
        if self.holding:
            return False
        estimator, reference = self.estimator, self.reference
        final = self.final_target is not None
        self.stale = (estimator.last_fresh is not None
                      and stamp-estimator.last_fresh > max(.15, 2.5*estimator.period))
        if final:
            goal, velocity, stop, fixed = self.final_target, 0., True, True
            self.effective_prediction_s = 0.
        elif self.stale:
            # Lack of independent samples is not a new stationary observation.
            # Stop extrapolating and commit a constrained move to the last
            # received target. Repeated packets cannot confirm a model change.
            goal = self.last_source
            if estimator.deadzone and estimator.mode == 'static' and abs(goal-estimator.anchor) <= estimator.deadzone:
                goal = estimator.anchor
            velocity, stop, fixed = 0., True, True
            self.effective_prediction_s = 0.
        else:
            if estimator.deadzone and estimator.mode == 'static' and estimator.locked and not estimator.hold_latched:
                settled = reference.evaluate(stamp)
                if max(abs(x) for x in settled[1:]) < 1e-8 and abs(settled[0]-estimator.anchor) <= estimator.deadzone:
                    # Finish braking before freezing the actual reference.
                    estimator.anchor = settled[0]
                    estimator.hold_latched = True
            goal, velocity, stop, self.effective_prediction_s = estimator.goal(stamp, self.prediction_s)
            fixed = bool(stop and estimator.deadzone and estimator.locked)
        previous = reference.bundle
        reference.plan(stamp, goal, velocity, stop, fixed)
        state = reference.evaluate(stamp)
        self.pending = bool(fixed and reference.committed_stop != min(self.hi, max(self.lo, goal))
                            and max(abs(state[0]-goal), *(abs(x) for x in state[1:])) >= 1e-8)
        return reference.bundle is not previous


class KalmanSepticProcessor:
    """Selected 40 ms prediction / linear stationary deadzone +/-0.5 mm.

    This processor is only instantiated by the kalman_septic mode. Initial
    positioning still follows the fresh measured position to the exact target;
    stationary locking only starts in the subsequent target-tracking stage.
    """
    def __init__(self, plan):
        self.plan, self.settings = plan, kalman_parameters(plan.recipe.get('kalman'))
        self.selected = tuple(plan.selected)
        self.initial = dict(plan.current)
        self.approach_s = plan.approach_s
        self.first = getattr(plan, 'start', getattr(plan, 'target', self.initial))
        self.approaches = {mid: SepticSegment((self.initial[mid], 0., 0., 0.),
                                             (self.first[mid], 0., 0., 0.), max(.0001, self.approach_s))
                           for mid in self.selected}
        self.axes = {}
        for mid in self.selected:
            group = 'rotary' if mid in ROTARY else 'linear'
            lo, hi = SDK_POSITION_LIMITS[mid]
            row = plan.recipe['motors'][mid]
            if row['min'] is not None:
                lo = max(lo, row['min'])
            if row['max'] is not None:
                hi = min(hi, row['max'])
            deadzone = 0. if mid in ROTARY else LINEAR_STOP_DEADZONE_MM
            self.axes[mid] = RollingAxis(self.first[mid], self.settings[group], lo, hi, self.settings, deadzone)
        self.last_t = self.approach_s
        self.last_elapsed = None
        self.started = self.holding = False
        self.last_reference = {mid: (self.initial[mid], 0., 0., 0.) for mid in self.selected}
        self.calls = 0

    def _token(self, mid, values, context):
        explicit = context.get('measurement_ids')
        if explicit is not None:
            return explicit.get(mid)
        if context.get('position_noise', {}).get('applied'):
            return ('independent_noise', self.calls)
        return None

    def apply(self, values, context, elapsed):
        if not math.isfinite(elapsed) or self.last_elapsed is not None and elapsed < self.last_elapsed-1e-10:
            raise ValueError('卡尔曼规划时间不得倒退且须为有限数')
        self.last_elapsed = elapsed
        self.calls += 1
        result = dict(self.initial)
        if context.get('phase') == 'hold' and not self.holding:
            self.holding = True
            for axis in self.axes.values():
                axis.holding = True
                axis.pending = False
        if elapsed < self.approach_s:
            self.last_reference = {mid: segment.evaluate(elapsed) for mid, segment in self.approaches.items()}
            for mid, state in self.last_reference.items():
                result[mid] = state[0]
            return result, {**context, 'phase': 'braking' if self.holding else context.get('phase'),
                            'kalman_septic': {'stage': 'preposition', 'reference_state': self.last_reference,
                                             'prediction_limit_ms': PREDICTION_S*1000,
                                             'linear_stop_deadzone_mm': LINEAR_STOP_DEADZONE_MM}}
        if not self.started:
            self.started = True
            self.last_reference = {mid: (self.first[mid], 0., 0., 0.) for mid in self.selected}
            self.last_t = self.approach_s
        dt = max(0., elapsed-self.last_t)
        self.last_t = elapsed
        outcomes = {}
        finishing = context.get('phase') in ('complete', 'settling')
        for mid, axis in self.axes.items():
            if finishing and not self.holding:
                axis.finish(values[mid])
            elif not self.holding:
                outcomes[mid] = axis.observe(values[mid], self._token(mid, values, context), elapsed, dt)
            if not self.holding:
                axis.update_reference(elapsed)
            state = axis.evaluate(elapsed)
            self.last_reference[mid] = state
            result[mid] = state[0]
        busy = any((axis.bundle is not None and elapsed < axis.bundle.end_at-1e-10) or axis.pending
                   for axis in self.axes.values())
        phase = ('braking' if self.holding and busy else 'hold' if self.holding
                 else 'settling' if finishing and busy else context.get('phase'))
        diagnostics = {
            'stage': 'holding' if self.holding else 'finalizing' if finishing else 'tracking',
            'prediction_dt_s': dt, 'outcomes': outcomes,
            'prediction_limit_ms': PREDICTION_S*1000,
            'linear_stop_deadzone_mm': LINEAR_STOP_DEADZONE_MM,
            'estimate': {mid: [a.filter.p, a.filter.v] for mid, a in self.axes.items()},
            'reference_state': dict(self.last_reference),
            'target_state': {mid: {
                'mode': a.estimator.mode,
                'anchor': a.estimator.anchor,
                'deadzone': a.estimator.deadzone,
                'deadzone_active': bool(a.estimator.deadzone and a.estimator.mode == 'static'
                                       and a.estimator.locked and a.estimator.hold_latched),
                'prediction_ms': a.effective_prediction_s*1000,
                'measurement_variance': a.estimator.r,
                'stale_measurement': a.stale,
            } for mid, a in self.axes.items()},
            'corrections': sum(a.filter.corrections for a in self.axes.values()),
            'duplicates': sum(a.filter.duplicates for a in self.axes.values()),
            'jumps': sum(a.filter.jumps for a in self.axes.values()),
            'replans': sum(a.replans for a in self.axes.values()),
            'constraint_rejections': sum(a.rejected for a in self.axes.values()),
            'duration_extensions': sum(a.duration_extensions for a in self.axes.values()),
        }
        return result, {**context, 'phase': phase, 'kalman_septic': diagnostics}
