"""Per-axis backup contact detector. All distances here use command coordinates."""
from a3_motion import ROTARY, SDK_POSITION_LIMITS, linear_feedback_polarity


# Linear travel in mm. Bounds include normal tracking lag in the original hand's
# unloaded captures. Gross tracking failures should still stop that motor.
LAG_LIMIT = {
    "S00": 1.4, "S01": 2.1, "S02": 2.35, "S03": 2.5, "S04": 3.,
    "S05": 2.2, "S08": 2.4, "S09": 1.4, "S10": 2.9, "S11": 2.55,
    "S12": 1.6, "S13": 2.5, "S16": 1., "S17": .85,
}
# Travel commanded while the encoder stays within its quiet band. Distal joints
# and ring PIP show appreciable normal stick/slip even in unloaded runs.
STALL_ADVANCE = {"S00": .65, "S01": .80, "S03": .70, "S04": 1.45,
                 "S08": .75, "S11": .65, "S16": .55}
LAG_TIME = .15
STALL_TIME = .30
GAP_TIME = .06


class AxisGuard:
    def __init__(self, mid, start, end, polarity=None):
        self.mid = mid
        self.direction = 1 if end > start else -1 if end < start else 0
        self.polarity = polarity
        self.rotary = mid in ROTARY
        self.limit = 5. if self.rotary else LAG_LIMIT[mid]
        self.unit = "°" if self.rotary else "mm"
        self.reset()

    def reset(self):
        self.anchor = None
        self.lag_since = None

    def position(self, raw, reference):
        if raw is None:
            return None
        if not self.rotary:
            self.polarity = linear_feedback_polarity(raw, reference, self.polarity)
            if self.polarity is None and abs(raw) > .5:
                return None
            raw *= self.polarity or 1.
        lo, hi = SDK_POSITION_LIMITS[self.mid]
        margin = 2. if self.rotary else .5
        return raw if lo-margin <= raw <= hi+margin else None

    def step(self, stamp, command, actual, *, check_stall=True):
        if not self.direction:
            return None
        error = command - actual
        if abs(error) >= self.limit:
            if self.lag_since is None:
                self.lag_since = stamp
            if stamp-self.lag_since >= LAG_TIME-1e-9:
                return self.hit("跟随误差", stamp, command, actual)
        else:
            self.lag_since = None

        if not check_stall:
            self.anchor = None
            return None

        # Restart the window on measured movement. A long idle period must not
        # count toward confirmation when the first advancing command arrives.
        quiet = .5 if self.rotary else .08
        advance = 1.5 if self.rotary else STALL_ADVANCE.get(self.mid,.28)
        min_lag = 2. if self.rotary else .40
        if self.anchor is None or abs(actual-self.anchor[2]) > quiet:
            self.anchor = (stamp, command, actual)
        since, origin, _ = self.anchor
        if self.direction*(command-origin) <= 1e-6:
            self.anchor = (stamp, command, actual)
        elif (stamp-since >= STALL_TIME-1e-9 and self.direction*(command-origin) >= advance
              and self.direction*error >= min_lag):
            return self.hit("位置停滞", stamp, command, actual)
        return None

    def hit(self, cause, stamp, command, actual):
        return dict(reason=cause, motor=self.mid, unit=self.unit, source_s=stamp,
                    command=command, position=actual, error=command-actual, safety=True)
