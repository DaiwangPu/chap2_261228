"""Bus reference, admissible service windows, selective release and social gain.

K/I/O are numerical copies of one frame. The manager owns no generator,
manifest, group A trace or future SUMO state.
"""
import math
from dataclasses import dataclass

import numpy as np

from config import (
    BUS, CRIT_EPS, CYCLE, DELAY_MAX, DT, EPS, GAP,
    GAIN_HIGH, GAIN_LOW, GAIN_SELF, GREEN, HZ, LAG_MAX, LENGTH, LINE, LOW,
    MAX_FORECAST, EXIT, REFERENCE_AFTER_LINE, RESERVE, RESTART, SIGNAL_LOOKAHEAD, STOP_TICKS,
)
from .mobil import branch, neighbours
from .physics import (
    BAD, CLEAR, DST, HARD, INSERT, KIND, SPEED, SRC, X, YELLOW_RISK,
    desired, rollout, secure,
)


@dataclass
class Stops:
    run: int = 0
    count: int = 0
    latched: bool = False

    def observe(self, v):
        if v >= RESTART:
            self.latched = False
        self.run = self.run + 1 if v < LOW else 0
        if self.run == STOP_TICKS and not self.latched:
            self.latched = True
            self.count += 1
            return True
        return False

    def future(self, values):
        c = Stops(self.run, self.count, self.latched)
        return [k for k, v in enumerate(values, 1) if c.observe(v)]


@dataclass
class Reference:
    start: int
    x: np.ndarray
    v: np.ndarray
    cross: float
    uncertain: bool
    events: tuple
    obs: Stops
    past_lag: float = 0.0
    insert: int = 0

    def observe(self, tick, x, v):
        k = min(tick - self.start, len(self.x) - 1)
        self.past_lag = max(self.past_lag, min(LINE, self.x[k]) - min(LINE, x))
        self.obs.observe(v)

    @property
    def cycle(self):
        return int(self.cross // CYCLE)


def make_reference(tick, x, v, existing=(), hypothetical=False):
    """Freeze a new R. Any earlier buses start from their own frozen states."""
    rows = []
    for prev in existing:
        k = tick - prev.start
        if 0 <= k < len(prev.x) and prev.x[k] < min(EXIT, LINE + REFERENCE_AFTER_LINE):
            rows.append([prev.x[k], prev.v[k], BUS, 0, 0, 0, 0, 0])
    rows.append([x, v, BUS, 0, 0, 0, 0, -int(hypothetical)])
    r = rollout(np.array(rows, dtype=float), tick, MAX_FORECAST, -1, -1, False)
    if not np.isfinite(r[4][-1]):
        raise RuntimeError("No complete bus-only reference")
    last = int(math.ceil(r[4][-1] * HZ))
    vel = r[1][:, -1].copy()
    events = tuple(k for k in Stops().future(vel[:last + 1]))
    return Reference(tick, r[0][:, -1].copy(), vel, tick / HZ + r[4][-1],
                     r[3][-1, YELLOW_RISK] >= 0 or r[3][-1, BAD] >= 0,
                     tuple(tick + k - 1 for k in events), Stops(),
                     insert=max(0, int(r[3][-1, INSERT])))


@dataclass
class Risk:
    reason: str
    cross: float
    delay: float
    lag: float
    future_lag: float
    stops: int
    new_stops: int
    missed: bool
    interference: float
    last_car: int
    headway: float
    slack: float
    insert: int

    @property
    def ok(self):
        return self.reason == "ok"

    @property
    def loss(self):
        return (int(self.missed), max(0.0, self.delay), self.new_stops, self.future_lag)


def improvement(a, b):
    """True when intervention a improves on b by the registered resolution."""
    for left, right, tol in zip(a.loss, b.loss, (0.0, DT, 0.0, LAG_MAX)):
        if abs(left - right) > EPS and abs(left - right) >= tol - EPS:
            return left < right
    return False


def _last_clearance(s, pred, b, ref, now, cross_step):
    """Earliest whole tick with the required following space, Eq. 24–25."""
    xx, vv, masks, _, cross = pred
    # The stopping-line order is decisive, including a CAV still straddling lanes.
    k = min(max(0, cross_step - 1), len(xx) - 1)
    lead, _ = neighbours(xx[k], masks[k], b, 0)
    if lead < 0 or s[lead, KIND] == BUS:
        return -1, 0.0, math.inf
    lk = int(s[lead, KIND])
    start = max(0, int(math.ceil(cross[lead] * HZ - EPS))) if np.isfinite(cross[lead]) else len(xx)
    goal = min(ref.cross + DELAY_MAX, ref.cycle * CYCLE + GREEN)
    vstar = ref.v[min(len(ref.v) - 1, int(math.ceil(ref.cross * HZ - ref.start - EPS)))]
    release = math.inf
    for z in range(start, min(len(xx), max(start + 1, int((goal - now) * HZ) + 1))):
        required = GAP + secure(BUS, vstar, lk, vv[z, lead])
        if xx[z, lead] - LENGTH[lk] - LINE >= required - EPS:
            if not np.isfinite(release):
                release = now + z / HZ
        else:
            release = math.inf
    h = release - now - cross[lead] if np.isfinite(release) else math.inf
    return lead, h, goal - release - RESERVE


def assess(s, tick, pred, b, ref):
    xx, vv, masks, flags, cross = pred
    now = tick / HZ
    # An IDM bus can settle slightly below minGap without a SUMO collision.
    # Preserve an observable threat in the KEEP branch so an exit can help.
    # All proposed moves still reject BAD and require full minGap throughout.
    if not np.isfinite(cross[b]) or flags[b, HARD] >= 0:
        return Risk("incomplete", math.inf, math.inf, math.inf, math.inf, 0, 0, True,
                    math.inf, -1, math.inf, -math.inf, -1)
    k0 = tick - ref.start
    t = now + cross[b]
    end = ref.cycle * CYCLE + GREEN
    delay = t - ref.cross
    n = min(len(xx), int(math.ceil(cross[b] * HZ)) + 1)
    rx = ref.x[k0:k0 + n]
    if len(rx) < n:
        rx = np.pad(rx, (0, n - len(rx)), constant_values=LINE)
    diff = np.minimum(LINE, rx) - np.minimum(LINE, xx[:n, b])
    lag = max(0.0, float(diff.max()))
    peak = max(ref.past_lag, lag)
    future = ref.obs.future(vv[1:n, b])
    stops = ref.obs.count + len(future)
    new = max(0, len(future) - sum(k > tick for k in ref.events))
    # Only future, still actionable violations can trigger an exit.
    when = math.inf
    bad = np.flatnonzero(diff > LAG_MAX + EPS)
    if len(bad):
        when = int(bad[0]) / HZ
    if new:
        when = min(when, max(0, future[-new] - STOP_TICKS + 1) / HZ)
    if delay > DELAY_MAX + EPS or t >= end:
        when = min(when, max(0.0, min(end, ref.cross + DELAY_MAX) - now))
    compressed = 0 <= flags[b, BAD] < n
    if compressed:
        when = min(when, flags[b, BAD] / HZ)
    lead, h, slack = _last_clearance(s, pred, b, ref, now, n - 1)
    insert = max(0, int(flags[b, INSERT]))
    if insert > ref.insert:
        reason = "entry_blocked"
    elif ref.uncertain or flags[b, YELLOW_RISK] >= 0 or t < ref.cycle * CYCLE - EPS:
        reason = "uncertain_green"
    elif t >= end:
        reason = "miss_green"
    elif delay > DELAY_MAX + EPS:
        reason = "delay"
    elif peak > LAG_MAX + EPS:
        reason = "lag"
    elif stops > len(ref.events):
        reason = "extra_stop"
    elif compressed:
        reason = "min_gap"
    elif slack < -EPS:
        reason = "reserve"
    else:
        reason = "ok"
    return Risk(reason, t, delay, peak, lag, stops, new, t >= end, when, lead, h, slack, insert)


def rear_bus(s, i):
    behind = np.flatnonzero((s[:, KIND] == BUS) & (s[:, X] < s[i, X]))
    if not len(behind):
        return -1, math.inf
    b = int(behind[np.argmax(s[behind, X])])
    return b, s[i, X] - LENGTH[int(s[i, KIND])] - s[b, X]


def net_gain(s, k, trial, i):
    if not np.isfinite(k[4]).all() or not np.isfinite(trial[4]).all():
        return None
    savings = k[4] - trial[4]
    eligible = (s[:, KIND] != BUS) & (s[:, X] < LINE)
    eligible[i] = False
    by_lane = tuple(float(savings[eligible & (s[:, SRC] == d)].sum()) for d in range(3))
    return float(savings[i]), float(savings[i] + sum(by_lane)), by_lane


def gain_rule(own, total, fill):
    if own < -EPS or total < GAIN_LOW - EPS:
        return "low_gain"
    if fill:
        return "fill"
    if own >= GAIN_SELF - EPS and total >= GAIN_HIGH - EPS:
        return "regular"
    return "low_gain"


def fill_candidate(s, tick, k, trial, slow, i):
    """Use an extended green only to diagnose a specific displaced follower."""
    f = np.flatnonzero((s[:, SRC] == 1) & (s[:, DST] == 1) & (s[:, X] < s[i, X]))
    if not len(f):
        return None
    nearest = int(f[np.argmax(s[f, X])])
    cap = desired(int(s[nearest, KIND]), s[nearest, SPEED])
    arrival = tick / HZ + (LINE - s[nearest, X]) / cap
    cycle = math.floor((arrival - GREEN) / CYCLE) + 1
    start = cycle * CYCLE - tick / HZ
    end = start + GREEN
    if end <= DT or not np.isfinite(slow[4]).all():
        return None
    candidates = f[k[4][f] >= start + CYCLE - EPS]
    for case in (trial, slow):
        if case[3][i, CLEAR] < 0:
            return None
        displaced = (k[4] >= start) & (k[4] < end) & (case[4] >= start + CYCLE - EPS)
        if displaced.any():
            return None
        tm = case[4][candidates]
        candidates = candidates[(tm >= start) & (tm < end) & (tm > case[3][i, CLEAR] / HZ)]
    if not len(candidates):
        return None
    if start <= 0 and LINE - s[nearest, X] < SIGNAL_LOOKAHEAD and s[nearest, SPEED] < cap - EPS:
        return None  # current green-end braking may already have started
    ext = rollout(s, tick, MAX_FORECAST, -1, cycle, True)
    fast = branch(s, tick, i, 0, False, MAX_FORECAST, False, 0, cycle, True)
    late = branch(s, tick, i, 0, False, MAX_FORECAST, True, 1, cycle, True)
    for j in sorted(candidates, key=lambda z: -s[z, X]):
        eta = ext[4][j] - end
        margin = end - max(fast[4][j], late[4][j])
        if (np.isfinite(eta) and eta >= CRIT_EPS - EPS and margin > CRIT_EPS
                and min(ext[4][j], fast[4][j], late[4][j]) >= start
                and ext[4][j] < start + CYCLE
                and all(p[3][j, BAD] < 0 for p in (ext, fast, late))):
            return int(j), cycle, eta, margin, k[4][j] + tick/HZ, trial[4][j] + tick/HZ
    return None
