"""Frozen, bus-only reference and signal-aware service limits. Times are in seconds."""
import math
from dataclasses import dataclass, field

import numpy as np

from config import (
    BUS, CYCLE, DELAY_MAX, DYNAMIC_LAG, EPS, EXIT, GREEN, HZ, LAG_MARGIN_S, LAG_MAX, LENGTH, LINE, LOW,
    MAX_FORECAST, REFERENCE_AFTER_LINE, RESERVE, RESTART, STOP_RECOVERY, STOP_TICKS,
)
from .physics import BAD, INSERT, KIND, X, YELLOW_RISK, rollout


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
    v_min: float = field(init=False)
    lag_limit: float = field(init=False)
    recovery_tick: int = field(init=False, default=-1)

    def __post_init__(self):
        # Freeze once for the entire service, including an off-road reference.
        # R extends past J2. Ignore the later braking/removal at J3.
        end = deadline(self)
        last = math.ceil(end * HZ - EPS) - self.start
        self.v_min = float(self.v[:last + 1].min()) if 0 <= last < len(self.v) else 0.
        self.lag_limit = LAG_MAX
        if DYNAMIC_LAG and not self.events and not self.uncertain and math.isfinite(self.v_min):
            window = max(0., end - self.cross - LAG_MARGIN_S)
            self.lag_limit = max(LAG_MAX, self.v_min * window)
        # Only a genuine red-light stop offers time to recover. The start of
        # the final stationary interval is absolute and never slides at a retry.
        if DYNAMIC_LAG and STOP_RECOVERY and self.events and not self.uncertain:
            green = self.cycle * CYCLE * HZ
            first = green - STOP_TICKS
            a, b = first - self.start, green - self.start
            if ((green - (CYCLE - GREEN)*HZ < self.events[-1] <= green)
                    and 0 <= a <= b < min(len(self.v), len(self.x))
                    and np.all(self.v[a:b+1] < LOW) and self.x[b] < LINE):
                self.recovery_tick = first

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
    # A ghost starts at its scheduled entry tick, not the application tick.
    # Keep enough real model steps after J2 for ceil(deadline * HZ). Otherwise
    # early termination at crossing makes a moving reference look incomplete.
    tail = math.ceil(DELAY_MAX * HZ) if hypothetical and DYNAMIC_LAG else 0
    r = rollout(np.array(rows, dtype=float), tick, MAX_FORECAST, -1, -1, hypothetical, tail)
    if not np.isfinite(r[4][-1]):
        raise RuntimeError("No complete bus-only reference")
    last = int(math.ceil(r[4][-1] * HZ))
    vel = r[1][:, -1].copy()
    events = tuple(k for k in Stops().future(vel[:last + 1]))
    return Reference(tick, r[0][:, -1].copy(), vel, tick / HZ + r[4][-1],
                     r[3][-1, YELLOW_RISK] >= 0 or r[3][-1, BAD] >= 0,
                     tuple(tick + k - 1 for k in events), Stops(),
                     insert=max(0, int(r[3][-1, INSERT])))


def deadline(ref):
    """An admission spends only the remaining part of a fixed, per-bus budget."""
    end = ref.cycle * CYCLE + GREEN
    return ref.cross + min(DELAY_MAX, max(0., end - ref.cross - RESERVE))


@dataclass(frozen=True)
class Recovery:
    """Matched queue position and speed over the entire last stop interval."""
    position_error: float
    max_speed: float
    late_lag: float
    cav_ahead: int

    @property
    def ok(self):
        return (self.position_error <= LAG_MAX + EPS and self.max_speed < LOW
                and self.late_lag <= LAG_MAX + EPS and self.cav_ahead == 0)


@dataclass(frozen=True)
class Risk:
    reason: str
    cross: float
    delay: float
    lag: float
    stops: int
    interference: float
    slack: float
    limit: float
    insert: int
    recovery: Recovery | None = None

    @property
    def ok(self):
        return self.reason == "ok"

    def evidence(self, name, ref):
        return dict(bus=name, entry_tick=ref.start, ref_cross=ref.cross, bus_check=self.reason, deadline=self.limit,
                    slack=self.slack, pred_bus_cross=self.cross, lag=self.lag,
                    pred_bus_stops=self.stops, delay=self.delay, insert_wait=self.insert / HZ,
                    interference=self.interference, ref_v_min=ref.v_min, lag_limit=ref.lag_limit)


def assess(tick, ref, x, v, cross, insert, uncertain, bad_at, clipped, disjoint=False,
           cav_ahead=-1):
    """Evaluate one bus up to its crossing. No crossing by deadline is a refusal,
    not a simulated time at the end of the horizon. Earlier stops count once.
    """
    now = tick / HZ
    limit = deadline(ref)
    end = ref.cycle * CYCLE + GREEN
    k0 = tick - ref.start
    if len(x) == 0:
        return Risk("incomplete", math.inf, math.inf, math.inf, ref.obs.count,
                    math.inf, -math.inf, limit, insert)
    if math.isfinite(cross):
        n = min(len(x), max(1, int(math.ceil((cross - now) * HZ - EPS)) + 1))
    else:
        n = len(x)
    rx = ref.x[k0:k0 + n]
    if len(rx) < n:
        rx = np.pad(rx, (0, n - len(rx)), constant_values=LINE)
    diff = np.minimum(LINE, rx) - np.minimum(LINE, x[:n])
    lag = max(0., float(diff.max()))
    future = ref.obs.future(v[1:n])
    stops = ref.obs.count + len(future)
    when = math.inf
    # A successful standard prediction keeps the original time cap. The
    # enlarged spatial tolerance is valid only with the time reserve intact.
    # A stop can absorb a temporary upstream deviation. From the start of the
    # final stop interval through J2 the ordinary bound applies at every step.
    recovery = None
    if ref.recovery_tick >= tick and not (uncertain or clipped or ref.uncertain):
        a = ref.recovery_tick - tick
        b = a + STOP_TICKS
        if (math.isfinite(cross) and cross >= ref.cycle * CYCLE - EPS
                and b < n and k0 >= 0 and k0 + n <= len(ref.x)
                and math.ceil((cross-now)*HZ - EPS) < n and len(v) >= n):
            # J2 clipping is suitable for lag after crossing but can conceal
            # an overshoot during the red. Use unclipped positions here.
            error = float(np.abs(rx[a:b+1] - x[a:b+1]).max())
            if np.any(x[a:b+1] >= LINE):
                error = math.inf
            recovery = Recovery(error, float(v[a:b+1].max()), max(0., float(diff[a:].max())), cav_ahead)
    restored = lag > LAG_MAX + EPS and recovery is not None and recovery.ok
    needs_margin = lag > LAG_MAX + EPS and (ref.lag_limit > LAG_MAX + EPS or restored)
    short_margin = needs_margin and cross > limit - LAG_MARGIN_S + EPS
    active_limit = LAG_MAX if short_margin else ref.lag_limit
    over = () if restored and not short_margin else np.flatnonzero(diff > active_limit + EPS)
    if len(over):
        when = int(over[0]) / HZ
    if future and stops > len(ref.events):
        first = max(0, len(ref.events) - ref.obs.count)
        when = min(when, max(0, future[first] - STOP_TICKS + 1) / HZ)
    if cross > limit + EPS or cross >= end:
        when = min(when, max(0., min(end, limit) - now))
    if 0 <= bad_at < n:
        when = min(when, bad_at / HZ)
    if insert < 0 or insert > ref.insert:
        reason = "entry_blocked"
    elif clipped and not math.isfinite(cross):
        reason = "incomplete"
    elif (ref.uncertain or uncertain or cross < ref.cycle * CYCLE - EPS) and not disjoint:
        reason = "uncertain_green"
    elif not math.isfinite(cross):
        reason = "deadline"
    elif cross >= end:
        reason = "miss_green"
    elif cross > limit + EPS:
        reason = "delay"
    elif lag > ref.lag_limit + EPS and not restored:
        reason = "lag" if recovery is None else "not_restored"
    elif short_margin:
        reason = "lag_margin"
    elif stops > len(ref.events):
        reason = "extra_stop"
    elif 0 <= bad_at < n:
        reason = "min_gap"
    else:
        reason = "ok"
    return Risk(reason, cross, cross-ref.cross, lag, stops, when, limit-cross, limit, insert, recovery)


def rear_bus(s, i):
    behind = np.flatnonzero((s[:, KIND] == BUS) & (s[:, X] < s[i, X]))
    if not len(behind):
        return -1, math.inf
    b = int(behind[np.argmax(s[behind, X])])
    return b, s[i, X] - LENGTH[int(s[i, KIND])] - s[b, X]
