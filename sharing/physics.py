"""Discrete kinematics. No TraCI calls in a hypothetical rollout."""
import math

import numpy as np
from numba import njit

from config import (
    ACCEL, ACC_AVOID, ACC_CLOSING, ACC_CRUISE, ACC_GAP, ACC_GAP_LOW, ACC_GAP_HIGH,
    ACC_OVERRIDE, ALIGN, ARRIVAL_EPS, BUDGET_N, BUS, BUS_V, BUS_X, CAV, COLLISION_FACTOR, CUTOFF, DECEL, DT, EMERGENCY,
    HDV, HDV_SIGMA, IDM_DELTA, MAX_SPEED,
    EPS, EXIT, GAP, GREEN, HZ, LENGTH, LINE, MOVE, PERIOD, STOP_OFFSET, STOP_EPS,
    SIGNAL_LOOKAHEAD, TAU, V, W, WIDTH,
)

# Snapshot columns. P = progress along the normal, A = yaw relative to that normal's sign.
X, SPEED, KIND, SRC, DST, PROG, YAW, WAIT = range(8)
# Optional observed ACC hysteresis flag. Analytic fixtures and all-bus references
# with only the first eight columns have no earlier observations.
ACC_MODE = 8
# Status indices. Times are relative ticks, -1 if not observed.
# BAD always blocks new moves, including predicted use of any part of minGap.
# HARD distinguishes a collision / impossible braking from queue compression.
ENTER, CLEAR, CENTER, BAD, BRAKE, YELLOW_RISK, INSERT, HARD = range(8)


@njit(cache=True)
def braking(v, b, tau):
    n = math.floor(v / (b * DT))
    return v * tau + DT * (n * v - 0.5 * b * DT * n * (n + 1))


@njit(cache=True)
def inverse(z, b, tau):
    if z <= 0:
        return 0.0
    a = tau / DT - 0.5
    n = math.floor(math.sqrt(a * a + 2.0 * z / (b * DT * DT)) - a)
    hn = b * DT * n * (tau + 0.5 * (n - 1) * DT)
    return n * b * DT + (z - hn) / (n * DT + tau)


@njit(cache=True)
def native_gap(kind, v, lead_kind, lead_v):
    """SUMO 1.24 getSecureGap, using gap after subtracting minGap once."""
    b = DECEL[kind]
    if kind == CAV:
        return v * TAU[kind] + ACC_GAP[0] * (v - lead_v) / ACC_GAP[1]
    if kind == BUS:
        return max(0.0, v * (TAU[kind] + (v - lead_v) / (2 * math.sqrt(ACCEL[kind] * b))))
    return max(0.0, braking(v, b, TAU[kind]) -
               braking(lead_v, max(b, DECEL[lead_kind]), 0.0))


@njit(cache=True)
def secure(kind, v, lead_kind, lead_v):
    # SUMO ACC may return a negative value for a fast leader. Never use it
    # to consume the physical minGap in an admission or clearance check.
    return max(0.0, native_gap(kind, v, lead_kind, lead_v))


@njit(cache=True)
def safe_follow(kind, v, g, lead_kind, lead_v):
    """Euler safe speed including SUMO's emergency braking correction."""
    b, bl = DECEL[kind], DECEL[lead_kind]
    if g < 0:
        return max(0., v - EMERGENCY[kind] * DT)
    z = g + braking(lead_v, max(b, bl), 0.0)
    safe = inverse(z - STOP_EPS, b, TAU[kind])
    if v - safe > (b + STOP_EPS) * DT:
        if g <= 0:
            emergency = EMERGENCY[kind]
        else:
            emergency = v * v / (2 * g + lead_v * lead_v / bl)
            if emergency > bl:
                emergency = (v * v - lead_v * lead_v) / (2 * g)
        safe = max(safe, v - max(b, 1.2 * emergency) * DT)
    return safe


@njit(cache=True)
def acc_mode(gap, previous):
    if gap < ACC_GAP_LOW:
        return 1
    if gap > ACC_GAP_HIGH:
        return 0
    return previous


@njit(cache=True)
def acc_speed(v, g, vl, mode):
    """Raw longitudinal ACC request, prior to the safe-speed override."""
    error = v - V
    if not acc_mode(g, mode):
        a = ACC_CRUISE * error
    else:
        standstill = 2.0 if v <= 0 else min(2., max(0., 75. / v - 5.))
        e = g - TAU[CAV] * v - standstill
        if abs(e) < 0.2 and abs(error) < 0.1:
            gains = ACC_GAP
        elif e < 0:
            gains = ACC_AVOID
        else:
            gains = ACC_CLOSING
        a = gains[0] * (vl - v) + gains[1] * e
    return max(0., v + a * DT)


@njit(cache=True)
def idm_speed(v, g, vl, vehicle):
    """One IDM substep (stepping=DT). A stop line has no vehicle minGap."""
    extra = GAP if vehicle else 0.0
    needed = native_gap(BUS, v, BUS, vl) + extra
    ratio = needed / max(STOP_EPS, g + extra)
    a = ACCEL[BUS] * (1.0 - (v / BUS_V) ** IDM_DELTA - ratio * ratio)
    return max(0., v + DT * a)


@njit(cache=True)
def follow(kind, v, g, lead_kind, lead_v, mode=0):
    """Match getFollowSpeed. Actual speed is additionally bounded in _project."""
    if kind == BUS:
        return idm_speed(v, g, lead_v, True)
    safe = safe_follow(kind, v, g, lead_kind, lead_v)
    if kind == CAV:
        return min(acc_speed(v, g, lead_v, mode), safe + ACC_OVERRIDE)
    return min(MAX_SPEED[HDV], v + ACCEL[HDV] * DT, safe)


@njit(cache=True)
def human_mean(v, limit):
    """E[max(vMin, limit - U * spread)], U uniform. No future random numbers."""
    lo = min(limit, max(0., v - DECEL[HDV] * DT))
    spread = HDV_SIGMA * min(limit, ACCEL[HDV]) * DT
    if spread <= limit - lo:
        return limit - 0.5 * spread
    return lo + 0.5 * (limit - lo) ** 2 / spread


@njit(cache=True)
def desired(kind, speed):
    # HDV preferences are private. The forecast uses the legal class ceiling.
    return MAX_SPEED[kind]


@njit(cache=True)
def distance_plus(v, n, kind=CAV, cap=-1.0):
    if cap < 0:
        cap = desired(kind, v)
    a = ACCEL[kind] * DT
    m = min(n, max(0, math.floor((cap - v) / a)))
    return DT * (m * v + m * (m + 1) * a * 0.5 + (n - m) * cap)


@njit(cache=True)
def inside(x, v, wait=0):
    return x + distance_plus(v, BUDGET_N + wait) + ALIGN < CUTOFF - EPS


def hdv_room(x, v, cap):
    """Maximum approach travel during one prospective native LC2013 move.

    The default lateral rate is bounded by W/MOVE and 1+v. While there is
    still lateral travel left, dx/dy <= max(1, cap*MOVE/W). Allow two
    step lengths for the command boundary and the last partial step.
    Also bound travel by acceleration from the actual current speed.
    """
    left = CUTOFF - x - ALIGN
    if left > cap * DT * BUDGET_N + EPS:
        return True
    by_speed = distance_plus(v, BUDGET_N, HDV, cap)
    by_motion = max(W, cap * MOVE) + 2 * DT * cap
    return left > min(by_speed, by_motion) + EPS


def wait_road(x, v):
    if not inside(x, v, 0):
        return -1.0
    a, b = 0, HZ
    while inside(x, v, b):
        b *= 2
    while b - a > 1:
        m = (a + b) // 2
        if inside(x, v, m):
            a = m
        else:
            b = m
    return a / HZ


@njit(cache=True)
def corners(progress, phi, kind):
    """Min/max signed corner distances to the shared boundary, toward destination."""
    rear = progress - LENGTH[kind] * math.sin(phi)
    half = 0.5 * WIDTH[kind] * abs(math.cos(phi))
    return min(progress, rear) - half - W / 2, max(progress, rear) + half - W / 2


@njit(cache=True)
def lateral(p, phi, dx, kind, slow):
    dy = min(W - p, DT * (min(W / MOVE, 1.0 if slow else 1.0 + dx / DT)))
    length = LENGTH[kind]
    if dx * dx + dy * dy > length * length:
        phi = math.atan2(dy, dx)
    else:
        phi += math.asin(max(-1.0, min(1.0, (math.cos(phi) * dy - math.sin(phi) * dx) / length)))
    return p + dy, phi


@njit(cache=True)
def lane_mask(source, target, p, phi, kind):
    if source == target:
        return 1 << source
    near, far = corners(p, phi, kind)
    if near > EPS and far < W - EPS:
        return 1 << target
    if far > EPS:
        return (1 << source) | (1 << target)
    return 1 << source


@njit(cache=True)
def signal_speed(kind, x, v, free, tick, extend, planned_stop, cap=-1.0):
    """Use only legal greens. Extend one green exclusively in the diagnostic replica."""
    if x >= LINE:
        return free, False
    phase = tick % PERIOD
    left = GREEN * HZ - phase
    if tick // PERIOD == extend:
        left = PERIOD - phase
    gap = LINE - x
    if kind == BUS:
        # From E0 there is just one straight connection before the J2 signal.
        # No artificial intermediate edge delays the IDM signal response.
        if left > 0 and not planned_stop:
            return free, False
        z = gap - STOP_OFFSET
        if z < 0.01:
            stop = 0.0
        else:
            stop = idm_speed(v, z, 0., False)
            if v < STOP_EPS and stop < STOP_EPS:
                stop = inverse(z - STOP_EPS, DECEL[BUS], DT)
            stop = min(stop, z / DT)
        ambiguous = (left > 0 and stop < free - EPS) or stop < v - DECEL[BUS] * DT - 1e-5
        return min(stop, free), ambiguous
    if not planned_stop and left > 0 and (gap > SIGNAL_LOOKAHEAD or distance_plus(v, left, kind, cap) > gap + EPS):
        return free, False
    z = gap - STOP_OFFSET - STOP_EPS
    b = DECEL[kind]
    if z > braking(free, b, DT) + EPS:
        return free, False
    stop = inverse(z, b, DT)
    # Early stopping in the closing part of a green is a conservative
    # alternative to reserving capacity during yellow. Label the ambiguity.
    ambiguous = left > 0 and stop < free - EPS
    if stop < v - b * DT - 1e-5:
        ambiguous = True
    return min(stop, free), ambiguous


@njit(cache=True)
def order_by_front(order, x):
    # Adjacent time steps change very few order relations.
    for j in range(1, len(order)):
        key = order[j]
        k = j
        while k and x[order[k - 1]] < x[key]:
            order[k] = order[k - 1]
            k -= 1
        order[k] = key


@njit(cache=True)
def next_modes(s):
    """Infer the ACC hysteresis state for the next observation from visible gaps."""
    modes = s[:, ACC_MODE].copy()
    last = np.full(3, -1, np.int64)
    order = np.arange(len(s))
    order_by_front(order, s[:, X])
    for i in order:
        kind = int(s[i, KIND])
        mask = lane_mask(int(s[i, SRC]), int(s[i, DST]), s[i, PROG], s[i, YAW], kind)
        gap = np.inf
        for d in range(3):
            if mask & (1 << d):
                l = last[d]
                if l >= 0:
                    gap = min(gap, s[l, X] - LENGTH[int(s[l, KIND])] - s[i, X] - GAP)
                last[d] = i
        if kind == CAV and gap < np.inf:
            modes[i] = acc_mode(gap, modes[i])
    return modes


@njit(cache=True)
def _project(s, tick, horizon, slow, extend, stop_early, hold_green, post_cross_ticks):
    """Synchronous class-specific prediction, one identity even with two occupied lanes.

    The driver never observes a future SUMO state. 'wait=-1' is the single
    hypothetical bus for immediate entry. A virtual bus with WAIT=-(1+d)
    remains off-road for d steps before seeking safe insertion at BUS_X.
    """
    n = s.shape[0]
    xx = np.empty((horizon + 1, n))
    vv = np.empty_like(xx)
    masks = np.empty((horizon + 1, n), np.int8)
    status = np.full((n, 8), -1, np.int32)
    crossing = np.full(n, np.inf)
    order = np.arange(n)
    last = np.empty(3, np.int64)
    kinds = s[:, KIND].astype(np.int64)
    caps = np.empty(n)
    modes = np.zeros(n, np.int8)
    src = s[:, SRC].astype(np.int64)
    dst = s[:, DST].astype(np.int64)
    prog = s[:, PROG].copy()
    yaw = s[:, YAW].copy()
    ghost = -1
    remaining = n
    for i in range(n):
        xx[0, i], vv[0, i] = s[i, X], s[i, SPEED]
        caps[i] = desired(kinds[i], vv[0, i])
        if s.shape[1] > ACC_MODE:
            modes[i] = int(s[i, ACC_MODE])
        if s[i, WAIT] < 0:
            ghost = i
            vv[0, i] = 0.0
        if xx[0, i] >= LINE:
            crossing[i] = 0.0
            remaining -= 1
    end = horizon
    # Only the virtual reference needs samples beyond J2. Leave the ordinary
    # early exit (including its one-second minimum) and hard horizon intact.
    stop_from = max(HZ, post_cross_ticks)
    for k in range(horizon + 1):
        x, v, mask = xx[k], vv[k], masks[k]
        for i in range(n):
            if x[i] > EXIT - ARRIVAL_EPS:
                # Long-range ACC and IDM can react to a leader even at large
                # gaps. Once off the simulated road it is no longer a leader.
                mask[i] = 0
            elif src[i] == dst[i]:
                mask[i] = 1 << src[i]
            else:
                mask[i] = lane_mask(src[i], dst[i], prog[i], yaw[i], kinds[i])
                if mask[i] & (1 << dst[i]) and status[i, ENTER] < 0:
                    status[i, ENTER] = k
                if mask[i] == (1 << dst[i]) and status[i, CLEAR] < 0:
                    status[i, CLEAR] = k
                if prog[i] >= W - EPS and status[i, CENTER] < 0:
                    status[i, CENTER] = k
        if ghost >= 0 and status[ghost, INSERT] < 0:
            ok = k >= -1 - s[ghost, WAIT]
            for i in range(n):
                if i != ghost and mask[i] & 1:
                    g = x[i] - LENGTH[kinds[i]] - BUS_X - GAP
                    if g + EPS < secure(BUS, BUS_V, kinds[i], v[i]):
                        ok = False
                        break
            if ok:
                status[ghost, INSERT] = k
                v[ghost] = BUS_V
            else:
                mask[ghost] = 0
        if k == horizon or (stop_early and not remaining and k >= stop_from):
            end = k
            break
        order_by_front(order, x)
        last[:] = -1
        for z in range(n):
            i = order[z]
            m = mask[i]
            if m == 0:
                xx[k + 1, i], vv[k + 1, i] = x[i], 0.
                continue
            kind = kinds[i]
            v1 = min(caps[i], v[i] + ACCEL[kind] * DT)
            if kind == BUS:
                v1 = min(v1, idm_speed(v[i], 1e6, BUS_V, False))
            current_mode = modes[i]
            nearest = np.inf
            for d in range(3):
                if m & (1 << d):
                    l = last[d]
                    if l >= 0:
                        lk = kinds[l]
                        g = x[l] - LENGTH[lk] - x[i] - GAP
                        if g < -1e-5 and status[i, BAD] < 0:
                            status[i, BAD] = k
                        if g + GAP < COLLISION_FACTOR[kind] * GAP - 1e-5 and status[i, HARD] < 0:
                            status[i, HARD] = k
                        # ACC and IDM react even when the gap exceeds the
                        # braking distance. Constrain both occupied lanes.
                        if kind != HDV or g < braking(v1, DECEL[HDV], TAU[HDV]) + STOP_EPS:
                            v1 = min(v1, follow(kind, v[i], g, lk, v[l], current_mode))
                        nearest = min(nearest, g)
                    last[d] = i
            if kind == CAV and nearest < np.inf:
                modes[i] = acc_mode(nearest, current_mode)
            force = hold_green[i] == (tick + k) // PERIOD
            v1, uncertain = signal_speed(kind, x[i], v[i], v1, tick + k, extend, force, caps[i])
            if kind == HDV:
                v1 = human_mean(v[i], v1)
            if uncertain and status[i, YELLOW_RISK] < 0:
                status[i, YELLOW_RISK] = k
            if v1 < v[i] - DT * DECEL[kind] - 1e-5 and status[i, BRAKE] < 0:
                status[i, BRAKE] = k
            if v1 < v[i] - DT * EMERGENCY[kind] - 1e-5:
                if status[i, BAD] < 0:
                    status[i, BAD] = k
                if status[i, HARD] < 0:
                    status[i, HARD] = k
            dx = DT * v1
            xx[k + 1, i], vv[k + 1, i] = x[i] + dx, v1
            if x[i] < LINE <= x[i] + dx:
                crossing[i] = (k + (LINE - x[i]) / dx) * DT
                remaining -= 1
                if not remaining and post_cross_ticks:
                    stop_from = max(HZ, k + 1 + post_cross_ticks)
            if src[i] != dst[i] and k >= s[i, WAIT]:
                prog[i], yaw[i] = lateral(prog[i], yaw[i], dx, kind, i == slow)
    return xx[:end + 1], vv[:end + 1], masks[:end + 1], status, crossing


@njit(cache=True)
def rollout(s, tick, horizon, slow=-1, extend=-1, stop_early=False, post_cross_ticks=0):
    """Revisit a missed green from the original state, not from an impossible stop.

    A queued car can discover too late that its leader prevents it reaching
    the stop line. Resolve that car's stopping envelope from the start of
    the relevant green. Never alter SUMO's signals or allocate yellow capacity.
    """
    holds = np.full(len(s), -1, dtype=np.int64)
    result = _project(s, tick, horizon, slow, extend, stop_early, holds, post_cross_ticks)
    for _ in range(4):
        changed = False
        status = result[3]
        for i in range(len(s)):
            k = status[i, YELLOW_RISK]
            if k <= 0 or status[i, BRAKE] < 0 or status[i, BRAKE] > k:
                continue
            cycle = (tick + k) // PERIOD
            if cycle != extend and cycle != holds[i] and (tick + k) % PERIOD <= GREEN * HZ:
                holds[i] = cycle
                changed = True
        if not changed:
            break
        result = _project(s, tick, horizon, slow, extend, stop_early, holds, post_cross_ticks)
    return result
