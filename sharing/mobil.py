"""Driver layer, frozen before either access policy is consulted."""
import math

import numpy as np
from numba import njit

from config import (
    B_SAFE, CAV, CUTOFF, DT, EPS, GAP, GREEN, H, HZ, LENGTH, N, P, PERIOD,
    THETA,
)
from .physics import (
    BAD, BRAKE, CENTER, CLEAR, DST, ENTER, KIND, PROG, SRC, WAIT, X, YAW,
    inside, rollout, secure,
)

# One row for each driver and candidate target lane.
(VALID, REASON, LO, LN, OLD, NEW, J0, JH, JL, AI, AN, AO, PEAK, BASE_PEAK,
 INST_B, IN_K, OUT_K, BOUND, ID_ERROR, STEP_ERROR, SECURE, INST_OK, PEAK_OK,
 CONFIRM, DELTA_H, DELTA_L, GAIN_I0, GAIN_N0, GAIN_O0) = range(29)
NCOL = 29
LABELS = ("ok", "boundary", "gap", "instant_brake", "peak_brake", "movement_risk",
          "unresolved", "overlap", "invalid_projection", "occupied", "not_candidate",
          "skipped_nonpositive")
SKIPPED_NONPOSITIVE = 11
CANDIDATE, RIGHT = -1, 0


@njit(cache=True)
def neighbours(x, masks, i, d):
    """Return nearest front and rear IDs, including occupied shadow lanes."""
    ahead = behind = -1
    for j in range(len(x)):
        if j == i or not masks[j] & (1 << d):
            continue
        if x[j] >= x[i]:
            if ahead < 0 or x[j] < x[ahead]:
                ahead = j
        elif behind < 0 or x[j] > x[behind]:
            behind = j
    return ahead, behind


@njit(cache=True)
def pair_margin(s, x, v, f, l):
    if f < 0 or l < 0:
        return math.inf
    k, lk = int(s[f, KIND]), int(s[l, KIND])
    return x[l] - LENGTH[lk] - x[f] - GAP - secure(k, v[f], lk, v[l])


@njit(cache=True)
def overlap(s, x, f, l):
    return f >= 0 and l >= 0 and x[l] - LENGTH[int(s[l, KIND])] - x[f] < GAP - EPS


@njit(cache=True)
def branch(s, tick, i, target, instant, horizon, slow=False, wait=0, extend=-1, early=False):
    copy = s.copy()
    copy[i, DST] = target
    if instant:
        copy[i, SRC] = target
    copy[i, PROG] = 0.0
    copy[i, YAW] = 0.0 if instant else s[i, YAW] * (target - s[i, SRC])
    copy[i, WAIT] = wait
    return rollout(copy, tick, horizon, i if slow else -1, extend, early)


@njit(cache=True)
def verify_safety(s, traj, i, target, n, ln, o, lo):
    """Check predicted occupation through clearance plus a second observation.

    Refuse a changing target pair rather than assume an unknown gap. The next
    simulation tick provides a fresh pair and a new opportunity.
    """
    x, v, masks, flags, _ = traj
    clear, center = flags[i, CLEAR], flags[i, CENTER]
    last = max(clear, center + 1) + 1
    if min(clear, center) < 0 or last >= len(x):
        return 6, -1
    if x[last, i] >= CUTOFF - EPS:
        return 1, last
    for vehicle in (i, n, o):
        if vehicle >= 0:
            if 0 <= flags[vehicle, BAD] <= last or 0 <= flags[vehicle, BRAKE] < last:
                return 5, last
    for k in range(last + 1):
        ahead, behind = neighbours(x[k], masks[k], i, target)
        if ahead != ln or behind != n:
            return 9, last
        if pair_margin(s, x[k], v[k], i, ln) < -1e-5:
            return 2, last
        if pair_margin(s, x[k], v[k], n, i) < -1e-5:
            return 2, last
        if k < clear:
            a, b = neighbours(x[k], masks[k], i, int(s[i, SRC]))
            if a != lo or b != o:
                return 9, last
            if overlap(s, x[k], i, lo) or overlap(s, x[k], o, i):
                return 5, last
    return 0, last


@njit(cache=True)
def driver(s, tick, keep, i, d, row, full_diagnostics):
    q = keep[0]
    origin = int(s[i, SRC])
    lo, o = neighbours(q[0][0], q[2][0], i, origin)
    ln, n = neighbours(q[0][0], q[2][0], i, d)
    row[LO], row[LN], row[OLD], row[NEW] = lo, ln, o, n
    row[VALID] = 0
    if overlap(s, q[0][0], i, ln) or overlap(s, q[0][0], n, i):
        row[REASON] = 7
        return
    before = q[1][0]
    now = q[0][0]
    row[BOUND] = int(inside(now[i], before[i], 0))
    row[SECURE] = int(min(pair_margin(s, now, before, i, ln),
                            pair_margin(s, now, before, n, i)) >= -EPS)
    inst = branch(s, tick, i, d, True, N, False, 0, -1, False)
    cont = branch(s, tick, i, d, False, N, False, 0, -1, False)
    inst_valid = True
    classic_valid = True
    for r in (i, n, o):
        if r >= 0 and inst[3][r, BAD] >= 0:
            inst_valid = False
            if inst[3][r, BAD] == 0:
                classic_valid = False
        if r >= 0 and (q[3][r, BAD] >= 0 or cont[3][r, BAD] >= 0):
            row[REASON] = 8
            return
    row[VALID] = 1
    row[IN_K], row[OUT_K] = cont[3][i, ENTER], cont[3][i, CLEAR]
    j0 = jh = jl = -THETA
    err = err0 = 0.0
    for a, r in enumerate((i, n, o)):
        if r < 0 or (a == 2 and n == o):
            row[AI + a] = 0.0
            row[GAIN_I0 + a] = 0.0
            continue
        factor = 1.0 if not a else P
        da = (inst[1][1, r] - q[1][1, r]) / DT
        # Independent reconstruction from longitudinal displacement of the first step.
        first = (inst[0][1, r] - q[0][1, r]) / (DT * DT)
        err0 = max(err0, abs(first - da))
        j0 += factor * da
        row[GAIN_I0 + a] = da
        norm = 2.0 / (H * (H + DT))
        jh += factor * (inst[0][N, r] - q[0][N, r]) * norm
        eq = (cont[0][N, r] - q[0][N, r]) * norm
        row[AI + a] = eq
        jl += factor * eq
        weighted = 0.0
        for k in range(1, N + 1):
            diff = ((cont[1][k, r] - cont[1][k - 1, r]) -
                    (q[1][k, r] - q[1][k - 1, r])) / DT
            weighted += 2 * (N - k + 1) * diff / (N * (N + 1))
        err = max(err, abs(weighted - eq))
    # Unusable diagnostic branches must never suppress a valid driver intention.
    if not classic_valid:
        j0 = np.nan
    if not inst_valid:
        jh = np.nan
    row[J0], row[JH], row[JL] = j0, jh, jl
    row[DELTA_H], row[DELTA_L] = jh - j0, jl - jh
    row[ID_ERROR], row[STEP_ERROR] = err, err0
    last = max(int(cont[3][i, CENTER]) + 1, int(cont[3][i, CLEAR])) + 1
    if row[BOUND] and row[SECURE] and (cont[3][i, CLEAR] < 0 or last > N):
        # JL and all three driver scores above use only the original N steps.
        # A nonpositive JL cannot win choose(). A forced exit from lane 0
        # can still use this row. Keep those checks and every logged diagnosis.
        if not full_diagnostics and origin != 0 and jl <= 0.0:
            row[REASON] = SKIPPED_NONPOSITIVE
            return
        extra = PERIOD - tick % PERIOD + GREEN * HZ
        cont = branch(s, tick, i, d, False, extra, False, 0, -1, False)
        last = max(int(cont[3][i, CENTER]) + 1, int(cont[3][i, CLEAR])) + 1
        if last > N and n >= 0:
            # The unchanged scene and long horizon are identical for every
            # candidate of this tick. Only the target follower needs this trace.
            if len(keep) == 1:
                keep.append(rollout(s, tick, extra, -1, -1, False))
            q = keep[1]
    peak = base = ib = 0.0
    if n >= 0:
        ib = max(0.0, (before[n] - inst[1][1, n]) / DT)
        for k in range(1, min(len(cont[1]), last + 1)):
            peak = max(peak, (cont[1][k - 1, n] - cont[1][k, n]) / DT)
            if k < len(q[1]):
                base = max(base, (q[1][k - 1, n] - q[1][k, n]) / DT)
    row[PEAK], row[BASE_PEAK], row[INST_B] = peak, base, ib
    row[INST_OK], row[PEAK_OK] = int(ib <= B_SAFE + EPS), int(peak <= B_SAFE + EPS)
    if not row[BOUND]:
        row[REASON] = 1
    elif not row[SECURE]:
        row[REASON] = 2
    elif not row[INST_OK]:
        row[REASON] = 3
    elif not row[PEAK_OK]:
        row[REASON] = 4
    else:
        row[REASON], row[CONFIRM] = verify_safety(s, cont, i, d, n, ln, o, lo)


@njit(cache=True)
def choose(rows, col):
    best = -1
    score = 0.0
    tie = False
    for d in range(3):
        if rows[d, VALID] == 1 and rows[d, col] > 0:
            val = rows[d, col]
            if best >= 0 and abs(val - score) <= 1e-10 * max(1.0, val, score):
                tie = True
            elif val > score:
                best, score, tie = d, val, False
    return -1 if tie else best


@njit(cache=True)
def evaluate(s, tick, shared, full_diagnostics=True):
    """All intentions are computed before any manager reserves a gap."""
    q = rollout(s, tick, N, -1, -1, False)
    keep = [q]  # tick-local, never reused after a TraCI update
    scores = np.full((len(s), 3, NCOL), np.nan)
    choices = np.full((len(s), 3), -1, np.int32)
    for i in range(len(s)):
        if s[i, KIND] != CAV or s[i, SRC] != s[i, DST] or s[i, X] >= CUTOFF:
            continue
        for d in range(3):
            if abs(int(s[i, SRC]) - d) == 1 and (d != 0 or shared):
                driver(s, tick, keep, i, d, scores[i, d], full_diagnostics)
        choices[i, 0] = choose(scores[i], J0)
        choices[i, 1] = choose(scores[i], JH)
        choices[i, 2] = choose(scores[i], JL)
    return q, scores, choices
