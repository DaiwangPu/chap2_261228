"""Fast admission ordering for C. A score cannot authorize or veto a lane change."""
import math

import numpy as np
from numba import njit

from config import (ACCEL, BUS, CYCLE, DELAY_MAX, DT, EPS, GREEN, HZ, LINE, MAX_SPEED,
                    PERIOD, RANK_BUS_WINDOW, RANK_HEADWAYS_S, RANK_START_S, RESERVE)
from .physics import DST, KIND, SPEED, X

# Feasible leader/follower pairs in the ordinary and shared lanes.
_PAIR = np.array([[0, 1, -1], [2, 3, 4], [-1, 5, 6]], dtype=np.int64)
_GAPS = np.asarray(RANK_HEADWAYS_S, dtype=np.float64)
_START = np.asarray(RANK_START_S, dtype=np.float64)
EARLY, LATE, NET, OWN, SOURCE, TARGET, KEEP, ENTER, EXCESS = range(9)


@njit(cache=True)
def free_time(x, speed, kind):
    """Earliest unimpeded arrival in seconds, with a class acceleration and speed cap."""
    dist = max(0., LINE - x)
    cap, accel = MAX_SPEED[kind], ACCEL[kind]
    v = min(cap, max(0., speed))
    up = (cap - v) / accel
    to_cap = (cap + v) * up / 2.
    if dist <= to_cap:
        return (math.sqrt(v*v + 2.*accel*dist) - v) / accel
    return up + (dist - to_cap) / cap


@njit(cache=True)
def release(arrival, kind, prev_time, prev_kind, count):
    """Forecast one crossing. A new green resets the departure sequence."""
    start = math.floor(arrival / CYCLE) * CYCLE
    if count > 0:
        start = max(start, math.floor(prev_time / CYCLE) * CYCLE)
    if count == 0 or prev_time < start:
        eta, pos = max(arrival, start + _START[kind]), 1
    else:
        col = _PAIR[prev_kind, kind]
        if col < 0:
            raise ValueError("Unexpected bus/HDV pair in a shared queue")
        gap = _GAPS[min(count-1, len(_GAPS)-1), col]
        eta, pos = max(arrival, prev_time + gap), count + 1
    # No new capacity is reserved in yellow or red. All calibrated start
    # offsets are shorter than the nominal green of the study corridor.
    if eta >= start + GREEN - EPS:
        return start + CYCLE + _START[kind], 1
    return eta, pos


@njit(cache=True)
def bus_excess(keep, enter):
    """Only a FIFO estimate. The independent per-service reference remains binding."""
    slack = min(DELAY_MAX, max(0., GREEN - keep % CYCLE - RESERVE))
    return max(0., enter - keep - slack)


@njit(cache=True)
def _scores(s, tick, candidates, observed):
    n = len(s)
    order = np.argsort(-s[:, X], kind="mergesort")
    # Count each vehicle once in the lane it is committed to. Exclude E2.
    lane = s[:, DST].astype(np.int64)
    kind = s[:, KIND].astype(np.int64)
    arrivals = np.empty(n)
    for i in range(n):
        if lane[i] > 1 or s[i, X] >= LINE:
            lane[i] = -1
        else:
            arrivals[i] = tick/HZ + free_time(s[i, X], s[i, SPEED], kind[i])
    base = np.empty(n)
    result = np.zeros((len(candidates), EXCESS+1))
    # A single baseline and two interacting FIFO queues per candidate.
    # Unchanged vehicles cancel in the difference. Buses occupy service
    # positions, but their seconds and cycles are never social benefits.
    for trial in range(-1, len(candidates)):
        moving = -1 if trial == -1 else candidates[trial]
        seen = observed.copy()
        for i in order:
            if lane[i] < 0:
                continue
            d = 0 if i == moving else lane[i]
            t, pos = release(arrivals[i], kind[i], seen[d, 0], int(seen[d, 1]), int(seen[d, 2]))
            seen[d, 0], seen[d, 1], seen[d, 2] = t, kind[i], pos
            if trial == -1:
                base[i] = t
            elif kind[i] == BUS:
                # Any in-service bus can be delayed by a changed discharge order.
                # Do not charge this as a social cost or veto an applicant here.
                result[trial, EXCESS] = max(result[trial, EXCESS], bus_excess(base[i], t))
            else:
                change = base[i] - t
                shift = math.floor(base[i]/CYCLE) - math.floor(t/CYCLE)
                result[trial, EARLY] += int(shift > 0)
                result[trial, LATE] += int(shift < 0)
                if i == moving:
                    result[trial, KEEP] = base[i]
                    result[trial, ENTER] = t
                    result[trial, OWN] = change
                else:
                    result[trial, SOURCE if lane[i] == 1 else TARGET] += change
        if trial >= 0:
            result[trial, NET] = result[trial, OWN] + result[trial, SOURCE] + result[trial, TARGET]
    return result


def prioritize(items, waiting, regular, values=None):
    """Keep the periodic longest-unreviewed turn and its original tie breaks."""
    if values is None:
        result = sorted(items)
    else:
        def key(item):
            score = values[item[3]]
            # Round only the summed seconds to suppress cancellation noise.
            deferred = RANK_BUS_WINDOW and score[EXCESS] > EPS
            return deferred, -score[EARLY], -round(float(score[NET]), 7), *item[:3]
        result = sorted(items, key=key)
    if regular and len(result) > 1:
        first = min(result, key=lambda a: (waiting.get(a[2], (a[1],))[0], a[:3]))
        result.remove(first)
        result.insert(0, first)
    return result


class SignalRanking:
    """Only post-step observations, signal settings and a fixed discharge table."""
    def __init__(self):
        self.observed = np.zeros((2, 3))
        self.passed = set()
        self.cycle = -1

    def observe(self, tick, ids, s):
        cycle = tick // PERIOD
        if cycle != self.cycle:
            self.cycle = cycle
            self.observed.fill(0.)
            self.passed.clear()
        if tick % PERIOD >= GREEN * HZ:
            return
        for j in np.flatnonzero((s[:, X] >= LINE) & (s[:, DST] <= 1)):
            vid = ids[j]
            if vid in self.passed:
                continue
            self.passed.add(vid)
            # Interpolate over the movement that just completed. Do not count
            # an earlier-cycle vehicle already downstream at the cycle boundary.
            v = s[j, SPEED]
            if v <= 0. or tick % PERIOD == 0:
                continue
            elapsed = (s[j, X] - LINE) / v
            if elapsed > DT + EPS:
                continue
            row = self.observed[int(s[j, DST])]
            row[0], row[1], row[2] = tick/HZ - elapsed, s[j, KIND], row[2] + 1.

    def order(self, tick, s, ready, waiting, regular, log):
        indices = np.array([a[3] for a in ready], dtype=np.int64)
        values = dict(zip(indices, _scores(s, tick, indices, self.observed), strict=True))
        old = prioritize(ready, waiting, regular)
        ranks = {a[3]: j for j, a in enumerate(old, 1)}
        ranked = prioritize(ready, waiting, regular, values)
        for position, (neg, since, vid, i, _, app) in enumerate(ranked, 1):
            log.rank(tick, vid, app, since, len(ready), ranks[i], position, int(regular and position == 1),
                     -neg, *values[i])
        return ranked
