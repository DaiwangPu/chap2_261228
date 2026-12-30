"""Two-stage predictions for C. Only occupied lane 0 survives the lateral phase."""
import math
from dataclasses import dataclass

import numpy as np
from numba import njit

from config import (
    BUS_V, BUS_X, BUS, CAV, EPS, EXIT, ARRIVAL_EPS, GAP, HZ, LENGTH, LINE, MAX_FORECAST, N, STOP_TICKS,
)
from . import mobil as m
from .physics import (
    ACC_MODE, BAD, CENTER, CLEAR, DST, INSERT, KIND, SPEED, SRC, WAIT, X, YELLOW_RISK,
    acc_mode, rollout,
)
from .priority import assess, deadline, make_reference


@njit(cache=True)
def _tail_state(s, xx, vv, masks, keep):
    """Recover the ACC hysteresis bit using both occupied lanes. Replaying gaps
    avoids resetting a CAV to cruise mode at the join of the two predictions."""
    out = np.zeros((len(keep), ACC_MODE + 1))
    for z in range(len(keep)):
        i = keep[z]
        out[z, X] = xx[-1, i]
        out[z, SPEED] = vv[-1, i]
        out[z, KIND] = s[i, KIND]
        if s[i, KIND] != CAV:
            continue
        mode = int(s[i, ACC_MODE])
        for k in range(len(xx)-1):
            gap = np.inf
            for j in range(len(s)):
                if (masks[k, i] & masks[k, j]) and xx[k, j] > xx[k, i]:
                    gap = min(gap, xx[k, j] - LENGTH[int(s[j, KIND])] - xx[k, i] - GAP)
            if gap < np.inf:
                mode = acc_mode(gap, mode)
        out[z, ACC_MODE] = mode
    return out


@dataclass
class Forecast:
    risks: dict
    clear: float = math.inf
    conflict: bool = False
    unsafe: str = ""
    applicant_cross: float = math.inf
    applicant_uncertain: bool = True


def _crossing(i, tick, span, short, keep, tail):
    """Absolute J2 time, including a crossing in the compact bus-lane tail."""
    if math.isfinite(short[4][i]):
        return tick / HZ + short[4][i], short[3][i, YELLOW_RISK] >= 0
    if tail is not None:
        j = int(np.searchsorted(keep, i))
        if j < len(keep) and keep[j] == i and math.isfinite(tail[4][j]):
            uncertain = short[3][i, YELLOW_RISK] >= 0 or tail[3][j, YELLOW_RISK] >= 0
            return (tick + span) / HZ + tail[4][j], bool(uncertain)
    return math.inf, True


def _ahead(k, x_bus, s, span, short, keep, tail):
    """The sample at green onset precedes the first green acceleration."""
    if 0 <= k <= span:
        x, masks, kinds = short[0][k], short[2][k], s[:, KIND]
    elif tail is not None and 0 < k-span < len(tail[0]):
        x, masks, kinds = tail[0][k-span], tail[2][k-span], s[keep, KIND]
    else:
        return -1
    return int(np.count_nonzero(((masks & 1) != 0) & (kinds == CAV) & (x >= x_bus) & (x < LINE)))


class LocalFrame:
    """One immutable pre-command snapshot. K and its risk checks are shared
    by all applicants of this tick. No successful permit survives an update."""
    def __init__(self, tick, ids, s, q, refs, counts, buses, next_entry=None):
        self.tick, self.ids, self.s, self.short = tick, ids, s, q
        self.real = {i: refs[ids[i]] for i in buses}
        self.counts = counts
        self.next_entry = tick if next_entry is None else next_entry
        self.keep = None
        self.virtual = None

    def hold(self):
        if self.keep is None:
            self.keep = self.project(self.s, self.real, "K", short=self.short)
        return self.keep

    def hypothetical(self):
        if self.virtual is None:
            row = np.zeros(self.s.shape[1])
            row[:8] = BUS_X, BUS_V, BUS, 0, 0, 0, 0, -1-(self.next_entry-self.tick)
            augmented = np.vstack((self.s, row))
            ref = make_reference(self.next_entry, BUS_X, BUS_V, self.real.values(), True)
            affected = {len(self.s): ref}
            self.virtual = augmented, affected, self.project(augmented, affected, "V")
        return self.virtual

    def project(self, s, refs, kind, i=-1, d=0, *, slow=False, short=None, row=None):
        """Re-use the original motion model. Stop the compact part at the
        latest protected service limit, never when the last ordinary car exits."""
        self.counts["project_" + kind] += 1
        tick = self.tick
        due = math.ceil(max(deadline(b) for b in refs.values()) * HZ - EPS) - tick
        horizon = min(MAX_FORECAST, max(N, due))
        span = N
        affected = (s[:, SRC] == 0) | (s[:, DST] == 0)
        changing = affected & (s[:, SRC] != s[:, DST])
        if i >= 0:
            affected[i] = changing[i] = True
        # If a vehicle is still straddling lanes in a queue, extend coupling.
        # Never drop its leader in the ordinary lane while it can constrain it.
        while True:
            if short is None:
                if i < 0:
                    short = rollout(s, tick, span, -1, -1, False)
                else:
                    short = m.branch(s, tick, i, d, False, span, slow, int(slow), -1, False)
                self.counts["coupled_cells"] += span * len(s)
            x, v, masks, flags, cross = short
            unfinished = ((flags[:, CLEAR] < 0) | (flags[:, CENTER] < 0)) & changing
            if not unfinished.any() or span >= horizon:
                break
            span = min(horizon, 2 * span)
            short = None
            self.counts["coupled_extensions"] += 1
        if row is not None:
            # The extra ghost is not an observed target-gap neighbour.
            count = len(self.s)
            physical = (x[:, :count], v[:, :count], masks[:, :count], flags[:count], cross[:count])
            ln, n, lo, o = (int(row[h]) for h in (m.LN, m.NEW, m.LO, m.OLD))
            reason, _ = m.verify_safety(self.s, physical, i, d, n, ln, o, lo)
            if reason:
                return Forecast({}, unsafe=m.LABELS[reason])
        conflict = bool(np.any(flags[affected, BAD] >= 0))
        clear = flags[i, CLEAR]/HZ if i >= 0 and flags[i, CLEAR] >= 0 else math.inf
        # An upcoming bus can still be off-road at the split. Retain its
        # scheduled entry and any queue that would block insertion.
        pending = (s[:, WAIT] < 0) & (flags[:, INSERT] < 0)
        keep = np.flatnonzero((((masks[-1] & 1) != 0) & (x[-1] <= EXIT-ARRIVAL_EPS)) | pending)
        tail = None
        if (span < horizon and len(keep) and
                any(not np.isfinite(cross[b]) and b in keep for b in refs)):
            lane = _tail_state(s, x, v, masks, keep)
            if pending.any():
                lane[-1, WAIT] = min(-1, s[-1, WAIT] + span)
            tail = rollout(lane, tick+span, horizon-span, -1, -1, True)
            self.counts["lane_steps"] += len(tail[0])-1
            self.counts["lane_cells"] += (len(tail[0])-1)*len(keep)
            conflict |= bool(np.any(tail[3][:, BAD] >= 0))
        risks = {}
        for b, ref in refs.items():
            bx, bv = x[:, b], v[:, b]
            t = tick/HZ + cross[b]
            bad = flags[b, BAD]
            uncertain = flags[b, YELLOW_RISK] >= 0
            virtual = b == len(self.s)
            insert = int(flags[b, INSERT]) if virtual else 0
            start = max(0, ref.start - tick)
            disjoint = False
            if tail is not None and not math.isfinite(t) and b in keep:
                j = int(np.flatnonzero(keep == b)[0])
                bx = np.concatenate((bx, tail[0][1:, j]))
                bv = np.concatenate((bv, tail[1][1:, j]))
                t = (tick + span)/HZ + tail[4][j]
                uncertain |= tail[3][j, YELLOW_RISK] >= 0
                if bad < 0 and tail[3][j, BAD] >= 0:
                    bad = span + tail[3][j, BAD]
                if virtual and insert < 0 and tail[3][j, INSERT] >= 0:
                    insert = int(span + tail[3][j, INSERT])
                if virtual and span <= start < len(bx):
                    # No sensitivity to the ghost's signal phase when every
                    # loan has already left the road before its arrival.
                    disjoint = bool(np.all(tail[0][start-span, lane[:, KIND] == CAV] > EXIT-ARRIVAL_EPS))
            if virtual:
                insert = insert - start if insert >= 0 else -1
                bad = bad-start if bad >= start else -1
            ahead = -1
            green_k = ref.recovery_tick + STOP_TICKS - tick
            if (ref.recovery_tick >= tick+start and green_k < len(bx) and math.isfinite(t)
                    and t <= deadline(ref) + EPS):
                ahead = _ahead(green_k, bx[green_k], s, span, short, keep, tail)
            risks[b] = assess(tick+start, ref, bx[start:], bv[start:], t, insert, uncertain,
                              bad, due > MAX_FORECAST, disjoint, ahead)
        out = Forecast(risks, clear, conflict)
        if i >= 0 and d == 0 and any(r.recovery is not None for r in risks.values()):
            out.applicant_cross, out.applicant_uncertain = _crossing(i, tick, span, short, keep, tail)
        return out
