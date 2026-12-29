"""One-step manager. No TraCI import and no access to the demand file."""
import math
from dataclasses import dataclass, field

import numpy as np

from . import mobil as m
from config import (
    BUFFER, BUS, BUS_V, BUS_X, CAV, EPS, FIXED_D, GAIN_HIGH, GAIN_SELF, LENGTH,
    GREEN, HZ, LINE, MAX_FORECAST, PERIOD, YELLOW,
    DEFER_S, DEFER_TICKS, REVIEW_TICKS, THAW_CHECKS,
)
from .physics import (
    BAD, CLEAR, DST, KIND, SPEED, SRC, X, inside, rollout, wait_road,
)
from .priority import (
    assess, fill_candidate, gain_rule, improvement, make_reference, net_gain, rear_bus,
)


@dataclass(frozen=True)
class Action:
    idx: int
    target: int
    reason: str
    intent: int
    tick: int
    gap: tuple
    application: str = ""
    since: int = -1
    evidence: dict = field(default_factory=dict)
    vehicle: str = ""


def gap_ids(ids, row):
    return tuple(ids[int(row[h])] if row[h] >= 0 else "" for h in (m.LN, m.NEW))


def valid_actuation(action, s, ids, tick, scores, choices, group):
    i, d = action.idx, action.target
    if (action.vehicle != ids[i] or action.tick != tick or s[i, KIND] != CAV or s[i, SRC] != s[i, DST] or
            abs(s[i, SRC] - d) != 1 or not inside(s[i, X], s[i, SPEED], 0)):
        return False
    row = scores[i, d]
    if row[m.REASON] != 0 or action.gap != gap_ids(ids, row):
        return False
    if d == 0:
        return bool(group != "A" and action.application and s[i, SRC] == 1
                    and choices[i, 2] == 0 and action.intent == 0
                    and ((group == "B" and action.reason == "fixed") or
                         (group == "C" and action.reason in ("regular", "fill"))))
    if action.reason == "clear":
        bus = action.evidence.get("bus")
        return (group != "A" and s[i, SRC] == 0 and d == 1 and bus in ids
                and s[ids.index(bus), KIND] == BUS and s[ids.index(bus), X] < s[i, X])
    return choices[i, 2] == d


def evidence(r, names):
    return dict(bus_check=r.reason, last=names[r.last_car] if r.last_car >= 0 else "",
                required_h=r.headway, slack=r.slack, pred_bus_cross=r.cross, lag=r.lag,
                pred_bus_stops=r.stops, delay=r.delay, insert_wait=r.insert / HZ,
                interference=r.interference)


class DynamicFrame:
    """Lazy K, I and O rollouts. All arrays are from this tick, never carried forward."""
    def __init__(self, s, ids, tick, refs):
        self.s, self.ids, self.tick = s, ids, tick
        self.real = {i: refs[vid] for i, vid in enumerate(ids)
                     if s[i, KIND] == BUS and s[i, X] < LINE}
        self.k = None
        self.ghost = None
        self.risks = {}

    def hold(self):
        if self.k is None:
            self.k = rollout(self.s, self.tick, MAX_FORECAST, -1, -1, True)
            self.risks = {b: assess(self.s, self.tick, self.k, b, ref)
                          for b, ref in self.real.items()}
        return self.k

    def hypothetical(self):
        if self.ghost is None:
            ghost = np.zeros(self.s.shape[1])
            ghost[:8] = BUS_X, BUS_V, BUS, 0, 0, 0, 0, -1
            s = np.vstack((self.s, ghost))
            ref = make_reference(self.tick, BUS_X, BUS_V, self.real.values(), True)
            k = rollout(s, self.tick, MAX_FORECAST, -1, -1, True)
            self.ghost = (s, k, {len(s) - 1: ref})
        return self.ghost

    def consider(self, i, frozen):
        affected = {b: ref for b, ref in self.real.items() if self.s[b, X] < self.s[i, X]}
        info = {}
        if affected:
            s, k = self.s, self.hold()
            names = self.ids
        else:
            s, k, affected = self.hypothetical()
            names = self.ids + ("virtual",)
        for b, ref in affected.items():
            check = self.risks[b] if b in self.risks else assess(s, self.tick, k, b, ref)
            info.update(bus=names[b], ref_cross=ref.cross, **evidence(check, names))
            if not check.ok or names[b] in frozen:
                return "K_" + (check.reason if not check.ok else "recovery"), info
        if not np.isfinite(k[4]).all():
            return "K_incomplete", info
        if np.any(k[3][:, BAD] >= 0):
            return "K_conflict", info
        trial = m.branch(s, self.tick, i, 0, False, MAX_FORECAST, False, 0, -1, True)
        for slow in (False, True):
            run = m.branch(s, self.tick, i, 0, False, MAX_FORECAST, True, 1, -1, True) if slow else trial
            if not np.isfinite(run[4]).all():
                return "I_incomplete", info
            if np.any(run[3][:, BAD] >= 0):
                return "slow_conflict" if slow else "I_conflict", info
            # The slow limit includes a one-tick start allowance. Verify the
            # physical gap again without treating the virtual bus as a real car.
            if slow:
                lo, o = m.neighbours(k[0][0], k[2][0], i, 1)
                ln, n = m.neighbours(k[0][0], k[2][0], i, 0)
                reason, _ = m.verify_safety(s, run, i, 0, n, ln, o, lo)
                if reason:
                    return "I_slow_" + m.LABELS[reason], info
            for b, ref in affected.items():
                r = assess(s, self.tick, run, b, ref)
                if not slow or not r.ok:
                    info.update(bus=names[b], ref_cross=ref.cross, **evidence(r, names))
                if not r.ok:
                    return ("slow_" if slow else "I_") + r.reason, info
            if not slow:
                gain = net_gain(s, k, trial, i)
                if gain is None:
                    return "I_incomplete", info
                own, total, lanes = gain
                info.update(own=own, total=total, lane0=lanes[0], lane1=lanes[1], lane2=lanes[2],
                            pred_cross=self.tick/HZ + trial[4][i], keep_cross=self.tick/HZ + k[4][i],
                            pred_clear=self.tick/HZ + trial[3][i, CLEAR]/HZ)
                if gain_rule(own, total, True) == "low_gain":
                    return "low_gain", info
        fill = fill_candidate(s, self.tick, k, trial, run, i)
        if fill:
            j, cycle, eta, margin, previous, after = fill
            info.update(follower=names[j], cycle=cycle, eta=eta, margin=margin,
                        k_follow=previous, i_follow=after,
                        only_fill=int(own < GAIN_SELF - EPS or total < GAIN_HIGH - EPS))
        return gain_rule(own, total, fill is not None), info

    def useful(self, i, b, row, wait):
        """Return a usable O result or a named failure, for the same middle-lane gap."""
        s = self.s
        if not inside(s[i, X], s[i, SPEED], wait):
            return None, "boundary"
        ln, n, lo, o = (int(row[h]) for h in (m.LN, m.NEW, m.LO, m.OLD))
        if wait >= len(self.k[0]):
            return None, "outside_forecast"
        if wait and m.neighbours(self.k[0][wait], self.k[2][wait], i, 1) != (ln, n):
            return None, "gap_changed"
        later = 0
        for slow in (False, True):
            run = m.branch(s, self.tick, i, 1, False, MAX_FORECAST, slow, wait + int(slow), -1, True)
            code, _ = m.verify_safety(s, run, i, 1, n, ln, o, lo)
            if code or np.any(run[3][:, BAD] >= 0):
                return None, m.LABELS[code] if code else "incomplete"
            later = max(later, int(run[3][i, CLEAR]))
            for j, ref in self.real.items():
                r = assess(s, self.tick, run, j, ref)
                prev = self.risks[j]
                if r.reason == "incomplete":
                    return None, "incomplete"
                if j == b:
                    if not improvement(r, prev):
                        return None, "no_improvement"
                    if not slow:
                        best = r
                elif ((prev.ok and not r.ok) or r.missed > prev.missed or
                      max(0.0, r.delay) > max(0.0, prev.delay) + EPS):
                    return None, "other_bus"
        return (best, later/HZ), "ok"


class Manager:
    def __init__(self, group, log):
        self.group, self.log = group, log
        self.requests = {}
        self.unions = {}
        self.sequence = 0
        self.intent = {}
        self.frozen = {}
        self.risk_since = {}
        self.fixed_since = {}
        self.deferred = {}
        self.next_eval = 0
        self.last_gaps = {}
        self.exhausted = set()

    def close_request(self, vid, tick, reason):
        if vid in self.requests:
            app, since = self.requests.pop(vid)
            self.log("applications", application=app, id=vid, start=since, end=tick, result=reason)

    def finish(self, tick):
        for vid in list(self.requests):
            self.close_request(vid, tick, "end")
        for vid, (start, old, new) in self.unions.items():
            self.log("union", id=vid, start=start, end=tick, classic=old, improved=new)
        self.unions.clear()

    def _update_requests(self, ids, s, tick, choices, scores):
        fresh = False
        active, union, intents, gaps = set(), set(), {}, {}
        exhausted = set()
        for raw in np.flatnonzero((choices[:, 2] >= 0) | (choices[:, 0] >= 0)):
            i = int(raw)
            vid = ids[i]
            d = int(choices[i, 2])
            if d != -1:
                intents[(vid, d)] = self.intent.get((vid, d), tick)
            if s[i, SRC] != 1:
                continue
            old = int(choices[i, 0] == 0)
            if old or d == 0:
                union.add(vid)
                t, a, b = self.unions.get(vid, (tick, 0, 0))
                self.unions[vid] = (t, max(old, a), max(int(d == 0), b))
            if d != 0:
                continue
            row = scores[i, 0]
            if not row[m.BOUND]:
                exhausted.add(vid)
                if vid in self.exhausted:
                    continue
            active.add(vid)
            if vid not in self.requests:
                self.sequence += 1
                self.requests[vid] = (f"req{self.sequence:07}", tick)
                fresh = True
            fixed_limit = self.group == "B" and rear_bus(s, i)[1] <= FIXED_D
            gaps[vid] = (*gap_ids(ids, row), int(row[m.REASON]), fixed_limit)
            if self.last_gaps.get(vid) != gaps[vid]:
                fresh = True
        for vid in set(self.unions) - union:
            start, a, b = self.unions.pop(vid)
            self.log("union", id=vid, start=start, end=tick, classic=a, improved=b)
        for vid in set(self.requests) - active:
            self.close_request(vid, tick, "withdrawn")
        self.last_gaps, self.intent, self.exhausted = gaps, intents, exhausted
        return fresh

    def choose_actions(self, ids, s, tick, refs, scores, wishes, event, live_clear):
        actions = []
        fresh = self._update_requests(ids, s, tick, wishes, scores)
        id_map = {vid: i for i, vid in enumerate(ids)}
        moving = set(np.flatnonzero(s[:, SRC] != s[:, DST]))
        locked = set(moving)
        regular = tick % REVIEW_TICKS == 0
        signal = tick % PERIOD in (0, GREEN*HZ, (GREEN+YELLOW)*HZ)
        due = regular or event or signal or fresh or tick >= self.next_eval
        if due:
            self.next_eval = tick + REVIEW_TICKS
        frame = DynamicFrame(s, ids, tick, refs)
        def check(i, d):
            row = scores[i, d]
            if row[m.REASON] != 0:
                return m.LABELS[int(row[m.REASON])] if np.isfinite(row[m.REASON]) else "boundary"
            if i in locked or any(int(row[z]) in locked for z in (m.LO, m.LN, m.NEW, m.OLD)):
                return "reserved"
            return "ok"

        def add(i, d, reason, details=None, app=""):
            row = scores[i, d]
            cmd = Action(i, d, reason, int(wishes[i, 2]), tick, gap_ids(ids, row), app,
                         self.intent.get((ids[i], d), -1), details or {}, ids[i])
            actions.append(cmd)
            locked.add(i)
            for j in (m.LO, m.LN, m.NEW, m.OLD):
                if row[j] >= 0:
                    locked.add(int(row[j]))

        # Voluntary returns first. Never ask for a gain or a permit to leave lane 0.
        for i in sorted(np.flatnonzero(wishes[:, 2] >= 1),
                        key=lambda j: (s[j, SRC] != 0, -s[j, X], ids[j])):
            d = int(wishes[i, 2])
            if check(i, d) == "ok":
                add(int(i), d, "return" if s[i, SRC] == 0 else "ordinary")
        if self.group == "A":
            return actions
        if self.group == "B":
            self._fixed(s, ids, tick, check, add, live_clear, actions)
        elif frame.real and due:
            self._dynamic(frame, scores, check, add, live_clear, regular, actions)
        if not due or not self.requests:
            return actions
        order = sorted(self.requests, key=lambda v: (-s[id_map[v], X], self.requests[v][1], v))
        for vid in order:
            i = id_map[vid]
            app, since = self.requests[vid]
            answer = check(i, 0)
            info = {}
            b, gap = rear_bus(s, i)
            if answer == "ok":
                # No permission depends on the unobserved success of a command
                # from this tick. Retry independent applications at the next frame.
                if actions:
                    answer = "pending_tick"
                    self.next_eval = tick + 1
                elif self.group == "B":
                    answer = "fixed" if gap > FIXED_D else "distance"
                else:
                    answer, info = frame.consider(i, self.frozen)
            row = scores[i, 0]
            self.log("requests", tick=tick, id=vid, application=app, since=since,
                     x=s[i, X], v=s[i, SPEED], gap=gap, rear=ids[b] if b >= 0 else "",
                     fixed_ok=int(gap > FIXED_D), leader=gap_ids(ids,row)[0], follower_gap=gap_ids(ids,row)[1],
                     safe=m.LABELS[int(row[m.REASON])],
                     j0=row[m.J0], jh=row[m.JH], jl=row[m.JL], result=answer, **info)
            if answer in ("regular", "fill", "fixed"):
                add(i, 0, answer, info, app)
                self.close_request(vid, tick, "granted")
            elif answer == "boundary":
                self.close_request(vid, tick, "boundary")
        return actions

    def _fixed(self, s, ids, tick, check, add, live_clear, actions):
        active = {}
        candidates = []
        for j in np.flatnonzero((s[:, KIND] == CAV) & (s[:, SRC] == 0) & (s[:, DST] == 0)
                                & (s[:, X] < LINE)):
            i = int(j)
            b, gap = rear_bus(s, i)
            if gap > FIXED_D:
                continue
            key = (ids[b], ids[i])
            first = self.fixed_since.get(key, tick)
            active[key] = first
            status = check(i, 1)
            if any(a.idx == i for a in actions):
                status = "voluntary"
            if status == "ok" and not live_clear:
                candidates.append((first, gap, ids[i], i, b))
            if tick == first or tick % REVIEW_TICKS == 0:
                self.log("clearance", tick=tick, id=ids[i], bus=ids[b], since=first,
                         x=s[i, X], gap=gap, result=status if not live_clear else "pending")
        self.fixed_since = active
        if candidates:
            since, gap, vid, i, b = min(candidates)
            add(i, 1, "clear", dict(bus=ids[b], since=since))
            self.log("clearance", tick=tick, id=vid, bus=ids[b], since=since,
                     x=s[i, X], gap=gap, result="send")

    def _dynamic(self, frame, scores, check, add, live_clear, regular, actions):
        s, ids, tick = frame.s, frame.ids, frame.tick
        frame.hold()
        active = set()
        urgent = []
        for b, r in frame.risks.items():
            vid = ids[b]
            if not r.ok:
                self.frozen[vid] = 0
            elif vid in self.frozen and regular:
                self.frozen[vid] += 1
                if self.frozen[vid] >= THAW_CHECKS:
                    del self.frozen[vid]
            if regular or not r.ok:
                self.log("protection", tick=tick, bus=vid, ref_cross=frame.real[b].cross,
                         frozen=int(vid in self.frozen), **evidence(r, ids))
            if (math.isfinite(r.interference) and r.reason not in ("incomplete", "uncertain_green")
                    and not r.ok):
                urgent.append((r.interference, vid, b))
        affected = {vid for _, vid, _ in urgent}
        self.risk_since = {v: self.risk_since.get(v, tick) for v in affected}
        if not urgent:
            self.deferred.clear()
            return
        self.next_eval = tick + 1
        if live_clear:
            return
        for when, bus, b in sorted(urgent):
            options = []
            for raw in np.flatnonzero((s[:, KIND] == CAV) & (s[:, SRC] == 0) & (s[:, DST] == 0)
                                      & (s[:, X] > s[b, X]) & (s[:, X] < LINE)):
                i = int(raw)
                key = (bus, ids[i])
                active.add(key)
                gap = s[i, X] - LENGTH[CAV] - s[b, X]
                status = check(i, 1)
                if any(a.idx == i for a in actions):
                    status = "voluntary"
                detail = dict(interference=when)
                if status == "ok" and actions:
                    status = "pending_tick"
                if status == "ok":
                    now, status = frame.useful(i, b, scores[i, 1], 0)
                    if now:
                        risk, duration = now
                        road = wait_road(s[i, X], s[i, SPEED])
                        slack = min(when - duration, road) - BUFFER
                        deadline = self.deferred.get(key)
                        status = "immediate"
                        if slack > DEFER_S and (deadline is None or deadline > tick):
                            later, cause = frame.useful(i, b, scores[i, 1], DEFER_TICKS)
                            if later:
                                deadline = self.deferred.setdefault(key, tick + DEFER_TICKS)
                                status = "defer"
                            else:
                                status = "use_gap"
                            detail["later"] = cause
                        elif deadline is not None and deadline <= tick:
                            status = "due"
                        detail.update(clear_s=duration, road_s=road, margin=slack,
                                      deadline=deadline, pred_bus_cross=risk.cross,
                                      pred_bus_stops=risk.stops, lag=risk.lag,
                                      pred_clear=tick/HZ + duration)
                        if status != "defer":
                            options.append((slack, gap, ids[i], i, dict(bus=bus, since=self.risk_since[bus], **detail)))
                self.log("clearance", tick=tick, id=ids[i], bus=bus, since=self.risk_since[bus], x=s[i, X],
                         gap=gap, result=status, **detail)
            if options:
                _, gap, vid, i, details = min(options)
                add(i, 1, "clear", details)
                self.log("clearance", tick=tick, id=vid, result="send", gap=gap, x=s[i, X], **details)
                break
        self.deferred = {key: val for key, val in self.deferred.items() if key in active}
