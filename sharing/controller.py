"""One-step manager. No TraCI import and no access to the demand file."""
from dataclasses import dataclass, field

import numpy as np

from . import mobil as m
from config import BUS, CAV, FIXED_D, GREEN, HZ, LENGTH, LINE, PERIOD, REVIEW_TICKS, YELLOW
from .physics import DST, KIND, SPEED, SRC, X, inside
from .policy import SharedPolicy
from .priority import rear_bus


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
                         (group == "C" and action.reason == "regular")))
    if action.reason == "clear":
        bus = action.evidence.get("bus")
        return (group != "A" and s[i, SRC] == 0 and d == 1 and bus in ids
                and s[ids.index(bus), KIND] == BUS and s[ids.index(bus), X] < s[i, X])
    return choices[i, 2] == d


class Manager:
    def __init__(self, group, log):
        self.group, self.log = group, log
        self.requests = {}
        self.unions = {}
        self.sequence = 0
        self.intent = {}
        self.dynamic = SharedPolicy(log) if group == "C" else None
        self.fixed_since = {}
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

    def choose_actions(self, ids, s, tick, refs, scores, wishes, event, live_clear, q):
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
        if self.dynamic is not None:
            self.dynamic.step(ids, s, tick, refs, q, scores, check, add, actions, live_clear,
                              self.requests, self.close_request)
            return actions
        self._fixed(s, ids, tick, check, add, live_clear, actions)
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
                else:
                    answer = "fixed" if gap > FIXED_D else "distance"
            row = scores[i, 0]
            self.log("requests", tick=tick, id=vid, application=app, since=since,
                     x=s[i, X], v=s[i, SPEED], gap=gap, rear=ids[b] if b >= 0 else "",
                     fixed_ok=int(gap > FIXED_D), leader=gap_ids(ids,row)[0], follower_gap=gap_ids(ids,row)[1],
                     safe=m.LABELS[int(row[m.REASON])],
                     j0=row[m.J0], jh=row[m.JH], jl=row[m.JL], result=answer, **info)
            if answer == "fixed":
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
