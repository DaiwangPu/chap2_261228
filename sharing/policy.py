"""C policy. Signal-aware social ranking, per-service guard, event-driven retries."""
import math

import numpy as np

from config import (
    BUFFER, BUS, CANDIDATES, CAV, CYCLE, DT, EPS, GREEN, H, HEADWAY_TICKS, HZ, LAG_MARGIN_S, LAG_MAX,
    LENGTH, LINE,
    PERIOD, RECOVERY_GREEN_STEPS, REVIEW_TICKS, THAW_CHECKS, TIME_RANKING, YELLOW,
)
from . import mobil as m
from .local import LocalFrame
from .physics import DST, KIND, SPEED, SRC, X, inside, wait_road
from .priority import rear_bus
from .ranking import SignalRanking, prioritize


def local_gain(s, row):
    """Net additional metres of the CAV and distinct social followers."""
    gain = row[m.AI]
    for index, value in ((m.NEW, m.AN), (m.OLD, m.AO)):
        j = int(row[index])
        if j >= 0 and s[j, KIND] != BUS:
            # MOBIL already sets AO=0 if the old and new followers coincide.
            gain += row[value]
    return float(gain) * H * (H + DT) / 2


def previous_green(trial, ref):
    """The applicant must leave before the bus's release, with no yellow capacity."""
    t = trial.applicant_cross
    return (not trial.applicant_uncertain and math.isfinite(t) and 0 <= t < ref.cycle * CYCLE
            and t % CYCLE < GREEN - EPS
            and t % CYCLE <= GREEN - RECOVERY_GREEN_STEPS * DT + EPS)


def recovery_details(ref, b, normal, slow):
    """Record a pair of proofs only when the red-light exception is needed."""
    n, s = normal.risks[b], slow.risks[b]
    used = bool(ref.events) and max(n.lag, s.lag) > LAG_MAX + EPS
    result = dict(recovery=int(used), recovery_tick=ref.recovery_tick if used else -1)
    for name, trial in (("normal", normal), ("slow", slow)):
        r = trial.risks[b].recovery if used else None
        values = (trial.applicant_cross, r.position_error, r.max_speed, r.late_lag, r.cav_ahead) if used else (-1,) * 5
        result.update({name + "_" + key: value for key, value in zip(
            ("cav_cross", "stop_error", "stop_speed", "late_lag", "cav_ahead"), values)})
    return result


def consider(frame, i, row, frozen):
    ids = frame.ids
    affected = {b: ref for b, ref in frame.real.items() if frame.s[b, X] < frame.s[i, X]}
    if affected:
        s, k = frame.s, frame.hold()
    else:
        s, affected, k = frame.hypothetical()
        ids += ("virtual",)
    info = {}
    for b, ref in affected.items():
        risk = k.risks[b]
        info = risk.evidence(ids[b], ref)
        info.update(hold_bus_cross=risk.cross, remaining=risk.slack)
        if not risk.ok or ids[b] in frozen:
            return "K_" + (risk.reason if not risk.ok else "recovery"), info
    if k.conflict:
        return "K_conflict", info
    # Keep one fixed deadline per bus. A larger lag in either scenario
    # requires the extra time margin in BOTH predictions for that bus.
    normal = None
    supplemented = False
    # Only a trial that passes normal operation gets a slow-response check.
    for slow in (False, True):
        stage = "slow" if slow else "I"
        forecast = frame.project(s, affected, stage, i, 0, slow=slow, row=row if slow else None)
        if forecast.unsafe:
            return stage + "_" + forecast.unsafe, info
        if not slow:
            primary = forecast
            normal = forecast.risks
        for b, ref in affected.items():
            risk = forecast.risks[b]
            base = k.risks[b]
            delta = max(0., risk.cross - base.cross)
            if not risk.ok or delta > base.slack + EPS or risk.slack < info.get("trial_slack", math.inf):
                info.update(risk.evidence(ids[b], ref))
                info.update(hold_bus_cross=base.cross, remaining=base.slack,
                            marginal=delta, trial_slack=risk.slack, scenario=stage)
            if not risk.ok:
                return stage + "_" + risk.reason, info
            if delta > base.slack + EPS:
                return stage + "_budget", info
            if max(normal[b].lag, risk.lag) > LAG_MAX + EPS:
                if min(normal[b].slack, risk.slack) < LAG_MARGIN_S - EPS:
                    return stage + "_lag_margin", info
                if ref.events:
                    # A larger peak in just one branch requires both branches
                    # to prove queue recovery and an unambiguous earlier green.
                    for trial in ((primary, forecast) if slow else (primary,)):
                        proof = trial.risks[b].recovery
                        if proof is None or not proof.ok:
                            return stage + "_not_restored", info
                        if not previous_green(trial, ref):
                            return stage + "_no_prior_green", info
                if not supplemented and local_gain(frame.s, row) <= 0.:
                    return stage + "_lag_gain", info
                supplemented = True
        if forecast.conflict:
            return stage + "_conflict", info
        if not slow:
            info["pred_clear"] = frame.tick/HZ + forecast.clear
    info["supplemented"] = int(supplemented)
    # Only accepted trials are expanded to a row per affected bus. Do not
    # infer the binding service just from the last request diagnostic.
    info["_checks"] = [
        dict(bus=ids[b], entry_tick=ref.start, ref_cross=ref.cross, ref_v_min=ref.v_min,
             ref_stops=len(ref.events), lag_limit=ref.lag_limit, deadline=normal[b].limit,
             hold_cross=k.risks[b].cross, normal_cross=normal[b].cross, slow_cross=risk.cross,
             normal_lag=normal[b].lag, slow_lag=risk.lag, normal_stops=normal[b].stops,
             slow_stops=risk.stops, extended=int(max(normal[b].lag, risk.lag) > LAG_MAX + EPS),
             **recovery_details(ref, b, primary, forecast))
        for b, ref in affected.items() for risk in (forecast.risks[b],)
    ]
    return "regular", info


class DispatchClock:
    """Fixed timetable from the first observation, in observation ticks.

    Before the first bus and while a scheduled bus is missing, withhold new
    loans. A late observation never moves subsequent deadlines. An early or
    duplicated observation invalidates this fixed-headway model for the run.
    """
    def __init__(self):
        self.next_entry = None
        self.valid = True

    def update(self, tick, observed):
        if observed:
            if observed != 1 or (self.next_entry is not None and tick < self.next_entry):
                self.valid = False
            if self.next_entry is None:
                self.next_entry = tick
            self.next_entry += HEADWAY_TICKS
        return self.valid and self.next_entry is not None and tick < self.next_entry


class SharedPolicy:
    """No future demand or experiment A data. Retain refusals, never approvals."""
    def __init__(self, log):
        self.log = log
        self.clock = DispatchClock()
        self.ranking = SignalRanking() if TIME_RANKING else None
        self.waiting = {}
        self.frozen = {}
        self.since = {}
        self.last_state = ()
        self.recheck = 0
        self.tried_exit = {}

    def step(self, ids, s, tick, refs, q, scores, check, add, actions, live_clear, requests, close):
        if self.ranking is not None:
            self.ranking.observe(tick, ids, s)
        positions = {v: i for i, v in enumerate(ids)}
        buses = [int(b) for b in np.flatnonzero((s[:, KIND] == BUS) & (s[:, X] < LINE))]
        seen = sum(refs[ids[b]].start == tick for b in buses)
        on_time = self.clock.update(tick, seen)
        frame = LocalFrame(tick, ids, s, q, refs, self.log.counts, buses, self.clock.next_entry)
        lane = np.flatnonzero((s[:, SRC] == 0) | (s[:, DST] == 0))
        state = tuple((ids[j], int(s[j, SRC]), int(s[j, DST]), bool(s[j, X] < LINE)) for j in lane)
        regular = tick % REVIEW_TICKS == 0
        signal = tick % PERIOD in (0, GREEN*HZ, (GREEN+YELLOW)*HZ)
        changed = state != self.last_state
        self.last_state = state
        present = {ids[b] for b in buses}
        self.frozen = {v: n for v, n in self.frozen.items() if v in present}
        self.since = {v: t for v, t in self.since.items() if v in present}
        # Observe actual headway/lag every step. Long checks only on relevant changes.
        alarm = False
        for b in buses:
            r = refs[ids[b]]
            lag = min(LINE, r.x[min(tick-r.start, len(r.x)-1)]) - s[b, X]
            if lag > r.lag_limit + EPS and ids[b] not in self.frozen:
                alarm = True
                break
        if buses and (regular or signal or changed or alarm or tick >= self.recheck):
            self.recheck = tick + REVIEW_TICKS
            if self.frozen or any(s[j, KIND] == CAV for j in lane):
                self.monitor(frame, scores, check, add, actions, live_clear, regular)
        self.waiting = {v: w for v, w in self.waiting.items() if v in requests}
        if not on_time:
            if requests:
                self.log.counts["calendar_hold_ticks"] += 1
            return
        ready = []
        for vid, (app, since) in list(requests.items()):
            i = positions[vid]
            row = scores[i, 0]
            if not row[m.BOUND]:
                close(vid, tick, "boundary")
                continue
            if check(i, 0) != "ok":
                self.waiting.pop(vid, None)
                continue
            if actions:
                continue
            ln, n = int(row[m.LN]), int(row[m.NEW])
            pair = (ids[ln] if ln >= 0 else "", ids[n] if n >= 0 else "")
            last = self.waiting.get(vid)
            if (last and not (changed or signal) and last[1] == pair
                    and tick < last[0] + REVIEW_TICKS
                    and inside(s[i, X], s[i, SPEED], last[0] + REVIEW_TICKS - tick)):
                continue
            gain = local_gain(s, row)
            ready.append((-gain, since, vid, i, pair, app))
        if not ready:
            return
        if len(ready) > 1:
            if self.ranking is None:
                ready = prioritize(ready, self.waiting, regular)
            else:
                ready = self.ranking.order(tick, s, ready, self.waiting, regular, self.log)
        self.log.counts["ready"] += len(ready)
        candidates = ready if CANDIDATES is None else ready[:CANDIDATES]
        for neg_gain, since, vid, i, pair, app in candidates:
            row = scores[i, 0]
            answer, info = consider(frame, i, row, self.frozen)
            for detail in info.pop("_checks", ()):
                self.log("admissions", tick=tick, id=vid, application=app, gain_m=-neg_gain, **detail)
            rear, gap = rear_bus(s, i)
            self.log("requests", tick=tick, id=vid, application=app, since=since,
                     x=s[i, X], v=s[i, SPEED], gap=gap, rear=ids[rear] if rear >= 0 else "",
                     leader=pair[0], follower_gap=pair[1], safe="ok", gain_m=-neg_gain,
                     j0=row[m.J0], jh=row[m.JH], jl=row[m.JL], result=answer, **info)
            if answer == "regular":
                add(i, 0, "regular", info, app)
                close(vid, tick, "granted")
                self.waiting.pop(vid, None)
                # A second admission needs a fresh traffic snapshot on the next step.
                return
            self.waiting[vid] = tick, pair

    def monitor(self, frame, scores, check, add, actions, live_clear, regular):
        s, ids, tick = frame.s, frame.ids, frame.tick
        cases = []
        hold = frame.hold()
        for b, risk in hold.risks.items():
            bus = ids[b]
            if not risk.ok:
                self.frozen[bus] = 0
            elif regular and bus in self.frozen:
                self.frozen[bus] += 1
                if self.frozen[bus] >= THAW_CHECKS:
                    self.frozen.pop(bus)
            self.log("protection", tick=tick, frozen=int(bus in self.frozen),
                     **risk.evidence(bus, frame.real[b]))
            if risk.ok or not math.isfinite(risk.interference) or risk.reason in (
                    "uncertain_green", "incomplete"):
                self.since.pop(bus, None)
                continue
            start = self.since.setdefault(bus, tick)
            self.recheck = tick+1
            if live_clear or actions:
                continue
            for j in np.flatnonzero((s[:, KIND] == CAV) & (s[:, SRC] == 0) & (s[:, DST] == 0)
                                    & (s[:, X] > s[b, X]) & (s[:, X] < LINE)):
                i = int(j)
                if check(i, 1) != "ok":
                    continue
                duration = scores[i, 1, m.OUT_K] / HZ
                if duration < 0:
                    continue
                road = wait_road(s[i, X], s[i, SPEED])
                margin = min(risk.interference - duration, road) - BUFFER
                gap = s[i, X] - LENGTH[CAV] - s[b, X]
                retry = self.tried_exit.get((bus, ids[i]), -1)
                cases.append((retry > tick, margin, gap, ids[i], i, b, start, duration, road))
        if not cases:
            return
        _, margin, gap, vid, i, b, start, duration, road = min(cases)
        # One exit trial only. Never depend on a successful future return for entry.
        trial = frame.project(s, frame.real, "O", i, 1, row=scores[i, 1])
        before = hold.risks[b]
        status = "unsafe"
        if not trial.unsafe:
            after = trial.risks[b]
            other_ok = all(not h.ok or trial.risks[j].ok for j, h in hold.risks.items() if j != b)
            if after.ok and other_ok and not trial.conflict:
                status = "send"
                add(i, 1, "clear", dict(bus=ids[b], since=start, pred_bus_cross=after.cross,
                                       pred_clear=tick/HZ+trial.clear))
            else:
                status = "risk_remains"
                self.tried_exit[ids[b], vid] = tick + REVIEW_TICKS
        self.log("clearance", tick=tick, id=vid, bus=ids[b], since=start, x=s[i, X], gap=gap,
                 result=status, interference=before.interference, clear_s=duration, road_s=road,
                 margin=margin)
