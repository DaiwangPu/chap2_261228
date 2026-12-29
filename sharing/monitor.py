"""Actual motion, forecast validation and vehicle-level metrics from post-step frames."""
import math
from collections import Counter
from dataclasses import dataclass, field

import numpy as np

from . import mobil as m
from .archive import FRAME
from config import (
    ARRIVAL_EPS, BUS, CAV, CUTOFF, DT, EPS, EXIT, HDV, HZ, LAG_MAX, LENGTH, LINE, LOW, N,
    NAMES, POS_EPS, W, WIDTH,
)
from .physics import ACC_MODE, SPEED, SRC, X, corners, lane_mask, next_modes
from .priority import Stops, make_reference
from .sumo_io import center, signal_at, tc


def crossing(tick, x0, x1, line):
    return (tick - 1 + (line - x0) / (x1 - x0)) / HZ


@dataclass
class Trip:
    depart: float
    lane: int
    x: float
    speed_factor: float
    desired_speed: float
    kind: int
    last_tick: int = -1
    final_lane: int | None = None
    exit_tick: int | None = None
    acc_mode: int = 0
    cross: float | None = None
    phase: str = ""
    exit: float | None = None
    right_m: float = 0.0
    stops: Stops = field(default_factory=Stops)


class Attempt:
    """One command and the two forecasts frozen at that command, never retimed."""
    def __init__(self, seq, action, ids, s, rows, log):
        self.log = log
        i, d, tick = action.idx, action.target, action.tick
        src = int(s[i, SRC])
        row = rows[i, d]
        self.vid, self.src, self.dst, self.tick = ids[i], src, d, tick
        self.sign = d - src
        self.seq = seq
        self.status = "sent"
        self.reason = action.reason
        self.done = False
        self.logged = False
        self.satisfied = 0
        self.resting = 0
        self.inst = m.branch(s, tick, i, d, True, N, False, 0, -1, False)
        self.cont = m.branch(s, tick, i, d, False, N, False, 0, -1, False)
        self.roles = {}
        for role, idx in zip(("i", "n", "o"), (i, int(row[m.NEW]), int(row[m.OLD]))):
            if idx < 0 or (role == "o" and row[m.OLD] == row[m.NEW]):
                continue
            obs = np.full((N+1, 2), np.nan)
            obs[0] = s[idx, X], s[idx, SPEED]
            self.roles[role] = (ids[idx], int(s[idx, SRC]), obs,
                                self.inst[0][:, idx].copy(), self.inst[1][:, idx].copy(),
                                self.cont[0][:, idx].copy(), self.cont[1][:, idx].copy())
        del self.inst, self.cont
        self.disturbed = set()
        self.record = dict(
            action=seq, id=self.vid, src=src, dst=d, reason=action.reason,
            application=action.application, intent=action.intent,
            t_w=action.since if action.since >= 0 else None,
            t_p=tick if d == 0 else None, t_c=tick, command_x=s[i, X],
            leader=action.gap[0], rear=action.gap[1], old=self.roles.get("o", ("",))[0],
            j0=row[m.J0], jh=row[m.JH], jl=row[m.JL], peak=row[m.PEAK],
            pred_in=row[m.IN_K], pred_out=row[m.OUT_K])
        for key in ("bus", "pred_bus_cross", "pred_bus_stops", "pred_clear", "pred_cross",
                    "follower", "i_follow", "only_fill", "supplemented"):
            if key in action.evidence:
                self.record[key] = action.evidence[key]

    def complete(self, tick, x, status):
        self.done = True
        self.status = status
        self.record.update(t_f=tick, finish_x=x, status=status)
        self.log("actions", **self.record)
        self.log.counts[f"attempt_{status}"] += 1

    def progress(self, tick, x, y, v, lane, angle, lat):
        rec = self.record
        p = (y - center(self.src)) * self.sign
        phi = math.radians(90 - angle) * self.sign
        near, far = corners(p, phi, CAV)
        self.log.writers["trajectory"].writerow((self.seq, tick, self.vid, x, y, v, angle,
                                                  lat, lane, near, far))
        self.log.counts["trajectory"] += 1
        if self.status == "sent":
            if p > POS_EPS or self.sign*lat > POS_EPS:
                self.status = "moving"
                rec.update(t_a=tick, start_x=x)
                if tick != self.tick+1:
                    self.log.issue(tick, self.vid, "delayed_start")
            elif abs(p) <= POS_EPS and abs(lat) <= POS_EPS and lane == self.src:
                self.complete(tick, x, "expired")
                return
            else:
                self.log.issue(tick, self.vid, "wrong_direction")
        if far > EPS:
            rec.setdefault("t_in", tick)
        if lane == self.dst:
            rec.setdefault("t_m", tick)
        if abs(p - W) < POS_EPS:
            rec.setdefault("t_center", tick)
        clear = near > EPS and far < W - EPS
        if clear:
            rec.setdefault("t_out", tick)
        resting = abs(lat) < POS_EPS
        centered = abs(p - W) < POS_EPS and resting and lane == self.dst
        if centered:
            rec.setdefault("t_e", tick)
        self.satisfied = self.satisfied + 1 if centered and clear else 0
        self.resting = self.resting + 1 if resting and abs(p) < POS_EPS and lane == self.src else 0
        if self.satisfied >= 2:
            rec["t_first"] = tick - 1
            self.complete(tick, x, "confirmed")
        elif self.resting >= 2:
            self.complete(tick, x, "aborted")

    def sample(self, states, tick):
        k = tick - self.tick
        if 1 <= k <= N:
            for role, (vid, src, obs, *_) in self.roles.items():
                if vid not in states:
                    continue
                a = states[vid]
                obs[k] = a[tc.VAR_POSITION][0], a[tc.VAR_SPEED]
                if role != "i" or self.done:
                    if abs(a[tc.VAR_SPEED_LAT]) > POS_EPS or a[tc.VAR_LANE_INDEX] != (
                            self.dst if role == "i" and self.status == "confirmed" else src):
                        self.disturbed.add(role)
        if k == N:
            self.validate()

    def validate(self):
        if self.logged:
            return
        self.logged = True
        rec = self.record
        start = int(rec.get("t_a", -1) == self.tick + 1)
        for role, (vid, src, obs, xi, vi, xc, vc) in self.roles.items():
            ok = bool(np.isfinite(obs).all())
            if start:
                writer = self.log.writers["paired"]
                for k in range(N+1):
                    writer.writerow((self.seq, self.tick, k, role, vid, xi[k], vi[k],
                                     xc[k], vc[k], obs[k,0], obs[k,1]))
                self.log.counts["paired"] += N+1
            data = {}
            if ok:
                x, v = obs.T
                ei, ec = float(np.abs(xi[1:] - x[1:]).mean()), float(np.abs(xc[1:] - x[1:]).mean())
                def peak(values):
                    return max(0.0, float(-np.diff(values).min() / DT))
                obs_in = rec.get("t_in", -1) - self.tick
                data = dict(ei=ei, ec=ec, gain=ei-ec,
                            vi=np.abs(vi[1:] - v[1:]).mean(), vc=np.abs(vc[1:] - v[1:]).mean(),
                            bias_i=xi[-1]-x[-1], bias_c=xc[-1]-x[-1],
                            peak_i=peak(vi), peak_c=peak(vc), peak_obs=peak(v),
                            stopped=int(np.min(v[1:]) < LOW),
                            prior_brake=int(role == "n" and obs_in > 1 and peak(v[:obs_in]) > EPS))
            self.log("validation", action=self.seq, tick=self.tick, id=self.vid, src=self.src,
                     dst=self.dst, reason=self.reason, role=role, vehicle=vid, started=start,
                     full=int(ok), status=self.status, disturbed=int(bool(self.disturbed)),
                     obs_in=rec["t_in"]-self.tick if "t_in" in rec else -1,
                     obs_out=rec["t_out"]-self.tick if "t_out" in rec else -1,
                     pred_in=rec["pred_in"], pred_out=rec["pred_out"], **data)


class Monitor:
    def __init__(self, group, log):
        self.group = group
        self.log = log
        self.moves = {}
        self.samples = []
        self.holds = []
        self.refs = {}
        self.trips = {}
        self.max_speed = [0.0] * len(NAMES)
        self.expected_lane = {}
        self.human_move = {}
        self.seq = 0
        self.latest = {"cav": 0.0, "hdv": 0.0}
        self.counts = Counter()
        self.new_buses = set()
        self.changed = False

    def commit(self, action, ids, s, rows):
        self.seq += 1
        a = Attempt(self.seq, action, ids, s, rows, self.log)
        self.moves[a.vid] = a
        self.samples.append(a)

    def sample_hold(self, record):
        if record:
            self.holds.append([record, True, [], []])

    def arrive(self, vid, tick):
        """J3 is a sink. The last subscribed frame normally precedes the arrival event."""
        trip = self.trips.get(vid)
        if (trip is None or trip.exit is not None or trip.cross is None or trip.final_lane is None
                or trip.last_tick != tick - 1 or trip.x < LINE - EPS
                or EXIT - trip.x > trip.desired_speed * DT + ARRIVAL_EPS + EPS):
            self.log.issue(tick, vid, "arrival_inconsistent")
            return
        trip.exit_tick = tick
        trip.exit = tick / HZ
        if trip.kind == CAV and trip.final_lane == 0:
            trip.right_m += max(0.0, EXIT - trip.x)

    def observe(self, tick, sim, new, ended, states):
        self.changed = False
        self.new_buses = set()
        for vid in ended:
            if vid in self.moves:
                self.moves.pop(vid).complete(tick, EXIT, "lost")
                self.log.issue(tick, vid, "lost_moving")
            self.arrive(vid, tick)
            self.human_move.pop(vid, None)
            self.expected_lane.pop(vid, None)
        ids = tuple(states)
        s = np.empty((len(ids), ACC_MODE + 1), dtype=float)
        queue = [0, 0, 0]
        raw = bytearray(len(ids)*FRAME.size)
        signal = ord(signal_at(tick-1)[0])
        for i, vid in enumerate(ids):
            a = states[vid]
            kind = sim.kinds[vid]
            x, y = a[tc.VAR_POSITION]
            v, lane = a[tc.VAR_SPEED], a[tc.VAR_LANE_INDEX]
            angle, lat = a[tc.VAR_ANGLE], a[tc.VAR_SPEED_LAT]
            if vid not in self.trips:
                if (kind == BUS) != (lane == 0):
                    self.log.issue(tick, vid, "invalid_departure")
                self.trips[vid] = Trip((tick-1)/HZ, lane, x, *sim.speeds[vid], kind)
                self.expected_lane[vid] = lane
                if kind == BUS:
                    self.changed = True
                    self.new_buses.add(vid)
                    self.refs[vid] = make_reference(tick, x, v, self.refs.values())
            trip = self.trips[vid]
            self.max_speed[kind] = max(self.max_speed[kind], v)
            if v > trip.desired_speed + EPS:
                self.log.issue(tick, vid, "speed_limit", v)
            if trip.cross is None:
                trip.stops.observe(v)
                if trip.x < LINE <= x:
                    trip.cross = crossing(tick, trip.x, x, LINE)
                    trip.phase = signal_at(tick-1)[0]
                    if trip.phase == "r":
                        self.log.issue(tick, vid, "red_cross")
                elif trip.stops.latched:
                    queue[lane] += 1
            trip.last_tick = tick
            trip.final_lane = lane
            if kind == CAV and lane == 0:
                trip.right_m += max(0.0, min(x, EXIT) - min(trip.x, EXIT))
            trip.x = x
            if kind == BUS:
                ref = self.refs[vid]
                k = min(tick - ref.start, len(ref.x)-1)
                if x < LINE:
                    before = ref.past_lag
                    ref.observe(tick, x, v)
                    threshold = ref.lag_limit if self.group == "C" else LAG_MAX
                    if before <= threshold < ref.past_lag:
                        self.changed = True
                self.log.writers["bus"].writerow((tick, vid, x, v, ref.x[k], ref.v[k], trip.stops.count))
                self.log.counts["bus"] += 1
            if (kind == HDV or (self.group == "A" and kind == CAV)) and lane == 0:
                self.log.issue(tick, vid, "illegal_bus_lane")
            if kind == BUS and lane != 0:
                self.log.issue(tick, vid, "bus_left_lane")
            src = dst = lane
            progress = phi = 0.0
            off = y - center(lane)
            motion = abs(off) > POS_EPS or abs(lat) > POS_EPS
            if kind == CAV:
                if vid in self.moves:
                    move = self.moves[vid]
                    prev = move.status
                    move.progress(tick, x, y, v, lane, angle, lat)
                    if prev != move.status:
                        self.changed = True
                    if move.done:
                        if move.status == "confirmed":
                            self.expected_lane[vid] = move.dst
                        del self.moves[vid]
                    else:
                        src, dst = move.src, move.dst
                        progress = (y-center(src))*(dst-src)
                        phi = math.radians(90-angle)*(dst-src)
                    if "t_a" in move.record:
                        self.latest["cav"] = max(self.latest["cav"], move.record["start_x"])
                elif motion or lane != self.expected_lane[vid]:
                    self.log.issue(tick, vid, "uncommanded_cav")
            elif kind == HDV:
                if vid not in self.human_move and motion:
                    old = self.expected_lane[vid]
                    direction = 1 if y > center(old) else -1
                    self.human_move[vid] = (old, old+direction)
                    self.latest["hdv"] = max(self.latest["hdv"], x)
                    self.counts["hdv_starts"] += 1
                    self.changed = True
                    if x >= CUTOFF - EPS:
                        self.log.issue(tick, vid, "late_hdv", x)
                if vid in self.human_move:
                    src, dst = self.human_move[vid]
                    progress = (y-center(src))*(dst-src)
                    phi = math.radians(90-angle)*(dst-src)
                    near, far = corners(progress, phi, HDV)
                    if not motion and (lane == src or (near > EPS and far < W - EPS)):
                        del self.human_move[vid]
                        self.expected_lane[vid] = lane
                        src = dst = lane
                        progress = phi = 0.0
                        self.changed = True
                elif lane != self.expected_lane[vid]:
                    self.log.issue(tick, vid, "untracked_hdv")
                if not motion and vid not in self.human_move:
                    sim.hdv_boundary(vid, x, v)
            if x >= CUTOFF - EPS or lane == 1 or lane == 0:
                theta = math.radians(90-angle)
                tail = y - LENGTH[kind]*math.sin(theta)
                half = abs(math.cos(theta))*WIDTH[kind]/2
                if x >= CUTOFF - EPS and (motion or min(y, tail)-half <= center(lane)-W/2 or
                                          max(y, tail)+half >= center(lane)+W/2):
                    self.log.issue(tick, vid, "beyond_cutoff", x)
                if (kind == HDV or (kind == CAV and self.group == "A")) and min(y, tail)-half < -2*W-EPS:
                    self.log.issue(tick, vid, "right_intrusion")
            if src == dst:
                phi = math.radians(90-angle)
            s[i] = x, v, kind, src, dst, progress, phi, 0, trip.acc_mode
            mask = (1 << lane) if src == dst else lane_mask(src, dst, progress, phi, kind)
            FRAME.pack_into(raw, i * FRAME.size, tick, vid.encode("ascii"), kind, lane, signal,
                            mask, x, v, y, angle, lat)
        # Preserve only the observed ACC state across ticks, never branch forecasts.
        for vid, mode in zip(ids, next_modes(s)):
            self.trips[vid].acc_mode = int(mode)
        self.log.trace.write(raw)
        self.log.counts["frame_rows"] += len(ids)
        for act in self.samples:
            act.sample(states, tick)
        self.samples = [a for a in self.samples if not a.logged]
        for hold in self.holds:
            (t0, vid, src, x0, v0), _, ex, ev = hold
            k = tick-t0
            if vid in states:
                obs = states[vid]
                if obs[tc.VAR_LANE_INDEX] != src or abs(obs[tc.VAR_SPEED_LAT]) > POS_EPS:
                    hold[1] = False
                ex.append(abs(obs[tc.VAR_POSITION][0] - x0[k]))
                ev.append(abs(obs[tc.VAR_SPEED] - v0[k]))
            if k == N:
                self.log("hold", tick=t0, id=vid, full=int(len(ex)==N), unchanged=int(hold[1]),
                         ex=sum(ex)/N if len(ex)==N else None, ev=sum(ev)/N if len(ev)==N else None)
        self.holds = [h for h in self.holds if tick - h[0][0] < N]
        if self.log.in_window(tick):
            self.log.writers["traffic"].writerow((tick, *queue, len(ids)))
            self.log.counts["traffic"] += 1
        return ids, s

    def finish(self, tick, rows):
        for a in self.moves.values():
            a.complete(tick, self.trips[a.vid].x, "truncated")
        for a in self.samples:
            a.validate()
        for r in rows:
            t = self.trips.get(r.vid)
            if t and t.exit is not None:
                self.counts["exited"] += 1
            ref = self.refs.get(r.vid)
            if t and t.depart < r.tick/HZ - EPS:
                self.log.issue(tick, r.vid, "early_depart")
            if t and (abs(t.speed_factor - r.factor) > EPS or
                      abs(t.desired_speed - r.desired_speed) > EPS):
                self.log.issue(tick, r.vid, "speed_assignment")
            self.log("trips", id=r.vid, type=NAMES[r.kind], planned=r.tick/HZ, lane=r.lane,
                     depart=t.depart if t else None, wait=t.depart-r.tick/HZ if t else None,
                     cross=t.cross if t else None, phase=t.phase if t else "",
                     exit=t.exit if t else None, exit_tick=t.exit_tick if t else None,
                     last_x=t.x if t else None,
                     travel=t.exit-r.tick/HZ if t and t.exit is not None else None,
                     stops=t.stops.count if t else None, final_lane=getattr(t, "final_lane", None),
                     right_m=t.right_m if t else None, ref_cross=ref.cross if ref else None,
                     ref_stops=len(ref.events) if ref else None,
                     uncertain=int(ref.uncertain) if ref else None,
                     ref_lag=ref.past_lag if ref else None,
                     speed_factor=t.speed_factor if t else None,
                     desired_speed=t.desired_speed if t else None)
