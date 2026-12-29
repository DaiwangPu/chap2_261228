"""The sole TraCI boundary. Simulation steps and actuations are single-shot."""
import os
import sys
from pathlib import Path

if os.environ.get("SUMO_HOME"):
    sys.path.insert(0, str(Path(os.environ["SUMO_HOME"]) / "tools"))

import traci
from traci import constants as tc

from config import (
    ACCEL, BUS, CAV, CAV_LC_MODE, CLASSES, CUTOFF, DECEL, DT, EMERGENCY, EPS, GAP, GREEN, HZ,
    FOLLOW_MODEL, HDV, HDV_BOUNDARY_MODE, HDV_DEV, HDV_FACTOR_BOUNDS, HDV_SIGMA, LC_KEEP_RIGHT, LC_SPEED_GAIN_RIGHT,
    LENGTH, MAX_SPEED, MOVE, NAMES, PERIOD, REQUEST, TAU, TLS_ID, V, VEHICLE_PROFILE, VERSION, W, WIDTH, YELLOW,
)
from .controller import valid_actuation
from .mobil import LN, NEW
from .physics import KIND, SPEED, X, follow, hdv_room, native_gap
from .scene import EDGES, PHASES, X as EDGE_POS, dump


def require(condition, message):
    if not condition:
        raise RuntimeError(message)


def signal_at(tick):
    phase = tick % PERIOD
    return "GGG" if phase < GREEN*HZ else "yyy" if phase < (GREEN+YELLOW)*HZ else "rrr"


def center(lane):
    return (lane - 2.5) * W


class Sumo:
    def __init__(self, path, group):
        self.path, self.group = Path(path), group
        self.kinds = {}
        self.speeds = {}  # audit and physical bounds, never passed to the manager
        self.hdv_modes = {}  # saved native mode only while a new move could cross J1
        self.boundary_holds = 0
        self.data = {}
        self.verified = 0
        self.pair_checks = 0

    def __enter__(self):
        self.command = ["sumo", "-c", str((self.path / "case.sumocfg").resolve())]
        traci.start(self.command, numRetries=30)
        try:
            self.inspect()
        except BaseException:
            traci.close()
            raise
        return self

    def __exit__(self, *args):
        try:
            self.data["verified_vehicles"] = self.verified
            self.data["hdv_boundary_holds"] = self.boundary_holds
            self.data["actuation_pair_checks"] = self.pair_checks
            dump(self.path / "runtime.json", self.data)
        finally:
            traci.close()

    def inspect(self):
        api, version = traci.getVersion()
        sim, lane, tl = traci.simulation, traci.lane, traci.trafficlight
        require(version == "SUMO " + VERSION, f"SUMO {VERSION} required, got {version}")
        opts = {k: sim.getOption(k) for k in ("step-length", "lanechange.duration",
                "lateral-resolution", "step-method.ballistic", "time-to-teleport",
                "collision.action", "collision.mingap-factor", "seed")}
        require(sim.getDeltaT() == DT and float(opts["lanechange.duration"]) == MOVE
                and float(opts["lateral-resolution"]) <= 0
                and opts["step-method.ballistic"] == "false"
                and float(opts["collision.mingap-factor"]) < 0 and opts["collision.action"] == "warn"
                and float(opts["time-to-teleport"]) == -1 and 0 < REQUEST < DT,
                f"Unexpected options {opts}")
        require(set(traci.edge.getIDList()) == set(EDGES) and set(tl.getIDList()) == {TLS_ID},
                "Expected only E0, E1, E2 and the signal at J2")
        links = tl.getControlledLinks(TLS_ID)
        require(len(links) == 3 and all(tuple(links[i][0][:2]) == (f"{EDGES[1]}_{i}", f"{EDGES[2]}_{i}")
                                         for i in range(3)), f"Unexpected signals {links}")
        phases = [(p.duration, p.state) for p in tl.getAllProgramLogics(TLS_ID)[0].phases]
        require(tuple(phases) == PHASES,
                f"Unexpected cycle {phases}")
        lanes = {}
        for e, edge in enumerate(EDGES):
            for d in range(3):
                l = f"{edge}_{d}"
                actual = set(lane.getAllowed(l))
                expected = set(CLASSES[1:]) if d else ({"bus"} if self.group == "A" else {"bus", "custom1"})
                # The 1.24 server accepts -1 and +1, despite the 0/1 Python docstring.
                changes = [set(lane.getChangePermissions(l, side)) & set(CLASSES) for side in (-1, 1)]
                allows = set(CLASSES) if e == 0 else set()
                shape = lane.getShape(l)
                require(actual == expected and changes == [allows, allows],
                        f"Permissions {l}: {actual} {changes}")
                require(abs(lane.getWidth(l) - W) < EPS and abs(lane.getMaxSpeed(l) - V) < EPS
                        and abs(lane.getLength(l) - EDGE_POS[e+1] + EDGE_POS[e]) < 1e-4
                        and all(abs(p[1] - center(d)) <= EPS for p in shape)
                        and abs(shape[0][0] - EDGE_POS[e]) < 1e-4
                        and abs(shape[-1][0] - EDGE_POS[e+1]) < 1e-4, f"Broken alignment {l}")
                lanes[l] = {"shape": shape, "allowed": sorted(actual),
                            "change_right": sorted(changes[0]), "change_left": sorted(changes[1])}
        self.data = dict(version=version, profile=VEHICLE_PROFILE, api=api, traci=traci.__file__, command=self.command,
                         options=opts, signal=TLS_ID, phases=phases, links=links, lanes=lanes, types={})
        sim.subscribe((tc.VAR_TIME, tc.VAR_DEPARTED_VEHICLES_IDS, tc.VAR_ARRIVED_VEHICLES_IDS,
                       tc.VAR_COLLIDING_VEHICLES_IDS, tc.VAR_TELEPORT_STARTING_VEHICLES_IDS,
                       tc.VAR_TELEPORT_ENDING_VEHICLES_IDS))
        tl.subscribe(TLS_ID, (tc.TL_RED_YELLOW_GREEN_STATE, tc.TL_NEXT_SWITCH))

    def register(self, vid):
        v = traci.vehicle
        kind = NAMES.index(v.getTypeID(vid))
        if kind == CAV:
            v.setLaneChangeMode(vid, CAV_LC_MODE)
            require(v.getLaneChangeMode(vid) == CAV_LC_MODE, f"Uncontrolled CAV {vid}")
        v.subscribe(vid, (tc.VAR_POSITION, tc.VAR_SPEED, tc.VAR_LANE_INDEX, tc.VAR_ANGLE,
                          tc.VAR_SPEED_LAT))
        self.kinds[vid] = kind
        name = NAMES[kind]
        if name not in self.data["types"]:
            readings = {a: getattr(v, "get" + a)(vid) for a in
                        ("Length", "Width", "MinGap", "Tau", "Accel", "Decel", "ApparentDecel",
                         "MaxSpeed", "MaxSpeedLat", "ActionStepLength", "VehicleClass")}
            readings["SpeedDev"] = traci.vehicletype.getSpeedDeviation(name)
            check = dict(Length=LENGTH[kind], Width=WIDTH[kind], MinGap=GAP, Tau=TAU[kind],
                         Accel=ACCEL[kind], Decel=DECEL[kind], ApparentDecel=DECEL[kind],
                         MaxSpeed=MAX_SPEED[kind], ActionStepLength=DT, VehicleClass=CLASSES[kind],
                         SpeedDev=HDV_DEV if kind == HDV else 0.)
            if kind == HDV:
                readings["Sigma"] = traci.vehicletype.getImperfection(name)
                check["Sigma"] = HDV_SIGMA
            if kind != BUS:
                for key, value in (("lcKeepRight", LC_KEEP_RIGHT),
                                   ("lcSpeedGainRight", LC_SPEED_GAIN_RIGHT)):
                    readings[key] = float(v.getParameter(vid, "laneChangeModel." + key))
                    check[key] = value
            require(all(readings[k] == val for k, val in check.items()), f"{vid}: {readings}")
            # 1.24 has no reliable carFollowModel.name getter. A non-equilibrium
            # getSecureGap distinguishes these three types without updating ACC.
            probe = v.getSecureGap(vid, 9., 6., DECEL[CAV])
            require(abs(probe - native_gap(kind, 9., CAV, 6.)) < EPS,
                    f"{name} does not match {FOLLOW_MODEL[kind]}: gap={probe}")
            readings.update(CarFollowModel=FOLLOW_MODEL[kind], GapProbe=probe,
                            LaneChangeMode=v.getLaneChangeMode(vid))
            self.data["types"][name] = readings
        emergency, factor = v.getEmergencyDecel(vid), v.getSpeedFactor(vid)
        allowed = v.getAllowedSpeed(vid)
        lo, hi = HDV_FACTOR_BOUNDS if kind == HDV else (1., 1.)
        require(emergency == EMERGENCY[kind] and lo <= factor <= hi
                and abs(allowed - min(MAX_SPEED[kind], V * factor)) < EPS,
                f"Unexpected limits on {vid}: {emergency}, {factor}, {allowed}")
        self.speeds[vid] = (factor, allowed)
        info = self.data["types"][name]
        info.update(EmergencyDecel=emergency, Count=info.get("Count", 0) + 1,
                    SpeedFactorMin=min(info.get("SpeedFactorMin", factor), factor),
                    SpeedFactorMax=max(info.get("SpeedFactorMax", factor), factor),
                    AllowedSpeedMin=min(info.get("AllowedSpeedMin", allowed), allowed),
                    AllowedSpeedMax=max(info.get("AllowedSpeedMax", allowed), allowed))
        self.verified += 1

    def hdv_boundary(self, vid, x, v):
        """Only gate new starts. Never send an HDV a target lane or change an ongoing manoeuvre."""
        if x < CUTOFF and not hdv_room(x, v, self.speeds[vid][1]):
            if vid not in self.hdv_modes:
                self.hdv_modes[vid] = traci.vehicle.getLaneChangeMode(vid)
                traci.vehicle.setLaneChangeMode(vid, HDV_BOUNDARY_MODE)  # retain collision avoidance / safe gaps
                self.boundary_holds += 1
        elif vid in self.hdv_modes:
            # Speed may have fallen enough to finish on E0. E1/E2 have static prohibitions.
            traci.vehicle.setLaneChangeMode(vid, self.hdv_modes.pop(vid))

    def step(self, tick):
        traci.simulationStep()
        sim = traci.simulation.getSubscriptionResults()
        require(abs(sim[tc.VAR_TIME] - tick/HZ) < EPS, "Clock drift")
        signal = traci.trafficlight.getSubscriptionResults(TLS_ID)
        require(signal[tc.TL_RED_YELLOW_GREEN_STATE] == signal_at(tick - 1), "Phase drift")
        for key in (tc.VAR_COLLIDING_VEHICLES_IDS, tc.VAR_TELEPORT_STARTING_VEHICLES_IDS,
                    tc.VAR_TELEPORT_ENDING_VEHICLES_IDS):
            if sim[key]:
                raise RuntimeError(f"Collision/teleport at tick={tick}, key={key}: {sim[key]}")
        new, ended = sim[tc.VAR_DEPARTED_VEHICLES_IDS], sim[tc.VAR_ARRIVED_VEHICLES_IDS]
        for vid in new:
            self.register(vid)
        for vid in ended:
            self.kinds.pop(vid)
            self.speeds.pop(vid)
            self.hdv_modes.pop(vid, None)
        states = traci.vehicle.getAllSubscriptionResults()
        # Subscribe responses to a newly departed vehicle are available in this frame.
        require(self.kinds.keys() == states.keys(), f"Missing subscription at {tick}")
        return new, ended, states

    def actuate(self, action, ids, tick, s, scores, wishes):
        require(valid_actuation(action, s, ids, tick, scores, wishes, self.group),
                f"Invalid actuation {action}")
        i = action.idx
        row = scores[i, action.target]
        for f, l in ((i, int(row[LN])), (int(row[NEW]), i)):
            if f < 0 or l < 0:
                continue
            k = int(s[l, KIND])
            actual = traci.vehicle.getSecureGap(ids[f], s[f, SPEED], s[l, SPEED], DECEL[k], ids[l])
            residual = s[l, X] - LENGTH[k] - s[f, X] - GAP
            predicted = native_gap(int(s[f, KIND]), s[f, SPEED], k, s[l, SPEED])
            require(abs(predicted - actual) < EPS and residual + EPS >= max(0., actual),
                    f"TraCI gap disagrees with approved gap: {ids[f]}, {predicted}, {actual}")
            self.pair_checks += 1
        traci.vehicle.changeLane(ids[action.idx], action.target, REQUEST)

    @staticmethod
    def compare(s, ids, f, l):
        """Use TraCI's current car-following type with an explicitly supplied gap."""
        k, lk = int(s[f, KIND]), int(s[l, KIND])
        v, vl = s[f, SPEED], s[l, SPEED]
        g = s[l, X] - LENGTH[lk] - s[f, X] - GAP
        if g < 0:
            return None
        # The v1_24_0 ACC followSpeed query can set the current control mode.
        # Query it only in isolated integration tests, never during a study run.
        a = None if k == CAV else traci.vehicle.getFollowSpeed(ids[f], v, g, vl, DECEL[lk], ids[l])
        predicted = None if k == CAV else follow(k, v, g, lk, vl)
        b = traci.vehicle.getSecureGap(ids[f], v, vl, DECEL[lk], ids[l])
        return g, a, predicted, b, native_gap(k, v, lk, vl)
