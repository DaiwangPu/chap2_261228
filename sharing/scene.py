"""Generate a straight, three-lane net and a paired exogenous demand file."""
import csv
import hashlib
import json
import os
import shutil
import subprocess
import tempfile
from dataclasses import dataclass
from pathlib import Path
from xml.etree import ElementTree as ET

import numpy as np

from config import (
    ACCEL, ACC_AVOID, ACC_CLOSING, ACC_CRUISE, ACC_GAP, ACC_OVERRIDE,
    BUS, HEADWAY_TICKS, CAV, CAV_SHARE, CLASSES, COLLISION_FACTOR, CUTOFF, CYCLE, DECEL, DT,
    EXIT, GAP, GREEN, GROUPS, HDV, HZ, LENGTH, LINE, MOVE, NAMES,
    FOLLOW_MODEL, HDV_DEV, HDV_DRAW_BOUNDS, HDV_FACTOR_BOUNDS, HDV_SIGMA, IDM_DELTA, IDM_STEP,
    LC_KEEP_RIGHT, LC_SPEED_GAIN_RIGHT, MAX_SPEED, EMERGENCY, SOCIAL_FLOW,
    STOP_OFFSET, TAU, V, W, WIDTH, YELLOW, settings,
    NETWORK_EDGES, NETWORK_NODES, ROOT, SUMO_HOME, TLS_ID, VERSION, EPS,
)

EDGES = NETWORK_EDGES
NODES = NETWORK_NODES
X = (0.0, CUTOFF, LINE, EXIT)
PHASES = ((GREEN, "GGG"), (YELLOW, "yyy"), (CYCLE - GREEN - YELLOW, "rrr"))


def dump(path, data):
    Path(path).write_text(json.dumps(data, ensure_ascii=False, indent=2, allow_nan=False)
                          + "\n", encoding="utf-8")


def sha(path):
    return hashlib.sha256(Path(path).read_bytes()).hexdigest()


def xml(root, path):
    ET.indent(root)
    ET.ElementTree(root).write(path, encoding="utf-8", xml_declaration=True)


@dataclass(frozen=True)
class Demand:
    vid: str
    kind: int
    tick: int
    lane: int
    factor: float = 1.0

    def __post_init__(self):
        lo, hi = HDV_FACTOR_BOUNDS if self.kind == HDV else (1., 1.)
        if not lo <= self.factor <= hi:
            raise ValueError(f"Out-of-range speed factor for {self.vid}: {self.factor}")

    @property
    def desired_speed(self):
        return min(MAX_SPEED[self.kind], V * self.factor)


def draw_hdv_factor(rng):
    """One draw per ID from SUMO's passenger normc law, paired even after preloading."""
    low, high = HDV_DRAW_BOUNDS
    while True:
        z = rng.normal(1.0, HDV_DEV)
        if low <= z <= high:
            return max(low, min(HDV_FACTOR_BOUNDS[1], round(float(z), 4)))


def demand(seed, window):
    # First four streams keep the original times, types, lanes and bus phase intact.
    times, kinds, lanes, buses, speeds = (
        np.random.default_rng(s) for s in np.random.SeedSequence(seed).spawn(5)
    )
    rows = []
    t = 0.0
    while True:
        t += times.exponential(3600.0 / SOCIAL_FLOW)
        tick = round(t * HZ)
        if tick >= window.demand_end * HZ:
            break
        kind = CAV if kinds.random() < CAV_SHARE else HDV
        factor = draw_hdv_factor(speeds) if kind == HDV else 1.0
        rows.append(Demand(f"s{len(rows):06d}", kind, tick, int(lanes.integers(1, 3)), factor))
    start = int(buses.integers(0, min(CYCLE * HZ, HEADWAY_TICKS)))
    for i, tick in enumerate(range(start, window.demand_end * HZ, HEADWAY_TICKS)):
        rows.append(Demand(f"b{i:04d}", BUS, tick, 0))
    return sorted(rows, key=lambda r: (r.tick, r.vid))


def write_demand(folder, rows):
    with (folder / "manifest.csv").open("w", newline="", encoding="utf-8") as f:
        out = csv.writer(f)
        out.writerow(("id", "type", "planned_tick", "planned_s", "initial_lane",
                      "speed_factor", "desired_speed"))
        out.writerows((r.vid, NAMES[r.kind], r.tick, r.tick / HZ, r.lane,
                       r.factor, r.desired_speed) for r in rows)
    root = ET.Element("routes")
    for k, name in enumerate(NAMES):
        attrs = {}
        if k in (CAV, HDV):
            attrs.update(lcKeepRight=str(LC_KEEP_RIGHT), lcSpeedGainRight=str(LC_SPEED_GAIN_RIGHT))
        if k == HDV:
            attrs.update(sigma=str(HDV_SIGMA))
        elif k == BUS:
            attrs.update(delta=str(IDM_DELTA), stepping=str(IDM_STEP))
        else:
            attrs.update(speedControlGain=str(ACC_CRUISE),
                         gapClosingControlGainSpeed=str(ACC_CLOSING[0]),
                         gapClosingControlGainSpace=str(ACC_CLOSING[1]),
                         gapControlGainSpeed=str(ACC_GAP[0]), gapControlGainSpace=str(ACC_GAP[1]),
                         collisionAvoidanceGainSpeed=str(ACC_AVOID[0]),
                         collisionAvoidanceGainSpace=str(ACC_AVOID[1]),
                         collisionAvoidanceOverride=str(ACC_OVERRIDE))
        ET.SubElement(root, "vType", id=name, vClass=CLASSES[k], length=str(LENGTH[k]),
                      width=str(WIDTH[k]), minGap=str(GAP), tau=str(TAU[k]), accel=str(ACCEL[k]),
                      decel=str(DECEL[k]), apparentDecel=str(DECEL[k]),
                      emergencyDecel=str(EMERGENCY[k]), maxSpeed=str(MAX_SPEED[k]),
                      actionStepLength=str(DT), speedFactor="1",
                      speedDev=str(HDV_DEV if k == HDV else 0),
                      laneChangeModel="LC2013", carFollowModel=FOLLOW_MODEL[k], **attrs,
                      jmStoplineGap=str(STOP_OFFSET), collisionMinGapFactor=str(COLLISION_FACTOR[k]),
                      color=("1,0.55,0", "0,0.60,0.95", "0.50,0.52,0.55")[k])
    ET.SubElement(root, "route", id="straight", edges=" ".join(EDGES))
    for r in rows:
        # A vehicle-level speedFactor overrides the type draw. There is no second draw.
        attrs = {"speedFactor": str(r.factor)} if r.kind == HDV else {}
        ET.SubElement(root, "vehicle", id=r.vid, type=NAMES[r.kind], route="straight",
                      depart=str(round(r.tick / HZ, 3)), departLane=str(r.lane),
                      departPos="base", departSpeed="max", arrivalPos="max", **attrs)
    xml(root, folder / "flow.rou.xml")


def netconvert_path():
    """Resolve netconvert without importing TraCI or starting a SUMO process."""
    home = SUMO_HOME or os.environ.get("SUMO_HOME")
    if home:
        found = shutil.which("netconvert", path=str(Path(home).expanduser().resolve() / "bin"))
        if found:
            return found
    found = shutil.which("netconvert")
    if not found:
        raise FileNotFoundError(f"找不到 netconvert，请在 config.py 中指定 SUMO {VERSION} 的安装目录。")
    return found


def verify_net(path, shared):
    """Validate the finished file, including any connections created by netconvert."""
    net = ET.parse(path).getroot()
    def check(ok, label):
        if not ok:
            raise ValueError(f"{path} 路网不符合三段直行场景，检查 {label}")

    nodes = {n.get("id"): n for n in net.findall("junction")}
    check(len(net.findall("junction")) == 4 and set(nodes) == set(NODES), "J0 至 J3")
    for name, x in zip(NODES, X):
        n = nodes[name]
        check(abs(float(n.get("x")) - x) < EPS and abs(float(n.get("y"))) < EPS
              and (n.get("type") == "traffic_light") == (name == TLS_ID), name)
    edges = net.findall("edge")
    check(len(edges) == 3 and {e.get("id") for e in edges} == set(EDGES), "E0、E1、E2")
    for edge in edges:
        i = EDGES.index(edge.get("id"))
        check((edge.get("from"), edge.get("to")) == NODES[i:i+2], EDGES[i])
        lanes = edge.findall("lane")
        check(len(lanes) == 3 and {int(l.get("index")) for l in lanes} == {0, 1, 2}, EDGES[i])
        for lane in lanes:
            j = int(lane.get("index"))
            name = f"{EDGES[i]}_{j}"
            expected = {"custom1", "passenger"} if j else ({"bus", "custom1"} if shared else {"bus"})
            check(lane.get("id") == name and set(lane.get("allow", "").split()) == expected, name)
            check(abs(float(lane.get("length")) - X[i+1] + X[i]) < EPS
                  and abs(float(lane.get("width")) - W) < EPS
                  and abs(float(lane.get("speed")) - V) < EPS, name)
            points = [tuple(map(float, pt.split(","))) for pt in lane.get("shape").split()]
            check(abs(points[0][0]-X[i]) < EPS and abs(points[-1][0]-X[i+1]) < EPS
                  and all(abs(pt[1] - (j-2.5)*W) < EPS for pt in points), name)
            for direction in ("changeLeft", "changeRight"):
                check(lane.get(direction) == (None if i == 0 else "ignoring"), name + " " + direction)
    links = net.findall("connection")
    straight = {(EDGES[i], EDGES[i+1], str(j), str(j)) for i in range(2) for j in range(3)}
    check(len(links) == 6 and {(c.get("from"), c.get("to"), c.get("fromLane"), c.get("toLane"))
          for c in links} == straight, "六条同车道直行连接")
    for c in links:
        controlled = c.get("from") == EDGES[1]
        check(c.get("dir") == "s" and c.get("via") is None
              and c.get("tl") == (TLS_ID if controlled else None)
              and (not controlled or c.get("linkIndex") == c.get("fromLane")), "J2 信号连接")
    tls = net.findall("tlLogic")
    check(len(tls) == 1 and tls[0].get("id") == TLS_ID and float(tls[0].get("offset")) == 0
          and tuple((float(z.get("duration")), z.get("state")) for z in tls[0].findall("phase")) == PHASES,
          "J2 绿黄红相位")


def build_net(folder, shared):
    folder.mkdir(parents=True, exist_ok=True)
    nodes = ET.Element("nodes")
    edges = ET.Element("edges")
    links = ET.Element("connections")
    for name, x in zip(NODES, X):
        ET.SubElement(nodes, "node", id=name, x=str(x), y="0",
                      type="traffic_light" if name == TLS_ID else "priority")
    for i, name in enumerate(EDGES):
        edge = ET.SubElement(edges, "edge", id=name, numLanes="3", priority="1",
                             speed=str(V), width=str(W), spreadType="right",
                             **{"from": NODES[i], "to": NODES[i + 1]})
        for j in range(3):
            allow = "custom1 passenger" if j else ("bus custom1" if shared else "bus")
            attrs = {}
            if i:
                attrs["changeLeft"] = attrs["changeRight"] = "ignoring"
            ET.SubElement(edge, "lane", index=str(j), allow=allow, **attrs)
            if i:
                ET.SubElement(links, "connection", **{"from": EDGES[i - 1], "to": name,
                                                     "fromLane": str(j), "toLane": str(j)})
    for obj, fname in ((nodes, "road.nod.xml"), (edges, "road.edg.xml"), (links, "road.con.xml")):
        xml(obj, folder / fname)
    cmd = [netconvert_path(), "-n", "road.nod.xml", "-e", "road.edg.xml", "-x", "road.con.xml",
           "--no-internal-links", "true", "--offset.disable-normalization", "true",
           "--no-turnarounds", "true", "--precision", "6", "-o", "road.net.xml"]
    res = subprocess.run(cmd, cwd=folder, capture_output=True, text=True, errors="replace")
    (folder / "netconvert.log").write_text(" ".join(cmd) + "\n" + res.stdout + res.stderr,
                                          encoding="utf-8")
    if res.returncode:
        raise RuntimeError(res.stderr)
    path = folder / "road.net.xml"
    net = ET.parse(path).getroot()
    tls = net.findall("tlLogic")
    if len(tls) != 1 or tls[0].get("id") != TLS_ID:
        raise ValueError("只允许 E1 末端 J2 设置信号灯")
    for phase in list(tls[0]):
        tls[0].remove(phase)
    tls[0].set("offset", "0")
    for seconds, signal in PHASES:
        ET.SubElement(tls[0], "phase", duration=str(seconds), state=signal)
    # netconvert 1.24 may omit the empty permission set when serialising
    # 'ignoring'. Make the prohibition explicit on the final SUMO net.
    for edge in net.findall("edge"):
        # Avoid netconvert's 2-decimal speed rounding (13.89 instead of 50 / 3.6).
        for lane in edge.findall("lane"):
            lane.set("speed", str(V))
        if edge.get("id") in EDGES[1:]:
            for lane in edge.findall("lane"):
                lane.set("changeLeft", "ignoring")
                lane.set("changeRight", "ignoring")
    xml(net, path)  # remove netconvert's changing timestamp too
    verify_net(path, shared)
    return path


def preview():
    """Regenerate just the two network files, using the same builder as a batch."""
    dest = ROOT / "network"
    dest.mkdir(exist_ok=True)
    outputs = []
    with tempfile.TemporaryDirectory(dir=dest) as tmp:
        for name, shared in (("dedicated", False), ("shared", True)):
            path = build_net(Path(tmp) / name, shared)
            outputs.append((path, dest / f"{name}.net.xml"))
        for source, target in outputs:
            # Files created in a private temporary folder keep its ACL when moved on NTFS.
            # Write the finished bytes next to the target so the project permissions apply.
            staging = dest / f".{Path(tmp).name}.{target.name}"
            with staging.open("xb") as fp:
                fp.write(source.read_bytes())
            try:
                staging.replace(target)
            finally:
                staging.unlink(missing_ok=True)
    return [target for _, target in outputs]


def prepare(folder, seed, window):
    folder = Path(folder)
    folder.mkdir(parents=True, exist_ok=True)
    rows = demand(seed, window)
    write_demand(folder, rows)
    for mode in ("dedicated", "shared"):
        build_net(folder / mode, mode == "shared")
    for group in GROUPS:
        out = folder / group
        out.mkdir(exist_ok=True)
        cfg = ET.Element("configuration")
        src = ET.SubElement(cfg, "input")
        net = "dedicated" if group == "A" else "shared"
        ET.SubElement(src, "net-file", value=f"../{net}/road.net.xml")
        ET.SubElement(src, "route-files", value="../flow.rou.xml")
        for section, values in {
            "time": {"step-length": DT, "begin": 0, "end": window.limit},
            "processing": {"lanechange.duration": MOVE, "time-to-teleport": -1,
                           "collision.action": "warn", "step-method.ballistic": "false"},
            "random_number": {"seed": seed},
            "output": {"lanechange-output": "lanechange.xml",
                       "lanechange-output.started": "true", "lanechange-output.ended": "true",
                       "tripinfo-output": "tripinfo.xml", "tripinfo-output.write-unfinished": "true"},
            "report": {"no-step-log": "true", "duration-log.disable": "true",
                       "error-log": "sumo.log"},
        }.items():
            block = ET.SubElement(cfg, section)
            for k, v in values.items():
                ET.SubElement(block, k, value=str(v))
        xml(cfg, out / "case.sumocfg")
    paths = ["manifest.csv", "flow.rou.xml", "dedicated/road.net.xml", "shared/road.net.xml"]
    dump(folder / "inputs.json", {**settings(window), "seed": seed,
                                  "last_demand_before_s": window.demand_end, "n_plans": len(rows),
                                  "sha256": {p: sha(folder / p) for p in paths}})
    return rows
