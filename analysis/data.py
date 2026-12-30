"""核对批次、三组同源输入、实际车辆与原始轨迹。所有物理参数取自原批次。"""
import hashlib
import json
import re
from types import SimpleNamespace
from xml.etree import ElementTree as ET

import numpy as np
import pandas as pd

from sharing.archive import read_frames


def require(condition, message):
    if not condition:
        raise ValueError(message)


def read_json(path):
    return json.loads(path.read_text(encoding="utf-8-sig"))


def sha(path):
    with path.open("rb") as f:
        return hashlib.file_digest(f, "sha256").hexdigest()


def lag_changes(old, current):
    """Only C's dynamic lag settings may differ in a paired stage-one rerun."""
    keys = {"DYNAMIC_LAG", "LAG_MARGIN_S"}
    changed = {k for k in old.keys() | current.keys() if k not in old or k not in current or old[k] != current[k]}
    require(keys <= current.keys() and changed <= keys, f"C 组混入其他参数变化 {sorted(changed-keys)}")
    return {k: [old.get(k), current[k]] for k in sorted(changed)}


def ranking_changes(old, current):
    """C-only ordering study. An original ABC archive may predate both C extensions."""
    ranking = {"TIME_RANKING", "RANK_START_S", "RANK_HEADWAYS_S"}
    previous = {"DYNAMIC_LAG", "LAG_MARGIN_S"}
    require(ranking | previous <= current.keys(), "缺少 C 组排序或动态位置参数")
    changed = {k for k in old.keys() | current.keys() if k not in old or k not in current or old[k] != current[k]}
    allowed = ranking | {"RANK_BUS_WINDOW"} | (previous - old.keys())
    if "STOP_RECOVERY" not in old and current.get("STOP_RECOVERY") is False:
        allowed.add("STOP_RECOVERY")
    if "RECOVERY_GREEN_STEPS" not in old and current.get("STOP_RECOVERY") is False:
        allowed.add("RECOVERY_GREEN_STEPS")
    require(changed <= allowed, f"排序复跑混入其他参数变化 {sorted(changed - allowed)}")
    return {k: [old.get(k), current[k]] for k in sorted(changed)}


def recovery_changes(old, current):
    """Require identical inputs. Old ABC archives predate the optional C switches."""
    require(type(current.get("STOP_RECOVERY")) is bool and current.get("TIME_RANKING", False) is False,
            "位置恢复复跑应使用第一阶段排序")
    keys = {"STOP_RECOVERY", "RECOVERY_GREEN_STEPS"}
    keys |= {"TIME_RANKING", "RANK_START_S", "RANK_HEADWAYS_S", "RANK_BUS_WINDOW",
             "DYNAMIC_LAG", "LAG_MARGIN_S"} - old.keys()
    changed = {k for k in old.keys() | current.keys() if k not in old or k not in current or old[k] != current[k]}
    require(changed <= keys, f"位置恢复复跑混入其他参数变化 {sorted(changed - keys)}")
    return {k: [old.get(k), current[k]] for k in sorted(changed)}


def pairing(old, current):
    """Preserve the original lag-only rerun when the ordering model is identical."""
    keys = ("TIME_RANKING", "RANK_START_S", "RANK_HEADWAYS_S", "RANK_BUS_WINDOW")
    lag = ("DYNAMIC_LAG", "LAG_MARGIN_S")
    if ("STOP_RECOVERY" in current and old.get("STOP_RECOVERY") != current["STOP_RECOVERY"]) or (
            current.get("STOP_RECOVERY") and old.get("RECOVERY_GREEN_STEPS") != current.get("RECOVERY_GREEN_STEPS")):
        if "STOP_RECOVERY" not in old and not current["STOP_RECOVERY"] and current.get("TIME_RANKING"):
            return "admission_order", ranking_changes(old, current)
        return "stop_recovery", recovery_changes(old, current)
    if all(k in old and old[k] == current.get(k) for k in keys) and any(
            old.get(k) != current.get(k) for k in lag):
        return "dynamic_lag", lag_changes(old, current)
    return "admission_order", ranking_changes(old, current)


def read_design(raw):
    """完整三组或仅重跑 C 的配对批次。每个来源保留本身的代码指纹。"""
    design = read_json(raw / "design.json")
    seeds, groups = design["seeds"], design["design"]["GROUPS"]
    require(groups == ["A", "B", "C"] and seeds and len(seeds) == len(set(seeds)), "组别或种子不完整")
    c_only = design.get("stage") == "C_only"
    mark = "c_complete.json" if c_only else "complete.json"
    if not (raw / mark).is_file():
        raise FileNotFoundError(f"{raw} 缺少 {mark}，请确认批次名称及仿真是否完整结束。")
    complete = read_json(raw / mark)
    require(complete["design"] == sha(raw / "design.json")
            and complete["progress"] == sha(raw / "progress.jsonl")
            and design["source_archive"] == sha(raw / "source.zip"), "批次参数、进度或源码存档已改变")
    progress = [json.loads(line) for line in (raw / "progress.jsonl").read_text("utf-8").splitlines()]
    expected = {(s, g) for s in seeds for g in (["C"] if c_only else groups)}
    require(complete["runs"] == len(progress) == len(expected)
            and {(x["seed"], x["group"]) for x in progress if x["status"] == "ok"} == expected,
            "运行记录与设计不一致，不能统计")
    if c_only:
        require(design["executed_groups"] == complete["groups"] == ["C"]
                and complete["inputs"] == sha(raw / "identical_inputs.json"), "C 组清单被修改")
        old_raw = reference_raw(raw, design["reference"])
        require(sha(old_raw / "design.json") == design["reference_design"]
                and read_json(old_raw / "design.json").get("stage") != "C_only",
                "A、B 的原批次不匹配")
        old = read_design(old_raw)
        for key in ("seeds", "window", "post_demand_s", "drain_after_post_s", "binaries"):
            require(old[key] == design[key], f"C 与原批次的 {key} 不一致")
        require(old["code"] == design["reference_code"], "A、B 组来源代码不符")
        verifiers = {"dynamic_lag": lag_changes, "admission_order": ranking_changes,
                     "stop_recovery": recovery_changes}
        if design.get("c_policy") in verifiers:
            verify = verifiers[design["c_policy"]]
            require(design["parameter_change"] == verify(old["design"], design["design"]),
                    "配对 C 组参数变更记录不符")
            paired = read_json(raw / "identical_inputs.json")
            require(set(paired) == {str(seed) for seed in seeds}, "配对清单的种子不完整")
            for seed in seeds:
                source, target = old_raw / f"s{seed}", raw / f"s{seed}"
                require(paired[str(seed)] == input_hashes(source) == input_hashes(target),
                        f"s{seed} 原始输入或 C 组 SUMO 配置不一致")
        else:
            require(old["design"] | {"CANDIDATES": design["design"]["CANDIDATES"]} == design["design"]
                    and design["parameter_change"] == {
                        "CANDIDATES": [old["design"]["CANDIDATES"], design["design"]["CANDIDATES"]]
                    }, "除 C 组详审数量外还有参数变化")
    return design


def input_hashes(folder):
    return {file: sha(folder / file) for file in
            ("manifest.csv", "flow.rou.xml", "shared/road.net.xml", "dedicated/road.net.xml", "C/case.sumocfg")}


def reference_raw(raw, name):
    require(isinstance(name, str) and re.fullmatch(r"[\w-]+", name), "引用批次名无效")
    return raw.parent.parent / name / "raw"


def source_raw(raw, p, group):
    return reference_raw(raw, p.ab_batch) if p.ab_batch and group in ("A", "B") else raw


def parameters(design):
    p = SimpleNamespace(**design["design"], **design["window"])
    p.STOP_RECOVERY = getattr(p, "STOP_RECOVERY", False)
    p.STOP_AFTER_COHORT = getattr(p, "STOP_AFTER_COHORT", False)
    p.end = p.warm + p.observe
    p.post = design["post_demand_s"]
    p.demand_end = p.end + p.post
    p.limit = p.end + p.drain
    p.seeds = design["seeds"]
    p.ab_batch = design["reference"] if design.get("stage") == "C_only" else None
    # cap50_main01 has a downstream observation edge. Never reinterpret it as a J3 event.
    p.terminal_event = getattr(p, "EXIT_METHOD", None) == "arrived_step_end"
    if p.terminal_event:
        require(tuple(p.NETWORK_EDGES) == ("E0", "E1", "E2") and p.TLS_ID == "J2"
                and np.allclose([p.CUTOFF, p.LINE-p.CUTOFF, p.EXIT-p.LINE],
                                [p.E0_LENGTH, p.E1_LENGTH, p.E2_LENGTH], atol=p.EPS, rtol=0),
                "三段路网参数与断面坐标不一致")
    else:
        require(hasattr(p, "TAIL") and p.TAIL > 0 and not hasattr(p, "EXIT_METHOD"),
                "无法识别批次的路网与出段时间口径")
    require(abs(p.HZ * p.DT - 1) < p.EPS and p.CYCLE * p.HZ == p.PERIOD
            and p.drain == p.post + design["drain_after_post_s"], "仿真时钟与设计文件不一致")
    return p


def read_plans(folder, seed, design, p):
    meta = read_json(folder / "inputs.json")
    require(meta["seed"] == seed and meta["window"] == design["window"]
            and meta["design"] == design["design"]
            and meta["last_demand_before_s"] == p.demand_end, f"{folder} 参数不匹配")
    for name in ("manifest.csv", "flow.rou.xml", "dedicated/road.net.xml", "shared/road.net.xml"):
        require(sha(folder / name) == meta["sha256"][name], f"输入发生变化 {folder / name}")
    if p.terminal_event:
        route = ET.parse(folder / "flow.rou.xml").find("route")
        require(route is not None and route.get("edges", "").split() == list(p.NETWORK_EDGES),
                f"{folder} 路径必须依次通过 E0、E1、E2")
        for mode in ("dedicated", "shared"):
            root = ET.parse(folder / mode / "road.net.xml").getroot()
            require({e.get("id") for e in root.findall("edge")} == set(p.NETWORK_EDGES)
                    and [tl.get("id") for tl in root.findall("tlLogic")] == [p.TLS_ID],
                    f"{folder}/{mode} 路网或信号灯不匹配")
    plans = pd.read_csv(folder / "manifest.csv", index_col="id")
    require(len(plans) == meta["n_plans"] and plans.index.is_unique
            and plans.type.isin(p.NAMES).all()
            and plans.planned_s.between(0, p.demand_end, inclusive="left").all()
            and np.allclose(plans.planned_tick, plans.planned_s * p.HZ, atol=p.EPS, rtol=0),
            f"{folder} 清单无效")
    headways = plans.loc[plans.type == "bus", "planned_s"].sort_values().diff().dropna()
    require(np.allclose(headways, p.BUS_HEADWAY, atol=p.EPS, rtol=0), f"{folder} 公交排班间隔不符")
    return plans, meta["sha256"]


def check_completion(case, t, plans, p, r):
    """Validate the full manifest before selecting completed trips for analysis."""
    entered, finished = t.depart.notna(), t.exit.notna()
    required = plans.planned_tick < p.end * p.HZ if p.STOP_AFTER_COHORT else pd.Series(True, index=t.index)
    missing = t.index[required & ~finished]
    require(not len(missing), f"{case} 目标行程未完成 {len(missing)} 辆 {list(missing[:5])}")
    require((~finished | entered).all() and (~t.cross.notna() | entered).all()
            and entered.sum() == r["entered"] and finished.sum() == r["observations"].get("exited", 0)
            and p.end * p.HZ <= r["last_tick"] <= p.limit * p.HZ,
            f"{case} 入网、到达记录或终止时刻不符")
    if p.STOP_AFTER_COHORT or "completion" in r:
        expected = dict(mode="cohort" if p.STOP_AFTER_COHORT else "full", required=int(required.sum()),
                        background_planned=int((~required).sum()))
        last = max(p.end * p.HZ, t.loc[required, "exit_tick"].max())
        require(r.get("completion") == expected and last == r["last_tick"]
                and finished.equals(t.exit_tick.notna())
                and (t.loc[finished, "exit_tick"] <= last).all()
                and (t.loc[entered, "depart"] * p.HZ < last).all(), f"{case} 完成范围或结束时步异常")
    return entered, finished


def verify_arrivals(case, t, p, unfinished):
    """TraCI delivers arrivals after the step that TripInfo labels with its starting time."""
    require({"exit_tick", "last_x"} <= set(t.columns), f"{case} 缺少 E2 到达记录")
    require(np.allclose(t.exit_tick / p.HZ, t.exit, atol=p.EPS, rtol=0)
            and (t.last_x >= p.LINE - p.EPS).all()
            and (t.last_x <= p.EXIT + p.EPS).all()
            and (p.EXIT - t.last_x <= t.desired_speed * p.DT + p.ARRIVAL_EPS + p.EPS).all(),
            f"{case} 终点到达事件与最后一次车辆位置不符")
    observed, pending = {}, set()
    for _, node in ET.iterparse(case / "tripinfo.xml", events=("end",)):
        if node.tag != "tripinfo":
            continue
        vid = node.get("id")
        require(vid not in observed and vid not in pending, f"{case}/{vid} TripInfo 重复")
        when = float(node.get("arrival"))
        if when < 0:
            # SUMO writes vehicles still on the network with vaporized="" or "end".
            require(when == -1 and vid in unfinished and node.get("vaporized", "") in ("", "end")
                    and abs(float(node.get("depart")) - unfinished[vid]) <= p.EPS,
                    f"{case}/{vid} 未完成记录与在途背景车不符")
            pending.add(vid)
        else:
            require(not node.get("vaporized"), f"{case}/{vid} 非正常到达")
            observed[vid] = (when, node.get("arrivalLane"), float(node.get("arrivalPos")))
        node.clear()
    require(t.index.is_unique and set(observed) == set(t.index) and pending == set(unfinished),
            f"{case} 出段清单或在途车辆与 TripInfo 不一致")
    for row in t.itertuples():
        when, lane, pos = observed[row.Index]
        require(lane == f"E2_{row.final_lane}" and abs(pos - p.E2_LENGTH) < p.EPS
                and abs(when + p.DT - row.exit) <= p.EPS,
                f"{case}/{row.Index} 到达时刻、位置或车道与 TripInfo 不符")


def read_case(case, p, seed, design, plans, hashes):
    r, runtime = read_json(case / "run.json"), read_json(case / "runtime.json")
    opt = runtime["options"]
    require(r["seed"] == seed == int(opt["seed"]) and r["group"] == case.name
            and r["code"] == design["code"] and r["profile"] == p.VEHICLE_PROFILE
            and r["manifest"] == hashes["manifest.csv"] and r["demand"] == hashes["flow.rou.xml"]
            and r["config"] == sha(case / "case.sumocfg") and runtime["version"] == "SUMO " + p.VERSION
            and float(opt["step-length"]) == p.DT and float(opt["lanechange.duration"]) == p.MOVE,
            f"{case} 实际配置或清单发生变化")
    require(not (case / "failure.json").exists() and not r["counts"].get("issues", 0)
            and pd.read_csv(case / "issues.csv").empty
            and max(r["residual"]["identity"], r["residual"]["first_step"]) <= 1e-8,
            f"{case} 记录车道、跟驰或轨迹问题，请查看 issues.csv 和 run.json")
    t = pd.read_csv(case / "trips.csv", index_col="id", float_precision="round_trip")
    require(len(t) == len(plans) == r["planned"]
            and t.index.equals(plans.index) and t.type.equals(plans.type)
            and t.lane.equals(plans.initial_lane), f"{case} 计划与实际车辆未全部一一配对")
    entered, finished = check_completion(case, t, plans, p, r)
    require(np.allclose(t.planned, plans.planned_s, atol=p.EPS, rtol=0), f"{case} 计划时刻不匹配")
    unfinished = t.loc[entered & ~finished, "depart"].to_dict()
    t = t.loc[entered]
    if "verified_vehicles" in runtime:
        require(runtime["verified_vehicles"] == len(t), f"{case} 入网核验数量不符")
    for name in ("speed_factor", "desired_speed"):
        require(np.allclose(t[name], plans.loc[entered, name], atol=p.EPS, rtol=0), f"{case} 车辆速度参数不匹配")
    expected = np.where(t.type.eq("bus"), p.BUS_V, p.V * np.minimum(1.0, t.speed_factor))
    require(t.speed_factor.between(*p.HDV_FACTOR_BOUNDS).all()
            and t.loc[t.type != "hdv", "speed_factor"].eq(1).all()
            and np.allclose(t.desired_speed, expected, atol=p.EPS, rtol=0), f"{case} 限速或速度因子不一致")
    require((t.planned <= t.depart + p.EPS).all(), f"{case} 车辆提前入网")
    entered_types = t.type.value_counts()
    t = t.loc[t.exit.notna()].copy()
    require((t.depart <= t.cross).all()
            and (t.cross < t.exit).all() and (t.exit <= p.limit).all()
            and t.phase.isin(["G", "y"]).all() and t.final_lane.isin([0, 1, 2]).all(),
            f"{case} 存在未出段或过线异常的车辆，请查看 trips.csv 和 DRAIN 设置")
    require((t.loc[t.type == "bus", "final_lane"] == 0).all()
            and (t.loc[t.type == "hdv", "final_lane"] != 0).all()
            and (case.name != "A" or (t.loc[t.type != "bus", "final_lane"] != 0).all()),
            f"{case} 出段车道权限异常")
    for col in ("stops", "final_lane", "exit_tick"):
        if col in t:
            require(t[col].mod(1).eq(0).all(), f"{case} 非整数 {col}")
            t[col] = t[col].astype("int64")
    if p.terminal_event:
        require(runtime.get("signal") == p.TLS_ID, f"{case} 信号灯应位于 J2")
        verify_arrivals(case, t, p, unfinished)
    for k, name in enumerate(p.NAMES):
        count = int(entered_types.get(name, 0))
        if count:
            v = runtime["types"][name]
            require(v["Count"] == count and v["CarFollowModel"] == p.FOLLOW_MODEL[k]
                    and abs(v["MaxSpeed"] - p.MAX_SPEED[k]) < p.EPS
                    and r["max_speed_mps"][name] <= p.MAX_SPEED[k] + p.EPS, f"{case} {name} 车型或限速异常")
    return t, r


def log_messages(case, p, seed):
    rows = []
    pattern = (r"Warning: Vehicle '(.+?)' performs emergency braking on lane '(.+?)' "
               r"with decel=([\d.]+), wished=([\d.]+), severity=([\d.]+), time=([\d.]+)\.")
    for line in (case / "sumo.log").read_text("utf-8", errors="replace").splitlines():
        if not line.strip():
            continue
        if re.search(r"\b(teleporting|teleport|collision|error)\b", line, re.I):
            raise ValueError(f"{case} 存在须先排查的 SUMO 记录 {line}")
        row = dict(seed=seed, group=case.name, message=line, verified=False)
        if (m := re.fullmatch(pattern, line)):
            vid, lane, decel, wished, severity, time = m.groups()
            row.update(id=vid, lane=lane, decel=float(decel), wished=float(wished), severity=float(severity),
                       time_s=float(time), tick=round(float(time) * p.HZ))
        rows.append(row)
    return rows


def check_warning(row, frames, p):
    """SUMO 的日志时刻对应更新前一步，比较相邻两帧的实际减速度。"""
    t = row["tick"]
    pair = frames[(frames["id"] == row["id"].encode()) & (frames["tick"] >= t) & (frames["tick"] <= t + 1)]
    if pair["tick"].tolist() != [t, t + 1]:
        return
    a, b = pair
    k = int(a["kind"])
    braking = float((a["v"] - b["v"]) / p.DT)
    row.update(type=p.NAMES[k], x_m=a["x"], measured_mps2=braking,
               verified=abs(braking - row["decel"]) <= 0.005 + p.EPS
               and int(a["lane"]) == int(row["lane"].rsplit("_", 1)[-1])
               and braking <= p.EMERGENCY[k] + p.EPS and braking > p.DECEL[k])
    front = frames[(frames["tick"] == t) & (frames["x"] > a["x"]) & ((frames["mask"] & a["mask"]) != 0)]
    if len(front):
        leader = front[front["x"].argmin()]
        row.update(leader=leader["id"].decode(), gap_m=leader["x"] - p.LENGTH[leader["kind"]] - a["x"])


def inspect_frames(case, p, run, messages, *, passages=None, full=True):
    """分块读取全程轨迹。占用统计只用主窗、停止线上游、车身实际覆盖车道 0 的时刻。"""
    n = p.observe * p.HZ
    bus, cav = np.zeros(n, bool), np.zeros(n, bool)
    stock = np.zeros(n, int)
    speed = np.zeros(n)
    counts, peaks = np.zeros(3, np.int64), np.zeros(3)
    green, alerts = [], []
    ticks = {r["tick"] + k for r in messages if "tick" in r for k in (0, 1)}
    for f in read_frames(case / "frames.bin.gz"):
        if passages is not None:
            passages.observe(f)
        if not full:
            continue
        k, t, x, v = (f[s] for s in ("kind", "tick", "x", "v"))
        require(np.isfinite(v).all() and (v >= -p.EPS).all(), f"{case} 轨迹速度异常")
        for i in range(3):
            values = v[k == i]
            counts[i] += len(values)
            peaks[i] = max(peaks[i], values.max(initial=0))
        right = (f["mask"] & 1) != 0
        require(not np.any(right & (k == p.HDV)) and not np.any(~right & (k == p.BUS))
                and (case.name != "A" or not np.any(right & (k == p.CAV))), f"{case} 车道权限异常")
        active = (t >= p.warm * p.HZ) & (t < p.end * p.HZ)
        valid = active & (x < p.EXIT)
        index = t[valid].astype(np.int64) - p.warm * p.HZ
        stock += np.bincount(index, minlength=n)
        speed += np.bincount(index, weights=v[valid], minlength=n)
        lane0 = active & right & (x < p.LINE)
        bus[t[lane0 & (k == p.BUS)] - p.warm * p.HZ] = True
        cav[t[lane0 & (k == p.CAV)] - p.warm * p.HZ] = True
        green.append(f[(k == p.CAV) & (f["lane"] == 0) & (t % p.PERIOD == 0) & (x < p.LINE)][["tick", "x"]].copy())
        if ticks:
            alerts.append(f[np.isin(t, list(ticks))].copy())
    if not full:
        return None
    require(counts.sum() == run["counts"].get("frame_rows", 0)
            and (peaks <= np.asarray(p.MAX_SPEED) + p.EPS).all()
            and np.allclose(peaks, [run["max_speed_mps"][k] for k in p.NAMES], atol=p.EPS, rtol=0),
            f"{case} 轨迹行数或实测最高速度异常")
    if alerts:
        selected = np.concatenate(alerts)
        for row in messages:
            if "tick" in row:
                check_warning(row, selected, p)
    by_green = {}
    if green:
        for row in np.concatenate(green):
            by_green.setdefault(int(row["tick"]), []).append(float(row["x"]))
    return dict(bus=bus, cav=cav, green=by_green, stock=stock.mean(),
                speed=speed.sum() / stock.sum() if stock.sum() else np.nan,
                frame_rows=int(counts.sum()))
