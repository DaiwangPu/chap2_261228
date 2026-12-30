"""以整份需求清单为配对单位。只使用已完成的原始文件，仿真程序无需运行。"""
from concurrent.futures import ProcessPoolExecutor
import os

import numpy as np
import pandas as pd

import config as cfg
from . import corridor, data, metrics
from .data import require


def timing(case, run, p):
    """Keep wall time and the observed-clock substeps separate. Support old batches."""
    out = dict(runtime_s=run["runtime_s"], runtime_min=run["runtime_s"]/60,
               ticks=run["last_tick"], full_step_ms=run["runtime_s"]*1000/run["last_tick"])
    if "timing" not in run:
        return out
    raw = np.load(case / "times_s.npy", allow_pickle=False)
    require(raw.shape == (out["ticks"], 3) and np.isfinite(raw).all() and (raw >= 0).all()
            and np.all(raw[:, 0] >= raw[:, 1]+raw[:, 2]), f"{case} 时步耗时记录异常")
    obs = raw[max(0, p.warm*p.HZ-1):p.end*p.HZ-1]
    for i, name in enumerate(("step", "mobil", "manager")):
        values = obs[:, i]*1000
        for key, value in dict(n=len(values), mean_ms=values.mean(), max_ms=values.max(),
                               p95_ms=np.quantile(values, .95), p99_ms=np.quantile(values, .99),
                               over_step=np.count_nonzero(values > 1000*p.DT)).items():
            require(abs(run["timing"][name][key]-value) < 1e-7, f"{case} 耗时摘要与时步不符")
            out[f"{name}_{key}"] = value
    for key in ("project_K", "project_V", "project_I", "project_slow", "project_O",
                "lane_cells", "lane_steps", "coupled_cells", "coupled_extensions", "ready"):
        out[key] = run["counts"].get(key, 0)
    return out


def extract(job):
    raw, seed, design, check_frames, block = job
    folder = raw / f"s{seed}"
    p = data.parameters(design)
    plans, hashes = data.read_plans(folder, seed, design, p)
    previous = None
    if p.ab_batch:
        reference = data.source_raw(raw, p, "A")
        previous = data.read_json(reference / "design.json")
        prior = reference / folder.name
        origin, old_hashes = data.read_plans(prior, seed, previous, data.parameters(previous))
        require(origin.equals(plans) and hashes == old_hashes
                and data.sha(prior/"C"/"case.sumocfg") == data.sha(folder/"C"/"case.sumocfg"),
                f"s{seed} 的车辆清单、路网或配置不一致")
    tables = {key: [] for key in ("runs", "vehicles", "buses", "cycles", "blocks", "audit")}
    notes = []
    base_trace = base_positions = None
    for group in p.GROUPS:
        tag = dict(seed=seed, group=group)
        case = data.source_raw(raw, p, group) / folder.name / group
        source = previous if previous and group != "C" else design
        t, run = data.read_case(case, p, seed, source, plans, hashes)
        h = metrics.select(t, p)
        warnings = data.log_messages(case, p, seed)
        marks = corridor.Passages(p) if p.terminal_event else None
        trace = (data.inspect_frames(case, p, run, warnings, passages=marks, full=check_frames)
                 if check_frames or marks is not None else None)
        if marks is not None:
            corridor.measure(h, marks.locate(t), p)
        notes.extend(warnings)
        if group == "A":
            base, a, base_trace = t, h, trace
        if marks is not None:
            corridor.pair_sections(h, a, p)
        pair, b = metrics.pairs(h, a, p)
        b, pos, service = metrics.bus_service(case, b, t, base, base_positions, trace, p)
        if group == "A":
            base_positions, guard = pos, b.guard_s
        b["signed_guard_s"] = b.guard_s - guard
        b.loc[b.signed_guard_s.abs() <= p.EPS, "signed_guard_s"] = 0.0
        b["guard_added_s"] = b.signed_guard_s.clip(lower=0)
        r, v = metrics.outcomes(case, t, h, a, pair, trace, base_trace, p, plans)
        if marks is not None:
            require(np.allclose(b.j1_s, b.guard_s, atol=p.EPS, rtol=0), "公交 J1 时刻与独立轨迹不符")
            corridor.add_metrics(r, h, p)
        cycles = metrics.intervals(t, h, b, p)
        blocks = metrics.intervals(t, h, b, p, block)
        for df in (cycles, blocks):
            require(df.crossed.sum() == r["crossed"] and df.planned.sum() == r["planned"]
                    and df.bus_n.sum() == len(b) and df.seconds.sum() == p.observe,
                    f"{case} 分段统计与主窗不符")
        r.update(service, bus_guard_added_s=b.guard_added_s.mean(), cycles=len(cycles),
                 rate=p.SOCIAL_FLOW, warm=p.warm, observe=p.observe, warnings=len(warnings))
        # 兼容正式批次以实际断面位置命名的字段。
        r[f"bus_{p.CUTOFF:g}_added_s"] = r["bus_guard_added_s"]
        audit = dict(plans=len(plans), entered=run["entered"], exited=run["observations"].get("exited", 0),
                     required=run.get("completion", {}).get("required", len(plans)),
                     main_plans=int(plans.planned_s.between(p.warm, p.end, inclusive="left").sum()),
                     main_exited=len(h), unfinished_background=len(plans)-len(t),
                     skipped_long_checks=run["counts"].get("skipped_long_checks", 0),
                     last_s=run["last_tick"] / p.HZ,
                     frame_rows=run["counts"].get("frame_rows", 0), frames_checked=check_frames,
                     warnings=len(warnings), warnings_checked=sum(z["verified"] for z in warnings),
                     cutoff_total=r["cutoff_total"], pending_after_post=r["n_pending_after_post"])
        require(audit["main_plans"] == audit["main_exited"], f"{case} 主窗行程不完整")
        audit.update(timing(case, run, p))
        if group == "C" and getattr(p, "DYNAMIC_LAG", False):
            from .lag import audit as audit_lag

            extra, lag_table = audit_lag(case, b, p)
            audit.update(extra)
            tables["lag_audit"] = [lag_table.assign(seed=seed, group=group)]
        if group == "C" and getattr(p, "TIME_RANKING", False):
            from .order import audit as audit_order

            extra, grants = audit_order(case, p, run, t)
            audit.update(extra)
            tables["ranked_grants"] = [grants.assign(seed=seed, group=group)]
        audit.update(source_batch=source["name"], source_code=run["code"],
                     section_trips=len(t) if marks is not None else 0)
        for k in p.NAMES:
            audit[k + "_max_kmh"] = run["max_speed_mps"][k] * 3.6 if (t.type == k).any() else np.nan
        for key, table in (("runs", pd.DataFrame([r])), ("vehicles", v), ("buses", b),
                           ("cycles", cycles), ("blocks", blocks), ("audit", pd.DataFrame([audit]))):
            for col, value in reversed(tag.items()):
                table.insert(0, col, value)
            tables[key].append(table)
    return {k: pd.concat(v, ignore_index=True) for k, v in tables.items()}, notes


def collect(raw, design):
    seeds = sorted(design["seeds"])
    jobs = [(raw, seed, design, cfg.CHECK_FRAMES, cfg.BLOCK_S) for seed in seeds]
    count = min(len(jobs), cfg.JOBS, 61 if os.name == "nt" else cfg.JOBS)
    warnings = []
    tables = {}

    def receive(results):
        for seed, (group, notes) in zip(seeds, results, strict=True):
            for key, table in group.items():
                tables.setdefault(key, []).append(table)
            warnings.extend(notes)
            print(f"已核对 {len(tables['runs'])}/{len(jobs)} 份清单，s{seed}，日志 {len(notes)} 条。", flush=True)

    if count == 1:
        receive(map(extract, jobs))
    else:
        with ProcessPoolExecutor(max_workers=count) as pool:
            receive(pool.map(extract, jobs))
    result = {key: pd.concat(parts, ignore_index=True) for key, parts in tables.items()}
    result["warnings"] = (pd.DataFrame(warnings) if warnings else
                          pd.DataFrame(columns=["seed", "group", "message", "verified"]))
    return result


def interval(draw):
    if draw is None:
        return np.nan, np.nan
    tail = (1 - cfg.CONFIDENCE) / 2
    return tuple(np.quantile(draw, [tail, 1 - tail]))


def paired(runs, eps):
    """只使用同一指标三组均非缺失的种子。单种子保留点估计，区间标空。"""
    require(len(runs) == 3 * runs.seed.nunique() and not runs.duplicated(["seed", "group"]).any(),
            "缺少完整配对清单")
    columns = list(cfg.GROUPS)
    fields = [key for key in runs.select_dtypes(include="number")
              if key not in {"seed", "rate", "warm", "observe", "frame_rows"}]
    samples, means, contrasts = {}, [], []
    for key in fields:
        w = runs.pivot(index="seed", columns="group", values=key)[columns].sort_index()
        w = w.replace([np.inf, -np.inf], np.nan).dropna()
        n = len(w)
        values = w.to_numpy(dtype=float)
        if n > 1 and n not in samples:
            samples[n] = np.random.default_rng(cfg.BOOT_SEED).integers(0, n, (cfg.BOOT_N, n))
        draws = values[samples[n]].mean(axis=1) if n > 1 else None
        for i, g in enumerate(columns):
            series = w[g]
            lo, hi = interval(draws[:, i] if n > 1 else None)
            means.append(dict(group=g, field=key, n=n, mean=series.mean(), sd=series.std(),
                              lo=lo, hi=hi, minimum=series.min(), maximum=series.max()))
        for g, h in (("C", "A"), ("B", "A"), ("C", "B")):
            left, right = columns.index(g), columns.index(h)
            difference = w[g] - w[h]
            avg, baseline = difference.mean(), w[h].mean()
            d = draws[:, left] - draws[:, right] if n > 1 else None
            lo, hi = interval(d)
            stable = baseline > eps and (n == 1 or np.all(draws[:, right] > eps))
            pct = 100 * avg / baseline if stable else np.nan
            rel_lo, rel_hi = interval(100 * d / draws[:, right] if n > 1 and stable else None)
            if "social_j2_time_s" in runs:
                main = key in {"flow_social", "social_j2_road_time_s", "social_j2_road_delay_s",
                               "social_j2_time_s", "social_j2_delay_s", "bus_j2_time_s",
                               "bus_j2_delay_s", "bus_added_s"}
            else:
                main = (g + h, key) in {("CA", "all_time_s"), ("CB", "social_time_s"), ("CB", "bus_added_s")}
            contrasts.append(dict(pair=g+h, field=key, n=n, level=w[g].mean(), base=baseline, delta=avg,
                                  lo=lo, hi=hi, relative_pct=pct, relative_lo=rel_lo, relative_hi=rel_hi,
                                  principal=main, sd=difference.std(), minimum=difference.min(),
                                  maximum=difference.max(), constant=bool(n and difference.max()-difference.min() <= eps),
                                  positive=(difference > eps).sum(), negative=(difference < -eps).sum(),
                                  zero=(difference.abs() <= eps).sum()))
    return pd.DataFrame(means), pd.DataFrame(contrasts)


def by_person(vehicles, p):
    """逐车统计只作分布解释，主表始终先求每份清单的平均。"""
    key = ["seed", "id"]
    rows = []
    for kind in ("social", "cav", "hdv"):
        s = vehicles[vehicles.type.ne("bus") if kind == "social" else vehicles.type.eq(kind)]
        if s.empty:
            continue
        wide = s.pivot(index=key, columns="group", values="j2_time_s" if "j2_time_s" in s else "elapsed")
        require(wide.notna().all().all(), "逐车配对缺失")
        for pair in ("CA", "BA", "CB"):
            x = wide[pair[1]] - wide[pair[0]]
            rows.append(dict(pair=pair, type=kind, n=len(x), saving_s=x.mean(),
                             faster=(x > p.DT + p.EPS).sum(), slower=(x < -p.DT - p.EPS).sum(),
                             within=(x.abs() <= p.DT + p.EPS).sum()))
    return pd.DataFrame(rows, columns=["pair", "type", "n", "saving_s", "faster", "slower", "within"])


def thresholds(buses, p):
    rows = []
    for g in p.GROUPS:
        b = buses[buses.group == g]
        for cut in sorted({0, p.DT, *cfg.BUS_THRESHOLDS}):
            n = int((b.added_s > cut + p.EPS).sum())
            rows.append(dict(group=g, threshold_s=cut, above=n, buses=len(b),
                             pct=100 * n / len(b) if len(b) else np.nan))
    return pd.DataFrame(rows)


def study(raw, design):
    tables = collect(raw, design)
    p = data.parameters(design)
    tables["summary"], tables["comparisons"] = paired(tables["runs"], p.EPS)
    tables["bus_thresholds"] = thresholds(tables["buses"], p)
    tables["people"] = by_person(tables["vehicles"], p)
    if p.terminal_event:
        tables["segments"] = corridor.segment_table(tables["runs"], p)
        tables["bus_distribution"], tables["bus_bins"] = corridor.distribution(
            tables["buses"], p, cfg.BUS_THRESHOLDS)
        primary = ["seed", "group", "flow_social", "social_j2_road_time_s", "social_j2_road_delay_s",
                   "social_entry_time_s", "social_j2_time_s", "social_j2_delay_s",
                   "bus_j2_time_s", "bus_j2_delay_s", "bus_added_s"]
        r = tables["runs"]
        tables["runs"] = r[primary + [k for k in r if k not in primary]]
    return tables
