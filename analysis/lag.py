"""按原批次参数复查 C 的动态审批和逐班实测偏差，不影响在线控制。"""
import numpy as np
import pandas as pd

from .data import require


def budget(cross, p):
    green_end = np.floor(cross / p.CYCLE) * p.CYCLE + p.GREEN
    return np.clip(green_end - cross - p.RESERVE, 0., p.DELAY_MAX)


def check_recovery(a, needs, p):
    """A stopped service cannot use the moving-service allowance, or vice versa."""
    use = needs & a.ref_stops.gt(0)
    if not getattr(p, "STOP_RECOVERY", False):
        require(not use.any() and ("recovery" not in a or a.recovery.eq(0).all()),
                "未启用位置恢复却放宽了停车班次")
        return use
    require("recovery" in a and a.recovery.eq(use.astype(int)).all(), "恢复审批标记与位置偏差不符")
    r = a[use]
    if r.empty:
        return use
    green = np.floor(r.ref_cross / p.CYCLE) * p.CYCLE
    clock = green * p.HZ - p.STOP_TICKS
    require(r.recovery_tick.eq(clock).all() and r.tick.lt(clock).all() and r.entry_tick.le(clock).all()
            and r.ref_v_min.between(0, p.LOW, inclusive="left").all()
            and (r.lag_limit - p.LAG_MAX).abs().le(p.EPS).all(), "恢复时刻、参考停车或基础上限不符")
    # Pilot batches predate the step margin. Check each batch with its own rule.
    margin = getattr(p, "RECOVERY_GREEN_STEPS", 0) / p.HZ
    for kind in ("normal", "slow"):
        t = r[kind + "_cav_cross"]
        require((t >= r.tick/p.HZ).all() and (t < green).all() and (t % p.CYCLE < p.GREEN-p.EPS).all()
                and (t % p.CYCLE <= p.GREEN-margin+p.EPS).all()
                and r[kind + "_stop_error"].between(0, p.LAG_MAX+p.EPS).all()
                and r[kind + "_stop_speed"].between(0, p.LOW, inclusive="left").all()
                and r[kind + "_late_lag"].between(0, p.LAG_MAX+p.EPS).all()
                and r[kind + "_cav_ahead"].eq(0).all()
                and (r[kind + "_cross"] >= green-p.EPS).all(),
                f"{kind} 预测未满足绿灯、停车、排位或后续位置恢复条件")
    return use


def check_approvals(a, commands, p):
    """一份申请可对应多班公交。逐班检查，再按发令计数。"""
    keys = ["tick", "id", "application"]
    c = commands[commands.dst.eq(0)].rename(columns={"t_c": "tick"})
    require(c.tick.is_unique and c.application.is_unique, "同一步或同一申请重复发令")
    if a.empty:
        require(c.empty, "借道指令缺少逐班审批记录")
        return dict(extra_issued=0, extra_confirmed=0, extra_min_margin_s=np.nan,
                    recovery_issued=0, recovery_confirmed=0)
    require(not a.duplicated(keys + ["entry_tick"]).any(), "逐班审批记录重复")
    lag = np.maximum(a.normal_lag, a.slow_lag)
    needs = lag > p.LAG_MAX + p.EPS
    restored = check_recovery(a, needs, p)
    margin = a.deadline - np.maximum(a.normal_cross, a.slow_cross)
    delta = budget(a.ref_cross, p)
    upper = np.maximum(p.LAG_MAX, a.ref_v_min * np.maximum(0., delta - p.LAG_MARGIN_S))
    require(np.isfinite(a.select_dtypes(include="number").to_numpy()).all()
            and (a.deadline - a.ref_cross - delta).abs().le(p.EPS).all()
            and a.extended.eq(needs.astype(int)).all()
            and ((a.lag_limit - p.LAG_MAX).abs().le(p.EPS)
                 | ((a.lag_limit - upper).abs().le(p.EPS) & a.ref_stops.eq(0))).all()
            and (lag.le(a.lag_limit + p.EPS) | restored).all() and margin.ge(-p.EPS).all()
            and a.hold_cross.le(a.deadline + p.EPS).all()
            and np.maximum(a.normal_stops, a.slow_stops).le(a.ref_stops).all(),
            "审批记录违反逐班预测约束")
    require(margin[needs].ge(p.LAG_MARGIN_S - p.EPS).all()
            and a.loc[needs, "gain_m"].gt(0).all(),
            "补充审批缺少过线余量或正收益")
    approved = a.groupby(keys, as_index=False).extended.max()
    paired = c.merge(approved, on=keys, validate="1:1")
    require(len(paired) == len(c) == len(approved) and paired.supplemented.eq(paired.extended).all(),
            "补充审批记录与发令不符")
    start, end = p.warm * p.HZ, p.end * p.HZ
    ex = paired[paired.tick.between(start, end, inclusive="left") & paired.extended.eq(1)]
    recovered = ex[ex.application.isin(a.loc[restored, "application"])]
    return dict(extra_issued=len(ex), extra_confirmed=int(ex.status.eq("confirmed").sum()),
                recovery_issued=len(recovered), recovery_confirmed=int(recovered.status.eq("confirmed").sum()),
                extra_min_margin_s=margin[needs & a.tick.between(start, end, inclusive="left")].min())


def observed(buses, frames, p):
    """单独报告实际偏差，保留相对 A 的效益口径。可观测记录未覆盖截止时刻时留空。"""
    b = buses[["id", "planned", "ref_cross", "ref_stops", "uncertain", "ref_lag",
               "a_cross", "cross", "added_s"]].copy().set_index("id")
    delta = budget(b.ref_cross, p)
    b["deadline_s"] = b.ref_cross + delta
    last = np.ceil(b.deadline_s * p.HZ - p.EPS)
    f = frames[frames.id.isin(b.index)]
    before = f[f.tick <= f.id.map(last)]
    speeds = before.groupby("id").rv.min()
    b["ref_v_min"] = speeds.where(before.groupby("id").tick.max().eq(last))
    can_extend = b.ref_stops.eq(0) & b.uncertain.eq(0) & delta.gt(p.LAG_MARGIN_S)
    b["lag_limit_m"] = np.maximum(p.LAG_MAX, b.ref_v_min * (delta - p.LAG_MARGIN_S)).where(can_extend, p.LAG_MAX)
    for col, diff in (("lag_excess_m", b.ref_lag - b.lag_limit_m),
                      ("deadline_excess_s", b.cross - b.deadline_s)):
        b[col] = diff.mask(diff <= p.EPS, 0.)
    return b.reset_index()


def virtual_checks(table, frames, requests, p):
    """Offline only. Pair main-window decisions with observed main-cohort buses.

    A provisional reference may legitimately differ from the one made later.
    Compare limits only when the reference crossing agrees, coverage is
    complete and the on-road reference qualifies for a dynamic limit.
    """
    out = table.copy()
    entry = frames.groupby("id").tick.min()
    out["entry_tick"] = out.id.map(entry)
    # A duplicated entry tick cannot identify a unique bus.
    valid = (out.entry_tick.notna() & ~out.entry_tick.duplicated(keep=False)
             & out.lag_limit_m.gt(p.LAG_MAX + p.EPS))
    actual = out.loc[valid, ["entry_tick", "ref_cross", "lag_limit_m"]]
    main = requests.tick.between(p.warm*p.HZ, p.end*p.HZ, inclusive="left")
    virtual = requests.loc[main & requests.bus.eq("virtual")]
    matches = virtual.merge(actual, on="entry_tick", suffixes=("", "_actual"), validate="m:1")
    matches = matches[(matches.ref_cross - matches.ref_cross_actual).abs() <= p.EPS]
    mismatch = (matches.lag_limit - matches.lag_limit_m).abs().gt(p.EPS)
    for key, sample in (("virtual_checks", matches),
                        ("virtual_zero_vmin", matches[matches.ref_v_min.eq(0)]),
                        ("virtual_limit_mismatch", matches[mismatch])):
        counts = sample.groupby("entry_tick").size()
        out[key] = out.entry_tick.map(counts).fillna(0).astype(int)
    return out


def observed_recovery(table, buses, frames, admissions, p):
    """Keep full-trip peaks. Audit the fixed final red interval separately.

    Match all relevant commands, including warm-up decisions for a bus
    scheduled just inside the window. Only an observed green can certify rank.
    """
    out = table.copy().set_index("id")
    use = admissions[admissions.recovery.eq(1)]
    out["recovery_checks"] = out.entry_tick.map(use.groupby("entry_tick").size()).fillna(0).astype(int)
    out["recovery_applicable"] = 0
    out["post_limit_excess_m"] = out.lag_excess_m
    cols = ["recovery_tick", "stop_error_m", "stop_speed_mps", "late_lag_m", "ahead_at_green",
            "restored", "recovery_cross_ok"]
    for key in cols:
        out[key] = np.nan
    by_id = buses.set_index("id")
    observed = frames[frames.id.isin(out.index)].groupby("id", sort=False)
    for service, r in out[out.ref_stops.gt(0) & out.uncertain.eq(0)].iterrows():
        green = int(r.ref_cross // p.CYCLE) * p.CYCLE * p.HZ
        start = green - p.STOP_TICKS
        f = observed.get_group(service)
        stop = f[f.tick.between(start, green)]
        if len(stop) != p.STOP_TICKS + 1 or not stop.rv.lt(p.LOW).all():
            continue
        last = int(np.ceil(r.cross*p.HZ-p.EPS))
        late = f[f.tick.between(start, last)]
        if len(late) != last-start+1:
            continue
        err = (stop.rx-stop.x).abs().max()
        speed = stop.v.max()
        lag = max(0., (np.minimum(p.LINE, late.rx) - np.minimum(p.LINE, late.x)).max())
        same = by_id.at[service, "green"]*p.HZ == green
        ahead = by_id.at[service, "locked_n"] if same else np.nan
        restored = (float(err <= p.LAG_MAX+p.EPS and speed < p.LOW and stop.x.lt(p.LINE).all()
                          and lag <= p.LAG_MAX+p.EPS and ahead == 0) if pd.notna(ahead) else np.nan)
        out.loc[service, "recovery_applicable"] = 1
        excess = lag - p.LAG_MAX
        out.loc[service, "post_limit_excess_m"] = excess if excess > p.EPS else 0.
        out.loc[service, cols] = (start, err, speed, lag, ahead, restored,
                                  float(green/p.HZ-p.EPS <= r.cross <= r.deadline_s+p.EPS))
    return out.reset_index()


def audit(case, buses, p):
    a = pd.read_csv(case / "admissions.csv", float_precision="round_trip")
    c = pd.read_csv(case / "actions.csv")
    summary = check_approvals(a, c, p)
    frames = pd.read_csv(case / "bus.csv.gz", usecols=["id", "tick", "rv", "rx", "x", "v"], float_precision="round_trip")
    columns = ["tick", "bus", "entry_tick", "ref_cross", "ref_v_min", "lag_limit"]
    requests = pd.read_csv(case / "requests.csv.gz", usecols=columns, float_precision="round_trip")
    main = a.tick.between(p.warm*p.HZ, p.end*p.HZ, inclusive="left")
    summary["virtual_extra_issued"] = int(a.loc[
        main & a.bus.eq("virtual") & a.extended.eq(1), "application"
    ].nunique())
    table = virtual_checks(observed(buses, frames, p), frames, requests, p)
    if getattr(p, "STOP_RECOVERY", False):
        table = observed_recovery(table, buses, frames, a, p)
    return summary, table
