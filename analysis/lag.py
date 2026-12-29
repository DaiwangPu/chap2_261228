"""按原批次参数复查 C 的动态审批和逐班实测偏差，不影响在线控制。"""
import numpy as np
import pandas as pd

from .data import require


def budget(cross, p):
    green_end = np.floor(cross / p.CYCLE) * p.CYCLE + p.GREEN
    return np.clip(green_end - cross - p.RESERVE, 0., p.DELAY_MAX)


def check_approvals(a, commands, p):
    """一份申请可对应多班公交。逐班检查，再按发令计数。"""
    keys = ["tick", "id", "application"]
    c = commands[commands.dst.eq(0)].rename(columns={"t_c": "tick"})
    require(c.tick.is_unique and c.application.is_unique, "同一步或同一申请重复发令")
    if a.empty:
        require(c.empty, "借道指令缺少逐班审批记录")
        return dict(extra_issued=0, extra_confirmed=0, extra_min_margin_s=np.nan)
    require(not a.duplicated(keys + ["entry_tick"]).any(), "逐班审批记录重复")
    lag = np.maximum(a.normal_lag, a.slow_lag)
    needs = lag > p.LAG_MAX + p.EPS
    margin = a.deadline - np.maximum(a.normal_cross, a.slow_cross)
    delta = budget(a.ref_cross, p)
    upper = np.maximum(p.LAG_MAX, a.ref_v_min * np.maximum(0., delta - p.LAG_MARGIN_S))
    require(np.isfinite(a.select_dtypes(include="number").to_numpy()).all()
            and (a.deadline - a.ref_cross - delta).abs().le(p.EPS).all()
            and a.extended.eq(needs.astype(int)).all()
            and ((a.lag_limit - p.LAG_MAX).abs().le(p.EPS)
                 | ((a.lag_limit - upper).abs().le(p.EPS) & a.ref_stops.eq(0))).all()
            and lag.le(a.lag_limit + p.EPS).all() and margin.ge(-p.EPS).all()
            and a.hold_cross.le(a.deadline + p.EPS).all()
            and np.maximum(a.normal_stops, a.slow_stops).le(a.ref_stops).all(),
            "审批记录违反逐班预测约束")
    require(margin[needs].ge(p.LAG_MARGIN_S - p.EPS).all()
            and a.loc[needs, "ref_stops"].eq(0).all() and a.loc[needs, "gain_m"].gt(0).all(),
            "补充审批缺少过线余量、无停车条件或正收益")
    approved = a.groupby(keys, as_index=False).extended.max()
    paired = c.merge(approved, on=keys, validate="1:1")
    require(len(paired) == len(c) == len(approved) and paired.supplemented.eq(paired.extended).all(),
            "补充审批记录与发令不符")
    start, end = p.warm * p.HZ, p.end * p.HZ
    ex = paired[paired.tick.between(start, end, inclusive="left") & paired.extended.eq(1)]
    return dict(extra_issued=len(ex), extra_confirmed=int(ex.status.eq("confirmed").sum()),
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


def audit(case, buses, p):
    a = pd.read_csv(case / "admissions.csv", float_precision="round_trip")
    c = pd.read_csv(case / "actions.csv")
    summary = check_approvals(a, c, p)
    frames = pd.read_csv(case / "bus.csv.gz", usecols=["id", "tick", "rv"], float_precision="round_trip")
    return summary, observed(buses, frames, p)
