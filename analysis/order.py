"""Reconstruct both review orders and verify C's shared admission queue."""
import numpy as np
import pandas as pd

from .data import require


def verify(ranks, checks, p, counts):
    keys = ["tick", "id", "application"]
    require(len(ranks) == counts.get("ranking", 0) and len(checks) == counts.get("requests", 0),
            "C 排序记录或审批记录不完整")
    require(not checks.duplicated(keys).any() and not ranks.duplicated(keys).any(), "同一步申请重复")
    single = checks[~checks.tick.isin(ranks.tick)]
    require(single.tick.is_unique and len(ranks) + len(single) == counts.get("ready", 0),
            "可详审候选总数与单车、竞争步记录不符")
    a = ranks.copy()
    if not a.empty:
        require(a.n_ready.ge(2).all() and a.groupby("tick").id.transform("size").eq(a.n_ready).all()
                and np.isfinite(a.select_dtypes(include="number").to_numpy()).all(), "竞争步候选记录不完整")
        require(np.allclose(a.own_s, a.keep_cross - a.enter_cross, rtol=0, atol=p.EPS)
                and np.allclose(a.net_s, a.own_s+a.source_s+a.target_s, rtol=0, atol=p.EPS)
                and a.earlier.ge(0).all() and a.later.ge(0).all(), "排序时间收益组成不符")
        for col in ("keep_cross", "enter_cross"):
            require((a[col] >= a.tick / p.HZ - p.EPS).all() and (a[col] % p.CYCLE < p.GREEN).all(),
                    "排序给出了早于申请或绿灯外的预计过线时刻")
        require(a.fair.eq(((a.tick % p.REVIEW_TICKS == 0) & a.time_rank.eq(1)).astype(int)).all(),
                "定期等待优先记录不符")
        a["rounded"] = a.net_s.map(lambda v: round(float(v), 7))
        order_keys = ["earlier", "rounded"]
        if getattr(p, "RANK_BUS_WINDOW", False):
            require("bus_excess_s" in a and a.bus_excess_s.ge(0).all(), "缺少有效的公交排队余量记录")
            a["in_window"] = a.bus_excess_s.le(p.EPS)
            order_keys.insert(0, "in_window")
        for key, order in (("distance_rank", []), ("time_rank", order_keys)):
            cols = ["tick", "fair", *order, "gain_m", "since", "id"]
            z = a.sort_values(cols, ascending=[True] + [False]*(2+len(order)) + [True, True])
            require(z[key].eq(z.groupby("tick").cumcount()+1).all(), f"{key} 顺序不符")
        a.drop(columns=["rounded", "in_window"], errors="ignore", inplace=True)

    checked = checks.copy()
    checked["seq"] = checked.groupby("tick").cumcount()+1
    tried = checked[checked.tick.isin(a.tick)]
    if len(a):
        pairs = tried.merge(a, on=keys, validate="1:1")
        require(len(pairs) == len(tried) and pairs.seq.eq(pairs.time_rank).all(), "实际详审未遵循新顺序")
        n = a.groupby("tick").size()
        last = tried.groupby("tick").last().reindex(n.index)
        cap = n if p.CANDIDATES is None else n.clip(upper=p.CANDIDATES)
        require(last.seq.notna().all() and last.seq.le(cap).all()
                and (last.result.eq("regular") | last.seq.eq(cap)).all(), "审批未按规定结束")
    won = checked[checked.result.eq("regular")]
    require(won.tick.is_unique and won.seq.eq(won.tick.map(checked.groupby("tick").seq.max())).all(),
            "同一步重复批准或批准后继续详审")
    lo, hi = p.warm * p.HZ, p.end * p.HZ
    a = a[a.tick.between(lo, hi, inclusive="left")]
    multiple = a if a.empty else a.merge(won[keys], on=keys, validate="1:1")
    switched = a[a.distance_rank.ne(a.time_rank)]
    summary = dict(rank_ticks=a.tick.nunique(), rank_reordered=switched.tick.nunique(),
                   rank_first_changed=int(switched.time_rank.eq(1).sum()),
                   rank_awarded=len(multiple), rank_promoted=int((multiple.time_rank < multiple.distance_rank).sum()))
    if getattr(p, "RANK_BUS_WINDOW", False):
        require("bus_excess_s" in a, "缺少公交排队余量记录")
        summary.update(rank_deferred=int(a.bus_excess_s.gt(p.EPS).sum()),
                       rank_deferred_won=int(multiple.bus_excess_s.gt(p.EPS).sum()))
    return summary, multiple


def realized(grants, actions, trips, p):
    """Assess only the observed I branch, without treating K as measured."""
    entries = actions[actions.dst.eq(0)].rename(columns={"t_c": "tick"})
    keys = ["tick", "id", "application"]
    g = grants.merge(entries[keys+["status"]], on=keys, how="left", validate="1:1")
    require(g.status.notna().all() and g.id.isin(trips.index).all(), "排序获批记录缺少指令或行程")
    last = entries[entries.status.eq("confirmed")].groupby("id").tick.max()
    g["actual_cross"] = g.id.map(trips.cross)
    g["actual_lane"] = g.id.map(trips.final_lane)
    # If a vehicle returned then re-entered, only the final uninterrupted
    # confirmed entry can be compared with the lane-0 crossing.
    valid = (g.status.eq("confirmed") & g.actual_lane.eq(0) & g.actual_cross.notna()
             & g.tick.eq(g.id.map(last)))
    g["enter_error_s"] = (g.actual_cross - g.enter_cross).where(valid)
    g["cycle_error"] = (g.actual_cross // p.CYCLE - g.enter_cross // p.CYCLE).where(valid)
    return g


def audit(case, p, run, trips):
    ranks = pd.read_csv(case / "ranking.csv.gz", float_precision="round_trip")
    checks = pd.read_csv(case / "requests.csv.gz", usecols=["tick", "id", "application", "result"])
    summary, grants = verify(ranks, checks, p, run["counts"])
    actions = pd.read_csv(case / "actions.csv", usecols=["t_c", "id", "dst", "application", "status"])
    grants = realized(grants, actions, trips, p)
    return summary, grants
