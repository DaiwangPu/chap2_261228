"""三段路网的行程分解。入口等待单列，J2 为共同评价断面。"""
import numpy as np
import pandas as pd

from .data import require


class Passages:
    """按块保留起步和两个断面附近的车头记录。跨块过线仍使用相邻两帧。"""
    def __init__(self, p):
        self.p = p
        self.parts = []
        self.width = max(p.MAX_SPEED) * p.DT + p.EPS

    def observe(self, frames):
        p = self.p
        x = frames["x"]
        keep = ((x <= max(p.LENGTH) + 0.1 + p.EPS)
                | (np.abs(x - p.CUTOFF) <= self.width)
                | (np.abs(x - p.LINE) <= self.width))
        if keep.any():
            self.parts.append({k: frames[k][keep] for k in ("tick", "id", "x")})

    def locate(self, trips):
        """复核全部行程的插入位置和 J2 时刻，返回按车辆索引对齐的 J1 时刻。"""
        p = self.p
        if trips.empty:
            return pd.Series(index=trips.index, dtype=float)
        require(self.parts, "找不到车辆起步与过线轨迹")
        q = pd.DataFrame({k: np.concatenate([part[k] for part in self.parts])
                          for k in ("tick", "id", "x")})
        q["id"] = q.id.str.decode("utf-8")
        q["tick"] = q.tick.astype("int64")
        first = q.drop_duplicates("id").set_index("id").reindex(trips.index)
        length = trips.type.map(dict(zip(p.NAMES, p.LENGTH)))
        require(np.allclose(first.x, length + 0.1, rtol=0, atol=p.EPS)
                and np.allclose(first.tick - 1, trips.depart * p.HZ, rtol=0, atol=p.EPS),
                "首帧位置或时刻与实际入网记录不符")

        def crossing(line):
            # x == line 属于首次越线帧。即便在断面上停车，也只取第一次。
            before = q[q.x < line].drop_duplicates("id", keep="last").set_index("id").reindex(trips.index)
            after = q[q.x >= line].drop_duplicates("id").set_index("id").reindex(trips.index)
            require((after.tick - before.tick).eq(1).all(), f"{line:g} m 断面缺帧或重复穿越")
            return (before.tick + (line - before.x) / (after.x - before.x)) / p.HZ

        j1, j2 = crossing(p.CUTOFF), crossing(p.LINE)
        require(np.allclose(j2, trips.cross, rtol=0, atol=p.EPS)
                and (trips.depart < j1).all() and (j1 < j2).all(), "J1、J2 顺序或停止线时刻不符")
        return j1


# 每个分段的实际时间、自由流参考和延误按同一批计划车辆计算。
SECTIONS = ("j2", "entry", "e0", "e1", "j2_road", "e0_with_wait")
TYPES = ("all", "social", "cav", "hdv", "bus")


def measure(h, j1, p):
    """E0 从实际入网开始，另给出包含入口等待的累计到 J1 耗时。"""
    h["j1_s"] = j1.reindex(h.index)
    h["entry_time_s"] = h.entry_wait
    h["e0_time_s"] = h.j1_s - h.depart
    h["e1_time_s"] = h.cross - h.j1_s
    h["j2_time_s"] = h.cross - h.planned
    h["j2_road_time_s"] = h.cross - h.depart
    h["e0_with_wait_time_s"] = h.j1_s - h.planned
    h["e2_time_s"] = h.exit - h.cross
    # 入网第一帧为 depart + DT。J1、J2 在路内插值，不提前取整，也不套用 J3 的到达容差。
    length = h.type.map(dict(zip(p.NAMES, p.LENGTH)))
    h["entry_free_s"] = 0.
    h["e0_free_s"] = p.DT + (p.CUTOFF - length - 0.1) / h.desired_speed
    h["e1_free_s"] = (p.LINE - p.CUTOFF) / h.desired_speed
    h["j2_free_s"] = h.e0_free_s + h.e1_free_s
    h["j2_road_free_s"] = h.j2_free_s
    h["e0_with_wait_free_s"] = h.e0_free_s
    for part in SECTIONS:
        delta = h[f"{part}_time_s"] - h[f"{part}_free_s"]
        require((delta >= -p.EPS).all(), f"{part} 实际耗时低于自由流下界，检查位置和期望速度")
        h[f"{part}_delay_s"] = delta.mask(delta.abs() <= p.EPS, 0.)
    require(np.allclose(h.j2_time_s, h.entry_wait + h.e0_time_s + h.e1_time_s, rtol=0, atol=p.EPS)
            and np.allclose(h.j2_delay_s, h.entry_wait + h.e0_delay_s + h.e1_delay_s, rtol=0, atol=3*p.EPS)
            and np.allclose(h.elapsed, h.j2_time_s + h.e2_time_s, rtol=0, atol=p.EPS),
            "行程、延误与分段之和不一致")


def pair_sections(h, a, p):
    """同一车辆的有符号时差用于分段归因。只在需要评价受损时取正部。"""
    require(h.index.equals(a.index) and np.allclose(h.j2_free_s, a.j2_free_s, atol=p.EPS, rtol=0),
            "行程配对或自由流基准不一致")
    for part in ("entry", "e0", "e1", "j2"):
        key = f"{part}_time_s"
        delta = h[key] - a[key]
        delta = delta.mask(delta.abs() <= p.EPS, 0.)
        h[f"{part}_diff_s"] = delta
        if part == "entry":
            continue
        h[f"{part}_added_s"] = delta.clip(lower=0)
        for metric in ("time", "delay"):
            ref = a[f"{part}_{metric}_s"]
            h[f"{part}_{metric}_growth_pct"] = 100 * delta / ref.where(ref > p.EPS)
    require(np.allclose(h.j2_diff_s, h.entry_diff_s + h.e0_diff_s + h.e1_diff_s, rtol=0, atol=3*p.EPS),
            "配对分段差不守恒")


def split_types(h):
    yield "all", h
    yield "social", h[h.type != "bus"]
    for kind in TYPES[2:]:
        yield kind, h[h.type == kind]


def add_metrics(r, h, p):
    for kind, sub in split_types(h):
        for part in SECTIONS:
            prefix = f"{kind}_{part}_"
            t, delay = sub[part + "_time_s"], sub[part + "_delay_s"]
            r[prefix + "time_s"] = t.mean()
            r[prefix + "delay_s"] = delay.mean()
            r[prefix + "free_s"] = sub[part + "_free_s"].mean()
            if part in ("j2", "e0", "e1"):
                r[prefix + "time95_s"] = t.quantile(.95)
                r[prefix + "delay95_s"] = delay.quantile(.95)
        r[kind + "_j2_vehicle_h"] = sub.j2_time_s.sum() / 3600
        r[kind + "_j2_delay_h"] = sub.j2_delay_s.sum() / 3600
        if kind == "bus":
            for part in ("e0", "e1", "j2"):
                r[f"bus_{part}_added_s"] = sub[f"{part}_added_s"].mean()
    if h.type.eq("bus").any():
        require(abs(r["bus_j2_added_s"] - r["bus_added_s"]) <= p.EPS, "公交新增延误计算不一致")


def segment_table(runs, p):
    """增长率取同组同范围均值的相对变化。合计行按清单等权，绝不平均逐车百分比。"""
    rows = []
    for kind in TYPES:
        for part in SECTIONS:
            prefix = f"{kind}_{part}_"
            cols = ["time_s", "delay_s", "free_s"]
            if part in ("j2", "e0", "e1"):
                cols += ["time95_s", "delay95_s"]
            metrics = [prefix+c for c in cols] + [f"{kind}_j2_delay_s"]
            valid = runs[runs[kind+"_n"] > 0]
            if valid.empty:
                continue
            def emit(seed, wide, n, count):
                ref = wide.loc["A"]
                for g, z in wide.iterrows():
                    row = dict(seed=seed, group=g, type=kind, section=part, seeds=n, vehicles=count)
                    row.update({col: z[prefix+col] for col in cols})
                    for metric in ("time", "delay"):
                        key = prefix + metric + "_s"
                        diff = z[key] - ref[key]
                        row[metric+"_diff_s"] = diff
                        row[metric+"_growth_pct"] = 100*diff/ref[key] if ref[key] > p.EPS else np.nan
                    total = z[kind+"_j2_delay_s"]
                    row["delay_share_pct"] = (100*row["delay_s"]/total if total > p.EPS
                                              and part in ("entry", "e0", "e1") else np.nan)
                    denom = total - ref[kind+"_j2_delay_s"]
                    row["signed_share_of_change_pct"] = (
                        100*row["delay_diff_s"]/denom if abs(denom) > p.EPS
                        and part in ("entry", "e0", "e1") else np.nan)
                    rows.append(row)
            for seed, sub in valid.groupby("seed"):
                emit(seed, sub.set_index("group"), 1, int(sub[kind+"_n"].iloc[0]))
            means = valid.groupby("group")[list(dict.fromkeys(metrics))].mean()
            emit("mean", means, valid.seed.nunique(), int(valid[valid.group == "A"][kind+"_n"].sum()))
    return pd.DataFrame(rows)


def distribution(buses, p, thresholds):
    """分位数与区间频数都用同一个样本。无新增的班次留在分母内。"""
    summary, bins = [], []
    cuts = sorted({0., p.DT, *thresholds})
    for g in p.GROUPS:
        group = buses[buses.group == g]
        for seed, sub in [("pooled", group), *group.groupby("seed")]:
            for part in ("j2", "e0", "e1"):
                values = sub[part+"_added_s"]
                delta = sub[part+"_diff_s"]
                n = len(values)
                summary.append(dict(seed=seed, group=g, section=part, n=n, signed_mean_s=delta.mean(),
                                    mean_s=values.mean(), total_s=values.sum(), maximum_s=values.max(),
                                    **{f"p{k}_s": values.quantile(k/100) for k in (50, 75, 90, 95, 99)}))
                total = values.sum()
                previous = 0
                for i, hi in enumerate([*cuts, np.inf]):
                    cumulative = int((values <= hi + p.EPS).sum())
                    count = cumulative - previous
                    above_s = values[values > hi + p.EPS].sum()
                    bins.append(dict(seed=seed, group=g, section=part, n=n,
                                     lower_exclusive_s=cuts[i-1] if i else np.nan,
                                     upper_inclusive_s=hi if np.isfinite(hi) else np.nan,
                                     interval="0" if i==0 else (f"({cuts[i-1]:g}, {hi:g}]" if np.isfinite(hi)
                                                                 else f">{cuts[-1]:g}"),
                                     count=count, pct=100*count/n if n else np.nan,
                                     above_total_s=above_s if np.isfinite(hi) else np.nan,
                                     above_delay_share_pct=(100*above_s/total if total > p.EPS
                                                            and np.isfinite(hi) else np.nan),
                                     above_upper=n-cumulative if np.isfinite(hi) else np.nan,
                                     above_upper_pct=100*(n-cumulative)/n if n and np.isfinite(hi) else np.nan))
                    previous = cumulative
                require(previous == n, "新增延误区间频数不完整")
    return pd.DataFrame(summary), pd.DataFrame(bins)
