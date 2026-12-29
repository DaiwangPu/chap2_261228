"""按计划发车、实际过线和实际出段分别统计。公交影响以同清单同班次的 A 为参照。"""
import numpy as np
import pandas as pd

from .data import require


def inside(values, start, stop):
    return (values >= start) & (values < stop)


def select(t, p):
    h = t.loc[inside(t.planned, p.warm, p.end)].copy()
    h["elapsed"] = h.exit - h.planned
    h["in_road"] = h.exit - h.depart
    h["entry_wait"] = h.depart - h.planned
    length = h.type.map(dict(zip(p.NAMES, p.LENGTH)))
    if p.terminal_event:
        # departPos=base puts the front bumper length + 0.1 m from J0.
        # Count whole movement steps up to the SUMO arrival tolerance at J3.
        distance = p.EXIT - length - 0.1 - p.ARRIVAL_EPS
        h["reference"] = (1 + np.ceil(distance * p.HZ / h.desired_speed - p.EPS)) / p.HZ
    else:
        h["reference"] = p.DT + (p.EXIT - length - 0.1) / h.desired_speed
    h["delay"] = h.elapsed - h.reference
    h["road_delay"] = h.in_road - h.reference
    h["stop_line_time"] = h.cross - h.planned
    h["pass_cycle"] = np.floor(h.cross / p.CYCLE).astype(int)
    require((h.road_delay >= -p.EPS).all(), "行驶时钟或期望车速不一致")
    return h


def group_metrics(h, prefix, p):
    return {
        prefix + "_" + k: v
        for k, v in dict(
            n=len(h),
            time_s=h.elapsed.mean(),
            time95_s=h.elapsed.quantile(0.95),
            total_vehicle_h=h.elapsed.sum() / 3600,
            delay_s=h.delay.mean(),
            total_delay_h=h.delay.sum() / 3600,
            wait_vehicle_h=h.entry_wait.sum() / 3600,
            entry_wait_share=h.entry_wait.gt(p.EPS).mean(),
            delay95_s=h.delay.quantile(0.95),
            road_delay_s=h.road_delay.mean(),
            in_road_s=h.in_road.mean(),
            entry_s=h.entry_wait.mean(),
            entry95_s=h.entry_wait.quantile(0.95),
            entry_max_s=h.entry_wait.max(),
            stops=h.stops.mean(),
            stopped_share=h.stops.gt(0).mean(),
            multi_share=h.stops.gt(1).mean(),
            before_line_s=h.stop_line_time.mean(),
        ).items()
    }


def inventory(s, time):
    """Just before time, matching half-open flow counts. Include uninserted demand."""
    planned = int((s.planned < time).sum())
    inserted = int((s.depart < time).sum())
    crossed = int((s.cross < time).sum())
    exited = int((s.exit < time).sum())
    require(planned >= inserted >= crossed >= exited, f"Impossible inventory at {time}")
    return planned, inserted, crossed, exited


def balance(s, t0, t1):
    a, b, c, d = inventory(s, t0)
    e, f, g, h = inventory(s, t1)
    r = dict(
        planned=e - a,
        inserted=f - b,
        crossed=g - c,
        exited=h - d,
        outside0=a - b,
        outside1=e - f,
        link0=b - c,
        link1=f - g,
        pending0=a - c,
        pending1=e - g,
        post0=c - d,
        post1=g - h,
    )
    require(
        r["crossed"] == r["planned"] + r["pending0"] - r["pending1"]
        and r["crossed"] == r["inserted"] + r["link0"] - r["link1"]
        and r["exited"] == r["crossed"] + r["post0"] - r["post1"],
        "Conservation failed",
    )
    return r


def pairs(h, a, p):
    require(h.index.is_unique and h.index.equals(a.index), "Mismatched planned vehicles")
    for field in ("type", "planned", "lane"):
        require(h[field].equals(a[field]), f"Demand mismatched: {field}")
    b = h[h.type.eq("bus")].copy()
    base = a.loc[b.index]
    b["a_cross"] = base.cross
    b["a_exit"] = base.exit
    b["a_phase"] = base.phase
    b["a_stops"] = base.stops
    b["entry_diff_s"] = b.entry_wait - base.entry_wait
    b["road_to_line_diff_s"] = (b.cross - b.depart) - (base.cross - base.depart)
    b["cross_diff_s"] = b.cross - base.cross
    b["exit_diff_s"] = b.exit - base.exit
    for col in ("entry_diff_s", "road_to_line_diff_s", "cross_diff_s", "exit_diff_s"):
        b.loc[b[col].abs() <= p.EPS, col] = 0.0
    b["added_s"] = b.cross_diff_s.clip(lower=0)
    b["exit_added_s"] = b.exit_diff_s.clip(lower=0)
    b["affected"] = b.added_s.gt(p.EPS).astype(int)
    b["affected_gt_step"] = b.added_s.gt(p.DT + p.EPS).astype(int)
    b["cycles_later"] = (b.pass_cycle - base.pass_cycle).clip(lower=0)
    b["cycle_lost"] = b.cycles_later.gt(0).astype(int)
    b["missed_green"] = (base.phase.eq("G") & (b.cross >= base.pass_cycle * p.CYCLE + p.GREEN)).astype(
        int
    )
    b["extra_stops"] = (b.stops - base.stops).clip(lower=0)
    np.testing.assert_allclose(
        b.entry_diff_s + b.road_to_line_diff_s, b.cross_diff_s, atol=3 * p.EPS, rtol=0
    )
    s = h[h.type.ne("bus")]
    earlier = a.loc[s.index, "pass_cycle"] - s.pass_cycle
    r = dict(
        bus_added_s=b.added_s.mean(),
        bus_added_max_s=b.added_s.max(),
        bus_exit_added_s=b.exit_added_s.mean(),
        bus_exit_max_s=b.exit_added_s.max(),
        bus_entry_diff_s=b.entry_diff_s.mean(),
        bus_road_diff_s=b.road_to_line_diff_s.mean(),
        bus_affected=int(b.affected.sum()),
        bus_affected_share=b.affected.mean(),
        bus_added_total_s=b.added_s.sum(),
        bus_signed_s=b.cross_diff_s.mean(),
        bus_entry_added_s=b.entry_diff_s.clip(lower=0).mean(),
        bus_exit_affected=int(b.exit_added_s.gt(p.EPS).sum()),
        bus_extra_stops=int(b.extra_stops.sum()),
        bus_missed=int(b.missed_green.sum()),
        bus_next_cycle=int(b.cycle_lost.sum()),
        earlier=int((earlier > 0).sum()),
        later=int((earlier < 0).sum()),
        hdv_earlier=int(((earlier > 0) & s.type.eq("hdv")).sum()),
    )
    return r, b.reset_index()


def time_balance(trips, w, plans=None):
    """Integrate system time over the clock, then bridge it to the planned cohort."""
    start, end = w.warm, w.end
    p, e = trips.planned.to_numpy(), trips.exit.to_numpy()
    require(np.isfinite(p).all() and np.isfinite(e).all() and (e > p).all(), "Incomplete trips")
    chosen = inside(p, start, end)
    done = chosen & (e < end)

    before = (p < start) & (e > start)
    hours = np.maximum(0.0, np.minimum(e, end) - np.maximum(p, start))
    incoming = hours[before].sum()
    if plans is not None and len(trips) != len(plans):
        # Unfinished background plans contribute zero inside the window.
        # Keep those zero slots in manifest order so NumPy sums the same
        # blocks as in a fully drained batch, including the last bit.
        missing = ~plans.index.isin(trips.index)
        require((plans.loc[missing, "planned_s"] >= end).all(), "Missing pre-cutoff trips")
        hours = pd.Series(hours, index=trips.index).reindex(plans.index, fill_value=0.).to_numpy()
    clock_s = hours.sum()
    outgoing = np.maximum(0.0, e[chosen] - end).sum()
    total = (e[chosen] - p[chosen]).sum()
    complete_s = (e[done] - p[done]).mean() if done.any() else np.nan
    require(abs(clock_s - incoming + outgoing - total) <= 1e-6, "Time identity")
    return dict(
        clock_vehicle_h=clock_s / 3600,
        pre_vehicle_h=incoming / 3600,
        post_vehicle_h=outgoing / 3600,
        n_pending_exit=int((chosen & ~done).sum()),
        n_pre_active=int(before.sum()),
        pct_pending_exit=100 * (chosen & ~done).sum() / chosen.sum() if chosen.any() else np.nan,
        elapsed_complete_s=complete_s,
        elapsed_complete_bias_s=complete_s - total / max(chosen.sum(), 1),
        latest_s_after=e[chosen].max() - end if chosen.any() else np.nan,
    )


def reuse(base_bus, own_bus, own_cav, p):
    """Denominator uses the same no-bus ticks in the dedicated operation across strategies."""
    a, b, c = [np.asarray(v, dtype=bool) for v in (base_bus, own_bus, own_cav)]
    require(a.shape == b.shape == c.shape and a.ndim == 1, "Mismatched clock")
    idle = ~a
    used = idle & ~b & c
    # When headway is shorter than free travel time the whole link may never be bus-free.
    require(len(a) > 0, "Empty clock")
    return dict(
        dedicated_idle_s=idle.sum() * p.DT,
        recovered_idle_s=used.sum() * p.DT,
        recovered_idle_pct=100 * used.sum() / idle.sum() if idle.any() else np.nan,
        cav_present_pct=100 * c.mean(),
        bus_and_cav_s=(b & c).sum() * p.DT,
        still_idle_s=(~b & ~c).sum() * p.DT,
        any_cav_s=c.sum() * p.DT,
        bus_present_s=b.sum() * p.DT,
    )


def vehicle_effects(selected, base, trips, p):
    """Match the same plans. Positive 'saving' means this policy takes less time."""
    h = selected.set_index("id").copy()
    a = base.set_index("id")
    require(h.index.is_unique and h.index.equals(a.index), "Unpaired plans")
    require(h[["planned", "type"]].equals(a[["planned", "type"]]), "Different planned cohort")
    field = "j2_time_s" if "j2_time_s" in h else "elapsed"
    h["saving_s"] = a[field] - h[field]
    h.loc[h.saving_s.abs() <= p.EPS, "saving_s"] = 0.0
    h["stop_reduction"] = a.stops - h.stops
    h["used_lane0"] = (trips.loc[h.index, "right_m"] > p.EPS).astype(int)
    h["paired_cycle"] = np.select(
        [h.cycle_gain > 0, h.cycle_gain < 0], ["earlier", "later"], default="same"
    )
    h["change"] = np.select(
        [h.saving_s > p.DT + p.EPS, h.saving_s < -p.DT - p.EPS], ["gain", "loss"], default="within"
    )
    require(not (h.used_lane0.astype(bool) & h.type.ne("cav")).any(), "Ineligible user")
    return h.reset_index()


def bus_service(case, b, trips, base, base_positions, trace, p):
    """按同班 A 的实际过线周期取共同绿初时刻。无共同观测的班次留空。"""
    obs = pd.read_csv(case / "bus.csv.gz", usecols=["tick", "id", "x"], float_precision="round_trip")
    obs = obs[obs.id.isin(b.id)].set_index(["id", "tick"]).x
    require(obs.index.is_unique, f"{case} 公交轨迹重复")
    if base_positions is None:
        base_positions = obs
    h = b.set_index("id").copy()
    for data, key in ((trips, "headway"), (base, "headway_a")):
        tv = data[data.type == "bus"].sort_values("planned")
        h[key] = tv.cross.diff().reindex(h.index)
    h["gap_disturb_s"] = (h.headway - h.headway_a).abs()
    h["schedule_abs_s"] = (h.headway - p.BUS_HEADWAY).abs()
    h["late_step"] = h.affected_gt_step
    h["green"] = (np.floor(h.a_cross / p.CYCLE) * p.CYCLE).astype(int)
    h["green_bus_x"] = np.nan
    h["locked_n"] = np.nan
    h["guard_s"] = np.nan
    h["peak_lag_m"] = np.nan
    if not h.empty:
        both = pd.concat([base_positions.rename("a"), obs.rename("b")], axis=1, join="inner")
        both = both[(both.a < p.LINE) & (both.b < p.LINE)]
        lag = (both.a - both.b).clip(lower=0)
        h["peak_lag_m"] = lag.groupby(level="id").max().reindex(h.index)
        h.loc[h.peak_lag_m <= p.EPS, "peak_lag_m"] = 0.0
        for bid, series in obs.groupby(level="id", sort=False):
            x = series.to_numpy()
            t = series.index.get_level_values("tick").to_numpy()
            require(len(t) > 1 and (np.diff(t) == 1).all(), f"{case}/{bid} 公交轨迹中断")
            sections = [(p.CUTOFF, "guard_s"), (p.LINE, "cross")]
            if p.terminal_event:
                require(int(t[-1]) + 1 == h.at[bid, "exit_tick"]
                        and abs(x[-1] - h.at[bid, "last_x"]) < p.EPS,
                        f"{case}/{bid} 公交末帧与终点事件不连续")
            else:
                sections.append((p.EXIT, "exit"))
            for where, field in sections:
                i = np.searchsorted(x, where)
                require(0 < i < len(x), f"{case}/{bid} 公交缺少断面记录")
                mark = (t[i-1] + (where - x[i-1]) / (x[i] - x[i-1])) / p.HZ
                if field == "guard_s":
                    h.at[bid, field] = mark
                else:
                    require(abs(h.at[bid, field] - mark) < p.EPS, f"{case}/{bid} 公交过断面时刻不符")
            start = int(h.at[bid, "green"]) * p.HZ
            j = start - t[0]
            if 0 <= j < len(x) and x[j] < p.LINE:
                h.at[bid, "green_bus_x"] = x[j]
                if trace is not None:
                    h.at[bid, "locked_n"] = sum(v > x[j] and v >= p.CUTOFF for v in trace["green"].get(start, ()))
        require(h.guard_s.notna().all(), f"{case} 公交断面缺少数据")
    h["recovered"] = ((h.peak_lag_m > p.EPS) & (h.added_s <= p.EPS)).astype(int)
    return h.reset_index(), obs, dict(
        mean_abs_gap_change_s=h.gap_disturb_s.mean(),
        mean_abs_schedule_s=h.schedule_abs_s.mean(),
        mean_peak_lag_m=h.peak_lag_m.mean(), peak_lag_max_m=h.peak_lag_m.max(),
        bus_lagged=int((h.peak_lag_m > p.EPS).sum()), bus_late_step=int(h.late_step.sum()),
        bus_recovered=int(h.recovered.sum()), bus_added95_s=h.added_s.quantile(0.95),
        bus_signed_exit_s=h.exit_diff_s.mean(),
    )


def intervals(t, h, b, p, seconds=None):
    """主窗按真实信号相位切分，首末不足一周期时显式保留。分段从主窗起点算。"""
    x = t[t.type != "bus"]
    start = p.warm
    rows = []
    while start < p.end:
        stop = min(p.end, start + seconds if seconds else (start // p.CYCLE + 1) * p.CYCLE)
        r = balance(x, start, stop)
        served = t[inside(t.cross, start, stop)]
        chosen = h[inside(h.planned, start, stop) & (h.type != "bus")]
        buses = b[inside(b.planned, start, stop)]
        r.update(start=start, end=stop, seconds=stop-start, block=len(rows)+1,
                 all_cross=len(served), bus_cross=int((served.type == "bus").sum()),
                 green_n=int((served.phase == "G").sum()), yellow_n=int((served.phase == "y").sum()),
                 entry_s=chosen.entry_wait.mean(), road_s=chosen.in_road.mean(),
                 elapsed_s=chosen.elapsed.mean(), bus_n=len(buses), bus_added_s=buses.added_s.mean())
        if "j2_time_s" in chosen:
            r.update(j2_time_s=chosen.j2_time_s.mean(), j2_delay_s=chosen.j2_delay_s.mean(),
                     e0_time_s=chosen.e0_time_s.mean(), e1_time_s=chosen.e1_time_s.mean(),
                     e0_delay_s=chosen.e0_delay_s.mean(), e1_delay_s=chosen.e1_delay_s.mean(),
                     j2_road_time_s=chosen.j2_road_time_s.mean(), j2_road_delay_s=chosen.j2_road_delay_s.mean(),
                     bus_j2_time_s=buses.j2_time_s.mean(), bus_j2_delay_s=buses.j2_delay_s.mean(),
                     bus_e0_time_s=buses.e0_time_s.mean(), bus_e1_time_s=buses.e1_time_s.mean(),
                     bus_e0_delay_s=buses.e0_delay_s.mean(), bus_e1_delay_s=buses.e1_delay_s.mean())
        for lane in range(3):
            r[f"lane{lane}_n"] = int(((served.type != "bus") & (served.final_lane == lane)).sum())
        rows.append(r)
        start = stop
    return pd.DataFrame(rows)


def behavior(case, p):
    actions = pd.read_csv(case / "actions.csv")
    a = actions[inside(actions.t_c, p.warm * p.HZ, p.end * p.HZ)]
    ok, loan, back = a.status.eq("confirmed"), a.dst.eq(0), a.src.eq(0)
    require((~back | a.reason.isin(["return", "clear"])).all()
            and (case.name != "A" or not loan.any()), f"{case} 借道行为与分组不一致")
    z = pd.read_csv(case / "requests.csv.gz", usecols=["tick", "result", "bus_check"])
    cut = z.result.isin(["K_incomplete", "I_incomplete"]) & ~z.bus_check.eq("incomplete")
    return dict(issued=loan.sum(), confirmed=(loan & ok).sum(),
                regular=(loan & ok & a.reason.eq("regular")).sum(),
                fill=(loan & ok & a.reason.eq("fill")).sum(),
                voluntary=(back & ok & a.reason.eq("return")).sum(),
                clearance_issued=(back & a.reason.eq("clear")).sum(),
                clearance=(back & ok & a.reason.eq("clear")).sum(),
                evaluation_n=len(z), incomplete_bus_checks=int(z.bus_check.eq("incomplete").sum()),
                cutoff_total=int(cut.sum()),
                cutoff_observe=int((cut & inside(z.tick, p.warm * p.HZ, p.end * p.HZ)).sum()))


def outcomes(case, t, h, a, pair, trace, base_trace, p, plans=None):
    x = t[t.type != "bus"]
    social = h[h.type != "bus"]
    r = balance(x, p.warm, p.end)
    r.update(pair)
    r.update(time_balance(t, p, plans))
    r.update(behavior(case, p))
    for key, sub in [("all", h), ("social", social)] + [(k, h[h.type == k]) for k in p.NAMES]:
        r.update(group_metrics(sub, key, p))
    q = pd.read_csv(case / "traffic.csv.gz")
    require(np.array_equal(q.tick, np.arange(max(p.warm * p.HZ, 1), p.end * p.HZ)),
            f"{case} 主窗排队采样不连续")
    if p.warm == 0:
        q.loc[-1] = 0  # 步进前的空路
    gp = q.queue1 + q.queue2
    phase = q.tick % p.PERIOD
    at_green = gp[phase == 0]
    after_yellow = gp[phase == (p.GREEN + p.YELLOW) * p.HZ]
    r.update(q_green_gp=at_green.mean(), q_green_gp_pct=100 * (at_green > 0).mean(),
             q_after_gp_pct=100 * (after_yellow > 0).mean())
    stopped = q[["queue0", "queue1", "queue2"]].sum(axis=1)
    scale = 3600 / p.observe
    inserted = x[inside(x.depart, p.warm, p.end)]
    served = t[inside(t.cross, p.warm, p.end)]
    cars = served[served.type != "bus"]
    mid = p.warm + p.observe / 2
    r.update(flow_social=r["crossed"] * scale, flow_all=len(served) * scale,
             flow_bus=len(served[served.type == "bus"]) * scale, exit_social=r["exited"] * scale,
             exit_all=inside(t.exit, p.warm, p.end).sum() * scale, offered_social=r["planned"] * scale,
             admitted_social=r["inserted"] * scale, pending_growth=r["pending1"] - r["pending0"],
             mean_stopped=stopped.mean(), peak_stopped=stopped.max(), p95_stopped=stopped.quantile(0.95),
             mean_stopped_gp=(q.queue1 + q.queue2).mean(), planned_cav_share=social.type.eq("cav").mean(),
             inserted_cav_share=inserted.type.eq("cav").mean(), served_cav_share=cars.type.eq("cav").mean(),
             first_half=(served.cross < mid).sum() * scale * 2, second_half=(served.cross >= mid).sum() * scale * 2,
             green_n=served.phase.eq("G").sum(), yellow_n=served.phase.eq("y").sum(),
             full_trace=trace is not None, n_pending_after_post=int((h.exit >= p.demand_end).sum()))
    for i in range(3):
        r[f"lane{i}_social"] = cars.final_lane.eq(i).sum() * scale
        r[f"mean_queue{i}"] = q[f"queue{i}"].mean()
    require(len(cars) == r["crossed"] and np.isclose(sum(r[f"lane{i}_social"] for i in range(3)), r["flow_social"]),
            f"{case} 车道过线合计不一致")
    if trace is not None:
        r.update(reuse(base_trace["bus"], trace["bus"], trace["cav"], p))
        r.update(exposure_stock=trace["stock"], exposure_speed_mps=trace["speed"], frame_rows=trace["frame_rows"])
    h = h.copy()
    h["cycle_gain"] = a.pass_cycle - h.pass_cycle
    v = vehicle_effects(h.reset_index(), a.reset_index(), t, p)
    for k in ["social", "cav", "hdv"]:
        sub = v[v.type.ne("bus") if k == "social" else v.type.eq(k)]
        for label, status in (("faster", "gain"), ("slower", "loss"), ("similar", "within")):
            r[f"{k}_{label}_pct"] = 100 * sub.change.eq(status).mean()
    r["n_used"] = int(v.used_lane0.sum())
    r["access_pct"] = 100 * r["lane0_social"] / r["flow_social"] if r["flow_social"] else np.nan
    r["cav_used_pct"] = 100 * r["n_used"] / r["cav_n"] if r["cav_n"] else np.nan
    r["n_changed_cycle"] = int((v.cycle_gain != 0).sum())
    return r, v
