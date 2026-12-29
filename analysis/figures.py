"""论文用图取自本批次真实数据，PNG 用于预览，PDF 用于排版。"""
import matplotlib as mpl

mpl.use("Agg")
import matplotlib.pyplot as plt
from matplotlib import font_manager
from matplotlib.ticker import MaxNLocator, PercentFormatter
import numpy as np
import pandas as pd

import config as cfg
from .data import source_raw

COLORS = {"A": "#54677D", "B": "#C26424", "C": "#00766C"}


def plot(raw, out, tables, p):
    directory = out / "figures"
    directory.mkdir()
    fonts = {x.name for x in font_manager.fontManager.ttflist}
    cn = next((x for x in ("Microsoft YaHei", "Noto Sans CJK SC", "Source Han Sans SC",
                           "SimHei", "PingFang SC", "WenQuanYi Micro Hei") if x in fonts), None)
    def tr(chinese, english):
        return chinese if cn else english

    mpl.rcParams.update({"font.family": [cn, "DejaVu Sans"] if cn else ["DejaVu Sans"],
                         "font.size": 10, "text.color": "#173347", "axes.labelcolor": "#173347",
                         "axes.edgecolor": "#8A9BA8", "axes.spines.top": False, "axes.spines.right": False,
                         "axes.unicode_minus": False, "pdf.fonttype": 42})
    r, b = tables["runs"], tables["buses"]
    groups = p.GROUPS
    m = tables["summary"].pivot(index="group", columns="field", values="mean").loc[groups]
    labels = [tr("A  全时专用", "A  Dedicated"), tr(f"B  固定 {p.FIXED_D:g} m", f"B  Fixed {p.FIXED_D:g} m"),
              tr("C  动态共享", "C  Dynamic")]
    figures = []

    def axes():
        fig, ax = plt.subplots(figsize=(7.4, 3.65), layout="constrained")
        ax.set_axisbelow(True)
        ax.grid(axis="y", linewidth=.65, color="#DEE6EA")
        return fig, ax

    def finish(fig, key, title):
        for suffix in ("png", "pdf"):
            fig.savefig(directory / f"{key}.{suffix}", dpi=cfg.FIGURE_DPI, facecolor="white")
        plt.close(fig)
        figures.append((key, title))

    def stacked(key, title, units, parts, planned=False):
        if not m[[field for field, _, _ in parts]].notna().all().all():
            return
        fig, ax = axes()
        total = np.zeros(3)
        for field, label, color in parts:
            value = m[field].to_numpy()
            ax.bar(labels, value, bottom=total, color=color, width=.54, label=label)
            total += value
        if planned:
            demand = m.offered_social.mean()
            ax.axhline(demand, ls="--", lw=1, color="#944A1F", label=tr("实际计划到达率", "Planned arrivals"))
        high = max(total.max(), demand if planned else 0, 1)
        for i, value in enumerate(total):
            ax.text(i, value + high * .035, f"{value:,.2f}", ha="center", va="bottom",
                    fontweight="bold", bbox=dict(facecolor="white", edgecolor="none", pad=1))
        ax.set_ylim(0, high * 1.22)
        ax.set_ylabel(units)
        ax.legend(frameon=False, ncols=3, loc="lower center", bbox_to_anchor=(.5, 1.01))
        finish(fig, key, title)

    scoped = "segments" in tables
    if scoped:
        parts = [("entry", tr("入口等待", "Entry wait"), "#DC9846"),
                 ("e0", tr("E0 路内", "E0"), "#4F6894"),
                 ("e1", tr("E1 路内", "E1"), "#16857C")]
        stacked("time", "社会车从计划发车到 J2 的时间分解", tr("平均耗时（秒/辆）", "Mean time (s/vehicle)"),
                [(f"social_{part}_time_s", label, color) for part, label, color in parts])
        if m[["social_j2_delay_s", "bus_j2_delay_s"]].notna().all().all():
            fig, panels = plt.subplots(1, 2, figsize=(9.8, 3.8))
            fig.subplots_adjust(left=.05, bottom=.18, top=.77, right=.985, wspace=.24)
            for ax, kind, title in zip(panels, ("social", "bus"),
                                       (tr("社会车辆", "Social traffic"), tr("公交车辆", "Buses"))):
                ypos = np.arange(3)
                lengths = np.zeros(3)
                for part, label, color in parts:
                    vals = m[f"{kind}_{part}_delay_s"].to_numpy()
                    ax.barh(ypos, vals, left=lengths, color=color, height=.55, label=label)
                    lengths += vals
                high = max(1., float(max(lengths)))
                for i, val in enumerate(lengths):
                    ax.text(val+.025*high, i, f"{val:.2f}", ha="left", va="center", weight="bold")
                ax.set(yticks=ypos, yticklabels=groups, ylim=(2.58, -.58), xlim=(0, high*1.27),
                       xlabel=tr("平均延误（秒/辆）", "Delay (s/vehicle)"))
                ax.set_title(title, pad=9, weight="bold")
                ax.set_axisbelow(True)
                ax.grid(axis="x", lw=.6, color="#DEE6EA")
                ax.xaxis.set_major_locator(MaxNLocator(5))
            fig.legend(*panels[0].get_legend_handles_labels(), loc="upper center", ncol=3,
                       frameon=False, bbox_to_anchor=(.5, 1))
            finish(fig, "segment_delay", "入口等待、E0 和 E1 的平均延误。左右两图横轴尺度不同，条末为到 J2 的延误总和。")
    else:
        stacked("time", "社会车全程耗时分解", tr("平均耗时（s/辆）", "Mean time (s/vehicle)"),
                [("social_in_road_s", tr("入网后行驶", "In network"), "#14796F"),
                 ("social_entry_s", tr("入口等待", "Entry wait"), "#D9994A")])
    m["ordinary"] = m.lane1_social + m.lane2_social
    stacked("flow", "社会车实际过线率与计划到达率", tr("社会车过线率（辆/h）", "Social flow (veh/h)"),
            [("ordinary", tr("普通车道", "General lanes"), "#54677D"),
             ("lane0_social", tr("公交车道", "Bus lane"), "#22A293")], planned=True)

    fig, ax = axes()
    for g in groups:
        c = tables["cycles"].query("group == @g")
        z = c.pivot(index="seed", columns="end", values="pending1").sort_index()
        start = r[r.group == g].set_index("seed").pending0.reindex(z.index)
        values = np.column_stack([start, z])
        time = (np.r_[p.warm, z.columns.to_numpy()] - p.warm) / 60
        ax.plot(time, values.mean(axis=0), lw=2, color=COLORS[g], label=g)
        if len(values) > 1:
            lo, hi = np.quantile(values, [.1, .9], axis=0)
            ax.fill_between(time, lo, hi, alpha=.10, color=COLORS[g], lw=0)
    ax.set(xlabel=tr("进入统计窗后的时间（min）", "Elapsed observation time (min)"),
           ylabel=tr("未过线社会车（辆）", "Pending vehicles"), ylim=(0, None))
    ax.legend(frameon=False, ncols=3, loc="lower center", bbox_to_anchor=(.5, 1.01))
    finish(fig, "pending", "社会车未过线存量，含入口外等待" + ("，阴影为清单间第 10 至 90 百分位" if len(p.seeds)>1 else ""))

    if b.empty:
        return figures
    if scoped:
        bins = tables["bus_bins"]
        q = bins[(bins.seed == "pooled") & (bins.section == "j2")]
        labels_b = q[q.group == "B"].interval.tolist()
        yy = np.arange(len(labels_b))
        fig, ax = plt.subplots(figsize=(8.1, max(4.0, .64*len(yy)+.9)), layout="constrained")
        for g, offset in (("B", -.18), ("C", .18)):
            part = q[q.group == g].set_index("interval").loc[labels_b]
            ax.barh(yy+offset, part.pct, height=.31, color=COLORS[g], label=g)
            for i, (pct, n) in enumerate(zip(part.pct, part["count"])):
                if n:
                    ax.text(pct+1.2, i+offset, f"{n}  ({pct:.1f}%)", va="center", fontsize=9)
        ax.set(yticks=yy, yticklabels=labels_b, xlim=(0, max(100, q.loc[q.group != "A", "pct"].max()+21)),
               ylim=(len(yy)-.5, -.5), xlabel=tr("班次占比", "Share of buses"),
               ylabel=tr("到 J2 正新增延误（秒）", "Positive extra delay at J2 (s)"))
        ax.set_xticks(np.arange(0, 101, 20))
        ax.xaxis.set_major_formatter(PercentFormatter(100, decimals=0))
        ax.set_axisbelow(True)
        ax.grid(axis="x", linewidth=.65, color="#DEE6EA")
        ax.legend(frameon=False, loc="lower center", ncols=2, bbox_to_anchor=(.5, .99))
        finish(fig, "bus_bins", "公交正新增过线延误的区间分布。条末为班次数和该组占比，零值单列。")
    fig, ax = axes()
    max_delay = max(p.DT, float(b.added_s.max()), *cfg.BUS_THRESHOLDS)
    for g in ("B", "C"):
        values = np.sort(b.loc[b.group == g, "added_s"].to_numpy())
        cuts = np.unique(np.r_[0, p.DT, values, cfg.BUS_THRESHOLDS, max_delay])
        above = (len(values) - np.searchsorted(values, cuts + p.EPS, side="right")) / len(values)
        ax.step(np.log1p(cuts / p.DT), above, where="post", label=g, color=COLORS[g], lw=2)
    ax.axvspan(0, np.log(2), color="#DFE8ED", zorder=-1)
    ticks = sorted({0, p.DT, *cfg.BUS_THRESHOLDS})
    if b.added_s.max() > max(ticks) * 1.6:
        ticks.append(float(np.ceil(b.added_s.max())))
    if len(ticks) > 10:
        ticks = list(np.asarray(ticks)[np.linspace(0, len(ticks)-1, 9).astype(int)])
    ax.set_xticks(np.log1p(np.array(ticks) / p.DT), [f"{t:g}" for t in ticks])
    ax.set(xlabel=tr("相对同班 A 的正新增过线延误阈值（s）", "Extra delay threshold vs A (s)"),
           ylabel=tr("超过阈值的班次占比", "Share above threshold"), ylim=(-.025, 1.04))
    ax.yaxis.set_major_formatter(PercentFormatter(1))
    ax.legend(frameon=False, ncols=2)
    finish(fig, "bus_delay", f"公交过线延误超限比例，浅色区域为一个仿真步长，横轴按 ln(1 + 秒数 / {p.DT:g}) 展开")

    clock = "social_j2_time_s" if scoped else "social_time_s"
    if m[clock].notna().all():
        fig, ax = axes()
        a = r.loc[r.group == "A"].set_index("seed")
        for g, marker in (("B", "o"), ("C", "^")):
            z = r.loc[r.group == g].set_index("seed")
            x, y = a[clock] - z[clock], z.bus_added_s
            valid = x.notna() & y.notna()
            if valid.any():
                ax.scatter(x[valid], y[valid], color=COLORS[g], marker=marker, alpha=.55, s=34, label=g)
                ax.scatter(x[valid].mean(), y[valid].mean(), color=COLORS[g], marker="D",
                           s=70, edgecolor="white", linewidth=1.2, zorder=5)
        ax.set_xlabel(tr("相对 A 的社会车平均节时（秒/辆）" + (" · 至 J2" if scoped else ""),
                         "Mean car time saved vs A (s)"))
        ax.set_ylabel(tr("公交正新增过线延误（s/班）", "Extra bus delay (s)"))
        if ax.collections:
            ax.legend(frameon=False, ncols=2, loc="lower center", bbox_to_anchor=(.5, 1.01))
        finish(fig, "trade", "逐清单的社会车节时与公交延误，菱形为组均值" + ("，均以 J2 为终点" if scoped else ""))

    candidate = b[(b.group != "A") & (b.added_s > p.EPS)]
    if not candidate.empty:
        pick = candidate.sort_values(["added_s", "seed", "id", "group"],
                                     ascending=[False, True, True, True]).iloc[0]
        fig, ax = axes()
        traces = []
        for g in groups:
            origin = source_raw(raw, p, g) if scoped else raw
            path = origin / f"s{pick.seed}" / g / "bus.csv.gz"
            records = pd.read_csv(path, usecols=["tick", "id", "x", "v"])
            z = records[records.id == pick.id].copy()
            z["group"], z["seed"], z["time_s"] = g, pick.seed, z.tick / p.HZ
            traces.append(z)
            ax.plot(z.time_s, z.x, lw=2, c=COLORS[g], label=g, ls="--" if g == "C" else "-")
        sample = pd.concat(traces, ignore_index=True)
        sample.to_csv(directory / "example.csv", index=False, encoding="utf-8-sig")
        left, right = sample.time_s.min(), sample.time_s.max()
        for t in np.arange(np.floor(left / p.CYCLE) * p.CYCLE, right, p.CYCLE):
            ax.axvspan(t, t + p.GREEN, color="#E0F2ED", zorder=-1)
            ax.axvspan(t + p.GREEN, t + p.GREEN + p.YELLOW, color="#FFF0CC", zorder=-1)
        ax.axhline(p.LINE, color="#596E7D", lw=.9, ls=":")
        ax.set(xlim=(left, right), xlabel=tr("仿真时刻（s）", "Simulation time (s)"),
               ylabel=tr("车头位置（m）", "Front position (m)"))
        ax.xaxis.set_major_locator(MaxNLocator(7))
        ax.legend(frameon=False, ncols=3, loc="lower center", bbox_to_anchor=(.5, 1.01))
        finish(fig, "bus_profile", f"最大正新增过线延误案例 s{pick.seed} / {pick.id}，"
               f"{pick.group} 组增加 {pick.added_s:.3f} s。绿、黄底色标出相应信号，虚点线为停止线")
    return figures
