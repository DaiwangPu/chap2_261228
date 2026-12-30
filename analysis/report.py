"""保存汇总表、明细、中文报告和支持按车检索的本地 HTML。"""
from html import escape
import json
import os
from pathlib import Path

import numpy as np
import pandas as pd

import config as cfg
from .data import parameters, require, sha
from .figures import plot
from .study import study


def num(x, digits=2):
    return f"{x:,.{digits}f}" if pd.notna(x) and np.isfinite(x) else "—"


def query_data(vehicles):
    """数据随页面一起保存，双击即可按种子、车型、编号查询。"""
    by_seed = {}
    cols = ["id", "type", "planned", "depart", "cross", "exit", "stops", "final_lane"]
    if "j1_s" in vehicles:
        cols += ["j1_s", "e0_delay_s", "e1_delay_s", "j2_delay_s", "j2_time_growth_pct"]
    for seed, frame in vehicles.groupby("seed", sort=True):
        groups = [frame.loc[frame.group == g, cols].sort_values("id") for g in cfg.GROUPS]
        rows = []
        streams = [a.itertuples(index=False, name=None) for a in groups]
        for a, b, c in zip(*streams, strict=True):
            require(a[:3] == b[:3] == c[:3], "逐车查询表缺少相同发车计划")
            rows.append([*a[:3], a[3:], b[3:], c[3:]])
        by_seed[str(seed)] = rows
    return json.dumps(by_seed, ensure_ascii=False, separators=(",", ":"), allow_nan=False).replace("<", "\\u003c")


class Document:
    """同一份文字与数字同时写入 Markdown 和 HTML。"""
    def __init__(self, title, subtitle):
        self.title = title
        self.subtitle = subtitle
        self.md = [f"# 公交专用车道共享效果 · {title}", subtitle, "[打开逐车查询页](index.html#lookup)"]
        self.html = []

    def section(self, anchor, title):
        self.md.append("## " + title)
        if self.html:
            self.html.append("</section>")
        self.html.append(f'<section id="{anchor}"><h2>{escape(title)}</h2>')

    def paragraph(self, line):
        self.md.append(line)
        self.html.append("<p>" + escape(line) + "</p>")

    def table(self, names, rows):
        plain = [[str(value) for value in line] for line in [names, *rows]]
        md = ["| " + " | ".join(line) + " |" for line in plain]
        md.insert(1, "|" + "---|" * len(names))
        self.md.append("\n".join(md))
        self.html.append('<div class="grid"><table>')
        for i, row in enumerate(plain):
            cell = "th" if i == 0 else "td"
            self.html.append("<tr>" + "".join(f"<{cell}>{escape(x)}</{cell}>" for x in row) + "</tr>")
        self.html.append("</table></div>")

    def figures(self, figures, keys):
        for key, caption in figures:
            if key in keys:
                self.md.append(f"![{caption}](figures/{key}.png)\n\n{caption} · [PDF](figures/{key}.pdf)")
                self.html.append(f'<figure><img src="figures/{key}.png" alt="{escape(caption)}">'
                                 f'<figcaption>{escape(caption)} · <a href="figures/{key}.pdf">PDF</a></figcaption></figure>')

    def save(self, out, links, vehicles):
        self.md += ["## 数据文件", " · ".join(f"[{title}]({path})" for title, path in links)]
        (out / "报告.md").write_text("\n\n".join(self.md) + "\n", encoding="utf-8")
        files = "".join(f'<a href="{escape(path)}">{escape(title)}</a>' for title, path in links)
        template = Path(__file__).with_name("viewer.html").read_text("utf-8")
        html = (template.replace("@@TITLE@@", escape(self.title))
                .replace("@@SUBTITLE@@", escape(self.subtitle)).replace("@@FILES@@", files)
                .replace("@@BODY@@", "\n".join(self.html) + "</section>")
                .replace("@@DATA@@", query_data(vehicles)))
        (out / "index.html").write_text(html, encoding="utf-8")


def section_results(doc, tables, p, figures):
    doc.section("segments", "入口等待与 E0、E1 分段延误")
    seg = tables["segments"]
    mean = seg[seg.seed == "mean"].set_index(["type", "section", "group"])
    doc.paragraph(f"主口径从计划发车计至 J2。入口等待发生在路网外，E0 从实际入网计至 J1，"
                  f"E1 从 J1 计至 J2，含信号等待。另列实际入网至 J2 的纯路内结果。"
                  f"同一辆车过线晚于统计窗也保留。E2 只用于出段核验和补充比较。")
    doc.paragraph(f"延误等于实际耗时减去同车自由流时间。首帧时刻为实际入网后 {p.DT:g} 秒，"
                  f"车头位于车长加 0.1 米处。E0 的自由流时间为 {p.DT:g} 秒加上首帧至 J1 的距离除以该车期望速度，"
                  "E1 为本段长度除以该车期望速度。入口等待全部计入延误。")
    rows = []
    for kind, label in (("social", "社会车"), ("bus", "公交")):
        for section, place in (("entry", "入口等待"), ("e0", "E0 路内"), ("e1", "E1 路内"),
                               ("j2_road", "路内合计"), ("j2", "含等待到 J2")):
            if (kind, section, "A") not in mean.index:
                continue
            values = [mean.loc[kind, section, g] for g in p.GROUPS]
            rows.append([label, place, num(values[0].free_s, 3)] +
                        [num(x[col], 3) for x in values for col in ("time_s", "delay_s")])
    doc.table(["车型", "范围", "自由流", "A 耗时", "A 延误", "B 耗时", "B 延误", "C 耗时", "C 延误"], rows)
    doc.paragraph("单位为秒/辆。路内合计等于 E0 加 E1，再加入口等待得到主口径合计。各列按原始精度求值后四舍五入显示。")
    if ("social", "j2", "A") in mean.index:
        def social_diffs(g, ref):
            return [mean.loc["social", k, g].delay_s - mean.loc["social", k, ref].delay_s
                    for k in ("entry", "e0", "e1", "j2")]

        changes = []
        for g, ref in (("B", "A"), ("C", "A"), ("C", "B")):
            diffs = social_diffs(g, ref)
            changes.append([f"{g} − {ref}", *[num(x, 3) for x in diffs]])
        doc.table(["社会车延误差（秒/辆）", "入口等待", "E0", "E1", "合计至 J2"], changes)
        doc.paragraph("正值表示延误增加，负值表示减少。相同车辆使用同一自由流基准，因此耗时差也等于延误差。")
        diffs = social_diffs("C", "B")
        if abs(diffs[-1]) > p.EPS and all(d*diffs[-1] >= -p.EPS for d in diffs[:-1]):
            part = int(np.argmax(np.abs(diffs[:-1])))
            where = ("入口等待", "E0", "E1")[part]
            doc.paragraph(f"C 与 B 的社会车耗时差中，{where} 占 {100*diffs[part]/diffs[-1]:.2f}%。"
                          "这一比例按组均值之差计算，包含入口等待。")
    doc.figures(figures, ("segment_delay",))


def bus_results(doc, tables, p, figures):
    seg = tables["segments"]
    base = seg[(seg.seed == "mean") & (seg.type == "bus")].set_index(["section", "group"])
    rows = []
    for part, name in (("j2", "含等待到 J2"), ("j2_road", "E0＋E1 路内"), ("e0", "E0"), ("e1", "E1")):
        for g in p.GROUPS:
            z = base.loc[part, g]
            rows.append([name, g, num(z.time_s, 4), num(z.delay_s, 4), num(z.time_diff_s, 4),
                         num(z.time_growth_pct, 4), num(z.delay_growth_pct, 4)])
    doc.table(["范围", "组别", "耗时（秒）", "行程延误（秒）", "与 A 的时间差（秒）",
               "耗时增长率（%）", "延误增长率（%）"], rows)
    doc.paragraph("两项增长率分别用本组与 A 组的平均耗时差、平均延误差，除以 A 组对应的均值。"
                  "分母为零时留空。分段延误的基准可能很小，百分比需与秒数合看。")
    if base.loc["entry", "A"].time_s == base.loc["entry", "B"].time_s == base.loc["entry", "C"].time_s == 0:
        doc.paragraph(f"三组主窗公交均无入口等待，故两种到 J2 的计时结果相同。"
                      f"本批公交到 J2 的平均自由流基准为 {base.loc['j2', 'A'].free_s:.3f} 秒。")
    for g in ("B", "C"):
        e0, e1, j2 = (base.loc[k, g] for k in ("e0", "e1", "j2"))
        detail = ""
        if j2.delay_diff_s > p.EPS and e0.delay_diff_s >= 0 and e1.delay_diff_s >= 0:
            detail = f"其中 E1 占净增加量的 {num(e1.signed_share_of_change_pct, 2)}%。"
        doc.paragraph(f"{g} 相对 A，公交 E0 耗时变化 {e0.time_diff_s:+.4f} 秒，E1 变化 {e1.time_diff_s:+.4f} 秒，"
                      f"含入口等待后净变化 {j2.time_diff_s:+.4f} 秒。{detail}")
    doc.paragraph("分段归因用保留正负号的时间差，标识时间损失发生在哪一段。"
                  "上游速度和车序会影响下游，分段差值本身无法识别单一成因。")
    doc.section("distribution", "公交新增延误的分布")
    doc.paragraph("每班相对同一清单同一编号的 A 组取差，负值按零计。各段分别取正部，"
                  "E0 和 E1 的正新增均值不能直接相加。以下分布合并所有主窗计划班次，含零值。")
    dist = tables["bus_distribution"]
    dist = dist[dist.seed == "pooled"].set_index(["section", "group"])
    rows = []
    for part, title in (("j2", "到 J2"), ("e0", "E0"), ("e1", "E1")):
        for group in p.GROUPS:
            z = dist.loc[part, group]
            rows.append([title, group, int(z.n)] + [num(z[k], 4) for k in
                        ("mean_s", "p50_s", "p90_s", "p95_s", "p99_s", "maximum_s")])
    doc.table(["范围", "组别", "班次", "平均（秒）", "P50", "P90", "P95", "P99", "最大"], rows)
    bins = tables["bus_bins"]
    bins = bins[(bins.seed == "pooled") & (bins.section == "j2")]
    rows = []
    for label, sub in bins.groupby("interval", sort=False):
        entries = sub.set_index("group")
        rows.append([label] + [f"{int(entries.loc[g, 'count'])}（{entries.loc[g, 'pct']:.2f}%）"
                               for g in p.GROUPS])
    doc.table(["到 J2 正新增延误区间（秒）", "A 班次（占比）", "B 班次（占比）", "C 班次（占比）"], rows)
    tail_rows = []
    for cut, sub in bins.dropna(subset=["upper_inclusive_s"]).groupby("upper_inclusive_s"):
        if cut <= 0:
            continue
        entries = sub.set_index("group")
        row = [f"超过 {cut:g} 秒"]
        for g in ("B", "C"):
            z = entries.loc[g]
            row.extend([f"{int(z.above_upper)} 班（{z.above_upper_pct:.2f}%）", num(z.above_delay_share_pct)])
        tail_rows.append(row)
    doc.table(["到 J2 正新增延误", "B 班次（占比）", "B 延误占比（%）",
               "C 班次（占比）", "C 延误占比（%）"], tail_rows)
    doc.paragraph("延误占比为超过该阈值的班次贡献的全部正新增秒数，除以本组所有班次的正新增秒数。"
                  "各行阈值逐渐提高，超限班次有重叠。")
    doc.paragraph(f"区间左开右闭。按 {p.DT:g} 秒间隔的相邻轨迹点插值，细小差异只反映本次仿真。"
                  "各个阈值以上的占比见 bus_thresholds.csv，分段及逐种子频数见 bus_bins.csv。")
    doc.figures(figures, ("bus_bins", "bus_delay"))
    b = tables["buses"]
    rows = []
    for group in ("B", "C"):
        sub = b[b.group == group]
        for stopped, z in sub.groupby(sub.a_stops.gt(0)):
            rows.append(["有停车" if stopped else "无停车", group, len(z), int(z.stops.gt(0).sum()),
                         num(z.e0_diff_s.mean(), 4), num(z.e1_diff_s.mean(), 4), num(z.added_s.mean(), 4),
                         int(z.added_s.gt(p.DT + p.EPS).sum())])
    doc.table(["同班 A 过线前", "组别", "班次", "本组有停车", "E0 净差（秒）", "E1 净差（秒）",
               "平均正新增（秒）", f"超过 {p.DT:g} 秒的班次"], rows)
    doc.paragraph(f"按同班 A 的过线前停车记录分层，便于检查没有停车时仍发生的延误。"
                  f"停车按归档设置判定，速度低于 {p.LOW:g} m/s 持续 {p.STOP_S:g} 秒。"
                  "这些班次属于原有三组，分层只作描述。")
    rows = []
    for g in ("B", "C"):
        z = b[b.group == g]
        v = z.loc[z.added_s.idxmax()]
        rows.append([g, int(v.seed), v.id, num(v.e0_diff_s, 4), num(v.e1_diff_s, 4),
                     num(v.added_s, 4), num(v.j2_time_growth_pct, 2), int(v.missed_green)])
    doc.table(["最大正新增班次", "种子", "编号", "E0 净差（秒）", "E1 净差（秒）",
               "到 J2 正新增（秒）", "同班耗时增长（%）", "错过绿末"], rows)
    doc.figures(figures, ("bus_profile",))


def narrate(raw, out, design, tables, figures):
    p = parameters(design)
    r, b, audit = tables["runs"], tables["buses"], tables["audit"]
    m = tables["summary"].pivot(index="group", columns="field", values="mean")
    pairs = tables["comparisons"].set_index(["pair", "field"])
    n = len(p.seeds)
    subtitle = (f"{n} 份配对清单 · 社会车 {p.SOCIAL_FLOW:g} 辆/h · CAV {p.CAV_SHARE:.1%} · "
                f"公交间隔 {p.BUS_HEADWAY:g} s · 统计 [{p.warm}, {p.end}) s")
    scoped = "segments" in tables
    if scoped:
        subtitle += f" · 主范围 E0＋E1（{p.LINE:g} m）"
    doc = Document(design["name"], subtitle)

    def results(fields):
        rows = [[title] + [num(m.loc[g, key], digits) for g in p.GROUPS] for key, title, digits in fields]
        doc.table(["指标", "A 全时专用", f"B 固定 {p.FIXED_D:g} m", "C 动态共享"], rows)

    def change(pair, key, units, digits):
        row = pairs.loc[(pair, key)]
        if pd.isna(row.delta):
            return "缺少可配对的样本"
        if abs(row.delta) < p.EPS:
            return "均值相同"
        magnitude = num(abs(row.delta), digits)
        if float(magnitude.replace(",", "")) == 0:
            magnitude = f"{abs(row.delta):.3g}"
        part = ("增加 " if row.delta > 0 else "减少 ") + magnitude + " " + units
        if pd.notna(row.relative_pct) and abs(row.relative_pct) > .005:
            part += f"（{abs(row.relative_pct):.2f}%）"
        return part

    doc.section("overview", "核心比较")
    time_field = "social_j2_time_s" if scoped else "social_time_s"
    time_name = "社会车含入口等待到 J2 平均耗时" if scoped else "社会车平均全程耗时"
    text = (f"C 相对 A，社会车实际过线率{change('CA', 'flow_social', '辆/h', 2)}，"
            f"{time_name}{change('CA', time_field, 's/辆', 2)}。"
            f"C 相对 B，{time_name}{change('CB', time_field, 's/辆', 2)}，"
            f"公交正新增过线延误{change('CB', 'bus_added_s', 's/班', 4)}。")
    if scoped:
        text += (f"仅看入网后的 E0＋E1，C 相对 A 的社会车行程时间"
                 f"{change('CA', 'social_j2_road_time_s', 's/辆', 2)}。")
    print(text, flush=True)
    doc.paragraph(text)
    if scoped and p.ab_batch:
        doc.paragraph(f"A、B 来自 {p.ab_batch}，C 来自 {design['name']}。三组按相同车辆计划及种子配对，"
                      "使用各自的原始数据和源码指纹。")
    if p.terminal_event:
        doc.paragraph(f"三段路网 E0、E1、E2 长度依次为 {p.E0_LENGTH:g}、{p.E1_LENGTH:g}、{p.E2_LENGTH:g} m。"
                      f"J1 在 {p.CUTOFF:g} m，之后禁止换道。信号灯在 E1 末端 J2（{p.LINE:g} m）。"
                      f"过线时刻按相邻帧插值，出段按到达 E2 末端 J3 的仿真步末计时，分辨率为 {p.DT:g} s。")
    else:
        doc.paragraph(f"本报告来自旧五段路网，含 HDV 换道预留段和 {p.TAIL:g} m 观测延伸段。"
                      f"出段时刻按 {p.EXIT:g} m 断面插值。此批次仅作历史参照。")
    doc.paragraph(f"公交、CAV、HDV 跟驰模型依次为 {'、'.join(p.FOLLOW_MODEL)}。"
                  f"社会车限速 {p.V*3.6:g} km/h，公交上限 {p.BUS_V*3.6:g} km/h。"
                  f"信号周期 {p.CYCLE} s，绿灯 {p.GREEN} s，黄灯 {p.YELLOW} s。"
                  f"每组主窗计划社会车 {r.loc[r.group == 'A','social_n'].sum():,} 辆，公交 {len(b)//3:,} 班。")
    key_metrics = [("flow_social", "社会车过线率（辆/h）", 2),
                   ("all_time_s", "全车全程耗时（s/辆）", 2),
                   ("social_time_s", "社会车全程耗时（s/辆）", 2),
                   ("bus_added_s", "公交正新增过线延误（s/班）", 4)]
    if scoped:
        key_metrics = [("flow_social", "社会车 J2 过线率（辆/h）", 2),
                       ("social_j2_road_time_s", "社会车 E0＋E1 路内耗时（秒/辆）", 2),
                       ("social_j2_road_delay_s", "社会车 E0＋E1 路内延误（秒/辆）", 2),
                       ("social_entry_time_s", "社会车入口等待（秒/辆）", 2),
                       ("social_j2_time_s", "社会车含等待到 J2 耗时（秒/辆）", 2),
                       ("social_j2_delay_s", "社会车含等待到 J2 延误（秒/辆）", 2),
                       ("bus_j2_time_s", "公交含等待到 J2 耗时（秒/班）", 4),
                       ("bus_j2_delay_s", "公交到 J2 行程延误（秒/班）", 4),
                       ("bus_added_s", "公交正新增过线延误（秒/班）", 4)]
        doc.paragraph("两类车均在 J2 截止统计。路内耗时从实际入网开始，含等待的总耗时从计划发车开始。"
                      "行程延误以逐车自由流时间为基准，"
                      "公交正新增过线延误以同班 A 的实际过线时刻为基准。")
    results(key_metrics)
    rows = []
    for key, name, digits in key_metrics:
        row = [name]
        for pair in ("CA", "BA", "CB"):
            v = pairs.loc[(pair, key)]
            value = num(v.delta, digits)
            if pd.notna(v.lo) and pd.notna(v.hi):
                value += f" [{num(v.lo, digits)}, {num(v.hi, digits)}]"
            row.append(value)
        rows.append(row)
    doc.table(["清单配对差", "C − A", "B − A", "C − B"], rows)
    doc.paragraph("每份清单先求指标，再对清单等权平均。差值取前组减后组。横线表示缺少样本或分母不适用。"
                  + (f"方括号为配对重抽 {cfg.BOOT_N:,} 次的 {cfg.CONFIDENCE:.1%} 百分位区间。"
                     "每项只采用三组该指标均可计算的清单，有效份数见 summary.csv。"
                     if n > 1 else "本批只有一份清单，仅报告点估计。"))
    if 1 < n <= 5:
        doc.paragraph("配对清单较少，区间仅描述本场景下的样本波动。请结合 runs.csv 中各清单的变化方向判断。")
    doc.figures(figures, ("trade",))

    doc.section("road", "道路效率与入口积压")
    end = f"J2（{p.LINE:g} m）" if scoped else f"{p.EXIT:g} m 出段"
    doc.paragraph(f"按社会车实际过线时刻计数，再换算为每小时流率。行程按计划发车时刻入窗，"
                  f"从计划发车跟踪到 {end}，包含入口等待。未过线存量包括尚未入网和已入网尚未过线的车辆。")
    road_metrics = [("offered_social", "实际计划到达率（辆/h）", 2), ("admitted_social", "实际入网率（辆/h）", 2),
                    ("flow_all", "全车过线率（辆/h）", 2), ("lane0_social", "公交道社会车过线率（辆/h）", 2),
                    ("access_pct", "公交道占社会车过线比例（%）", 2), ("social_entry_s", "社会车入口等待（秒/辆）", 2)]
    if scoped:
        road_metrics.extend([("social_j2_time95_s", "社会车含等待到 J2 耗时 P95 的清单均值（秒）", 2),
                             ("social_j2_delay95_s", "社会车到 J2 延误 P95 的清单均值（秒）", 2),
                             ("cav_j2_time_s", "CAV 到 J2 耗时（秒/辆）", 2),
                             ("hdv_j2_time_s", "HDV 到 J2 耗时（秒/辆）", 2)])
    else:
        road_metrics.extend([("exit_social", "社会车出段率（辆/h）", 2),
                             ("social_in_road_s", "社会车入网后耗时（秒/辆）", 2),
                             ("social_time95_s", "社会车耗时 P95 的清单均值（秒）", 2),
                             ("social_delay_s", "社会车延误（秒/辆）", 2),
                             ("cav_time_s", "CAV 全程耗时（秒/辆）", 2), ("hdv_time_s", "HDV 全程耗时（秒/辆）", 2)])
    results(road_metrics + [("pending0", "窗初社会车存量（辆）", 2), ("pending1", "窗末社会车存量（辆）", 2),
                            ("outside1", "窗末待入网社会车（辆）", 2), ("mean_stopped", "平均停车排队车辆（辆）", 2)])
    doc.paragraph("社会车延误以每辆车按自身期望速度自由行驶的时间下界为参照。"
                  "实际过线率描述本次需求、信号和观察时长下的通行表现，不能据此推断最大可持续通行能力。")
    doc.figures(figures, ("time", "flow", "pending"))

    if scoped:
        section_results(doc, tables, p, figures)
    doc.section("bus", "公交行程时间与延误增长率" if scoped else "公交实际延误与长尾")
    doc.paragraph(f"按种子和车辆编号找同班 A。正新增过线延误取实际过线差与 0 的较大值，零延误班次也计入均值。"
                  f"错过绿末指 A 在绿灯过线而当前组到该绿灯结束仍未过线。跨周期按实际过线周期判断，"
                  f"两者需要分开。绝对差异不超过 {p.EPS:g} s 视为零。")
    if b.empty:
        doc.paragraph("主窗没有计划公交，当前样本无法评价公交影响。")
    else:
        results([("bus_signed_s", "有符号过线差（s/班）", 4),
                 ("bus_guard_added_s", f"{p.CUTOFF:g} m 正新增延误（s/班）", 4),
                 ("mean_peak_lag_m", "同时观测时最大落后距离均值（m）", 3),
                 ("mean_abs_gap_change_s", "相对 A 车头时距绝对变化（s）", 3)])
        rows = []
        for g in p.GROUPS:
            s = b[b.group == g]
            rows.append([g, len(s), num(s.added_s.quantile(.95), 4), num(s.added_s.max(), 4),
                         s.late_step.sum(), s.missed_green.sum(), s.cycle_lost.sum(), s.extra_stops.sum()])
        doc.table(["组别", "班次", "P95（s）", "最大（s）", f"超过 {p.DT:g} s", "错过绿末", "跨周期", "新增停车次数"], rows)
        doc.paragraph("上表合并全部班次统计。公交时间差使用实际轨迹，控制器内部参考轨迹只用于仿真决策。")
        if scoped:
            bus_results(doc, tables, p, figures)
        else:
            doc.figures(figures, ("bus_delay", "bus_profile"))

    if scoped:
        doc.section("appendix", f"补充核对 · 含 E2 到 J3（{p.EXIT:g} m）")
        results([("social_time_s", "社会车到 J3 耗时（秒/辆）", 2),
                 ("social_delay_s", "社会车到 J3 延误（秒/辆）", 2),
                 ("bus_time_s", "公交到 J3 耗时（秒/班）", 4),
                 ("bus_delay_s", "公交到 J3 延误（秒/班）", 4),
                 ("bus_exit_added_s", "公交正新增出段延误（秒/班）", 4)])
        doc.paragraph("以上保留原版出段口径供核对。J3 自由流时间按到达事件整步计时，"
                      "含终点容差。主表的 J2 自由流时间按连续过线时刻计算。")

    doc.section("timing", "仿真耗时")
    rows = []
    for g in p.GROUPS:
        a = audit[audit.group == g]
        rows.append([g, num(a.runtime_min.mean()), num(a.runtime_min.min()), num(a.runtime_min.max()),
                     num(1000*a.runtime_s.sum()/a.ticks.sum())])
    doc.table(["组别", "平均每次（min）", "最短（min）", "最长（min）", "每步均摊（ms）"], rows)
    doc.paragraph("单次耗时含 SUMO、控制器、运行期日志和遇到的首次编译。计时从预热开始，直到仿真实际结束。"
                  "不含建网和事后分析。并行运行时各次耗时有重叠。")
    if "manager_mean_ms" in audit:
        rows = []
        for g in p.GROUPS:
            a = audit[audit.group == g]
            rows.append([g] + [num(a[k].mean(), 3) for k in
                             ("mobil_mean_ms", "manager_mean_ms", "step_mean_ms", "step_p95_ms", "step_p99_ms")]
                        + [int(a.step_over_step.sum())])
        doc.table(["组别", "MOBIL", "动作选择", "整步均值", "整步 P95", "整步 P99",
                   f"整步超过 {p.DT:g} s 的步数"], rows)
        doc.paragraph("表中耗时单位为毫秒。按主统计窗分别求每个种子的均值及分位数后取组均值，超限步数按组合计。"
                      "整步含 TraCI、状态更新、日志及指令执行。动作选择含准入与清空。"
                      "直接读取原始 times_s.npy 可用行号加 1 得到 tick，三列为整步、MOBIL、动作选择，单位秒。")
        if hasattr(p, "CANDIDATES"):
            review = ("按序详审至首辆通过或候选队列用尽" if p.CANDIDATES is None
                      else f"每步最多详审 {p.CANDIDATES} 辆车")
            doc.paragraph(f"C 对每班公交的预测新增过线容差上限为 {p.DELAY_MAX:g} s，在绿末收紧。"
                          f"{review}，每步最多批准 1 辆借入。换道阶段考虑跨车道影响，后续仅预测公交道。"
                          "预测容差不能替代实际延误评价。")
            if getattr(p, "DYNAMIC_LAG", False):
                doc.paragraph(f"C 常规位置阈值 {p.LAG_MAX:g} m。参考轨迹无停车时可按班次最低参考速度补充审核。"
                              f"过线预算中预留 {p.LAG_MARGIN_S:g} s，常规及慢响应均须通过，且短时社会车净收益为正。")
                if getattr(p, "STOP_RECOVERY", False):
                    margin = getattr(p, "RECOVERY_GREEN_STEPS", 0) / p.HZ
                    doc.paragraph(f"参考需在红灯停车时，补充审批要求借道车在公交放行前的绿灯过线，"
                                  f"两种预测均须预留至少 {margin:g} s 绿灯。公交在绿灯前最后 "
                                  f"{p.STOP_S:g} s 恢复停车位置，绿初无借道车压在前方，恢复后至 J2 仍满足基础上限。")

    doc.section("checks", "控制行为与运行核查")
    rows = []
    for g in p.GROUPS:
        s = r[r.group == g]
        rows.append([g] + [int(s[key].sum()) for key in ("issued", "confirmed", "voluntary", "clearance_issued", "clearance")])
    doc.table(["组别", "借道发令", "确认借道", "自主返回完成", "清空发令", "清空完成"], rows)
    doc.paragraph("按发令时刻入窗并追踪最终状态，上表为全部清单合计。行为记录用于解释共享效果。"
                  "三个方案共用改进 MOBIL，组间差异不能单独识别改进 MOBIL 的增益。")
    if "ranked_grants" in tables:
        c = audit[audit.group.eq("C")]
        if getattr(p, "RANK_BUS_WINDOW", False):
            doc.paragraph("同一步有多个候选时，排队模型预估挤占在途公交放行时间的申请在等待优先后靠后审核。"
                          f"主窗有 {int(c.rank_deferred.sum())} 条此类候选记录，"
                          f"其中 {int(c.rank_deferred_won.sum())} 条获批。该估计不能直接拒绝申请。")
        doc.paragraph("同一优先级内先按预计能提前至少一个周期过线的社会车数量排序，再按社会车净节时、"
                      "短时净位移与申请时刻排序。定期复查保留等待优先。公交占用放行位置，公交时间独立保护。")
        doc.paragraph(f"主窗 {int(c.rank_ticks.sum())} 个竞争步中，{int(c.rank_reordered.sum())} 步顺序不同，"
                      f"{int(c.rank_first_changed.sum())} 步首位变化，{int(c.rank_awarded.sum())} 步有借道批准。"
                      f"其中 {int(c.rank_promoted.sum())} 次获批者在新排序中名次提前。"
                      "顺序差异以同一快照的两套顺序比较，无法单独代表实际节时或获批对象变化。")
        checked = tables["ranked_grants"].dropna(subset=["enter_error_s"])
        if len(checked):
            error = checked.enter_error_s.abs()
            doc.paragraph(f"其中 {len(checked)} 次完成借道并沿公交道过线。按发令时刻的预计过线时刻复核，"
                          f"{int(checked.cycle_error.eq(0).sum())} 次命中过线周期，"
                          f"绝对误差均值 {error.mean():.3f} 秒，P95 为 {error.quantile(.95):.3f} 秒。"
                          "只比较最终留在公交道的本次借道。保持原车道的反事实收益无法用同一辆车的实际轨迹直接验证。")
    if "lag_audit" in tables:
        check = tables["lag_audit"]
        c = audit[audit.group.eq("C")]
        doc.paragraph(f"C 组主窗补充发令 {int(c.extra_issued.sum())} 次，完成 {int(c.extra_confirmed.sum())} 次。"
                      "逐班核验两种响应、位置阈值、停车次数、过线余量和补充准入收益。")
        if c.extra_issued.sum():
            doc.paragraph(f"使用额外位置余量的班次中，两种预测距原截止时刻的最小余量为 "
                          f"{c.extra_min_margin_s.min():.6f} s。")
        if len(check):
            doc.paragraph(f"主窗使用虚拟公交扩展余量的借道指令共 {int(c.virtual_extra_issued.sum())} 次。"
                          "另按预计入网步与主窗计划公交匹配，仅复核参考过线时刻一致且实车参考可扩展的主窗审批。"
                          f"共 {int(check.virtual_checks.sum()):,} 条，其中虚拟最低速度为零 "
                          f"{int(check.virtual_zero_vmin.sum()):,} 条，位置上限不一致 "
                          f"{int(check.virtual_limit_mismatch.sum()):,} 条。同一申请重复审批会分别计数。")
            if "recovery_checks" in check:
                involved = check[check.recovery_checks.gt(0)]
                doc.paragraph(f"主窗按发令统计，位置恢复补充批准 {int(c.recovery_issued.sum())} 次，"
                              f"完成 {int(c.recovery_confirmed.sum())} 次。按公交计划统计，"
                              f"{len(involved)} 班关联恢复审批，实测通过恢复核验 {int(involved.restored.eq(1).sum())} 班，"
                              f"未通过 {int(involved.restored.eq(0).sum())} 班，缺少完整对照 {int(involved.restored.isna().sum())} 班。"
                              "全程峰值保留恢复前的暂时滞后。对可恢复班次另核对恢复时刻起至过线的位置。")
            doc.paragraph(f"主窗 {len(check)} 班公交中，全程位置滞后曾超过基础或动态门槛 "
                          f"{check.lag_excess_m.gt(0).sum()} 班，缺少完整位置对照 "
                          f"{check.lag_excess_m.isna().sum()} 班。实际过线晚于在线参考截止时刻 "
                          f"{check.deadline_excess_s.gt(0).sum()} 班，最大超出 {check.deadline_excess_s.max():.6f} s。"
                          "这些偏差相对在线模型计算。公交新增过线延误仍以同班 A 的实际过线时刻为基准。")
    if p.STOP_AFTER_COHORT:
        doc.paragraph(f"主窗后按原需求最多继续发车 {p.post} s。预热及主窗计划发车的全部车辆驶出 J3 后结束。"
                      f"共核验目标行程 {audit.required.sum():,} 条，其中主窗 {audit.main_exited.sum():,} 条。"
                      f"窗后背景计划有 {audit.unfinished_background.sum():,} 条未出段，包含尚未入网或尚未到达发车时刻的车辆。")
    else:
        doc.paragraph(f"主窗结束后继续发车 {p.post} s，随后最多排空 {p.drain - p.post} s。")
    doc.paragraph(f"全部 {len(r)} 次运行共记录 {audit.plans.sum():,} 条全程计划，完成 {audit.exited.sum():,} 条。"
                  + (f"核对 {audit.frame_rows.sum():,} 行轨迹。" if cfg.CHECK_FRAMES else "本次未逐帧复核。"))
    if audit.pending_after_post.sum():
        doc.paragraph(f"有 {audit.pending_after_post.sum():,} 条主窗计划行程在停发后才出段。"
                      "这些行程已保留，末段可能受需求停止影响，请复核 POST_DEMAND。")
    if audit.cutoff_total.sum() or r.incomplete_bus_checks.sum():
        doc.paragraph(f"有 {audit.cutoff_total.sum()} 次预测时域不足的检查和 {r.incomplete_bus_checks.sum()} 次"
                      "未完成的公交检查。请对照原始 requests.csv.gz 复核。")
    notes = tables["warnings"]
    doc.paragraph(f"SUMO 日志共 {len(notes)} 条，完成相邻帧减速度核对 {audit.warnings_checked.sum()} 条。"
                  + ("详细记录见 warnings.csv，含警告清单全部保留。" if len(notes) else ""))
    if len(notes):
        doc.table(["种子", "组别", "日志原文", "核对"], [[w.seed, w.group, w.message, "已核对" if w.verified else "需复核"]
                  for w in notes.head(12).itertuples()])
    path = Path(os.path.relpath(raw, out)).as_posix()
    links = []
    if "ranked_grants" in tables:
        links.append(("C 组多车竞争步的获批申请", "ranked_grants.csv"))
    if "lag_audit" in tables:
        links.append(("C 组逐班预测与实测偏差", "lag_audit.csv"))
    if scoped:
        links += [("分段时间、延误与增长率", "segments.csv"), ("公交延误分位数", "bus_distribution.csv"),
                  ("公交分段频数与占比", "bus_bins.csv")]
        if p.ab_batch:
            from .data import source_raw
            previous_path = Path(os.path.relpath(source_raw(raw, p, "A"), out)).as_posix()
            links.append(("A、B 原始数据", previous_path + "/"))
    doc.save(out, links + [("运行指标", "runs.csv"), ("均值与区间", "summary.csv"), ("配对差", "comparisons.csv"),
                   ("逐班公交", "buses.csv"), ("延误阈值", "bus_thresholds.csv"), ("逐车行程", "vehicles.csv.gz"),
                   ("逐车节时统计", "people.csv"), ("逐周期", "cycles.csv"), ("分时段", "blocks.csv"),
                   ("运行核查", "audit.csv"), ("日志", "warnings.csv"), ("C 原始数据" if scoped and p.ab_batch else "原始数据", path + "/"),
                   ("原始设计", path + "/design.json"), ("分析设置", "analysis.json")], tables["vehicles"])


def generate(raw, out, design):
    """不改原始目录。只有全部清单通过校验后，才输出报告。"""
    require(not out.exists() or not any(out.iterdir()), f"拒绝覆盖已有结果 {out}")
    tables = study(raw, design)
    out.mkdir(parents=True, exist_ok=True)
    print("3/3  导出表格、图件与中文报告", flush=True)
    for name, frame in tables.items():
        suffix = ".csv.gz" if name == "vehicles" else ".csv"
        frame.to_csv(out / (name + suffix), index=False, encoding="utf-8-sig", float_format="%.15g")
    figures = plot(raw, out, tables, parameters(design))
    meta = {"source": design["name"], "design_sha256": sha(raw / "design.json"),
            "parameters": {k: getattr(cfg, k) for k in ("CHECK_FRAMES", "BOOT_N", "BOOT_SEED",
                           "CONFIDENCE", "BUS_THRESHOLDS", "BLOCK_S", "FIGURE_DPI")},
            "rows": {k: len(v) for k, v in tables.items()}}
    if "segments" in tables:
        meta.update(primary="planned_to_J2", road_only="depart_to_J2", distance_m=design["design"]["LINE"],
                    delay_reference="per_vehicle_desired_speed", positive_bus_reference="matched_A",
                    sources=tables["audit"][["group", "source_batch", "source_code"]].drop_duplicates().to_dict("records"))
    (out / "analysis.json").write_text(json.dumps(meta, ensure_ascii=False, indent=2), encoding="utf-8")
    narrate(raw, out, design, tables, figures)
    return out / "index.html"
