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


def narrate(raw, out, design, tables, figures):
    p = parameters(design)
    r, b, audit = tables["runs"], tables["buses"], tables["audit"]
    m = tables["summary"].pivot(index="group", columns="field", values="mean")
    pairs = tables["comparisons"].set_index(["pair", "field"])
    n = len(p.seeds)
    subtitle = (f"{n} 份配对清单 · 社会车 {p.SOCIAL_FLOW:g} 辆/h · CAV {p.CAV_SHARE:.1%} · "
                f"公交间隔 {p.BUS_HEADWAY:g} s · 统计 [{p.warm}, {p.end}) s")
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
    text = (f"C 相对 A，社会车实际过线率{change('CA', 'flow_social', '辆/h', 2)}，"
            f"全车平均全程耗时{change('CA', 'all_time_s', 's/辆', 2)}。"
            f"C 相对 B，社会车平均全程耗时{change('CB', 'social_time_s', 's/辆', 2)}，"
            f"公交正新增过线延误{change('CB', 'bus_added_s', 's/班', 4)}。")
    print(text, flush=True)
    doc.paragraph(text)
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
    doc.figures(figures, ("trade",))

    doc.section("road", "道路效率与入口积压")
    doc.paragraph(f"按社会车实际过线时刻计数，再换算为每小时流率。行程按计划发车时刻入窗，"
                  f"从计划发车跟踪到 {p.EXIT:g} m 出段，包含入口等待。"
                  "未过线存量包含尚未进入路网和已入网尚未过线的车辆。")
    results([("offered_social", "实际计划到达率（辆/h）", 2), ("admitted_social", "实际入网率（辆/h）", 2),
             ("flow_all", "全车过线率（辆/h）", 2), ("lane0_social", "公交道社会车过线率（辆/h）", 2),
             ("access_pct", "公交道占社会车过线比例（%）", 2), ("exit_social", "社会车出段率（辆/h）", 2),
             ("social_entry_s", "社会车入口等待（s/辆）", 2), ("social_in_road_s", "社会车入网后耗时（s/辆）", 2),
             ("social_time95_s", "社会车耗时 P95 的清单均值（s）", 2), ("social_delay_s", "社会车延误（s/辆）", 2),
             ("cav_time_s", "CAV 全程耗时（s/辆）", 2), ("hdv_time_s", "HDV 全程耗时（s/辆）", 2),
             ("pending0", "窗初社会车存量（辆）", 2), ("pending1", "窗末社会车存量（辆）", 2),
             ("outside1", "窗末待入网社会车（辆）", 2), ("mean_stopped", "平均停车排队车辆（辆）", 2)])
    doc.paragraph("社会车延误以每辆车按自身期望速度自由行驶的时间下界为参照。"
                  "实际过线率描述本次需求、信号和观察时长下的通行表现，不能据此推断最大可持续通行能力。")
    doc.figures(figures, ("time", "flow", "pending"))

    doc.section("bus", "公交实际延误与长尾")
    doc.paragraph(f"按种子和车辆编号找同班 A。正新增过线延误取实际过线差与 0 的较大值，零延误班次也计入均值。"
                  f"错过绿末指 A 在绿灯过线而当前组到该绿灯结束仍未过线。跨周期按实际过线周期判断，"
                  f"两者需要分开。绝对差异小于 {p.EPS:g} s 视为零。")
    if b.empty:
        doc.paragraph("主窗没有计划公交，当前样本无法评价公交影响。")
    else:
        results([("bus_signed_s", "有符号过线差（s/班）", 4),
                 ("bus_exit_added_s", "正新增出段延误（s/班）", 4),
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
        doc.figures(figures, ("bus_delay", "bus_profile"))

    doc.section("checks", "控制行为与运行核查")
    rows = []
    for g in p.GROUPS:
        s = r[r.group == g]
        rows.append([g] + [int(s[key].sum()) for key in ("issued", "confirmed", "voluntary", "clearance_issued", "clearance")])
    doc.table(["组别", "借道发令", "确认借道", "自主返回完成", "清空发令", "清空完成"], rows)
    doc.paragraph("按发令时刻入窗并追踪最终状态，上表为全部清单合计。行为记录用于解释共享效果。"
                  "三个方案共用改进 MOBIL，组间差异不能单独识别改进 MOBIL 的增益。")
    doc.paragraph(f"主窗结束后继续发车 {p.post} s，随后最多排空 {p.drain - p.post} s。"
                  f"全部 {len(r)} 次运行共记录 {audit.plans.sum():,} 条全程计划，完成 {audit.exited.sum():,} 条。"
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
    doc.save(out, [("运行指标", "runs.csv"), ("均值与区间", "summary.csv"), ("配对差", "comparisons.csv"),
                   ("逐班公交", "buses.csv"), ("延误阈值", "bus_thresholds.csv"), ("逐车行程", "vehicles.csv.gz"),
                   ("逐车节时统计", "people.csv"), ("逐周期", "cycles.csv"), ("分时段", "blocks.csv"),
                   ("运行核查", "audit.csv"), ("日志", "warnings.csv"), ("原始数据", path + "/"),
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
    (out / "analysis.json").write_text(json.dumps(meta, ensure_ascii=False, indent=2), encoding="utf-8")
    narrate(raw, out, design, tables, figures)
    return out / "index.html"
