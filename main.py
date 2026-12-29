"""在 PyCharm 运行本文件即可。参数都在同目录的 config.py。"""
import multiprocessing
import sys
import traceback
import webbrowser
from datetime import datetime
from pathlib import Path

import config as cfg


def local_name(name):
    if (not isinstance(name, str) or not name or len(name) > 100
            or any(not (x.isalnum() or x in "-_") for x in name)):
        raise ValueError("批次名只能使用汉字、字母、数字、下划线和短横线，请勿填写路径。")
    return name


def new_folder(parent, label):
    """只创建新目录，即使同一秒内点击两次也不会复用旧目录。"""
    stamp = datetime.now().strftime("%Y%m%d_%H%M%S_%f")
    path = parent / f"{local_name(label)}_{stamp}"
    path.mkdir(parents=True, exist_ok=False)
    return path


def main():
    cfg.validate()
    if cfg.RUN_MODE == "network":
        from sharing.scene import preview
        for path in preview():
            print(f"已生成路网  {path}")
        print("仅调用 netconvert 建网。未生成车流、未启动仿真。")
        return
    try:
        from analysis.report import generate
        from analysis.data import read_design
    except ModuleNotFoundError as exc:
        if exc.name not in {"numpy", "pandas", "matplotlib", "numba"}:
            raise
        raise RuntimeError(f"当前解释器 {sys.executable} 缺少 {exc.name}，请在 PyCharm 安装 requirements.txt 中的依赖。") from exc

    results = (cfg.ROOT / Path(cfg.RESULTS_DIR).expanduser()).resolve()
    print(f"项目目录  {cfg.ROOT}\nPython  {sys.executable}\n结果目录  {results}", flush=True)
    if cfg.RUN_MODE == "analyze":
        source = results / local_name(cfg.ANALYSIS_BATCH)
        raw = source / "raw"
        design = read_design(raw)
        print(f"1/3  仅读取 {source.name} 中的 {len(design['seeds'])} 份清单，使用原批次仿真参数。")
        work = new_folder(source / "reviews", "review")
        out = work
    else:
        from sharing.batch import check_environment, run

        try:
            home = check_environment()
        except ModuleNotFoundError as exc:
            raise RuntimeError(f"找不到 {exc.name}，请检查 Python 依赖和 config.py 中的 SUMO_HOME。") from exc
        w = cfg.Window()
        print(f"E0 {cfg.E0_LENGTH:g} m → E1 {cfg.E1_LENGTH:g} m → E2 {cfg.E2_LENGTH:g} m，"
              f"信号灯 {cfg.TLS_ID} 位于 {cfg.LINE:g} m，终点 {cfg.EXIT:g} m。")
        groups = "C 组，沿用原 A、B" if cfg.RUN_MODE == "c_only" else "3 组"
        print(f"SUMO 目录  {home}\n计划 {len(cfg.SEEDS)} 个种子 × {groups}，"
              f"社会车 {cfg.SOCIAL_FLOW:g} 辆/h，CAV {cfg.CAV_SHARE:.1%}，"
              f"公交间隔 {cfg.BUS_HEADWAY:g} s")
        scope = "预热和主窗计划车辆" if cfg.STOP_AFTER_COHORT else "全清单车辆"
        print(f"预热 {w.warm} s，统计 [{w.warm}, {w.end}) s，"
              f"计划到达至 {w.demand_end} s，{scope}全部驶出后结束，最迟 {w.limit} s。", flush=True)
        if cfg.RUN_MODE == "check":
            print("配置、Python 依赖和 SUMO 安装文件已检查。未调用仿真程序，未生成批次。")
            return
        work = new_folder(results, cfg.BATCH_LABEL)
        raw, out = work / "raw", work / "analysis"

    print(f"本次输出  {work}", flush=True)
    try:
        if cfg.RUN_MODE in ("simulate", "c_only"):
            print("1/3  核对原批次输入，仅运行 C" if cfg.RUN_MODE == "c_only"
                  else "1/3  生成同源清单并运行 A、B、C", flush=True)
            run(raw, home)
            design = read_design(raw)
        print("2/3  核对数据并按清单配对统计", flush=True)
        page = generate(raw, out, design)
    except Exception:
        error_file = work / "error.txt"
        error_file.write_text(traceback.format_exc(), encoding="utf-8")
        print(f"运行未完成。诊断信息保留在 {error_file}", file=sys.stderr)
        raise

    print(f"\n完成。直接打开 {page}\n明细表  {out / 'runs.csv'}\n原始数据  {raw}", flush=True)
    if cfg.OPEN_REPORT:
        try:
            if not webbrowser.open(page.as_uri(), new=2):
                print("请双击上面的 index.html 打开结果。")
        except (OSError, webbrowser.Error):
            print("未能自动打开浏览器，请双击上面的 index.html。")
    return page


if __name__ == "__main__":
    multiprocessing.freeze_support()
    main()
