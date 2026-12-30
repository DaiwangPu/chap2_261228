"""一个种子生成一份清单，三组共用，进程间按种子分工。"""
import importlib
import json
import os
import platform
import shutil
import subprocess
import sys
import traceback
from concurrent.futures import ProcessPoolExecutor, as_completed
from datetime import datetime, timezone
from pathlib import Path
from zipfile import ZIP_DEFLATED, ZipFile

import config as cfg
from . import fingerprint, scene


def stamp():
    return datetime.now(timezone.utc).isoformat()


def check_environment():
    """检查文件即可。只有 simulate 分支会调用 SUMO 和 netconvert。"""
    candidates = [cfg.SUMO_HOME] if cfg.SUMO_HOME else [os.getenv("SUMO_HOME")]
    if not cfg.SUMO_HOME:
        if (exe := shutil.which("sumo")):
            candidates.append(Path(exe).resolve().parents[1])
        for key in ("ProgramFiles", "ProgramFiles(x86)"):
            if os.getenv(key):
                candidates.append(Path(os.environ[key]) / "Eclipse" / "Sumo")
        candidates += ["/usr/share/sumo", "/usr/local/share/sumo"]
    for value in filter(None, candidates):
        home = Path(value).expanduser().resolve()
        if not all((home / "tools" / name / "__init__.py").is_file() for name in ("traci", "sumolib")):
            continue
        bin_dir = str(home / "bin")
        path = bin_dir if (home / "bin").is_dir() else os.environ.get("PATH", "")
        if not all(shutil.which(name, path=path) for name in ("sumo", "netconvert")):
            continue
        os.environ["SUMO_HOME"] = str(home)
        os.environ["PATH"] = bin_dir + os.pathsep + os.environ.get("PATH", "")
        sys.path.insert(0, str(home / "tools"))
        for package in ("traci", "sumolib", "numba"):
            module = importlib.import_module(package)
            if package != "numba" and not Path(module.__file__).resolve().is_relative_to(home / "tools"):
                raise RuntimeError(f"{package} 来自 {module.__file__}，请确认 SUMO_HOME 和解释器配置。")
        return home
    raise FileNotFoundError(
        f"未找到 SUMO {cfg.VERSION} 的可执行程序及 tools/traci。请在 config.py 设置 SUMO_HOME 为安装根目录。"
    )


def snapshot(raw, home):
    import numba
    import numpy

    versions = {}
    for name in ("sumo", "netconvert"):
        binary = shutil.which(name)
        first = subprocess.check_output([binary, "--version"], text=True, errors="replace").splitlines()[0]
        if cfg.VERSION not in first.split():
            raise RuntimeError(f"当前程序要求 SUMO {cfg.VERSION}，检测到 {first}")
        versions[name] = first
    raw.mkdir()
    files = [cfg.ROOT / name for name in ("main.py", "config.py", "requirements.txt", "README.md")]
    for sub in ("sharing", "analysis"):
        files.extend(p for p in (cfg.ROOT / sub).iterdir() if p.suffix in (".py", ".html"))
    with ZipFile(raw / "source.zip", "x", compression=ZIP_DEFLATED) as archive:
        for path in sorted(files):
            archive.write(path, path.relative_to(cfg.ROOT).as_posix())
    shutil.copyfile(cfg.ROOT / "config.py", raw / "config.py")
    design = dict(
        **cfg.settings(cfg.Window()), name=raw.parent.name, stage="main",
        seeds=list(cfg.SEEDS), post_demand_s=cfg.POST_DEMAND, drain_after_post_s=cfg.DRAIN,
        created_utc=stamp(), jobs=cfg.JOBS, python=platform.python_version(),
        numpy=numpy.__version__, numba=numba.__version__, binaries=versions, sumo_home=str(home),
        code=fingerprint(), source_archive=scene.sha(raw / "source.zip"),
    )
    scene.dump(raw / "design.json", design)
    return design["code"]


def paired_design(raw):
    """Validate the previous ABC design before starting any new simulation."""
    from analysis.data import input_hashes, pairing, read_design, read_json, reference_raw, require

    prior = reference_raw(raw, cfg.ANALYSIS_BATCH)
    old = read_design(prior)
    require(old.get("stage") != "C_only", "c_only 必须引用原始三组批次")
    design = read_json(raw / "design.json")
    for key in ("seeds", "window", "post_demand_s", "drain_after_post_s", "binaries"):
        require(old[key] == design[key], f"当前 {key} 与原批次不一致")
    policy, changed = pairing(old["design"], design["design"])
    design.update(stage="C_only", executed_groups=["C"], c_policy=policy,
                  reference=prior.parent.name, reference_design=scene.sha(prior / "design.json"),
                  reference_code=old["code"], parameter_change=changed)
    identities = {}
    for seed in cfg.SEEDS:
        src = prior / f"s{seed}"
        hashes = input_hashes(src)
        original = read_json(src / "inputs.json")
        require(original["seed"] == seed and original["design"] == old["design"]
                and hashes == {**original["sha256"], "C/case.sumocfg": read_json(src/"C"/"run.json")["config"]},
                f"s{seed} 原批次输入与归档不一致")
        identities[str(seed)] = hashes
    scene.dump(raw / "identical_inputs.json", identities)
    scene.dump(raw / "design.json", design)
    return identities


def run_seed(raw, seed, code, progress, expected=None):
    from .simulation import simulate

    folder = raw / f"s{seed}"
    if fingerprint() != code:
        raise RuntimeError("运行中模型或配置文件发生修改，请保存后重新运行。")
    w = cfg.Window()
    rows = scene.prepare(folder, seed, w)
    inputs = json.loads((folder / "inputs.json").read_text("utf-8"))
    reports = []
    if expected is not None:
        from analysis.data import input_hashes
        if input_hashes(folder) != expected:
            raise RuntimeError(f"s{seed} 路网、发车清单或 C 组 SUMO 配置与原始批次不一致")
    for group in (("C",) if expected is not None else cfg.GROUPS):
        if fingerprint() != code or any(scene.sha(folder / p) != v for p, v in inputs["sha256"].items()):
            raise RuntimeError(f"s{seed} 的输入、配置或模型在运行中发生了修改。")
        r = simulate(folder, group, rows, w, progress=progress)
        exited = r["observations"].get("exited", 0)
        required = r["completion"]["required"]
        if not required <= exited <= len(rows):
            raise RuntimeError(f"s{seed}/{group} 实际到达数与目标行程不符")
        reports.append(dict(seed=seed, group=group, status="ok", exited=exited, required=required,
                            runtime_s=r["runtime_s"], end_s=r["last_tick"] / cfg.HZ, finished_utc=stamp()))
    return reports


def run(raw, home):
    code = snapshot(raw, home)
    paired = paired_design(raw) if cfg.RUN_MODE == "c_only" else None
    count = len(cfg.SEEDS) * (1 if paired else len(cfg.GROUPS))
    jobs = min(cfg.JOBS, len(cfg.SEEDS), 61 if os.name == "nt" else cfg.JOBS)
    n = 0
    with (raw / "progress.jsonl").open("x", encoding="utf-8") as log:
        with ProcessPoolExecutor(max_workers=jobs) as pool:
            futures = {pool.submit(run_seed, raw, seed, code, jobs == 1,
                                   paired[str(seed)] if paired else None): seed for seed in cfg.SEEDS}
            for future in as_completed(futures):
                seed = futures[future]
                try:
                    for record in future.result():
                        print(json.dumps(record, ensure_ascii=False), file=log, flush=True)
                        n += 1
                    print(f"已完成 {n}/{count} 次仿真，s{seed} 本轮运行完毕。", flush=True)
                except BaseException:
                    for task in futures:
                        task.cancel()
                    scene.dump(raw / "failed_seed.json", {"seed": seed, "trace": traceback.format_exc()})
                    raise
    if n != count or fingerprint() != code:
        raise RuntimeError("本轮仿真不完整或参数已修改，停止统计。")
    mark = dict(runs=n, finished_utc=stamp(), progress=scene.sha(raw / "progress.jsonl"),
                design=scene.sha(raw / "design.json"))
    if paired:
        mark.update(groups=["C"], inputs=scene.sha(raw / "identical_inputs.json"))
    scene.dump(raw / ("c_complete.json" if paired else "complete.json"), mark)
