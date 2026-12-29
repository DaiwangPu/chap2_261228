"""Reproducible, isolated single-run harness."""
import json
import time
from pathlib import Path


from . import fingerprint, mobil
from config import HZ, NAMES, PROGRESS_S, VEHICLE_PROFILE
from .controller import Manager
from .monitor import Monitor
from .records import Records
from .scene import dump, sha
from .sumo_io import Sumo


def simulate(folder, group, rows, window, progress=True):
    folder = Path(folder)
    path = folder / group
    start = time.perf_counter()
    inputs = json.loads((folder / "inputs.json").read_text(encoding="utf-8"))
    if inputs["design"].get("VEHICLE_PROFILE") != VEHICLE_PROFILE:
        raise ValueError("Incompatible vehicle profile. Generate inputs in a fresh batch.")
    log = Records(path, window)
    observed = Monitor(group, log)
    manager = Manager(group, log)
    planned = len(rows)
    seed = inputs["seed"]
    source = fingerprint()
    print(f"START seed={seed} group={group} n={planned}", flush=True)
    try:
        with Sumo(path, group) as sim:
            for tick in range(1, window.limit * HZ + 1):
                new, ended, states = sim.step(tick)
                ids, s = observed.observe(tick, sim, new, ended, states)
                q, scores, choices = mobil.evaluate(s, tick, group != "A")
                hold = log.decisions(sim, ids, s, tick, q, scores, choices)
                observed.sample_hold(hold)
                live_clear = any(a.reason == "clear" for a in observed.moves.values())
                actions = manager.choose_actions(ids, s, tick, observed.refs, scores, choices,
                                                 observed.changed, live_clear)
                for action in actions:
                    # All response forecasts refer to this exact pre-command state.
                    observed.commit(action, ids, s, scores)
                    sim.actuate(action, ids, tick, s, scores, choices)
                if progress and tick % (PROGRESS_S*HZ) == 0:
                    print(f"  {seed}/{group} t={tick/HZ:.0f}s active={len(ids)} "
                          f"entered={len(observed.trips)} sent={observed.seq} "
                          f"issues={log.counts['issues']} wall={time.perf_counter()-start:.1f}s", flush=True)
                if tick >= window.end * HZ and not ids and len(observed.trips) == planned:
                    break
        manager.finish(tick)
        observed.finish(tick, rows)
    except BaseException as error:
        dump(path / "failure.json", {"tick":locals().get("tick"), "type":type(error).__name__,
             "error":str(error), "seed":seed, "group":group, "code":source})
        raise
    finally:
        log.close()
    summary = dict(group=group, seed=seed, profile=VEHICLE_PROFILE, planned=planned, entered=len(observed.trips),
                   last_tick=tick, runtime_s=round(time.perf_counter()-start, 3),
                   counts=dict(log.counts), observations=dict(observed.counts),
                   max_speed_mps=dict(zip(NAMES, observed.max_speed)),
                   launch_x_max=observed.latest, residual=log.max_err, code=source,
                   manifest=sha(folder / "manifest.csv"), demand=sha(folder / "flow.rou.xml"),
                   config=sha(path / "case.sumocfg"))
    dump(path / "run.json", summary)
    print(f"END {seed}/{group} exited={observed.counts['exited']}/{planned} "
          f"sent={observed.seq} confirmed={log.counts['attempt_confirmed']} "
          f"issues={log.counts['issues']} wall={summary['runtime_s']}s", flush=True)
    if log.counts["issues"] or max(log.max_err["identity"], log.max_err["first_step"]) > 1e-8:
        raise RuntimeError(f"Integrity check failed, inspect {path}/issues.csv and run.json")
    return summary
