"""Compact CSV audit trail. Time columns named tick/start/end/t_* contain integer ticks."""
import csv
import gzip
from collections import Counter

import numpy as np

from . import mobil as m
from config import HZ
from .physics import SRC


CHECK = ("bus_check last required_h slack pred_bus_cross lag pred_bus_stops delay insert_wait "
         "interference deadline entry_tick ref_v_min lag_limit")
GAIN = ("own total lane0 lane1 lane2 pred_cross keep_cross pred_clear follower cycle eta margin "
        "k_follow i_follow only_fill")
FIELDS = {
    "requests": "tick id application since x v gap rear fixed_ok leader follower_gap safe j0 jh jl result bus ref_cross " + CHECK + " " + GAIN +
                " gain_m hold_bus_cross remaining marginal trial_slack scenario supplemented",
    "admissions": ("tick id application bus entry_tick ref_cross ref_v_min ref_stops lag_limit deadline "
                   "hold_cross normal_cross slow_cross normal_lag slow_lag normal_stops slow_stops "
                   "gain_m extended recovery recovery_tick "
                   "normal_cav_cross normal_stop_error normal_stop_speed normal_late_lag normal_cav_ahead "
                   "slow_cav_cross slow_stop_error slow_stop_speed slow_late_lag slow_cav_ahead"),
    "ranking": ("tick id application since n_ready distance_rank time_rank fair gain_m "
                "earlier later net_s own_s source_s target_s keep_cross enter_cross bus_excess_s"),
    "applications": "application id start end result",
    "union": "id start end classic improved",
    "protection": "tick bus ref_cross frozen " + CHECK,
    "clearance": ("tick id bus since x gap result interference clear_s road_s margin deadline later "
                  "pred_bus_cross pred_bus_stops pred_clear lag"),
    "actions": ("action id src dst reason application intent t_w t_p t_c t_a t_in t_m t_out t_center t_e "
                "t_first t_f status start_x command_x finish_x leader rear old j0 jh jl peak pred_in pred_out "
                "bus pred_bus_cross pred_bus_stops pred_clear pred_cross follower i_follow only_fill supplemented"),
    "trajectory": "action tick id x y v angle lateral lane near far",
    "paired": "action tick step role vehicle xi vi xc vc x v",
    "validation": ("action tick id src dst reason role vehicle started full status disturbed stopped "
                   "prior_brake obs_in obs_out pred_in pred_out ei ec gain vi vc bias_i bias_c "
                   "peak_i peak_c peak_obs"),
    "follow": "tick follower leader gap sumo_follow model_follow sumo_secure model_secure",
    "hold": "tick id full unchanged ex ev",
    "decisions": ("tick id src d complete classic instant improved valid reason lo ln n o j0 jh jl "
                  "ai an ao da_i da_n da_o window geometry secure instant_ok peak_ok "
                  "inst_b peak base_peak k_in k_out"),
    "bus": "tick id x v rx rv stops",
    "trips": ("id type planned lane depart wait cross phase exit travel stops final_lane right_m "
              "ref_cross ref_stops uncertain ref_lag speed_factor desired_speed exit_tick last_x"),
    "traffic": "tick queue0 queue1 queue2 vehicles",
    "issues": "tick id issue detail",
}


class Records:
    def __init__(self, folder, window):
        self.window = window
        self.trace = gzip.open(folder / "frames.bin.gz", "wb", compresslevel=1)
        self.files = {}
        self.writers = {}
        self.counts = Counter()
        self.max_err = {"identity": 0.0, "first_step": 0.0, "identity_tick": 0, "first_step_tick": 0}
        for name, fields in FIELDS.items():
            dense = name in ("traffic", "bus", "decisions", "trajectory", "requests", "ranking", "protection",
                             "clearance", "validation", "paired", "hold", "follow")
            path = folder / (name + (".csv.gz" if dense else ".csv"))
            f = (gzip.open(path, "wt", encoding="utf-8", compresslevel=2, newline="")
                 if dense else path.open("w", newline="", encoding="utf-8"))
            self.files[name] = f
            self.writers[name] = csv.writer(f)
            self.writers[name].writerow(fields.split())

    def close(self):
        self.trace.close()
        for f in self.files.values():
            f.close()

    def __call__(self, name, **row):
        keys = FIELDS[name].split()
        if not row.keys() <= set(keys):
            raise KeyError((name, row.keys() - set(keys)))
        self.writers[name].writerow(row.get(k) for k in keys)
        self.counts[name] += 1

    def rank(self, *row):
        self.writers["ranking"].writerow(row)
        self.counts["ranking"] += 1

    def in_window(self, tick):
        return self.window.warm * HZ <= tick < self.window.end * HZ

    def issue(self, tick, vid, issue, detail=""):
        self("issues", tick=tick, id=vid, issue=issue, detail=detail)
        self.counts["issue_" + issue] += 1

    def samples_decisions(self, tick):
        return tick % HZ == 0 and self.in_window(tick)

    def decisions(self, sim, ids, s, tick, q, rows, choices):
        # Save both reconstruction residuals on every valid candidate, all ticks.
        for col, label in ((m.ID_ERROR, "identity"), (m.STEP_ERROR, "first_step")):
            maximum = float(np.fmax.reduce(rows[:, :, col], axis=None, initial=0.0))
            if maximum > self.max_err[label]:
                self.max_err[label] = maximum
                self.max_err[label + "_tick"] = tick
        self.counts["valid_direction_ticks"] += int(np.count_nonzero(rows[:, :, m.VALID] == 1))
        self.counts["invalid_direction_ticks"] += int(np.count_nonzero(rows[:, :, m.VALID] == 0))
        self.counts["skipped_long_checks"] += int(np.count_nonzero(rows[:, :, m.REASON] == m.SKIPPED_NONPOSITIVE))
        if not self.samples_decisions(tick):
            return None
        eligible = np.flatnonzero(np.isfinite(rows[:, :, m.VALID]).any(axis=1))
        for i in eligible:
            dirs = np.flatnonzero(np.isfinite(rows[i, :, m.VALID]))
            complete = int(all(rows[i,d,m.VALID] and np.isfinite(rows[i,d,m.JH]) for d in dirs))
            for d in dirs:
                r = rows[i, d]
                def vehicle(h):
                    return ids[int(r[h])] if r[h] >= 0 else ""
                values = [r[h] for h in (m.J0, m.JH, m.JL, m.AI, m.AN, m.AO,
                           m.GAIN_I0, m.GAIN_N0, m.GAIN_O0, m.DELTA_H, m.DELTA_L,
                           m.SECURE, m.INST_OK, m.PEAK_OK, m.INST_B, m.PEAK, m.BASE_PEAK,
                           m.IN_K, m.OUT_K)]
                self.writers["decisions"].writerow(
                    [tick, ids[i], int(s[i, SRC]), d, complete, *choices[i],
                     int(r[m.VALID]), m.LABELS[int(r[m.REASON])],
                     vehicle(m.LO), vehicle(m.LN), vehicle(m.NEW), vehicle(m.OLD), *values])
                self.counts["decisions"] += 1
        # Sample one physical pair without ever calling ACC.getFollowSpeed on
        # a live CAV. The other two types can be checked for both quantities.
        ordered = sorted(range(len(ids)), key=lambda i: ids[i])
        if not ordered:
            return None
        pos = tick // HZ % len(ordered)
        for i in ordered[pos:] + ordered[:pos]:
            l, _ = m.neighbours(q[0][0], q[2][0], i, int(s[i, SRC]))
            if l >= 0:
                check = sim.compare(s, ids, i, l)
                if check is not None:
                    self.writers["follow"].writerow((tick, ids[i], ids[l], *check))
                    self.counts["follow"] += 1
                    break
        if not len(eligible):
            return None
        ordered = sorted(eligible, key=lambda i: ids[i])
        i = ordered[tick // HZ % len(ordered)]
        return (tick, ids[i], int(s[i, SRC]), q[0][:, i].copy(), q[1][:, i].copy())
