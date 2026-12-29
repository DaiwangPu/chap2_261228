"""无需启动 SUMO 的换道计算、结束条件和离线完整性回归测试。"""
import unittest
from pathlib import Path
from types import FunctionType, SimpleNamespace
from unittest.mock import Mock, patch
from xml.etree import ElementTree as ET

import numpy as np
import pandas as pd

import config as cfg
from analysis import data, metrics
from sharing import mobil
from sharing.completion import Completion
from sharing.records import Records
from sharing.physics import SRC


def car(x, v=0., lane=1, kind=cfg.CAV):
    return [x, v, kind, lane, lane, 0., 0., 0., 0.]


def stopped_queue(lane):
    # 信号前静止排队，末车在 E0。短时预测不能覆盖起步后的横移。
    spacing = cfg.LENGTH[cfg.CAV] + cfg.GAP
    front = cfg.LINE - cfg.STOP_OFFSET
    return np.array([car(front - spacing * k, lane=lane,
                         kind=cfg.CAV if k == 20 or lane == 0 else cfg.HDV)
                     for k in range(20, -1, -1)], dtype=float)


class DriverComputation(unittest.TestCase):
    def compare(self, s, shared=True):
        tick = (cfg.GREEN + cfg.YELLOW + 1) * cfg.HZ + 3
        initial = s.copy()
        full, ref, intentions = mobil.evaluate(s, tick, shared, True)
        short, cur, actual = mobil.evaluate(s, tick, shared, False)
        np.testing.assert_array_equal(s, initial)
        for a, b in zip(full, short):
            np.testing.assert_array_equal(a, b)
        np.testing.assert_array_equal(intentions, actual)
        skipped = cur[:, :, mobil.REASON] == mobil.SKIPPED_NONPOSITIVE
        np.testing.assert_array_equal(ref[~skipped], cur[~skipped])
        scores = [mobil.VALID, mobil.J0, mobil.JH, mobil.JL, mobil.IN_K, mobil.OUT_K,
                  mobil.ID_ERROR, mobil.STEP_ERROR, mobil.DELTA_H, mobil.DELTA_L]
        np.testing.assert_array_equal(ref[:, :, scores], cur[:, :, scores])
        self.assertTrue(np.all(cur[:, :, mobil.JL][skipped] <= 0.))
        self.assertFalse(skipped[s[:, SRC] == 0].any())
        return ref, skipped, actual

    def test_stopped_ordinary_cars_keep_their_intentions(self):
        for shared in (True, False):
            ref, skipped, choices = self.compare(stopped_queue(1), shared)
            self.assertTrue(skipped[0, 2])
            self.assertEqual(bool(skipped[0, 0]), shared)
            self.assertLess(ref[0, 2, mobil.JL], 0.)
            self.assertGreater(ref[0, 2, mobil.CONFIRM], cfg.N)
            self.assertEqual(choices[0, 2], -1)

    def test_forced_exit_always_has_safety_result(self):
        ref, skipped, _ = self.compare(stopped_queue(0))
        self.assertFalse(skipped.any())
        self.assertLess(ref[0, 1, mobil.JL], 0.)
        self.assertGreater(ref[0, 1, mobil.CONFIRM], cfg.N)
        self.assertEqual(ref[0, 1, mobil.REASON], 0)

    def test_positive_choice_keeps_safety_and_scores(self):
        s = np.array([car(380), car(392, 2., kind=cfg.HDV), car(345, 5.), car(320, 5., 0)])
        ref, skipped, choices = self.compare(s)
        self.assertTrue((ref[0, :, mobil.JL] > 0).any())
        self.assertGreaterEqual(choices[0, 2], 0)
        self.assertFalse(skipped[0, choices[0, 2]])

    def test_long_keep_trace_built_only_once_within_one_tick(self):
        s = stopped_queue(1)
        x = s[0, 0]
        s = np.vstack((s, car(x-18., lane=0), car(x-30., lane=2)))
        tick = (cfg.GREEN + cfg.YELLOW + 1) * cfg.HZ + 3
        keep = [mobil.rollout(s, tick, cfg.N, -1, -1, False)]
        # 只统计 driver 直接调用的保持轨迹。首次编译 branch 时，
        # Numba 仍需在模块中找到原始 rollout 函数。
        build = Mock(wraps=mobil.rollout)
        original = mobil.driver.py_func
        driver = FunctionType(original.__code__, {**original.__globals__, "rollout": build})
        for lane in (0, 2):
            row = np.full(mobil.NCOL, np.nan)
            driver(s, tick, keep, 0, lane, row, True)
            self.assertGreater(row[mobil.CONFIRM], cfg.N)
            self.assertGreaterEqual(row[mobil.NEW], 0)
        build.assert_called_once()
        self.assertEqual(len(keep), 2)

    def test_observation_ticks_preserve_full_diagnostics(self):
        log = object.__new__(Records)
        log.window = cfg.Window(warm=2, observe=5)
        self.assertFalse(log.samples_decisions(cfg.HZ))
        self.assertTrue(log.samples_decisions(2 * cfg.HZ))
        self.assertFalse(log.samples_decisions(2 * cfg.HZ + 1))
        self.assertFalse(log.samples_decisions(7 * cfg.HZ))


class EndOfRun(unittest.TestCase):
    def setUp(self):
        self.w = cfg.Window(warm=20, observe=40)
        self.end = self.w.end * cfg.HZ
        self.rows = [SimpleNamespace(vid=k, tick=t) for k, t in
                     (("warm", 0), ("queued", self.end - 1), ("background", self.end))]

    def test_wait_for_queued_plans_even_when_network_is_empty(self):
        c = Completion(self.rows, self.w, True)
        self.assertFalse(c.update(self.end - 1, ["warm"]))
        self.assertFalse(c.update(self.end, []))
        self.assertFalse(c.update(self.end + 1, ["background"]))
        self.assertTrue(c.update(self.end + 5, ["queued"]))
        trips = {r.vid: SimpleNamespace(exit=65.) for r in self.rows[:2]}
        self.assertEqual(c.verify(self.end + 5, trips, self.rows),
                         dict(mode="cohort", required=2, background_planned=1))
        trips["queued"].exit = None
        with self.assertRaisesRegex(RuntimeError, "queued"):
            c.verify(self.end + 5, trips, self.rows)

    def test_no_stop_before_end_and_full_mode_waits_for_background(self):
        c = Completion(self.rows, self.w, True)
        self.assertFalse(c.update(self.end - 1, ["warm", "queued"]))
        self.assertTrue(c.update(self.end, []))
        c = Completion(self.rows, self.w, False)
        self.assertFalse(c.update(self.end, ["warm", "queued"]))
        self.assertTrue(c.update(self.end + 1, ["background"]))
        self.assertEqual(c.required, 3)

    def test_analysis_rejects_missing_target_even_if_counts_match(self):
        ids = [r.vid for r in self.rows]
        plans = pd.DataFrame({"planned_tick": [r.tick for r in self.rows]}, index=ids)
        p = SimpleNamespace(STOP_AFTER_COHORT=True, HZ=cfg.HZ, end=self.w.end, limit=self.w.limit)
        r = dict(entered=3, observations={"exited": 2}, last_tick=90 * cfg.HZ,
                 completion=dict(mode="cohort", required=2, background_planned=1))
        t = pd.DataFrame({"depart": [0., 70., 80.], "cross": [20., 87., np.nan],
                          "exit": [30., 90., np.nan]}, index=ids)
        t["exit_tick"] = t.exit * p.HZ
        _, finished = data.check_completion("A", t, plans, p, r)
        self.assertEqual(list(t.index[finished]), ids[:2])
        bad = t.copy()
        bad.iloc[[1, 2]] = t.iloc[[2, 1]].to_numpy()
        with self.assertRaisesRegex(ValueError, "queued"):
            data.check_completion("A", bad, plans, p, r)
        with self.assertRaisesRegex(ValueError, "结束时步"):
            data.check_completion("A", t, plans, p, dict(r, last_tick=r["last_tick"] + 1))

    def test_clock_sum_matches_full_manifest_without_rounding_drift(self):
        w = SimpleNamespace(warm=10, end=30)
        # Vary the travel times on a 0.2 s grid. Dropping the zero slots
        # changes the last bit of the original reduction on NumPy 2.1.
        ticks = np.arange(400)
        trips = pd.DataFrame({"planned": ticks / 5, "exit": (ticks + 20 + ticks % 10) / 5})
        plans = trips[["planned"]].rename(columns={"planned": "planned_s"})
        reduced = trips[trips.exit <= 47]
        self.assertEqual(metrics.time_balance(trips, w), metrics.time_balance(reduced, w, plans))
        with self.assertRaisesRegex(ValueError, "Missing pre-cutoff trips"):
            metrics.time_balance(reduced.drop(index=5), w, plans)

    def test_tripinfo_only_allows_known_unfinished_background(self):
        p = SimpleNamespace(HZ=5, DT=.2, LINE=1000., EXIT=1100., EPS=1e-7,
                            ARRIVAL_EPS=.1, E2_LENGTH=100.)
        t = pd.DataFrame({"exit_tick": [550], "exit": [110.], "desired_speed": [10.],
                          "last_x": [1098.5], "final_lane": [1]}, index=["target"])

        def verify(vid, state, depart="103.20", repeat=False):
            arrived = ET.Element("tripinfo", id="target", arrival="109.80",
                                 arrivalLane="E2_1", arrivalPos="100.00", vaporized="")
            on_road = ET.Element("tripinfo", id=vid, arrival="-1.00", depart=depart, vaporized=state)
            rows = [("end", arrived), ("end", on_road)]
            if repeat:
                rows.append(("end", ET.Element("tripinfo", **on_road.attrib)))
            with patch.object(data.ET, "iterparse", return_value=rows):
                data.verify_arrivals(Path("A"), t, p, {"post": 103.2})

        verify("post", "")
        verify("post", "end")
        with self.assertRaises(ValueError):
            verify("other", "end")
        with self.assertRaises(ValueError):
            verify("post", "collision")
        with self.assertRaises(ValueError):
            verify("post", "end", depart="100.00")
        with self.assertRaises(ValueError):
            verify("post", "end", repeat=True)


if __name__ == "__main__":
    unittest.main()
