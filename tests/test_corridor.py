"""离线评价的可计算样例，不调用 SUMO。"""
import unittest
from types import SimpleNamespace

import numpy as np
import pandas as pd

from analysis import corridor, data, metrics
from sharing.archive import DTYPE


class TestCorridor(unittest.TestCase):
    def setUp(self):
        self.p = SimpleNamespace(DT=.2, HZ=5, CUTOFF=900., LINE=1000., EXIT=1100.,
                                 NAMES=("bus", "cav", "hdv"), LENGTH=(12., 5., 5.),
                                 MAX_SPEED=(40/3.6, 50/3.6, 50/3.6), EPS=1e-7,
                                 GROUPS=("A", "B", "C"), warm=900, end=4500,
                                 CYCLE=90, ARRIVAL_EPS=.001, terminal_event=True)

    def test_frame_boundary_and_first_crossing(self):
        q = np.zeros(6, dtype=DTYPE)
        q["id"] = b"c0001"
        q["tick"] = [1, 400, 401, 450, 451, 452]
        q["x"] = [5.1, 899, 901, 999, 1000, 1000]
        t = pd.DataFrame({"type": ["cav"], "depart": [0.], "cross": [90.2]}, index=["c0001"])
        points = corridor.Passages(self.p)
        for chunk in (q[:2], q[2:4], q[4:]):
            points.observe(chunk)
        self.assertAlmostEqual(points.locate(t).iloc[0], 80.1)
        with self.assertRaisesRegex(ValueError, "停止线时刻"):
            points.locate(t.assign(cross=90.4))
        q["tick"][2] += 1
        missing = corridor.Passages(self.p)
        missing.observe(q)
        with self.assertRaisesRegex(ValueError, "断面缺帧"):
            missing.locate(t)

    def trip(self, entry=0., e0=0., e1=0., tail=13.):
        depart = 900 + entry
        j1 = depart + 80.111 + e0
        cross = j1 + 9 + e1
        t = pd.DataFrame([dict(type="bus", planned=900., depart=depart, cross=cross,
                               exit=cross+tail, desired_speed=40/3.6)], index=["b0001"])
        h = metrics.select(t, self.p)
        corridor.measure(h, pd.Series([j1], index=h.index), self.p)
        return h

    def test_window_wait_and_discharge_segment(self):
        h = self.trip(2., e1=5.)
        row = h.iloc[0]
        self.assertAlmostEqual(row.j2_free_s, 89.111)
        self.assertAlmostEqual(row.e0_free_s, 80.111)
        self.assertAlmostEqual(row.e1_free_s, 9.)
        self.assertAlmostEqual(row.j2_road_delay_s, 5.)
        self.assertAlmostEqual(row.j2_delay_s, 7.)
        self.assertAlmostEqual(row.j2_time_s, 96.111)
        self.assertAlmostEqual(row.e0_with_wait_time_s, 82.111)
        self.assertAlmostEqual(row.j2_time_s, self.trip(2., e1=5., tail=40.).j2_time_s.iloc[0])
        plans = pd.concat([h.assign(planned=x) for x in (899.8, 900., 4499.8, 4500.)])
        plans["depart"] = plans.planned
        plans["cross"] = plans.planned + 100
        plans["exit"] = plans.planned + 120
        chosen = metrics.select(plans, self.p)
        self.assertEqual(chosen.planned.tolist(), [900., 4499.8])
        self.assertGreater(chosen.cross.iloc[-1], self.p.end)

    def test_signed_changes_and_zero_baseline(self):
        a = self.trip(e1=2.)
        b = self.trip(e0=2., e1=1.)
        corridor.pair_sections(b, a, self.p)
        r = b.iloc[0]
        self.assertAlmostEqual(r.e0_diff_s, 2.)
        self.assertAlmostEqual(r.e1_diff_s, -1.)
        self.assertAlmostEqual(r.j2_added_s, 1.)
        self.assertAlmostEqual(r.e1_added_s, 0.)
        self.assertAlmostEqual(r.j2_delay_growth_pct, 50.)
        self.assertAlmostEqual(r.j2_time_growth_pct, 100/91.111)
        self.assertTrue(np.isnan(r.e0_delay_growth_pct))

    def test_distribution_includes_zeros_and_exact_thresholds(self):
        d = np.array([-2., .2, 1., 5., 10., 12.])
        cases = pd.DataFrame({"seed": 1, "group": "B"}, index=range(len(d)))
        for part in ("j2", "e0", "e1"):
            cases[part+"_diff_s"] = d
            cases[part+"_added_s"] = d.clip(0)
        stats, bins = corridor.distribution(cases, self.p, (1., 5., 10.))
        s = stats.query("group == 'B' and seed == 'pooled' and section == 'j2'").iloc[0]
        f = bins.query("group == 'B' and seed == 'pooled' and section == 'j2'")
        self.assertEqual(f["count"].tolist(), [1]*6)
        self.assertEqual(f.above_upper.tolist()[:-1], [5, 4, 3, 2, 1])
        self.assertAlmostEqual(f.pct.sum(), 100.)
        self.assertAlmostEqual(f.iloc[3].above_total_s, 22.)
        self.assertAlmostEqual(f.iloc[3].above_delay_share_pct, 100*22/28.2)
        self.assertAlmostEqual(s.mean_s, 28.2/6)
        self.assertAlmostEqual(s.signed_mean_s, 26.2/6)
        self.assertAlmostEqual(s.p50_s, 3.)

    def test_group_growth_uses_paired_means(self):
        runs = []
        for seed, base in ((1, 0.), (2, 4.)):
            a = self.trip(e1=base)
            for g, extra in zip("ABC", (0., 1., 0.)):
                h = self.trip(e1=base+extra)
                corridor.pair_sections(h, a, self.p)
                r = dict(group=g, seed=seed, bus_added_s=extra)
                for kind, sub in corridor.split_types(h):
                    r[kind+"_n"] = len(sub)
                corridor.add_metrics(r, h, self.p)
                runs.append(r)
        seg = corridor.segment_table(pd.DataFrame(runs), self.p)
        rows = seg.query("group == 'B' and type == 'bus' and section == 'j2'").set_index("seed")
        self.assertTrue(np.isnan(rows.loc[1, "delay_growth_pct"]))
        self.assertAlmostEqual(rows.loc[2, "delay_growth_pct"], 25.)
        self.assertAlmostEqual(rows.loc["mean", "delay_growth_pct"], 50.)
        self.assertAlmostEqual(rows.loc["mean", "time_growth_pct"], 100/91.111)

    def test_reference_path_cannot_escape_results(self):
        for name in ("../other", r"C:\other", "..", "folder/batch"):
            with self.assertRaisesRegex(ValueError, "引用批次名"):
                data.reference_raw(None, name)
