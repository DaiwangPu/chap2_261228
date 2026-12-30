"""Fixed-reference dynamic lag, independent of SUMO."""
import math
import unittest
from types import SimpleNamespace
from unittest.mock import Mock, patch

import numpy as np
import pandas as pd

import config as cfg
from analysis.data import lag_changes
from analysis.lag import check_approvals, observed, virtual_checks
from sharing import mobil as m
from sharing.local import Forecast
from sharing.physics import X, rollout
from sharing.policy import consider
from sharing.priority import Reference, Stops, assess, deadline, make_reference


def reference(speed=10., cross=10., stops=(), uncertain=False):
    n = cfg.HZ * (cfg.CYCLE + 1)
    return Reference(0, np.full(n, 300.), np.full(n, speed), cross, uncertain, stops, Stops())


def check(ref, lag, delay, **kwargs):
    params = dict(insert=0, uncertain=False, bad_at=-1, clipped=False)
    params.update(kwargs)
    return assess(0, ref, ref.x-lag, ref.v, ref.cross+delay, **params)


class DynamicLag(unittest.TestCase):
    def setUp(self):
        p = patch.multiple("sharing.priority", DYNAMIC_LAG=True, LAG_MARGIN_S=.05,
                           DELAY_MAX=.2, LAG_MAX=1., RESERVE=1.)
        p.start()
        self.addCleanup(p.stop)
        p = patch.multiple("sharing.policy", LAG_MARGIN_S=.05, LAG_MAX=1.)
        p.start()
        self.addCleanup(p.stop)

    def test_fixed_reference_and_cutoff(self):
        ref = reference()
        self.assertAlmostEqual(ref.lag_limit, 1.5)
        ref.observe(1, 298.7, 5.)
        self.assertAlmostEqual(ref.lag_limit, 1.5)
        v = np.full(100, 11.)
        v[8], v[52] = 9., 0.  # t=10.4 is outside [0, 10.2].
        r = Reference(0, np.zeros(len(v)), v, 10., False, (), Stops())
        self.assertAlmostEqual(r.v_min, 9.)
        self.assertAlmostEqual(r.lag_limit, 1.35)
        self.assertAlmostEqual(deadline(r), 10.2)
        with patch("sharing.priority.DYNAMIC_LAG", False):
            self.assertEqual(reference().lag_limit, 1.)

    def test_no_supplement_for_stopping_slow_or_green_edge(self):
        for ref in (reference(stops=(5,)), reference(speed=6.), reference(uncertain=True),
                    reference(cross=cfg.GREEN-.5), reference(cross=cfg.GREEN-1.1)):
            self.assertEqual(ref.lag_limit, 1.)
        self.assertFalse(check(reference(cross=cfg.GREEN-.2), .1, .001).ok)

    def test_virtual_reference_matches_real_through_deadline(self):
        # Same initial state and previous frozen service. Include the b0023
        # departure from seed 6200 as well as a stop and a zero-budget green.
        for start, kind in [(5957, "moving"), (11457, "stop"), (17280, "edge")]:
            with self.subTest(kind=kind):
                previous = make_reference(start - 50 * cfg.HZ, cfg.BUS_X, cfg.BUS_V)
                args = (start, cfg.BUS_X, cfg.BUS_V, [previous])
                real = make_reference(*args)
                ghost = make_reference(*args, hypothetical=True)
                last = math.ceil(deadline(ghost) * cfg.HZ - cfg.EPS) - start
                self.assertGreater(len(ghost.v), last)
                self.assertLess(len(ghost.v), cfg.MAX_FORECAST)
                np.testing.assert_array_equal(ghost.v[:last+1], real.v[:last+1])
                self.assertEqual((ghost.cross, ghost.v_min, ghost.lag_limit, ghost.events),
                                 (real.cross, real.v_min, real.lag_limit, real.events))
                if kind == "moving":
                    self.assertGreater(ghost.lag_limit, 1.)
                    risk = assess(start, ghost, ghost.x - 1.196, ghost.v, ghost.cross + .108,
                                  0, False, -1, False)
                    self.assertTrue(risk.ok)
                else:
                    self.assertEqual(ghost.lag_limit, 1.)
                    if kind == "stop":
                        self.assertTrue(ghost.events)
                    else:
                        self.assertAlmostEqual(deadline(ghost), ghost.cross)

    def test_post_cross_tail_is_bounded_and_opt_in(self):
        s = np.array([[cfg.BUS_X, cfg.BUS_V, cfg.BUS, 0., 0., 0., 0., -1.]])
        plain = rollout(s, 5957, cfg.MAX_FORECAST, -1, -1, True)
        k = len(plain[0]) - 1
        self.assertEqual(k, math.ceil(plain[4][0] * cfg.HZ))
        for horizon, steps in [(k, 2), (k+1, 3), (cfg.MAX_FORECAST, 2)]:
            padded = rollout(s, 5957, horizon, -1, -1, True, steps)
            self.assertEqual(len(padded[0]), min(k+steps, horizon) + 1)
            np.testing.assert_array_equal(padded[4], plain[4])
            for field in (0, 1, 2):
                np.testing.assert_array_equal(padded[field][:k+1], plain[field])
        with patch("sharing.priority.MAX_FORECAST", k):
            clipped = make_reference(5957, cfg.BUS_X, cfg.BUS_V, hypothetical=True)
            self.assertEqual((clipped.v_min, clipped.lag_limit), (0., 1.))

    def test_reference_parity_over_all_five_departure_offsets(self):
        # Observed initial entry ticks, seeds 6200 through 6204. A 50 s
        # headway and 90 s cycle repeat after nine services.
        headway = 50 * cfg.HZ
        for first in (207, 30, 249, 76, 128):
            previous = make_reference(first, cfg.BUS_X, cfg.BUS_V)
            for start in range(first + headway, first + 10 * headway, headway):
                with self.subTest(first=first, start=start):
                    args = (start, cfg.BUS_X, cfg.BUS_V, [previous])
                    ghost = make_reference(*args, hypothetical=True)
                    previous = make_reference(*args)
                    self.assertEqual(ghost.insert, 0)
                    self.assertEqual(ghost.events, previous.events)
                    self.assertEqual(ghost.uncertain, previous.uncertain)
                    self.assertEqual(ghost.cross, previous.cross)
                    self.assertEqual(ghost.v_min, previous.v_min)
                    self.assertEqual(ghost.lag_limit, previous.lag_limit)
                    self.assertGreater(len(ghost.v), math.ceil(deadline(ghost)*cfg.HZ-cfg.EPS)-start)

    def test_standard_and_supplemental_margins(self):
        ref = reference()
        self.assertTrue(check(ref, 1., .2).ok)
        self.assertTrue(check(ref, 1.5, .15).ok)
        self.assertEqual(check(ref, 1.501, .1).reason, "lag")
        self.assertEqual(check(ref, 1.1, .151).reason, "lag_margin")
        self.assertEqual(check(ref, .9, .201).reason, "delay")
        self.assertTrue(np.isfinite(check(ref, 1.1, .151).interference))
        self.assertEqual(check(ref, 1.2, .1, insert=1).reason, "entry_blocked")
        self.assertEqual(check(ref, 1.2, .1, bad_at=1).reason, "min_gap")
        self.assertEqual(check(ref, 1.2, .1, uncertain=True).reason, "uncertain_green")
        self.assertEqual(assess(0, ref, ref.x-1.2, ref.v*0., 10.1, 0, False, -1, False).reason,
                         "extra_stop")

    def trial(self, primary, slow, gain=1., second=None):
        ref = reference()
        state = np.zeros((3, 9))
        state[2, X] = 500.
        refs = {0: ref}
        if second is not None:
            refs[1] = reference(stops=(2,))
        def predict(test):
            return Forecast({b: check(r, *(test if b == 0 else second)) for b, r in refs.items()})
        keep = Forecast({b: check(r, .1, 0.) for b, r in refs.items()})
        frame = SimpleNamespace(tick=0, ids=("b0", "b1", "c"), s=state, real=refs,
                                hold=lambda: keep, project=Mock(side_effect=[predict(primary), predict(slow)]))
        row = np.zeros(m.NCOL)
        row[m.AI], row[m.OLD], row[m.NEW] = gain, -1, -1
        return consider(frame, 2, row, {})

    def test_both_scenarios_and_all_buses(self):
        name, detail = self.trial((1.2, .1), (.9, .14), second=(.4, .08))
        self.assertEqual((name, detail["supplemented"]), ("regular", 1))
        self.assertEqual([v["extended"] for v in detail["_checks"]], [1, 0])
        self.assertEqual(self.trial((1.2, .1), (.9, .16))[0], "slow_lag_margin")
        self.assertEqual(self.trial((.9, .16), (1.2, .1))[0], "slow_lag_margin")
        self.assertEqual(self.trial((1.2, .1), (1.6, .1))[0], "slow_lag")
        self.assertEqual(self.trial((1.2, .1), (1.2, .1), second=(1.1, .01))[0], "I_lag")
        self.assertEqual(self.trial((1.2, .1), (1.2, .1), gain=0.)[0], "I_lag_gain")
        self.assertEqual(self.trial((.9, .16), (.7, .19), gain=-1.)[1]["supplemented"], 0)

    def test_audit_counts_one_command_and_checks_both_predictions(self):
        p = SimpleNamespace(HZ=5, EPS=1e-7, warm=0, end=30, LAG_MAX=1., DELAY_MAX=.2,
                            CYCLE=90, GREEN=36, RESERVE=1., LAG_MARGIN_S=.05)
        _, evidence = self.trial((1.2, .1), (.9, .14), second=(.4, .08))
        a = pd.DataFrame(evidence["_checks"]).assign(tick=8, id="c", application="a", gain_m=1.)
        a.loc[1, "entry_tick"] = 1
        c = pd.DataFrame([dict(t_c=8, id="c", application="a", dst=0, supplemented=1, status="confirmed")])
        checked = check_approvals(a, c, p)
        self.assertEqual((checked["extra_issued"], checked["extra_confirmed"]), (1, 1))
        self.assertAlmostEqual(checked["extra_min_margin_s"], .06)
        self.assertEqual(check_approvals(a.iloc[:0], c.iloc[:0], p)["extra_issued"], 0)
        for key, value in (("slow_cross", 10.16), ("lag_limit", 2.), ("gain_m", 0.),
                           ("ref_stops", 1), ("extended", 0), ("normal_lag", 1.51)):
            with self.subTest(key=key), self.assertRaises(ValueError):
                bad = a.copy()
                bad.loc[0, key] = value
                check_approvals(bad, c, p)
        with self.assertRaises(ValueError):
            check_approvals(a, c.assign(supplemented=0), p)

    def test_audit_detects_early_truncation_only_for_comparable_services(self):
        p = SimpleNamespace(HZ=5, EPS=1e-7, LAG_MAX=1., warm=900, end=4500)
        ref = pd.DataFrame({"id": ["first", "stops", "no_trace"], "ref_cross": [1100., 1200., 1300.],
                            "lag_limit_m": [1.5, 1., 1.6]})
        frames = pd.DataFrame({"id": ["first", "first", "stops"], "tick": [5000, 5001, 5500]})
        row = dict(tick=4500, entry_tick=5000, bus="virtual", ref_cross=1100., lag_limit=1., ref_v_min=0.)
        reviews = pd.DataFrame([row, dict(row, lag_limit=1.5, ref_v_min=10.), dict(row, tick=4499),
                                dict(row, tick=22500), dict(row, bus="first"),
                                dict(row, entry_tick=5500, ref_cross=1200.),
                                dict(row, ref_cross=1101.), dict(row, entry_tick=6000)])
        result = virtual_checks(ref, frames, reviews, p)
        self.assertEqual(result.virtual_checks.tolist(), [2, 0, 0])
        self.assertEqual(result.virtual_zero_vmin.tolist(), [1, 0, 0])
        self.assertEqual(result.virtual_limit_mismatch.tolist(), [1, 0, 0])
        self.assertEqual(virtual_checks(ref, frames, reviews.iloc[:0], p).virtual_checks.sum(), 0)

    def test_actual_lag_and_deadline_are_separate_from_extra_delay(self):
        p = SimpleNamespace(HZ=5, EPS=1e-7, LAG_MAX=1., DELAY_MAX=.2,
                            CYCLE=90, GREEN=36, RESERVE=1., LAG_MARGIN_S=.05)
        b = pd.DataFrame([dict(id="b", planned=0., ref_cross=10., ref_stops=0, uncertain=0, ref_lag=1.55,
                               a_cross=10., cross=10.09, added_s=.09)])
        frames = pd.DataFrame(dict(id="b", tick=np.arange(52), rv=10.))
        r = observed(b, frames, p).iloc[0]
        self.assertAlmostEqual(r.lag_limit_m, 1.5)
        self.assertAlmostEqual(r.lag_excess_m, .05)
        self.assertAlmostEqual(r.deadline_excess_s, 0.)
        self.assertAlmostEqual(r.added_s, .09)
        self.assertTrue(observed(b, frames.iloc[:-1], p).lag_excess_m.isna().all())
        stopped = observed(b.assign(ref_stops=1), frames, p)
        self.assertAlmostEqual(stopped.lag_excess_m.iloc[0], .55)
        self.assertTrue(observed(b.iloc[:0], frames, p).empty)

    def test_rerun_accepts_only_lag_settings(self):
        old = dict(CANDIDATES=None, SOCIAL_FLOW=1900)
        new = dict(old, DYNAMIC_LAG=True, LAG_MARGIN_S=.05)
        self.assertEqual(set(lag_changes(old, new)), {"DYNAMIC_LAG", "LAG_MARGIN_S"})
        for key in old:
            with self.assertRaises(ValueError):
                lag_changes(old, {**new, key: 2})
        for bad in (True, -1., float("nan"), float("inf")):
            with self.assertRaises(ValueError), patch.object(cfg, "RUN_MODE", "simulate"), \
                    patch.object(cfg, "LAG_MARGIN_S", bad):
                cfg.validate()


if __name__ == "__main__":
    unittest.main()
