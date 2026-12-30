"""Regression tests for C's signal and discharge ranking. No demand trace or SUMO needed."""
import unittest
from unittest.mock import Mock, patch

import numpy as np

import config as cfg
from analysis.data import pairing, ranking_changes
from sharing import ranking as rank
from sharing.physics import DST


def car(x, kind=cfg.CAV, lane=1, speed=0.):
    return [x, speed, kind, lane, lane, 0., 0., 0., 0.]


def item(i, gain=1., start=1):
    return -gain, start, str(i), i, ("", ""), f"app{i}"


class SignalOrdering(unittest.TestCase):
    def test_red_green_and_queue_reset(self):
        t, pos = rank.release(cfg.GREEN, cfg.CAV, 0., -1, 0)
        self.assertAlmostEqual(t, cfg.CYCLE + cfg.RANK_START_S[cfg.CAV])
        self.assertEqual(pos, 1)
        next_t, pos = rank.release(cfg.GREEN+2., cfg.HDV, t, cfg.CAV, pos)
        self.assertAlmostEqual(next_t, t + cfg.RANK_HEADWAYS_S[0][4])
        self.assertEqual(pos, 2)
        last, pos = rank.release(cfg.GREEN-.5, cfg.HDV, cfg.GREEN-.9, cfg.CAV, 14)
        self.assertAlmostEqual(last, cfg.CYCLE + cfg.RANK_START_S[cfg.HDV])
        self.assertEqual(pos, 1)
        self.assertEqual(rank.release(19., cfg.CAV, 7., cfg.HDV, 8), (19., 9))

    def test_speed_cap_and_acceleration(self):
        self.assertAlmostEqual(rank.free_time(cfg.LINE-30, cfg.V, cfg.CAV), 30./cfg.V)
        self.assertAlmostEqual(rank.free_time(cfg.LINE-4, 0., cfg.CAV), 2.)
        self.assertGreater(rank.free_time(0., 0., cfg.CAV), cfg.LINE/cfg.V)
        self.assertEqual(rank.free_time(cfg.LINE, 0., cfg.CAV), 0.)

    def test_observed_departures_do_not_reset_mid_green_or_double_count(self):
        clock = rank.SignalRanking()
        s = np.array([car(cfg.LINE+.3, speed=10.), car(cfg.LINE+20, speed=10.)])
        clock.observe(12, ("a", "earlier"), s)
        self.assertAlmostEqual(clock.observed[1, 0], 12/cfg.HZ-.03)
        self.assertEqual(clock.observed[1, 2], 1)
        clock.observe(13, ("a", "earlier"), s)
        self.assertEqual(clock.observed[1, 2], 1)
        clock.observe(cfg.PERIOD, ("a", "earlier"), s)
        self.assertFalse(clock.observed.any())

    def test_objective_includes_hdv_and_target_cav_excludes_bus_and_e2(self):
        base = np.array([car(850.), car(820., cfg.HDV), car(815., cfg.CAV, 0)])
        def score(x):
            return rank._scores(x, (cfg.CYCLE-10)*cfg.HZ, np.array([0]), np.zeros((2, 3)))[0]
        change = score(base)
        self.assertGreater(change[rank.SOURCE], 0.)
        self.assertLess(change[rank.TARGET], 0.)
        # A 45 m lead gives 3.24 s of unimpeded separation, more than
        # the calibrated second-CAV headway. That follower is unaffected.
        spaced = base.copy()
        spaced[2, 0] = 805.
        self.assertEqual(score(spaced)[rank.TARGET], 0.)
        self.assertAlmostEqual(change[rank.NET], sum(change[k] for k in (rank.OWN, rank.SOURCE, rank.TARGET)))
        self.assertAlmostEqual(change[rank.KEEP] - change[rank.ENTER], change[rank.OWN])
        more = np.vstack((base, car(cfg.LINE+1), car(810., cfg.HDV, 2)))
        np.testing.assert_allclose(change, score(more))
        behind_bus = score(np.array([car(850.), car(800., cfg.BUS, 0)]))
        self.assertEqual(behind_bus[rank.TARGET], 0.)
        self.assertAlmostEqual(behind_bus[rank.NET], behind_bus[rank.OWN])
        # A straddling car is assigned to its destination exactly once.
        more[-1, DST] = 1
        fixed = more.copy()
        fixed[-1] = car(810., cfg.HDV)
        np.testing.assert_allclose(score(more), score(fixed))

    def test_release_can_save_a_cycle_for_a_follower(self):
        # 24 tightly queued CAVs cannot all clear one green.
        s = np.array([car(cfg.LINE-1-8*i) for i in range(24)])
        h = rank._scores(s, (cfg.CYCLE-25)*cfg.HZ, np.array([15]), np.zeros((2, 3)))[0]
        self.assertGreaterEqual(h[rank.EARLY], 1)
        self.assertGreater(h[rank.SOURCE], cfg.CYCLE-cfg.GREEN)
        self.assertGreater(h[rank.NET], h[rank.OWN])

    def test_lexicographic_priority_and_original_fair_turn(self):
        items = [item(0, 9.), item(1, 2.), item(2, 4.), item(3, 4., 0)]
        values = {0: (0, 0, 200.), 1: (1, 0, 60.), 2: (1, 0, 90.), 3: (1, 0, 90.)}
        values = {i: (*a, 0., 0., 0., 0., 0., 0.) for i, a in values.items()}

        def order(regular, mode):
            return [v[3] for v in rank.prioritize(items, {"0": (5, ()), "3": (4, ()),
                                                          "2": (2, ()), "1": (3, ())}, regular, mode)]
        self.assertEqual(order(False, values), [3, 2, 1, 0])
        self.assertEqual(order(True, values), [2, 3, 1, 0])
        self.assertEqual(order(False, None), [0, 3, 2, 1])
        self.assertEqual(order(True, None), [2, 0, 3, 1])

    def test_bus_release_is_a_priority_hint_only(self):
        self.assertEqual(rank.bus_excess(10., 10.1), 0.)
        self.assertAlmostEqual(rank.bus_excess(cfg.GREEN-.25, cfg.GREEN-.12), .13)
        protected = np.array([car(770.), car(745., cfg.BUS, 0)])
        predicted = rank._scores(protected, (cfg.GREEN+5)*cfg.HZ, np.array([0]), np.zeros((2, 3)))[0]
        self.assertGreater(predicted[rank.EXCESS], 0.)
        self.assertEqual(predicted[rank.NET], predicted[rank.OWN])
        s = np.zeros((2, 9))
        s[0, rank.EXCESS] = 1.
        s[0, rank.EARLY] = 3.
        requests = [item(0, 5., 1), item(1, 2., 2)]
        with patch.object(rank, "RANK_BUS_WINDOW", True):
            self.assertEqual(rank.prioritize(requests, {}, False, s), requests[::-1])
            self.assertEqual(rank.prioritize(requests, {}, True, s), requests)
        with patch.object(rank, "RANK_BUS_WINDOW", False):
            self.assertEqual(rank.prioritize(requests, {}, False, s), requests)

    def test_ranking_cannot_filter_or_mutate_snapshot(self):
        s = np.array([car(350.), car(160.), car(550., cfg.BUS, 0), car(250., cfg.HDV)])
        before = s.copy()
        c, log = rank.SignalRanking(), Mock()
        items = [item(0, -1.), item(1, 0.)]
        ordered = c.order(12, s, items, {}, False, log)
        self.assertEqual(set(items), set(ordered))
        self.assertEqual(log.rank.call_count, 2)
        np.testing.assert_array_equal(s, before)

    def test_lag_only_reruns_still_supported(self):
        d = cfg.settings(cfg.Window())["design"]
        old = {**d, "TIME_RANKING": False, "DYNAMIC_LAG": False}
        first = {**old, "DYNAMIC_LAG": True}
        self.assertEqual(pairing(old, first), ("dynamic_lag", {"DYNAMIC_LAG": [False, True]}))
        self.assertEqual(pairing(first, {**first, "TIME_RANKING": True}),
                         ("admission_order", {"TIME_RANKING": [False, True]}))
        with self.assertRaises(ValueError):
            pairing(old, {**first, "TIME_RANKING": True})

    def test_config_and_pairing(self):
        d = cfg.settings(cfg.Window())["design"]
        previous = {k: v for k, v in d.items() if not k.startswith("RANK_") and k != "TIME_RANKING"}
        self.assertEqual(set(ranking_changes(previous, d)), {"TIME_RANKING", "RANK_START_S", "RANK_HEADWAYS_S", "RANK_BUS_WINDOW"})
        for k in ("SOCIAL_FLOW", "LAG_MARGIN_S", "DYNAMIC_LAG", "CANDIDATES"):
            with self.assertRaises(ValueError):
                ranking_changes(previous, {**d, k: 888})
        for k, val in (("RANK_HEADWAYS_S", ((3.,),)), ("RANK_START_S", (1., 0., 1.)), ("TIME_RANKING", 1), ("RANK_BUS_WINDOW", 0)):
            with self.assertRaises(ValueError), patch.object(cfg, "RUN_MODE", "simulate"), patch.object(cfg, k, val):
                cfg.validate()


if __name__ == "__main__":
    unittest.main()
