"""Queue recovery is an exception to upstream lag, never to the signal budget."""
from collections import Counter
from dataclasses import replace
from types import SimpleNamespace
from unittest import TestCase
from unittest.mock import Mock, patch

import numpy as np
import pandas as pd

import config as cfg
from analysis.data import pairing
from analysis.lag import check_approvals, observed_recovery
from sharing import mobil as m
from sharing.local import Forecast, LocalFrame, _ahead, _crossing
from sharing.physics import YELLOW_RISK, rollout
from sharing.policy import consider, previous_green
from sharing.priority import Reference, Stops, assess, make_reference


class StopRecovery(TestCase):
    def setUp(self):
        p = patch.multiple("sharing.priority", STOP_RECOVERY=True, DYNAMIC_LAG=True)
        p.start()
        self.addCleanup(p.stop)
        self.tick = 10
        self.green = cfg.CYCLE*cfg.HZ
        self.r = self.reference()
        self.a = self.r.recovery_tick
        self.row = np.zeros(m.NCOL)
        self.row[m.AI], self.row[m.NEW], self.row[m.OLD], self.row[m.LN], self.row[m.LO] = 1., 0, -1, -1, -1

    def reference(self):
        v = np.full(self.green+30, 10.)
        v[self.green-40:self.green+1] = 0.
        x = np.full(len(v), cfg.LINE-cfg.STOP_OFFSET)
        x[:self.green-40] = np.linspace(100, 998, self.green-40)
        return Reference(0, x, v, cfg.CYCLE+1.15, False, (self.green-36,), Stops())

    def risk(self, peak=3., at_gate=0., after=0., blocker=0, speed=0., delay=.08, stop=False,
             uncertain=False, truncate=False, ref=None):
        r = self.r if ref is None else ref
        x, v = r.x.copy(), r.v.copy()
        x[30] -= peak
        v[self.a] = speed
        x[self.a] -= at_gate
        x[self.green+1] -= after
        if stop:
            v[70:77] = 0.
        if truncate:
            x, v = x[:self.green], v[:self.green]
        return assess(self.tick, r, x[self.tick:], v[self.tick:], r.cross+delay, 0, uncertain, -1,
                      False, cav_ahead=blocker)

    def test_frozen_deadline_and_lag_from_recovery_until_crossing(self):
        self.assertEqual(self.a, self.green-cfg.STOP_TICKS)
        ok = self.risk(2.5, at_gate=.5, after=1.)
        self.assertTrue(ok.ok and ok.recovery.ok)
        self.assertEqual(ok.lag, 2.5)
        self.assertEqual(self.risk(after=1.01).reason, "not_restored")
        self.assertEqual(self.risk(at_gate=1.01).reason, "not_restored")
        self.assertEqual(self.risk(at_gate=-1.01).reason, "not_restored")
        self.assertEqual(self.risk(at_gate=-1.).reason, "not_restored")
        self.assertEqual(self.risk(blocker=1).reason, "not_restored")
        self.assertEqual(self.risk(blocker=-1).reason, "not_restored")
        self.assertEqual(self.risk(speed=cfg.LOW).reason, "not_restored")
        self.assertFalse(self.risk(truncate=True).ok)
        self.assertEqual(self.risk(uncertain=True).reason, "uncertain_green")
        self.assertEqual(self.risk(stop=True).reason, "extra_stop")
        self.assertEqual(self.risk(delay=.16).reason, "lag_margin")
        self.assertEqual(self.risk(delay=.21).reason, "delay")
        self.assertTrue(self.risk(peak=.8, delay=.19, speed=cfg.LOW, blocker=1).ok)
        self.assertEqual(self.risk(peak=.8, delay=.19, speed=cfg.RESTART).reason, "extra_stop")

    def test_switch_short_stop_and_disjoint(self):
        with patch("sharing.priority.STOP_RECOVERY", False):
            self.assertEqual(self.risk(ref=self.reference()).reason, "lag")
        with patch("sharing.priority.DYNAMIC_LAG", False):
            self.assertEqual(self.risk(ref=self.reference()).reason, "lag")
        v = self.r.v.copy()
        v[self.a] = .2
        for ref in [replace(self.r, v=v), replace(self.r, uncertain=True), replace(self.r, events=()),
                    replace(self.r, events=(20,))]:
            self.assertEqual(ref.recovery_tick, -1)
            self.assertFalse(self.risk(ref=ref).ok)
        t = self.a+1
        self.assertFalse(assess(t, self.r, self.r.x[t:]-1.1, self.r.v[t:], self.r.cross, 0, False,
                                -1, False, cav_ahead=0).ok)

    def decide(self, n, s, cn=32., cs=33., ambiguous=False, hold=None, second=None):
        state = np.zeros((3, 9))
        state[2, 0] = 450.
        refs = {0: self.r}
        base = self.risk(peak=.2)
        def predict(risk, cross, yellow, extra):
            risks = {0: risk}
            if second is not None:
                refs[1] = self.r
                risks[1] = extra
            return Forecast(risks, applicant_cross=cross, applicant_uncertain=yellow)
        k = predict(hold or base, 0., False, base)
        frame = SimpleNamespace(tick=self.tick, ids=("b", "b2", "c"), s=state, real=refs, hold=lambda:k,
                                project=Mock(side_effect=[predict(n, cn, False, base), predict(s, cs, ambiguous, second)]))
        return consider(frame, 2, self.row, {})

    def test_proves_both_branches_and_every_affected_bus(self):
        big, small = self.risk(), self.risk(peak=.5)
        self.assertEqual(self.decide(big, small)[0], "regular")
        self.assertEqual(self.decide(small, big)[0], "regular")
        self.assertEqual(self.decide(big, small, cs=cfg.GREEN)[0], "slow_no_prior_green")
        self.assertEqual(self.decide(small, big, cn=cfg.GREEN+.5)[0], "slow_no_prior_green")
        self.assertEqual(self.decide(small, big, ambiguous=True)[0], "slow_no_prior_green")
        self.assertEqual(self.decide(big, self.risk(peak=.5, blocker=1))[0], "slow_not_restored")
        self.assertEqual(self.decide(big, small, second=self.risk(delay=.21))[0], "slow_delay")
        self.assertEqual(self.decide(big, small, hold=self.risk(speed=1.))[0], "K_not_restored")
        self.assertEqual(self.decide(big, self.risk(peak=.5, delay=.16))[0], "slow_lag_margin")
        self.row[m.AI] = 0.
        self.assertEqual(self.decide(big, small)[0], "I_lag_gain")
        self.assertEqual(self.decide(small, small, cs=cfg.GREEN+.5)[0], "regular")
        for t in (-1., 36., 37., 88., 90., 91., np.inf):
            self.assertFalse(previous_green(Forecast({}, applicant_cross=t, applicant_uncertain=False), self.r))

    def test_green_margin_only_applies_to_recovery(self):
        big, small = self.risk(), self.risk(peak=.5)
        end = cfg.GREEN - cfg.DT
        with patch("sharing.policy.RECOVERY_GREEN_STEPS", 1):
            self.assertEqual(self.decide(big, small, cn=end, cs=end)[0], "regular")
            self.assertEqual(self.decide(big, small, cn=end+.001)[0], "I_no_prior_green")
            self.assertEqual(self.decide(small, big, cs=end+.001)[0], "slow_no_prior_green")
            self.assertEqual(self.decide(small, small, cs=cfg.GREEN-.002)[0], "regular")
        with patch("sharing.policy.RECOVERY_GREEN_STEPS", 0):
            self.assertEqual(self.decide(big, small, cs=cfg.GREEN-.002)[0], "regular")
            self.assertEqual(self.decide(big, small, cs=cfg.GREEN)[0], "slow_no_prior_green")

    def test_offline_checks_and_tampering(self):
        _, info = self.decide(self.risk(), self.risk(peak=.7))
        args = dict(cfg.settings(cfg.Window())["design"], warm=0, end=180)
        p = SimpleNamespace(**args)
        a = pd.DataFrame(info["_checks"]).assign(tick=self.tick, id="c", application="a", gain_m=1.)
        cmd = pd.DataFrame([dict(t_c=self.tick, id="c", application="a", dst=0, supplemented=1, status="confirmed")])
        self.assertEqual(check_approvals(a, cmd, p)["recovery_confirmed"], 1)
        for k, v in dict(normal_stop_error=1.01, slow_cav_cross=36., slow_stop_speed=.1, slow_late_lag=1.1,
                         recovery=0, recovery_tick=self.a-1, normal_cav_ahead=1, slow_cross=self.r.cross+.17,
                         gain_m=-.5).items():
            with self.subTest(k=k), self.assertRaises(ValueError):
                check_approvals(a.assign(**{k:v}), cmd, p)
        late = a.assign(slow_cav_cross=cfg.GREEN-.002)
        p.RECOVERY_GREEN_STEPS = 1
        with self.assertRaises(ValueError):
            check_approvals(late, cmd, p)
        del p.RECOVERY_GREEN_STEPS
        self.assertEqual(check_approvals(late, cmd, p)["recovery_confirmed"], 1)
        p.STOP_RECOVERY = False
        with self.assertRaises(ValueError):
            check_approvals(a, cmd, p)

    def test_pairing_still_fails_on_non_policy_changes(self):
        d = cfg.settings(cfg.Window())["design"]
        old = {k: v for k,v in d.items() if k != "STOP_RECOVERY"}
        self.assertEqual(pairing(old, d)[0], "stop_recovery")
        self.assertEqual(pairing({k:v for k,v in d.items() if k != "RECOVERY_GREEN_STEPS"}, d)[0], "stop_recovery")
        for steps in (-1, 0.5, True, cfg.GREEN*cfg.HZ):
            with self.subTest(steps=steps), self.assertRaises(ValueError), patch.object(cfg,"RECOVERY_GREEN_STEPS",steps):
                cfg.validate()
        for k in ("CAV_SHARE", "SOCIAL_FLOW", "LAG_MARGIN_S", "BUS_HEADWAY", "CANDIDATES", "DELAY_MAX"):
            with self.subTest(k=k), self.assertRaises(ValueError):
                pairing(old, {**d, k: 999})
        with self.assertRaises(ValueError), patch.object(cfg,"STOP_RECOVERY",1):
            cfg.validate()

    def test_split_forecast_proves_both_cav_and_bus_passages(self):
        # The CAV has not reached J2 at the end of the coupled part. The
        # compact projection must retain both identities and absolute clocks.
        tick, start = 7077, 6957
        ref = make_reference(start, cfg.BUS_X, cfg.BUS_V)
        self.assertEqual(ref.recovery_tick, 1530*cfg.HZ-cfg.STOP_TICKS)
        s = np.array([[ref.x[tick-start], ref.v[tick-start], cfg.BUS, 0, 0, 0, 0, 0, 0],
                      [295., 13.8, cfg.CAV, 1, 1, 0, 0, 0, 0]])
        q = rollout(s, tick, cfg.N)
        self.assertFalse(np.isfinite(q[4]).any())
        def test(r):
            f = LocalFrame(tick, ("b", "c"), s, q, {"b":r}, Counter(), [0])
            return consider(f, 1, self.row, {})
        answer, record = test(ref)
        self.assertEqual(answer, "regular")
        info = record["_checks"][0]
        self.assertEqual(info["recovery"], 1)
        for scenario in ("normal", "slow"):
            self.assertGreater(info[scenario+"_lag"], 1.)
            self.assertLess(info[scenario+"_stop_error"], .01)
            self.assertLess(info[scenario+"_cav_cross"], 1476.)
            self.assertGreaterEqual(info[scenario+"_cav_cross"], 1440.)
        with patch("sharing.priority.STOP_RECOVERY", False):
            self.assertEqual(test(make_reference(start, cfg.BUS_X, cfg.BUS_V))[0], "I_lag")

    def test_ghost_and_actual_share_the_same_fixed_recovery_time(self):
        for start in (6957, 11457):
            prev = make_reference(start-250, cfg.BUS_X, cfg.BUS_V)
            actual = make_reference(start, cfg.BUS_X, cfg.BUS_V, (prev,))
            ghost = make_reference(start, cfg.BUS_X, cfg.BUS_V, (prev,), True)
            self.assertEqual(ghost.recovery_tick, actual.recovery_tick)
            self.assertGreater(ghost.recovery_tick, start)
            self.assertEqual(ghost.recovery_tick + cfg.STOP_TICKS, ghost.cycle*cfg.PERIOD)

    def test_coupled_and_compact_crossing_and_queue(self):
        s = np.array([[900.,0.,cfg.BUS,0.],[985.,0.,cfg.CAV,1.],[999.,0.,cfg.CAV,0.]])
        def forecast(x, masks, cross):
            return (np.array([x, x]), None, np.array([masks, masks]), np.full((len(x), 8), -1),
                    np.asarray(cross))
        a = forecast(s[:,0], [1,3,1], [np.inf, .1, np.inf])
        b = forecast([901.,999.], [1,1], [np.inf,.2])
        keep = np.array([0,2])
        self.assertEqual(_ahead(1,900.,s,1,a,keep,b), 2)
        self.assertEqual(_ahead(2,900.,s,1,a,keep,b), 1)
        self.assertEqual(_ahead(3,900.,s,1,a,keep,b), -1)
        self.assertEqual(_crossing(1, 5, 1, a, keep, b), (1.1, False))
        self.assertEqual(_crossing(2, 5, 1, a, keep, b), (1.4, False))
        b[3][1, YELLOW_RISK] = 0
        self.assertTrue(_crossing(2, 5, 1, a, keep, b)[1])
        self.assertTrue(_crossing(2, 5, 1, a, keep, None)[1])

    def test_measurement_keeps_the_peak_and_marks_incomplete_rank_as_unknown(self):
        p = SimpleNamespace(**cfg.settings(cfg.Window())["design"])
        ticks = np.arange(1, self.green+20)
        f = pd.DataFrame(dict(id="b", tick=ticks, x=self.r.x[ticks], rx=self.r.x[ticks],
                              v=self.r.v[ticks], rv=self.r.v[ticks]))
        f.loc[f.tick.eq(42), "x"] -= 3.
        t = pd.DataFrame([dict(id="b", ref_cross=self.r.cross, entry_tick=1, ref_stops=1, uncertain=0,
                               lag_excess_m=2., cross=self.r.cross+.08, deadline_s=self.r.cross+.2)])
        a = pd.DataFrame([dict(recovery=1, entry_tick=1)])
        b = pd.DataFrame([dict(id="b", green=cfg.CYCLE, locked_n=0)])
        def measure(events, rank):
            return observed_recovery(t, b.assign(locked_n=rank), events, a, p).iloc[0]
        out = measure(f, 0)
        self.assertEqual((out.lag_excess_m, out.post_limit_excess_m, out.restored), (2., 0., 1.))
        self.assertTrue(np.isnan(measure(f, np.nan).restored))
        self.assertTrue(np.isnan(measure(f[f.tick.ne(self.a)], 0).restored))
        self.assertEqual(measure(f, 1).restored, 0)
        f.loc[f.tick.eq(self.green+1), "x"] -= 2.25
        self.assertAlmostEqual(measure(f, 0).post_limit_excess_m, 1.25)
        self.assertEqual(measure(f, 0).restored, 0)
