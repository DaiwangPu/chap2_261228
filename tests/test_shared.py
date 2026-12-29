"""Focused regression checks. No SUMO or stored trips required."""
from collections import Counter
import math
import unittest
from unittest.mock import Mock, patch

import numpy as np

import config as cfg
from sharing import mobil as m
from sharing.local import LocalFrame
from sharing.physics import INSERT, WAIT, rollout
from sharing.policy import DispatchClock, SharedPolicy, consider, local_gain
from sharing.priority import Reference, Stops, assess, deadline, make_reference


def car(x, v, kind=cfg.CAV, lane=0):
    return [x, v, kind, lane, lane, 0, 0, 0, 0]


def reference(cross):
    return Reference(0, np.zeros(20), np.ones(20), cross, False, (), Stops())


class AdmissionQueue(unittest.TestCase):
    def exercise(self, passing=(), limit=None, busy=False):
        # Four safe MOBIL requests sorted in decreasing social gain. Only
        # the forecast's verdict is stubbed, keeping the real admission loop.
        log = Mock(counts=Counter())
        policy = SharedPolicy(log)
        policy.clock.next_entry = cfg.HEADWAY_TICKS + 1
        ids = ("a", "b", "c", "d")
        s = np.array([car(50 * (i+1), 8., lane=1) for i in range(4)], float)
        scores = np.zeros((4, 3, m.NCOL))
        scores[:, 0, m.BOUND] = 1
        scores[:, 0, [m.NEW, m.OLD, m.LN]] = -1
        scores[:, 0, m.AI] = [4, 3, 2, 1]
        requests = {v: ("request_" + v, 1) for v in reversed(ids)}
        add, close = Mock(), Mock()

        def decide(frame, i, row, frozen):
            return ("regular" if ids[i] in passing else "I_delay"), {}

        with patch("sharing.policy.CANDIDATES", limit), patch("sharing.policy.consider", decide):
            policy.step(ids, s, 1, {}, None, scores, lambda i, d: "ok", add,
                        [object()] if busy else [], False, requests, close)
        checked = [c.kwargs["id"] for c in log.call_args_list]
        sent = [ids[c.args[0]] for c in add.call_args_list]
        self.assertEqual(sent, [c.args[0] for c in close.call_args_list])
        self.assertLessEqual(len(sent), 1)
        return "".join(checked), "".join(sent)

    def test_reach_third_then_stop(self):
        self.assertEqual(self.exercise("cd"), ("abc", "c"))
        self.assertEqual(self.exercise("abcd"), ("a", "a"))

    def test_exhaust_queue_or_respect_existing_action(self):
        self.assertEqual(self.exercise(), ("abcd", ""))
        self.assertEqual(self.exercise("a", busy=True), ("", ""))

    def test_can_reproduce_old_limit(self):
        self.assertEqual(self.exercise("cd", limit=2), ("ab", ""))

    def test_candidate_setting(self):
        with patch.object(cfg, "RUN_MODE", "simulate"):
            for cap in (None, 2):
                with patch.object(cfg, "CANDIDATES", cap):
                    cfg.validate()
            for invalid in (0, -1, True, 0.5):
                with patch.object(cfg, "CANDIDATES", invalid), self.assertRaises(ValueError):
                    cfg.validate()


class Guards(unittest.TestCase):
    def test_slack_green_end(self):
        start = cfg.CYCLE
        self.assertAlmostEqual(deadline(reference(start+1)), start+1+cfg.DELAY_MAX)
        edge = start+cfg.GREEN
        t = edge-cfg.RESERVE-cfg.DELAY_MAX/2
        self.assertAlmostEqual(deadline(reference(t)), edge-cfg.RESERVE)
        self.assertEqual(deadline(reference(edge-0.01)), edge-0.01)

    def test_time_cannot_roll_forward(self):
        ref = reference(5.)
        def check(t):
            return assess(0, ref, ref.x, ref.v, t, 0, False, -1, False)
        self.assertTrue(check(5.+cfg.DELAY_MAX).ok)
        self.assertFalse(check(5.+cfg.DELAY_MAX+0.01).ok)
        self.assertEqual(check(math.inf).reason, "deadline")
        self.assertEqual(assess(0, ref, ref.x, ref.v, 5., 1, False, -1, False).reason, "entry_blocked")
        self.assertEqual(assess(0, ref, ref.x, ref.v*0, 5., 0, False, -1, False).reason, "extra_stop")

    def test_distance_gain_excludes_bus(self):
        s = np.array([car(300, 8, lane=1), car(100, 8, cfg.BUS), car(250, 8, lane=1)], float)
        row = np.zeros(m.NCOL)
        row[[m.NEW, m.OLD, m.AI, m.AN, m.AO]] = 1, 2, 2., -1., 0.5
        self.assertAlmostEqual(local_gain(s, row), 2.5*cfg.H*(cfg.H+cfg.DT)/2)

    def test_shared_k_and_deadline(self):
        s = np.array([car(500, 10, cfg.BUS), car(1050, 10), car(700, 12, lane=1)], float)
        tick = 50*cfg.HZ
        ref = make_reference(tick, 500., 10.)
        q = rollout(s, tick, cfg.N)
        frame = LocalFrame(tick, ("b", "c", "d"), s, q, {"b": ref}, Counter(), [0])
        baseline = frame.hold()
        self.assertIs(frame.hold(), baseline)
        self.assertEqual(frame.counts["project_K"], 1)
        self.assertIs(frame.hypothetical(), frame.hypothetical())
        self.assertEqual(frame.counts["project_V"], 1)
        full = rollout(s, tick, cfg.MAX_FORECAST, -1, -1, True)
        self.assertAlmostEqual(baseline.risks[0].cross, 50.+full[4][0], places=6)
        self.assertTrue(frame.counts["lane_cells"] > 0)

    def test_horizon_censoring(self):
        s = np.array([car(500, 10, cfg.BUS), car(780, 10), car(700, 12, lane=1)], float)
        tick = 50*cfg.HZ
        ref = make_reference(tick, 500., 10.)
        frame = LocalFrame(tick, ("b", "c", "d"), s, rollout(s, tick, cfg.N),
                           {"b": ref}, Counter(), [0])
        risk = frame.hold().risks[0]
        full = rollout(s, tick, cfg.MAX_FORECAST, -1, -1, True)
        self.assertGreater(50.+full[4][0], deadline(ref))
        self.assertEqual(risk.reason, "deadline")
        self.assertEqual(risk.cross, math.inf)

    def test_dispatch(self):
        clock = DispatchClock()
        self.assertFalse(clock.update(2, 0))
        self.assertTrue(clock.update(11, 1))
        due = 11 + cfg.HEADWAY_TICKS
        self.assertEqual(clock.next_entry, due)
        self.assertTrue(clock.update(due-1, 0))
        self.assertFalse(clock.update(due, 0))
        self.assertTrue(clock.update(due+2, 1))
        self.assertEqual(clock.next_entry, due+cfg.HEADWAY_TICKS)
        self.assertFalse(clock.update(due+3, 1))
        self.assertFalse(clock.update(due+4, 0))

    def test_next_bus_off_road_until_entry(self):
        tick = 22*cfg.HZ
        d = cfg.HEADWAY_TICKS
        s = np.array([car(200, 12, lane=1)], float)
        frame = LocalFrame(tick, ("c",), s, rollout(s, tick, cfg.N), {}, Counter(), [], tick+d)
        both, refs, keep = frame.hypothetical()
        self.assertEqual(both[1, WAIT], -1-d)
        x, v, masks, flags, cross = rollout(both, tick, cfg.MAX_FORECAST, -1, -1, True)
        self.assertTrue((masks[:d, 1] == 0).all())
        self.assertEqual(flags[1, INSERT], d)
        self.assertAlmostEqual(v[d, 1], cfg.BUS_V)
        self.assertAlmostEqual(x[d, 1], cfg.BUS_X)
        risk = keep.risks[1]
        self.assertEqual(risk.insert, 0)
        self.assertTrue(risk.ok, risk)
        self.assertAlmostEqual(risk.cross, refs[1].cross)
        self.assertAlmostEqual(risk.cross, tick/cfg.HZ+cross[1])

    def test_two_stage_trials_match_full_projection(self):
        tick = 22*cfg.HZ
        s = np.array([car(350., 10., lane=1), car(393., 5., cfg.HDV, 1)], float)
        frame = LocalFrame(tick, ("c","h"), s, rollout(s, tick, cfg.N), {}, Counter(), [],
                           tick+cfg.HEADWAY_TICKS)
        both, refs, keep = frame.hypothetical()
        for slow in (False, True):
            with self.subTest(slow=slow):
                risk = frame.project(both, refs, "slow" if slow else "I", 0, 0, slow=slow).risks[2]
                full = m.branch(both, tick, 0, 0, False, cfg.MAX_FORECAST, slow, int(slow), -1, True)
                self.assertTrue(risk.ok, risk)
                self.assertAlmostEqual(risk.cross, tick/cfg.HZ+full[4][2], places=6)

    def test_frozen_service_blocks_before_trial(self):
        tick = 25*cfg.HZ
        s = np.array([car(120., cfg.BUS_V, cfg.BUS), car(680, 12, lane=1)], float)
        ref = make_reference(tick, 120., cfg.BUS_V)
        frame = LocalFrame(tick, ("b", "c"), s, rollout(s, tick, cfg.N), {"b": ref}, Counter(), [0])
        decision, info = consider(frame, 1, np.zeros(m.NCOL), {"b": 0})
        self.assertEqual(decision, "K_recovery")
        self.assertEqual(info["bus"], "b")
        self.assertEqual(frame.counts["project_I"], 0)

    def test_unobserved_and_unreachable_service(self):
        ref = reference(10.)
        ref.uncertain = True
        risk = assess(0, ref, ref.x, ref.v, 10., 0, False, -1, False)
        self.assertEqual(risk.reason, "uncertain_green")
        self.assertTrue(assess(0, ref, ref.x, ref.v, 10., 0, False, -1, False, True).ok)
        clipped = assess(0, ref, ref.x[:0], ref.v[:0], math.inf, -1, False, -1, True)
        self.assertEqual(clipped.reason, "incomplete")
        self.assertFalse(clipped.ok)

    def test_positions_and_leader_after_line(self):
        s = np.array([car(990., 5., cfg.BUS), car(cfg.LINE+4, 2), car(940, 8, lane=1)], float)
        tick = 10*cfg.HZ
        ref = make_reference(tick, 990., 5.)
        q = rollout(s, tick, cfg.N)
        frame = LocalFrame(tick, ("b", "lead", "c"), s, q, {"b": ref}, Counter(), [0])
        self.assertGreater(frame.hold().risks[0].cross, ref.cross)
        self.assertFalse(frame.hold().risks[0].ok)


if __name__ == "__main__":
    unittest.main()
