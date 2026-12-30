"""排序审核既核对分数与顺序，也核对审批在首个获准申请处停止。"""
import unittest
from types import SimpleNamespace

import pandas as pd

from analysis.order import realized, verify


class TestOrderAudit(unittest.TestCase):
    def setUp(self):
        self.p = SimpleNamespace(warm=0, end=10, HZ=5, EPS=1e-7, CYCLE=90, GREEN=36,
                                 CANDIDATES=None, REVIEW_TICKS=5)
        self.r = pd.DataFrame([
            [1, "c1", 1, 1, 2, 2, 1, 0, 2., 1, 0, 93., 90., 4., -1., 94., 4.],
            [1, "c2", 2, 1, 2, 1, 2, 0, 4., 0, 0, 4., 3., 1., 0., 10., 7.]],
            columns="tick id application since n_ready distance_rank time_rank fair gain_m earlier later "
                    "net_s own_s source_s target_s keep_cross enter_cross".split())
        self.c = pd.DataFrame([[1, "c1", 1, "regular"], [2, "c3", 3, "K_lag"]],
                              columns=["tick", "id", "application", "result"])
        self.counts = dict(ranking=2, requests=2, ready=3)

    def audit(self):
        return verify(self.r, self.c, self.p, self.counts)

    def test_promoted_and_single(self):
        summary, winners = self.audit()
        self.assertEqual(summary, dict(rank_ticks=1, rank_reordered=1, rank_first_changed=1,
                                       rank_awarded=1, rank_promoted=1))
        self.assertEqual(winners.id.tolist(), ["c1"])
        self.p.warm = 1
        summary, winners = self.audit()
        self.assertTrue(winners.empty)
        self.assertFalse(any(summary.values()))

    def test_refusal_cannot_hide_remaining_candidate(self):
        self.c.at[0, "result"] = "K_lag"
        with self.assertRaisesRegex(ValueError, "审批未按规定结束"):
            self.audit()
        self.p.CANDIDATES = 1
        self.assertEqual(self.audit()[0]["rank_awarded"], 0)

    def test_bad_scores_ranks_and_missing_rows(self):
        for column, value in [("fair", 1), ("time_rank", 2), ("net_s", 300.), ("distance_rank", 1)]:
            old = self.r.at[0, column]
            with self.subTest(column=column), self.assertRaises(ValueError):
                self.r.at[0, column] = value
                self.audit()
            self.r.at[0, column] = old
        self.r = self.r.iloc[:1]
        with self.assertRaises(ValueError):
            self.audit()

    def test_inconsistent_checks_or_duplicate_approvals(self):
        self.c.loc[0] = [1, "c2", 2, "regular"]
        with self.assertRaisesRegex(ValueError, "实际详审"):
            self.audit()
        self.c.loc[0] = [1, "c1", 1, "regular"]
        self.c.loc[1] = [1, "c2", 2, "regular"]
        self.counts["ready"] = 2
        with self.assertRaisesRegex(ValueError, "重复批准"):
            self.audit()

    def test_second_pass_uses_bus_window_only_for_sorting(self):
        self.p.RANK_BUS_WINDOW = True
        self.r["bus_excess_s"] = [1., 2.]
        summary, _ = self.audit()
        self.assertEqual((summary["rank_deferred"], summary["rank_deferred_won"]), (2, 1))
        self.r.at[1, "bus_excess_s"] = 0.
        with self.assertRaisesRegex(ValueError, "time_rank"):
            self.audit()
        self.r["time_rank"] = [2, 1]
        self.c.loc[0] = [1, "c2", 2, "regular"]
        self.assertEqual(self.audit()[0]["rank_deferred_won"], 0)

    def test_realized_times_only_for_last_confirmed_entry(self):
        grants = pd.DataFrame(dict(id=["x", "x", "y", "z"], application=[1, 2, 3, 4],
                                   tick=[2, 14, 7, 5], enter_cross=[10., 25., 6., 90.]))
        actions = grants.drop(columns="enter_cross").rename(columns={"tick": "t_c"})
        actions["status"] = ["confirmed", "confirmed", "expired", "confirmed"]
        actions["dst"] = 0
        trips = pd.DataFrame(dict(cross=[90.5, 6.3, 89.9], final_lane=[0, 1, 0]), index=["x", "y", "z"])
        g = realized(grants, actions, trips, self.p)
        self.assertEqual(g.cycle_error.dropna().tolist(), [1., -1.])
        self.assertEqual(g.enter_error_s.iloc[1], 65.5)
        self.assertTrue(g.enter_error_s.iloc[[0, 2]].isna().all())
        with self.assertRaisesRegex(ValueError, "缺少指令"):
            realized(grants, actions.iloc[1:], trips, self.p)

    def test_single_only(self):
        self.r = self.r.iloc[:0]
        self.counts.update(ready=2, ranking=0)
        summary, winners = self.audit()
        self.assertTrue(winners.empty)
        self.assertFalse(any(summary.values()))


if __name__ == "__main__":
    unittest.main()
