# -*- coding: utf-8 -*-
"""对手项的单测：只测"该不该打折""该不该去挡"，不测仿真收益。"""

import math
import unittest

from decision.corridor import Swath
from decision.opponent import (BLOCK_HOLD_S, SAFE_STANDOFF, OppCfg, apply_opponent,
                               block_candidate, conflict_prob)


def sw(y0=0.0, value=13, t_stroke=11.0, t_approach=2.0):
    return Swath(y0=y0, x_start=165.0, x_end=-1156.0, piece_ids=[1, 2],
                 value=value, t_stroke=t_stroke, t_approach=t_approach)


class TestConflict(unittest.TestCase):
    def test_no_opponent_means_no_discount(self):
        self.assertEqual(conflict_prob(sw(), (1500, 1000), None, OppCfg()), 0.0)
        self.assertEqual(len(apply_opponent([sw()], (1500, 1000), None, OppCfg())), 1)

    def test_opponent_much_faster_wins(self):
        # 对手在 (200,0)，离走廊起点 35 mm；我们 1000 mm 外
        p = conflict_prob(sw(), (1500, 1000), (200.0, 0.0), OppCfg())
        self.assertGreaterEqual(p, 0.8)

    def test_opponent_far_away_ignored(self):
        # 对手在对面门区，我们就在起点附近 → 不该打折
        p = conflict_prob(sw(), (300.0, 0.0), (1400.0, 900.0), OppCfg())
        self.assertEqual(p, 0.0)

    def test_close_race_is_soft_penalty(self):
        # 两边到起点距离接近（差 < ahead_s×速度）→ 0.45
        p = conflict_prob(sw(), (600.0, 0.0), (700.0, 0.0), OppCfg())
        self.assertAlmostEqual(p, 0.45, places=2)

    def test_discount_keeps_value_ratio(self):
        base = sw(value=13)
        out = apply_opponent([base], (1500.0, 1000.0), (200.0, 0.0), OppCfg())
        self.assertLess(out[0].score, base.score)
        # t_total 没变，value 按同一比例缩
        self.assertAlmostEqual(out[0].t_total, base.t_total)
        self.assertIn("对手抢子", out[0].note)

    def test_discount_can_flip_order(self):
        a = sw(y0=0.0, value=13, t_stroke=2.0, t_approach=2.0)     # 自身更值钱
        b = sw(y0=1200.0, value=12, t_stroke=2.0, t_approach=2.0)  # 但对手压在 a 上
        ranked = apply_opponent([a, b], (1500.0, 1000.0), (165.0, 0.0), OppCfg())
        self.assertEqual(ranked[0].y0, b.y0)   # a 被打 30% 折，b 只被软折 → 反超


class TestBlock(unittest.TestCase):
    def setUp(self):
        self.cfg = OppCfg()
        self.kw = dict(pose_xy=(800.0, 0.0), opp_xy=(300.0, 0.0),
                       opp_goal_xy=(1500.0, 0.0), opp_value_at_stake=13.0,
                       cfg=self.cfg, time_left_s=80.0,
                       next_swath_score=0.4, median_score=0.9)

    def test_blocks_when_own_trip_is_cheap(self):
        act = block_candidate(**self.kw)
        self.assertIsNotNone(act)
        self.assertAlmostEqual(act.hold_s, BLOCK_HOLD_S)

    def test_no_block_when_time_short(self):
        kw = dict(self.kw, time_left_s=20.0)
        self.assertIsNone(block_candidate(**kw))

    def test_no_block_for_low_value_target(self):
        kw = dict(self.kw, opp_value_at_stake=1.0)
        self.assertIsNone(block_candidate(**kw))

    def test_no_block_when_own_swath_is_good(self):
        kw = dict(self.kw, next_swath_score=1.5)
        self.assertIsNone(block_candidate(**kw))

    def test_standoff_never_inside_opponent(self):
        act = block_candidate(**self.kw)
        d = math.hypot(act.x - self.kw["opp_xy"][0], act.y - self.kw["opp_xy"][1])
        self.assertAlmostEqual(d, SAFE_STANDOFF, places=1)
        self.assertGreater(d, 150.0)      # 车半长 150：不许贴脸

    def test_score_is_value_over_time(self):
        act = block_candidate(**self.kw)
        self.assertAlmostEqual(act.score, act.value / act.t_total, places=6)


if __name__ == "__main__":
    unittest.main()
