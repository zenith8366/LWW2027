# -*- coding: utf-8 -*-
"""动作空间与权重的单测：只验"该不该做""路线算没算进去"，不验收益绝对值。"""

import math
import unittest

from decision.actions import (DROP, DROP_PENALTY_S, OPP_BLOCK_PENALTY_S,
                              PIVOT_CLEAR, T_PIVOT, Action, Ctx, Kind, Weights,
                              make_avoid, make_block, make_clear, make_own_push,
                              make_raid, make_sabotage, rank, route_cost, score,
                              t_push_for)


def ctx(rem=60.0, mine=20, opp=20):
    return Ctx(remaining_s=rem, my_score=mine, opp_score=opp)


class TestWeights(unittest.TestCase):
    def test_raid_only_pays_late(self):
        a = make_raid((800.0, 1000.0), (2900.0, 1000.0), 10.0)
        early = score(a, ctx(rem=80.0))
        late = score(a, ctx(rem=20.0))
        self.assertGreater(late, early * 2.0)      # 0.30 → 1.00

    def test_sabotage_off_when_behind(self):
        a = make_sabotage((800.0, 1000.0), (2000.0, 1000.0), 10.0)
        self.assertEqual(score(a, ctx(mine=10, opp=20)), 0.0)

    def test_sabotage_higher_when_ahead(self):
        a = make_sabotage((800.0, 1000.0), (2000.0, 1000.0), 10.0)
        self.assertGreater(score(a, ctx(mine=25, opp=15)),
                           score(a, ctx(mine=20, opp=20)))

    def test_block_is_lowest_priority(self):
        w = Weights()
        c = ctx()
        # 同样是 10 分、同样 8 s 成本：推自己的子必须排在挡路前面
        own = make_own_push((800.0, 1000.0), (900.0, 1000.0), 10.0)
        blk = make_block((800.0, 1000.0), (1100.0, 1000.0), 10.0)
        ranked = rank([blk, own], c, w)
        self.assertIs(ranked[0].kind, Kind.OWN_PUSH)


class TestRouteCost(unittest.TestCase):
    def test_crossing_drop_zone_costs_more(self):
        # 从 x=500 到 x=2500 直穿堆放区；绕路（走 y=1500）不该更贵
        across = route_cost((500.0, 1000.0), (2500.0, 1000.0))
        around = route_cost((500.0, 1500.0), (2500.0, 1500.0))
        self.assertGreater(across, around)

    def test_drop_penalty_is_bounded(self):
        across = route_cost((500.0, 1000.0), (2500.0, 1000.0))
        base = math.hypot(2000.0, 0.0) * 1.15 / 250.0 + T_PIVOT
        self.assertAlmostEqual(across, base + DROP_PENALTY_S, places=6)

    def test_pivot_costs_time(self):
        a = route_cost((800.0, 800.0), (1200.0, 800.0), pivots=0)
        b = route_cost((800.0, 800.0), (1200.0, 800.0), pivots=2)
        self.assertGreater(b, a)

    def test_opponent_on_path_slows_us(self):
        plain = route_cost((800.0, 1000.0), (1600.0, 1000.0))
        busy = route_cost((800.0, 1000.0), (1600.0, 1000.0), opp_xy=(1200.0, 1010.0))
        self.assertAlmostEqual(busy - plain, OPP_BLOCK_PENALTY_S, places=6)

    def test_far_opponent_no_penalty(self):
        plain = route_cost((800.0, 1000.0), (1600.0, 1000.0))
        far = route_cost((800.0, 1000.0), (1600.0, 1000.0), opp_xy=(2800.0, 200.0))
        self.assertAlmostEqual(far, plain, places=6)


class TestActionShapes(unittest.TestCase):
    def test_push_time_monotonic(self):
        self.assertLess(t_push_for(300.0), t_push_for(900.0))
        self.assertGreaterEqual(t_push_for(0.0), 1.0)

    def test_zero_time_never_scores(self):
        a = Action(Kind.OWN_PUSH, (0.0, 0.0), 10.0, 0.0, 0.0)
        self.assertEqual(score(a, ctx()), 0.0)

    def test_value_gain_signs(self):
        self.assertGreater(make_own_push((0, 0), (900, 0), 10).value_gain, 0)
        # 拔分是双倍：它掉 10，还要再花一趟
        self.assertAlmostEqual(make_raid((0, 0), (2900, 0), 10).value_gain, 20.0)
        self.assertAlmostEqual(make_sabotage((0, 0), (2000, 0), 10).value_gain, 5.0)

    def test_rank_is_stable_and_descending(self):
        acts = [make_own_push((800, 1000), (900, 1000), v) for v in (2, 5, 10)]
        ranked = rank(acts, ctx())
        scores = [score(a, ctx()) for a in ranked]
        self.assertEqual(scores, sorted(scores, reverse=True))


class TestClearAndAvoid(unittest.TestCase):
    def test_clear_wins_when_door_is_blocked(self):
        # 门被对方子堵住时，own_push 的 value 会掉到 0；clear 保住下一趟
        blocked = make_own_push((400.0, 1000.0), (500.0, 1000.0), 0.0)
        clear = make_clear((400.0, 1000.0), (380.0, 1000.0), 10.0)
        ranked = rank([blocked, clear], ctx())
        self.assertIs(ranked[0].kind, Kind.CLEAR)

    def test_clear_value_is_discounted(self):
        # 清出去未必一次成功：Δ = 0.6 × 下一趟的价值
        a = make_clear((300.0, 1000.0), (380.0, 1000.0), 10.0)
        self.assertAlmostEqual(a.value_gain, 6.0)

    def test_avoid_is_cheap_and_positive(self):
        a = make_avoid((300.0, 1000.0), (200.0, 1200.0))
        self.assertGreater(score(a, ctx()), 0.0)
        self.assertLess(a.t_exec, 2.0)          # 1.5 s，比一趟 17.5 s 便宜得多

    def test_avoid_beats_sabotage(self):
        c = ctx()
        av = make_avoid((800.0, 1000.0), (700.0, 1100.0))
        sb = make_sabotage((800.0, 1000.0), (2000.0, 1000.0), 10.0)
        self.assertGreater(score(av, c), score(sb, c))


if __name__ == "__main__":
    unittest.main()
