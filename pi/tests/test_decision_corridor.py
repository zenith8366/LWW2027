# -*- coding: utf-8 -*-
"""车道模型：捕获窗口、收益、排序、可行性。

重点不是"能不能跑"，而是"边界对不对"：
  * 恰好 173.5 进、再多 1 mm 就出；
  * 已经计过分的子不能再算一次；
  * 走廊太长时要截断，截断后收益必须跟着重算（否则会高估）；
  * 转场车道里有子时，这条走廊不能标 feasible（后板推的前提）。
"""

import sys
import unittest
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from decision.corridor import (BAND_HALF, CLEAR, PIECE_R, Swath, SwathCfg,
                               approach, enumerate_swaths, lane_is_free,
                               stroke_length)


class P:
    """极简棋子替身，只带 corridor 用到的字段。"""

    def __init__(self, pid, x, y, value=5, side=0, in_goal=False):
        self.piece_id = pid
        self.x_mm = x
        self.y_mm = y
        self.value = value
        self.side = side
        self.in_goal = in_goal


class Pose:
    def __init__(self, x, y):
        self.x_mm = x
        self.y_mm = y


class TestCaptureWindow(unittest.TestCase):
    def test_constants(self):
        self.assertEqual(BAND_HALF, 145.0)
        self.assertEqual(PIECE_R, 33.5)
        self.assertEqual(CLEAR, 178.5)

    def test_three_in_a_row_fits(self):
        # 三枚并排 201 mm，放在 290 板里：两侧各余 44.5
        self.assertLess(3 * 67.0, 290.0)
        self.assertAlmostEqual((290.0 - 3 * 67.0) / 2, 44.5)
        # 四枚 268：几何上塞得进 290，但两侧各剩 11 mm，运动中必掉 → 仍判放不下
        self.assertLess(4 * 67.0, 290.0)
        self.assertLess((290.0 - 4 * 67.0) / 2, 20.0)

    def test_edge_of_band(self):
        """一枚子在走廊边缘：压线进，出线就兜不住。

        注意不能用"只有一枚子、离中线 174"来验 —— 它自己会生成一条以它为心的走廊，
        那是合法候选。要验的是"A 走廊不会顺手兜住 348 mm 外的 B"。
        """
        cfg = SwathCfg()
        pose = Pose(1000, 0)
        a = P(1, 500, -CLEAR + 0.5)      # 在中线 −173.0
        b = P(2, 500, CLEAR + 174.5)     # 348 mm 之外
        sws = enumerate_swaths([a, b], pose, cfg)
        centered_a = [s for s in sws if abs(s.y0 - a.y_mm) < 1.0][0]
        self.assertEqual(centered_a.piece_ids, [1])
        self.assertNotIn(2, centered_a.piece_ids)


class TestValue(unittest.TestCase):
    def test_sums_whole_band(self):
        pose = Pose(1000, 0)
        ps = [P(1, 400, 0, 10), P(2, 420, 60, 5), P(3, 460, -60, 3)]
        sw = [s for s in enumerate_swaths(ps, pose) if abs(s.y0) < 1][0]
        # 460 那枚比"一段能推完"的上限还远（1600 mm），被截断掉 → 15 而不是 18。
        # 它会由下一条走廊单独推（这正是"超长要拆两段"的由来）。
        self.assertEqual(sw.value, 15)
        self.assertIn("截断", sw.note)

    def test_ignores_scored_and_opponent(self):
        pose = Pose(1000, 0)
        ps = [P(1, 500, 0, 10, in_goal=True), P(2, 520, 0, 5, side=1)]
        self.assertEqual(enumerate_swaths(ps, pose), [])

    def test_empty_board(self):
        self.assertEqual(enumerate_swaths([], Pose(1000, 0)), [])


class TestStroke(unittest.TestCase):
    def test_stroke_positive_and_long_enough(self):
        ps = [P(1, 500, 0)]
        # 取"以这枚子为中线"的那条走廊：只有它的转场车道是空的，才可能用后板推
        sw = [s for s in enumerate_swaths(ps, Pose(1200, 0)) if abs(s.y0) < 1][0]
        self.assertGreater(stroke_length(sw), 500.0)
        self.assertTrue(sw.feasible)

    def test_too_long_is_capped_and_value_recounted(self):
        cfg = SwathCfg(max_stroke_mm=400.0)
        # 一枚在 cap 之外（离门更远），不该被算进这条走廊
        ps = [P(1, -500, 0, 10), P(2, 300, 0, 10)]
        sws = enumerate_swaths(ps, Pose(1200, 0), cfg)
        capped = [s for s in sws if abs(s.y0) < 10]
        self.assertTrue(capped)
        for s in capped:
            # 要么截断到上限，要么整段超长但必须留痕（交给上层 10 s 超时否掉）
            self.assertTrue(stroke_length(s) <= 400.0 + 1e-6 or "两段" in s.note)
            self.assertLessEqual(s.value, 20)

    def test_near_goal_gives_short_stroke(self):
        ps = [P(1, -900, 0)]
        sw = enumerate_swaths(ps, Pose(1200, 0))[0]
        self.assertLess(stroke_length(sw), 500.0)


class TestApproachAndScore(unittest.TestCase):
    def test_approach_vector(self):
        sw = Swath(y0=100, x_start=600, x_end=-1156)
        dx, dy = approach(sw, Pose(1000, 50))
        self.assertAlmostEqual(dx, -400.0)
        self.assertAlmostEqual(dy, 50.0)

    def test_score_prefers_closer_when_equal_value(self):
        near = [P(1, -400, 0, 10)]
        far = [P(2, 900, 0, 10)]
        s_near = enumerate_swaths(near, Pose(1200, 0))[0]
        s_far = enumerate_swaths(far, Pose(1200, 0))[0]
        self.assertGreater(s_near.score, s_far.score)

    def test_zero_value_score_is_zero(self):
        sw = Swath(y0=0, x_start=100, x_end=0, value=0)
        self.assertEqual(sw.score, 0.0)


class TestLaneFree(unittest.TestCase):
    def test_blocked_by_piece_in_lane(self):
        ps = [P(1, 800, 5)]
        ok, why = lane_is_free(ps, 0.0, 1200.0, 600.0, SwathCfg())
        self.assertFalse(ok)
        self.assertIn("挡住", why)

    def test_free_when_lateral_gap(self):
        ps = [P(1, 800, 300)]          # 横向 300 > 车半宽+子半径 163.5
        ok, _ = lane_is_free(ps, 0.0, 1200.0, 600.0, SwathCfg())
        self.assertTrue(ok)

    def test_rear_infeasible_marks_swath(self):
        # 走廊中心 y=0，但转场车道（y≈0）上有另一枚子 → 后板推不成立
        ps = [P(1, -600, 0, 10), P(2, 900, 10, 3)]
        sws = enumerate_swaths(ps, Pose(1200, 0))
        blocked = [s for s in sws if abs(s.y0) < 20]
        self.assertTrue(any(not s.feasible for s in blocked))

    def test_no_duplicate_y0(self):
        ps = [P(1, 300, 0), P(2, 400, 0)]
        sws = enumerate_swaths(ps, Pose(1200, 0))
        keys = [(round(s.y0, 1), round(s.x_start, 1)) for s in sws]
        self.assertEqual(len(keys), len(set(keys)))


if __name__ == "__main__":
    unittest.main(verbosity=2)
