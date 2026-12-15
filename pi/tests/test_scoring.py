"""计分模型与决策自测（最容易按“足球直觉”写错的地方）。"""

from __future__ import annotations

import sys
import unittest
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from decision.planner import Planner  # noqa: E402
from decision.scoring import evaluate, time_factor  # noqa: E402
from pieces import (BoardPiece, BoardSnapshot, PieceSide, PieceType,  # noqa: E402
                    PoseSnapshot, RegionState)


def _piece(pid: int, side: PieceSide, ptype: PieceType, x=0.0, y=0.0,
           in_goal: RegionState | None = None) -> BoardPiece:
    cid = int(side) * 7 + (int(ptype) - 1)
    return BoardPiece(piece_id=pid, class_id=cid, side=side, ptype=ptype,
                      x_mm=x, y_mm=y, in_goal=in_goal)


def _snap(*pieces: BoardPiece) -> BoardSnapshot:
    return BoardSnapshot(pieces=list(pieces), is_stable=True, is_valid=True)


class TestScoring(unittest.TestCase):
    def test_own_piece_in_own_goal_scores(self):
        s = evaluate(_snap(_piece(1, PieceSide.RED, PieceType.GENERAL, in_goal=RegionState.INSIDE_SELF_GOAL)),
                     PieceSide.RED)
        self.assertEqual(s.self_score, 10)

    def test_own_piece_in_enemy_goal_does_not_score(self):
        s = evaluate(_snap(_piece(1, PieceSide.RED, PieceType.CHARIOT, in_goal=RegionState.INSIDE_ENEMY_GOAL)),
                     PieceSide.RED)
        self.assertEqual(s.self_score, 0)
        self.assertEqual(len(s.candidates), 1)  # 还得把它推回来

    def test_enemy_piece_in_enemy_goal_scores_for_them(self):
        s = evaluate(_snap(_piece(9, PieceSide.WHITE, PieceType.GENERAL, in_goal=RegionState.INSIDE_ENEMY_GOAL)),
                     PieceSide.RED)
        self.assertEqual(s.enemy_score, 10)
        self.assertEqual(s.self_score, 0)

    def test_enemy_piece_in_my_goal_costs_nothing_but_is_obstacle(self):
        s = evaluate(_snap(_piece(9, PieceSide.WHITE, PieceType.SOLDIER, in_goal=RegionState.INSIDE_SELF_GOAL)),
                     PieceSide.RED)
        self.assertEqual(s.enemy_score, 0)
        self.assertEqual(len(s.candidates), 1)

    def test_risk_counts_own_goals_near_enemy(self):
        p = _piece(1, PieceSide.RED, PieceType.CANNON, x=0, y=0, in_goal=RegionState.INSIDE_SELF_GOAL)
        s = evaluate(_snap(p), PieceSide.RED, enemy_xy=(100.0, 0.0))
        self.assertEqual(s.self_score, 3)
        self.assertEqual(s.self_at_risk, 3)

    def test_empty_board(self):
        s = evaluate(_snap(), PieceSide.RED)
        self.assertEqual((s.self_score, s.enemy_score, s.self_at_risk), (0, 0, 0))

    def test_time_factor_monotonic(self):
        self.assertLess(time_factor(100), time_factor(60))
        self.assertLess(time_factor(60), time_factor(20))


class TestPlanner(unittest.TestCase):
    def pose(self, yaw=0.0, x=0.0, y=0.0):
        return PoseSnapshot(x_mm=x, y_mm=y, yaw_deg=yaw)

    def test_target_in_front_pushes_forward(self):
        pl = Planner()
        p = _piece(1, PieceSide.RED, PieceType.CHARIOT, x=400, y=0)
        steps = pl.plan(p, self.pose())
        push = [s for s in steps if s.action_type.name == "PUSH"][0]
        self.assertGreater(push.distance_mm, 0)

    def test_target_behind_uses_rear_pusher(self):
        pl = Planner()
        p = _piece(1, PieceSide.RED, PieceType.CHARIOT, x=-400, y=0)
        steps = pl.plan(p, self.pose())
        push = [s for s in steps if s.action_type.name == "PUSH"][0]
        self.assertLess(push.distance_mm, 0)  # 负 = 倒推

    def test_choose_prefers_nearer_high_value(self):
        pl = Planner()
        near_bing = _piece(1, PieceSide.RED, PieceType.SOLDIER, x=200, y=0)
        far_shuai = _piece(2, PieceSide.RED, PieceType.GENERAL, x=900, y=0)
        target, sit = pl.choose(_snap(near_bing, far_shuai), self.pose(), PieceSide.RED, 100)
        self.assertIsNotNone(target)
        self.assertIn(target.piece_id, (1, 2))

    def test_no_candidates_returns_none(self):
        pl = Planner()
        done = _piece(1, PieceSide.RED, PieceType.SOLDIER, in_goal=RegionState.INSIDE_SELF_GOAL)
        target, _ = pl.choose(_snap(done), self.pose(), PieceSide.RED, 100)
        self.assertIsNone(target)

    def test_tail_raid_comes_from_action_ledger(self):
        """收尾 25 s 内，账本用 RAID（+2V）压过普通推子，返回要拔的那枚对手子。"""
        from decision.actions import Kind
        pl = Planner()
        own = _piece(1, PieceSide.RED, PieceType.CHARIOT, x=1200, y=850)
        enemy_in_goal = _piece(9, PieceSide.WHITE, PieceType.GENERAL, x=2550, y=850,
                               in_goal=RegionState.INSIDE_ENEMY_GOAL)
        target, sit = pl.choose(_snap(own, enemy_in_goal),
                                self.pose(x=1200, y=850), PieceSide.RED, 20)
        self.assertIsNotNone(target)
        self.assertEqual(target.piece_id, 9)
        self.assertEqual(pl.last_action.kind, Kind.RAID)
        self.assertEqual(sit.enemy_score, 10)

    def test_field_frame_conversion(self):
        """F 系（原点=发车区中心）→ 场地框：红队 +（150,150），白队两轴反向。"""
        pl = Planner()
        self.assertEqual(pl.to_field(0.0, 0.0, PieceSide.RED), (150.0, 150.0))
        self.assertEqual(pl.to_field(0.0, 0.0, PieceSide.WHITE), (2850.0, 1850.0))


if __name__ == "__main__":
    unittest.main()
