"""决策：挑哪枚棋、从哪边推（前板还是后板）、按什么顺序走。

四条硬约束（不要违背）：
  1. 目标球门是**己方**球门 —— 不是把棋子推离自己；
  2. 四轮差速，不能横移：只能"转正 → 直推"；
  3. 目标在车身后方（|方位角| > 90°）优先用后推板倒推，掉头排最后；
  4. 120 s 内只够 6–8 次有效动作，每次都要算收益。
"""

from __future__ import annotations

import logging

from geometry import bearing_to, dist_mm, is_behind
from pieces import (ActionType, BoardPiece, BoardPoint, BoardSnapshot,
                            MotionStep, PieceSide, PoseSnapshot)
from .arbiter import RateCfg, enumerate_clusters, rate_cluster
from .scoring import Situation, evaluate, target_value

log = logging.getLogger(__name__)


class Planner:
    def __init__(self, *, max_push_time_s: float = 10.0, prefer_reverse_deg: float = 90.0,
                 self_goal_xy: tuple[float, float] = (0.0, 0.0),
                 cluster_mode: bool = True) -> None:
        self.max_push_time_s = max_push_time_s
        self.prefer_reverse_deg = prefer_reverse_deg
        self.self_goal_xy = self_goal_xy
        # cluster_mode：按“一趟能带走几枚”评分（仿真验证：单枚 24.4 → 三枚 43.2）
        self.cluster_mode = cluster_mode
        self.rate_cfg = RateCfg()
        self.last_cluster = None

    def choose(self, snap: BoardSnapshot, pose: PoseSnapshot, self_side: PieceSide,
               remaining_s: float) -> tuple[BoardPiece | None, Situation]:
        situation = evaluate(snap, self_side)
        if self.cluster_mode and situation.candidates:
            clusters = enumerate_clusters(situation.candidates)
            if clusters:
                best = max(clusters, key=lambda c: rate_cluster(c, pose, self.rate_cfg).score)
                self.last_cluster = best
                top = max(best.pieces, key=lambda p: p.score)
                return top, situation
        self.last_cluster = None
        me = BoardPoint(pose.x_mm, pose.y_mm)
        best: tuple[float, BoardPiece] | None = None
        for p in situation.candidates:
            d = dist_mm(BoardPoint(p.x_mm, p.y_mm), me)
            if d < 1.0:
                continue
            value = target_value(p, situation, remaining_s) / (d / 500.0 + 0.5)
            if best is None or value > best[0]:
                best = (value, p)
        return (best[1] if best else None), situation

    def plan(self, piece: BoardPiece, pose: PoseSnapshot) -> list[MotionStep]:
        """给一枚棋子生成动作序列；倒推时 distance 为负。"""
        bearing = bearing_to(BoardPoint(piece.x_mm, piece.y_mm), pose.x_mm, pose.y_mm, pose.yaw_deg)
        use_rear = abs(bearing) > self.prefer_reverse_deg
        push_len = min(900.0, dist_mm(BoardPoint(piece.x_mm, piece.y_mm),
                                      BoardPoint(*self.self_goal_xy)) + 20.0)
        steps = [
            MotionStep(
                action_type=ActionType.ROTATE,
                angle_deg=bearing if not use_rear else bearing - 180.0,
                speed_mm_s=45.0,
                note="align_to_line",
            ),
            MotionStep(
                action_type=ActionType.MOVE,
                distance_mm=max(0.0, dist_mm(BoardPoint(piece.x_mm, piece.y_mm),
                                             BoardPoint(pose.x_mm, pose.y_mm)) - 60.0),
                speed_mm_s=120.0,
                note="approach",
            ),
            MotionStep(
                action_type=ActionType.PUSH,
                distance_mm=-push_len if use_rear else push_len,
                speed_mm_s=80.0,
                note="push_rear" if use_rear else "push_front",
            ),
        ]
        if use_rear:
            log.info("piece %d 在身后 → 用后推板倒推", piece.piece_id)
        return steps
