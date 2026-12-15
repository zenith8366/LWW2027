"""决策：挑哪枚棋、从哪边推（前板还是后板）、按什么顺序走。

四条硬约束（不要违背）：
  1. 目标球门是**己方**球门 —— 不是把棋子推离自己；
  2. 四轮差速，不能横移：只能"转正 → 直推"；
  3. 目标在车身后方（|方位角| > 90°）优先用后推板倒推，掉头排最后；
  4. 120 s 内只够 6–8 次有效动作，每次都要算收益。

选目标的账本在 `decision/actions.py`（OWN_PUSH / RAID / CLEAR），本类只负责：
  * 把板面坐标（F 系）换算成场地框（0..3000 × 0..2000）；
  * 生成候选动作并交给 `actions.rank()` 排序；
  * 把选中的动作还原成"要推的那枚棋"（BoardPiece）。
"""

from __future__ import annotations

import logging

from geometry import bearing_to, dist_mm
from pieces import (ActionType, BoardPiece, BoardPoint, BoardSnapshot,
                    MotionStep, PieceSide, PoseSnapshot, RegionState)
from .actions import (Ctx, Kind, Weights, make_clear, make_own_push,
                      make_raid, rank)
from .arbiter import RateCfg, enumerate_clusters
from .scoring import Situation, classify_region, evaluate

log = logging.getLogger(__name__)

# 场地框：原点在场地左下角，X 向右（对方半场），Y 向上。
# 发车区在左下角 300×300，中心 (150, 150)；F 系原点正是发车区中心。
FIELD_W, FIELD_H = 3000.0, 2000.0
START_CENTER = (150.0, 150.0)


class Planner:
    def __init__(self, *, max_push_time_s: float = 10.0, prefer_reverse_deg: float = 90.0,
                 self_goal_xy: tuple[float, float] = (0.0, 0.0),
                 cluster_mode: bool = True,
                 field_origin: tuple[float, float] = START_CENTER,
                 field_size: tuple[float, float] = (FIELD_W, FIELD_H),
                 weights: Weights | None = None) -> None:
        self.max_push_time_s = max_push_time_s
        self.prefer_reverse_deg = prefer_reverse_deg
        self.self_goal_xy = self_goal_xy
        # cluster_mode：按"一趟能带走几枚"评分（仿真验证：单枚 24.4 → 三枚 43.2）
        self.cluster_mode = cluster_mode
        self.rate_cfg = RateCfg()
        self.field_origin = (float(field_origin[0]), float(field_origin[1]))
        self.field_size = (float(field_size[0]), float(field_size[1]))
        self.weights = weights or Weights()
        self.last_cluster = None
        self.last_action = None

    # ---- 坐标：F 系（原点=己方发车区中心）→ 场地框 -----------------------
    def to_field(self, x: float, y: float, self_side: PieceSide) -> tuple[float, float]:
        """把 F 系坐标换到场地框（actions/arbiter 的 0..3000 × 0..2000）。

        甲队（RED）在左下发车、朝 +X：框 = F + 发车区中心；
        乙队（WHITE）在右上发车、朝 −X：两个轴同时反向。
        """
        ox, oy = self.field_origin
        if self_side == PieceSide.WHITE:
            return self.field_size[0] - ox - x, self.field_size[1] - oy - y
        return x + ox, y + oy

    # ---- 选目标 -----------------------------------------------------------
    def choose(self, snap: BoardSnapshot, pose: PoseSnapshot, self_side: PieceSide,
               remaining_s: float) -> tuple[BoardPiece | None, Situation]:
        situation = evaluate(snap, self_side)
        self.last_cluster = None
        self.last_action = None

        own = [p for p in situation.candidates if p.side == self_side]
        blocked = [p for p in situation.candidates if p.side != self_side]
        raid_targets = [
            p for p in snap.alive()
            if p.side != self_side
            and classify_region(p, self_side) == RegionState.INSIDE_ENEMY_GOAL
        ]
        if not own and not blocked and not raid_targets:
            return None, situation

        pose_xy = self.to_field(pose.x_mm, pose.y_mm, self_side)
        opp = getattr(snap, "opponent", None)
        opp_xy = self.to_field(opp.x_mm, opp.y_mm, self_side) if opp is not None else None
        ctx = Ctx(remaining_s=float(remaining_s), my_score=situation.self_score,
                  opp_score=situation.enemy_score, opp_xy=opp_xy)

        cands: list[tuple] = []          # (Action, 返回用的 BoardPiece, cluster)
        if own:
            if self.cluster_mode:
                clusters = enumerate_clusters(own)
                for c in clusters:
                    cx, cy = self.to_field(c.cx, c.cy, self_side)
                    a = make_own_push(pose_xy, (cx, cy), c.value, opp_xy=opp_xy)
                    top = max(c.pieces, key=lambda p: p.score)
                    cands.append((a, top, c))
            else:
                for p in own:
                    a = make_own_push(pose_xy, self.to_field(p.x_mm, p.y_mm, self_side),
                                      p.score, opp_xy=opp_xy)
                    cands.append((a, p, None))

        blocked_value = max((p.score for p in own), default=5.0)
        for p in blocked:
            a = make_clear(pose_xy, self.to_field(p.x_mm, p.y_mm, self_side),
                           blocked_value, opp_xy=opp_xy)
            cands.append((a, p, None))

        for p in raid_targets:
            a = make_raid(pose_xy, self.to_field(p.x_mm, p.y_mm, self_side),
                          p.score, opp_xy=opp_xy)
            cands.append((a, p, None))

        if not cands:
            return None, situation

        # 同一动作对象可能重复（同坐标不同子），用 id 留住“动作→棋子”的映射
        meta = {id(a): (piece, cluster) for a, piece, cluster in cands}
        best = rank([a for a, _, _ in cands], ctx, self.weights)[0]
        piece, cluster = meta[id(best)]
        self.last_action = best
        self.last_cluster = cluster
        if best.kind not in (Kind.OWN_PUSH, Kind.RAID, Kind.CLEAR):
            log.debug("chosen non-push action %s", best.kind)
        return piece, situation

    # ---- 出动作序列 -------------------------------------------------------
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
