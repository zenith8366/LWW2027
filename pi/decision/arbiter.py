"""决策层 · 仲裁：把「棋盘快照 + 自身位姿 + 剩余时间」变成一条 MotionPlan。

三层结构：
  1. `enumerate_clusters` —— 按簇几何挑候选（290 mm 推板 = 三枚并排 201 mm）；
  2. `rate_cluster`       —— 一趟的「分 / 秒」估计，分母是真实的四段耗时；
  3. `Arbiter.plan`       —— 两条分支：t > T_RAID 推簇；t ≤ T_RAID 且对方门区有子就拔分。

设计上只依赖 `pieces.py` 里的数据类型（ActionType / MotionStep / MotionPlan / TargetInfo），
不碰序列口、不碰视觉，输入输出都是纯数据，方便在仿真里跑、也方便单测。
"""

from __future__ import annotations

import math
from dataclasses import dataclass, field
from typing import List, Optional, Sequence

from pieces import (ActionType, BoardPiece, BoardSnapshot, MotionPlan, MotionStep,
                    PoseSnapshot, TargetInfo)


# ----------------------------------------------------------------- 场地与车辆常数
FIELD_W, FIELD_H = 3000.0, 2000.0
GOAL_W = 400.0                          # 本方门区 x∈[0, 400]
PLATE_W = 290.0                         # 推板宽度（实测 v3 硬件）
PIECE_D = 67.0
PIECE_GAP = (PLATE_W - 3 * PIECE_D) / 2.0   # 单侧余量 = 44.5 mm（三枚并排 201 mm）
CLUSTER_LAT = PLATE_W - PIECE_GAP * 2   # 201 mm：横向能兜住的最大跨度
CLUSTER_DEP = 220.0                     # 纵向容许分散（一板扫过去）
MAX_CLUSTER = 3

V_CRUISE = 250.0                        # mm/s（strategy.yaml motion.max_speed_mm_s）
V_PUSH = 135.0                          # mm/s（290 推板实测上限）
A_MAX = 1500.0                          # mm/s²
W_MAX = 90.0                            # deg/s
T_ALIGN = 3.0                           # 两段式对准的经验值（运动层实测 6.2 s，含末段逼近）
T_EXIT = 0.8
PUSH_LEN_DEFAULT = 760.0
PUSH_MARGIN = 20.0                      # 推过门线再多推 20 mm
APPROACH_BACK = 200.0                   # 推板在棋子 +x 侧 200 mm 起推


def _tri(v: float) -> float:
    """梯形速度曲线的耗时（加速 + 匀速 + 减速）。"""
    if v <= 0:
        return 0.0
    d_acc = v * v / (2 * A_MAX)
    return 2 * v / A_MAX + max(0.0, (v * 0 - 0)) if False else 2 * v / A_MAX + 0.0


def travel_time(dist_mm: float, v_mm_s: float = V_CRUISE) -> float:
    """加速—匀速—减速走完 dist 的耗时（秒）。"""
    if dist_mm <= 0:
        return 0.0
    d_acc = v_mm_s * v_mm_s / (2.0 * A_MAX)   # 单段加速距离
    if dist_mm <= 2 * d_acc:
        v_peak = math.sqrt(dist_mm * A_MAX)
        return 2 * v_peak / A_MAX
    return 2 * v_mm_s / A_MAX + (dist_mm - 2 * d_acc) / v_mm_s


# ----------------------------------------------------------------- 簇
@dataclass
class Cluster:
    pieces: List[BoardPiece]
    value: int
    cx: float
    cy: float
    span_lat: float                      # 横向（y）跨度
    span_dep: float                      # 纵向（x）跨度

    @property
    def n(self) -> int:
        return len(self.pieces)

    def __str__(self) -> str:            # 日志里好读
        ids = ",".join(str(p.piece_id) for p in self.pieces)
        return f"<簇 {self.n} 枚 值{self.value} @({self.cx:.0f},{self.cy:.0f}) ids={ids}>"


def _piece_xy(p: BoardPiece):
    for attr in ("target_x_mm", "x_mm", "x"):
        if hasattr(p, attr):
            x = getattr(p, attr)
            for attr2 in ("target_y_mm", "y_mm", "y"):
                if hasattr(p, attr2):
                    return float(x), float(getattr(p, attr2))
    raise AttributeError("Piece 上找不到坐标字段")


def _piece_value(p: BoardPiece) -> int:
    v = getattr(p, "score", None)
    if v is None:
        v = getattr(p, "value", 0)
    return int(v)


def enumerate_clusters(pieces: Sequence[BoardPiece], *, max_n: int = MAX_CLUSTER,
                       lat: float = CLUSTER_LAT, dep: float = CLUSTER_DEP,
                       limit: int = 6) -> List[Cluster]:
    """贪心枚举：按分值降序撒种子，每个种子向外收同向邻子。

    约束只有两条：横向跨度 ≤ lat（201 mm）、纵向分散 ≤ dep（220 mm）。
    这也是「三枚并排能带走、四枚要 268 mm 没余量」的直接翻译。
    """
    pts = [(p, *_piece_xy(p)) for p in pieces]
    pts.sort(key=lambda t: (-_piece_value(t[0]), t[2]))
    used: set[int] = set()
    out: List[Cluster] = []

    for seed, sx, sy in pts:
        if seed.piece_id in used:
            continue
        group = [(seed, sx, sy)]
        used.add(seed.piece_id)
        # 候选按「离种子近」排序，收满 max_n 或没有可用子就停
        cand = sorted((t for t in pts if t[0].piece_id not in used),
                      key=lambda t: math.hypot(t[1] - sx, t[2] - sy))
        for p, px, py in cand:
            if len(group) >= max_n:
                break
            ys = [g[2] for g in group] + [py]
            xs = [g[1] for g in group] + [px]
            if max(ys) - min(ys) > lat or max(xs) - min(xs) > dep:
                continue
            group.append((p, px, py))
            used.add(p.piece_id)

        cx = sum(g[1] for g in group) / len(group)
        cy = sum(g[2] for g in group) / len(group)
        out.append(Cluster(
            pieces=[g[0] for g in group],
            value=sum(_piece_value(g[0]) for g in group),
            cx=cx, cy=cy,
            span_lat=max(g[2] for g in group) - min(g[2] for g in group),
            span_dep=max(g[1] for g in group) - min(g[1] for g in group),
        ))
        if len(out) >= limit:
            break
    return out


# ----------------------------------------------------------------- 打分
@dataclass
class RateCfg:
    v_cruise: float = V_CRUISE
    v_push: float = V_PUSH
    t_align: float = T_ALIGN
    t_exit: float = T_EXIT
    travel_weight: float = 1.0
    push_len: float = PUSH_LEN_DEFAULT


@dataclass
class Rated:
    action: str                          # "push" | "raid"
    cluster: Optional[Cluster] = None
    piece: Optional[BoardPiece] = None
    value: int = 0
    t_travel: float = 0.0
    t_push: float = 0.0
    t_total: float = 0.0
    score: float = 0.0                   # 分/秒
    approach: tuple[float, float] = (0.0, 0.0)
    yaw_deg: float = 180.0


def _approach_of(cx: float, cy: float, back: float = APPROACH_BACK):
    """起推位：在簇的 +x 侧，朝 −x 推（本方门区在左边）。"""
    return (min(cx + back, FIELD_W - 60.0), cy)


def rate_cluster(c: Cluster, pose, cfg: RateCfg = RateCfg()) -> Rated:
    ax, ay = _approach_of(c.cx, c.cy)
    d = math.hypot(ax - pose.x_mm, ay - pose.y_mm)
    t_travel = travel_time(d, cfg.v_cruise) * cfg.travel_weight
    # 推的距离：从簇心推到门区中线上再多 20 mm
    push_len = max(80.0, (c.cx - GOAL_W / 2.0) + PUSH_MARGIN)
    t_push = push_len / cfg.v_push
    t_total = t_travel + cfg.t_align + t_push + cfg.t_exit
    return Rated(action="push", cluster=c, value=c.value, t_travel=t_travel,
                 t_push=t_push, t_total=t_total, score=c.value / max(t_total, 1e-6),
                 approach=(ax, ay), yaw_deg=180.0)


def rate_raid(piece: BoardPiece, pose, cfg: RateCfg = RateCfg()) -> Rated:
    px, py = _piece_xy(piece)
    ax, ay = _approach_of(px, py)
    d = math.hypot(ax - pose.x_mm, ay - pose.y_mm)
    t_travel = travel_time(d, cfg.v_cruise) * cfg.travel_weight
    push_len = max(80.0, (FIELD_W - GOAL_W) - px + PUSH_MARGIN)
    t_push = push_len / cfg.v_push
    t_total = t_travel + cfg.t_align + t_push + cfg.t_exit
    return Rated(action="raid", piece=piece, value=_piece_value(piece),
                 t_travel=t_travel, t_push=t_push, t_total=t_total,
                 score=_piece_value(piece) / max(t_total, 1e-6),
                 approach=(ax, ay), yaw_deg=180.0)


# ----------------------------------------------------------------- 仲裁
@dataclass
class ArbiterCfg:
    raid_window_s: float = 25.0          # 剩余时间少于这个才拔分（对应 t ≥ 95 s）
    raid_min_value: int = 5              # 只拔 ≥5 分的子
    block_threshold: int = 3             # 对方门口压几枚就提前拔
    max_steps_move: float = 900.0        # 单步 MOVE 上限（mm）
    push_len: float = PUSH_LEN_DEFAULT


class Arbiter:
    def __init__(self, cfg: ArbiterCfg | None = None, rate_cfg: RateCfg | None = None,
                 my_side: int = 0):
        self.cfg = cfg or ArbiterCfg()
        self.rate_cfg = rate_cfg or RateCfg()
        self.my_side = my_side

    # ---- 分支判断 -------------------------------------------------------
    def decide(self, board, pose, t_left: float):
        """返回 (Rated|None, 原因)。坐标判据全用 x：我方门区在左，对方在右。"""
        alive = board.alive()
        mine = [p for p in alive
                if int(getattr(p, "side", 0)) == self.my_side and p.x_mm > GOAL_W]
        in_opp_goal = [p for p in alive if p.x_mm > FIELD_W - GOAL_W]

        # 例外：对方门口堆了三枚以上，提前拔一次（否则越积越多）
        high = [p for p in in_opp_goal if _piece_value(p) >= self.cfg.raid_min_value]
        early = len(in_opp_goal) >= self.cfg.block_threshold and bool(high)

        if t_left <= self.cfg.raid_window_s or early:
            if high:
                best = max(high, key=lambda p: _piece_value(p))
                if early and t_left > self.cfg.raid_window_s:
                    why = "提前拔分（对方门口堆叠）"
                else:
                    why = "收尾：拔对方门内最高值"
                return rate_raid(best, pose, self.rate_cfg), why
            if t_left <= self.cfg.raid_window_s:
                return None, "收尾：对方门区没有可拔的子，改为补推"

        clusters = enumerate_clusters(mine)
        if not clusters:
            return None, "场上没有可推的己方子"
        best = max(clusters, key=lambda c: (c.value / max(1.0, c.n), c.value))
        return rate_cluster(best, pose, self.rate_cfg), f"推簇 {best}"

    # ---- 出计划 ---------------------------------------------------------
    def plan(self, board, pose, t_left: float, task_id: int = 0) -> Optional[MotionPlan]:
        rated, reason = self.decide(board, pose, t_left)
        if rated is None:
            return MotionPlan(task_id=task_id, steps=[
                MotionStep(ActionType.WAIT, note=reason[:40]),
            ], target=None, requires_vision_verify=False)

        target_piece = rated.cluster.pieces[0] if rated.cluster else rated.piece
        target = TargetInfo(
            piece_id=getattr(target_piece, "piece_id", 0),
            class_id=getattr(target_piece, "class_id", 0),
            target_x_mm=rated.approach[0],
            target_y_mm=rated.approach[1],
            confidence=float(getattr(target_piece, "confidence", 1.0)),
        )

        steps: List[MotionStep] = []
        # 1) 转向起推位
        dx = rated.approach[0] - pose.x_mm
        dy = rated.approach[1] - pose.y_mm
        dist = math.hypot(dx, dy)
        bearing = math.degrees(math.atan2(dy, dx))
        d_yaw = _wrap(bearing - pose.yaw_deg)
        if abs(d_yaw) > 2.0:
            steps.append(MotionStep(ActionType.ROTATE, angle_deg=d_yaw,
                                    speed_mm_s=0.0, note="转向起推位"))
        # 2) 分段直行（限幅，便于上层插超时）
        left = dist
        while left > 1.0:
            seg = min(left, self.cfg.max_steps_move)
            steps.append(MotionStep(ActionType.MOVE, distance_mm=seg,
                                    speed_mm_s=V_CRUISE, note="接近簇"))
            left -= seg
        # 3) 摆正到推方向（−x）
        d_yaw2 = _wrap(rated.yaw_deg - bearing)
        if abs(d_yaw2) > 1.0:
            steps.append(MotionStep(ActionType.ROTATE, angle_deg=d_yaw2, note="对准推方向"))
        # 4) 推
        push_len = (rated.cluster.cx - GOAL_W / 2.0 + PUSH_MARGIN) if rated.cluster \
            else (FIELD_W - GOAL_W - _piece_xy(rated.piece)[0] + PUSH_MARGIN)
        steps.append(MotionStep(ActionType.PUSH, distance_mm=max(80.0, push_len),
                                speed_mm_s=V_PUSH, note=reason[:40]))
        # 5) 退开，给下一趟留空间
        steps.append(MotionStep(ActionType.MOVE, distance_mm=-APPROACH_BACK,
                                speed_mm_s=V_CRUISE, note="退 200 mm"))
        return MotionPlan(task_id=task_id, steps=steps, target=target,
                          requires_vision_verify=True)


def _wrap(a: float) -> float:
    while a > 180.0:
        a -= 360.0
    while a < -180.0:
        a += 360.0
    return a
