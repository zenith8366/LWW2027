# -*- coding: utf-8 -*-
"""决策层核心数据模型 / 场地几何 / 运动时间模型。

单位统一：mm、s、rad。原点 = 场地左下角，x 向右，y 向上。
队伍：0 = 我方（红），1 = 对方（白）。
"""
from __future__ import annotations

import math
from dataclasses import dataclass, field, replace
from typing import List, Optional, Tuple

# ---------------------------------------------------------------- 场地常量
FIELD_W = 3000
FIELD_H = 2000
WALL_H = 300          # 2026-11-17 第一轮细则：挡板 80 -> 300 mm
GOAL_W = 400          # 球门区进深（沿 x）
GOAL_H = 600          # 球门区宽度（沿 y）
GOAL_X0_OWN, GOAL_X1_OWN = 0, GOAL_W
GOAL_X0_OPP, GOAL_X1_OPP = FIELD_W - GOAL_W, FIELD_W
GOAL_Y0, GOAL_Y1 = (FIELD_H - GOAL_H) // 2, (FIELD_H + GOAL_H) // 2

CAR_L, CAR_W = 290, 260   # 整车 290 x 260 x 290（限 300^3）
PUSH_BAR_W = 220          # 推板宽
PIECE_D = 67
PIECE_H = 17

# ---------------------------------------------------------------- 棋子分值
VALUES = {"帅": 10, "将": 10, "车": 5, "马": 3, "炮": 3,
          "相": 2, "象": 2, "仕": 2, "士": 2, "兵": 1, "卒": 1}
TEAM_NAME = {0: "红", 1: "白"}


# ---------------------------------------------------------------- 运动模型
@dataclass(frozen=True)
class MotionCfg:
    v_travel: float = 600.0     # mm/s 巡航
    v_push: float = 150.0       # mm/s 推棋
    omega: float = 2.0          # rad/s 原地转向
    retreat_time: float = 2.0   # s 一次撤退
    approach_gap: float = 90.0  # mm 推板前缘到棋子的准备距离


def wrap_pi(a: float) -> float:
    while a > math.pi:
        a -= 2 * math.pi
    while a < -math.pi:
        a += 2 * math.pi
    return a


def dist(a: Tuple[float, float], b: Tuple[float, float]) -> float:
    return math.hypot(a[0] - b[0], a[1] - b[1])


def travel_time(src: Tuple[float, float], dst: Tuple[float, float],
                heading: float = 0.0, cfg: MotionCfg = MotionCfg()) -> float:
    """走到 dst 的估计时间：直线 + 转向开销（不建模加减速）。"""
    d = dist(src, dst)
    theta = math.atan2(dst[1] - src[1], dst[0] - src[0])
    turn = abs(wrap_pi(theta - heading)) / cfg.omega
    return d / cfg.v_travel + turn


def push_time(along: float, cfg: MotionCfg = MotionCfg()) -> float:
    return along / cfg.v_push


# ---------------------------------------------------------------- 场地
class Field:
    def in_own_goal(self, p: Tuple[float, float]) -> bool:
        return GOAL_X0_OWN <= p[0] <= GOAL_X1_OWN and GOAL_Y0 <= p[1] <= GOAL_Y1

    def in_opp_goal(self, p: Tuple[float, float]) -> bool:
        return GOAL_X0_OPP <= p[0] <= GOAL_X1_OPP and GOAL_Y0 <= p[1] <= GOAL_Y1

    def own_goal_center(self) -> Tuple[float, float]:
        return (GOAL_W / 2, FIELD_H / 2)

    def opp_goal_center(self) -> Tuple[float, float]:
        return (FIELD_W - GOAL_W / 2, FIELD_H / 2)

    def clamp(self, p: Tuple[float, float], margin: float = PIECE_D / 2) -> Tuple[float, float]:
        return (min(max(p[0], margin), FIELD_W - margin),
                min(max(p[1], margin), FIELD_H - margin))

    def near_wall(self, p: Tuple[float, float], tol: float = 60.0) -> bool:
        return (p[0] <= tol or p[0] >= FIELD_W - tol or
                p[1] <= tol or p[1] >= FIELD_H - tol)

    def nearest_corner(self, p: Tuple[float, float]) -> Tuple[float, float]:
        xs = (PIECE_D / 2 + 6, FIELD_W - PIECE_D / 2 - 6)
        ys = (PIECE_D / 2 + 6, FIELD_H - PIECE_D / 2 - 6)
        return min(((x, y) for x in xs for y in ys), key=lambda q: dist(p, q))

    def near_own_goal(self, p: Tuple[float, float], r: float = 400.0) -> bool:
        return dist(p, self.own_goal_center()) <= r


# ---------------------------------------------------------------- 数据结构
@dataclass
class Piece:
    pid: int
    team: int
    name: str            # 帅/车/马/炮/相/仕/兵
    xy: Tuple[float, float]
    conf: float = 1.0
    lost: float = 0.0    # 连续未见时长（s）

    @property
    def value(self) -> int:
        return VALUES[self.name]

    @property
    def banked(self) -> bool:
        """是否已计入某一方得分（由 sim 每帧重算，这里只是占位）。"""
        return False


@dataclass
class Pose:
    x: float
    y: float
    theta: float = 0.0

    @property
    def xy(self) -> Tuple[float, float]:
        return (self.x, self.y)


@dataclass
class Car:
    team: int
    pose: Pose
    last_seen: float = 0.0


@dataclass
class World:
    t: float
    me: Car
    opp: Car
    pieces: List[Piece]
    field: Field = field(default_factory=Field)
    my_score: int = 0
    opp_score: int = 0
    frame_age: float = 0.0      # 距离上一次有效视觉帧的时间

    def by_id(self, pid: int) -> Optional[Piece]:
        for p in self.pieces:
            if p.pid == pid:
                return p
        return None

    def net(self) -> int:
        return self.my_score - self.opp_score


# ---------------------------------------------------------------- 动作
@dataclass
class Action:
    """一条动作原语级别的计划（下位机只认 GO_TO / PUSH_TO / BACK_OFF / WAIT / ABORT）。"""
    kind: str                  # own_push | sabotage | raid | harvest | hold
    pid: int                   # 目标棋子
    approach: Tuple[float, float]   # GO_TO 目标点（推板前缘准备位）
    push_dir: Tuple[float, float]   # PUSH_TO 方向（单位向量）
    push_len: float                 # PUSH_TO 距离（mm）
    est_time: float
    delta: float               # 期望分差（分）
    rate: float                # 分差/秒
    note: str = ""

    @property
    def primitive(self) -> str:
        return "PUSH_TO" if self.push_len > 0 else "GO_TO"
