"""计分模型（PDF p.4，务必按规则写，不要按足球直觉写）。

规则要点：
  * 只有"己方棋子停在**己方**球门区内"才计分（红队进红门，白队进白门）；
  * 对方可以把已进区的棋子推出去，推出后不计分；
  * 终场静止位置为准；压线、部分越界、叠在上层都不计分；
  * 分值：帅/将 10、车 5、马 3、炮 3、相/象 2、仕/士 2、兵/卒 1，每方 45 分。
"""

from __future__ import annotations

import math
from dataclasses import dataclass

from pieces import BoardPiece, BoardSnapshot, PieceSide, RegionState

MAX_SCORE_PER_SIDE = 45   # 每方 16 枚合计 45 分（PDF 附件1）


@dataclass
class Situation:
    self_score: int          # 已在己方球门内的己方棋子得分
    enemy_score: int         # 已在对方球门内的对方棋子（= 对方得分）
    self_at_risk: int        # 己方已入区、但敌人靠近且可能被推出的分值
    candidates: list[BoardPiece]


def classify_region(p: BoardPiece, self_side: PieceSide) -> RegionState:
    """in_goal 是**绝对**区域（相对我方而言），由几何判定直接填入：

        INSIDE_SELF_GOAL  在己方球门区里
        INSIDE_ENEMY_GOAL 在对方球门区里

    这里不做左右翻转 —— 翻转一次就会把"己方棋子进己方球门"算成对方得分。
    """
    return p.in_goal if p.in_goal is not None else RegionState.OUTSIDE


def evaluate(snap: BoardSnapshot, self_side: PieceSide, enemy_xy: tuple[float, float] | None = None) -> Situation:
    self_score = enemy_score = at_risk = 0
    candidates: list[BoardPiece] = []

    for p in snap.alive():
        region = classify_region(p, self_side)
        if p.side == self_side:
            if region == RegionState.INSIDE_SELF_GOAL:
                self_score += p.score
            else:
                candidates.append(p)
        else:
            if region == RegionState.INSIDE_ENEMY_GOAL:
                enemy_score += p.score
            elif region == RegionState.INSIDE_SELF_GOAL:
                # 对方的棋子跑到我方球门区：不计分，但会挡路
                candidates.append(p)

    if enemy_xy is not None:
        for p in snap.alive():
            if p.side != self_side:
                continue
            if classify_region(p, self_side) != RegionState.INSIDE_SELF_GOAL:
                continue
            d = math.hypot(p.x_mm - enemy_xy[0], p.y_mm - enemy_xy[1])
            if d < 400:  # 对方车 400 mm 内，视为可能被推出
                at_risk += p.score

    return Situation(self_score, enemy_score, at_risk, candidates)


def time_factor(remaining_s: float) -> float:
    """剩余时间越少，越该赌高分棋子。"""
    if remaining_s > 80:
        return 1.0
    if remaining_s > 40:
        return 1.25
    return 1.5


def target_value(p: BoardPiece, situation: Situation, remaining_s: float) -> float:
    """一枚棋子的期望收益：分值 × 时间权重 ÷ 距离代价。"""
    base = p.score * time_factor(remaining_s)
    if p.ptype.name == "GENERAL":
        base *= 1.2  # 帅/将同时是最贵与最容易被对手盯上的
    return base
