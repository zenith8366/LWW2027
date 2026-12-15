# -*- coding: utf-8 -*-
"""统一动作空间：四种打法 + 一套权重 + 一条算进"路怎么走"的成本。

为什么不再按"簇"组织：簇只回答了"这一趟能带走几枚"，回答不了
"这一趟该不该改去干扰对手"。现在把可以做的四件事放进同一个账本：

    推自己的子  OWN_PUSH      Δ = +V_我           权重 1.00（主粮）
    拔对手的已入区子 RAID      Δ = +2·V_敌         权重 0.30→1.00（随剩余时间）
    推对手场内子 SABOTAGE      Δ = +0.5·V_敌       权重 0.45（对手多花一趟）
    挡对手的路  BLOCK          Δ = +0.6·V_敌·p     权重 0.25（最低，最贵）

所有 Δ 都是**净差**：对手少 1 分 == 我方多 1 分。
所有成本都走 `route_cost()`：它知道车长 300 的 pivot 扫掠、知道堆放区不能穿、
知道对手挡在路上要减速——**路线不免费，这才是选择的一部分**。
"""

from __future__ import annotations

import math
from dataclasses import dataclass
from enum import Enum
from typing import Optional, Tuple

# ---- 场地（场地系：我方门在 x≈0，对方门在 x≈3000）-------------------------
FIELD_W, FIELD_H = 3000.0, 2000.0
OWN_GOAL_X1 = 400.0          # 我方门区 x ∈ [0, 400]
OPP_GOAL_X0 = FIELD_W - 400.0
DROP = (1200.0, 700.0, 1800.0, 1300.0)   # 中央堆放区 600×600

# ---- 运动学（与 docs/03-软件通信/移动策略-四段式.md 一致）----------------
V_ROUTE = 250.0              # 转场巡航
V_PUSH = 135.0               # 推棋（290 板，实测上限边缘）
T_ALIGN = 3.0                # 两段式对准（motion 实测 6.2 s，此处取乐观值，靠规划约束压）
T_EXIT = 0.8
T_PIVOT = 1.2                # 一次 pivot-safe（含退到安全点）
PIVOT_CLEAR = 210.0          # 车角扫掠 198.5 → 安全点取 210
DETOUR = 1.15                # 直线距离的绕行系数（不可能走直线）
DROP_PENALTY_S = 1.5         # 穿堆放区的代价：一路蹭子、要减速
OPP_BLOCK_PENALTY_S = 0.8    # 对手横在路上：减速绕行


class Kind(Enum):
    OWN_PUSH = "own_push"
    RAID = "raid"
    CLEAR = "clear"          # 把我方门区里的对方子清出去：门被堵时才有意义
    BLOCK = "block"
    AVOID = "avoid"          # 主动脱离接触：撞车是严重违规，这一步是保险
    SABOTAGE = "sabotage"    # 扫参证明几乎不参与决策，保留但不推荐启用


@dataclass(frozen=True)
class Ctx:
    """一次决策的上下文：比分、时间、对手位姿。"""
    remaining_s: float
    my_score: int
    opp_score: int
    opp_xy: Optional[Tuple[float, float]] = None
    opp_pushing: bool = False          # 对手正在推（它刚起步/朝向它门）

    @property
    def diff(self) -> int:
        return self.my_score - self.opp_score


# ---------------------------------------------------------------------------
# 权重：不是一个常数表，而是"什么时候值得做"
# ---------------------------------------------------------------------------
@dataclass(frozen=True)
class Weights:
    own: float = 1.00
    raid_near_end: float = 1.00        # 剩余 < 25 s：拔分等于双倍
    raid_early: float = 0.30           # 早拔＝替对手省一趟，几乎没用
    clear: float = 0.70                # 清门：保自己下一趟能进门
    avoid: float = 0.50                # 避险：避免判罚，优先级低于得分但高于干扰
    sabotage_behind: float = 0.00      # 落后时不做，先自己得分
    sabotage_level: float = 0.45
    sabotage_ahead: float = 0.60       # 领先时更值得拖时间
    # BLOCK 实验结论：顺路挡与刻意挡都不划算（净差 −0.5~−1），默认关闭。
    block: float = 0.00

    def raid(self, ctx: Ctx) -> float:
        return self.raid_near_end if ctx.remaining_s <= 25.0 else self.raid_early

    def sabotage(self, ctx: Ctx) -> float:
        if ctx.diff < -5:
            return self.sabotage_behind
        return self.sabotage_ahead if ctx.diff >= 5 else self.sabotage_level

    def of(self, kind: Kind, ctx: Ctx) -> float:
        return {Kind.OWN_PUSH: lambda: self.own,
                Kind.RAID: lambda: self.raid(ctx),
                Kind.SABOTAGE: lambda: self.sabotage(ctx),
                Kind.BLOCK: lambda: self.block,
                Kind.CLEAR: lambda: self.clear,
                Kind.AVOID: lambda: self.avoid}[kind]()


# ---------------------------------------------------------------------------
# 路线成本
# ---------------------------------------------------------------------------
def _seg_hits_rect(x0, y0, x1, y1, rect) -> bool:
    """粗判：线段是否穿过矩形（按 20 段采样，够用且不会误伤）。"""
    rx0, ry0, rx1, ry1 = rect
    for i in range(21):
        t = i / 20.0
        x, y = x0 + (x1 - x0) * t, y0 + (y1 - y0) * t
        if rx0 <= x <= rx1 and ry0 <= y <= ry1:
            return True
    return False


def route_cost(pose_xy, target_xy, *, kind: Kind = Kind.OWN_PUSH,
               opp_xy: Optional[Tuple[float, float]] = None,
               pivots: int = 1) -> float:
    """到目标点要花多少秒。含绕行、pivot、穿堆放区、对手挡路。"""
    d = math.hypot(target_xy[0] - pose_xy[0], target_xy[1] - pose_xy[1])
    t = d * DETOUR / V_ROUTE
    t += pivots * T_PIVOT
    if _seg_hits_rect(pose_xy[0], pose_xy[1], target_xy[0], target_xy[1], DROP):
        t += DROP_PENALTY_S
    if opp_xy is not None:
        # 对手离我们的目标路径中点够近，就要减速绕行
        mx, my = (pose_xy[0] + target_xy[0]) / 2, (pose_xy[1] + target_xy[1]) / 2
        if math.hypot(mx - opp_xy[0], my - opp_xy[1]) < 400.0:
            t += OPP_BLOCK_PENALTY_S
    return t


# ---------------------------------------------------------------------------
# 动作与打分
# ---------------------------------------------------------------------------
@dataclass(frozen=True)
class Action:
    kind: Kind
    target_xy: Tuple[float, float]
    value_gain: float          # Δ净差（未乘权重）
    t_route: float
    t_exec: float              # 执行本身：推一段 / 停 2 s
    note: str = ""

    @property
    def t_total(self) -> float:
        return self.t_route + self.t_exec


def t_push_for(dist_mm: float, v: float = V_PUSH) -> float:
    """推 dist 需要多久（含对准与退出）。"""
    return T_ALIGN + max(dist_mm, 0.0) / v + T_EXIT


def make_own_push(pose_xy, piece_xy, value: float, *, opp_xy=None) -> Action:
    """推自己的子：Δ=+V，成本=路线 + 推一段。"""
    push_len = max(80.0, piece_xy[0] - OWN_GOAL_X1 / 2)
    return Action(Kind.OWN_PUSH, piece_xy, float(value),
                  route_cost(pose_xy, piece_xy, opp_xy=opp_xy),
                  t_push_for(push_len), note="推自己的子")


def make_raid(pose_xy, piece_xy, value: float, *, opp_xy=None) -> Action:
    """拔对手已入区的子：Δ=+2V（它掉分 + 还得再花一趟）。"""
    push_len = max(120.0, OPP_GOAL_X0 - piece_xy[0] + 20.0)
    return Action(Kind.RAID, piece_xy, 2.0 * float(value),
                  route_cost(pose_xy, piece_xy, opp_xy=opp_xy),
                  t_push_for(push_len), note="拔对手已入区的子")


def make_sabotage(pose_xy, piece_xy, value: float, *, opp_xy=None) -> Action:
    """把对手场内的子推到角落：Δ=+0.5V（它要么放弃，要么多花一趟）。"""
    return Action(Kind.SABOTAGE, piece_xy, 0.5 * float(value),
                  route_cost(pose_xy, piece_xy, opp_xy=opp_xy),
                  t_push_for(300.0), note="把对手的子推到角落")


def make_block(pose_xy, stand_xy, value_at_stake: float, *, opp_xy=None,
               hold_s: float = 2.0) -> Action:
    """挡路：停在对手到子连线的侧前方，Δ=0.6V（只当六成把握）。"""
    return Action(Kind.BLOCK, stand_xy, 0.6 * float(value_at_stake),
                  route_cost(pose_xy, stand_xy, kind=Kind.BLOCK, opp_xy=opp_xy),
                  hold_s, note="挡路占位（只停不碰）")


def make_clear(pose_xy, piece_xy, blocked_value: float, *, opp_xy=None) -> Action:
    """清自家门区：把堵在门口的对方子推出去。

    Δ 不是我得分，而是保住了下一趟——门被堵时，我们把子推到门口也进不去。
    所以 value 传的是**下一趟本来能拿到的分**乘 0.6（清出去未必一次成功）。
    """
    return Action(Kind.CLEAR, piece_xy, 0.6 * float(blocked_value),
                  route_cost(pose_xy, piece_xy, opp_xy=opp_xy),
                  t_push_for(420.0), note="清门（把对方子推出我方门区）")


def make_avoid(pose_xy, escape_xy, risk_points: float = 3.0) -> Action:
    """主动脱离：撞车=严重违规，可能直接判负。这一步只花 1.5 s。"""
    return Action(Kind.AVOID, escape_xy, float(risk_points),
                  route_cost(pose_xy, escape_xy, pivots=0),
                  1.5, note="避险脱离（让路，不接触）")


def score(a: Action, ctx: Ctx, w: Weights = Weights()) -> float:
    """净差 / 秒，乘类型权重。任何一个 0 分动作都不许排在正分动作前面。"""
    if a.t_total <= 0.1:
        return 0.0
    return w.of(a.kind, ctx) * a.value_gain / a.t_total


def rank(actions, ctx: Ctx, w: Weights = Weights()):
    return sorted(actions, key=lambda a: score(a, ctx, w), reverse=True)
