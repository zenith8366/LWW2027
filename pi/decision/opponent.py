# -*- coding: utf-8 -*-
"""对手项：只做两件事——给我们的候选打折，和一个"低权重"的占位动作。

为什么权重必须低：
  * 挡路要花我们的时间，而我们的主要得分手段是推子；
  * 撞车是**严重违规**，可能直接判负，所以这里的动作只允许"停在线外"，不允许去撞；
  * 挡摄像头不单独设动作——车身 300 mm 高正好挡视线，是"顺带的副产品"，专门去做就是
    把自己送到对手镜头前 300 mm，风险远大于收益。

净差口径：对手少 1 分 == 我方多 1 分。所以对手项永远进"净差 ÷ 时间"，不进"我方得分"。
"""

from __future__ import annotations

import math
from dataclasses import dataclass, replace
from typing import List, Optional, Sequence

from .corridor import Swath

# 场地常量（与 corridor / geometry 保持一致）
FIELD_W = 3000.0
SAFE_STANDOFF = 220.0     # 占位时与对手保持的最小车心距（车长 300/2 + 余量）
BLOCK_HOLD_S = 2.0        # 占位停多久（再久就是浪费自己的分）
MIN_TIME_LEFT_S = 40.0    # 剩余时间门槛：低于这个不值得做任何反制


@dataclass(frozen=True)
class OppCfg:
    speed_est_mm_s: float = 250.0      # 对手巡航速度的估计（保守取慢，宁可高估它）
    capture_reach_mm: float = 520.0    # 对手"够得着"的距离：车半长 150 + 板 145 + 余量
    conflict_w: float = 0.35           # 抢子风险折扣权重（低）
    block_w: float = 0.25              # 占位动作在总排序里的权重（低）
    ahead_s: float = 1.5               # 我们比对手快多少秒才算"稳吃"


@dataclass(frozen=True)
class BlockAction:
    """一次"挡路线"占位：停在对手到目标子的连线侧前方，不接触。"""
    x: float
    y: float
    hold_s: float
    value: float          # 预估净收益（分）
    t_total: float        # 我们的往返 + 停留
    note: str

    @property
    def score(self) -> float:
        return self.value / max(self.t_total, 0.1)


def t_to(pose_xy, x: float, y: float, speed: float) -> float:
    return math.hypot(pose_xy[0] - x, pose_xy[1] - y) / max(speed, 1.0)


def conflict_prob(sw: Swath, pose_xy, opp_xy, cfg: OppCfg) -> float:
    """对手会不会比我们先到这条走廊的起点。

    只比"到起点"的距离而不比整条路径——因为谁先摸到起始那枚子，谁就拿走这一趟。
    """
    if opp_xy is None:
        return 0.0
    t_me = t_to(pose_xy, sw.x_start, sw.y0, 250.0)
    t_op = t_to(opp_xy, sw.x_start, sw.y0, cfg.speed_est_mm_s)
    if t_op <= t_me - cfg.ahead_s:
        return 0.85                      # 它明显更快：这趟大概率白跑
    if t_op <= t_me + cfg.ahead_s:
        return 0.45                      # 五五开：打点折
    return 0.0


def apply_opponent(sws: Sequence[Swath], pose_xy, opp_xy, cfg: OppCfg) -> List[Swath]:
    """把抢子风险折进 value（score 是 value/t_total 的属性），重排。"""
    if opp_xy is None:
        return list(sws)
    out: List[Swath] = []
    for sw in sws:
        p = conflict_prob(sw, pose_xy, opp_xy, cfg)
        if p <= 0.0:
            out.append(sw)
            continue
        damp = 1.0 - cfg.conflict_w * p
        note = f"{sw.note}|对手抢子 p={p:.2f} 打折 {1 - damp:.0%}".strip("|")
        out.append(replace(sw, value=sw.value * damp, note=note))
    out.sort(key=lambda s: s.score, reverse=True)
    return out


def block_candidate(pose_xy, opp_xy, opp_goal_xy, opp_value_at_stake: float,
                    cfg: OppCfg, time_left_s: float,
                    next_swath_score: float, median_score: float) -> Optional[BlockAction]:
    """要不要去挡一次。四个门槛全过才返回动作，否则 None。

    门槛：① 还有时间 ② 对手确实在往高值子走（价值够）③ 我们这趟本来就不值钱
          ④ 挡完之后对手的损失 > 我们的机会成本（用权重 block_w 计）
    """
    if opp_xy is None or opp_goal_xy is None:
        return None
    if time_left_s < MIN_TIME_LEFT_S:
        return None
    if opp_value_at_stake < 5.0:
        return None                       # 只挡帅/车这种，别为兵去挡
    if next_swath_score > median_score:
        return None                       # 自己有好趟子就别去干扰

    # 占位点：对手→目标连线的前方 SAFE_STANDOFF 处，且不压到目标子上
    ox, oy = opp_xy
    gx, gy = opp_goal_xy
    vx, vy = gx - ox, gy - oy
    n = math.hypot(vx, vy) or 1.0
    px, py = ox + vx / n * SAFE_STANDOFF, oy + vy / n * SAFE_STANDOFF

    t_go = t_to(pose_xy, px, py, 250.0)
    t_total = t_go + BLOCK_HOLD_S + t_go * 0.5          # 回程只算半趟（就近接活）
    lost = opp_value_at_stake * 0.6                      # 只当六成把握让它少推一枚
    value = lost * cfg.block_w
    if value <= 0.0:
        return None
    return BlockAction(px, py, BLOCK_HOLD_S, value, t_total,
                       note=f"挡 {opp_value_at_stake:.0f} 分子，净收益 {value:.1f}")
