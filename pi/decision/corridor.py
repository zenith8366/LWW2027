# -*- coding: utf-8 -*-
"""车道模型（swath）：把「推哪一簇」换成「推哪一条 290 mm 宽的走廊」。

为什么换：推板 290、棋子 ⌀67 —— 一条走廊的宽度就是推板的宽度。
一次 −x 行程里，走廊内的**所有**棋子都会被带走，不只是起点那一簇。
仿真的旧模型按「簇」算，每趟 2.2 枚；按走廊算，一条 1.2 m 的走廊能收 3–5 枚。

为什么不用「正面越过去、背面推回」：
  前板固定且前缘只离地 12 mm，**正面穿过堆放区一定会顶着子走**（已确认）。
  所以"用后板推"只有在**侧向净空 ≥174 mm 的空车道**里才成立：
  车要先绕到子的 +x 侧，这段转场不能碰到任何子。
  密集堆放区里没有这种空道 → 后板只在场地稀疏时、或收尾补推时用。

三条几何常数（全部来自 board.yaml / 规则）：
  推板半宽 140  |  棋子半径 33.5  |  净空 = 140 + 33.5 = 173.5
"""

from __future__ import annotations

import math
from dataclasses import dataclass, field
from typing import Iterable, List, Sequence

BAND_HALF = 145.0          # 推板半宽（290/2，实测）
PIECE_R = 33.5             # 棋子半径（67/2）
CLEAR = BAND_HALF + PIECE_R  # 178.5：子心到走廊中心线超过这个值就兜不住


@dataclass(frozen=True)
class SwathCfg:
    """一条走廊的成本模型。默认值都来自 strategy.yaml / board.yaml。"""

    push_speed: float = 120.0        # 推棋速度 mm/s
    cruise_speed: float = 600.0      # 转场速度 mm/s
    goal_stop_x: float = -1156.0     # 车心停在这里时，子已整体入区
    car_half_w: float = 130.0        # 车宽一半（260/2）
    car_half_len: float = 150.0      # 车长一半（300/2，已到规则上限）
    turn_penalty_s: float = 2.5      # 需要掉一次头的时间成本
    start_slack: float = 20.0        # 起点再往外留一点，别贴着子起步
    max_stroke_mm: float = 1600.0    # 一条走廊最长推多远（再长会散）

    @property
    def clear(self) -> float:
        return BAND_HALF + PIECE_R


@dataclass
class Swath:
    """一条候选走廊。value 是沿途会被带走的分值和。"""

    y0: float
    x_start: float
    x_end: float
    piece_ids: List[int] = field(default_factory=list)
    value: int = 0
    t_stroke: float = 0.0
    t_approach: float = 0.0
    feasible: bool = True
    note: str = ""

    @property
    def t_total(self) -> float:
        return self.t_stroke + self.t_approach

    @property
    def score(self) -> float:
        """分/秒。0 分或 0 时间的走廊直接判 0，避免除零把排序搞乱。"""
        if self.value <= 0 or self.t_total <= 0:
            return 0.0
        return self.value / self.t_total


# ---------------------------------------------------------------------------
# 工具
# ---------------------------------------------------------------------------
def _in_band(py: float, y0: float, clear: float) -> bool:
    return abs(py - y0) <= clear


def _already_scored(p) -> bool:
    """已经在门区里的子不再算收益（规则：整体入区才计分，但已经算过分了）。"""
    return getattr(p, "in_goal", False)


def _value_of(p) -> int:
    v = getattr(p, "value", None)
    if v is not None:
        return int(v)
    return int(getattr(p, "score", 0))


def lane_is_free(pieces: Iterable, y0: float, x_pose: float, x_start: float,
                 cfg: SwathCfg) -> tuple[bool, str]:
    """后板推之前要先把车挪到子的 +x 侧：这段转场车道必须没有子会被车体撞上。

    范围只看「起点→当前位姿」这一段（不含起点之外的子）：起点之外的子就是要推的那批，
    它们被推板碰到是应该的，不算"挡路"。撞上它们的是车体（260 宽），所以判据用
    「车半宽 + 子半径」= 163.5，比推板净空 173.5 略小一点更稳妥。
    """
    limit = cfg.car_half_w + PIECE_R
    lo, hi = sorted((x_start + 1.0, x_pose))
    for p in pieces:
        px, py = p.x_mm, p.y_mm
        if lo - 1.0 < px <= hi + CLEAR and abs(py - y0) <= limit:
            return False, f"转场车道被 #{getattr(p, 'piece_id', '?')} 挡住"
    return True, ""


# ---------------------------------------------------------------------------
# 枚举
# ---------------------------------------------------------------------------
def enumerate_swaths(pieces: Sequence, pose, cfg: SwathCfg | None = None,
                     *, y_step: float = 30.0, include_rear: bool = True) -> List[Swath]:
    """把盘面拆成若干条候选走廊，按 score 降序返回。

    y0 的候选不是「每 30 mm 都试」那么傻：只从**棋子的 y** 起，再向两侧各偏移半个/一个
    推板宽。理由：走廊中心压在子心上时收益最大，偏移是为了「一条走廊顺带兜住两簇」。
    """
    cfg = cfg or SwathCfg()
    own = [p for p in pieces if getattr(p, "side", 0) == 0 and not _already_scored(p)]
    if not own:
        return []

    ys = sorted({round(p.y_mm, 1) for p in own})
    cands: set[float] = set()
    for y in ys:
        cands.add(round(y, 1))
        cands.add(round(y + BAND_HALF, 1))
        cands.add(round(y - BAND_HALF, 1))
    # 粗采样兜底：避免只有两簇时漏掉"夹在两簇中间"的走廊
    for k in range(-6, 7):
        cands.add(round(k * y_step * 2, 1))

    out: List[Swath] = []
    for y0 in sorted(cands):
        band = [p for p in own if _in_band(p.y_mm, y0, cfg.clear)]
        if not band:
            continue
        x_start = max(p.x_mm for p in band) + cfg.car_half_len + 15.0 + cfg.start_slack
        x_end = cfg.goal_stop_x
        stroke = x_start - x_end
        if stroke < 60.0:                      # 子已经贴着门，没什么可推的
            continue
        if stroke > cfg.max_stroke_mm:         # 太长会散：先试"只推近的那一段"
            capped_start = x_end + cfg.max_stroke_mm
            capped = [p for p in band if p.x_mm <= capped_start]
            if capped:
                x_start, band = capped_start, capped
                stroke = x_start - x_end
                note = "已截断到一段能推完的长度"
            else:
                # 最近的子也在上限之外：整段推不完，但也不能"没候选"。
                # 交给上层的 10 s 超时去否掉，而不是在这里悄悄丢掉。
                note = "超长，需要两段"
        else:
            note = ""
        sw = Swath(y0=y0, x_start=x_start, x_end=x_end,
                   piece_ids=[getattr(p, "piece_id", -1) for p in band],
                   value=sum(_value_of(p) for p in band),
                   t_stroke=stroke / max(cfg.push_speed, 1.0),
                   note=note)
        # 转场：先到起点，再从起点推回来
        d = math.hypot(pose.x_mm - x_start, pose.y_mm - y0)
        sw.t_approach = d / max(cfg.cruise_speed, 1.0)
        if include_rear:
            ok, why = lane_is_free(pieces, y0, pose.x_mm, x_start, cfg)
            sw.feasible = ok
            if why:
                sw.note = f"{sw.note}；{why}" if sw.note else why
        out.append(sw)

    # 同一个 y0 会因候选生成方式重复，按 (y0, x_start) 去重
    uniq: dict[tuple, Swath] = {}
    for s in out:
        uniq[(round(s.y0, 1), round(s.x_start, 1))] = s
    return sorted(uniq.values(), key=lambda s: (-s.score, s.t_total))


# ---------------------------------------------------------------------------
# 一条走廊变成「怎么做」
# ---------------------------------------------------------------------------
def approach(sw: Swath, pose) -> tuple[float, float]:
    """车心要从 pose 走到 (x_start, y0)：返回 (dx, dy)，单位 mm。

    这里只给向量，不生成 MotionStep —— 顺序、超时、重试归 motion 层管，
    决策层不该知道"先转还是先走"。
    """
    return (sw.x_start - pose.x_mm, sw.y0 - pose.y_mm)


def stroke_length(sw: Swath) -> float:
    """正数表示朝 −x 推多远（固件里用负距离表示方向）。"""
    return abs(sw.x_start - sw.x_end)
