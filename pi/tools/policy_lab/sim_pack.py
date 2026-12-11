# -*- coding: utf-8 -*-
"""块模型：一趟最多带走一簇（≤3 枚并排），用「簇」而不是「枚」做候选。

和 dec/sim.py 的区别只有一处 —— 一次结算 k 枚棋子，而不是 1 枚。
其余物理（成败、对手队列、视觉噪声）完全复用，保证两版可比。

簇的几何定义（对应推板 280 mm、棋子 ⌀67 mm）：
    横向（推方向的垂直方向）跨度 ≤ 134 mm ×2 = 268 mm  < 280 mm 板宽
    纵向（推方向）分散 ≤ 220 mm                         够一板扫过去
"""
from __future__ import annotations

import math
import random
from typing import List, Optional, Tuple

from .core import FIELD_H, FIELD_W, Action, Piece
from .sim import DT, P_SUCCESS, Sim, T_END

PLATE_W = 280.0          # 推板宽
BAND_HALF = 134.0        # 半板宽（268/2，留 6 mm 余量）
ROW_DX = 220.0           # 同一簇内允许的纵向分散
MAX_TAKE = 3             # 一趟最多三枚
T_ALIGN_EXTRA = 1.2      # 每多一枚多花的对准时间（s）
P_EACH = 0.93            # 簇内单枚被完整带走的概率（对准 11 mm 时的实测余量）


class PackSim(Sim):
    """一趟一簇的仿真。policy 只影响 brain 的老路径，这里不走 brain。"""

    def __init__(self, seed: int, opp_cluster: bool = True, **kw):
        super().__init__(seed, **kw)
        self.opp_cluster = opp_cluster
        self.takes: List[int] = []       # 每趟实际带走几枚
        self.gathers = 0

    # ---------------------------------------------------------------- 选簇
    def _clusters(self, team: int = 0):
        """枚举候选簇：以每枚子为锚点，找纵向 ≤220、横向 ≤268 的邻居。"""
        mine = [p for p in self.w.pieces
                if p.team == team and not self.w.field.in_own_goal(p.xy)]
        out = []
        for a in mine:
            band = [p for p in mine
                    if abs(p.xy[0] - a.xy[0]) <= ROW_DX
                    and abs(p.xy[1] - a.xy[1]) <= 2 * BAND_HALF]
            # 横向按 y 聚：取离锚点最近的三枚（并排）
            band.sort(key=lambda p: abs(p.xy[1] - a.xy[1]))
            take = band[:MAX_TAKE]
            y0 = min(p.xy[1] for p in take)
            y1 = max(p.xy[1] for p in take)
            if y1 - y0 > 2 * BAND_HALF:      # 太散，退化成单枚
                take = [a]
            out.append(take)
        # 去重（同一集合只留一次）
        seen, uniq = set(), []
        for c in out:
            key = tuple(sorted(p.pid for p in c))
            if key in seen:
                continue
            seen.add(key)
            uniq.append(c)
        return uniq

    def _score(self, take: List[Piece]) -> Tuple[float, float, float, float]:
        """返回 (rate, value, cost, push_len)。cost 单位 s。"""
        w = self.w
        xs = [p.xy[0] for p in take]
        ys = [p.xy[1] for p in take]
        push_len = max(xs) - (0.0 + 60.0)          # 推到门区左侧即可，门区在 x<400
        push_len = max(push_len, 120.0)
        approach = (max(xs) + 120.0, sum(ys) / len(ys))
        d = math.hypot(approach[0] - w.me.pose.x, approach[1] - w.me.pose.y)
        cost = 3.0 + d / 600.0 + T_ALIGN_EXTRA * (len(take) - 1) + push_len / 150.0
        value = sum(p.value for p in take)
        return value / cost, value, cost, push_len

    def _pick(self):
        best = None
        for take in self._clusters():
            rate, value, cost, plen = self._score(take)
            if best is None or rate > best[0]:
                best = (rate, take, value, cost, plen)
        if best is None:
            return None
        rate, take, value, cost, plen = best
        xs = [p.xy[0] for p in take]
        ys = [p.xy[1] for p in take]
        a = Action(kind="own_push", pid=take[0].pid,
                   approach=(max(xs) + 120.0, sum(ys) / len(ys)),
                   push_dir=(-1.0, 0.0), push_len=plen,
                   est_time=cost, delta=value, rate=rate)
        return a, take

    # ---------------------------------------------------------------- 结算
    def _deliver(self, take: List[Piece], ok: bool):
        w = self.w
        if not ok:
            for p in take:                      # 打滑：整体推进一半
                p.xy = (p.xy[0] - 0.5 * 300.0, p.xy[1])
            return 0
        moved = 0
        for p in take:
            if self.rng_push.random() <= P_EACH:      # 单枚是否被完整带走
                p.xy = (110.0 + self.rng_push.uniform(0, 90),
                        w.field.own_goal_center()[1] + self.rng_push.uniform(-110, 110))
                w.field.clamp(p.xy, 40.0)
                if w.field.in_own_goal(p.xy):
                    w.my_score += p.value
                    moved += 1
        return moved


    def _opp_tick(self):
        """对手也按"一趟最多三枚"走，否则对比不公平。"""
        if not self.opp_cluster:
            return super()._opp_tick()
        self.opp_timer -= DT
        if self.opp_timer > 0:
            return
        self.opp_timer = self.rng_opp.uniform(13.0, 18.0)
        batch, vals = [], []
        while self.opp_queue and len(batch) < MAX_TAKE:
            pc = self.opp_queue.pop(0)
            if self.field.in_opp_goal(pc.xy):
                continue
            batch.append(pc)
            vals.append(pc.value)
        if not batch:
            return
        got = sum(v for v in vals if self.rng_opp.random() < 0.85)
        self.w.opp_score += got
        self.w.opp.pose.x = max(batch[0].xy[0] + 100, 60.0)
        self.w.opp.pose.y = batch[0].xy[1]

    # ---------------------------------------------------------------- 主循环
    def run(self):
        w = self.w
        aborts = 0
        while w.t < T_END - 1e-6:
            self._vision_noise()
            if self.pending is None:
                pick = self._pick()
                if pick is not None:
                    a, take = pick
                    sigma = 0.22 * self.noise
                    dur = a.est_time * math.exp(self.rng_push.gauss(0, sigma))
                    dur = min(dur, 28.0)
                    ok = (self.rng_push.random() < P_SUCCESS["own_push"])
                    self.pending = (a, w.t + dur, ok)
                    self.pending_take = take
            if self.pending is not None:
                a, t_fin, ok = self.pending
                if w.t + DT >= t_fin:
                    w.t = t_fin
                    self.pending = None
                    moved = self._deliver(self.pending_take, ok)
                    self.takes.append(moved)
                    if not ok:
                        aborts += 1
                    w.me.pose.x = a.approach[0]
                    w.me.pose.y = a.approach[1]
                else:
                    w.t += DT
            else:
                w.t += DT
            self._opp_tick()
        return w.my_score, w.opp_score, len(self.takes), aborts, self.takes
