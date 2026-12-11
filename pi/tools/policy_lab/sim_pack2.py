# -*- coding: utf-8 -*-
"""块模型 v2：在「一趟一簇」之上，把破坏与封锁也变成候选。

与 v1（sim_pack.py）的差别：
  1. 对手得分后，棋子**真的落在它的门区里**（v1 只加分不动子，所以无处可拔）；
  2. 新增两个候选动作：拔分（把对方已得分的子推出门区）、封锁（把对方待推的子赶到墙角）；
  3. 选动作时三者同台竞价比值，用门槛控制「什么时候才值得跨场去干扰」。

用法：
    from dec.sim_pack2 import Pack2
    Pack2(seed=1, mode="push+raid", raid_gate=5).run()
"""
from __future__ import annotations

import math
from typing import List, Optional, Tuple

from .core import (FIELD_H, FIELD_W, GOAL_Y0, GOAL_Y1, PIECE_D, Piece)
from .sim import DT, P_SUCCESS, T_END
from .sim_pack import BAND_HALF, MAX_TAKE, P_EACH, PLATE_W, ROW_DX, PackSim, T_ALIGN_EXTRA

RAID_WASTE = 5.0        # 对方因被拔而多花一趟的折算分（5 分/趟的量级）
BLOCK_WASTE = 4.0       # 被赶去墙角，多走的距离折算


class Pack2(PackSim):
    def __init__(self, seed: int, mode: str = "push+raid+block",
                 raid_gate: float = 5.0, block_gate: float = 0.0,
                 raid_after: float = 0.0, gather_w: float = 0.8, **kw):
        super().__init__(seed, **kw)
        self.mode = mode
        self.raid_gate = raid_gate
        self.block_gate = block_gate
        self.raid_after = raid_after
        self.gather_w = gather_w
        self.n_raid = 0
        self.n_block = 0
        self.n_gather = 0
        self._raid_cd = 0.0

    # ---------------------------------------------------------------- 对手
    def _opp_tick(self):
        self.opp_timer -= DT
        if self.opp_timer > 0:
            return
        self.opp_timer = self.rng_opp.uniform(13.0, 18.0)
        batch = []
        while self.opp_queue and len(batch) < MAX_TAKE:
            pc = self.opp_queue.pop(0)
            if self.field.in_opp_goal(pc.xy):
                continue
            batch.append(pc)
        if not batch:
            return
        for pc in batch:
            if self.rng_opp.random() < 0.85:
                pc.xy = (FIELD_W - 350.0 + self.rng_opp.uniform(0, 250),
                         (GOAL_Y0 + GOAL_Y1) / 2 + self.rng_opp.uniform(-200, 200))
                self.w.opp_score += pc.value
        self.w.opp.pose.x = max(batch[0].xy[0] + 100, 60.0)
        self.w.opp.pose.y = batch[0].xy[1]

    # ---------------------------------------------------------------- 候选
    def _raid_cand(self):
        """拔分：把对方门区里的子顶出来。价值 = 它的分 + 对方白跑一趟。"""
        if self._raid_cd > 0 or "raid" not in self.mode or self.w.t < self.raid_after:
            return None
        scored = [p for p in self.w.pieces
                  if p.team == 1 and self.field.in_opp_goal(p.xy)]
        if not scored:
            return None
        total = sum(p.value for p in scored)
        if total < self.raid_gate:
            return None
        pc = max(scored, key=lambda p: p.value)
        d = math.hypot(pc.xy[0] - self.w.me.pose.x, pc.xy[1] - self.w.me.pose.y)
        cost = 3.0 + d / 500.0 + 4.0
        value = pc.value + RAID_WASTE
        return (value / cost, "raid", value, cost, pc)

    def _block_cand(self):
        """封锁：把对方「正往门区走」的子赶到最近墙角。"""
        if "block" not in self.mode:
            return None
        cand = [p for p in self.w.pieces
                if p.team == 1 and not self.field.in_opp_goal(p.xy)
                and p.xy[0] > FIELD_W - 1100.0]
        if not cand:
            return None
        pc = max(cand, key=lambda p: p.xy[0])
        d = math.hypot(pc.xy[0] - self.w.me.pose.x, pc.xy[1] - self.w.me.pose.y)
        cost = 3.0 + d / 500.0 + 5.0
        value = BLOCK_WASTE + 0.01 * pc.value
        if value / cost < self.block_gate:
            return None
        return (value / cost, "block", value, cost, pc)


    # ---------------------------------------------------------------- 造簇
    def _gather_cand(self):
        """造簇：把散着的 2–3 枚推到同一条线上，下一趟整簇带走。

        收益折算：合并后一趟能多带 (k-1) 枚，省下 (k-1)/k 的趟数；
        用 Σp·(k-1)/k 当收益、7 s 当成本，和推簇同台比值。
        已经被 _clusters() 判定为"能一趟带走"的组合不重复造。
        """
        if "gather" not in self.mode:
            return None
        mine = [p for p in self.w.pieces
                if p.team == 0 and not self.field.in_own_goal(p.xy)]
        best = None
        for a in mine:
            box = [p for p in mine if abs(p.xy[0] - a.xy[0]) <= 700
                   and abs(p.xy[1] - a.xy[1]) <= 600]
            if len(box) < 2:
                continue
            box.sort(key=lambda p: -p.value)
            take = box[:MAX_TAKE]
            ys = [p.xy[1] for p in take]
            xs = [p.xy[0] for p in take]
            already = (max(ys) - min(ys)) <= 2 * BAND_HALF and (max(xs) - min(xs)) <= ROW_DX
            if already:
                continue                      # 已经是簇了，不需要造
            k = len(take)
            value = sum(p.value for p in take) * (k - 1) / k * self.gather_w
            cost = 7.0
            rate = value / cost
            if best is None or rate > best[0]:
                best = (rate, take, value, cost)
        if best is None:
            return None
        return best

    def _do_gather(self, take, ok):
        if not ok:
            return
        ys = [p.xy[1] for p in take]
        xs = [p.xy[0] for p in take]
        cx = sum(xs) / len(xs)
        cy = sum(ys) / len(ys)
        for i, p in enumerate(sorted(take, key=lambda q: q.xy[1])):
            p.xy = (cx, cy + (i - (len(take) - 1) / 2) * 72.0)
        self.n_gather += 1
    # ---------------------------------------------------------------- 选择
    def _pick(self):
        best = None
        for take in self._clusters():
            rate, value, cost, plen = self._score(take)
            if best is None or rate > best[0]:
                best = (rate, "push", take, value, cost, plen)
        gc = self._gather_cand()
        if gc is not None and (best is None or gc[0] > best[0]):
            best = (gc[0], "gather", gc[1], gc[2], gc[3], 0.0)
        for cand in (self._raid_cand(), self._block_cand()):
            if cand is None:
                continue
            rate, kind, value, cost, pc = cand
            if best is None or rate > best[0]:
                best = (rate, kind, pc, value, cost, 0.0)
        if best is None:
            return None
        rate, kind, obj, value, cost, plen = best
        return (kind, obj, value, cost, plen)

    # ---------------------------------------------------------------- 结算
    def _resolve(self, kind, obj, ok):
        w = self.w
        if kind == "push":
            return 0, self._deliver(obj, ok)
        if kind == "raid":
            if ok:
                obj.xy = (FIELD_W - 460.0, obj.xy[1])
                w.opp_score = max(0, w.opp_score - obj.value)
                self.opp_queue.append(obj)          # 对方得再跑一趟
                self._raid_cd = 6.0
                self.n_raid += 1
            return 0, 0
        if kind == "gather":
            self._do_gather(obj, ok)
            return 0, 0
        if kind == block:
            if ok:
                obj.xy = w.field.nearest_corner(obj.xy)
                self.n_block += 1
            return 0, 0
        return 0, 0

    # ---------------------------------------------------------------- 主循环
    def run(self):
        w = self.w
        aborts = 0
        takes: List[int] = []
        while w.t < T_END - 1e-6:
            self._vision_noise()
            if self._raid_cd > 0:
                self._raid_cd = max(0.0, self._raid_cd - DT)
            if self.pending is None:
                pick = self._pick()
                if pick is not None:
                    kind, obj, value, cost, plen = pick
                    dur = min(cost * math.exp(self.rng_push.gauss(0, 0.22 * self.noise)), 30.0)
                    ok = self.rng_push.random() < P_SUCCESS["own_push"]
                    self.pending = (kind, obj, w.t + dur, ok)
            if self.pending is not None:
                kind, obj, t_fin, ok = self.pending
                if w.t + DT >= t_fin:
                    w.t = t_fin
                    self.pending = None
                    if not ok:
                        aborts += 1
                    _, moved = self._resolve(kind, obj, ok)
                    if kind == "push":
                        takes.append(moved)
                else:
                    w.t += DT
            else:
                w.t += DT
            self._opp_tick()
        return w.my_score, w.opp_score, len(takes), aborts, takes
