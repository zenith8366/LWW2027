# -*- coding: utf-8 -*-
"""在新动作账本（decision/actions.py）下跑同一套「一趟一簇」物理。

与 sim_pack.PackSim 的唯一区别：选什么由 actions.rank() 决定，而不是簇分/秒。
物理（成败、耗时、对手队列、视觉噪声）完全复用，保证 A/B 公平。
"""

from __future__ import annotations

import math
from dataclasses import replace
from typing import Optional

from decision.actions import (Ctx, Kind, Weights, make_block, make_clear,
                              make_own_push, make_raid, rank)

from .core import Action
from .sim import DT, P_SUCCESS, T_END
from .sim_pack import BAND_HALF, MAX_TAKE, PackSim


class ActionPolicySim(PackSim):
    def __init__(self, seed: int, weights: Optional[Weights] = None,
                 enable_block: bool = True, block_gate: str = "always",
                 block_min_own_rate: float = 0.25, on_way_r: float = 450.0, **kw):
        super().__init__(seed, **kw)
        self.wt = weights or Weights()
        self.enable_block = enable_block
        self.block_gate = block_gate
        self.block_min_own_rate = block_min_own_rate
        self.on_way_r = on_way_r
        self.kind_counts: dict = {}

    # ------------------------------------------------------------ 候选
    def _build(self):
        w = self.w
        me = (w.me.pose.x, w.me.pose.y)
        opp = (w.opp.pose.x, w.opp.pose.y)
        ctx = Ctx(T_END - w.t, w.my_score, w.opp_score, opp_xy=opp)
        acts = []

        for take in self._clusters(team=0):
            cx = sum(p.xy[0] for p in take) / len(take)
            cy = sum(p.xy[1] for p in take) / len(take)
            acts.append(make_own_push(me, (cx, cy), sum(p.value for p in take),
                                      opp_xy=opp))

        for p in w.pieces:
            if p.team == 1 and w.field.in_opp_goal(p.xy):
                acts.append(make_raid(me, p.xy, p.value, opp_xy=opp))

        for p in w.pieces:
            if p.team == 1 and w.field.in_own_goal(p.xy):
                acts.append(make_clear(me, p.xy, max(p.value, 3), opp_xy=opp))

        if self.enable_block:
            owns = [a for a in acts if a.kind is Kind.OWN_PUSH]
            own_best = max((a.value_gain / max(a.t_total, 1e-6) for a in owns), default=0.0)
            allow = (self.block_gate == "always"
                     or (self.block_gate == "no_push" and not owns)
                     or (self.block_gate == "low_rate" and own_best < self.block_min_own_rate))
            on_way = False
            if self.block_gate == "on_way" and owns:
                # 顺路：挡位点落在「我→当前最值钱那趟」的连线附近，就当成路过顺手挡
                top = max(owns, key=lambda a: a.value_gain / max(a.t_total, 1e-6))
                tx, ty = top.target_xy
                vx, vy = tx - me[0], ty - me[1]
                seg2 = vx * vx + vy * vy
                if seg2 > 1e-6:
                    u = ((opp[0] - me[0]) * vx + (opp[1] - me[1]) * vy) / seg2
                    u = max(0.0, min(1.0, u))
                    px, py = me[0] + u * vx, me[1] + u * vy
                    on_way = math.hypot(px - opp[0], py - opp[1]) <= self.on_way_r
            if allow or on_way:
                cand = [p for p in w.pieces
                        if p.team == 1 and not w.field.in_opp_goal(p.xy)]
                tgt = max(cand, key=lambda q: q.value, default=None)
                if tgt is not None:
                    dx, dy = tgt.xy[0] - opp[0], tgt.xy[1] - opp[1]
                    n = math.hypot(dx, dy) or 1.0
                    stand = (opp[0] + dx / n * 220.0, opp[1] + dy / n * 220.0)
                    blk = make_block(me, stand, tgt.value, opp_xy=opp)
                    if on_way:
                        # 顺路挡：不算整段路程，只算停 2 s + 绕到点上的小代价
                        blk = replace(blk, t_route=min(blk.t_route, 2.0),
                                      t_exec=2.0, note="顺路")
                    acts.append(blk)
        return acts, ctx

    # ------------------------------------------------------------ 选
    def _pick(self):
        acts, ctx = self._build()
        if not acts:
            return None
        best = rank(acts, ctx, self.wt)[0]
        self.kind_counts[best.kind.value] = self.kind_counts.get(best.kind.value, 0) + 1
        w = self.w
        common = dict(est_time=best.t_total, delta=best.value_gain,
                      rate=best.value_gain / max(best.t_total, 1e-6))

        if best.kind is Kind.OWN_PUSH:
            target = best.target_xy
            take = [p for p in w.pieces if p.team == 0
                    and not w.field.in_own_goal(p.xy)
                    and abs(p.xy[1] - target[1]) <= BAND_HALF]
            take.sort(key=lambda p: abs(p.xy[0] - target[0]))
            take = take[:MAX_TAKE]
            if not take:
                return None
            xs = [p.xy[0] for p in take]
            a = Action(kind="own_push", pid=take[0].pid,
                       approach=(target[0], target[1]),
                       push_dir=(-1.0, 0.0),
                       push_len=max(max(xs) - 60.0, 120.0), **common)
            return a, take

        if best.kind is Kind.RAID:
            victims = [p for p in w.pieces
                       if p.team == 1 and w.field.in_opp_goal(p.xy)]
            if not victims:
                return None
            victim = max(victims, key=lambda p: p.value)
            a = Action(kind="raid", pid=victim.pid, approach=best.target_xy,
                       push_dir=(1.0, 0.0), push_len=120.0, **common)
            return a, [victim]

        if best.kind is Kind.CLEAR:
            blocked = [p for p in w.pieces
                       if p.team == 1 and w.field.in_own_goal(p.xy)]
            if not blocked:
                return None
            tgt = max(blocked, key=lambda p: p.value)
            a = Action(kind="sabotage", pid=tgt.pid, approach=best.target_xy,
                       push_dir=(1.0, 0.0), push_len=420.0, **common)
            return a, [tgt]

        if best.kind is Kind.BLOCK:
            a = Action(kind="block", pid=0, approach=best.target_xy,
                       push_dir=(0.0, 0.0), push_len=0.0, **common)
            return a, []

        return None

    # ------------------------------------------------------------ 物理耗时
    def _sim_duration(self, a, take) -> float:
        """公平口径：与 PackSim 完全相同的物理，而不是动作账本自己的估算。

        账本的 t_total 是「决策者以为要花多久」；这里要的是「现实要花多久」。
        两者分开，A/B 才只比「怎么选」，不比「怎么估」。
        """
        w = self.w
        d = math.hypot(a.approach[0] - w.me.pose.x, a.approach[1] - w.me.pose.y)
        if a.kind == "own_push":
            plen = max(max(p.xy[0] for p in take) - 60.0, 120.0) if take else 120.0
            return 3.0 + d / 600.0 + 1.2 * (len(take) - 1) + plen / 150.0
        if a.kind == "block":
            if a.note == "顺路":
                return 2.0
            return 3.0 + d / 600.0 + 2.0
        return 3.0 + d / 600.0 + max(a.push_len, 0.0) / 150.0

    # ------------------------------------------------------------ 结算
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
                    dur = min(self._sim_duration(a, take)
                              * math.exp(self.rng_push.gauss(0, sigma)), 28.0)
                    ok = self.rng_push.random() < (0.80 if a.kind == "raid" else 0.88)
                    self.pending = (a, w.t + dur, ok)
                    self.pending_take = take
                    if a.kind == "block":
                        self.opp_timer += 6.0
            if self.pending is not None:
                a, t_fin, ok = self.pending
                if w.t + DT >= t_fin:
                    w.t = t_fin
                    self.pending = None
                    if a.kind == "own_push":
                        moved = self._deliver(self.pending_take, ok)
                        self.takes.append(moved)
                        if not ok:
                            aborts += 1
                    elif a.kind == "raid" and ok and self.pending_take:
                        pc = self.pending_take[0]
                        pc.xy = (2600.0, pc.xy[1])
                        w.opp_score = max(0, w.opp_score - pc.value)
                        self.opp_queue.append(pc)
                    elif a.kind == "sabotage" and ok and self.pending_take:
                        pc = self.pending_take[0]
                        pc.xy = (620.0, pc.xy[1])
                    w.me.pose.x = max(60.0, min(a.approach[0], 2940.0))
                    w.me.pose.y = max(60.0, min(a.approach[1], 1940.0))
                else:
                    w.t += DT
            else:
                w.t += DT
            self._opp_tick()
        return w.my_score, w.opp_score, len(self.takes), aborts, self.takes
