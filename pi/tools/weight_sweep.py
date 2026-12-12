# -*- coding: utf-8 -*-
"""权重扫参台：用 actions.py 的同一把尺子跑 1-ply 仿真，看权重怎么配最划算。

它不是"真车仿真"，只做一件事：**给权重排序**。
所以物理被压到最简——只有时间、成功率、以及"谁先摸到子"。

跑法：
    python tools/weight_sweep.py                 # 默认 3 组 × 60 局
    python tools/weight_sweep.py --games 120 --top 8
"""

from __future__ import annotations

import argparse
import itertools
import math
import random
from dataclasses import dataclass, replace
from typing import List, Optional, Tuple

from decision.actions import (Ctx, Kind, Weights, make_block, make_own_push,
                              make_raid, make_sabotage, rank)

FIELD_W, FIELD_H = 3000.0, 2000.0
OWN_GOAL_X1 = 400.0
OPP_GOAL_X0 = FIELD_W - 400.0
BAND_HALF = 178.5          # 290 板 + 67 子
MAX_CARRY = 4              # 沿途最多带走几枚（物理上限 3 排，给 4 留余度）
T_END = 120.0

OWN_VALUES = ([10] + [5, 5] + [3, 3, 3, 3] + [2, 2, 2, 2] + [1] * 5)
OPP_VALUES = list(OWN_VALUES)


@dataclass
class P:
    pid: int
    side: int          # 0 = 我，1 = 对手
    value: int
    x: float
    y: float
    in_goal: bool = False


def spawn(rng: random.Random) -> List[P]:
    out: List[P] = []
    pid = 0
    for side, vals in ((0, OWN_VALUES), (1, OPP_VALUES)):
        for v in vals:
            for _ in range(200):
                x = rng.uniform(1200, 1800)
                y = rng.uniform(700, 1300)
                if all(math.hypot(x - q.x, y - q.y) > 70 for q in out):
                    break
            pid += 1
            out.append(P(pid, side, v, x, y))
    return out


def carried(pieces: List[P], target: P) -> List[P]:
    """这条走廊沿途能带走的己方子：同一 y 带、x 不比 target 更靠外。"""
    band = [p for p in pieces
            if p.side == 0 and not p.in_goal
            and abs(p.y - target.y) <= BAND_HALF
            and p.x <= target.x + 40.0]
    band.sort(key=lambda p: -p.x)
    return band[:MAX_CARRY]


def build_actions(pieces, me, opp, my_score, opp_score, t) -> list:
    remaining = T_END - t
    ctx = Ctx(remaining, my_score, opp_score, opp_xy=opp)
    acts = []

    seen_band = set()
    for p in pieces:
        if p.side != 0 or p.in_goal:
            continue
        band = carried(pieces, p)
        if not band:
            continue
        key = (round(band[0].y / BAND_HALF),)
        if key in seen_band:
            continue
        seen_band.add(key)
        val = sum(q.value for q in band)
        vals = [q.value for q in band]
        acts.append(make_own_push(me, (band[0].x, band[0].y), val, opp_xy=opp))
        acts[-1] = replace(acts[-1], note=f"走廊 {len(band)} 枚 {vals}")

    for p in pieces:
        if p.side != 1 or not p.in_goal:
            continue
        acts.append(make_raid(me, (p.x, p.y), p.value, opp_xy=opp))

    for p in pieces:
        if p.side != 1 or p.in_goal or p.value < 5:
            continue
        acts.append(make_sabotage(me, (p.x, p.y), p.value, opp_xy=opp))

    # 挡路：对手正朝它最想要的子走时，挡在连线 220 mm 处
    cand = [p for p in pieces if p.side == 1 and not p.in_goal]
    tgt = max(cand, key=lambda q: q.value, default=None)
    if tgt is not None:
        t_op = math.hypot(tgt.x - opp[0], tgt.y - opp[1]) / 250.0
        if t_op < 6.0:
            dx, dy = tgt.x - opp[0], tgt.y - opp[1]
            n = math.hypot(dx, dy) or 1.0
            stand = (opp[0] + dx / n * 220.0, opp[1] + dy / n * 220.0)
            acts.append(make_block(me, stand, tgt.value, opp_xy=opp))
    return acts, ctx


def episode(seed: int, w: Weights, noisy: float = 0.22):
    rng = random.Random(seed)
    pieces = spawn(rng)
    me: Tuple[float, float] = (150.0, 150.0)
    opp: Tuple[float, float] = (2850.0, 1850.0)
    my = opp_s = 0
    t = 0.0
    pending = None            # (end_t, action, carried_ids, ok)
    opp_timer = rng.uniform(13.0, 18.0)
    opp_delay = 0.0
    opp_q = sorted([p for p in pieces if p.side == 1], key=lambda p: -p.value)
    log_actions = []

    def opp_tick():
        nonlocal opp_s, opp_timer, opp_delay
        if opp_delay > 0:
            opp_delay -= 0.5
            return
        opp_timer -= 0.5
        if opp_timer > 0:
            return
        opp_timer = rng.uniform(13.0, 18.0)
        while opp_q:
            p = opp_q.pop(0)
            if p.in_goal:
                continue
            if rng.random() < 0.85:
                p.in_goal = True
                opp_s += p.value
            return

    while t < T_END - 1e-6:
        if pending is None:
            acts, ctx = build_actions(pieces, me, opp, my, opp_s, t)
            if acts:
                best = rank(acts, ctx, w)[0]
                dur = best.t_total * math.exp(rng.gauss(0, noisy * 0.4))
                ok = rng.random() < {Kind.OWN_PUSH: 0.88, Kind.RAID: 0.80,
                                     Kind.SABOTAGE: 0.85, Kind.BLOCK: 1.0}[best.kind]
                carry = []
                if best.kind is Kind.OWN_PUSH:
                    tgt = min((p for p in pieces if p.side == 0 and not p.in_goal
                               and abs(p.y - best.target_xy[1]) <= BAND_HALF),
                              key=lambda p: abs(p.x - best.target_xy[0]), default=None)
                    carry = carried(pieces, tgt) if tgt else []
                pending = (t + dur, best, carry, ok)
                log_actions.append((t, best.kind.value, ok))
        if pending is not None and t >= pending[0]:
            _, a, carry, ok = pending
            pending = None
            me = a.target_xy
            if a.kind is Kind.OWN_PUSH and ok:
                for q in carry:
                    q.in_goal = True
                    my += q.value
            elif a.kind is Kind.RAID and ok:
                victim = max((p for p in pieces if p.side == 1 and p.in_goal),
                             key=lambda p: p.value, default=None)
                if victim is not None:
                    victim.in_goal = False
                    victim.x, victim.y = OPP_GOAL_X0 - 100.0, victim.y
                    opp_s = max(0, opp_s - victim.value)
                    opp_q.append(victim)
            elif a.kind is Kind.SABOTAGE and ok:
                victim = min((p for p in pieces if p.side == 1 and not p.in_goal),
                             key=lambda p: math.hypot(p.x - a.target_xy[0], p.y - a.target_xy[1]),
                             default=None)
                if victim is not None:
                    victim.x, victim.y = 2750.0, 1850.0
            elif a.kind is Kind.BLOCK:
                if rng.random() < 0.6:
                    opp_delay += 6.0
        opp_tick()
        t += 0.5
    kinds = {}
    for _t, k, _ok in log_actions:
        kinds[k] = kinds.get(k, 0) + 1
    return my, opp_s, len(log_actions), kinds


def run(n: int, w: Weights, seed0: int = 0):
    nets, mys, opps, acts = [], [], [], []
    tot: dict = {}
    for i in range(n):
        m, o, k, kinds = episode(seed0 + i, w)
        mys.append(m); opps.append(o); nets.append(m - o); acts.append(k)
        for key, v in kinds.items():
            tot[key] = tot.get(key, 0) + v
    mean = lambda v: sum(v) / len(v)
    return dict(net=mean(nets), mine=mean(mys), opp=mean(opps), acts=mean(acts),
                kinds={k: v / n for k, v in tot.items()})


def main() -> None:
    ap = argparse.ArgumentParser()
    ap.add_argument("--games", type=int, default=60)
    ap.add_argument("--top", type=int, default=6)
    args = ap.parse_args()

    grid = {
        "block": [0.0, 0.15, 0.25, 0.40],
        "sabotage_level": [0.0, 0.30, 0.45],
        "raid_near_end": [0.6, 0.8, 1.0],
    }
    keys = list(grid)
    rows = []
    for combo in itertools.product(*(grid[k] for k in keys)):
        kw = dict(zip(keys, combo))
        w = Weights(**kw)
        r = run(args.games, w)
        rows.append((r["net"], kw, r))
    rows.sort(key=lambda x: -x[0])

    print(f"\n{'block':>6} {'sabotage':>9} {'raid_late':>10} {'net':>7} "
          f"{'mine':>6} {'opp':>6} {'acts':>6}  每局动作构成")
    print("-" * 60)
    for net, kw, r in rows[: args.top]:
        print(f"{kw['block']:>6.2f} {kw['sabotage_level']:>9.2f} "
              f"{kw['raid_near_end']:>10.2f} {net:>7.2f} "
              f"{r['mine']:>6.1f} {r['opp']:>6.1f} {r['acts']:>6.1f}  "
              + " ".join(f"{k}={v:.2f}" for k, v in sorted(r['kinds'].items())))

    best = rows[0]
    print(f"\n最优：{best[1]}  net={best[0]:.2f}")

    # 每个权重的边际效应（固定其它维取中位）
    for k in keys:
        vals = sorted({kw[k] for _n, kw, _r in rows})
        print(f"\n{k} 的边际：")
        for v in vals:
            got = [net for net, kw, _r in rows if abs(kw[k] - v) < 1e-9]
            print(f"  {v:>5.2f} → net {sum(got) / len(got):>6.2f}  (n={len(got)})")


if __name__ == "__main__":
    main()
