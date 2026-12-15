# -*- coding: utf-8 -*-
"""A/B：旧簇策略 vs 新动作账本（带 BLOCK 门槛），同一世界各跑 N 局。"""
from __future__ import annotations

import argparse
import statistics

from decision.actions import Weights

from .sim_actions import ActionPolicySim
from .sim_pack import PackSim


def _run(cls, n: int, seed0: int = 0, **kw):
    nets, mys, opps, trips, take = [], [], [], [], []
    kinds: dict = {}
    for i in range(n):
        sim = cls(seed0 + i, **kw)
        r = sim.run()
        my, opp = r[0], r[1]
        mys.append(my); opps.append(opp); nets.append(my - opp)
        trips.append(r[2]); take.append(sum(r[4]) / max(len(r[4]), 1))
        for k, v in getattr(sim, "kind_counts", {}).items():
            kinds[k] = kinds.get(k, 0) + v
    nets.sort()
    return dict(n=n, my=statistics.mean(mys), opp=statistics.mean(opps),
                net=statistics.mean(nets), trips=statistics.mean(trips),
                take=statistics.mean(take),
                p5=nets[max(0, int(0.05 * n) - 1)], worst=nets[0],
                kinds={k: v / n for k, v in kinds.items()})


def main(argv=None) -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument("--games", type=int, default=200)
    args = ap.parse_args(argv)

    rows = [
        ("A 旧簇策略（baseline）", _run(PackSim, args.games)),
        ("B 新账本（BLOCK 常开）", _run(ActionPolicySim, args.games,
                                        block_gate="always")),
        ("C 新账本（BLOCK 仅空手）", _run(ActionPolicySim, args.games,
                                          block_gate="no_push")),
        ("D 新账本（BLOCK 低于 0.25/秒）", _run(ActionPolicySim, args.games,
                                                block_gate="low_rate")),
        ("E 新账本（BLOCK 关）", _run(ActionPolicySim, args.games,
                                      enable_block=False)),
        ("F 新账本（顺路挡 r=450）", _run(ActionPolicySim, args.games,
                                          block_gate="on_way", on_way_r=450.0)),
        ("G 新账本（顺路挡 r=700）", _run(ActionPolicySim, args.games,
                                          block_gate="on_way", on_way_r=700.0)),
    ]

    hdr = f"{'策略':<26}{'我方':>7}{'对方':>7}{'净差':>7}{'趟数':>7}{'枚/趟':>8}{'5%分位':>8}{'最差':>7}"
    print(hdr)
    for name, r in rows:
        print(f"{name:<26}{r['my']:>7.1f}{r['opp']:>7.1f}{r['net']:>+7.1f}"
              f"{r['trips']:>7.1f}{r['take']:>8.2f}{r['p5']:>8.0f}{r['worst']:>7.0f}")
    for name, r in rows[1:]:
        print(f"{name:<26} " + " ".join(f"{k}={v:.2f}" for k, v in sorted(r['kinds'].items())))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
