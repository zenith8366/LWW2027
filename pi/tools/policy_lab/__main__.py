"""决策层仿真台的命令行入口（不连硬件）。

    PYTHONPATH=pi python -m tools.policy_lab --games 200

打印三张表，就是方案书附表里的数：
    表1  三种模型对比（单枚 / 三枚-对手单枚 / 三枚-对手三枚）
    表2  干扰：全场拔分 vs 95 s 后才拔
    表3  造簇：gather_w 0.8 / 0.4 / 0.2
"""

from __future__ import annotations

import argparse
import statistics
from typing import Callable, Iterable, List, Tuple

from .sim import Sim
from .sim_pack import PackSim
from .sim_pack2 import Pack2


def _pack(seed: int, **kw):
    """PackSim/Pack2 的 run() 返回 (my, opp, trips, aborts, takes[])。"""
    my, opp, trips, aborts, takes = PackSim(seed, **kw).run()
    return dict(my=my, opp=opp, net=my - opp, trips=trips,
                take=sum(takes) / len(takes) if takes else 0.0)


def _pack2(seed: int, **kw):
    my, opp, trips, aborts, takes = Pack2(seed, **kw).run()
    return dict(my=my, opp=opp, net=my - opp, trips=trips,
                take=sum(takes) / len(takes) if takes else 0.0)


def _legacy(seed: int, **kw):
    """老的 Sim：一次结算一枚，返回 EpisodeResult。"""
    r = Sim(seed, **kw).run()
    return dict(my=r.my, opp=r.opp, net=r.net, trips=r.actions, take=1.0)


def run(fn: Callable[..., dict], games: int, **kw) -> dict:
    rows = [fn(seed, **kw) for seed in range(games)]
    nets = [r["net"] for r in rows]
    nets.sort()
    return dict(
        games=games,
        my=statistics.mean(r["my"] for r in rows),
        opp=statistics.mean(r["opp"] for r in rows),
        net=statistics.mean(nets),
        trips=statistics.mean(r["trips"] for r in rows),
        take=statistics.mean(r["take"] for r in rows),
        p5=nets[max(0, int(0.05 * len(nets)) - 1)],
        worst=nets[0],
    )


def table(title: str, rows: List[Tuple[str, dict]]) -> None:
    print(f"\n{title}")
    print(f"{'场景':<22}{'我方':>7}{'对方':>7}{'净差':>7}{'趟数':>7}{'枚/趟':>8}{'5%分位':>8}")
    for name, r in rows:
        print(f"{name:<22}{r['my']:>7.1f}{r['opp']:>7.1f}{r['net']:>+7.1f}"
              f"{r['trips']:>7.1f}{r['take']:>8.2f}{r['p5']:>8.0f}")


def main(argv: Iterable[str] | None = None) -> int:
    ap = argparse.ArgumentParser(description="决策层蒙特卡洛仿真（簇模型）")
    ap.add_argument("--games", type=int, default=200, help="每种配置跑多少局")
    ap.add_argument("--mode", default="all", choices=["all", "abc", "raid", "gather"])
    args = ap.parse_args(argv)
    g = args.games

    if args.mode in ("all", "abc"):
        table(f"表1  三种模型对比（各 {g} 局）", [
            ("A 单枚 vs 单枚", run(_legacy, g, policy="rate")),
            ("B 三枚 vs 单枚", run(_pack, g, opp_cluster=False)),
            ("C 三枚 vs 三枚", run(_pack, g, opp_cluster=True)),
        ])

    if args.mode in ("all", "raid"):
        table(f"表2  干扰时点（各 {g} 局）", [
            ("只取分", run(_pack, g, opp_cluster=True)),
            ("全场拔分", run(_pack2, g, mode="push+raid", raid_gate=5.0, raid_after=0.0)),
            ("95 s 后才拔", run(_pack2, g, mode="push+raid", raid_gate=5.0, raid_after=95.0)),
        ])

    if args.mode in ("all", "gather"):
        table(f"表3  造簇强度（各 {g} 局）", [
            ("捡现成的（w=0.2）", run(_pack2, g, mode="push+raid+gather", raid_after=95.0, gather_w=0.2)),
            ("中间（w=0.4）", run(_pack2, g, mode="push+raid+gather", raid_after=95.0, gather_w=0.4)),
            ("积极造（w=0.8）", run(_pack2, g, mode="push+raid+gather", raid_after=95.0, gather_w=0.8)),
        ])
    print("\n注：净差 = 我方 − 对方；5% 分位是“运气最差的 5% 局”的净差，用来判断下限。")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
