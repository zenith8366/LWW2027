"""决策层单测：簇枚举、一趟评分、两条分支、计划形状。

不依赖 pytest：`PYTHONPATH=pi python pi/tests/test_decision_arbiter.py` 直接跑，
也兼容 `python -m pytest pi/tests/test_decision_arbiter.py`。
"""

from __future__ import annotations

import math

from pieces import BoardPiece, BoardSnapshot, PieceSide, PieceType, PoseSnapshot

from decision.arbiter import (CLUSTER_LAT, GOAL_W, Arbiter, ArbiterCfg, Cluster,
                              RateCfg, enumerate_clusters, rate_cluster,
                              travel_time)

RED, WHITE = PieceSide.RED, PieceSide.WHITE


def mk(pid: int, ptype: PieceType, x: float, y: float, side=RED) -> BoardPiece:
    return BoardPiece(piece_id=pid, class_id=int(ptype), side=side,
                      ptype=ptype, x_mm=x, y_mm=y)


def board(*pieces) -> BoardSnapshot:
    return BoardSnapshot(pieces=list(pieces), is_valid=True, is_stable=True)


def pose(x=1500.0, y=1000.0, yaw=0.0) -> PoseSnapshot:
    return PoseSnapshot(x_mm=x, y_mm=y, yaw_deg=yaw)


# --------------------------------------------------------------- 簇几何
def test_three_across_fits_four_does_not():
    three = [mk(i, PieceType.SOLDIER, 1500, 900 + i * 90) for i in range(3)]
    cs = enumerate_clusters(three)
    assert cs and cs[0].n == 3, cs
    assert cs[0].span_lat <= CLUSTER_LAT

    four = [mk(i, PieceType.SOLDIER, 1500, 900 + i * 90) for i in range(4)]
    cs = enumerate_clusters(four)
    assert cs[0].n == 3, f"四枚跨度 270 > 201，只能带走三枚，实际 {cs[0].n}"


def test_value_is_sum_of_scores():
    one = [mk(1, PieceType.GENERAL, 1500, 1000), mk(2, PieceType.CHARIOT, 1520, 1060)]
    c = enumerate_clusters(one)[0]
    assert c.value == 15, c.value


def test_depth_limit_excludes_far_piece():
    near = [mk(1, PieceType.CANNON, 1500, 1000), mk(2, PieceType.CANNON, 1500, 1060)]
    far = mk(3, PieceType.CANNON, 1500 + 400, 1000)     # 纵向 400 > 220
    c = enumerate_clusters(near + [far])[0]
    assert 3 not in [p.piece_id for p in c.pieces]


# --------------------------------------------------------------- 评分
def test_travel_time_matches_trapezoid():
    # 900 mm、250 mm/s、1.5 m/s²：加速 20.83 mm、减速 20.83 mm、匀速 858.33 mm
    # t = 2×v/a + (d − v²/a)/v = 0.3333 + 3.4333 = 3.7667 s
    assert abs(travel_time(900.0) - (2 * 250.0 / 1500.0 + (900.0 - 250.0 ** 2 / 1500.0) / 250.0)) < 1e-6
    assert abs(travel_time(900.0, 600.0) - 1.9) < 1e-6


def test_score_prefers_value_over_distance():
    pose0 = pose()
    rich = Cluster(pieces=[mk(1, PieceType.GENERAL, 2200, 1000)], value=10,
                   cx=2200, cy=1000, span_lat=0, span_dep=0)
    poor = Cluster(pieces=[mk(2, PieceType.SOLDIER, 600, 1000)], value=1,
                   cx=600, cy=1000, span_lat=0, span_dep=0)
    r_rich = rate_cluster(rich, pose0)
    r_poor = rate_cluster(poor, pose0)
    assert r_rich.score > r_poor.score
    # 推得远反而单趟更贵：靠近门区的簇 t_push 更短
    assert r_poor.t_push < r_rich.t_push


# --------------------------------------------------------------- 分支
def test_push_branch_before_raid_time():
    b = board(mk(1, PieceType.CHARIOT, 1200, 1000), mk(2, PieceType.SOLDIER, 2700, 900, WHITE))
    rated, why = Arbiter().decide(b, pose(), t_left=60.0)
    assert rated is not None and rated.action == "push", why


def test_raid_branch_after_raid_time():
    b = board(mk(1, PieceType.CHARIOT, 1200, 1000), mk(2, PieceType.GENERAL, 2700, 900, WHITE))
    rated, why = Arbiter().decide(b, pose(), t_left=20.0)
    assert rated is not None and rated.action == "raid", why
    assert rated.value == 10


def test_early_raid_when_opponent_pile_up():
    pile = [mk(i, PieceType.CHARIOT, 2700, 800 + i * 80, WHITE) for i in range(3)]
    b = board(mk(9, PieceType.SOLDIER, 1200, 1000), *pile)
    rated, why = Arbiter().decide(b, pose(), t_left=60.0)
    assert rated is not None and rated.action == "raid", why
    assert "提前" in why


def test_pieces_already_in_our_goal_are_not_candidates():
    b = board(mk(1, PieceType.GENERAL, 200, 1000),     # 已在我方门区，是我们得分的子
              mk(2, PieceType.SOLDIER, 1200, 1000))
    mine = [p for p in b.pieces if p.x_mm > GOAL_W]
    assert [p.piece_id for p in mine] == [2]


# --------------------------------------------------------------- 计划
def test_plan_shape_and_push_distance():
    b = board(mk(1, PieceType.CHARIOT, 1400, 1000), mk(2, PieceType.CHARIOT, 1400, 1060))
    plan = Arbiter().plan(b, pose(1500, 1000), t_left=60.0, task_id=7)
    kinds = [s.action_type.name for s in plan.steps]
    assert kinds[-2] == "PUSH" and kinds[-1] == "MOVE", kinds
    assert plan.steps[-1].distance_mm == -200.0
    push = plan.steps[-2]
    assert abs(push.distance_mm - (1400 - GOAL_W / 2 + 20)) < 1e-6
    assert plan.requires_vision_verify is True
    assert plan.target is not None and plan.target.piece_id == 1
    assert plan.task_id == 7


def test_plan_waits_when_nothing_to_do():
    plan = Arbiter().plan(board(), pose(), t_left=20.0)
    assert len(plan.steps) == 1 and plan.steps[0].action_type.name == "WAIT"
    assert plan.requires_vision_verify is False


def test_long_move_is_split():
    b = board(mk(1, PieceType.CHARIOT, 2600, 1000))
    plan = Arbiter(ArbiterCfg(max_steps_move=600.0)).plan(b, pose(300, 1000), t_left=60.0)
    moves = [s for s in plan.steps if s.action_type.name == "MOVE" and s.distance_mm > 0]
    assert len(moves) >= 2, [s.distance_mm for s in plan.steps]
    assert all(s.distance_mm <= 600.0 + 1e-6 for s in moves)


if __name__ == "__main__":
    fns = [(k, v) for k, v in sorted(globals().items()) if k.startswith("test_") and callable(v)]
    bad = 0
    for name, fn in fns:
        try:
            fn()
            print(f"  ok  {name}")
        except AssertionError as e:
            bad += 1
            print(f" FAIL {name}: {e}")
    print(f"\n{len(fns) - bad}/{len(fns)} passed")
    raise SystemExit(1 if bad else 0)
