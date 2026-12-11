"""决策层状态机 + planner 的回归测试（此前 state_machine 的导入是坏的）。

`PYTHONPATH=pi python pi/tests/test_state_machine.py`
"""

from __future__ import annotations

from pieces import (ActionType, BoardPiece, BoardSnapshot, PieceSide, PieceType,
                    PoseSnapshot)

from decision.planner import Planner
from decision.state_machine import Phase, PushStateMachine

RED = PieceSide.RED


def mk(pid: int, ptype: PieceType, x: float, y: float, side=RED) -> BoardPiece:
    return BoardPiece(piece_id=pid, class_id=int(ptype), side=side,
                      ptype=ptype, x_mm=x, y_mm=y)


def test_module_imports_and_begins():
    sm = PushStateMachine()
    steps = sm.begin(mk(1, PieceType.CHARIOT, 1200, 1000), goal_xy=(200.0, 1000.0),
                     use_rear=False)
    assert sm.phase is Phase.APPROACH
    assert [s.action_type for s in steps] == [ActionType.MOVE, ActionType.ROTATE,
                                              ActionType.PUSH]


def test_push_length_is_distance_plus_margin():
    sm = PushStateMachine()
    steps = sm.begin(mk(1, PieceType.CHARIOT, 800, 1000), goal_xy=(200.0, 1000.0),
                     use_rear=False)
    push = steps[-1]
    assert push.distance_mm > 0, "前推板应为正距离"
    assert abs(push.distance_mm - 620.0) < 1e-6, push.distance_mm


def test_push_length_is_capped():
    sm = PushStateMachine()
    steps = sm.begin(mk(1, PieceType.CHARIOT, 2900, 1000), goal_xy=(200.0, 1000.0),
                     use_rear=True)
    push = steps[-1]
    assert push.distance_mm < 0, "后推板倒推应为负距离"
    assert abs(push.distance_mm) <= 900.0 + 1e-6


def test_verify_success_needs_motion_and_settle():
    sm = PushStateMachine()
    sm.begin(mk(1, PieceType.CHARIOT, 1200, 1000), goal_xy=(200.0, 1000.0), use_rear=False)
    phase, steps = sm.on_verify(moved_mm=80.0, yaw_delta_deg=3.0, settled=True)
    assert phase is Phase.SUCCESS and sm.ctx is None


def test_verify_failure_retries_then_aborts():
    sm = PushStateMachine(max_retries=1)
    sm.begin(mk(1, PieceType.CHARIOT, 1200, 1000), goal_xy=(200.0, 1000.0), use_rear=False)
    phase, steps = sm.on_verify(moved_mm=5.0, yaw_delta_deg=0.0, settled=True)
    assert phase is Phase.RETRY and steps, "失败应先给重试动作"
    phase2, steps2 = sm.on_verify(moved_mm=5.0, yaw_delta_deg=0.0, settled=True)
    assert phase2 is Phase.ABORT
    assert steps2[0].action_type is ActionType.STOP


def test_planner_prefers_cluster_of_three():
    snap = BoardSnapshot(pieces=[mk(1, PieceType.SOLDIER, 1400, 1000),
                                 mk(2, PieceType.SOLDIER, 1400, 1070),
                                 mk(3, PieceType.SOLDIER, 1400, 1140)], is_valid=True)
    planner = Planner()
    piece, situation = planner.choose(snap, PoseSnapshot(1500.0, 1000.0, 0.0), RED, 60.0)
    assert piece is not None
    assert planner.last_cluster is not None
    assert planner.last_cluster.n == 3, planner.last_cluster


def test_planner_can_fall_back_to_single_piece_mode():
    snap = BoardSnapshot(pieces=[mk(1, PieceType.SOLDIER, 1400, 1000)], is_valid=True)
    planner = Planner(cluster_mode=False)
    piece, _ = planner.choose(snap, PoseSnapshot(1500.0, 1000.0, 0.0), RED, 60.0)
    assert piece is not None and planner.last_cluster is None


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
