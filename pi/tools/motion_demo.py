"""运动层演示：不接板子，跑一份完整 MotionPlan，把每一步的耗时/结果打出来。

用法：cd pi && python tools/motion_demo.py
"""

from __future__ import annotations

import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

CFG_FALLBACK = {
    "motion": {"max_speed_mm_s": 250, "push_speed_mm_s": 120, "min_speed_mm_s": 10,
               "max_distance_mm": 2500, "max_angle_deg": 360, "max_w_deg_s": 90,
               "push_distance_mm": 900, "timeout_margin_ms": 800},
    "decision": {"max_retries": 1},
}


def read_cfg() -> dict:
    """有 PyYAML 就读 strategy.yaml；没装也能跑（用上面这份兜底，别在比赛机上现装）。"""
    try:
        from common import load_yaml          # PyYAML 缺失时连 import 都会炸，所以放这里
        return load_yaml("config/strategy.yaml")
    except Exception as exc:                                   # noqa: BLE001
        print(f"[warn] 读不到 config/strategy.yaml（{type(exc).__name__}），用内置默认值")
        return CFG_FALLBACK

from motion import MotionExecutor, MotionLimits, RobotInterface  # noqa: E402
from motion.fake_link import FakeClock, FakeLink                # noqa: E402
from pieces import ActionType, MotionPlan, MotionStep, TargetInfo  # noqa: E402


def build_demo_plan() -> MotionPlan:
    """一次典型的"从发车区到堆放区、推一枚炮回自家球门"的动作序列。

    数值是按场地几何估的，实车要用标定后的位姿重算。
    """
    return MotionPlan(
        task_id=1001,
        target=TargetInfo(piece_id=7, class_id=3, target_x_mm=1250.0, target_y_mm=420.0,
                          confidence=0.96),
        working_end=0,
        steps=[
            MotionStep(ActionType.SWITCH_END, distance_mm=0, note="declare_front"),
            MotionStep(ActionType.MOVE, distance_mm=980.0, speed_mm_s=220.0, note="to_staging"),
            MotionStep(ActionType.ROTATE, angle_deg=-90.0, speed_mm_s=60.0, note="face_piece"),
            MotionStep(ActionType.MOVE, distance_mm=210.0, speed_mm_s=90.0, note="approach"),
            MotionStep(ActionType.PUSH, distance_mm=120.0, speed_mm_s=80.0, note="push_front"),
            MotionStep(ActionType.VERIFY, note="wait_vision"),
        ],
    )


def main() -> int:
    cfg = read_cfg()
    limits = MotionLimits.from_config(cfg.get("motion"))
    clock = FakeClock()
    link = FakeLink(clock, battery_mv=11800, duty=12000)
    robot = RobotInterface(link, limits, clock=clock, sleep=clock.sleep)
    ex = MotionExecutor(robot, max_retries=int(cfg.get("decision", {}).get("max_retries", 1)),
                        clock=clock, sleep=clock.sleep)

    plan = build_demo_plan()
    res = ex.run(plan)

    print(f"\n计划 {plan.task_id}：{len(plan.steps)} 步，结果 {res.state.name}"
          f"{'' if res.ok else '（' + res.fault.name + '）'}")
    print("-" * 78)
    print(f"{'#':>2}  {'动作':<11}{'行程/角度':>12}{'速度':>8}{'耗时':>9}{'重试':>5}  结果")
    for r in res.steps:
        if r.action in ("MOVE", "PUSH"):
            motion = f"{r.distance_mm:+.0f} mm"
        elif r.action == "ROTATE":
            motion = f"{r.angle_deg:+.1f}°"
        elif r.action == "WAIT":
            motion = f"{r.wait_ms} ms"
        else:
            motion = "—"
        print(f"{r.index + 1:>2}  {r.action:<11}{motion:>12}{r.speed_mm_s:>8.0f}"
              f"{r.elapsed_ms:>8} ms{r.retries:>5}  {'OK' if r.ok else r.fault.name}")
    print("-" * 78)
    total_ms = sum(r.elapsed_ms for r in res.steps)
    print(f"总耗时 {total_ms} ms（虚拟时间）；"
          f"实际串口帧 {len(link.sent)} 条，其中推棋 "
          f"{sum(1 for m, *_ in link.sent if m == 0x13)} 条")
    if plan.requires_vision_verify:
        print("提示：车到位 ≠ 棋子到位，最后一步还要视觉 VERIFY 之后再算成功。")
    return 0 if res.ok else 1


if __name__ == "__main__":
    raise SystemExit(main())
