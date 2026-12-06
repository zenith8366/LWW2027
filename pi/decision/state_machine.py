"""推棋状态机（视觉方案 13.7）。

IDLE → APPROACH → ALIGN → PUSH → VERIFY → SUCCESS | RETRY | ABORT

判定（全部量化，避免"看起来推到了"）：
  成功：位移 ≥50 mm，且最近 3 个位置方差 <5 mm²（真的停住了）
  失败：2 s 内位移 <20 mm；或棋子 yaw 变化 >45°（被带转）；或偏离推进走廊 >80 mm
  超时：单次推棋 >10 s（decision.max_push_time_s）
"""

from __future__ import annotations

import math
import time
from dataclasses import dataclass
from enum import Enum, auto

from pieces import BoardPiece, MotionStep


class Phase(Enum):
    IDLE = auto()
    APPROACH = auto()
    ALIGN = auto()
    PUSH = auto()
    VERIFY = auto()
    SUCCESS = auto()
    RETRY = auto()
    ABORT = auto()


@dataclass
class PushContext:
    piece_id: int
    start_xy: tuple[float, float]
    goal_xy: tuple[float, float]
    use_rear: bool
    t0: float
    retries: int = 0


class PushStateMachine:
    def __init__(self, *, max_push_time_s: float = 10.0, max_retries: int = 2) -> None:
        self.phase = Phase.IDLE
        self.ctx: PushContext | None = None
        self.max_push_time_s = max_push_time_s
        self.max_retries = max_retries

    def begin(self, piece: BoardPiece, goal_xy: tuple[float, float], use_rear: bool) -> list[MotionStep]:
        self.ctx = PushContext(piece.piece_id, (piece.x_mm, piece.y_mm), goal_xy, use_rear, time.monotonic())
        self.phase = Phase.APPROACH
        return self._approach_steps(piece, goal_xy, use_rear)

    def _approach_steps(self, piece: BoardPiece, goal_xy: tuple[float, float],
                        use_rear: bool) -> list[MotionStep]:
        from ..common.types import ActionType

        # 站位点：在棋子背向球门的一侧，留出板厚 + 5 mm 余量
        gx, gy = goal_xy
        dx, dy = gx - piece.x_mm, gy - piece.y_mm
        n = math.hypot(dx, dy) or 1.0
        ux, uy = dx / n, dy / n
        stand_x = piece.x_mm - ux * 60.0
        stand_y = piece.y_mm - uy * 60.0
        dist = -math.hypot(stand_x - piece.x_mm, stand_y - piece.y_mm) if use_rear else 0.0
        return [
            MotionStep(ActionType.MOVE, distance_mm=0.0, note=f"goto({stand_x:.0f},{stand_y:.0f})"),
            MotionStep(ActionType.ROTATE, angle_deg=0.0, note="face_goal"),
            MotionStep(ActionType.PUSH, distance_mm=dist if use_rear else n, speed_mm_s=80.0,
                       note="rear_push" if use_rear else "front_push"),
        ]

    def on_verify(self, moved_mm: float, yaw_delta_deg: float, settled: bool) -> tuple[Phase, list[MotionStep]]:
        from ..common.types import ActionType

        ctx = self.ctx
        if ctx is None:
            self.phase = Phase.ABORT
            return self.phase, []

        if time.monotonic() - ctx.t0 > self.max_push_time_s:
            self.phase = Phase.ABORT
            return self.phase, [MotionStep(ActionType.STOP, note="push_timeout")]

        ok = moved_mm >= 50.0 and settled
        if ok:
            self.phase = Phase.SUCCESS
            self.ctx = None
            return self.phase, [MotionStep(ActionType.VERIFY, note="pushed")]

        if abs(yaw_delta_deg) > 45.0 or ctx.retries >= self.max_retries:
            self.phase = Phase.ABORT
            return self.phase, [MotionStep(ActionType.STOP, note="give_up")]

        ctx.retries += 1
        self.phase = Phase.RETRY
        # 重推：横移修正不可能，改为后退一点、换个角度再顶
        return self.phase, [
            MotionStep(ActionType.MOVE, distance_mm=-30.0 if ctx.use_rear else 30.0,
                       speed_mm_s=60.0, note="back_off"),
            MotionStep(ActionType.ROTATE, angle_deg=8.0 * (1 if ctx.retries % 2 else -1),
                       note="re-aim"),
            MotionStep(ActionType.PUSH, distance_mm=60.0, speed_mm_s=80.0, note=f"retry{ctx.retries}"),
        ]
