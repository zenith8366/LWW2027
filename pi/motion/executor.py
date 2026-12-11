"""MotionPlan 执行器：把决策层的"步骤表"变成一条条串口指令。

分工：
  * 决策层只产出 MotionPlan（挑哪枚棋、走多远、推多长）；
  * 执行器负责顺序、超时、重试、急停、留痕；
  * 视觉验证（VERIFY）不在这一层做 —— 执行器只把"车到位了"这件事报上去。

三条硬规则：
  1. 一步失败不等于整个任务失败，但重试要封顶（默认 1 次），且重试前必须 STOP 复位；
  2. 任何故障都先 `stop()` 再往上报，不允许带着故障继续下一步；
  3. 每条动作都写一行 `[MOTION]`，每个失败都写一行 `[FAULT] code=B-Fxx`。
"""

from __future__ import annotations

import logging
import time

from pieces import ActionType, MotionPlan, MotionStep

from .robot_interface import RobotInterface
from .types import FaultCode, MotionResult, MotionState, StepRecord

log = logging.getLogger(__name__)

_ACTION_NAME = {
    ActionType.WAIT: "WAIT",
    ActionType.MOVE: "MOVE",
    ActionType.ROTATE: "ROTATE",
    ActionType.PUSH: "PUSH",
    ActionType.STOP: "STOP",
    ActionType.SWITCH_END: "SWITCH_END",
    ActionType.VERIFY: "VERIFY",
}


class MotionExecutor:
    def __init__(self, robot: RobotInterface, *, max_retries: int = 1,
                 retry_backoff_ms: int = 150, clock=time.monotonic,
                 sleep=time.sleep) -> None:
        self.robot = robot
        self.max_retries = max_retries
        self.retry_backoff_ms = retry_backoff_ms
        self.clock = clock
        self._sleep = sleep
        self.working_end = 0          # 0 前板 / 1 后板，SWITCH_END 改写

    # ---- 对外 -------------------------------------------------------------
    def run(self, plan: MotionPlan) -> MotionResult:
        if not plan.steps:
            return MotionResult(MotionState.ABORTED, FaultCode.BAD_PARAM, message="空计划")

        self.working_end = plan.working_end
        result = MotionResult(MotionState.RUNNING)
        log.info("[MOTION] plan=%d steps=%d end=%d", plan.task_id, len(plan.steps), plan.working_end)

        for i, step in enumerate(plan.steps):
            rec = self._run_step(i, step)
            result.steps.append(rec)
            if not rec.ok:
                self.robot.stop()
                result.state = MotionState.FAILED
                result.fault = rec.fault
                result.message = f"第 {i + 1} 步失败：{rec.action} {rec.note}"
                log.error("[MOTION] plan=%d abort at step=%d fault=%s",
                          plan.task_id, i + 1, rec.fault.name)
                return result

        result.state = MotionState.DONE
        return result

    # ---- 单步 -------------------------------------------------------------
    def _run_step(self, index: int, step: MotionStep) -> StepRecord:
        name = _ACTION_NAME.get(step.action_type, f"UNKNOWN({int(step.action_type)})")
        rec = StepRecord(index=index, action=name, distance_mm=step.distance_mm,
                         angle_deg=step.angle_deg, speed_mm_s=step.speed_mm_s, note=step.note)
        t0 = self.clock()

        for attempt in range(self.max_retries + 1):
            ok, fault = self._dispatch(step)
            rec.retries = attempt
            if ok:
                rec.ok = True
                rec.elapsed_ms = int((self.clock() - t0) * 1000)
                log.info("[MOTION] step=%d %s dist=%.0f angle=%.1f v=%.0f ok=%dms%s",
                         index + 1, name, step.distance_mm, step.angle_deg, step.speed_mm_s,
                         rec.elapsed_ms, f" retry={attempt}" if attempt else "")
                return rec

            rec.fault = fault
            if attempt < self.max_retries:
                log.warning("[MOTION] step=%d %s 失败(%s)，复位后重试", index + 1, name, fault.name)
                self.robot.stop()
                self._sleep(self.retry_backoff_ms / 1000.0)

        rec.ok = False
        rec.elapsed_ms = int((self.clock() - t0) * 1000)
        return rec

    def _dispatch(self, step: MotionStep) -> tuple[bool, FaultCode]:
        if step.action_type is ActionType.WAIT:
            self._sleep(max(step.distance_mm, 0.0) / 1000.0 or 0.05)
            return True, FaultCode.NONE

        if step.action_type is ActionType.STOP:
            self.robot.stop()
            return True, FaultCode.NONE

        if step.action_type is ActionType.SWITCH_END:
            self.working_end = 1 if step.distance_mm < 0 or step.angle_deg >= 90.0 else 0
            log.info("[MOTION] 切换到%s推板", "后" if self.working_end else "前")
            return True, FaultCode.NONE

        if step.action_type is ActionType.VERIFY:
            # 视觉确认由上层发起；这里只要求车已停稳
            self.robot.stop()
            self._sleep(0.05)
            return True, FaultCode.NONE

        if step.action_type is ActionType.MOVE:
            if step.speed_mm_s <= 0:
                return False, FaultCode.BAD_PARAM
            h = self.robot.move_distance(step.distance_mm, step.speed_mm_s)
            return self._wait(h)

        if step.action_type is ActionType.ROTATE:
            w_deg_s = step.speed_mm_s or 45.0        # 决策层不填速度时给个安全默认
            h = self.robot.rotate(int(round(step.angle_deg * 100)),
                                  int(round(w_deg_s * 100)))
            return self._wait(h)

        if step.action_type is ActionType.PUSH:
            if step.speed_mm_s <= 0:
                return False, FaultCode.BAD_PARAM
            h = self.robot.push(step.distance_mm, step.speed_mm_s)
            return self._wait(h)

        log.error("[FAULT] code=0x07 stage=executor action=dispatch result=未知动作")
        return False, FaultCode.BAD_PARAM

    def _wait(self, handle) -> tuple[bool, FaultCode]:
        if not handle.accepted and handle.result_code >= 0:
            # 没发出去（参数越界 / 前置条件不满足）
            code = FaultCode.REJECTED
            try:
                code = FaultCode(handle.result_code)
            except ValueError:
                pass
            return False, code

        self.robot.wait_result(handle)
        if handle.completed:
            return True, FaultCode.NONE
        if "超时" in handle.message:
            return False, FaultCode.TIMEOUT
        if "堵转" in handle.message:
            return False, FaultCode.STALL
        return False, FaultCode.REJECTED
