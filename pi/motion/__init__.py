"""运动层：决策层之下、串口之上。

对外只暴露三样东西：
    RobotInterface(MotionPlan 的"手")  /  MotionExecutor(按步骤表执行)  /  MotionLimits(限幅)

典型用法（实车）::

    from communication.link import Link
    from motion import RobotInterface, MotionExecutor, MotionLimits

    link = Link("/dev/ttyAMA0", 115200)
    robot = RobotInterface(link, MotionLimits.from_config(cfg["motion"]))
    ex = MotionExecutor(robot, max_retries=cfg["decision"]["max_retries"])

    plan = decision.build_plan(...)      # 决策层给的 MotionPlan
    result = ex.run(plan)
    if not result.ok:
        ...                              # result.fault 里是 B-Fxx 对应的原因

PC 上跑测试用 `motion.fake_link.FakeLink`，不需要板子。
"""

from __future__ import annotations

from .executor import MotionExecutor
from .robot_interface import (RobotInterface, configure, robot_emergency_stop,
                              robot_get_status, robot_move_distance, robot_push,
                              robot_rotate, robot_stop, robot_wait_result)
from .safety import SafetySupervisor
from .types import (CommandHandle, FaultCode, MotionEvent, MotionLimits,
                    MotionResult, MotionState, StepRecord)

__all__ = [
    "RobotInterface", "MotionExecutor", "MotionLimits", "SafetySupervisor",
    "CommandHandle", "MotionEvent", "MotionResult", "MotionState", "StepRecord",
    "FaultCode", "configure",
    "robot_move_distance", "robot_rotate", "robot_push", "robot_stop",
    "robot_emergency_stop", "robot_get_status", "robot_wait_result",
]
