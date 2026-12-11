"""运动层加固回归：把自查修掉的 6 个坑钉住，防止回退。

python -m unittest tests.test_motion_hardening
"""

from __future__ import annotations

import sys
import unittest
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from communication import protocol as P                        # noqa: E402
from motion.executor import MotionExecutor                     # noqa: E402
from motion.robot_interface import RobotInterface              # noqa: E402
from motion.types import FaultCode, MotionLimits, MotionState  # noqa: E402
from pieces import ActionType, MotionPlan, MotionStep          # noqa: E402
from tests.test_motion import make_robot                       # noqa: E402


def plan(*steps) -> MotionPlan:
    return MotionPlan(task_id=900, steps=list(steps))


class TestHardening(unittest.TestCase):
    def test_wait_uses_ms_not_distance(self):
        """WAIT 睡的是毫秒；日志里不能写成 300 mm。"""
        clock, link, robot = make_robot()
        ex = MotionExecutor(robot, clock=clock, sleep=clock.sleep)
        res = ex.run(plan(MotionStep(ActionType.WAIT, distance_mm=300)))
        self.assertEqual(res.state, MotionState.DONE)
        rec = res.steps[0]
        self.assertEqual(rec.wait_ms, 300)
        self.assertEqual(rec.distance_mm, 0.0)
        self.assertGreaterEqual(rec.elapsed_ms, 299)   # 虚拟时钟浮点取整会差 1 ms

    def test_move_timeout_is_not_retried(self):
        """行程超时说明位置未知，重发同一条距离只会叠误差。"""
        clock, link, robot = make_robot()
        link.never_finish = True
        ex = MotionExecutor(robot, max_retries=2, clock=clock, sleep=clock.sleep)
        res = ex.run(plan(MotionStep(ActionType.MOVE, distance_mm=200.0, speed_mm_s=100.0)))
        self.assertEqual(res.state, MotionState.FAILED)
        self.assertEqual(res.fault, FaultCode.TIMEOUT)
        moves = [m for m, *_ in link.sent if m == P.MsgId.MOVE_DISTANCE]
        self.assertEqual(len(moves), 1, "MOVE 超时不应该重发")

    def test_stop_aborts_pending_handle(self):
        """stop() 之后，还在 wait 的句柄应该立刻回来，而不是等满超时。"""
        clock, link, robot = make_robot()
        link.never_finish = True
        h = robot.move_distance(300.0, 100.0)
        robot.stop()
        t0 = clock()
        robot.wait_result(h)
        self.assertFalse(h.completed)
        self.assertEqual(h.result_code, int(FaultCode.STOPPED))
        self.assertLess(clock() - t0, 0.1, "被打断的句柄不该再等满超时")

    def test_switch_end_sends_set_end_frame(self):
        """前后镜像不是本地变量，必须发 SET_END 给 STM32。"""
        clock, link, robot = make_robot()
        ex = MotionExecutor(robot, clock=clock, sleep=clock.sleep)
        res = ex.run(plan(MotionStep(ActionType.SWITCH_END, distance_mm=-1)))
        self.assertEqual(res.state, MotionState.DONE)
        self.assertEqual(ex.working_end, 1)
        frames = [(m, p) for m, p, *_ in link.sent if m == P.MsgId.SET_END]
        self.assertEqual(frames, [(P.MsgId.SET_END, P.p_set_end(1))])

    def test_zero_move_sends_nothing(self):
        """0 行程直接算成功，不要给底盘来一帧"走 0 mm"。"""
        clock, link, robot = make_robot()
        ex = MotionExecutor(robot, clock=clock, sleep=clock.sleep)
        res = ex.run(plan(MotionStep(ActionType.MOVE, distance_mm=0.0, speed_mm_s=100.0)))
        self.assertEqual(res.state, MotionState.DONE)
        self.assertFalse([m for m, *_ in link.sent if m == P.MsgId.MOVE_DISTANCE])

    def test_hard_reject_is_not_retried(self):
        """急停状态下的拒绝（REJECTED）不是"车没动"，重试没有意义。"""
        clock, link, robot = make_robot()
        link.estopped = True
        ex = MotionExecutor(robot, max_retries=2, clock=clock, sleep=clock.sleep)
        res = ex.run(plan(MotionStep(ActionType.MOVE, distance_mm=100.0, speed_mm_s=80.0)))
        self.assertEqual(res.state, MotionState.FAILED)
        self.assertEqual(res.fault, FaultCode.REJECTED)
        moves = [m for m, *_ in link.sent if m == P.MsgId.MOVE_DISTANCE]
        self.assertEqual(len(moves), 1, "硬拒绝不该重试")


class TestFaultDomains(unittest.TestCase):
    def test_busy_is_not_encoder(self):
        """RES_BUSY=0x03 曾被 FaultCode(3)=ENCODER 吃掉，这里钉住映射。"""
        clock, link, robot = make_robot()
        link.busy = True
        h = robot.push(100.0, 80.0)
        robot.wait_result(h)
        self.assertFalse(h.accepted)
        self.assertEqual(h.mcu_result, P.ResultCode.BUSY)
        self.assertEqual(h.result_code, int(FaultCode.BUSY))

    def test_bad_param_maps_to_bad_param(self):
        clock, link, robot = make_robot()
        h = robot.move_distance(300.0, 900.0)        # 超速：本地就拒，不发帧
        self.assertFalse(h.accepted)
        self.assertEqual(h.result_code, int(FaultCode.BAD_PARAM))


if __name__ == "__main__":
    unittest.main()
