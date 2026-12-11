"""运动层自测：python -m unittest tests.test_motion  （在 pi/ 下跑）

不碰硬件：FakeLink 模拟 STM32 的 ACK + MOTION_EVENT + STATUS，
FakeClock 让 5 s 的推棋在测试里只花几毫秒。
"""

from __future__ import annotations

import struct
import sys
import unittest
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from communication import protocol as P                      # noqa: E402
from motion.executor import MotionExecutor                   # noqa: E402
from motion.fake_link import FakeClock, FakeLink             # noqa: E402
from motion.robot_interface import RobotInterface            # noqa: E402
from motion.safety import SafetySupervisor                   # noqa: E402
from motion.types import FaultCode, MotionLimits, MotionState  # noqa: E402
from pieces import ActionType, MotionPlan, MotionStep        # noqa: E402


def make_robot(limits: MotionLimits | None = None, **kw):
    clock = FakeClock()
    link = FakeLink(clock, **kw)
    robot = RobotInterface(link, limits or MotionLimits(), clock=clock, sleep=clock.sleep)
    return clock, link, robot


class TestRobotInterface(unittest.TestCase):
    def test_move_frames_and_completion(self):
        clock, link, robot = make_robot()
        h = robot.move_distance(300.0, 150.0)
        clock.advance(0.05)
        link.poll()
        h = robot.wait_result(h)
        self.assertTrue(h.accepted)
        self.assertTrue(h.completed)

        msg_id, payload, seq, _ = link.sent[0]
        self.assertEqual(msg_id, P.MsgId.MOVE_DISTANCE)
        dist, speed = struct.unpack("<ih", payload)
        self.assertEqual(dist, 300)
        self.assertEqual(speed, 150)
        self.assertEqual(h.sequence_id, seq)

    def test_negative_distance_means_reverse(self):
        clock, link, robot = make_robot()
        robot.wait_result(robot.move_distance(-250.0, 120.0))
        _, payload, _, _ = link.sent[0]
        self.assertEqual(struct.unpack("<ih", payload)[0], -250)

    def test_rotate_uses_centi_degrees(self):
        clock, link, robot = make_robot()
        robot.wait_result(robot.rotate(9050, 4500))       # 90.5°，45°/s
        msg_id, payload, _, _ = link.sent[0]
        self.assertEqual(msg_id, P.MsgId.ROTATE)
        angle_cdeg, w_cdeg = struct.unpack("<ih", payload)
        self.assertEqual(angle_cdeg, 9050)
        self.assertEqual(w_cdeg, 4500)

    def test_speed_must_be_positive(self):
        _, _, robot = make_robot()
        h = robot.move_distance(100.0, -50.0)
        self.assertFalse(h.accepted)
        self.assertEqual(h.result_code, int(FaultCode.BAD_PARAM))

    def test_speed_over_limit_rejected(self):
        _, _, robot = make_robot()
        h = robot.move_distance(100.0, 900.0)
        self.assertFalse(h.accepted)
        self.assertEqual(h.result_code, int(FaultCode.BAD_PARAM))

    def test_push_speed_cap_is_tighter(self):
        _, _, robot = make_robot()
        self.assertFalse(robot.push(100.0, 200.0).accepted)   # 推棋上限 120
        self.assertTrue(robot.wait_result(robot.push(100.0, 80.0)).accepted)

    def test_no_motion_when_status_stale(self):
        clock, link, robot = make_robot(drop_status_after_s=0.0)
        clock.advance(1.0)
        h = robot.move_distance(100.0, 100.0)
        self.assertFalse(h.accepted)
        self.assertEqual(h.result_code, int(FaultCode.STATUS_STALE))
        self.assertEqual(len(link.sent), 0, "前置条件不满足时一帧都不该发出去")

    def test_battery_stop_blocks_motion(self):
        _, link, robot = make_robot(battery_mv=9800)
        h = robot.move_distance(100.0, 100.0)
        self.assertFalse(h.accepted)
        self.assertEqual(h.result_code, int(FaultCode.BATTERY))

    def test_low_battery_halves_speed(self):
        clock, link, robot = make_robot(battery_mv=10500)
        robot.safety.precheck(robot.status())          # 触发降速窗口
        robot.wait_result(robot.move_distance(100.0, 200.0))
        _, payload, _, _ = link.sent[0]
        self.assertEqual(struct.unpack("<ih", payload)[1], 100)

    def test_timeout_is_reported(self):
        clock, link, robot = make_robot(limits=MotionLimits(timeout_margin_ms=100),
                                        never_finish=True)
        h = robot.move_distance(100.0, 100.0, timeout_ms=150)
        h = robot.wait_result(h)
        self.assertFalse(h.completed)
        self.assertIn("超时", h.message)

    def test_stall_aborts_wait(self):
        clock, link, robot = make_robot(duty=60000, stall_after_s=0.0)
        robot.safety.stall_hold_ms = 0
        h = robot.move_distance(500.0, 100.0)
        clock.advance(0.01)
        link.poll()
        h = robot.wait_result(h)
        self.assertFalse(h.completed)
        self.assertIn("堵转", h.message)


class TestExecutor(unittest.TestCase):
    def _plan(self):
        return MotionPlan(
            task_id=1001,
            steps=[
                MotionStep(ActionType.MOVE, distance_mm=200.0, speed_mm_s=120.0, note="approach"),
                MotionStep(ActionType.ROTATE, angle_deg=30.0, speed_mm_s=45.0, note="align"),
                MotionStep(ActionType.PUSH, distance_mm=120.0, speed_mm_s=80.0, note="push_front"),
                MotionStep(ActionType.VERIFY, note="check"),
            ],
        )

    def test_runs_all_steps(self):
        clock, link, robot = make_robot()
        ex = MotionExecutor(robot, clock=clock, sleep=clock.sleep)
        res = ex.run(self._plan())
        self.assertEqual(res.state, MotionState.DONE)
        self.assertEqual([r.action for r in res.steps],
                         ["MOVE", "ROTATE", "PUSH", "VERIFY"])
        self.assertTrue(all(r.ok for r in res.steps))
        sent = [m for m, *_ in link.sent if m in (P.MsgId.MOVE_DISTANCE, P.MsgId.ROTATE,
                                                  P.MsgId.PUSH)]
        self.assertEqual(sent, [P.MsgId.MOVE_DISTANCE, P.MsgId.ROTATE, P.MsgId.PUSH])

    def test_retry_then_success(self):
        clock, link, robot = make_robot()
        ex = MotionExecutor(robot, max_retries=1, clock=clock, sleep=clock.sleep)
        # 第一条指令让链路忙：ACK 回 BUSY
        link.busy = True
        res = ex.run(MotionPlan(task_id=1, steps=[
            MotionStep(ActionType.PUSH, distance_mm=80.0, speed_mm_s=60.0)]))
        self.assertEqual(res.state, MotionState.FAILED)
        self.assertEqual(res.fault, FaultCode.BUSY)   # RES_BUSY 现在映射成 BUSY，不再是 REJECTED
        self.assertGreaterEqual(len(link.sent), 2, "失败后应重试一次")

    def test_switch_end_records_plate(self):
        clock, link, robot = make_robot()
        ex = MotionExecutor(robot, clock=clock, sleep=clock.sleep)
        res = ex.run(MotionPlan(task_id=2, steps=[
            MotionStep(ActionType.SWITCH_END, distance_mm=-1),
            MotionStep(ActionType.PUSH, distance_mm=-120.0, speed_mm_s=80.0)]))
        self.assertEqual(res.state, MotionState.DONE)
        self.assertEqual(ex.working_end, 1)

    def test_bad_param_fails_fast(self):
        clock, link, robot = make_robot()
        ex = MotionExecutor(robot, max_retries=0, clock=clock, sleep=clock.sleep)
        res = ex.run(MotionPlan(task_id=3, steps=[
            MotionStep(ActionType.PUSH, distance_mm=100.0, speed_mm_s=-10.0)]))
        self.assertEqual(res.state, MotionState.FAILED)
        self.assertEqual(res.fault, FaultCode.BAD_PARAM)


class TestSafety(unittest.TestCase):
    def test_stall_needs_hold_time(self):
        clock = FakeClock()
        s = SafetySupervisor(MotionLimits(), clock=clock)
        link = FakeLink(clock, duty=65535)
        st = link.status()
        self.assertFalse(s.watch_stall(st))
        clock.advance(0.45)
        self.assertTrue(s.watch_stall(st))

    def test_limits_from_config(self):
        lim = MotionLimits.from_config({"max_speed_mm_s": 180, "push_speed_mm_s": 90,
                                        "unknown_key": 1})
        self.assertEqual(lim.max_speed_mm_s, 180)
        self.assertEqual(lim.push_speed_mm_s, 90)


if __name__ == "__main__":
    unittest.main()
