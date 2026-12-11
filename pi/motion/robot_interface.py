"""RobotInterface：决策层唯一允许碰的"手"。

契约来源：`树莓派内部软件接口规范.md` §5.3。七件事，不多不少：
    move_distance / rotate / push / stop / emergency_stop / get_status / wait_result

三条不许破的规则：
  1. 决策层不拼字节、不碰 pyserial —— 一切经过这里；
  2. 每发一条都要有 SEQ，并且能被 MOTION_EVENT 对上号（STM32 是单任务，同时只有一条在跑）；
  3. 速度永远为正，方向靠 distance_mm 的符号表达（负 = 后推板作业）。
"""

from __future__ import annotations

import logging
import threading
import time

from communication import protocol as P

from .safety import SafetySupervisor
from .types import CommandHandle, FaultCode, MotionEvent, MotionLimits

log = logging.getLogger(__name__)

# STM32 的 result 码（proto.h RES_*）；与 FaultCode 是两个域，不能直接互转
RESULT_OK = 0x00
RES_CRC_CODE = 0x01
RES_BAD_PARAM_CODE = 0x02
RES_BUSY_CODE = 0x03
RESULT_ABORTED = 0x04

#: STM32 proto.h 的 motion result 枚举（0 = 完成）
RESULT_OK = 0x00
RESULT_ABORTED = 0x01


class RobotInterface:
    def __init__(self, link, limits: MotionLimits | None = None,
                 safety: SafetySupervisor | None = None, *,
                 clock=time.monotonic, sleep=time.sleep) -> None:
        self.link = link
        self.limits = limits or MotionLimits()
        self.clock = clock
        self._sleep = sleep
        self.safety = safety or SafetySupervisor(self.limits, clock=clock)

        self._lock = threading.Lock()
        self._seq = 0
        self._ack: dict[int, int] = {}
        self._active: dict[int, int] = {}     # seq -> msg_id（等 MOTION_EVENT 用）
        self._timeouts: dict[int, int] = {}
        self._done: dict[int, int] = {}       # seq -> MOTION_EVENT result
        self._stop_epoch = 0.0                # 最近一次 stop/estop 的时刻

    # ---- 内部：发一帧 ------------------------------------------------------
    def _next_seq(self) -> int:
        with self._lock:
            self._seq = (self._seq + 1) & 0xFFFF
            return self._seq

    def _send(self, msg_id: int, payload: bytes,
              timeout_ms: int | None = None, expect_event: bool = True) -> CommandHandle:
        """发一帧并登记句柄。

        句柄、超时都要在 send() 之前登记：FakeLink 会在 send 里就地回 ACK/事件，
        先发后登记就会丢（真串口虽然慢 10 ms，但没有理由留这个竞态）。
        """
        seq = self._next_seq()
        handle = CommandHandle(sequence_id=seq, sent_at=self.clock())

        def on_ack(result: int) -> None:
            with self._lock:
                self._ack[seq] = result

        with self._lock:
            if expect_event:
                self._active[seq] = int(msg_id)      # 只有会回 MOTION_EVENT 的指令才登记
            if timeout_ms is not None:
                self._timeouts[seq] = int(timeout_ms)
        self.link.send(msg_id, payload, on_ack, wait_ack=True)
        return handle

    def _collect(self) -> None:
        """把链路里已经到了的 MOTION_EVENT 收进来，标记对应句柄完成。"""
        while True:
            ev = self.link.take_motion_event() if hasattr(self.link, "take_motion_event") else None
            if ev is None:
                return
            self._on_event(MotionEvent(ev[0], ev[1]))

    def _on_event(self, ev: MotionEvent) -> None:
        with self._lock:
            seqs = [s for s, cmd in self._active.items() if cmd == ev.cmd]
        if not seqs:
            log.debug("MOTION_EVENT 无对应指令 cmd=0x%02X result=%d", ev.cmd, ev.result)
            return
        seq = seqs[0]
        with self._lock:
            self._active.pop(seq, None)
            self._done[seq] = int(ev.result)

    # ---- 七个 API ---------------------------------------------------------
    def move_distance(self, distance_mm: float, speed_mm_s: float,
                      timeout_ms: int | None = None) -> CommandHandle:
        err = self.safety.check_move(distance_mm, speed_mm_s)
        if err:
            return self._reject(err, FaultCode.BAD_PARAM)
        gate = self.safety.precheck(self.status())
        if gate:
            self.safety.log_fault(gate, "robot_api", "move_distance", "precheck")
            return self._reject("前置条件不满足", gate)

        speed = self.safety.cap_speed(speed_mm_s)
        h = self._send(P.MsgId.MOVE_DISTANCE, P.p_move_distance(distance_mm, speed),
                       timeout_ms or self.limits.timeout_for(distance_mm, speed))
        h.message = f"MOVE {distance_mm:.0f}mm @{speed:.0f}mm/s"
        return h

    def rotate(self, angle_cdeg: int, angular_speed_cdeg_s: int,
               timeout_ms: int | None = None) -> CommandHandle:
        angle_deg = angle_cdeg / 100.0
        w_deg_s = angular_speed_cdeg_s / 100.0
        err = self.safety.check_rotate(angle_deg, w_deg_s)
        if err:
            return self._reject(err, FaultCode.BAD_PARAM)
        gate = self.safety.precheck(self.status())
        if gate:
            self.safety.log_fault(gate, "robot_api", "rotate", "precheck")
            return self._reject("前置条件不满足", gate)

        # 转角按角速度算，最短也要给 400 ms
        budget = timeout_ms or max(
            400, int(abs(angle_deg) / max(w_deg_s, 1.0) * 1000) + self.limits.timeout_margin_ms)
        h = self._send(P.MsgId.ROTATE, P.p_rotate(angle_deg, w_deg_s), budget)
        h.message = f"ROTATE {angle_deg:.1f}° @{w_deg_s:.0f}°/s"
        return h

    def push(self, distance_mm: float, speed_mm_s: float,
             timeout_ms: int | None = None) -> CommandHandle:
        err = self.safety.check_push(distance_mm, speed_mm_s)
        if err:
            return self._reject(err, FaultCode.BAD_PARAM)
        gate = self.safety.precheck(self.status())
        if gate:
            self.safety.log_fault(gate, "robot_api", "push", "precheck")
            return self._reject("前置条件不满足", gate)

        speed = self.safety.cap_speed(speed_mm_s)
        # 推棋要留出"顶住不走"的时间，超时比纯运动宽 1.5 s
        budget = timeout_ms or (self.limits.timeout_for(distance_mm, speed) + 1500)
        h = self._send(P.MsgId.PUSH, P.p_push(distance_mm, speed), budget)
        h.message = f"PUSH {distance_mm:.0f}mm @{speed:.0f}mm/s"
        return h

    def set_end(self, end: int) -> CommandHandle:
        """告诉 STM32 哪一端是作业端（0=前，1=后）。前后镜像推板靠这条指令落地。"""
        if end not in (0, 1):
            return self._reject(f"end 只能是 0/1，收到 {end}", FaultCode.BAD_PARAM)
        h = self._send(P.MsgId.SET_END, P.p_set_end(end), 300, expect_event=False)
        h.message = f"SET_END {'后' if end else '前'}"
        return h

    def stop(self) -> None:
        """正常停车：同时作废所有在等结果的句柄，别让上层干等到超时。"""
        with self._lock:
            self._stop_epoch = self.clock()
            self._active.clear()
        self.link.send(P.MsgId.STOP, P.p_stop(), None, wait_ack=False)

    def emergency_stop(self) -> None:
        """不等 ACK，不限速，不查状态 —— 这是最后一道闸。"""
        with self._lock:
            self._stop_epoch = self.clock()
            self._active.clear()
            self._ack.clear()
            self._done.clear()
        self.link.emergency_stop()

    def get_status(self):
        return self.status()

    def status(self):
        st = self.link.status()
        return st

    # ---- 等结果 -----------------------------------------------------------
    def wait_result(self, handle: CommandHandle, timeout_ms: int | None = None) -> CommandHandle:
        """阻塞到 MOTION_EVENT / ACK 拒绝 / 堵转 / 超时 / 被 stop 打断。"""
        if handle.sequence_id < 0:
            return handle                      # 参数阶段就被拒了，没什么可等
        if handle.done():
            return handle

        seq = handle.sequence_id
        timeout_ms = timeout_ms or self._timeouts.get(seq, 3000)
        deadline = self.clock() + timeout_ms / 1000.0

        acked = False
        while self.clock() < deadline:
            # 先看是不是被 stop/estop 作废了：一秒都不用再等
            if self._stop_epoch and handle.sent_at <= self._stop_epoch:
                handle.completed = False
                handle.result_code = int(FaultCode.STOPPED)
                handle.message += " | 被 stop() 打断"
                return handle

            poll = getattr(self.link, "poll", None)
            if callable(poll):
                poll()
            self._collect()

            if not acked:
                with self._lock:
                    res = self._ack.pop(seq, None)
                if res is not None:
                    acked = True
                    handle.accepted = res == RESULT_OK
                    handle.mcu_result = res
                    handle.result_code = int(self._fault_from_mcu(res))
                    if not handle.accepted:
                        handle.completed = False
                        handle.message += f" | ACK 拒绝 result=0x{res:02X}"
                        return handle

            with self._lock:
                still = seq in self._active
                done_result = self._done.pop(seq, None)
            if done_result is not None:
                handle.completed = done_result == RESULT_OK
                handle.mcu_result = done_result
                handle.result_code = int(self._fault_from_mcu(done_result))
                if not handle.completed:
                    handle.message += f" | STM32 回报 result=0x{done_result:02X}"
                return handle
            if acked and not still:
                handle.completed = True
                handle.result_code = RESULT_OK
                return handle

            if self.safety.watch_stall(self.status()):
                self.safety.log_fault(FaultCode.STALL, "robot_api", "wait",
                                      "duty>85% and v<5mm/s")
                handle.completed = False
                handle.result_code = int(FaultCode.STALL)
                handle.message += " | 堵转"
                return handle

            self._sleep(0.002)

        handle.accepted = handle.accepted or acked
        handle.completed = False
        handle.result_code = int(FaultCode.TIMEOUT)
        handle.message += f" | 超时 {timeout_ms} ms"
        self.safety.log_fault(FaultCode.TIMEOUT, "robot_api", "wait", f"{timeout_ms}ms")
        return handle

    # ---- 辅助 -------------------------------------------------------------
    @staticmethod
    def _fault_from_mcu(res: int | None) -> FaultCode:
        """STM32 的 result 码 → 本地 FaultCode。两个域编号会撞，必须显式映射。"""
        if res in (None, RESULT_OK):
            return FaultCode.NONE
        if res == RES_BUSY_CODE:
            return FaultCode.BUSY
        if res == RES_BAD_PARAM_CODE:
            return FaultCode.BAD_PARAM
        if res == RES_CRC_CODE:
            return FaultCode.COMM_LOST
        return FaultCode.REJECTED

    def _reject(self, why: str, code: FaultCode) -> CommandHandle:
        log.warning("拒绝指令：%s", why)
        h = CommandHandle(sequence_id=-1, accepted=False, completed=False,
                          result_code=int(code), message=why)
        return h


# ---- 模块级默认实例（给决策层最省事的用法）--------------------------------
_default: RobotInterface | None = None


def configure(link, limits: MotionLimits | None = None,
              safety: SafetySupervisor | None = None) -> RobotInterface:
    global _default
    _default = RobotInterface(link, limits, safety)
    return _default


def _get() -> RobotInterface:
    if _default is None:
        raise RuntimeError("robot_interface 未 configure(link)；"
                           "实车请先建 Link，测试请用 motion.fake_link.FakeLink")
    return _default


def robot_move_distance(distance_mm: int, speed_mm_s: int, timeout_ms: int = 0) -> CommandHandle:
    return _get().move_distance(distance_mm, speed_mm_s, timeout_ms or None)


def robot_rotate(angle_cdeg: int, angular_speed_cdeg_s: int, timeout_ms: int = 0) -> CommandHandle:
    return _get().rotate(angle_cdeg, angular_speed_cdeg_s, timeout_ms or None)


def robot_push(distance_mm: int, speed_mm_s: int, timeout_ms: int = 0) -> CommandHandle:
    return _get().push(distance_mm, speed_mm_s, timeout_ms or None)


def robot_stop() -> None:
    _get().stop()


def robot_emergency_stop() -> None:
    _get().emergency_stop()


def robot_get_status():
    return _get().get_status()


def robot_wait_result(sequence_id: int, timeout_ms: int):
    """按 seq 等结果；没有句柄时返回 None（决策层自己保证成对使用）。"""
    return _get().wait_result(CommandHandle(sequence_id=sequence_id), timeout_ms)
