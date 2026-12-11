"""假 STM32：在 PC 上把 RobotInterface 跑起来，不需要板子。

行为对齐 firmware/Core/Src/proto.c：
  * 收到帧先回 ACK(seq, result)，MOVE/ROTATE/PUSH 之后再回 MOTION_EVENT(cmd, result)；
  * 单任务：上一条没走完时，新指令回 BUSY；
  * STATUS 20 Hz 流，坏掉的场景（丢帧、堵转、欠压）由参数注入。

时间可注入：FakeClock 让测试用虚拟时间跑完 5 s 的推棋，实际只花几毫秒。
"""

from __future__ import annotations

import struct
from collections import deque

from communication import protocol as P

from .types import FaultCode


class FakeClock:
    def __init__(self, t0: float = 1000.0) -> None:
        self.t = t0

    def __call__(self) -> float:
        return self.t

    def sleep(self, dt: float) -> None:
        self.t += max(dt, 0.0)

    def advance(self, dt: float) -> None:
        self.t += dt


class FakeLink:
    """与 communication.link.Link 同名的四个方法：send / emergency_stop / status / take_motion_event。"""

    def __init__(self, clock: FakeClock, *, ack_ms: int = 10, latency_scale: float = 1.0,
                 battery_mv: int = 12000, fault_flags: int = 0,
                 drop_ack: bool = False, busy: bool = False,
                 stall_after_s: float | None = None, duty: int = 0,
                 never_finish: bool = False, drop_status_after_s: float | None = None) -> None:
        self.clock = clock
        self.ack_ms = ack_ms
        self.latency_scale = latency_scale
        self.battery_mv = battery_mv
        self.fault_flags = fault_flags
        self.drop_ack = drop_ack
        self.busy = busy
        self.never_finish = never_finish
        self.duty = duty
        self.stall_after_s = stall_after_s
        self.drop_status_after_s = drop_status_after_s
        self._last_ack: tuple[int, int] | None = None

        self.sent: list[tuple[int, bytes, int, float]] = []
        self._due: list[tuple[float, str, object]] = []
        self._events: deque[tuple[int, int]] = deque()
        self._status: P.StatusPayload | None = None
        self._status_t = clock()
        self._busy_until = 0.0
        self.odom_x = 0.0
        self.vx = 0.0
        self.estopped = False
        self.stopped = 0
        self._refresh_status()

    # ---- 与 Link 对齐的接口 ------------------------------------------------
    def send(self, msg_id: int, payload: bytes, callback=None, *, wait_ack: bool = True) -> None:
        seq = len(self.sent) + 1
        self.sent.append((int(msg_id), payload, seq, self.clock()))
        if self.estopped and msg_id != P.MsgId.EMERGENCY_STOP:
            if callback:
                callback(P.ResultCode.REJECTED)
            return

        result = P.ResultCode.OK
        if self.busy or self.clock() < self._busy_until:
            result = P.ResultCode.BUSY
        if not self.drop_ack:
            self._due.append((self.clock() + self.ack_ms / 1000.0, "ack", (seq, result)))
        if callback:
            # 回调也要等虚拟时间推进，放在 pump 里统一触发
            self._due.append((self.clock() + self.ack_ms / 1000.0, "cb", (callback, result)))

        if result == P.ResultCode.OK and msg_id in (P.MsgId.MOVE_DISTANCE, P.MsgId.ROTATE, P.MsgId.PUSH):
            dur = self._duration(msg_id, payload) * self.latency_scale
            if self.never_finish:
                self._busy_until = float("inf")
            else:
                self._busy_until = self.clock() + dur
                self._due.append((self._busy_until, "event", (int(msg_id), RESULT_OK)))

    def emergency_stop(self) -> None:
        self.estopped = True
        self._busy_until = 0.0
        self._events.clear()

    def stop(self) -> None:
        self.stopped += 1
        self._busy_until = 0.0

    def status(self):
        if self.drop_status_after_s is not None and self.clock() > self.drop_status_after_s:
            return None          # 模拟 STATUS 断流（B-F06）
        self._refresh_status()
        self._status_t = self.clock()
        return self._status

    def take_motion_event(self):
        return self._events.popleft() if self._events else None

    def poll(self) -> None:
        now = self.clock()
        keep: list[tuple[float, str, object]] = []
        for t, kind, payload in sorted(self._due, key=lambda x: x[0]):
            if t > now:
                keep.append((t, kind, payload))
                continue
            if kind == "ack":
                seq, res = payload            # type: ignore[misc]
                self._last_ack = (seq, res)
            elif kind == "cb":
                cb, res = payload             # type: ignore[misc]
                cb(res)
            elif kind == "event":
                cmd, res = payload            # type: ignore[misc]
                self._events.append((cmd, res))
                self.vx = 0.0
        self._due = keep

    # ---- 内部 -------------------------------------------------------------
    def _duration(self, msg_id: int, payload: bytes) -> float:
        if msg_id == P.MsgId.MOVE_DISTANCE or msg_id == P.MsgId.PUSH:
            dist, speed = struct.unpack("<ih", payload)
            return abs(dist) / max(speed, 1) + 0.15      # +加减速
        angle_cdeg, w_cdeg = struct.unpack("<ih", payload)
        return abs(angle_cdeg) / max(w_cdeg, 1) + 0.1

    def _refresh_status(self) -> None:
        fault = self.fault_flags
        if self.stall_after_s is not None and self.clock() > self.stall_after_s:
            self.vx = 0.0        # 堵转只体现为「占空比高但不动」，不置故障位
        self._status = P.StatusPayload(
            seq=0, timestamp_ms=int(self.clock() * 1000),
            battery_mv=self.battery_mv, fault_flags=fault,
            odom_x_mm=int(self.odom_x), odom_y_mm=0, yaw_mdeg=0,
            vx_mm_s=int(self.vx), w_mdeg_s=0,
            duty=(self.duty, self.duty, self.duty, self.duty),
        )


RESULT_OK = 0x00
