"""串口链路：RX / TX / REPORT 三线程 + ACK 重传 + 状态新鲜度。

契约：`树莓派 5 ↔ STM32 通信接口规范.md` 第九章。
关键设计（不要"优化"掉）：
  * RX 独立线程阻塞读，绝不在主循环里 read()；
  * TX 单独线程 + 队列，主循环只投递不等待；
  * STATUS 只保留最新一份，禁止排进队列；
  * 重传复用同一个 SEQ（STM32 侧据此去重）。
"""

from __future__ import annotations

import logging
import queue
import threading
import time
from dataclasses import dataclass
from typing import Callable

import serial  # pyserial

from . import protocol as P

log = logging.getLogger(__name__)


@dataclass
class _Pending:
    msg_id: int
    payload: bytes
    seq: int
    deadline: float
    retries: int
    future: "Callable[[int], None] | None"


class Link:
    def __init__(self, port: str, baud: int = 115200, *, ack_timeout_ms: int = 200,
                 retry_times: int = 3, stale_ms: int = 100) -> None:
        self._ser = serial.Serial(port, baud, timeout=0)
        self._parser = P.FrameParser()
        self._tx_q: "queue.Queue[tuple[int, bytes, Callable[[int], None] | None]]" = queue.Queue(maxsize=32)
        self._pending: dict[int, _Pending] = {}
        self._seq = 0
        self._lock = threading.Lock()
        self._stop = threading.Event()

        self._ack_timeout = ack_timeout_ms / 1000.0
        self._retry_times = retry_times
        self._stale = stale_ms / 1000.0

        self._status: P.StatusPayload | None = None
        self._status_ts = 0.0
        self.last_motion_event: tuple[int, int] | None = None
        self.fault_flags = 0

        # 运动层（motion.RobotInterface）从这里取 MOTION_EVENT：
        # 队列只放"走完了/失败了"，深度 64 足够，满了宁可丢也不阻塞 RX 线程。
        self.motion_events: "queue.Queue[tuple[int, int]]" = queue.Queue(maxsize=64)

        self._threads = [
            threading.Thread(target=self._rx_loop, name="rx", daemon=True),
            threading.Thread(target=self._tx_loop, name="tx", daemon=True),
            threading.Thread(target=self._report_loop, name="report", daemon=True),
        ]
        for t in self._threads:
            t.start()

    # ---- 生命周期 ---------------------------------------------------------
    def close(self) -> None:
        self._stop.set()
        for t in self._threads:
            t.join(timeout=1.0)
        self._ser.close()

    # ---- 发送 -------------------------------------------------------------
    def send(self, msg_id: int, payload: bytes, callback: "Callable[[int], None] | None" = None,
             *, wait_ack: bool = True) -> None:
        with self._lock:
            self._seq = (self._seq + 1) & 0xFFFF
            seq = self._seq
        if wait_ack:
            with self._lock:
                self._pending[seq] = _Pending(msg_id, payload, seq,
                                              time.monotonic() + self._ack_timeout, 0, callback)
        try:
            self._tx_q.put_nowait((msg_id, payload, seq))
        except queue.Full:
            log.error("[FAULT] code=B-F06 stage=tx action=drop_queue_full")
            with self._lock:
                self._pending.pop(seq, None)

    def emergency_stop(self) -> None:
        """不等 ACK：0x15 是最高优先级，TX 队列满了也要插队。"""
        self._ser.write(P.pack_frame(P.MsgId.EMERGENCY_STOP, 0xFFFF, b""))

    # ---- 状态 -------------------------------------------------------------
    def status(self) -> P.StatusPayload | None:
        st, ts = self._status, self._status_ts
        if st is None or (time.monotonic() - ts) > self._stale:
            return None
        return st

    # ---- 运动层要用的两个口子 --------------------------------------------
    def take_motion_event(self) -> "tuple[int, int] | None":
        """非阻塞取一条 MOTION_EVENT；没有就返回 None。"""
        try:
            return self.motion_events.get_nowait()
        except queue.Empty:
            return None

    def poll(self) -> None:
        """真链路由 RX 线程喂数据，这里不需要做什么；留给 RobotInterface 统一调用。"""

    # ---- 线程 -------------------------------------------------------------
    def _rx_loop(self) -> None:
        last_byte = time.monotonic()
        while not self._stop.is_set():
            try:
                n = self._ser.in_waiting
                if n == 0:
                    time.sleep(0.002)
                    if time.monotonic() - last_byte > 0.02:
                        self._parser.reset()
                    continue
                data = self._ser.read(n)
                last_byte = time.monotonic()
                for frame in self._parser.feed(data):
                    self._dispatch(frame)
            except serial.SerialException as e:
                log.error("[FAULT] code=B-F06 stage=rx err=%s", e)
                time.sleep(0.5)

    def _dispatch(self, f: P.Frame) -> None:
        if f.msg_id == P.MsgId.ACK and len(f.payload) >= 3:
            acked_seq, result = struct_unpack_ack(f.payload)
            with self._lock:
                pend = self._pending.pop(acked_seq, None)
            if pend and pend.future:
                pend.future(result)
            elif result not in (P.ResultCode.OK,):
                log.warning("ACK seq=%d result=0x%02X", acked_seq, result)
        elif f.msg_id == P.MsgId.STATUS:
            try:
                self._status = P.parse_status(f.payload)
                self._status_ts = time.monotonic()
                self.fault_flags = self._status.fault_flags
            except ValueError as e:
                log.error("[FAULT] code=B-F07 stage=status err=%s", e)
        elif f.msg_id == P.MsgId.MOTION_EVENT and len(f.payload) >= 2:
            self.last_motion_event = (f.payload[0], f.payload[1])
            try:
                self.motion_events.put_nowait(self.last_motion_event)
            except queue.Full:
                log.warning("motion_events 队列满，丢弃 cmd=0x%02X", f.payload[0])
        elif f.msg_id == P.MsgId.FAULT_EVENT and len(f.payload) >= 1:
            log.error("[FAULT] stage=mcu code=0x%02X", f.payload[0])
            self.fault_flags |= 1 << 31

    def _tx_loop(self) -> None:
        while not self._stop.is_set():
            try:
                msg_id, payload, seq = self._tx_q.get(timeout=0.05)
            except queue.Empty:
                self._check_retries()
                continue
            try:
                self._ser.write(P.pack_frame(msg_id, seq, payload))
            except serial.SerialException as e:
                log.error("[FAULT] code=B-F06 stage=tx err=%s", e)

    def _check_retries(self) -> None:
        now = time.monotonic()
        with self._lock:
            expired = [p for p in self._pending.values() if p.deadline <= now]
        for p in expired:
            if p.retries >= self._retry_times:
                with self._lock:
                    self._pending.pop(p.seq, None)
                log.error("[FAULT] code=B-F06 stage=ack action=give_up msg=0x%02X", p.msg_id)
                if p.future:
                    p.future(0xFF)
                continue
            p.retries += 1
            p.deadline = now + self._ack_timeout * (1 + p.retries)  # 200/400/600 ms 退避
            try:
                self._tx_q.put_nowait((p.msg_id, p.payload, p.seq))
            except queue.Full:
                pass

    def _report_loop(self) -> None:
        """20 Hz 心跳 + 每 1 s 一次 QUERY（保证 STATUS 流不断）。"""
        tick = 0
        while not self._stop.is_set():
            time.sleep(0.05)
            tick += 1
            self.send(P.MsgId.HEARTBEAT, P.p_heartbeat())
            if tick % 20 == 0:
                self.send(P.MsgId.QUERY, P.p_query())


def struct_unpack_ack(payload: bytes) -> tuple[int, int]:
    import struct
    seq, result = struct.unpack_from("<HB", payload, 0)
    return seq, result
