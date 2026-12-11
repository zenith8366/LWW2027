"""UART 帧协议：CRC、打包、解析状态机、STATUS 解码。

契约来源：`树莓派 5 ↔ STM32 通信接口规范.md` 第三、四章。
  帧 = SOF(0xAA 0x55) | VER(1) | MSG_ID(1) | SEQ(2) | LEN(2) | Payload(LEN) | CRC16(2)
  小端；LEN ≤ 64；CRC16/MODBUS（初值 0xFFFF，多项式 0xA001，反射）
"""

from __future__ import annotations

import struct
from dataclasses import dataclass
from enum import IntEnum

SOF1, SOF2 = 0xAA, 0x55
VER = 0x01
MAX_PAYLOAD = 64
HDR_LEN = 6          # VER + MSG_ID + SEQ + LEN
CRC_LEN = 2
STATUS_LEN = 49      # 与 firmware/Core/Inc/proto.h 的 STATUS 布局必须一致


class MsgId(IntEnum):
    HEARTBEAT = 0x01
    SPEED = 0x10
    MOVE_DISTANCE = 0x11
    ROTATE = 0x12
    PUSH = 0x13
    STOP = 0x14
    EMERGENCY_STOP = 0x15
    SET_END = 0x16
    RESET_ODOM = 0x17
    QUERY = 0x18
    CLEAR_FAULT = 0x19
    ACK = 0x80
    STATUS = 0x81
    MOTION_EVENT = 0x82
    FAULT_EVENT = 0x83


class ResultCode(IntEnum):
    OK = 0x00
    CRC_ERROR = 0x01
    BAD_PARAM = 0x02
    BUSY = 0x03
    REJECTED = 0x04


def crc16_modbus(data: bytes, crc: int = 0xFFFF) -> int:
    for b in data:
        crc ^= b
        for _ in range(8):
            crc = (crc >> 1) ^ 0xA001 if crc & 1 else crc >> 1
    return crc & 0xFFFF


def pack_frame(msg_id: int, seq: int, payload: bytes = b"") -> bytes:
    if len(payload) > MAX_PAYLOAD:
        raise ValueError(f"payload 超长 {len(payload)} > {MAX_PAYLOAD}")
    body = struct.pack("<BBHH", VER, int(msg_id), seq & 0xFFFF, len(payload)) + payload
    return bytes((SOF1, SOF2)) + body + struct.pack("<H", crc16_modbus(body))


@dataclass(frozen=True)
class Frame:
    msg_id: int
    seq: int
    payload: bytes

    def unpack(self, fmt: str) -> tuple:
        return struct.unpack(fmt, self.payload)


# ---- 载荷构造 -------------------------------------------------------------
def p_heartbeat() -> bytes:
    return b""


def p_speed(vx_mm_s: float, vy_mm_s: float, w_deg_s: float) -> bytes:
    return struct.pack("<hhh", round(vx_mm_s), round(vy_mm_s), round(w_deg_s * 100))


def p_move_distance(distance_mm: float, speed_mm_s: float) -> bytes:
    """distance_mm 为负 = 用后推板倒推（不是倒车避险，是正常作业）。"""
    if speed_mm_s <= 0:
        raise ValueError("speed 必须为正，方向由 distance_mm 的符号表达")
    return struct.pack("<ih", round(distance_mm), round(speed_mm_s))


def p_rotate(angle_deg: float, w_deg_s: float) -> bytes:
    return struct.pack("<ih", round(angle_deg * 100), round(w_deg_s * 100))


def p_push(distance_mm: float, speed_mm_s: float) -> bytes:
    return p_move_distance(distance_mm, speed_mm_s)


def p_stop() -> bytes:
    return b""


def p_set_end(end: int) -> bytes:
    """声明哪一端是作业端：0=前（+X），1=后（-X）。1 字节，与 STM32 的 MSG_SET_END 对齐。

    注意：firmware/Core/Src/main.c 目前对 MSG_SET_END 只回 ACK（运动闭环是骨架），
    所以车身侧要等电控把 SET_END 接进 motion 模块之后才真正生效；协议层先按文档发出去。
    """
    if end not in (0, 1):
        raise ValueError("end 只能是 0（前）或 1（后）")
    return struct.pack("<B", end)



def p_emergency() -> bytes:
    return b""


def p_reset_odom() -> bytes:
    return b""


def p_query() -> bytes:
    return b""


def p_clear_fault() -> bytes:
    return b""


# ---- STATUS 解码 ----------------------------------------------------------
@dataclass
class StatusPayload:
    seq: int
    timestamp_ms: int
    battery_mv: int
    fault_flags: int
    odom_x_mm: int
    odom_y_mm: int
    yaw_mdeg: int
    vx_mm_s: int
    w_mdeg_s: int
    duty: tuple[int, int, int, int]

    @property
    def yaw_deg(self) -> float:
        return self.yaw_mdeg / 1000.0


def parse_status(payload: bytes) -> StatusPayload:
    if len(payload) != STATUS_LEN:
        raise ValueError(f"STATUS 长度 {len(payload)} != {STATUS_LEN}（与 proto.h 不一致）")
    seq, ts, batt, fault = struct.unpack_from("<HIHI", payload, 0)
    ox, oy, yaw = struct.unpack_from("<iii", payload, 12)
    vx, w = struct.unpack_from("<hh", payload, 24)
    duty = struct.unpack_from("<HHHH", payload, 28)
    return StatusPayload(seq, ts, batt, fault, ox, oy, yaw, vx, w, duty)


# ---- 解析状态机 -----------------------------------------------------------
class FrameParser:
    """逐字节喂入。字节间隔 >20 ms 由上层调用 reset()（通信规范 §9.2）。"""

    def __init__(self) -> None:
        self._buf = bytearray()
        self._need_total = 0      # 0 表示尚未读到长度字段
        self._expect_sof2 = False
        self.dropped = 0

    def reset(self) -> None:
        self._buf.clear()
        self._need_total = 0
        self._expect_sof2 = False

    def feed(self, data: bytes) -> list[Frame]:
        out: list[Frame] = []
        for b in data:
            if self._expect_sof2:
                self._expect_sof2 = False
                if b == SOF2:
                    self._buf.clear()
                    self._buf.append(SOF1)
                    self._buf.append(SOF2)
                elif b == SOF1:
                    self._expect_sof2 = True
                continue

            if b == SOF1:
                self._expect_sof2 = True
                continue

            if not self._buf:
                continue  # 还没同步到帧头，丢弃

            self._buf.append(b)
            body_len = len(self._buf) - 2

            if body_len == HDR_LEN:
                ver, _msg, _seq, plen = struct.unpack_from("<BBHH", self._buf, 2)
                if ver != VER or plen > MAX_PAYLOAD:
                    self.dropped += 1
                    self.reset()
                    continue
                self._need_total = 2 + HDR_LEN + plen + CRC_LEN

            if self._need_total and len(self._buf) == self._need_total:
                frame = self._try_decode()
                if frame is None:
                    self.dropped += 1
                else:
                    out.append(frame)
                self.reset()
        return out

    def _try_decode(self) -> Frame | None:
        body = bytes(self._buf[2:-2])
        (crc_rx,) = struct.unpack("<H", self._buf[-2:])
        if crc16_modbus(body) != crc_rx:
            return None
        ver, msg_id, seq, plen = struct.unpack_from("<BBHH", body, 0)
        return Frame(msg_id, seq, body[HDR_LEN:HDR_LEN + plen])
