"""运动安全联锁：发指令前查、执行中盯、出事按附录 B 的编号留痕。

这一层不产生运动，只做否决与降级：
  * 发之前 —— STATUS 是否新鲜、电池是否够、MCU 有没有报故障、参数是否越界；
  * 执行中 —— 占空比 >85% 且轮速 <5 mm/s 持续 400 ms 判堵转（B-F09）；
  * 出事后 —— 统一打 `[FAULT] code=B-Fxx stage=... action=... result=...`。
"""

from __future__ import annotations

import logging
import time

from .types import FAULT_TO_SPEC, FaultCode, MotionLimits

log = logging.getLogger(__name__)


class SafetySupervisor:
    def __init__(self, limits: MotionLimits, cfg: dict | None = None, *,
                 clock=time.monotonic) -> None:
        cfg = cfg or {}
        self.limits = limits
        self.clock = clock

        self.battery_warn_v = float(cfg.get("battery_warn_v", 10.8))
        self.battery_stop_v = float(cfg.get("battery_stop_v", 10.0))
        self.stall_duty_pct = float(cfg.get("stall_duty_pct", 85))
        self.stall_speed_mm_s = float(cfg.get("stall_speed_mm_s", 5))
        self.stall_hold_ms = int(cfg.get("stall_hold_ms", 400))

        self._slow_until = 0.0        # 欠压降速的截止时刻
        self._stall_since: float | None = None
        self._last_stall_hit = 0.0

    # ---- 发指令前的四道门 -------------------------------------------------
    def precheck(self, status, *, require_status: bool = True) -> FaultCode | None:
        """返回 None 表示放行；否则就是否决原因。

        新鲜度不在这里判：Link.status() 已经按 comm.stale_ms 返回 None，
        两处各设一个阈值只会让人搞不清到底谁在拦。
        """
        if status is None:
            if require_status:
                return FaultCode.STATUS_STALE
            return None

        if status.fault_flags:
            # bit31 由 FAULT_EVENT 置位，其余位是 STM32 自己的故障位
            return FaultCode.MCU_FAULT

        volts = status.battery_mv / 1000.0
        if volts and volts < self.battery_stop_v:
            return FaultCode.BATTERY
        if volts and volts < self.battery_warn_v and self.clock() > self._slow_until:
            # 降速 20 s，不复位就一直是低速，直到电压回到 warn 以上
            self._slow_until = self.clock() + 20.0
            log.warning("[FAULT] code=B-F08 stage=safety action=speed_limit volts=%.2f", volts)
        return None

    def cap_speed(self, speed_mm_s: float) -> float:
        """欠压窗口内砍一半速度；下限仍由 MotionLimits 把关。"""
        if self.clock() < self._slow_until:
            return max(self.limits.min_speed_mm_s, speed_mm_s * 0.5)
        return speed_mm_s

    # ---- 执行中盯堵转 -----------------------------------------------------
    def watch_stall(self, status) -> bool:
        """返回 True 表示判定堵转。用持续时长而不是瞬时值，避免起步误判。"""
        if status is None:
            return False
        duty_pct = max(status.duty) / 65535.0 * 100.0 if status.duty else 0.0
        slow = abs(status.vx_mm_s) < self.stall_speed_mm_s
        hot = duty_pct > self.stall_duty_pct
        now = self.clock()

        if hot and slow:
            if self._stall_since is None:
                self._stall_since = now
            elif (now - self._stall_since) * 1000.0 >= self.stall_hold_ms:
                self._stall_since = None
                self._last_stall_hit = now
                return True
        else:
            self._stall_since = None
        return False

    @property
    def last_stall_ts(self) -> float:
        return self._last_stall_hit

    # ---- 参数校验（越界即拒，不发出去）-----------------------------------
    def check_move(self, distance_mm: float, speed_mm_s: float) -> str | None:
        return (self.limits.check_distance(distance_mm, push=False)
                or self.limits.check_speed(speed_mm_s, push=False))

    def check_push(self, distance_mm: float, speed_mm_s: float) -> str | None:
        return (self.limits.check_distance(distance_mm, push=True)
                or self.limits.check_speed(speed_mm_s, push=True))

    def check_rotate(self, angle_deg: float, w_deg_s: float) -> str | None:
        return self.limits.check_angle(angle_deg, w_deg_s)

    # ---- 留痕 -------------------------------------------------------------
    @staticmethod
    def log_fault(code: FaultCode, stage: str, action: str, result: str = "") -> None:
        spec = FAULT_TO_SPEC.get(code, "")
        log.error("[FAULT] code=%s stage=%s action=%s result=%s",
                  spec or f"0x{int(code):02X}", stage, action, result or "-")
