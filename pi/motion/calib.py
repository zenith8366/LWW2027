"""电机正反一致性：把「我们想走的速度/距离」换算成「实际该发的速度/距离」。

为什么需要这一层：
  四台 JGB37-520 是同型号，但减速箱背隙、齿槽转矩、H 桥压降会让**正转和反转差 1~5%**。
  车上真正闭环的是 STM32（电流环 1 kHz），Pi 只管发语义速度。所以 Pi 能做、也只有 Pi 该做的
  只有两件事：

    1. 速度微调 —— 同一个 v_cmd，前进和后退乘不同系数（左右取均值，差的那点交给航向环修）；
    2. 距离微调 —— 让「推 760 mm」真的是 760 mm。3% 的标定误差跑 1.5 m 就是 45 mm，
       正好把推板 280 − 三枚 201 = 每侧 39 mm 的余量吃干净。

标定方法（10 分钟，见 docs/03-软件通信/电机正反标定.md）：
  直线 2 m 往返各 5 次，记实际距离/时间，取均值，k = 目标 / 实测。

注意：`1.0` 表示不修。**没标定过就保持 1.0**，别用一个猜出来的系数把车调歪。
"""

from __future__ import annotations

from dataclasses import dataclass

DIR_FWD = 1
DIR_REV = -1


def direction_of(value: float) -> int:
    """按符号判正反；0 当正向（距离 0 时系数无所谓）。"""
    return DIR_REV if value < 0 else DIR_FWD


@dataclass(frozen=True)
class AxisTrim:
    """单侧轮的正/反系数。distance 用同一个数（STEPS_PER_MM 由固件换算）。"""

    fwd: float = 1.0
    rev: float = 1.0

    def scale(self, direction: int) -> float:
        k = self.rev if direction == DIR_REV else self.fwd
        return k if k > 0 else 1.0

    @classmethod
    def from_dict(cls, raw: dict | None) -> "AxisTrim":
        raw = raw or {}
        return cls(fwd=float(raw.get("fwd", 1.0)), rev=float(raw.get("rev", 1.0)))


@dataclass(frozen=True)
class PreloadCfg:
    """推棋起步的预紧脉冲：先把背隙贴死，再上主推。

    背隙 1~2°（轮径 65 → 约 1.1~2.3 mm 空程），不预紧的话起步前 30~80 ms 车是"空转"的，
    距离控制会少走那么多。
    """

    ms: int = 0          # 默认不预紧：没标定过的车不要凭空多走 3 mm
    speed_mm_s: float = 30.0
    distance_mm: float = 3.0

    def enabled(self) -> bool:
        return self.ms > 0 and self.distance_mm > 0 and self.speed_mm_s > 0

    @classmethod
    def from_dict(cls, raw: dict | None) -> "PreloadCfg":
        raw = raw or {}
        return cls(ms=int(raw.get("ms", 100)),
                   speed_mm_s=float(raw.get("speed_mm_s", 30.0)),
                   distance_mm=float(raw.get("distance_mm", 3.0)))


@dataclass(frozen=True)
class MotorCalib:
    left: AxisTrim = AxisTrim()
    right: AxisTrim = AxisTrim()
    preload: PreloadCfg = PreloadCfg()

    # ---- 载入 -------------------------------------------------------------
    @classmethod
    def from_dict(cls, raw: dict | None) -> "MotorCalib":
        raw = raw or {}
        return cls(left=AxisTrim.from_dict(raw.get("left")),
                   right=AxisTrim.from_dict(raw.get("right")),
                   preload=PreloadCfg.from_dict(raw.get("preload")))

    @classmethod
    def from_config(cls, cfg) -> "MotorCalib":
        """cfg 可以是 dict，也可以是 Params（有 .get 就行）。"""
        try:
            raw = cfg.get("motion.motor_calib")
        except Exception:                       # noqa: BLE001 - 配置缺块就走默认
            raw = None
        return cls.from_dict(raw if isinstance(raw, dict) else None)

    # ---- 换算 -------------------------------------------------------------
    def speed(self, v_mm_s: float) -> float:
        """整车速度修正：左右取均值（左右差异由航向环吸收）。"""
        d = direction_of(v_mm_s)
        k = 0.5 * (self.left.scale(d) + self.right.scale(d))
        return v_mm_s * k

    def distance(self, d_mm: float) -> float:
        d = direction_of(d_mm)
        k = 0.5 * (self.left.scale(d) + self.right.scale(d))
        return d_mm * k

    def push_sequence(self, distance_mm: float, speed_mm_s: float) -> list[tuple[float, float]]:
        """返回 [(距离, 速度), ...]：预紧 + 主推，距离已经过标定。"""
        main = self.distance(distance_mm)
        if not self.preload.enabled() or abs(main) <= self.preload.distance_mm * 2:
            return [(main, speed_mm_s)]

        pre = self.preload.distance_mm * (1.0 if main >= 0 else -1.0)
        return [(pre, self.preload.speed_mm_s),
                (main - pre, speed_mm_s)]

    def __str__(self) -> str:                 # 留痕用
        return (f"L(fwd={self.left.fwd:.3f},rev={self.left.rev:.3f}) "
                f"R(fwd={self.right.fwd:.3f},rev={self.right.rev:.3f}) "
                f"preload={self.preload.distance_mm:.0f}mm@{self.preload.speed_mm_s:.0f}")
