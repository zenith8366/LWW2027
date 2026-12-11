"""运动层的数据类型：句柄、事件、结果、限幅。

契约来源：`树莓派内部软件接口规范.md` §5.2 / §5.3。
规则：这里只放"跨模块要传的东西"；电机细节、串口字节一律不外泄。
"""

from __future__ import annotations

from dataclasses import dataclass, field
from enum import IntEnum


class MotionState(IntEnum):
    """一个 MotionPlan 的生命周期。"""

    IDLE = 0
    RUNNING = 1
    DONE = 2        # 全部步骤执行完（不代表棋子推到了，那要视觉 VERIFY）
    FAILED = 3      # 某一步失败且重试用尽
    ABORTED = 4     # 被安全联锁 / 急停中止


class FaultCode(IntEnum):
    """运动层自己的故障码；与附录 B 的 B-Fxx 一一对应，日志里两个都打。"""

    NONE = 0
    COMM_LOST = 1        # B-F06 串口静默
    STATUS_STALE = 2     # B-F06 STATUS 不新鲜
    ENCODER = 3          # B-F05
    STALL = 4            # B-F09 堵转
    MCU_FAULT = 5        # STM32 报的 FAULT_EVENT
    BATTERY = 6          # B-F08
    BAD_PARAM = 7        # 参数越界 / 负速度 / 未知动作
    TIMEOUT = 8          # 动作超时
    REJECTED = 9         # STM32 回 BUSY / REJECTED
    PRECONDITION = 10    # 前置条件不满足（位姿不可信、未声明工作端）
    STOPPED = 11         # 被主动 stop() / emergency_stop() 打断
    BUSY = 12            # STM32 回 RES_BUSY：现在忙，等等重发


#: FaultCode → 附录 B 编号，日志里成对出现，便于现场按表排查
FAULT_TO_SPEC = {
    FaultCode.COMM_LOST: "B-F06",
    FaultCode.STATUS_STALE: "B-F06",
    FaultCode.ENCODER: "B-F05",
    FaultCode.STALL: "B-F09",
    FaultCode.BATTERY: "B-F08",
    FaultCode.TIMEOUT: "B-F09",
}


@dataclass
class CommandHandle:
    """一条已经发出去的指令。doc §5.3 要求返回句柄而不是 bool。"""

    sequence_id: int
    accepted: bool = False      # STM32 是否 ACK（且 result == OK）
    completed: bool = False     # MOTION_EVENT 是否回报"走完了"
    result_code: int = -1
    message: str = ""
    sent_at: float = 0.0        # 入队时刻（monotonic），用于 stop 打断与超时归因
    mcu_result: int | None = None   # STM32 原始 result 码（0x01..0x04），与 FaultCode 分开存

    def __bool__(self) -> bool:
        return self.done()

    def done(self) -> bool:
        """成功 = 被接收 + 收到完成事件。"""
        return bool(self.accepted and self.completed)


@dataclass
class MotionEvent:
    """STM32 的 MOTION_EVENT(0x82)：cmd 是触发它的指令 ID，result 见 proto.h。"""

    cmd: int
    result: int


@dataclass
class StepRecord:
    """执行历史里的一行，方便赛后复盘与答辩举证。"""

    index: int
    action: str
    wait_ms: int = 0            # 仅 WAIT 用：它睡的是时间，不是距离
    distance_mm: float = 0.0
    angle_deg: float = 0.0
    speed_mm_s: float = 0.0
    ok: bool = False
    elapsed_ms: int = 0
    retries: int = 0
    fault: FaultCode = FaultCode.NONE
    note: str = ""


@dataclass
class MotionResult:
    state: MotionState
    fault: FaultCode = FaultCode.NONE
    steps: list[StepRecord] = field(default_factory=list)
    message: str = ""

    @property
    def ok(self) -> bool:
        return self.state is MotionState.DONE


@dataclass(frozen=True)
class MotionLimits:
    """运动限幅。数值出处：config/strategy.yaml 的 motion 段。"""

    max_speed_mm_s: float = 250.0        # 场地内巡航上限
    push_speed_mm_s: float = 120.0       # 推棋速度上限（再快会把棋子推飞）
    min_speed_mm_s: float = 10.0
    max_distance_mm: float = 2500.0      # 单条指令最大行程（场地对角线约 3.6 m）
    max_angle_deg: float = 360.0
    max_w_deg_s: float = 90.0
    push_distance_mm: float = 900.0      # 单次推棋最大行程
    timeout_margin_ms: int = 800         # 超时 = 理论耗时 + margin
    ack_timeout_ms: int = 200

    def check_distance(self, distance_mm: float, *, push: bool) -> str | None:
        limit = self.push_distance_mm if push else self.max_distance_mm
        if abs(distance_mm) > limit:
            return f"行程 {distance_mm:.0f} mm 超过上限 {limit:.0f}"
        return None

    def check_speed(self, speed_mm_s: float, *, push: bool) -> str | None:
        if speed_mm_s <= 0:
            return "速度必须为正，方向用 distance_mm 的符号表达"
        cap = self.push_speed_mm_s if push else self.max_speed_mm_s
        if speed_mm_s > cap:
            return f"速度 {speed_mm_s:.0f} mm/s 超过上限 {cap:.0f}"
        if speed_mm_s < self.min_speed_mm_s:
            return f"速度 {speed_mm_s:.0f} mm/s 低于下限 {self.min_speed_mm_s:.0f}"
        return None

    def check_angle(self, angle_deg: float, w_deg_s: float) -> str | None:
        if abs(angle_deg) > self.max_angle_deg:
            return f"转角 {angle_deg:.1f}° 超过上限 {self.max_angle_deg:.0f}°"
        if w_deg_s <= 0 or w_deg_s > self.max_w_deg_s:
            return f"角速度 {w_deg_s:.1f} °/s 越界 (0, {self.max_w_deg_s:.0f}]"
        return None

    def timeout_for(self, distance_mm: float, speed_mm_s: float) -> int:
        """理论耗时 + margin；速度不为 0 由调用方保证。"""
        v = max(speed_mm_s, self.min_speed_mm_s)
        return int(abs(distance_mm) / v * 1000) + self.timeout_margin_ms

    @classmethod
    def from_config(cls, cfg: dict | None) -> "MotionLimits":
        cfg = cfg or {}
        return cls(**{k: v for k, v in cfg.items() if k in cls.__dataclass_fields__})
