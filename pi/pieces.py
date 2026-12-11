"""全系统共享的数据类型与枚举。

契约来源：`树莓派内部软件接口规范.md` §2.2 / §3.1 / §2.5。
改动这些定义 = 改契约，必须 A/B/C 三方确认。
"""

from __future__ import annotations

from dataclasses import dataclass, field
from enum import IntEnum
from typing import Optional


class PieceSide(IntEnum):
    """阵营只有红与白。黑是棋体底色，不是阵营。"""

    RED = 0
    WHITE = 1

    @property
    def label(self) -> str:
        return "红" if self is PieceSide.RED else "白"


class PieceType(IntEnum):
    """按 PDF 分值表顺序，从 1 开始（无 EMPTY）。"""

    GENERAL = 1    # 帅/将 10 分
    CHARIOT = 2    # 车 5 分
    HORSE = 3      # 马 3 分
    CANNON = 4     # 炮 3 分
    ELEPHANT = 5   # 相/象 2 分
    ADVISOR = 6    # 仕/士 2 分
    SOLDIER = 7    # 兵/卒 1 分

    @property
    def score(self) -> int:
        return _SCORES[self]


_SCORES = {
    PieceType.GENERAL: 10,
    PieceType.CHARIOT: 5,
    PieceType.HORSE: 3,
    PieceType.CANNON: 3,
    PieceType.ELEPHANT: 2,
    PieceType.ADVISOR: 2,
    PieceType.SOLDIER: 1,
}


def class_id(side: PieceSide, ptype: PieceType) -> int:
    """0..6 红，7..13 白。"""
    return int(side) * 7 + (int(ptype) - 1)


def split_class_id(cid: int) -> tuple[PieceSide, PieceType]:
    if not 0 <= cid <= 13:
        raise ValueError(f"class_id 越界: {cid}")
    return PieceSide(cid // 7), PieceType(cid % 7 + 1)


class PieceState(IntEnum):
    TRACKED = 0
    LOST = 1


class RegionState(IntEnum):
    OUTSIDE = 0
    INSIDE_SELF_GOAL = 1
    INSIDE_ENEMY_GOAL = 2


class ActionType(IntEnum):
    WAIT = 0
    MOVE = 1
    ROTATE = 2
    PUSH = 3
    STOP = 4
    SWITCH_END = 5
    VERIFY = 6


class PoseSource(IntEnum):
    VISION = 0
    ODOM = 1
    FUSED = 2


@dataclass(frozen=True)
class BoardPoint:
    """场地坐标 F：原点=己方发车区中心，X 向对方，Y 向己方左手，单位 mm。"""

    x_mm: float
    y_mm: float


@dataclass
class BoardPiece:
    piece_id: int
    class_id: int
    side: PieceSide
    ptype: PieceType
    x_mm: float
    y_mm: float
    yaw_deg: float = 0.0
    confidence: float = 1.0
    state: PieceState = PieceState.TRACKED
    last_seen_ns: int = 0
    in_goal: Optional[RegionState] = None

    @property
    def score(self) -> int:
        return self.ptype.score


@dataclass
class BoardSnapshot:
    pieces: list[BoardPiece] = field(default_factory=list)
    frame_id: int = 0
    timestamp_ns: int = 0
    camera_id: str = "front"
    is_stable: bool = False
    is_valid: bool = False
    # 对手车：视觉可选提供，缺省 None 时决策层自动关闭"对手项"（退化为纯自主）
    opponent: Optional["OpponentSnapshot"] = None

    def alive(self) -> list[BoardPiece]:
        return [p for p in self.pieces if p.state == PieceState.TRACKED]


@dataclass
class OpponentSnapshot:
    """对手车在**场地坐标系**下的位姿——和棋子同一套坐标，决策层才能直接比距离。

    只要 x/y 就能跑（决策层只算"谁先到"）；yaw 与速度有则更准，没有就由相邻帧差分。
    精度要求低：判据是 1.5 s 的到达时间差，±50 mm 足够。
    """

    x_mm: float
    y_mm: float
    yaw_deg: float = 0.0
    vx_mm_s: float = 0.0
    vy_mm_s: float = 0.0
    confidence: float = 0.0
    timestamp_ns: int = 0


@dataclass
class PoseSnapshot:
    x_mm: float
    y_mm: float
    yaw_deg: float
    vx_mm_s: float = 0.0
    vy_mm_s: float = 0.0
    w_deg_s: float = 0.0
    confidence: float = 0.0
    source: PoseSource = PoseSource.ODOM
    timestamp_ns: int = 0


@dataclass
class TargetInfo:
    piece_id: int
    class_id: int
    target_x_mm: float
    target_y_mm: float
    confidence: float = 1.0


@dataclass
class MotionStep:
    """一条动作。distance_mm 为负 = 倒推/后退（用后推板）。"""

    action_type: ActionType
    distance_mm: float = 0.0
    angle_deg: float = 0.0
    speed_mm_s: float = 0.0
    note: str = ""

    @property
    def is_reverse(self) -> bool:
        return self.distance_mm < 0


@dataclass
class MotionPlan:
    """决策层交给运动层的唯一产物（接口规范 §5.2）。

    steps 里的距离/角度必须由路径规划算出来，不能照抄文档示例数值。
    """

    task_id: int
    steps: list[MotionStep] = field(default_factory=list)
    target: Optional[TargetInfo] = None
    working_end: int = 0              # 0=前推板, 1=后推板；SWITCH_END 改这个
    requires_vision_verify: bool = True


@dataclass
class Detection:
    """检测器输出（像素坐标，尚未映射到场地）。"""

    class_id: int
    conf: float
    cx: float
    cy: float
    w: float
    h: float


@dataclass
class StatusSnapshot:
    """对应 UART STATUS（0x81），字段裁剪为决策真正需要的部分。"""

    seq: int = 0
    timestamp_ns: int = 0
    battery_mv: int = 0
    fault_flags: int = 0
    odom_x_mm: float = 0.0
    odom_y_mm: float = 0.0
    yaw_deg: float = 0.0
    vx_mm_s: float = 0.0
    w_deg_s: float = 0.0
    motor_busy: bool = False
