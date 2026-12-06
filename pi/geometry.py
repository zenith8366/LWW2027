"""坐标变换：像素 P ↔ 场地 F ↔ 车身 B。

契约（内部规范 §1.2）：
  F：原点=己方发车区中心，X 指向对方，Y 指向己方左手，俯视右手系，mm
  B：原点=两驱动轮轴线中点，X 向前，Y 向左，yaw 逆时针为正，deg
  P：图像左上角为原点，向右为 X，向下为 Y

四轮差速是非完整约束：这里只做坐标换算，不做"横移"规划。
"""

from __future__ import annotations

import math
from pathlib import Path

import numpy as np

from pieces import BoardPoint


def wrap_deg(a: float) -> float:
    """归一化到 (-180, 180]。"""
    a = math.fmod(a + 180.0, 360.0)
    if a <= 0:
        a += 360.0
    return a - 180.0


def pixel_to_field(u: float, v: float, H_pix2field: np.ndarray) -> BoardPoint:
    """像素 → 场地坐标（单应性，标定平面取棋子顶面 z=17 mm）。"""
    p = H_pix2field @ np.array([u, v, 1.0], dtype=float)
    if abs(p[2]) < 1e-9:
        raise ValueError("单应性退化：w≈0")
    return BoardPoint(float(p[0] / p[2]), float(p[1] / p[2]))


def field_to_body(pt: BoardPoint, pose_x: float, pose_y: float, yaw_deg: float) -> tuple[float, float]:
    """场地 → 车身。"""
    dx, dy = pt.x_mm - pose_x, pt.y_mm - pose_y
    c, s = math.cos(math.radians(yaw_deg)), math.sin(math.radians(yaw_deg))
    return c * dx + s * dy, -s * dx + c * dy


def body_to_field(x: float, y: float, pose_x: float, pose_y: float, yaw_deg: float) -> BoardPoint:
    c, s = math.cos(math.radians(yaw_deg)), math.sin(math.radians(yaw_deg))
    return BoardPoint(pose_x + c * x - s * y, pose_y + s * x + c * y)


def dist_mm(a: BoardPoint, b: BoardPoint) -> float:
    return math.hypot(a.x_mm - b.x_mm, a.y_mm - b.y_mm)


def bearing_to(pt: BoardPoint, pose_x: float, pose_y: float, yaw_deg: float) -> float:
    """目标相对车头的方位角，逆时针为正；负值表示在车身左侧偏后。"""
    dx, dy = pt.x_mm - pose_x, pt.y_mm - pose_y
    return wrap_deg(math.degrees(math.atan2(dy, dx)) - yaw_deg)


def is_behind(bearing_deg: float) -> bool:
    """|方位角| > 90° 视为在车身后方 —— 应优先用后推板倒推，而不是掉头。"""
    return abs(wrap_deg(bearing_deg)) > 90.0


def in_rect(pt: BoardPoint, cx: float, cy: float, w: float, h: float, margin: float = 0.0) -> bool:
    """点是否落在以 (cx,cy) 为中心、w×h 的矩形内（含 margin 收缩）。"""
    return abs(pt.x_mm - cx) <= w / 2 - margin and abs(pt.y_mm - cy) <= h / 2 - margin


def load_homography(path: str | Path, expect_rms_mm: float = 5.0) -> np.ndarray:
    """读 calibration/<cam>_homography.yaml 里的 3×3 单应性（像素 → 场地）。

    文件格式（tools/calibrate_homography.py 生成）：
        homography: [[...],[...],[...]]
        plane_z_mm: 17.0
        residual_rms_mm: 3.2
        camera_sn: IMX219-0001
        captured_at: 2026-12-06
    """
    import yaml

    p = Path(path)
    if not p.exists():
        raise FileNotFoundError(f"缺少单应性标定: {p}（跑 tools/calibrate_homography.py）")
    with p.open("r", encoding="utf-8") as f:
        cfg = yaml.safe_load(f) or {}
    H = np.asarray(cfg["homography"], dtype=np.float64)
    if H.shape != (3, 3):
        raise ValueError(f"单应性必须是 3×3，实际 {H.shape}")
    rms = float(cfg.get("residual_rms_mm", 0.0))
    if rms > expect_rms_mm:
        import logging
        logging.getLogger("geometry").warning("单应性残差 %.1f mm > %.1f mm，建议重标", rms, expect_rms_mm)
    return H
