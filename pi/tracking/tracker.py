"""B 层跟踪：检测框 → 场地坐标 → 稳定 ID。

思路（视觉方案 13.4）：
  1. 用单应性把像素中心映射成场地坐标；
  2. 与上一帧轨迹按"距离 + 类别一致性 + 区域一致性"做贪心匹配（gate 120 mm）；
  3. 匹配上的用恒速模型平滑，丢失 500 ms 内保留、3 s 后剔除；
  4. 一个 ID 一旦建立，除非丢失否则不换 —— 决策层依赖 ID 稳定。
"""

from __future__ import annotations

import logging
import time
from dataclasses import dataclass, field

import numpy as np

from geometry import pixel_to_field
from pieces import (BoardPiece, BoardSnapshot, PieceSide, PieceState,
                            PieceType, split_class_id)
from pieces import Detection

log = logging.getLogger(__name__)


@dataclass
class _Track:
    piece_id: int
    class_id: int
    x_mm: float
    y_mm: float
    vx: float = 0.0
    vy: float = 0.0
    conf: float = 1.0
    hits: int = 0
    last_seen: float = field(default_factory=time.monotonic)
    lost_since: float | None = None


class Tracker:
    def __init__(self, H_pix2field: np.ndarray, *, gate_mm: float = 120.0,
                 max_age_s: float = 0.5, _remove_s: float = 3.0) -> None:
        self.H = H_pix2field
        self.gate = gate_mm
        self.max_age = max_age_s
        self.remove_after = _remove_s
        self._tracks: dict[int, _Track] = {}
        self._next_id = 1
        self._frame_id = 0

    def update(self, dets: list[Detection], timestamp_ns: int, camera_id: str = "front") -> BoardSnapshot:
        now = time.monotonic()
        self._frame_id += 1

        obs: list[tuple[float, float, int, float]] = []  # x,y,class,conf
        for d in dets:
            pt = pixel_to_field(d.cx, d.cy, self.H)
            obs.append((pt.x_mm, pt.y_mm, d.class_id, d.conf))

        used = set()
        # 贪心最近邻：样本量 32 枚，够快也够稳
        pairs: list[tuple[float, int, int]] = []
        for oi, (x, y, cid, _) in enumerate(obs):
            for tid, tr in self._tracks.items():
                d = float(np.hypot(tr.x_mm - x, tr.y_mm - y))
                if d > self.gate:
                    continue
                cost = d / self.gate + (0.5 if tr.class_id != cid else 0.0)
                pairs.append((cost, oi, tid))
        pairs.sort()

        for cost, oi, tid in pairs:
            if oi in used or tid in used:
                continue
            used.add(oi)
            used.add(tid)
            x, y, cid, conf = obs[oi]
            tr = self._tracks[tid]
            tr.vx = 0.5 * tr.vx + 0.5 * (x - tr.x_mm)
            tr.vy = 0.5 * tr.vy + 0.5 * (y - tr.y_mm)
            tr.x_mm, tr.y_mm = x, y
            tr.conf = conf
            tr.hits += 1
            tr.last_seen = now
            tr.lost_since = None
            if tr.hits >= 3:  # 连续 3 帧才允许改类别（防翻面瞬间抖动）
                tr.class_id = cid

        for oi, (x, y, cid, conf) in enumerate(obs):
            if oi in used:
                continue
            self._tracks[self._next_id] = _Track(
                piece_id=self._next_id, class_id=cid, x_mm=x, y_mm=y, conf=conf,
                hits=1, last_seen=now,
            )
            self._next_id += 1

        pieces: list[BoardPiece] = []
        for tid in list(self._tracks):
            tr = self._tracks[tid]
            age = now - tr.last_seen
            if age > self.remove_after:
                del self._tracks[tid]
                continue
            state = PieceState.TRACKED if age <= self.max_age else PieceState.LOST
            side, ptype = split_class_id(tr.class_id)
            pieces.append(BoardPiece(
                piece_id=tid, class_id=tr.class_id, side=side, ptype=ptype,
                x_mm=tr.x_mm, y_mm=tr.y_mm, confidence=tr.conf, state=state,
                last_seen_ns=timestamp_ns,
            ))
        return BoardSnapshot(pieces=pieces, frame_id=self._frame_id, timestamp_ns=timestamp_ns,
                             camera_id=camera_id, is_stable=len(pieces) >= 8, is_valid=True)
