"""主链路：相机 → 预处理 → 检测 → 跟踪 → 决策 → (串口)

与 vision_project 现有结构对齐：
  camera/camera_manager.py   取帧（已有）
  preprocess/image_process.py 去畸变 + letterbox（已有）
  yolo/detector.py           A 层检测（本次新增）
  tracking/tracker.py        多目标跟踪（本次新增）
  decision/plan.py          目标选择与动作生成（本次新增）
  communication/*            UART 帧协议与链路（本次新增）

用法：
    python pipeline.py --dry-run               # 不碰硬件，跑假数据看决策
    python pipeline.py --frames 100            # 真机跑 100 帧
    taskset -c 0-2 python pipeline.py --frames 300
"""

from __future__ import annotations

import argparse
import logging
import random
import time

from common import setup_logging
from config_loader import load_params
from geometry import load_homography
from pieces import (BoardPiece, BoardPoint, BoardSnapshot, PieceSide,
                    PieceType, PoseSnapshot, PoseSource)
from decision.planner import Planner

log = logging.getLogger("pipeline")


def _fake_board(rng: random.Random) -> BoardSnapshot:
    ptypes = list(PieceType)
    pieces = []
    for i in range(16):
        t = ptypes[i % len(ptypes)]
        pieces.append(BoardPiece(
            piece_id=i + 1,
            class_id=i % 14,
            side=PieceSide.RED,
            ptype=t,
            x_mm=rng.uniform(-600, 600),
            y_mm=rng.uniform(-500, 500),
            confidence=0.9,
        ))
    return BoardSnapshot(pieces=pieces, frame_id=1, timestamp_ns=time.time_ns(),
                         is_stable=True, is_valid=True)


def _fake_pose() -> PoseSnapshot:
    return PoseSnapshot(x_mm=0.0, y_mm=0.0, yaw_deg=0.0, confidence=1.0,
                        source=PoseSource.FUSED, timestamp_ns=time.time_ns())


def _describe(steps) -> str:
    parts = []
    for s in steps:
        if s.action_type.name == "ROTATE":
            parts.append(f"转{s.angle_deg:+.0f}°")
        elif s.action_type.name == "MOVE":
            parts.append(f"走{s.distance_mm:.0f}mm")
        elif s.action_type.name == "PUSH":
            parts.append(f"{'倒推' if s.distance_mm < 0 else '前推'}{abs(s.distance_mm):.0f}mm")
        else:
            parts.append(s.action_type.name)
    return " → ".join(parts)


def run(dry_run: bool, frames: int, cam_id: str, debug: bool) -> int:
    params = load_params(debug=debug)
    planner = Planner(
        max_push_time_s=params["decision.max_push_time_s"],
        prefer_reverse_deg=params["decision.prefer_reverse_within_deg"],
        self_goal_xy=params.self_goal_xy,
        field_origin=(params["field.start_zone_mm"][0] / 2.0,
                      params["field.start_zone_mm"][1] / 2.0),
        field_size=(params["field.length_mm"], params["field.width_mm"]),
    )
    log.info("场地 %dx%d mm，挡板 %d mm；每方 %d 分上限",
             params["field.length_mm"], params["field.width_mm"],
             params["field.wall_height_mm"], params["piece.max_score_per_side"])

    if dry_run:
        rng = random.Random(7)
        t0 = time.monotonic()
        for k in range(max(1, frames)):
            snap = _fake_board(rng)
            pose = _fake_pose()
            remaining = params["match.main_time_s"] - (time.monotonic() - t0)
            target, situation = planner.choose(snap, pose, PieceSide.RED, remaining)
            if target is None:
                log.info("#%02d 无目标", k)
                continue
            steps = planner.plan(target, pose)
            log.info("#%02d 目标 %s(%d 分, id=%d) 已得 %d 分 → %s",
                     k, target.ptype.name, target.ptype.score, target.piece_id,
                     situation.self_score, _describe(steps))
        return 0

    from camera.camera_manager import CameraManager
    from preprocess.image_process import ImageProcessor
    from yolo.detector import Detector
    from tracking.tracker import Tracker

    H = load_homography("calibration/front_homography.yaml")
    proc = ImageProcessor()
    detector = Detector()
    tracker = Tracker(H, gate_mm=params["tracking.gate_mm"],
                      max_age_s=params["tracking.max_age_s"])

    link = None
    if params.get("comm.enabled", False):
        from communication.link import Link
        link = Link(params["comm.port"], params["comm.baud"])

    period = 1.0 / float(params["perf.yolo_hz"])
    n = 0
    t_start = time.monotonic()
    try:
        with CameraManager(cam_ids=[cam_id]) as cams:
            cams.set_mode("motion")
            while frames <= 0 or n < frames:
                t_loop = time.monotonic()
                frame = cams.get_frame(cam_id, timeout=1.0)
                if frame is None:
                    log.warning("掉帧")
                    continue
                img = proc.preprocess(frame.image, cam_id)
                dets = detector.detect(img)
                snap = tracker.update(dets, time.time_ns(), cam_id)
                n += 1

                remaining = params["match.main_time_s"] - (time.monotonic() - t_start)
                target, situation = planner.choose(snap, _fake_pose(), PieceSide.RED, remaining)
                if target is not None:
                    steps = planner.plan(target, _fake_pose())
                    log.info("#%03d 检出 %d / 跟踪 %d / 视角分 %d → %s",
                             n, len(dets), len(snap.pieces), situation.self_score, _describe(steps))
                    if link is not None:
                        _send(link, steps)

                gap = period - (time.monotonic() - t_loop)
                if gap > 0:
                    time.sleep(gap)
    finally:
        if link is not None:
            link.close()
    log.info("跑完 %d 帧，用时 %.1f s，平均 %.1f FPS", n, time.monotonic() - t_start,
             n / max(1e-6, time.monotonic() - t_start))
    return 0


def _send(link, steps) -> None:
    from communication import protocol as P

    for s in steps:
        if s.action_type.name == "MOVE":
            link.send(P.MsgId.MOVE_DISTANCE, P.p_move_distance(s.distance_mm, s.speed_mm_s))
        elif s.action_type.name == "ROTATE":
            link.send(P.MsgId.ROTATE, P.p_rotate(s.angle_deg, s.speed_mm_s or 45.0))
        elif s.action_type.name == "PUSH":
            link.send(P.MsgId.PUSH, P.p_push(s.distance_mm, s.speed_mm_s))


def main() -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument("--dry-run", action="store_true", help="不碰硬件")
    ap.add_argument("--frames", type=int, default=0, help="0 = 不限")
    ap.add_argument("--cam", default="front")
    ap.add_argument("--debug", action="store_true")
    args = ap.parse_args()
    setup_logging("DEBUG" if args.debug else "INFO")
    return run(args.dry_run, args.frames, args.cam, args.debug)


if __name__ == "__main__":
    raise SystemExit(main())
