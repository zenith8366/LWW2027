"""单应性标定：像素坐标 → 场地坐标。

做法（推荐"四点法"，比五点更快也够用）：
  1. 把标定板平放在**棋子顶面高度**（17 mm），不要把纸贴在地面；
  2. 在场地里量出 4 个已知点的场地坐标（mm），拍照后找出它们在像素里的位置；
  3. 填进 points.yaml，跑本脚本 → calibration/front_homography.yaml。

points.yaml 格式：
    pixel: [[u1,v1],[u2,v2],[u3,v3],[u4,v4]]
    field: [[x1,y1],[x2,y2],[x3,y3],[x4,y4]]
    camera_sn: IMX219-0001
    captured_at: 2026-12-06

用法：
    python tools/calibrate_homography.py --points calib_points.yaml --out calibration/front_homography.yaml
    python tools/calibrate_homography.py --points ... --check     # 只算残差不出文件
"""

from __future__ import annotations

import argparse
import sys
from pathlib import Path

import numpy as np
import yaml

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from common import resolve  # noqa: E402

MIN_POINTS = 4
MAX_RMS_MM = 5.0
MAX_SINGLE_MM = 8.0


def solve(points_file: str) -> tuple[np.ndarray, np.ndarray, np.ndarray]:
    cfg = yaml.safe_load(Path(resolve(points_file)).read_text(encoding="utf-8"))
    pix = np.asarray(cfg["pixel"], dtype=np.float64)
    fld = np.asarray(cfg["field"], dtype=np.float64)
    if pix.shape != fld.shape or pix.shape[0] < MIN_POINTS:
        raise ValueError(f"至少 {MIN_POINTS} 对点，且 pixel/field 数量一致；实际 {pix.shape} / {fld.shape}")

    import cv2
    H, _ = cv2.findHomography(pix, fld, method=0)
    if H is None:
        raise RuntimeError("单应性求解失败：点是否共线？")
    H = H / H[2, 2]

    pred = cv2.perspectiveTransform(pix.reshape(-1, 1, 2), H).reshape(-1, 2)
    err = np.linalg.norm(pred - fld, axis=1)
    return H, err, cfg  # type: ignore[return-value]


def main() -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument("--points", required=True)
    ap.add_argument("--out", default="calibration/front_homography.yaml")
    ap.add_argument("--check", action="store_true", help="只打印残差，不写文件")
    ap.add_argument("--camera-sn", default=None)
    args = ap.parse_args()

    H, err, cfg = solve(args.points)
    rms = float(np.sqrt(np.mean(err ** 2)))
    print("H =")
    for row in H:
        print("  [% .6f % .6f % .6f]" % tuple(row))
    print(f"残差: 每点 {np.round(err, 2).tolist()} mm")
    print(f"RMS = {rms:.2f} mm  最大 = {err.max():.2f} mm")

    ok = rms <= MAX_RMS_MM and err.max() <= MAX_SINGLE_MM
    print("判定:", "通过" if ok else f"不通过（要求 RMS≤{MAX_RMS_MM} 且单点≤{MAX_SINGLE_MM}）")
    if args.check:
        return 0 if ok else 2

    out = resolve(args.out)
    out.parent.mkdir(parents=True, exist_ok=True)
    payload = {
        "homography": H.tolist(),
        "plane_z_mm": float(cfg.get("plane_z_mm", 17.0)),
        "residual_rms_mm": round(rms, 2),
        "camera_sn": args.camera_sn or cfg.get("camera_sn", "unknown"),
        "captured_at": cfg.get("captured_at", ""),
        "points": {"pixel": cfg["pixel"], "field": cfg["field"]},
    }
    out.write_text(yaml.safe_dump(payload, allow_unicode=True, sort_keys=False), encoding="utf-8")
    print("已写入", out)
    return 0 if ok else 2


if __name__ == "__main__":
    raise SystemExit(main())
