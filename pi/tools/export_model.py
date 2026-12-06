"""导出 YOLO11n 为 ONNX（在 WSL 训练机上跑，不在树莓派上跑）。

    python tools/export_model.py                       # 默认 yolo/weights/best.pt
    python tools/export_model.py --weights runs/detect/train/weights/best.pt
    python tools/export_model.py --check yolo/weights/best.onnx

导出后必须核对的三件事（否则端上全是错框）：
  1. imgsz=640、opset=12、dynamic=False —— 与 config/model.yaml 的 input_size 一致；
  2. 输出类别数 14，且顺序与 dataset/chess14.yaml 完全一致；
  3. NMS 默认**不**导出（端上用 cv2.dnn.NMSBoxes），不要再包一层 torchvision NMS。
"""

from __future__ import annotations

import argparse
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from common import resolve  # noqa: E402


def export(weights: str) -> Path:
    from ultralytics import YOLO

    w = resolve(weights)
    if not w.exists():
        raise FileNotFoundError(f"权重不存在: {w}")
    model = YOLO(str(w))
    out = model.export(format="onnx", imgsz=640, opset=12, dynamic=False, simplify=True)
    dst = Path(out)
    print("导出:", dst)
    return dst


def check(onnx_path: str) -> int:
    import numpy as np
    import onnxruntime as ort

    p = resolve(onnx_path)
    sess = ort.InferenceSession(str(p), providers=["CPUExecutionProvider"])
    inp = sess.get_inputs()[0]
    out = sess.get_outputs()[0]
    print("input :", inp.name, inp.shape, inp.type)
    print("output:", out.name, out.shape, out.type)

    dummy = np.zeros((1, 3, 640, 640), dtype=np.float32)
    y = sess.run(None, {inp.name: dummy})[0]
    print("实测输出形状:", y.shape)

    n = y.shape[1] if y.ndim == 3 and y.shape[1] < y.shape[2] else y.shape[-1]
    print(f"每框通道数 = {n}（应为 4+14 = 18）")
    return 0 if n == 18 else 1


def main() -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument("--weights", default="yolo/weights/best.pt")
    ap.add_argument("--check", default=None, help="只检查已有 onnx")
    args = ap.parse_args()
    if args.check:
        return check(args.check)
    out = export(args.weights)
    return check(str(out))


if __name__ == "__main__":
    raise SystemExit(main())
