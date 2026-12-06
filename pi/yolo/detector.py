"""YOLO11n ONNX 推理封装（方案文档 4.2 / 8.2）。

输入：BGR 帧（原图）→ 复用 preprocess.image_process.letterbox，保证与训练一致
输出：list[Detection]，坐标已还原到**原图**像素坐标系

约定：不改动 weights 的输出布局。当前支持两种：
  * 原始输出 (1, 4+nc, N) 或 (1, N, 4+nc)
  * 已含 NMS 的 (1, N, 6)  [x1,y1,x2,y2,score,cls]
"""

from __future__ import annotations

import logging
from pathlib import Path

import cv2
import numpy as np

from common import load_yaml, resolve
from pieces import Detection
from preprocess.image_process import letterbox
from yolo.class_mapping import NUM_CLASSES

log = logging.getLogger("yolo")


class Detector:
    def __init__(self, model_cfg: str = "config/model.yaml", weights: str | None = None) -> None:
        cfg = load_yaml(model_cfg)
        self.input_size = tuple(int(v) for v in cfg.get("input_size", [640, 640]))
        self.conf_thres = float(cfg.get("conf_thres", 0.35))
        self.iou_thres = float(cfg.get("iou_thres", 0.45))
        self.weights = resolve(weights or cfg["weights"])

        import onnxruntime as ort

        if not self.weights.exists():
            raise FileNotFoundError(
                f"模型不存在: {self.weights}\n先训练 YOLO11n 并导出 ONNX（imgsz=640），再放到该路径"
            )
        opts = ort.SessionOptions()
        opts.intra_op_num_threads = 3
        opts.graph_optimization_level = ort.GraphOptimizationLevel.ORT_ENABLE_ALL
        self.session = ort.InferenceSession(str(self.weights), opts,
                                            providers=["CPUExecutionProvider"])
        inp = self.session.get_inputs()[0]
        self.input_name = inp.name
        self._dyn = any(isinstance(d, str) for d in inp.shape)
        log.info("加载模型 %s 输入 %s 动态=%s", self.weights.name, inp.shape, self._dyn)

    # ------------------------------------------------------------------
    def detect(self, bgr: np.ndarray) -> list[Detection]:
        blob, ratio, (pad_x, pad_y) = letterbox(bgr, self.input_size)
        blob = blob[:, :, ::-1].transpose(2, 0, 1)[None].astype(np.float32) / 255.0
        pred = self.session.run(None, {self.input_name: blob})[0]
        return self._post(pred, ratio, pad_x, pad_y, bgr.shape[1], bgr.shape[0])

    def _post(self, pred: np.ndarray, ratio: float, pad_x: int, pad_y: int,
              img_w: int, img_h: int) -> list[Detection]:
        pred = np.squeeze(pred, axis=0) if pred.ndim == 3 else pred

        # 已 NMS 的 6 列输出
        if pred.shape[1] == 6:
            return self._decode_nms(pred, ratio, pad_x, pad_y, img_w, img_h)

        if pred.shape[0] < pred.shape[1]:       # (4+nc, N) → (N, 4+nc)
            pred = pred.T
        boxes, scores = pred[:, :4], pred[:, 4:4 + NUM_CLASSES]
        cls = scores.argmax(axis=1)
        conf = scores.max(axis=1)
        m = conf >= self.conf_thres
        if not m.any():
            return []
        boxes, conf, cls = boxes[m], conf[m], cls[m]

        cx, cy, w, h = boxes.T
        rects = np.stack([cx - w / 2, cy - h / 2, w, h], axis=1).tolist()
        keep = cv2.dnn.NMSBoxes(rects, conf.tolist(), self.conf_thres, self.iou_thres)
        if len(keep) == 0:
            return []
        keep = np.asarray(keep).reshape(-1)

        out = []
        for i in keep:
            out.append(Detection(
                class_id=int(cls[i]),
                conf=float(conf[i]),
                cx=(float(cx[i]) - pad_x) / ratio,
                cy=(float(cy[i]) - pad_y) / ratio,
                w=float(w[i]) / ratio,
                h=float(h[i]) / ratio,
            ))
        return out

    def _decode_nms(self, pred, ratio, pad_x, pad_y, img_w, img_h) -> list[Detection]:
        out = []
        for x1, y1, x2, y2, conf, cls in pred:
            if conf < self.conf_thres:
                continue
            out.append(Detection(
                class_id=int(cls),
                conf=float(conf),
                cx=((x1 + x2) / 2 - pad_x) / ratio,
                cy=((y1 + y2) / 2 - pad_y) / ratio,
                w=float(x2 - x1) / ratio,
                h=float(y2 - y1) / ratio,
            ))
        return out


def main() -> int:
    """快速自检：python -m yolo.detector <图片>"""
    import sys
    det = Detector()
    for p in sys.argv[1:]:
        img = cv2.imread(p)
        if img is None:
            print(f"读不到 {p}")
            continue
        dets = det.detect(img)
        print(f"{Path(p).name}: {len(dets)} 个")
        for d in sorted(dets, key=lambda d: -d.conf):
            print(f"  class={d.class_id} conf={d.conf:.2f} @({d.cx:.0f},{d.cy:.0f})")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
