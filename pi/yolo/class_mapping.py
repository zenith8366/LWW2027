"""class_id ↔ 阵营/棋种 ↔ 分值。唯一真源是 dataset/chess14.yaml。

规则（PDF 附件1）：
  0..6  红：帅 车 马 炮 相 仕 兵
  7..13 白：将 车 马 炮 象 士 卒
分值：帅/将 10、车 5、马 3、炮 3、相/象 2、仕/士 2、兵/卒 1；每方 45 分。
"""

from __future__ import annotations

from pathlib import Path

from common import load_yaml
from pieces import PieceSide, PieceType, class_id, split_class_id

CLASSES_FILE = "dataset/chess14.yaml"
NUM_CLASSES = 14
MAX_SCORE_PER_SIDE = 45

# 拼音名 → (阵营, 棋种)，键与 chess14.yaml 的 names 必须逐字一致
_PINYIN: dict[str, tuple[PieceSide, PieceType]] = {
    "hong_shuai": (PieceSide.RED, PieceType.GENERAL),
    "hong_che": (PieceSide.RED, PieceType.CHARIOT),
    "hong_ma": (PieceSide.RED, PieceType.HORSE),
    "hong_pao": (PieceSide.RED, PieceType.CANNON),
    "hong_xiang": (PieceSide.RED, PieceType.ELEPHANT),
    "hong_shi": (PieceSide.RED, PieceType.ADVISOR),
    "hong_bing": (PieceSide.RED, PieceType.SOLDIER),
    "bai_jiang": (PieceSide.WHITE, PieceType.GENERAL),
    "bai_che": (PieceSide.WHITE, PieceType.CHARIOT),
    "bai_ma": (PieceSide.WHITE, PieceType.HORSE),
    "bai_pao": (PieceSide.WHITE, PieceType.CANNON),
    "bai_xiang": (PieceSide.WHITE, PieceType.ELEPHANT),
    "bai_shi": (PieceSide.WHITE, PieceType.ADVISOR),
    "bai_zu": (PieceSide.WHITE, PieceType.SOLDIER),
}

_HANZI = {
    PieceType.GENERAL: ("帅", "将"),
    PieceType.CHARIOT: ("车", "车"),
    PieceType.HORSE: ("马", "马"),
    PieceType.CANNON: ("炮", "炮"),
    PieceType.ELEPHANT: ("相", "象"),
    PieceType.ADVISOR: ("仕", "士"),
    PieceType.SOLDIER: ("兵", "卒"),
}


def score_of(cid: int) -> int:
    return split_class_id(cid)[1].score


def label_of(cid: int) -> str:
    side, ptype = split_class_id(cid)
    return _HANZI[ptype][0 if side is PieceSide.RED else 1]


def name_of(cid: int) -> str:
    side, ptype = split_class_id(cid)
    return f"{side.label}{_HANZI[ptype][0 if side is PieceSide.RED else 1]}"


def load_names(path: str | Path = CLASSES_FILE) -> dict[int, str]:
    """读 chess14.yaml 并校验顺序与代码一致（防训练/端上错位，这是最容易翻车的一处）。"""
    cfg = load_yaml(path)
    raw = cfg.get("names") or {}
    names = {int(k): str(v) for k, v in raw.items()}
    if len(names) != NUM_CLASSES:
        raise ValueError(f"class names 必须是 {NUM_CLASSES} 项，实际 {len(names)}")
    for cid, pinyin in sorted(names.items()):
        if pinyin not in _PINYIN:
            raise ValueError(f"未知类别名 {pinyin}（id={cid}）")
        side, ptype = _PINYIN[pinyin]
        if class_id(side, ptype) != cid:
            raise ValueError(f"类别顺序错位：{pinyin} 应在 id={class_id(side, ptype)}，实际 {cid}")
    return names


def verify_score_table() -> int:
    """自检：每方 16 枚合计 45 分（帅1 车2 马2 炮2 相2 仕2 兵5）。"""
    counts = {PieceType.GENERAL: 1, PieceType.CHARIOT: 2, PieceType.HORSE: 2,
              PieceType.CANNON: 2, PieceType.ELEPHANT: 2, PieceType.ADVISOR: 2,
              PieceType.SOLDIER: 5}
    total = sum(pt.score * n for pt, n in counts.items())
    if total != MAX_SCORE_PER_SIDE:
        raise AssertionError(f"分值表不自洽：{total} != {MAX_SCORE_PER_SIDE}")
    return total
