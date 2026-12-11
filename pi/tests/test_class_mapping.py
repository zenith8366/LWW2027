"""类别映射与分值表自测（防止训练标签与端上错位）。"""

from __future__ import annotations

import sys
import unittest
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from pieces import PieceSide, PieceType, class_id, split_class_id  # noqa: E402
try:
    import yaml as _yaml  # noqa: F401
    HAS_YAML = True
except ImportError:                # 开发机没装 PyYAML 时，只跳过读配置文件的那两条
    HAS_YAML = False

from yolo.class_mapping import (MAX_SCORE_PER_SIDE, NUM_CLASSES,  # noqa: E402
                                load_names, name_of, score_of,
                                verify_score_table)


class TestIds(unittest.TestCase):
    def test_red_white_offsets(self):
        self.assertEqual(class_id(PieceSide.RED, PieceType.GENERAL), 0)
        self.assertEqual(class_id(PieceSide.RED, PieceType.SOLDIER), 6)
        self.assertEqual(class_id(PieceSide.WHITE, PieceType.GENERAL), 7)
        self.assertEqual(class_id(PieceSide.WHITE, PieceType.SOLDIER), 13)

    def test_all_roundtrip(self):
        for cid in range(NUM_CLASSES):
            side, ptype = split_class_id(cid)
            self.assertEqual(class_id(side, ptype), cid)

    def test_out_of_range(self):
        with self.assertRaises(ValueError):
            split_class_id(14)
        with self.assertRaises(ValueError):
            split_class_id(-1)


class TestScores(unittest.TestCase):
    def test_pdf_table(self):
        self.assertEqual(score_of(0), 10)   # 红帅
        self.assertEqual(score_of(1), 5)    # 红车
        self.assertEqual(score_of(2), 3)    # 红马
        self.assertEqual(score_of(3), 3)    # 红炮
        self.assertEqual(score_of(4), 2)    # 红相
        self.assertEqual(score_of(5), 2)    # 红仕
        self.assertEqual(score_of(6), 1)    # 红兵
        self.assertEqual(score_of(7), 10)   # 白将
        self.assertEqual(score_of(13), 1)   # 白卒

    def test_total_45(self):
        self.assertEqual(verify_score_table(), MAX_SCORE_PER_SIDE)

    def test_labels(self):
        self.assertEqual(name_of(0), "红帅")
        self.assertEqual(name_of(7), "白将")
        self.assertEqual(name_of(4), "红相")
        self.assertEqual(name_of(11), "白象")
        self.assertEqual(name_of(6), "红兵")
        self.assertEqual(name_of(13), "白卒")


@unittest.skipUnless(HAS_YAML, "需要 PyYAML（pip install pyyaml）")
class TestNamesFile(unittest.TestCase):
    def test_loads_and_matches(self):
        names = load_names("dataset/chess14.yaml")
        self.assertEqual(len(names), NUM_CLASSES)
        self.assertEqual(names[0], "hong_shuai")
        self.assertEqual(names[13], "bai_zu")

    def test_detects_wrong_order(self):
        import tempfile

        import yaml
        bad = {"names": {i: f"x{i}" for i in range(14)}}
        with tempfile.NamedTemporaryFile("w", suffix=".yaml", delete=False, encoding="utf-8") as f:
            yaml.safe_dump(bad, f, allow_unicode=True)
            path = f.name
        with self.assertRaises(ValueError):
            load_names(path)


if __name__ == "__main__":
    unittest.main()
