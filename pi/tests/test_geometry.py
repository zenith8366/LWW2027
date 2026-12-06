"""坐标变换自测。"""

from __future__ import annotations

import sys
import unittest
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from geometry import (bearing_to, body_to_field, field_to_body, in_rect,
                      is_behind, load_homography, wrap_deg)  # noqa: E402
from pieces import BoardPoint  # noqa: E402


class TestAngles(unittest.TestCase):
    def test_wrap(self):
        self.assertAlmostEqual(wrap_deg(370), 10)
        self.assertAlmostEqual(wrap_deg(-190), 170)
        self.assertAlmostEqual(wrap_deg(180), 180)
        self.assertAlmostEqual(wrap_deg(-180), 180)


class TestTransforms(unittest.TestCase):
    def test_roundtrip_identity(self):
        p = BoardPoint(120.0, -35.0)
        x, y = field_to_body(p, 0.0, 0.0, 0.0)
        q = body_to_field(x, y, 0.0, 0.0, 0.0)
        self.assertAlmostEqual(q.x_mm, p.x_mm, places=6)
        self.assertAlmostEqual(q.y_mm, p.y_mm, places=6)

    def test_roundtrip_rotated(self):
        p = BoardPoint(300.0, 400.0)
        for yaw in (0, 37, -120, 180):
            x, y = field_to_body(p, 50.0, -60.0, yaw)
            q = body_to_field(x, y, 50.0, -60.0, yaw)
            self.assertAlmostEqual(q.x_mm, p.x_mm, places=6)
            self.assertAlmostEqual(q.y_mm, p.y_mm, places=6)

    def test_bearing(self):
        # 车在原点朝 +X，目标正前方 → 0°
        self.assertAlmostEqual(bearing_to(BoardPoint(500, 0), 0, 0, 0), 0)
        # 目标在正左 → +90°（Y 向左为正）
        self.assertAlmostEqual(bearing_to(BoardPoint(0, 500), 0, 0, 0), 90)
        # 目标在正后 → ±180
        self.assertAlmostEqual(abs(bearing_to(BoardPoint(-500, 0), 0, 0, 0)), 180)

    def test_is_behind(self):
        self.assertTrue(is_behind(170))
        self.assertTrue(is_behind(-175))
        self.assertFalse(is_behind(89))
        self.assertFalse(is_behind(-89))


class TestRect(unittest.TestCase):
    def test_inside(self):
        self.assertTrue(in_rect(BoardPoint(0, 0), 0, 0, 400, 600))

    def test_edge_is_excluded_by_margin(self):
        self.assertFalse(in_rect(BoardPoint(199, 0), 0, 0, 400, 600, margin=2))


class TestHomographyFile(unittest.TestCase):
    def test_missing_file_raises(self):
        with self.assertRaises(FileNotFoundError):
            load_homography("calibration/does_not_exist.yaml")


if __name__ == "__main__":
    unittest.main()
