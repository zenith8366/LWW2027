# -*- coding: utf-8 -*-
"""电机正反标定：系数换算 + 预紧脉冲 + 执行器接线。

这组用例的价值在于"边界"，不在"happy path"：
  * 没标定时（全 1.0）必须和加这一层之前**完全一样**；
  * 反向距离要用 rev 系数，而不是 fwd；
  * 预紧段不能被主推重复计算距离；
  * 配置里没有 motor_calib 块时不能崩。
"""

import sys
import unittest
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from motion.calib import (DIR_FWD, DIR_REV, AxisTrim, MotorCalib, PreloadCfg,
                          direction_of)


class TestDirection(unittest.TestCase):
    def test_sign(self):
        self.assertEqual(direction_of(-1.0), DIR_REV)
        self.assertEqual(direction_of(0.0), DIR_FWD)
        self.assertEqual(direction_of(12.5), DIR_FWD)


class TestAxisTrim(unittest.TestCase):
    def test_default_is_identity(self):
        t = AxisTrim()
        self.assertEqual(t.scale(DIR_FWD), 1.0)
        self.assertEqual(t.scale(DIR_REV), 1.0)

    def test_from_dict_partial(self):
        t = AxisTrim.from_dict({"rev": 0.97})
        self.assertEqual(t.fwd, 1.0)
        self.assertAlmostEqual(t.scale(DIR_REV), 0.97)

    def test_zero_or_negative_falls_back(self):
        # 0 会让车不动（除零 / 死速），负数会反向 —— 都当"没填"
        self.assertEqual(AxisTrim(fwd=0.0).scale(DIR_FWD), 1.0)
        self.assertEqual(AxisTrim(rev=-0.5).scale(DIR_REV), 1.0)


class TestMotorCalib(unittest.TestCase):
    def test_identity_preserves_values(self):
        c = MotorCalib()
        self.assertAlmostEqual(c.speed(150.0), 150.0)
        self.assertAlmostEqual(c.distance(-760.0), -760.0)

    def test_reverse_uses_rev_coefficient(self):
        c = MotorCalib(left=AxisTrim(fwd=1.0, rev=1.04),
                       right=AxisTrim(fwd=1.0, rev=1.04))
        self.assertAlmostEqual(c.distance(-100.0), -104.0)
        self.assertAlmostEqual(c.distance(100.0), 100.0)

    def test_left_right_average(self):
        c = MotorCalib(left=AxisTrim(fwd=1.0), right=AxisTrim(fwd=1.06))
        self.assertAlmostEqual(c.speed(100.0), 103.0)

    def test_sign_of_distance_kept(self):
        c = MotorCalib(left=AxisTrim(rev=1.05), right=AxisTrim(rev=1.05))
        self.assertLess(c.distance(-200.0), 0.0)
        self.assertGreater(c.distance(200.0), 0.0)


class TestPushSequence(unittest.TestCase):
    def test_without_preload_is_single_frame(self):
        c = MotorCalib(preload=PreloadCfg(ms=0))
        seq = c.push_sequence(760.0, 120.0)
        self.assertEqual(len(seq), 1)
        self.assertEqual(seq[0], (760.0, 120.0))

    def test_with_preload_splits_distance(self):
        c = MotorCalib(preload=PreloadCfg(ms=100, speed_mm_s=30.0, distance_mm=3.0))
        seq = c.push_sequence(760.0, 120.0)
        self.assertEqual(len(seq), 2)
        pre, main = seq
        self.assertEqual(pre, (3.0, 30.0))
        self.assertAlmostEqual(main[1], 120.0)
        # 两段加起来必须正好是原来那么长，不能多推也不能少推
        self.assertAlmostEqual(pre[0] + main[0], 760.0)

    def test_short_push_skips_preload(self):
        # 距离只比预紧大一点点时，拆两段没意义（STM32 按整帧走，太碎反而抖）
        c = MotorCalib(preload=PreloadCfg(ms=100, distance_mm=3.0))
        self.assertEqual(len(c.push_sequence(5.0, 120.0)), 1)

    def test_negative_push_preload_sign(self):
        c = MotorCalib(preload=PreloadCfg(ms=100, distance_mm=3.0))
        pre, main = c.push_sequence(-300.0, 120.0)
        self.assertLess(pre[0], 0.0)
        self.assertAlmostEqual(pre[0] + main[0], -300.0)

    def test_calib_applies_to_preload_total(self):
        c = MotorCalib(left=AxisTrim(rev=1.04), right=AxisTrim(rev=1.04),
                       preload=PreloadCfg(ms=100, distance_mm=3.0))
        pre, main = c.push_sequence(-760.0, 120.0)
        self.assertAlmostEqual(pre[0] + main[0], -790.4, places=3)


class TestFromConfig(unittest.TestCase):
    def test_missing_block_gives_identity(self):
        class Cfg(dict):
            def get(self, key, default=None):
                return default
        c = MotorCalib.from_config(Cfg())
        self.assertEqual(str(c), str(MotorCalib()))

    def test_reads_nested_dict(self):
        c = MotorCalib.from_config({
            "motion.motor_calib": {
                "left": {"fwd": 1.02, "rev": 1.05},
                "right": {"fwd": 1.0, "rev": 1.03},
                "preload": {"ms": 120, "speed_mm_s": 25, "distance_mm": 4},
            }
        })
        self.assertAlmostEqual(c.left.fwd, 1.02)
        self.assertAlmostEqual(c.right.rev, 1.03)
        self.assertEqual(c.preload.ms, 120)
        self.assertAlmostEqual(c.preload.distance_mm, 4.0)

    def test_yaml_roundtrip_if_available(self):
        try:
            import yaml  # noqa: F401
        except Exception:                       # noqa: BLE001
            self.skipTest("缺 PyYAML")
        from config_loader import load_params
        p = load_params(validate=False)
        calib = MotorCalib.from_config(p)
        self.assertGreater(calib.speed(100.0), 0.0)


if __name__ == "__main__":
    unittest.main(verbosity=2)
