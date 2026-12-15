"""两份配置的读取与校验：config/board.yaml（规则）+ config/strategy.yaml（策略）。

与 common.load_yaml 的关系：load_yaml 只负责“读文件”，这里负责“合起来 + 校验”。
其它模块只 `from config_loader import load_params`，不要各自去读 yaml。
"""

from __future__ import annotations

from typing import Any

from common import load_yaml

BOARD_CFG = "config/board.yaml"
STRATEGY_CFG = "config/strategy.yaml"
EXPECTED_MAJOR = "1"


class ConfigError(RuntimeError):
    pass


class Params:
    def __init__(self, board: dict, strategy: dict) -> None:
        self.board = board
        self.strategy = strategy
        self._merged = {**board, **strategy}

    # ---- 读取 ---------------------------------------------------------
    def __getitem__(self, dotted: str) -> Any:
        cur: Any = self._merged
        for key in dotted.split("."):
            if not isinstance(cur, dict) or key not in cur:
                raise KeyError(f"参数缺失: {dotted}")
            cur = cur[key]
        return cur

    def get(self, dotted: str, default: Any = None) -> Any:
        try:
            return self[dotted]
        except KeyError:
            return default

    @property
    def self_goal_xy(self) -> tuple[float, float]:
        x, y = self["goals.self_goal_xy"]
        return float(x), float(y)

    # ---- 校验 ---------------------------------------------------------
    def validate(self, *, debug: bool = False) -> None:
        problems: list[str] = []

        for name, cfg in (("board", self.board), ("strategy", self.strategy)):
            ver = str(cfg.get("schema_version", ""))
            if ver.split(".")[0] != EXPECTED_MAJOR:
                problems.append(f"{name}.schema_version={ver}，期望 {EXPECTED_MAJOR}.x")

        # 规则层：数字必须和 PDF 一致
        rules = {
            "field.length_mm": 3000,
            "field.width_mm": 2000,
            "field.wall_height_mm": 300,
            "piece.thickness_mm": 17,
            "piece.max_score_per_side": 45,
            "robot.max_mass_kg": 2.5,
        }
        for key, expect in rules.items():
            if self.get(key) != expect:
                problems.append(f"{key}={self.get(key)} 与规程 {expect} 不一致")

        if self["robot.pusher_clearance_mm"] >= self["piece.thickness_mm"]:
            problems.append("推板下沿必须低于棋子厚度（17 mm），否则推不动")

        # 目标球门坐标在 F 系（原点=己方发车区中心，X→对方，Y→己方左侧）。
        # 发车区在角上 300×300，中心框系 (150,150)；球门区在左/右墙 400×600，中心框系 (200,1000)。
        gx, gy = self["field.goal_zone_mm"]
        stx, sty = self["field.start_zone_mm"]
        L, W = self["field.length_mm"], self["field.width_mm"]
        exp_self = (gx / 2.0 - stx / 2.0, W / 2.0 - sty / 2.0)
        exp_enemy = (L - gx / 2.0 - stx / 2.0, exp_self[1])
        sx, sy = self.self_goal_xy
        ex, ey = (float(v) for v in self["goals.enemy_goal_xy"])
        if abs(sx - exp_self[0]) > 1.0 or abs(sy - exp_self[1]) > 1.0:
            problems.append(
                f"己方球门中心 F=({sx:.1f},{sy:.1f}) 应为 ({exp_self[0]:.1f},{exp_self[1]:.1f})"
                "（规程：己方棋子进己方球门才计分；F 原点在角上的发车区中心）")
        if abs(ex - exp_enemy[0]) > 1.0 or abs(ey - exp_enemy[1]) > 1.0:
            problems.append(
                f"对方球门中心 F=({ex:.1f},{ey:.1f}) 应为 ({exp_enemy[0]:.1f},{exp_enemy[1]:.1f})")

        problems.extend(self._check_fault_thresholds())

        if problems:
            msg = "配置校验失败:\n  - " + "\n  - ".join(problems)
            if debug:
                import logging
                logging.getLogger("config").warning("%s\n（debug 模式放行）", msg)
            else:
                raise ConfigError(msg)

    def _check_fault_thresholds(self) -> list[str]:
        out = []
        warn = self["fault.battery_warn_v"]
        stop = self["fault.battery_stop_v"]
        if not stop < warn:
            out.append("欠压两级阈值必须 stop < warn")
        if self["comm.stale_ms"] <= 0:
            out.append("comm.stale_ms 必须 > 0")
        if self["decision.prefer_reverse_within_deg"] != 90:
            out.append("prefer_reverse_within_deg 建议固定 90（超过 90° 停下掉头更慢）")
        return out


def load_params(debug: bool = False, *, validate: bool = True) -> Params:
    p = Params(load_yaml(BOARD_CFG), load_yaml(STRATEGY_CFG))
    if validate:
        p.validate(debug=debug)
    return p
