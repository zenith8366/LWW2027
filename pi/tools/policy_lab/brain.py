# -*- coding: utf-8 -*-
"""三态状态机 + 四条硬约束 + 2 分钟时间预算。

Brain.tick(world) 每次返回 (新世界, 本拍动作名, 说明)；sim 负责推进时间和结算进球。
真实车上把 sim 换成「读串口 + 视觉」，Brain 本身不用改。
"""
from __future__ import annotations

import math
from typing import Dict, List, Optional, Tuple

from .core import (FIELD_H, FIELD_W, GOAL_H, GOAL_W, GOAL_Y0, GOAL_Y1,
                   Action, Car, Field, MotionCfg, Piece, Pose, World, dist,
                   travel_time)
from .config import Knobs, V10
from .plan import (all_candidates, candidates_harvest, candidates_own_push,
                   candidates_raid, candidates_sabotage)

SCAN, EXEC, RETREAT = "SCAN", "EXEC", "RETREAT"

T_SCAN_TIMEOUT = 8.0
T_EXEC_TIMEOUT = 25.0
T_RETREAT_TIMEOUT = 6.0
T_BLACKLIST = 20.0
T_LOST_WAIT = 0.30
T_LOST_ABORT = 1.00

T_HARVEST_START = 95.0
T_STOP = 108.0
T_RAID_WIN = (55.0, 75.0)
T_HALFTIME = 60.0

SAFE_STOP_MM = 200.0
SAFE_AT_RISK_MM = 400.0
SAFE_RAID_MM = 800.0
V_REL_RISK = 0.15


class Brain:
    def __init__(self, cfg: MotionCfg = MotionCfg(), policy: str = "rate",
                 knobs: Knobs = V10):
        self.cfg = cfg
        self.policy = policy          # rate | value | nearest
        self.knobs = knobs
        self.raid_last: Dict[int, float] = {}
        self.state = SCAN
        self.action: Optional[Action] = None
        self.state_t = 0.0
        self.blacklist: Dict[int, float] = {}   # pid -> 解禁时刻
        self.stats = dict(scans=0, execs=0, aborts=0, raids=0,
                          harvests=0, blocked=0, retreats=0)
        self.log: List[Tuple[float, str, str]] = []

    # -------------------------------------------------- 对外
    def tick(self, w: World, dt: float = 1.0 / 3.0) -> Tuple[str, str]:
        """返回 (state, 说明)。动作已写入 self.action。dt 为真实经过时间。"""
        self.state_t += dt
        if w.t >= T_STOP:
            self.action = None
            return SCAN, "T4 停稳"

        # 异常边：丢帧
        if w.frame_age > T_LOST_ABORT:
            self._enter(RETREAT)
            return RETREAT, "丢帧 >1 s，强制撤退"
        if w.frame_age > T_LOST_WAIT:
            self.action = None
            return SCAN, "丢帧 >300 ms，WAIT 冻结"

        if self.state == SCAN:
            # 与对方车过近：先脱离，再谈动作（禁冲撞是硬约束，不是建议）
            if dist(w.me.pose.xy, w.opp.pose.xy) < SAFE_STOP_MM:
                self._enter(RETREAT)
                self.action = None
                return RETREAT, "对方车 <200 mm，先脱离"
            act = self._choose(w)
            if act is None:
                act = self._reposition(w)
            if act is None:
                if self.state_t > T_SCAN_TIMEOUT:
                    self.log.append((w.t, "SCAN", "无候选，挪位重扫"))
                    self.state_t = 0.0
                self.action = None
                return SCAN, "无合格候选"
            self.action = act
            self.stats["scans"] += 1
            self.stats["execs"] += 1
            if act.kind == "raid":
                self.stats["raids"] += 1
            if act.kind == "harvest":
                self.stats["harvests"] += 1
            self.log.append((w.t, act.kind, act.note))
            self._enter(EXEC)
            return EXEC, act.note

        if self.state == EXEC:
            if self.state_t > T_EXEC_TIMEOUT:
                self.stats["aborts"] += 1
                if self.action:
                    self.blacklist[self.action.pid] = w.t + T_BLACKLIST
                self._enter(RETREAT)
                return RETREAT, "执行超时，放弃并拉黑"
            return EXEC, "执行中"

        if self.state == RETREAT:
            if self.state_t > 2.0:
                self._enter(SCAN)
                return SCAN, "退回完成"
            return RETREAT, "后退 200–300 mm"

        self._enter(SCAN)
        return SCAN, "复位"

    def done(self, w: World):
        """sim 在动作结算完成后调用，让状态机进入 RETREAT。"""
        self.stats["retreats"] += 1
        self._enter(RETREAT)

    # -------------------------------------------------- 内部
    def _enter(self, st: str):
        self.state = st
        self.state_t = 0.0
        if st == SCAN:
            self.action = None

    def _candidates(self, w: World) -> List[Action]:
        """所有候选；过了收割窗口只优先收割，但**绝不把自己饿死**。

        v0.9 的写法是 `if t >= 95: return harvest`，一旦收割为空就直接 hold，
        这正是 v1.0 首轮「hold 从 163 涨到 343、净差反而变差」的原因。
        """
        allc = all_candidates(w, self.cfg)
        if w.t >= self.knobs.harvest_start:
            harv = [a for a in allc if a.kind == "harvest"]
            if harv:
                return harv
        return allc

    def _choose(self, w: World) -> Optional[Action]:
        cands = self._candidates(w)
        cands = [a for a in cands if self._pass_safety(w, a)]
        # 拉黑过滤
        cands = [a for a in cands if self.blacklist.get(a.pid, -1) < w.t]
        if not cands:
            return self._reposition(w)

        # 拔分门槛对三种排序一视同仁：不然「按分值」会靠刷拔分取胜，比的就不是排序了
        cands = [a for a in cands
                 if a.kind != "raid"
                 or (self._raid_value_ok(w, a)
                     and w.t - self.raid_last.get(a.pid, -1e9) >= self.knobs.raid_cooldown)]

        # 60 s 缓冲：净差不足 20 就切「只做最近可分」
        if w.t >= T_HALFTIME and w.net() < 20:
            return min(cands, key=lambda a: a.est_time)

        if self.policy == "value":
            return max(cands, key=lambda a: (a.delta, -a.est_time))
        if self.policy == "nearest":
            return min(cands, key=lambda a: a.est_time)

        # ---- 默认：分差/秒。拔分只做补位（§3.3 四条）
        raids = [a for a in cands if a.kind == "raid"]
        normal = [a for a in cands if a.kind != "raid"]
        best = max(normal, key=lambda a: a.rate) if normal else None
        in_win = T_RAID_WIN[0] <= w.t <= T_RAID_WIN[1]
        raids = [a for a in raids
                 if self._raid_value_ok(w, a)
                 and w.t - self.raid_last.get(a.pid, -1e9) >= self.knobs.raid_cooldown]
        if in_win and raids and self._raid_ok(w) and (best is None or best.rate < 0.30):
            chosen = max(raids, key=lambda a: a.rate)
            self.raid_last[chosen.pid] = w.t
            return chosen
        if best is not None:
            return best
        if raids:
            chosen = max(raids, key=lambda a: a.rate)
            self.raid_last[chosen.pid] = w.t
            return chosen
        # 最后一道兜底：宁可推一枚 1 分的兵，也不要原地站着
        own = [a for a in cands if a.kind in ("own_push", "harvest")]
        if own:
            return max(own, key=lambda a: a.rate)
        return self._reposition(w)

    def _raid_value_ok(self, w: World, a: Action) -> bool:
        pc = w.by_id(a.pid)
        return pc is not None and pc.value >= self.knobs.raid_min_value

    def _raid_ok(self, w: World) -> bool:
        banked = [p for p in w.pieces if p.team == 1 and w.field.in_opp_goal(p.xy)]
        if sum(p.value for p in banked) < 10:
            return False
        if dist(w.opp.pose.xy, w.field.opp_goal_center()) <= SAFE_RAID_MM:
            return False
        return True

    def _reposition(self, w: World) -> Optional[Action]:
        """没有可用动作时，挪到一个远离对方车、靠近我方半场的选位点。"""
        mx, my = w.me.pose.xy
        ox, oy = w.opp.pose.xy
        ux, uy = (mx - ox), (my - oy)
        n = math.hypot(ux, uy) or 1.0
        tx = min(max(mx + ux / n * 500.0, 120.0), FIELD_W * 0.45)
        ty = min(max(my + uy / n * 500.0, 120.0), FIELD_H - 120.0)
        t = travel_time(w.me.pose.xy, (tx, ty), w.me.pose.theta, self.cfg) + 0.5
        return Action("hold", -1, (tx, ty), (0.0, 0.0), 0.0, t, 0.0, 0.0, "避让选位")

    def _pass_safety(self, w: World, a: Action) -> bool:
        f = w.field
        # 禁冲撞：太近就不做任何动作
        d_opp = dist(w.me.pose.xy, w.opp.pose.xy)
        if d_opp < SAFE_STOP_MM:
            self.stats["blocked"] += 1
            return False
        if a.kind in ("sabotage", "raid") and d_opp < SAFE_AT_RISK_MM:
            self.stats["blocked"] += 1
            return False
        # 到点必须在场内
        if not (10 <= a.approach[0] <= FIELD_W - 10 and 10 <= a.approach[1] <= FIELD_H - 10):
            return False
        # 拔分：对方车不能守门
        if a.kind == "raid" and dist(w.opp.pose.xy, f.opp_goal_center()) < SAFE_RAID_MM:
            return False
        return True
