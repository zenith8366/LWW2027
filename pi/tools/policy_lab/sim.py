# -*- coding: utf-8 -*-
"""蒙特卡洛战术仿真：不建物理引擎，只结算「时间 + 成败 + 分差」。

用途：① 校准 p_弃、动作耗时；② 验证「分差/秒」排序是否真的比「分值排序」好；
③ 在没有车的时候把 120 s 跑通（方案书 §6 的验收手段）。
"""
from __future__ import annotations

import math
import random
from dataclasses import dataclass
from typing import Dict, List, Optional, Tuple

from .brain import Brain
from .config import Knobs, V10, VERSIONS
from .core import (FIELD_H, FIELD_W, GOAL_H, GOAL_X0_OPP, GOAL_Y0, GOAL_Y1,
                   Action, Car, Field, MotionCfg, Piece, Pose, World, dist)
from .plan import P_ABANDON

DT = 0.2
T_END = 120.0

P_SUCCESS = {"own_push": 0.88, "harvest": 0.92, "sabotage": 0.85, "raid": 0.80}

OWN_SET = [("帅", 10), ("车", 5), ("车", 5), ("马", 3), ("马", 3), ("炮", 3), ("炮", 3),
           ("相", 2), ("相", 2), ("仕", 2), ("仕", 2),
           ("兵", 1), ("兵", 1), ("兵", 1), ("兵", 1), ("兵", 1)]
OPP_NAME = {"帅": "将", "车": "车", "马": "马", "炮": "炮", "相": "象", "仕": "士", "兵": "卒"}


def _spawn(rng: random.Random) -> List[Piece]:
    """32 枚棋子随机撒在中央 600×600 堆放区（对应规则里的随机布棋）。"""
    pieces: List[Piece] = []
    cx, cy = FIELD_W / 2, FIELD_H / 2
    half = 300.0
    pid = 0
    for team in (0, 1):
        for name, _v in OWN_SET:
            for _ in range(400):
                x = rng.uniform(cx - half + 40, cx + half - 40)
                y = rng.uniform(cy - half + 40, cy + half - 40)
                if all(math.hypot(x - p.xy[0], y - p.xy[1]) > 70 for p in pieces):
                    break
            pid += 1
            pieces.append(Piece(pid, team, name if team == 0 else OPP_NAME[name], (x, y)))
    return pieces


@dataclass
class EpisodeResult:
    my: int
    opp: int
    actions: int
    aborts: int
    raids: int
    harvests: int
    blocked: int
    log: List[Tuple[float, str, str]]

    @property
    def net(self) -> int:
        return self.my - self.opp


class Sim:
    def __init__(self, seed: int, policy: str = "rate", noise: float = 1.0,
                 version: str = "v10"):
        # 四条独立的随机流：布棋 / 推击成败 / 对手 / 视觉噪声。
        # 分开的原因：如果共用一个 Random，换一种排序就会改变抽签次数，
        # 对手的进球时刻跟着变，跨策略对比就成了假象（对方得分会被“抽”成不同值）。
        self.rng = random.Random(seed)
        self.rng_push = random.Random(seed * 31 + 7)
        self.rng_opp = random.Random(seed * 131 + 11)
        self.rng_vis = random.Random(seed * 17 + 5)
        self.field = Field()
        self.cfg = MotionCfg()
        pieces = _spawn(self.rng)
        self.w = World(
            t=0.0,
            me=Car(0, Pose(150.0, 150.0)),
            opp=Car(1, Pose(FIELD_W - 150.0, FIELD_H - 150.0)),
            pieces=pieces,
        )
        self.knobs: Knobs = VERSIONS.get(version, V10)
        self.brain = Brain(self.cfg, policy=policy, knobs=self.knobs)
        self.noise = noise
        self.pending: Optional[Tuple[Action, float, bool]] = None
        self.pending_start = 0.0
        self.opp_timer = 0.0
        self.opp_queue = sorted([p for p in pieces if p.team == 1],
                                key=lambda p: -p.value)

    # -------------------------------------------------- 结算
    def _apply(self, a: Action, ok: bool):
        w = self.w
        pc = w.by_id(a.pid)
        if pc is None:
            return
        if a.kind in ("own_push", "harvest"):
            if ok:
                pc.xy = (80.0 + self.rng_push.uniform(0, 120), w.field.own_goal_center()[1]
                         + self.rng_push.uniform(-120, 120))
            else:
                pc.xy = (pc.xy[0] + a.push_dir[0] * a.push_len * 0.5,
                         pc.xy[1] + a.push_dir[1] * a.push_len * 0.5)
            # ---- VERIFY：整枚投影是否落在门区内，不通过就补推 20 mm（最多两次）
            tries = 0
            while (not w.field.in_own_goal(pc.xy)) and tries < self.knobs.verify_retries:
                tries += 1
                if self.rng_push.random() > self.knobs.verify_retry_success:
                    pc.xy = (pc.xy[0] + a.push_dir[0] * self.knobs.verify_step,
                             pc.xy[1] + a.push_dir[1] * self.knobs.verify_step)
                    continue
                pc.xy = (pc.xy[0] + a.push_dir[0] * self.knobs.verify_step * 3,
                         pc.xy[1] + a.push_dir[1] * self.knobs.verify_step * 3)
            if w.field.in_own_goal(pc.xy):
                w.my_score += pc.value
        elif a.kind == "sabotage":
            if ok:
                pc.xy = w.field.nearest_corner(pc.xy)
            else:
                pc.xy = (pc.xy[0] + a.push_dir[0] * a.push_len * 0.45,
                         pc.xy[1] + a.push_dir[1] * a.push_len * 0.45)
        elif a.kind == "raid":
            if ok:
                pc.xy = (FIELD_W - 400.0 - 120.0, pc.xy[1])
                w.opp_score = max(0, w.opp_score - pc.value)
                # 对方还得再花一趟把它推回去 —— 排回队尾，而不是凭空消失
                self.opp_queue.append(pc)
        pc.xy = w.field.clamp(pc.xy, 40.0)
        # 我方车停到目标附近
        if a.kind in ("own_push", "harvest", "sabotage", "raid"):
            w.me.pose.x = min(max(a.approach[0], 40.0), FIELD_W - 40.0)
            w.me.pose.y = min(max(a.approach[1], 40.0), FIELD_H - 40.0)

    def _opp_tick(self):
        """对手：一条**与我们策略解耦**的作业队列。

        开局就把对手 16 枚棋按分值从大到小排好队，每 13–18 s 推一枚（85% 成功）。
        这样换排序策略不会改变对手的节奏 —— 否则跨策略对比里“对方得分”是伪差异。
        唯一的交互是拔分：被我们拔出球门的棋子会出队，对手得再花一趟把它推回去。
        """
        self.opp_timer -= DT
        if self.opp_timer > 0:
            return
        self.opp_timer = self.rng_opp.uniform(13.0, 18.0)
        while self.opp_queue:
            pc = self.opp_queue.pop(0)
            if self.field.in_opp_goal(pc.xy):
                continue          # 已经被我们拔出来了：这一趟白跑（拔分的真实收益）
            self.w.opp.pose.x = max(pc.xy[0] + 100, 60.0)
            self.w.opp.pose.y = pc.xy[1]
            if self.rng_opp.random() < 0.85:
                pc.xy = (FIELD_W - 80.0 - self.rng_opp.uniform(0, 120), FIELD_H / 2
                         + self.rng_opp.uniform(-120, 120))
                self.w.opp_score += pc.value
            return

    def _vision_noise(self):
        w = self.w
        # 3% 概率丢一帧，1% 概率持续丢
        r = self.rng_vis.random()
        if r < 0.01:
            w.frame_age = 1.2
        elif r < 0.04:
            w.frame_age = 0.4 * self.noise
        else:
            w.frame_age = 0.0
        for p in w.pieces:
            p.conf = 0.65 + 0.35 * self.rng_vis.random()

    # -------------------------------------------------- 主循环
    def _move_away(self):
        """RETREAT：真的往回退 400 mm/s（sim 里直接挪车）。"""
        w = self.w
        ux, uy = w.me.pose.x - w.opp.pose.x, w.me.pose.y - w.opp.pose.y
        n = math.hypot(ux, uy) or 1.0
        w.me.pose.x = min(max(w.me.pose.x + ux / n * 400.0 * DT, 60.0), FIELD_W - 60.0)
        w.me.pose.y = min(max(w.me.pose.y + uy / n * 400.0 * DT, 60.0), FIELD_H - 60.0)

    def run(self) -> EpisodeResult:
        w = self.w
        aborts = 0
        while w.t < T_END - 1e-6:
            self._vision_noise()

            if self.pending is None:
                st, note = self.brain.tick(w, DT)
                if st == "EXEC" and self.brain.action is not None:
                    a = self.brain.action
                    sigma = 0.22 * self.noise
                    dur = a.est_time * math.exp(self.rng_push.gauss(0, sigma))
                    ok = (dur <= 25.0) and (self.rng_push.random() < P_SUCCESS.get(a.kind, 0.85))
                    self.pending = (a, w.t + min(dur, 25.0), ok)
                    self.pending_start = w.t
                elif st == "RETREAT":
                    self._move_away()

            if self.pending is not None:
                a, t_fin, ok = self.pending
                if w.t + DT >= t_fin:
                    w.t = t_fin
                    self.pending = None
                    if ok:
                        self._apply(a, ok)
                    else:
                        aborts += 1
                        self._apply(a, False)
                    self.brain.done(w)
                else:
                    w.t += DT
            else:
                w.t += DT

            self._opp_tick()

        s = self.brain.stats
        return EpisodeResult(w.my_score, w.opp_score, s["execs"], aborts,
                             s["raids"], s["harvests"], s["blocked"], self.brain.log)


def run_many(n: int, policy: str = "rate", noise: float = 1.0, seed0: int = 0,
             version: str = "v10"):
    nets, mys, opps, acts = [], [], [], []
    for i in range(n):
        r = Sim(seed0 + i, policy=policy, noise=noise, version=version).run()
        nets.append(r.net)
        mys.append(r.my)
        opps.append(r.opp)
        acts.append(r.actions)
    k = len(nets)
    mean = lambda v: sum(v) / k
    sd = lambda v: (sum((x - mean(v)) ** 2 for x in v) / k) ** 0.5
    return dict(n=k, net=mean(nets), net_sd=sd(nets), mine=mean(mys),
                opp=mean(opps), acts=mean(acts),
                p5=sorted(nets)[max(0, int(0.05 * k) - 1)])
