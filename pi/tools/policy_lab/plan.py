# -*- coding: utf-8 -*-
"""候选动作生成 + 三类动作的「分差/秒」——这就是方案书 §3 的可执行版。

三类动作：
  a  推自己  own_push   —— 把自己棋子推进己方球门
  b  废对方  sabotage   —— 把对方棋子卡到角/贴墙，让它用不上
  c  拔分    raid       —— 进对方门区，把已入门的对方棋子顶出来 200 mm
另有一类 harvest：收尾阶段只做门口附近的快速入区（T3）。
"""
from __future__ import annotations

import math
from typing import List, Optional

from .core import (FIELD_H, FIELD_W, GOAL_H, GOAL_W, GOAL_Y0, GOAL_Y1,
                   Action, Field, MotionCfg, Piece, World, dist, push_time,
                   travel_time)

# ---------------------------------------------------------------- 可调参数
TAU_OWN = 18.8        # s，对方推一枚帅的时间（方案书 §3.1 的 t̄）
P_ABANDON = 0.40      # 卡角后被对方放弃的经验概率（实车一次即可校准）
PUSH_SPEED = 0.22     # 卡角时平均推动速度 m/s


def _unit(a, b):
    d = dist(a, b)
    if d < 1e-6:
        return (1.0, 0.0)
    return ((b[0] - a[0]) / d, (b[1] - a[1]) / d)


def _approach_point(piece_xy, push_dir, gap=90.0):
    """推板前缘准备位：在棋子的 -push_dir 方向退开 gap。"""
    return (piece_xy[0] - push_dir[0] * gap, piece_xy[1] - push_dir[1] * gap)


def _push_len_to_goal(piece_xy, push_dir, goal_center, in_goal_fn, step=25.0):
    """沿 push_dir 走多远能让棋子整枚进区（用采样近似，含 20 mm 余量）。"""
    n = 0.0
    p = piece_xy
    while n < 2600.0:
        p = (p[0] + push_dir[0] * step, p[1] + push_dir[1] * step)
        n += step
        if in_goal_fn(p):
            return n + 20.0
    return 0.0


# ---------------------------------------------------------------- a 推自己
def candidates_own_push(w: World, cfg: MotionCfg, field: Field) -> List[Action]:
    out: List[Action] = []
    gc = field.own_goal_center()
    for pc in w.pieces:
        if pc.team != 0 or field.in_own_goal(pc.xy) or pc.conf < 0.5:
            continue
        d = _unit(pc.xy, gc)
        # 粗略：先走到棋子背后，再沿 d 推
        approach = _approach_point(pc.xy, d, cfg.approach_gap)
        if not (30 <= approach[0] <= FIELD_W - 30 and 30 <= approach[1] <= FIELD_H - 30):
            continue
        plen = _push_len_to_goal(pc.xy, d, gc, field.in_own_goal)
        if plen <= 0:
            continue
        t = (travel_time(w.me.pose.xy, approach, w.me.pose.theta, cfg)
             + push_time(plen, cfg) + cfg.retreat_time + 2.0)   # +2 s 确认
        delta = float(pc.value)
        out.append(Action("own_push", pc.pid, approach, d, plen, t, delta,
                          delta / t, f"推己方{pc.name}"))
    return out


# ---------------------------------------------------------------- b 废对方
def candidates_sabotage(w: World, cfg: MotionCfg, field: Field) -> List[Action]:
    out: List[Action] = []
    for pc in w.pieces:
        if pc.team == 0 or field.in_opp_goal(pc.xy) or pc.conf < 0.5:
            continue
        # 只做我方半场 / 中线附近，单程 <= 1.2 m
        if pc.xy[0] > FIELD_W * 0.55:
            continue
        if dist(w.me.pose.xy, pc.xy) > 1200.0:
            continue
        tgt = field.nearest_corner(pc.xy)
        d = _unit(pc.xy, tgt)
        approach = _approach_point(pc.xy, d, cfg.approach_gap)
        if not (20 <= approach[0] <= FIELD_W - 20 and 20 <= approach[1] <= FIELD_H - 20):
            continue
        plen = dist(pc.xy, tgt)
        if plen < 120.0:          # 已经贴角，别白跑
            continue
        move_s = plen / (PUSH_SPEED * 1000.0)
        delta = pc.value * (P_ABANDON + (1 - P_ABANDON) * move_s / TAU_OWN)
        t = (travel_time(w.me.pose.xy, approach, w.me.pose.theta, cfg)
             + push_time(plen, cfg) + cfg.retreat_time + 2.0)
        out.append(Action("sabotage", pc.pid, approach, d, plen, t, delta,
                          delta / t, f"卡角对方{pc.name}"))
    return out


# ---------------------------------------------------------------- c 拔分
def candidates_raid(w: World, cfg: MotionCfg, field: Field) -> List[Action]:
    out: List[Action] = []
    banked = [p for p in w.pieces if p.team == 1 and field.in_opp_goal(p.xy)]
    if not banked:
        return out
    total = sum(p.value for p in banked)
    for pc in banked:
        d = (1.0, 0.0)                      # 往场地方向（-x）推出门线
        approach = (pc.xy[0] + 90.0, pc.xy[1])
        approach = field.clamp(approach, 40.0)
        plen = (pc.xy[0] - (FIELD_W - GOAL_W)) + 200.0     # 推出门线 200 mm
        if plen <= 0:
            continue
        # 深入对方门区，路上更慢：按 0.4 m/s 折损
        d_go = dist(w.me.pose.xy, approach)
        t = (d_go / 400.0 + push_time(plen, cfg) + cfg.retreat_time * 1.5 + 3.0)
        delta = float(pc.value)
        if len(banked) >= 2:
            delta = float(total) * 0.9      # 一趟能带走多枚时按 90% 计
        out.append(Action("raid", pc.pid, approach, d, plen, t, delta,
                          delta / t, f"拔对方门内{pc.name}"))
    return out


# ---------------------------------------------------------------- T3 收割
def candidates_harvest(w: World, cfg: MotionCfg, field: Field) -> List[Action]:
    out: List[Action] = []
    gc = field.own_goal_center()
    for pc in w.pieces:
        if pc.team != 0 or field.in_own_goal(pc.xy):
            continue
        if not field.near_own_goal(pc.xy, 400.0):
            continue
        d = _unit(pc.xy, gc)
        approach = _approach_point(pc.xy, d, cfg.approach_gap)
        plen = _push_len_to_goal(pc.xy, d, gc, field.in_own_goal)
        if plen <= 0:
            continue
        t = travel_time(w.me.pose.xy, approach, w.me.pose.theta, cfg) + push_time(plen, cfg) + 1.5
        delta = float(pc.value)
        out.append(Action("harvest", pc.pid, approach, d, plen, t, delta,
                          delta / t, f"收割{pc.name}"))
    return out


def all_candidates(w: World, cfg: MotionCfg) -> List[Action]:
    f = w.field
    return (candidates_own_push(w, cfg, f)
            + candidates_sabotage(w, cfg, f)
            + candidates_raid(w, cfg, f))
