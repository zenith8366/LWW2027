# -*- coding: utf-8 -*-
"""v1.0 相对 v0.9 的三处修正（集中在这里，方便对比与回滚）。

1) 拔分门槛：同一枚 60 s 内只拔一次；只拔 ≥5 分的棋子。
   理由：v0.9 仿真里 200 局触发 489 次拔分，平均每局 60 s 花在拔分上，
   把主执行时间吃光（own_push 只剩 860 次）。
2) 收割窗口：95 s -> 85 s。理由：95 s 之后常常已无可推，收割形同虚设。
3) a 类退出判据：不再依赖「门框触发」（光感应门已取消），
   改成「视觉自判整枚投影入区 + 不通过补推 20 mm（最多两次）」。
另外 p_弃 由 0.4 上调到 0.6：300 mm 挡板下，贴墙棋子更难被对方捞出来。
"""
from __future__ import annotations

from dataclasses import dataclass


@dataclass(frozen=True)
class Knobs:
    name: str = "v1.0"
    raid_min_value: int = 5          # 只拔 >=5 分的棋子
    raid_cooldown: float = 60.0      # 同一枚 60 s 内只拔一次
    harvest_start: float = 85.0      # 收割窗口起点
    verify_retries: int = 2          # 复核不通过时补推的次数
    verify_step: float = 20.0        # 每次补推 20 mm
    verify_retry_success: float = 0.70   # 补推一次的成功率
    p_abandon: float = 0.60          # 卡角后被对方放弃的概率（300 mm 挡板）


V10 = Knobs()
V09 = Knobs(name="v0.9", raid_min_value=0, raid_cooldown=0.0,
            harvest_start=95.0, verify_retries=0, p_abandon=0.40)

VERSIONS = {"v09": V09, "v10": V10}
