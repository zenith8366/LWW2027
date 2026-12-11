# -*- coding: utf-8 -*-
"""逐项消融：从 v0.9 出发，每次只改一处，看净差变成多少。

跑法： python dec/sweep.py [N]
"""
import sys
from dataclasses import replace

from .config import V09
from .sim import run_many

N = int(sys.argv[1]) if len(sys.argv) > 1 else 300

CASES = [
    ("v0.9 基线", V09, "v09"),
    ("+ 拔分门槛（≥5 分 / 60 s 冷却）", replace(V09, raid_min_value=5, raid_cooldown=60.0), "v09"),
    ("+ 收割提前到 85 s", replace(V09, harvest_start=85.0), "v09"),
    ("+ 补推复核（VERIFY ×2）", replace(V09, verify_retries=2), "v09"),
    ("+ p_弃 0.4→0.6", replace(V09, p_abandon=0.60), "v09"),
    ("v1.0（四项全开）", replace(V09, name="v1.0", raid_min_value=5, raid_cooldown=60.0,
                              harvest_start=85.0, verify_retries=2, p_abandon=0.60), "v10"),
]


def run(case):
    label, knobs, ver = case
    import dec.sim as S
    S.VERSIONS[ver] = knobs
    d = run_many(N, "rate", version=ver)
    return label, d


if __name__ == "__main__":
    rows = [run(c) for c in CASES]
    print(f"{'方案':<34}{'净差':>8}{'我方':>7}{'对方':>7}{'动作':>7}{'5%分位':>8}")
    for label, d in rows:
        print(f"{label:<34}{d['net']:>+8.1f}{d['mine']:>7.1f}{d['opp']:>7.1f}"
              f"{d['acts']:>7.1f}{d['p5']:>+8d}")
