#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""README.md 补丁: 流水线「点位调试」(2026-12-22)的三处说明。
用法: /usr/bin/python3 tests/debug_readme_patch.py [web 根目录](缺省=本文件所在仓库)"""
import sys
from pathlib import Path

ROOT = Path(sys.argv[1]) if len(sys.argv) > 1 else Path(__file__).resolve().parent.parent
P = ROOT / "README.md"
s = P.read_text(encoding="utf-8")
assert "点位调试" not in s, "README 已经打过点位调试补丁"


def rep(old: str, new: str) -> None:
    global s
    assert s.count(old) == 1, f"锚点命中 {s.count(old)} 次(应 1): {old[:50]!r}"
    s = s.replace(old, new)


# 1) 第 9 Tab 那一行
rep("单步确认联调、真空中途触发。详见 `doc/双臂协同上下料工作流方案_2026-10-20.md`;",
    "单步确认联调、真空中途触发、**点位调试**(2026-12-22: 臂卡顶部「开始调试·带 PBVS」= 按流水线"
    "同一段代码先做一次启动定标,之后每个路点行的「到这」停在**含启动 Δ 的实跑位置**、调试栏里点动"
    "微调、「覆盖」自动把 Δ 扣掉再存;「开始调试·不开 PBVS」= 原示教点逐点停,第一次录位置用)。"
    "详见 `doc/双臂协同上下料工作流方案_2026-10-20.md`;")
# 2) 模块表
rep("| `depth_provider.py` | fd_cameras_hub 相机会话封装",
    "| `flow_debug.py` | **点位调试**(2026-12-22): 每臂一个调试会话 —— 按流水线同一段代码做启动定标"
    "并锁存 Δ(`_shifted_wps`),路点「到这」走含 Δ 的实跑位置(停在上一点只走这一段,否则从点1顺走,"
    "不触发真空/到点等待),「覆盖/加点」把当前位姿逆变换回示教系再存(存前回程校验),"
    "试跑带 Δ;换方案/重录参考/整机挪了自动失效。接口 `/api/flow/debug/*`;`flow.py` 不改 |\n"
    "| `depth_provider.py` | fd_cameras_hub 相机会话封装")
# 3) 测试那一行
rep("`jsc_check.py`(前端语法)+ `tour_page_smoke.py`(无头浏览器冒烟,只读) |",
    "`jsc_check.py`(前端语法)+ `tour_page_smoke.py`(无头浏览器冒烟,只读);"
    "点位调试: `test_flow_debug.py`(要 source ROS、不带 -I;`DBG_MUTANT=1..6` 改坏对照)+"
    "`test_debug_front.py`(node 桩 DOM)+ `debug_page_smoke.py`(无头浏览器,只读) |")
P.write_text(s, encoding="utf-8")
print(f"written: {P}")
