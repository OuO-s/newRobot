#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""右臂 B2 取料的交棒顺序回归(2026-11-27):
夹爪整形(B2_pick 槽位=本流程真正的闭爪)必须做完,才能置 EMPTY ——
EMPTY 一置,左臂轮首线程立刻降升降;夹爪没闭平台先掉会把两摞拖离/坠落。
用桩替身跑一遍 _loop_right(单臂右测模式),断言调用顺序。
用法: /usr/bin/python3 -I tests/test_b2_grip_before_empty.py"""
import site
import sys
from pathlib import Path

sys.path.append(site.getusersitepackages())     # -I 隔离模式下补回 websockets 等所在目录
sys.path.insert(0, str(Path(__file__).resolve().parent.parent))
import flow                        # noqa: E402  (webapp 目录在 sys.path)

CALLS = []


def mk_loop():
    """最小桩: 只提供 _loop_right 会碰到的属性/方法,关键调用全部记录。"""
    lo = object.__new__(flow.ArmLoop)
    lo.arm, lo.side = "armright", "right"
    lo.single_shot, lo.max_cycles, lo.cycles = True, 1, 0
    lo._cycle_t0, lo._cycle_phases, lo._cycle_actions = 0.0, [], []
    lo._cycle_gates, lo.cycle_ts, lo.phase = [], [], None
    lo.runner = _Runner()
    lo.say = lambda s: None
    lo.check_abort = lambda: None
    lo.set_phase = lambda p: None
    lo.play_action = lambda name, **kw: CALLS.append(f"play:{name}")
    lo.post_grip = lambda slot: CALLS.append(f"grip:{slot}")
    lo._has_center_marks = lambda names: False
    lo._cur_bin = lambda name=None: None
    lo._mark_cycle = lambda **kw: CALLS.append("mark_cycle")
    lo._gate_or_skip = lambda *a, **kw: CALLS.append(f"gate:{a[0]}")
    lo._startup_pbvs = lambda *a, **kw: None
    lo._has_obs_pose = lambda: False
    return lo


class _Handoff:
    center_enabled = False
    center_owner, center_wp_level = None, False

    def wait_fixture(self, want, loop=None):
        CALLS.append(f"wait:{want}")

    def enter_center(self, loop, wp_level=False):
        pass

    def exit_center(self, arm):
        pass

    def set_empty(self, by):
        CALLS.append(f"empty:{by}")

    def set_filled(self, by):
        CALLS.append(f"filled:{by}")


class _Runner:
    def __init__(self):
        self.handoff = _Handoff()
        self.cutter = object()          # 走裁剪分支(与流水线3一致)
        self.cfg = {"arms": {"armright": {
            "actions": {n: {"waypoints": [{"j": [0.0] * 6}]}
                        for n in ("B0_pre", "B1_approach", "B2_pick",
                                  "B3_transfer", "B4_place", "B5_extra")}}}}
    def cutter_on(self):
        return True

    def note(self, s):
        pass

    class _RL:
        def event(self, *a, **kw):
            pass
    runlog = _RL()


lo = mk_loop()
flow.ArmLoop._loop_right(lo)

print("调用序列:", CALLS)
gi, ei = CALLS.index("grip:B2_pick"), CALLS.index("empty:armright")
bi = CALLS.index("play:B3_transfer")
ok_order = gi < ei < bi
# 夹爪整形未配置(不产生调用)时,EMPTY 仍会置位(行为与旧版相同,不算挂)
print(f"\n[{'PASS' if ok_order else 'FAIL'}] 闭爪(grip:B2_pick)先于置 EMPTY,"
      f" EMPTY 先于 B3_transfer  (grip@{gi} empty@{ei} b3@{bi})")
need = ["grip:B2_pick", "empty:armright", "play:B3_transfer", "play:B4_place",
        "mark_cycle"]
missing = [x for x in need if x not in CALLS]
print(f"[{'PASS' if not missing else 'FAIL'}] 右臂一轮关键步齐全(缺:{missing})")
sys.exit(0 if (ok_order and not missing) else 1)
