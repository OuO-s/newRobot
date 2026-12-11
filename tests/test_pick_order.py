#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""整箱吸取·分层/右→左/固定位号 + 不可达不回退·人工干预信号 回归(2026-12-04)。

1) pick_flow.order_bags: 高度轴=基座 y(旧版误用横向 z)、层号 1 起、层内右→左
   不分排、位号按"袋子怎么少的"定锚(顶层空位在右 / 下层从右露出),用今天两次
   真实扫描的 p_base + 合成 5 层整箱重放;
2) 物料检测页 PickJob: 直达规划不出 → 不退回分段走廊、零运动、发人工干预
   信号并点名哪一袋;干跑不发;
3) 流水线 ArmLoop.scan_and_pick: 队首=最高层最右袋;规划不出 → 不停线:
   发信号并挂起等人工,确认后跳过这袋(按位置记)、重扫吸下一袋;能吸的都跳过 /
   重扫没检到目标 → 也是挂起(2026-12-09,原先是停线);软停可打断挂起;不走
   走廊;运动后失败不被误判成不可达;
4) intervention.HUB / HTTP 接口 / pick 配置项 / 运行日志导出。
不连机器人/相机。用法: /usr/bin/python3 -I tests/test_pick_order.py"""
import copy
import json
import site
import sys
import threading
import tempfile
import time
from collections import deque
from http.server import BaseHTTPRequestHandler, HTTPServer
from pathlib import Path

import numpy as np

sys.path.append(site.getusersitepackages())
WEB = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(WEB))

import flow                                   # noqa: E402
import flow_runlog                            # noqa: E402
import intervention                           # noqa: E402
import pick_flow as pf                        # noqa: E402
import pick_store                             # noqa: E402

FAILS = []


def check(name, cond, detail=""):
    print(("PASS " if cond else "FAIL ") + name
          + (f"  [{detail}]" if detail and not cond else ""))
    if not cond:
        FAILS.append(name)


def row(x, y, z, **kw):
    r = {"p_base": [float(x), float(y), float(z)], "cls": "back",
         "conf": 0.9, "z_mm": 480.0}
    r.update(kw)
    return r


def order(rows, **kw):
    return pf.order_bags([copy.deepcopy(r) for r in rows], **kw)


def labels(rows):
    return [r["label"] for r in rows]


def full_box(n_layers=5, h_top=-0.20, pitch=0.045, yaw_deg=15.0,
             tilt=0.008):
    """合成整箱: 每层 2 排×6(排距 0.15m、袋距 0.068m),整箱绕竖轴转 yaw,
    同层高度带 ±tilt 噪声(种子固定)。tag=(层, 排, 序),排 0 = 靠机身(x 大)。"""
    th = np.radians(yaw_deg)
    c, s = np.cos(th), np.sin(th)
    rng = np.random.default_rng(3)
    out = []
    for L in range(n_layers):
        for r_i, xc in ((0, 0.12), (1, -0.03)):
            for k in range(6):
                zz = 0.46 + 0.068 * k + (0.034 if r_i == 0 else 0.0)
                dx, dz = xc - 0.07, zz - 0.64          # 绕 (0.07, 0.64) 转
                out.append(row(0.07 + dx * c - dz * s,
                               h_top - pitch * L + rng.uniform(-tilt, tilt),
                               0.64 + dx * s + dz * c, tag=(L, r_i, k)))
    return out


# ---------------------------------------------------------------- 1) 排序
def t_real_scans():
    """今天两次真实扫描(只留 p_base)。旧版把它们编成"每袋一层、从左往右"。"""
    snap_1334 = [        # 13:34: 顶层剩 4 袋(左端),下层从右端露出 8 袋
        (0.076, -0.200, 0.845), (-0.070, -0.204, 0.805), (0.096, -0.201, 0.778),
        (-0.052, -0.204, 0.734), (0.124, -0.243, 0.709), (-0.037, -0.250, 0.670),
        (0.133, -0.243, 0.636), (-0.016, -0.251, 0.601), (0.148, -0.249, 0.570),
        (-0.006, -0.250, 0.530), (0.169, -0.245, 0.501), (0.013, -0.246, 0.463)]
    out = order([row(*p) for p in snap_1334], layer_mm=25.0)
    check("真实 13:34: 分两层(4+8),层号 1 起",
          [r["layer"] for r in out] == [1] * 4 + [2] * 8, str(labels(out)))
    check("真实 13:34: 先顶层后下层,层内右→左(基座 z 升序)",
          labels(out) == ["L1-9", "L1-10", "L1-11", "L1-12",
                          "L2-1", "L2-2", "L2-3", "L2-4",
                          "L2-5", "L2-6", "L2-7", "L2-8"], str(labels(out)))
    check("真实 13:34: order = 1..N 全局顺位,rows[0] = 最高层最右袋",
          [r["order"] for r in out] == list(range(1, 13))
          and out[0]["p_base"][2] == 0.734, str(out[0]))

    snap_1416 = [        # 14:16: 一整层 12 袋同高
        (0.011, -0.331, 0.441), (0.167, -0.335, 0.487), (-0.005, -0.337, 0.512),
        (0.148, -0.338, 0.560), (-0.024, -0.337, 0.586), (0.139, -0.332, 0.630),
        (-0.045, -0.337, 0.656), (0.125, -0.333, 0.700), (-0.064, -0.339, 0.724),
        (0.093, -0.333, 0.763), (-0.087, -0.336, 0.795), (0.070, -0.332, 0.831)]
    out = order([row(*p) for p in snap_1416], layer_mm=25.0)
    check("真实 14:16: 整层 12 袋同层,位号 1..12 从右往左",
          labels(out) == [f"L1-{i}" for i in range(1, 13)], str(labels(out)))
    check("真实 14:16: 顺位 1 = 最右(z 最小),不再是最左",
          out[0]["p_base"][2] == 0.441 and out[-1]["p_base"][2] == 0.831)
    old_first = max(snap_1416, key=lambda p: p[2])       # 旧版: z 降序队首
    check("对照: 旧算法在同一份数据上队首是最左(z 最大) —— 与需求相反",
          old_first[2] == 0.831)


def t_full_box_progress():
    """满箱 5 层: 位号 1..12;逐袋右→左吸顶层,其余袋位号不变;下层露出时
    1..k,清空上层升格后位号连续不变(上层按同一顺序被吸走)。"""
    box = full_box()
    out = order(box, layer_mm=25.0)
    check("满箱: 5 层 × 12,层号 1..5",
          sorted({r["layer"] for r in out}) == [1, 2, 3, 4, 5],
          str(sorted({r["layer"] for r in out})))
    check("满箱: 每层位号恰为 1..12",
          all(sorted(r["slot"] for r in out if r["layer"] == L) == list(range(1, 13))
              for L in range(1, 6)))
    check("满箱: 顺位 = L1 的 1..12 → L2 的 1..12 …(同层高差 ±8mm 不拆层)",
          labels(out) == [f"L{L}-{s}" for L in range(1, 6) for s in range(1, 13)],
          str(labels(out)[:14]))
    per_layer_z = [[r["p_base"][2] for r in out if r["layer"] == L]
                   for L in range(1, 6)]
    check("满箱: 每层内基座 z 单调不减(右→左,与整箱转 15° 无关)",
          all(all(a <= b for a, b in zip(zs, zs[1:])) for zs in per_layer_z),
          str([sorted(zs) != zs for zs in per_layer_z]))

    l1 = [r for r in box if r["tag"][0] == 0]
    l2 = [r for r in box if r["tag"][0] == 1]
    full_slot = {r["tag"]: r["slot"] for r in order(l1, layer_mm=25.0)}

    # 逐袋吸顶层: 每次吸走队首,其余袋位号必须与满层时相同
    cur = [copy.deepcopy(r) for r in l1]
    stable, n_picks = True, 0
    while cur:
        o = order(cur, layer_mm=25.0)
        if any(r["slot"] != full_slot[r["tag"]] for r in o):
            stable = False
        cur = [r for r in cur if r["tag"] != o[0]["tag"]]
        n_picks += 1
    check("逐袋吸顶层: 12 步里剩余袋的位号始终 = 满层时的位号(不重排)",
          stable and n_picks == 12)

    # 上层按吸取顺序被吸走 m 袋 → 下层在同一位置(同排同序)露出 m 袋
    m = 5
    gone = {(r["tag"][1], r["tag"][2]) for r in order(l1, layer_mm=25.0)[:m]}
    o = order([r for r in l1 if (r["tag"][1], r["tag"][2]) not in gone]
              + [r for r in l2 if (r["tag"][1], r["tag"][2]) in gone],
              layer_mm=25.0)
    check("露出: 顶层剩 7 → 位号 6..12(与满层时相同)",
          sorted(r["slot"] for r in o if r["layer"] == 1) == list(range(6, 13))
          and all(full_slot[r["tag"]] == r["slot"] for r in o if r["layer"] == 1),
          str([r["label"] for r in o]))
    check("露出: 下层露出 5 袋 → 位号 1..5",
          sorted(r["slot"] for r in o if r["layer"] == 2) == [1, 2, 3, 4, 5],
          str([r["label"] for r in o]))
    full_l2 = {r["tag"]: r["slot"] for r in order(l2, layer_mm=25.0)}
    check("露出: 下层露出袋的位号 = 它整层可见时的位号(从右端 1..k)",
          all(full_l2[r["tag"]] == r["slot"] for r in o if r["layer"] == 2)
          and sorted(full_l2[t] for t in full_l2
                     if (t[1], t[2]) in gone) == [1, 2, 3, 4, 5],
          str([(r["label"], full_l2[r["tag"]]) for r in o if r["layer"] == 2]))
    o2 = order(l2, layer_mm=25.0)
    check("升格: 上层清空后下层变 L1,袋↔位号对应不变",
          all(r["layer"] == 1 for r in o2)
          and {r["tag"]: r["slot"] for r in o2} == full_l2)
    # 抽查顺序: 先把顶层吸完才轮到下层
    check("顺序: 露出的下层袋排在顶层剩余袋之后",
          [r["layer"] for r in o] == [1] * 7 + [2] * 5)


def t_layers():
    """同层高差 < 阈值不拆层;层距 > 阈值拆层;阈值可配;右臂符号;超量。"""
    same = [row(0.1, -0.200, 0.50), row(0.1, -0.207, 0.57),
            row(0.0, -0.212, 0.64), row(0.1, -0.215, 0.71)]
    check("分层: 同层高差 15mm(阈值 25)不拆层",
          {r["layer"] for r in order(same, layer_mm=25.0)} == {1})
    out = order(same + [row(0.1, -0.260, 0.50)], layer_mm=25.0)
    check("分层: 低 45mm 的袋进第 2 层",
          [r["layer"] for r in out].count(2) == 1, str(labels(out)))
    check("分层: 阈值调小到 4mm 则拆层",
          len({r["layer"] for r in order(same, layer_mm=4.0)}) >= 2)
    # 右臂(URDF): +y 向下 → 高度取 -y;+z 朝机器人右 → 右→左是 z 降序。
    # 顶层 2 袋按"空位在右"占 11,12(先吸 z 大的 = 位号 11);下层露出 1 袋占 1
    r_rows = [row(0.1, 0.200, 0.50), row(0.1, 0.247, 0.50), row(0.1, 0.200, 0.80)]
    out = order(r_rows, layer_mm=25.0, arm="armright")
    lab = {(round(r["p_base"][1], 3), round(r["p_base"][2], 3)): r["label"]
           for r in out}
    check("右臂: 高的(y 小)在 L1;层内 z 降序(它的右→左)",
          lab == {(0.2, 0.8): "L1-11", (0.2, 0.5): "L1-12", (0.247, 0.5): "L2-1"}
          and out[0]["p_base"][2] == 0.80, str(lab))
    out = order([row(0.1, -0.2, 0.5 + 0.07 * i) for i in range(13)],
                layer_mm=25.0, bags_per_layer=12)
    check("超量: 一层 13 袋 > 每层 12 → 位号仍是 1..13(无 0/负)",
          sorted(r["slot"] for r in out) == list(range(1, 14)))
    out = order([row(0.1, -0.2, 0.5), row(0.1, -0.2, 0.6)], bags_per_layer=6)
    check("每层袋数可配: N=6 时剩 2 袋 → 5,6",
          labels(out) == ["L1-5", "L1-6"], str(labels(out)))
    check("空输入 → []", pf.order_bags([]) == [])
    box_rows = full_box(n_layers=1)
    a = order(box_rows, layer_mm=25.0)
    b = order(full_box(n_layers=1), layer_mm=25.0)
    check("确定性: 同一箱两次排序逐一相同",
          [(r["tag"], r["label"], r["order"]) for r in a]
          == [(r["tag"], r["label"], r["order"]) for r in b])
    check("旧调用形式兼容: 位置参数 flange_xy 被忽略",
          labels(pf.order_bags([copy.deepcopy(r) for r in box_rows[:3]],
                               [0.1, 0.2], 25.0))
          == labels(order(box_rows[:3], layer_mm=25.0)))


# ---------------------------------------------------------------- 虚拟臂
SCAN_Q = [-110.5, -67.6, -6.0, 41.7, 26.3, 115.3, 106.4]
SCAN_POS = [0.1296, 0.2845, 0.6362]
SCAN_RPY = [90.63, -11.28, -1.32]
ROWS = [dict(row(-0.07, -0.200, 0.805), index=1, order=1, layer=1, slot=11,
             label="L1-11"),
        dict(row(0.09, -0.245, 0.50), index=2, order=2, layer=2, slot=2,
             label="L2-2")]
TOP = ROWS[0]["label"]


def mk_cfg(**over):
    cfg = {"arm": "armleft", "hover_mm": 6.0, "cruise_clearance_mm": 40.0,
           "residual_mm": [1.64, 89.62, 0.0], "per_bag_residual_mm": {},
           "press_mm": 0.0, "max_press_mm": 10.0, "hold_s": 0.0,
           "settle_s": 0.0, "align": None, "max_horiz_m": 0.8,
           "max_dz_m": 0.35, "xy_res_tol_mm": 8.0, "z_res_tol_mm": 5.0,
           "move_timeout_s": 60.0, "motion_mode": "direct",
           "return_mode": "safe", "vacuum": {"mode": "valve"},
           "scan_pose": {"joints_deg": list(SCAN_Q), "created": "t",
                         "end_pose": {"position": list(SCAN_POS),
                                      "orientation": pf.rpy_to_quat(SCAN_RPY)}},
           "hover_pose": None, "conf": 0.5, "layer_mm": 25.0,
           "bags_per_layer": 12}
    cfg.update(over)
    return cfg


class FakeArm:
    def __init__(self):
        self.pos, self.rpy = list(SCAN_POS), list(SCAN_RPY)
        self.moves, self.plans = [], []
        self.plan_log = []              # (相位名, 目标位置) —— 需要看"走到哪"的用例用
        self.fail = None                # fn(name) -> True 表示逆解失败

    def plan(self, job, pos, rpy):
        name = job.phase
        bad = bool(self.fail and self.fail(name))
        self.plans.append(name)                      # 相位名(既有用例按集合用)
        self.plan_log.append((name, [round(float(v), 4) for v in pos]))
        if bad:
            raise pf.RobotError("逆解规划失败: stub")
        self._next = list(pos), list(rpy)
        return [[0.0] * 7] * 6

    def move_robotarm_traj(self, arm, traj, block, timeout, speed, **kw):
        # **kw: 笛卡尔 IK 段会带 waypoint_dwell_s/plan_speed_cap(2026-12-09),替身忽略
        if hasattr(self, "_next"):
            self.pos, self.rpy = self._next
            del self._next
        self.moves.append([round(v, 4) for v in self.pos])

    def get_end_poses(self):
        return {"armleft": {"position": list(self.pos),
                            "orientation": pf.rpy_to_quat(self.rpy)}}

    def get_joint_angles(self):
        return {"armleft": list(SCAN_Q)}


def mk_job(cfg, arm, **kw):
    j = object.__new__(pf.PickJob)
    j.robot, j.provider, j.cfg, j.arm = arm, None, cfg, "armleft"
    j.bag_index, j.press_mm, j.hold_s = kw.get("bag_index"), None, None
    j.dry_run = bool(kw.get("dry_run", False))
    j.use_last_scan, j.return_only = True, False
    j.on_intervention = kw.get("on_intervention")
    j.abort_event = threading.Event()
    j.phase, j.pct, j.error, j.result = "init", 0, None, None
    j.intervention = None
    j.started_at, j._done, j._path = 0.0, False, []
    j.log = deque(maxlen=300)
    j._plan_seg = lambda pos, rpy: arm.plan(j, pos, rpy)
    return j


def with_scan(fn):
    orig_l, orig_h = pick_store.load_last_scan, pick_store.load_handeye_T
    pick_store.load_last_scan = lambda: {"rows": [dict(r) for r in ROWS],
                                         "saved_at": "t"}
    pick_store.load_handeye_T = lambda: np.eye(4)
    try:
        return fn()
    finally:
        pick_store.load_last_scan, pick_store.load_handeye_T = orig_l, orig_h


def t_pickjob_no_fallback():
    hub = intervention.InterventionHub(config_path=Path("/nonexistent/iv.json"))
    seen = []

    def cb(**kw):
        seen.append(kw)
        return hub.emit(**kw)

    def run(dry, **cfg_over):
        arm = FakeArm()
        arm.fail = lambda name: name == "direct"
        j = mk_job(mk_cfg(**cfg_over), arm, bag_index=1, dry_run=dry,
                   on_intervention=cb)
        j.run()
        return arm, j

    def real():
        arm, j = run(False)
        check("PickJob 不可达: 任务判失败", j.phase == "failed", f"{j.phase} {j.error}")
        check("PickJob 不可达: 不退回分段走廊(没有 lift/rotate/horizontal/descend 规划)",
              not ({"lift", "rotate", "horizontal", "descend"} & set(arm.plans)),
              str(arm.plans))
        check("PickJob 不可达: 臂零运动", not arm.moves, str(arm.moves))
        check("PickJob 不可达: 报错点名 L1-11(第1层第11位)",
              f"{TOP}" in (j.error or "") and "第1层第11位" in (j.error or ""), j.error)
        check("PickJob 不可达: 发 1 条信号(code/臂/袋标号)",
              len(seen) == 1 and seen[0]["code"] == "bag_unreachable"
              and seen[0]["arm"] == "armleft"
              and hub.active_signal()["bag"]["label"] == TOP, str(seen))
        aim = hub.active_signal()["aim_mm"]
        check("PickJob 不可达: aim 随信号透出(袋心+残差+hover)",
              abs(aim[1] - (-0.200 + 0.08962) * 1000) < 0.1
              and abs(aim[2] - (0.805 + 0.006) * 1000) < 0.1, str(aim))
        check("PickJob 不可达: status 带 intervention",
              j.status()["intervention"]["bag"]["label"] == TOP)
        check("PickJob 不可达: 失败不是泛泛的 RobotError 文案",
              isinstance(j.error, str) and "不" in j.error and "走廊" in j.error)
    with_scan(real)

    def dry():
        seen.clear()
        arm, j = run(True)
        check("PickJob 干跑不可达: 不发信号(只预览),仍判失败并点名,臂零运动",
              not seen and j.phase == "failed" and TOP in (j.error or "")
              and not arm.moves, f"sigs={len(seen)} {j.phase} {j.error}")
    with_scan(dry)

    def guard():
        seen.clear()
        arm, j = run(False, max_horiz_m=0.3)       # 袋在 ~0.5m 外 → 行程护栏拦下
        sig = hub.active_signal()
        check("PickJob 护栏: 水平行程超上限 → 发信号并点名,臂零运动",
              j.phase == "failed" and TOP in (j.error or "") and sig is not None
              and "水平行程" in sig["reason"] and not arm.moves,
              f"{j.error} sig={sig}")
    with_scan(guard)

    def ok():
        seen.clear()
        arm = FakeArm()
        j = mk_job(mk_cfg(return_mode="none"), arm, bag_index=1, on_intervention=cb)
        j.run()
        check("PickJob 可达: 照常直线到位,不发信号",
              j.phase == "done" and len(arm.moves) == 1 and not seen,
              f"{j.phase} {j.error} moves={arm.moves}")
    with_scan(ok)


class _RL:
    def __init__(self):
        self.events = []

    def event(self, kind, arm=None, **kw):
        self.events.append((kind, arm, kw))

    def line(self, s):
        pass


def _mk_loop(rows, cfg, *, plan_fail=None, move_fail=None, hub=None):
    """真实 ArmLoop.scan_and_pick + 真实 FlowRunner.raise_intervention;
    只换 硬件原语/扫描/配置。返回 (runner, loop, calls, 恢复函数)。"""
    rn = flow.FlowRunner()
    rn._on_intervention = hub or (lambda **kw: intervention.HUB.emit(**kw))
    rn.robot = object()
    rn.runlog = _RL()
    lo = flow.ArmLoop(rn, "armleft")
    lo.end_pose = lambda: {"position": list(SCAN_POS),
                           "orientation": pf.rpy_to_quat(SCAN_RPY)}
    calls = []

    def move_target(pos_m, rpy_deg, name="move", **kw):
        calls.append((name, [round(float(v), 4) for v in pos_m]))
        if plan_fail and plan_fail(name):
            e = flow.RobotError(f"{name}: 逆解规划失败: IK failed at waypoint 3")
            e.plan_failed = True
            raise e
        if move_fail and move_fail(name):
            raise flow.RobotError(f"{name}: 到位验证失败(重试后仍不收敛)")
    lo.move_target = move_target
    rn.vacuum = lambda a, ev, vac=None, hold_s=None: calls.append(("vac", ev))
    orig = (flow.scan_once, pick_store.load_config)
    flow.scan_once = lambda robot, provider, pcfg, *, replay, say=None: {
        "rows": [copy.deepcopy(r) for r in rows], "rejected": [],
        "image_b64": None, "synced": True, "end_pose": lo.end_pose()}
    pick_store.load_config = lambda: cfg
    return rn, lo, calls, (lambda: (setattr(flow, "scan_once", orig[0]),
                                    setattr(pick_store, "load_config", orig[1])))


def t_flow_pick():
    hub = intervention.InterventionHub(config_path=Path("/nonexistent/iv.json"))
    seen = []

    def emit(**kw):
        seen.append(kw)
        return hub.emit(**kw)

    cfg = mk_cfg(press_mm=0.0)
    rn, lo, calls, undo = _mk_loop(ROWS, cfg, hub=emit)
    try:
        lo.scan_and_pick(from_current=True)
    finally:
        undo()
    direct = [c for c in calls if c[0] == "direct"]
    check("流水线: 队首 = 最高层最右袋 L1-11(顺位 1),日志写标号",
          any(f"吸取目标 {TOP}(顺位#1)" in m for m in lo.log), str(list(lo.log)[-6:]))
    check("流水线: 一段直线到位后吸取,不发信号",
          [c[0] for c in calls] == ["direct", "vac"] and not seen, str(calls))
    check("流水线: aim = 袋心 + 全局残差(hover 仍加在 z)",
          direct and direct[0][1] == [round(-0.07 + 0.00164, 4),
                                      round(-0.200 + 0.08962, 4),
                                      round(0.805 + 0.006, 4)], str(direct))
    sc = [kw for k, a, kw in rn.runlog.events if k == "scan"]
    check("流水线: scan 事件带 slot/label",
          sc and sc[0].get("label") == TOP and sc[0].get("slot") == 11, str(sc))

    # ---- 规划不出: 不停线 —— 挂起等人工,确认后跳过这袋吸下一袋(见 t_flow_hold)
    seen.clear()
    rn, lo, calls, undo = _mk_loop(ROWS, cfg, move_fail=lambda n: n == "direct",
                                   hub=emit)
    err = None
    try:
        lo.scan_and_pick(from_current=True)
    except Exception as e:                                  # noqa: BLE001
        err = e
    finally:
        undo()
    check("流水线 运动后失败: 原样上抛 RobotError,不转成袋不可达、不发信号",
          isinstance(err, flow.RobotError)
          and not isinstance(err, pf.PickUnreachableError) and not seen,
          f"{repr(err)} signals={len(seen)}")

    rn, lo, calls, undo = _mk_loop(ROWS, mk_cfg(motion_mode="corridor"),
                                   hub=emit)
    try:
        lo.scan_and_pick(from_current=True)
    finally:
        undo()
    # 吸完按 return_mode=safe 原路退回(2026-12-04): descend 档=当前位不重走,
    # 逆序退 horizontal → lift;下探前位姿在这里的桩里就是 end_pose 的定值,跳过
    check("流水线 显式 corridor 模式仍按页面设置走(不是兜底),吸完逆序原路退回",
          [c[0] for c in calls] == ["lift", "horizontal", "descend", "vac",
                                   "pick_retreat1", "pick_retreat2"],
          str([c[0] for c in calls]))


def _run_flow(scans, cfg, emit, *, plan_fail=None, move_fail=None,
              on_hold=None, wait_s=5.0):
    """线程里跑真实 ArmLoop.scan_and_pick(真实 FlowRunner 挂起/放行)。
    scans=每次扫描返回的 rows(用完重复最后一份;模拟人工动过现场后的重扫);
    plan_fail(第几次 direct)→True = 这一次逆解规划失败;出现挂起时在测试
    线程调 on_hold(runner, loop, calls)(放行/软停/不动)。
    返回 {rn, lo, calls, err, held, n_scans, alive}。"""
    rn = flow.FlowRunner()
    rn._on_intervention = emit
    rn._running = True                      # 挂起循环要求"流水线在运行"
    rn.robot = object()
    rn.runlog = _RL()
    lo = flow.ArmLoop(rn, "armleft")
    rn.arms = {"armleft": lo}                # 让 runner.status() 能出全量字段
    lo.end_pose = lambda: {"position": list(SCAN_POS),
                           "orientation": pf.rpy_to_quat(SCAN_RPY)}
    calls, n_direct, st = [], [0], {"scans": 0}

    def move_target(pos_m, rpy_deg, name="move", **kw):
        calls.append((name, [round(float(v), 4) for v in pos_m]))
        if name == "direct":
            n_direct[0] += 1
            if plan_fail and plan_fail(n_direct[0]):
                e = flow.RobotError(f"{name}: 逆解规划失败: IK failed at waypoint 3")
                e.plan_failed = True
                raise e
        if move_fail and move_fail(name):
            raise flow.RobotError(f"{name}: 到位验证失败(重试后仍不收敛)")
    lo.move_target = move_target
    rn.vacuum = lambda a, ev, vac=None, hold_s=None: calls.append(("vac", ev))
    orig = (flow.scan_once, pick_store.load_config)

    def fake_scan(robot, provider, pcfg, *, replay, say=None):
        i = st["scans"]
        st["scans"] = i + 1
        return {"rows": copy.deepcopy(scans[min(i, len(scans) - 1)]),
                "rejected": [], "image_b64": None, "synced": True,
                "end_pose": lo.end_pose()}
    flow.scan_once = fake_scan
    pick_store.load_config = lambda: cfg
    box = {}

    def target():
        try:
            lo.scan_and_pick(from_current=True)
        except BaseException as e:                       # noqa: BLE001
            box["err"] = e
    th = threading.Thread(target=target, daemon=True)
    th.start()
    held, holds = None, set()
    try:
        t0 = time.time()
        while th.is_alive() and time.time() - t0 < wait_s:
            h = rn.manual_check_hold()
            if h is not None and h["signal_id"] not in holds:
                holds.add(h["signal_id"])          # 每一次新的挂起只回调一次
                held = held or dict(h)
                if on_hold is not None:
                    on_hold(rn, lo, calls)
            time.sleep(0.01)
        if th.is_alive():                # 用例自己没放行: 收尾别把线程留在这里
            rn.abort_event.set()
            th.join(5)
        return {"rn": rn, "lo": lo, "calls": calls, "err": box.get("err"),
                "held": held, "n_holds": len(holds), "n_scans": st["scans"],
                "alive": th.is_alive()}
    finally:
        flow.scan_once, pick_store.load_config = orig


def t_flow_hold():
    """流水线里队首规划不出: 臂不动 → 发信号 → 挂起(轮次不丢)→ 人工确认
    → 跳过这袋、重扫、吸下一袋;软停可打断;能吸的都跳过 / 重扫没目标 → 同样
    挂起等人工(2026-12-09)。"""
    hub = intervention.InterventionHub(config_path=Path("/nonexistent/iv.json"))
    seen = []

    def emit(**kw):
        seen.append(kw)
        return hub.emit(**kw)

    cfg = mk_cfg(press_mm=0.0)
    OTHER = ROWS[1]["label"]
    aim_of = lambda r: [round(r["p_base"][0] + 0.00164, 4),          # noqa: E731
                        round(r["p_base"][1] + 0.08962, 4),
                        round(r["p_base"][2] + 0.006, 4)]

    # ---- A. 队首规划不出 → 挂起;确认 → 跳过它吸下一袋 ----
    seen.clear()
    snap = {}

    def look_then_resume(rn, lo, calls):
        snap["hold"] = rn.manual_check_hold()
        snap["phase"] = lo.phase
        snap["calls"] = list(calls)
        snap["status"] = rn.status()
        snap["resume"] = rn.resume_manual_check(signal_id=snap["hold"]["signal_id"],
                                                note="已拿走")
    r = _run_flow([ROWS], cfg, emit, plan_fail=lambda n: n == 1,
                  on_hold=look_then_resume)
    rn, lo, calls = r["rn"], r["lo"], r["calls"]
    check("挂起: 线程在挂起里等到放行(没抛错、没卡死)",
          r["err"] is None and not r["alive"], repr(r["err"]))
    h = snap.get("hold") or {}
    check("挂起: manual_check_hold 点名 L1-11 / 臂 / 已等秒数",
          h.get("label") == TOP and h.get("arm") == "armleft"
          and "waited_s" in h and "since" not in h, str(h))
    check("挂起: 相位 = wait_manual_check(计入循环等待时长)",
          snap.get("phase") == "wait_manual_check" and snap.get("phase")
          in flow_runlog._ARM_STEPS["armleft"][1][1], str(snap.get("phase")))
    check("挂起: 到此刻只试过 1 次 direct(失败那次),臂零运动、无走廊段",
          snap.get("calls") == [("direct", aim_of(ROWS[0]))], str(snap.get("calls")))
    check("挂起: runner.status 透出 manual_check(前端/外部系统据此给「继续」)",
          (snap.get("status") or {}).get("manual_check", {}).get("label") == TOP,
          str((snap.get("status") or {}).get("manual_check")))
    alarms = [kw for kw in seen if kw.get("level", "alarm") == "alarm"]
    warns = [kw for kw in seen if kw.get("level") == "warn"]
    check("挂起: 发 1 条警报 —— 来源 flow、带 hold/继续接口/action=skip、文案说明已暂停",
          len(alarms) == 1 and "key" not in alarms[0]      # 挂起警报不带 key: 每次都是新信号
          and alarms[0]["source"] == "flow"
          and alarms[0]["bag"]["label"] == TOP
          and alarms[0]["extra"] == {"hold": True,
                                     "resume_api": "/api/alerts/resume",
                                     "action": "skip"}
          and "流水线已暂停" in alarms[0]["message"]
          and TOP in alarms[0]["message"] and "IK failed" in alarms[0]["reason"],
          str(alarms))
    check("确认后: 箱里只剩 1 袋、连续模式本轮剩余+下一轮要 2 袋 → 1 条料量预警(不停机)",
          len(warns) == 1 and warns[0]["key"] == "pick_low_material"
          and warns[0]["code"] == "pick_low_material"
          and "料量预警" in warns[0]["message"]
          and "可吸 1 袋" in warns[0]["message"], str(warns))
    check("挂起: 放行回执 resumed + 标号", (snap.get("resume") or {}).get("resumed") is True
          and (snap.get("resume") or {}).get("label") == TOP, str(snap.get("resume")))
    check("确认后: 重扫 1 次(共 2 次扫描),吸的是下一袋 L2-2,真空 1 次",
          r["n_scans"] == 2
          and [c[0] for c in calls] == ["direct", "direct", "vac"]
          and calls[1] == ("direct", aim_of(ROWS[1])), str(calls))
    check("确认后: 跳过的袋按位置记住(L1-11),挂起已结束",
          [d["label"] for d in rn.pick_deferred] == [TOP]
          and rn.manual_check_hold() is None
          and rn.status()["manual_check"] is None
          and rn.status()["pick_deferred"][0]["label"] == TOP)
    check("确认后: 位置匹配容差 30mm —— 挪 10mm 仍算同一袋,挪 60mm 算新位置",
          rn.is_pick_deferred({"p_base": [ROWS[0]["p_base"][0] + 0.01,
                                          ROWS[0]["p_base"][1],
                                          ROWS[0]["p_base"][2]]})
          and not rn.is_pick_deferred({"p_base": [ROWS[0]["p_base"][0],
                                                  ROWS[0]["p_base"][1],
                                                  ROWS[0]["p_base"][2] + 0.06]})
          and not rn.is_pick_deferred(ROWS[1])
          and not rn.is_pick_deferred({"order": 1}))
    kinds = [k for k, a, kw in rn.runlog.events]
    check("确认后: 运行日志落 manual_wait / manual_resume,全程日志有 ⏸ 与 ▶",
          kinds.count("manual_wait") == 1 and kinds.count("manual_resume") == 1
          and any("⏸" in m and TOP in m for m in lo.log)
          and any("▶ 人工确认继续" in m and TOP in m for m in lo.log),
          f"{kinds} {list(lo.log)[-4:]}")
    check("确认后: 最终相位 pick_retreat(吸取+原路退回照常走完,轮次不丢)",
          lo.phase == "pick_retreat", lo.phase)

    # ---- B. 信号 id 不符不放行;不给 id 放行 ----
    seen.clear()
    snap = {}

    def wrong_then_right(rn, lo, calls):
        hid = rn.manual_check_hold()["signal_id"]
        snap["r1"] = rn.resume_manual_check(signal_id=hid + 100)
        snap["still"] = rn.manual_check_hold() is not None and len(calls) == 1
        time.sleep(0.6)
        snap["still2"] = rn.manual_check_hold() is not None and len(calls) == 1
        snap["r2"] = rn.resume_manual_check()
    r = _run_flow([ROWS], cfg, emit, plan_fail=lambda n: n == 1,
                  on_hold=wrong_then_right)
    check("放行: 信号 id 不符 → 不放行,仍挂着、臂仍不动(等了 0.6s 也一样)",
          (snap.get("r1") or {}).get("resumed") is False
          and snap.get("still") and snap.get("still2"), str(snap))
    check("放行: 不给 id(或给对)→ 放行,照常吸下一袋",
          (snap.get("r2") or {}).get("resumed") is True
          and [c[0] for c in r["calls"]] == ["direct", "direct", "vac"]
          and r["err"] is None, str(r["calls"]))

    # ---- C. 挂起中软停: 与段边界软停同款(_Abort),这袋不算跳过 ----
    seen.clear()
    r = _run_flow([ROWS], cfg, emit, plan_fail=lambda n: n == 1,
                  on_hold=lambda rn, lo, calls: rn.abort_event.set())
    check("软停: 挂起里收到软停 → _Abort,臂零运动,不记跳过、不发『已确认』事件",
          isinstance(r["err"], flow._Abort)
          and [c[0] for c in r["calls"]] == ["direct"]
          and r["rn"].pick_deferred == []
          and r["rn"].manual_check_hold() is None
          and not [1 for k, a, kw in r["rn"].runlog.events if k == "manual_resume"],
          f"{repr(r['err'])} {r['calls']}")

    # ---- D. 能吸的都跳过了 → 挂起等人工(2026-12-09 起不再是停线) ----
    #        这里模拟人工不处理、直接软停: _Abort,跳过表保留、没有真空
    seen.clear()
    snap = {}

    def stop_at_all_skipped(rn, lo, calls):
        h = rn.manual_check_hold()
        if h["key"] != "pick_no_target":
            rn.resume_manual_check()             # 袋不可达的两次: 确认跳过
            return
        time.sleep(0.05)
        snap.update(hold=dict(rn.manual_check_hold()), phase=lo.phase,
                    sig=seen[-1], calls=list(calls), deferred=[
                        d["label"] for d in rn.pick_deferred])
        rn.abort_event.set()                     # 第三次: 人工不处理,软停
    r = _run_flow([ROWS], cfg, emit, plan_fail=lambda k: True,
                  on_hold=stop_at_all_skipped)
    h, sig = snap.get("hold") or {}, snap.get("sig") or {}
    check("全跳过: 两袋各挂起确认后 → 第 3 次挂起是『无可吸目标』(不再 ValueError 停线)",
          isinstance(r["err"], flow._Abort) and not r["alive"]
          and h.get("key") == "pick_no_target"
          and h.get("code") == "pick_no_target"
          and h.get("title") == "无可吸目标"
          and h.get("resume_label") == "▶ 继续(重新扫描)",
          f"{repr(r['err'])} h={h}")
    check("全跳过: 警报点名已跳过的两袋,相位 wait_no_target",
          sig.get("code") == "pick_no_target" and TOP in sig.get("message", "")
          and OTHER in sig.get("message", "") and "已跳过" in sig.get("message", "")
          and snap.get("phase") == "wait_no_target"
          and (sig.get("extra") or {}).get("action") == "rescan", str(sig))
    check("全跳过: 没有真空,软停后跳过表仍是 [L1-11, L2-2]",
          "vac" not in [c[0] for c in r["calls"]]
          and snap.get("deferred") == [TOP, OTHER]
          and [d["label"] for d in r["rn"].pick_deferred] == [TOP, OTHER],
          f"{r['calls']} {snap.get('deferred')}")

    # ---- E. 人工把袋拿光了: 重扫无目标 → 挂起等补料(不空放);软停可打断 ----
    seen.clear()
    snap = {}

    def stop_at_no_target(rn, lo, calls):
        h = rn.manual_check_hold()
        if h["key"] != "pick_no_target":
            rn.resume_manual_check()             # 袋不可达那次: 确认 → 重扫
            return
        snap.update(hold=dict(h), sig=seen[-1], calls=list(calls))
        rn.abort_event.set()                     # 箱空了人工不补料,软停
    r = _run_flow([ROWS, []], cfg, emit, plan_fail=lambda k: True,
                  on_hold=stop_at_no_target)
    sig = snap.get("sig") or {}
    check("重扫为空: 人工确认后箱里没袋了 → 第 2 次挂起是『无可吸目标』(不再是 ValueError 停线)",
          isinstance(r["err"], flow._Abort) and not r["alive"]
          and r["n_scans"] == 2 and (snap.get("hold") or {}).get("key") == "pick_no_target",
          f"{repr(r['err'])} scans={r['n_scans']} {snap.get('hold')}")
    check("重扫为空: 警报说『请补料』、没有真空(不让本轮空放)",
          sig.get("code") == "pick_no_target"
          and "请补料" in sig.get("message", "")
          and "vac" not in [c[0] for c in r["calls"]], str(sig))

    # ---- F. 重扫反映现场变化(确认后不沿用挂起前那份扫描) ----
    seen.clear()
    moved = [dict(ROWS[0], p_base=[-0.07, -0.200, 0.70]), ROWS[1]]
    r = _run_flow([ROWS, moved], cfg, emit, plan_fail=lambda k: k == 1,
                  on_hold=lambda rn, lo, calls: rn.resume_manual_check())
    check("重扫: 人工把那袋挪了位(>30mm)→ 不算已跳过,按顺序吸它的新位置",
          r["err"] is None
          and [c[0] for c in r["calls"]] == ["direct", "direct", "vac"]
          and r["calls"][1] == ("direct", [-0.0684, -0.1104, 0.706])
          and r["n_scans"] == 2, str(r["calls"]))
    seen.clear()
    r = _run_flow([ROWS, [ROWS[1]]], cfg, emit, plan_fail=lambda k: k == 1,
                  on_hold=lambda rn, lo, calls: rn.resume_manual_check())
    check("重扫: 人工把那袋拿走 → 重扫只剩下一袋,吸下一袋",
          r["err"] is None
          and [c[0] for c in r["calls"]] == ["direct", "direct", "vac"]
          and r["calls"][1] == ("direct", aim_of(ROWS[1])), str(r["calls"]))

    # ---- G. 超水平行程护栏: 同"不可达"(挂起→确认→跳过),不试规划 ----
    #        两袋都超并确认后 → 第 3 次挂起 = 无可吸目标(不再是停线)
    seen.clear()
    n = [0]
    keys = []

    def resume_until_no_target(rn, lo, calls):
        n[0] += 1
        keys.append(rn.manual_check_hold()["key"])
        if keys[-1] != "pick_no_target":
            rn.resume_manual_check()
        else:
            rn.abort_event.set()
    r = _run_flow([ROWS], dict(cfg, max_horiz_m=0.05), emit,
                  on_hold=resume_until_no_target)
    check("行程护栏: 超上限不试规划、挂起;两袋都超 → 各确认一次后挂起『无可吸目标』",
          r["calls"] == [] and n[0] == 3 and isinstance(r["err"], flow._Abort)
          and keys == ["bag_unreachable", "bag_unreachable", "pick_no_target"]
          and any("水平行程" in kw.get("reason", "") for kw in seen),
          f"calls={r['calls']} n={n[0]} {repr(r['err'])}")

    # ---- H. 深度基准护栏(标定/台面整体不对): 不是某一袋的事 → 立即停线 ----
    seen.clear()
    r = _run_flow([ROWS], dict(cfg, align={"rpy_deg": list(SCAN_RPY),
                                            "z_ref_m": 5.0}), emit)
    check("深度基准: 超上限立即 PickUnreachableError 停线,不挂起、信号不带 hold",
          isinstance(r["err"], pf.PickUnreachableError)
          and r["held"] is None and len(seen) == 1
          and "extra" not in seen[0], f"{repr(r['err'])} {seen}")

    # ---- I. 没在挂起时调放行 = 空操作 ----
    rr = flow.FlowRunner().resume_manual_check()
    check("放行: 没在挂起时是空操作(resumed=False)", rr["resumed"] is False, str(rr))
    check("新建运行: 没有挂起、跳过表为空",
          flow.FlowRunner().manual_check_hold() is None
          and flow.FlowRunner().pick_deferred == [])


def t_intervention():
    hub = intervention.InterventionHub(config_path=Path("/nonexistent/iv.json"))
    got = []
    hub.add_listener(got.append)
    sig = hub.emit(code="bag_unreachable", source="flow", arm="armleft",
                   bag=ROWS[0], aim_m=[-0.0684, -0.1104, 0.811],
                   reason="逆解规划失败: IK failed at waypoint 3")
    check("HUB: emit → active", hub.active_signal() is not None
          and hub.status()["active"] and sig["id"] == 1)
    check("HUB: 监听器收到同一条信号(深拷贝,改不动原件)",
          len(got) == 1 and got[0]["id"] == 1)
    got[0]["id"] = 999
    check("HUB: 监听器拿到的副本被改不影响内部状态",
          hub.active_signal()["id"] == 1)
    check("HUB: 文案 = 袋标号(第几层第几位, 顺位) + 原因 + 需要人工干预",
          "L1-11" in sig["message"] and "第1层第11位" in sig["message"]
          and "顺位#1" in sig["message"] and "IK failed" in sig["message"]
          and "需要人工干预" in sig["message"], sig["message"])
    check("HUB: bag 字段是整理过的(标号/层/位/基座 mm)",
          sig["bag"]["label"] == TOP and sig["bag"]["layer"] == 1
          and sig["bag"]["slot"] == 11
          and sig["bag"]["p_base_mm"][2] == 805.0, str(sig["bag"]))
    r = hub.ack(signal_id=99, note="误点")
    check("HUB: ack 带错 id 不清除", r["cleared"] is False
          and hub.active_signal() is not None)
    r = hub.ack(signal_id=1, acked_by="operator", note="已拿走")
    hist = hub.status()["history"]
    check("HUB: ack 带对 id → 清除并留痕(谁/何时/备注)",
          r["cleared"] is True and hub.active_signal() is None
          and hist[0]["acked"] is True and hist[0]["acked_by"] == "operator"
          and hist[0]["note"] == "已拿走", str(hist[0]))
    check("HUB: 无活跃信号时 ack 是空操作",
          hub.ack()["cleared"] is False)
    sig2 = hub.emit(code="bag_unreachable", source="flow", arm="armleft",
                    bag=None, reason="目标未知")
    check("HUB: 没有袋信息也能发(文案退化为『目标物料』)",
          "目标物料" in sig2["message"] and sig2["bag"] is None, sig2["message"])
    sig3 = hub.emit(code="test", source="manual", message="【测试】通道验证")
    check("HUB: 自定义文案/代码原样透出",
          sig3["code"] == "test" and sig3["message"] == "【测试】通道验证")
    n_before = len(got)
    hub.remove_listener(got.append)
    hub.emit(code="x")
    check("HUB: 移除监听器后不再回调", len(got) == n_before, f"{len(got)} vs {n_before}")
    st = hub.status(include_history=False)
    check("HUB: webhook 默认关闭;include_history=False 不带历史",
          st["webhook_url"] == "" and "history" not in st)
    bad = None
    try:
        hub.set_webhook("ftp://x")
    except ValueError as e:
        bad = str(e)
    check("HUB: 非法 webhook 地址被拒", bad is not None and "http" in bad, str(bad))


def t_http():
    try:
        import app as webapp
    except Exception as e:                                   # noqa: BLE001
        print(f"SKIP http(导入 app 失败: {e})")
        return
    real_path = intervention.HUB._config_path
    tmp = Path(tempfile.mkdtemp(prefix="iv_")) / "iv.json"
    intervention.HUB._config_path = tmp
    intervention.HUB.reset()
    try:
        st = webapp.health()
        check("HTTP: /api/health 带 intervention(无信号时为 null)",
              "intervention" in st and st["intervention"] is None)
        webapp.intervention_test()
        st = webapp.health()
        check("HTTP: 信号透出到 /api/health", (st["intervention"] or {}).get("code") == "test")
        r = webapp.intervention_get()
        check("HTTP: GET /api/intervention → active + signal + history",
              r["active"] and r["signal"]["code"] == "test" and len(r["history"]) == 1)
        r = webapp.intervention_ack(webapp.InterventionAckBody())
        check("HTTP: POST /ack 清除", r["cleared"] is True
              and not webapp.intervention_get()["active"])

        class _FakeFlow:
            def __init__(self):
                self.calls = []

            def manual_check_hold(self):
                return {"arm": "armleft", "signal_id": 3, "label": "L1-9",
                        "waited_s": 1.5}

            def resume_manual_check(self, signal_id=None, note=""):
                self.calls.append((signal_id, note))
                return {"ok": True, "resumed": True}

        real_flow, webapp._FLOW = webapp._FLOW, _FakeFlow()
        try:
            st = webapp.health()
            check("HTTP: /api/health 带 flow_hold(挂起中)",
                  (st.get("flow_hold") or {}).get("label") == "L1-9", str(st.get("flow_hold")))
            check("HTTP: GET /api/intervention 带 flow_hold(横幅据此显示「继续」)",
                  webapp.intervention_get().get("flow_hold", {}).get("signal_id") == 3)
            r = webapp.flow_manual_check_resume(
                webapp.FlowManualResumeBody(signal_id=3, note="ok"))
            r0 = webapp.flow_manual_check_resume(None)
            check("HTTP: POST /api/flow/manual_check/resume 透传 signal_id/note,body 可省略",
                  r["resumed"] and r0["resumed"]
                  and webapp._FLOW.calls == [(3, "ok"), (None, "")],
                  str(webapp._FLOW.calls))
        finally:
            webapp._FLOW = real_flow
        check("HTTP: 真实 _FLOW 没在挂起时 flow_hold 为 null",
              webapp.intervention_get().get("flow_hold") is None)

        got = []

        class H(BaseHTTPRequestHandler):
            def do_POST(self):
                n = int(self.headers.get("Content-Length") or 0)
                got.append(json.loads(self.rfile.read(n) or b"{}"))
                self.send_response(200)
                self.end_headers()

            def log_message(self, *a):
                pass
        srv = HTTPServer(("127.0.0.1", 0), H)
        threading.Thread(target=srv.serve_forever, daemon=True).start()
        try:
            r = webapp.intervention_webhook(webapp.InterventionHookBody(
                webhook_url=f"http://127.0.0.1:{srv.server_port}/hook"))
            check("HTTP: webhook 地址可保存并回读",
                  r["ok"] and "127.0.0.1" in r["webhook_url"]
                  and webapp.intervention_get()["webhook_url"] == r["webhook_url"])
            webapp.intervention_ack(webapp.InterventionAckBody())
            webapp.intervention_test()
            for _ in range(100):
                if got:
                    break
                time.sleep(0.05)
            check("HTTP: 触发信号 → webhook 收到 JSON(code=test)",
                  bool(got) and got[0]["code"] == "test", str(got[:1]))
            webapp.intervention_ack(webapp.InterventionAckBody())
            r = webapp.intervention_webhook(webapp.InterventionHookBody(webhook_url=""))
            check("HTTP: webhook 留空 = 关闭", r["webhook_url"] == "")
            bad = None
            try:
                webapp.intervention_webhook(
                    webapp.InterventionHookBody(webhook_url="javascript:alert(1)"))
            except Exception as e:                           # noqa: BLE001
                bad = getattr(e, "status_code", None)
            check("HTTP: 非法 webhook 地址 → 400", bad == 400, str(bad))
        finally:
            srv.shutdown()
            srv.server_close()
    finally:
        intervention.HUB.reset()
        intervention.HUB._config_path = real_path
        intervention.HUB._webhook_url = intervention.HUB._load_webhook()


def t_config():
    real = pick_store.CONFIG_PATH
    pick_store.CONFIG_PATH = Path(tempfile.mkdtemp(prefix="pc_")) / "pick_config.json"
    try:
        cfg = pick_store.load_config()
        check("配置: 默认 bags_per_layer=12 / layer_mm=25",
              cfg["bags_per_layer"] == 12 and cfg["layer_mm"] == 25.0)
        cfg = pick_store.update_config({"bags_per_layer": 4.6, "layer_mm": 30})
        check("配置: bags_per_layer 四舍五入成整数并落盘",
              cfg["bags_per_layer"] == 5
              and pick_store.load_config()["bags_per_layer"] == 5
              and cfg["layer_mm"] == 30.0)
        cfg = pick_store.update_config({"bags_per_layer": 0, "layer_mm": 999})
        check("配置: 超范围被钳位(袋数≥1,阈值≤100)",
              cfg["bags_per_layer"] == 1 and cfg["layer_mm"] == 100.0)
    finally:
        pick_store.CONFIG_PATH = real


def t_runlog_rows():
    """运行日志导出: scan 行显示标号;intervention 行格式化正确。"""
    r_scan = {"kind": "scan", "arm": "armleft", "time": "2026-12-04 14:00:00",
              "target_order": 1, "label": TOP, "layer": 1, "slot": 11,
              "cls": "back", "z_mm": 480.0, "rows": 12,
              "p_base_mm": [-70.0, -200.0, 805.0]}
    r_iv = {"kind": "intervention", "arm": "armleft",
            "time": "2026-12-04 14:00:01", "signal_id": 1,
            "code": "bag_unreachable", "bag": {"label": TOP},
            "aim_mm": [-68.4, -110.4, 811.0], "reason": "IK failed",
            "message": "物料 L1-11 … 需要人工干预"}
    o_scan = flow_runlog._row(r_scan)
    o_iv = flow_runlog._row(r_iv)
    check("运行日志: scan 行名称带标号 L1-11",
          o_scan[1] == "物料检测" and TOP in str(o_scan[4]), str(o_scan))
    check("运行日志: intervention 行类型=人工干预,状态=bag_unreachable,明细带袋号",
          o_iv[1] == "人工干预" and o_iv[9] == "bag_unreachable"
          and TOP in str(o_iv[10]), str(o_iv))
    check("运行日志: _KIND_CN / timeline 范围含 intervention",
          flow_runlog._KIND_CN.get("intervention") == "人工干预"
          and "intervention" in flow_runlog._SCOPES["timeline"])
    o_w = flow_runlog._row({"kind": "manual_wait", "arm": "armleft", "signal_id": 2,
                            "label": TOP, "reason": "IK failed"})
    o_r = flow_runlog._row({"kind": "manual_resume", "arm": "armleft",
                            "label": TOP, "reason": "IK failed"})
    check("运行日志: manual_wait / manual_resume 行可读(类型/名称/明细带袋号)",
          o_w[1] == "等人工确认" and TOP in str(o_w[4]) and TOP in str(o_w[10])
          and o_r[1] == "人工确认继续" and TOP in str(o_r[10]), f"{o_w} {o_r}")
    check("运行日志: 两个新类型进 timeline 导出范围",
          {"manual_wait", "manual_resume"} <= set(flow_runlog._SCOPES["timeline"]))
    o_w2 = flow_runlog._row({"kind": "manual_wait", "arm": "armleft", "signal_id": 5,
                             "key": "pick_no_target", "title": "无可吸目标",
                             "reason": "检测为空"})
    o_r2 = flow_runlog._row({"kind": "manual_resume", "arm": "armleft",
                             "key": "cutter_fault", "title": "裁剪机构: 推①",
                             "action": "retry", "reason": "timeout", "note": "已复位"})
    o_a = flow_runlog._row({"kind": "alert_warn", "arm": "armleft",
                            "code": "pick_low_material",
                            "message": "料量预警: 箱内可吸 3 袋"})
    check("运行日志: 不带袋标号的挂起用标题(无可吸目标/裁剪机构),action 译成中文",
          o_w2[1] == "等人工确认" and "无可吸目标" in str(o_w2[4])
          and o_r2[1] == "人工确认继续" and o_r2[9] == "重发这一步"
          and "裁剪机构" in str(o_r2[10]) and "已复位" in str(o_r2[10]),
          f"{o_w2} {o_r2}")
    check("运行日志: 预警行(不停机)可读并进 timeline 导出范围",
          o_a[1] == "预警" and o_a[9] == "pick_low_material"
          and "料量预警" in str(o_a[10])
          and "alert_warn" in flow_runlog._SCOPES["timeline"], str(o_a))
    ph = {p: i for i, (_, ps) in enumerate(flow_runlog._ARM_STEPS["armleft"]) for p in ps}
    check("运行日志: 报告大步映射 —— 挂起(含无可吸目标/机构故障)归『等待』,重扫归『视觉吸取』",
          ph.get("wait_manual_check") == ph["wait_empty"]
          and ph.get("wait_no_target") == ph["wait_empty"]
          and ph.get("wait_alert") == ph["wait_empty"]
          and ph.get("rescan") == ph["scan"])


def t_per_bag_residual():
    cfg = {"per_bag_residual_mm": {"L1-11": [1, 2, 3], "7": [9, 9, 9]}}
    check("分袋残差: 优先按固定标号取",
          pf.per_bag_residual(cfg, ROWS[0]).tolist() == [0.001, 0.002, 0.003])
    check("分袋残差: 无标号键时退回顺位号(旧数据)",
          pf.per_bag_residual(cfg, {"order": 7}).tolist() == [0.009] * 3)
    check("分袋残差: 都没有 → 0",
          pf.per_bag_residual(cfg, {"order": 2, "label": "L2-2"}).tolist() == [0, 0, 0])
    check("袋标号文案: 兼容无 label 的旧扫描行",
          pf._bag_tag({"order": 3, "layer": 2}) == "#3(L2)"
          and pf._bag_tag({"order": 2, "label": "L2-2"}) == "L2-2(#2)")


AVOID_POS = [0.15, 0.20, 0.70]
AVOID_RPY = [90.0, -10.0, 0.0]


def _avoid_pose():
    return {"created": "t", "joints_deg": [0.0] * 7,
            "end_pose": {"position": list(AVOID_POS),
                         "orientation": pf.rpy_to_quat(AVOID_RPY)}}


def t_avoid_gate():
    """过渡点(2026-12-11, avoid_gate): 识别完先到示教过渡点,再一段直线去袋心;
    吸完原路退回自动先退到过渡点;关掉开关/没示教 = 与原来逐位一致。"""
    # (a) 流水线: 调用顺序 过渡点 → 袋心 → 真空 → (回程先退回过渡点)
    rn, lo, calls, undo = _mk_loop(
        ROWS, mk_cfg(avoid_gate=True, avoid_pose=_avoid_pose(), return_mode="none"))
    try:
        lo.scan_and_pick(from_current=True)
    finally:
        undo()
    names = [c[0] for c in calls]
    check("过渡点(流水线): 顺序 = 过渡点 → 袋心 → 真空",
          names == ["direct_gate", "direct", "vac"], str(names))
    check("过渡点(流水线): 第一段目标 = 示教过渡点",
          calls[0][1] == [round(v, 4) for v in AVOID_POS], str(calls[:1]))
    check("过渡点(流水线): 第二段仍是袋心 aim",
          calls[1][1] == [round(-0.07 + 0.00164, 4), round(-0.200 + 0.08962, 4),
                          round(0.805 + 0.006, 4)], str(calls[1:2]))

    # (b) 流水线 + 原路退回: 回程第一档 = 过渡点(来路含过渡点)
    rn, lo, calls, undo = _mk_loop(
        ROWS, mk_cfg(avoid_gate=True, avoid_pose=_avoid_pose()))
    try:
        lo.scan_and_pick(from_current=True)
    finally:
        undo()
    ret = [c for c in calls if c[0].startswith("pick_retreat")]
    check("过渡点(流水线): 原路退回第一档 = 过渡点",
          ret and ret[0][1] == [round(v, 4) for v in AVOID_POS], str(ret))

    # (c) 开关关掉 → 与原来一致
    rn, lo, calls, undo = _mk_loop(
        ROWS, mk_cfg(avoid_gate=False, avoid_pose=_avoid_pose(), return_mode="none"))
    try:
        lo.scan_and_pick(from_current=True)
    finally:
        undo()
    check("过渡点(流水线): 开关关 → 仍是一段直达",
          [c[0] for c in calls] == ["direct", "vac"], str([c[0] for c in calls]))

    # (d) 开了开关但未示教 → 退回直达
    rn, lo, calls, undo = _mk_loop(
        ROWS, mk_cfg(avoid_gate=True, avoid_pose=None, return_mode="none"))
    try:
        lo.scan_and_pick(from_current=True)
    finally:
        undo()
    check("过渡点(流水线): 开了但未示教 → 退回直达",
          [c[0] for c in calls] == ["direct", "vac"], str([c[0] for c in calls]))

    # (e) 过渡点规划不出 → 挂起等人工,不发运动(不留错状态)
    errs = []

    def plan_fail(name):
        return name == "direct_gate"
    rn, lo, calls, undo = _mk_loop(
        ROWS, mk_cfg(avoid_gate=True, avoid_pose=_avoid_pose(), return_mode="none"),
        plan_fail=plan_fail)
    try:
        lo.scan_and_pick(from_current=True)
    except Exception as e:                                # noqa: BLE001
        errs.append(e)
    finally:
        undo()
    check("过渡点(流水线): 过渡点段规划不出 → 挂起/留待人工(不硬去袋心)",
          [c[0] for c in calls] == ["direct_gate"], str(calls))

    # (f) 吸取页 PickJob: 同样两段,且原路返回先回过渡点
    def ok():
        arm = FakeArm()
        j = mk_job(mk_cfg(avoid_gate=True, avoid_pose=_avoid_pose()), arm, bag_index=1)
        j.run()
        return arm, j
    arm, j = with_scan(ok)
    aim = [round(-0.07 + 0.00164, 4), round(-0.200 + 0.08962, 4),
           round(0.805 + 0.006, 4)]

    def _at(p, t):
        return all(abs(a - b) < 1e-6 for a, b in zip(p, t))
    plan_tgts = [t for _n, t in arm.plan_log]
    want_tgts = [[round(v, 4) for v in AVOID_POS], aim]
    check("过渡点(吸取页): 成功,去程 = 过渡点 → 袋心",
          j.phase == "done" and plan_tgts[:2] == want_tgts,
          f"{j.phase} {j.error} plans={plan_tgts[:3]}")
    # 用户 2026-12-11: 回了过渡点就不用再回吸取位 —— 返回终点 = 过渡点
    ret = plan_tgts[2:]
    check("过渡点(吸取页): 原路退回只回过渡点就停(不再回吸取位)",
          len(ret) == 1 and _at(ret[0], AVOID_POS), str(ret))


def t_row_lower():
    """过渡点只对"画面靠下那排"生效(2026-12-11 用户口径: 按行不按层)。

    行 = 前后两排(基座 x 不同),位号奇偶会随装箱翻转不可靠 —— 用两排的
    检测质心画面 py 比较自校准。"""
    def _at(p, t):
        return all(abs(a - b) < 1e-6 for a, b in zip(p, t))

    def bag(x, py, slot):
        return {"p_base": [x, -0.30, 0.60], "centroid": [300.0, py],
                "order": slot, "layer": 1, "cls": "back", "conf": 0.9,
                "z_mm": 480.0, "label": f"L1-{slot}"}
    # 12-09 实测形状: x≈+100 那排画面 py≈315(下面), x≈-60 那排 py≈150(上面)
    rows = [bag(0.100, 315, 1), bag(-0.060, 150, 2),
            bag(0.090, 312, 3), bag(-0.070, 152, 4)]
    lo, why = pf.row_is_lower(rows, rows[0])
    check("分行: x 大那排画面靠下 → 算下面行", lo is True, why)
    up, _ = pf.row_is_lower(rows, rows[1])
    check("分行: x 小那排画面靠上 → 不算下面行", up is False)
    # 反过来(相机视角互换): x 小那排 py 更大 → 它就是下面行
    rows2 = [bag(0.100, 150, 1), bag(-0.060, 315, 2)]
    check("分行: 换视角也按检测到的画面上下判(不写死 x 符号)",
          pf.row_is_lower(rows2, rows2[1])[0] is True
          and pf.row_is_lower(rows2, rows2[0])[0] is False)
    # 只有一排/没质心 → 保守按下面行(多走一次过渡点比擦筐底好)
    check("分行: 只有一排 → 保守按下面行",
          pf.row_is_lower([bag(0.1, 315, 1)], rows[0])[0] is True)
    check("分行: 无质心(旧扫描数据) → 保守按下面行",
          pf.row_is_lower([{"p_base": [0.1, -0.3, 0.6]},
                           {"p_base": [-0.06, -0.3, 0.6]}], {"p_base": [0.1, -0.3, 0.6]})[0] is True)

    # 流水线: 直接看 _pick_candidate 返回的"返回终点"(start_pos/rpy)与来路
    pcfg = mk_cfg(avoid_gate=True, avoid_pose=_avoid_pose())
    rn, lo_, calls, undo = _mk_loop(rows, pcfg)
    try:
        ctx_lo = lo_._pick_candidate(pcfg, dict(rows[0]), [dict(r) for r in rows])
        ctx_up = lo_._pick_candidate(pcfg, dict(rows[1]), [dict(r) for r in rows])
    finally:
        undo()
    names = [c[0] for c in calls]
    check("流水线分行: 下面行 → 先过渡点再去袋心", "direct_gate" in names, str(names))
    check("流水线分行: 下面行的返回终点 = 过渡点(不回 A1)",
          ctx_lo is not None and _at(ctx_lo["start_pos"],
                                     [round(v, 4) for v in AVOID_POS]),
          str(ctx_lo and ctx_lo["start_pos"]))
    check("流水线分行: 下面行的来路首档 = 过渡点(回程按来路退)",
          ctx_lo is not None and _at(ctx_lo["path"][0][0],
                                     [round(v, 4) for v in AVOID_POS]),
          str(ctx_lo and ctx_lo["path"][:1]))
    # 两袋各走一次: 下面行 = [过渡点, 袋心]; 上面行 = [袋心] 一段
    check("流水线分行: 上面行 → 不走过渡点(整轮只有 1 次 direct_gate)",
          ctx_up is not None and names == ["direct_gate", "direct", "direct"],
          str(names))
    check("流水线分行: 上面行的返回终点 = 下探前位姿(A1)",
          ctx_up is not None and _at(ctx_up["start_pos"],
                                     [round(v, 4) for v in SCAN_POS]),
          str(ctx_up and ctx_up["start_pos"]))


def main():
    t_real_scans()
    t_full_box_progress()
    t_layers()
    t_pickjob_no_fallback()
    t_avoid_gate()
    t_row_lower()
    t_flow_pick()
    t_flow_hold()
    t_intervention()
    t_http()
    t_config()
    t_runlog_rows()
    t_per_bag_residual()
    print()
    if FAILS:
        print(f"FAILED {len(FAILS)}: {FAILS}")
        sys.exit(1)
    print("ALL PASS")


if __name__ == "__main__":
    main()
