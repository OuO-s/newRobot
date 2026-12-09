#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""颠倒袋转正(arms.armleft.upright_fix,2026-12-07)离线回归。

料筐里个别袋"头尾颠倒"(袋头朝下)。扫描时按袋头偏角判出来(head_dev_deg≈±180°,
正立袋≈0°),吸取不变,A2 点1→点2 这一段里只把 J7 转 −180°(J7 轴=吸嘴轴,吸嘴
位置不动),其余关节照示教走;放完回 A1 的关节回放把 J7 转回。

用假正运动学 + 假机器人跑真实的 play_action / _loop_left_cutter / _loop_left /
FlowRunner.start,断言下发给机器人的关节路点、闸门跳过、启动自检、配置存储与
就绪清单。配置存储指向临时副本(真实 flow_data 只读,收尾核指纹)。
不连机器人/相机/Jetson。

变异自检(改动本文件后请跑): UPRIGHT_MUTANT=1..5 /usr/bin/python3 -I 本文件
 —— 逐个把关键逻辑改坏,对应断言必须变红(退出码非 0)。
用法: /usr/bin/python3 -I tests/test_upright_fix.py"""
import hashlib
import json
import math
import os
import shutil
import site
import sys
import tempfile
import threading
from pathlib import Path

sys.path.append(site.getusersitepackages())     # -I 隔离模式下补回依赖目录
WEB = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(WEB))

import numpy as np                               # noqa: E402

import flow                                      # noqa: E402
import flow_runlog                               # noqa: E402
import flow_store                                # noqa: E402
import pick_flow                                 # noqa: E402
from pick_flow import (R_to_quat, quat_to_R, quat_to_rpy_deg,  # noqa: E402
                       rpy_deg_to_R)
from robot_client import RobotError              # noqa: E402

RESULTS = []


def report(name, ok, info=""):
    RESULTS.append((name, bool(ok)))
    print(f"[{'PASS' if ok else 'FAIL'}] {name}  {info}")


# 流水线3 左臂示教关节(2026-12-07 方案文件,度)。A2 点2 的 J7=70.8° → 转正后
# −109.2°,在 ±179° 限位内;A1 的 J7=106.4°(回 A1 的关节回放把它转回)
A1_Q = [-110.525, -67.626, -5.97, 41.727, 26.291, 115.336, 106.381]
A2_Q = [[-78.7, -55.2, -94.3, 92.8, 34.7, 77.6, 77.7],
        [-62.2, -50.9, -90.2, 105.3, 45.0, 49.7, 70.8]]
A2_Q3 = [A2_Q[0], A2_Q[1],
         [-62.4, -50.7, -90.0, 105.5, 45.2, 49.5, 70.6]]     # ≥3 点示教的点3
UP, DOWN = -178.5, 1.2          # 12-07 实扫: 颠倒袋 / 正立袋的袋头偏角


# ---------- 变异自检: 把关键逻辑逐个改坏,断言必须变红 ----------
MUTANT = os.environ.get("UPRIGHT_MUTANT", "")
if MUTANT == "1":       # 转正根本没加到路点上
    flow._j7_fixed_wps = lambda wps, base, fix: (list(wps), 0)
elif MUTANT == "2":     # 闸门不跳
    _g = flow.ArmLoop._gate_or_skip
    flow.ArmLoop._gate_or_skip = (
        lambda self, o, w, where, skip_reason=None: _g(self, o, w, where))
elif MUTANT == "3":     # 重锚段姿态不跟着转
    flow.ArmLoop._traj_reanchor = (
        lambda self, wps, speed, name, off: [self.move_target(
            [float(w["end_pose"]["position"][k]) + float(off[k]) for k in range(3)],
            quat_to_rpy_deg([float(v) for v in w["end_pose"]["orientation"]]),
            name) for w in wps])
elif MUTANT == "4":     # 自检形同虚设
    flow.j7_fix_check = lambda arm, wps, base, fix: None
elif MUTANT == "5":     # 点1 也被转了(转动提前到 A1→A2点1 段)
    _orig = flow._j7_fixed_wps
    flow._j7_fixed_wps = lambda wps, base, fix: _orig(wps, base - 1, fix)


# ---------- 假正运动学 ----------
class FakeFK:
    """位置只随 J1~J3 变;姿态 = A(J1..J6)·Rz(J7) —— 与真机相同的性质: 只改
    J7 时法兰位置不变、姿态恰好绕工具Z 自转(12-07 用 tl_kinematics 对真 URDF
    实测如此)。fault 可注入故障,用来验自检拦得住。"""

    def __init__(self):
        self.calls = 0
        self.fault = None

    def __call__(self, arm, q_deg, *, op, **kw):
        assert op == "fk", f"本测试只应有正运动学调用,收到 {op}"
        assert arm == "armleft"
        self.calls += 1
        if self.fault == "err":
            raise RobotError("逆解环境不可用: 测试注入")
        q = [float(v) for v in q_deg]
        pos = [0.001 * q[0], 0.002 * q[1], 0.003 * q[2]]
        if self.fault == "pos":
            pos[0] += 0.003 * math.radians(q[6])       # 位置随 J7 漂(错)
        A = (rpy_deg_to_R(0.3 * q[0], 0.2 * q[1], 0.1 * q[2])
             @ rpy_deg_to_R(0.15 * q[3], 0.12 * q[4], 0.10 * q[5]))
        R = A @ (rpy_deg_to_R(q[6], 0, 0) if self.fault == "axis"
                 else rpy_deg_to_R(0, 0, q[6]))
        out = {"ok": True, "pos_m": pos, "quat": R_to_quat(R), "frame": "urdf"}
        if self.fault != "nolimits":                   # 真机 J7 限位 ±179°
            out["joint_lower_deg"] = [-179.0, -136.0, -179.0, -147.0,
                                      -179.0, -130.0, -179.0]
            out["joint_upper_deg"] = [179.0, 136.0, 179.0, 147.0,
                                      179.0, 130.0, 179.0]
        return out


FK = FakeFK()
flow.plan_cartesian_path = FK          # flow 模块内的名字(自检/重锚都走它)
flow.speed_store.get_speed = lambda arm: 50      # 不读真实 speed_data


def mk_wp(q):
    o = FK("armleft", q, op="fk")
    return {"joints_deg": [float(v) for v in q],
            "end_pose": {"position": list(o["pos_m"]),
                         "orientation": list(o["quat"])},
            "created": "test"}


class FakeRobot:
    """记下每次下发的关节路点表;到位反馈 = 末点(理想跟踪)。"""

    def __init__(self):
        self.q = list(A1_Q)
        self.trajs = []

    def move_robotarm_traj(self, arm, traj, block, timeout, speed, **kw):
        # **kw: 笛卡尔 IK 段会带 waypoint_dwell_s/plan_speed_cap(2026-12-09),替身忽略
        assert arm == "armleft"
        self.trajs.append([[float(v) for v in pt] for pt in traj])
        self.q = [float(v) for v in traj[-1]]
        return {"success": True}

    def get_joint_angles_fast(self, arm, max_age_ms=250):
        return list(self.q)

    def get_end_poses(self):
        o = FK("armleft", self.q, op="fk")
        return {"armleft": {"position": list(o["pos_m"]),
                            "orientation": list(o["quat"])}}


class _RL:
    def __init__(self):
        self.events = []

    def event(self, *a, **kw):
        self.events.append((tuple(a), kw))

    def line(self, s):
        pass

    def of(self, kind, **flt):
        return [kw for a, kw in self.events
                if a and a[0] == kind
                and all(kw.get(k) == v for k, v in flt.items())]


class _Hand:
    center_enabled = False
    center_owner = None
    fixture = "EMPTY"

    def __init__(self, calls):
        self.calls = calls

    def enter_center(self, loop, wp_level=False):
        pass

    def exit_center(self, arm):
        pass

    def wait_center_free(self, loop):
        pass

    def wait_fixture(self, want, loop=None):
        pass

    def set_filled(self, by):
        self.calls.append("filled")

    def set_empty(self, by):
        pass


class Runner:
    def __init__(self, cfg, calls):
        self.cfg = cfg
        self.robot = FakeRobot()
        self.handoff = _Hand(calls)
        self.abort_event = threading.Event()
        self.runlog = _RL()
        self.arms = {}
        self.calls = calls
        self.vacuum = lambda lo, ev, vac=None, hold_s=None: \
            calls.append(f"vac:{ev}")
        self.note = lambda s: None
        self._sleep_abort = lambda s: None

    def _step_gate(self, arm):
        pass

    def cutter_on(self):
        return bool((self.cfg.get("cutter") or {}).get("enabled"))


def mk_acts(a2):
    def acts(pts):
        return {n: {"title": n, "waypoints": [mk_wp(q) for q in qs],
                    "speed": None, "vacuum": None,
                    "bins": {"split": 0, "tail": []}}
                for n, qs in pts.items()}
    return (acts({"A1_transfer": [A1_Q], "A2_place": a2}),
            acts({"B0_pre": [], "B1_approach": [],
                  "B2_pick": [A2_Q[1]], "B3_transfer": [A2_Q[1]],
                  "B4_place": [A2_Q[1]], "B5_extra": []}))


def mk_cfg(a2=None, enabled=True, skip=False, cutter=True, left_gate=True):
    la, ra = mk_acts(a2 or A2_Q)
    return {
        "gate": {"mode": "verify", "tol_xy_mm": 1.0, "tol_z_mm": 1.0,
                 "max_corr_mm": 60.0, "tol_yaw_deg": 5.0, "max_corr_deg": 20.0,
                 "rot_min_deg": 0.5, "rot_propagate": True, "rot_axis": "y",
                 "ignore_y": True, "iterations": 5, "frames": 5, "settle_s": 0.0,
                 "reanchor_max_mm": 50.0, "hold_open_s": 0.0, "hold_grab_s": 0.0,
                 "share_startup": False, "left_wait_cal": False},
        "move": {"speed": 50, "move_timeout_s": 60.0, "joint_tol_deg": 1.5,
                 "xy_res_tol_mm": 8.0, "z_res_tol_mm": 5.0,
                 "reanchor_min_mm": 0.5, "place_xy_tol_mm": 2.5,
                 "place_z_tol_mm": 3.0},
        "safety": {"center_serialize": False},
        "cutter": {"enabled": cutter, "sim": True, "middle_revs": 10.0,
                   "ws_url": "ws://127.0.0.1:1"},
        "arms": {
            "armleft": {"actions": la, "skip_pick": skip,
                        "upright_fix": {"enabled": enabled, "j7_deg": -180.0},
                        "align": {"enabled": left_gate,
                                  "marker": {"type": "qr", "id": 0, "data": ""},
                                  "marker_size_mm": 37.4, "ref": None}},
            "armright": {"actions": ra, "bins": {"enabled": False},
                         "align": {"enabled": False, "ref": None},
                         "align2": {"enabled": False, "ref": None}},
        },
    }


def mk_loop(rn, gate_calls):
    lo = flow.ArmLoop(rn, "armleft")
    lo.logs = []
    lo.say = lo.logs.append
    lo.check_abort = lambda: None
    lo.post_grip = lambda slot: None
    lo._mark_cycle = lambda **k: None
    lo._cutter_aborted = lambda fn, *a, abort_cb=None: fn(*a)
    lo._cut_step = lambda *a, **k: None
    lo._spawn = lambda fn, name: fn()
    lo.align_gate = lambda which="align", where=None: \
        gate_calls.append(where) or {"tier": "T1"}
    return lo


def text(logs):
    return "\n".join(logs)


# ================= S1 判颠倒 + 扫描行带朝向 =================
f = pick_flow.bag_upside_down
ok = (f({"head_dev_deg": 0.3}) is False and f({"head_dev_deg": 1.8}) is False
      and f({"head_dev_deg": -30.0}) is False and f({"head_dev_deg": 89.9}) is False
      and f({"head_dev_deg": 90.0}) is True and f({"head_dev_deg": UP}) is True
      and f({"head_dev_deg": 180.0}) is True
      and f({"head_dev_deg": None}) is None and f({}) is None
      and f({"head_dev_deg": "abc"}) is None)
report("S1a 判颠倒: |袋头偏角|≥90° 才算(正立≈0°/侧放 89.9° 不算,颠倒≈±180° 算;"
       "无关键点=未知)", ok)

dets = [{"conf": 0.9, "cls": "back", "box": [0, 0, 10, 10], "centroid": [5, 5],
         "action": "flip", "head_dev_deg": d, "head_up": abs(d) <= 30}
        for d in (UP, DOWN)]


class _Sess:
    def box_face_points(self, box):
        return None

    def pixel_to_3d(self, u, v, radius=14):
        return (0.0, 0.0, 0.5)


rows, _ = pick_flow.bag_points(dets, np.eye(4), np.eye(4), _Sess())
ok = ([r.get("head_dev_deg") for r in rows] == [UP, DOWN]
      and [r.get("head_up") for r in rows] == [False, True]
      and [pick_flow.bag_upside_down(r) for r in rows] == [True, False])
report("S1b 扫描行带朝向: bag_points 把 :7100 的 head_dev_deg/head_up 存进行里",
       ok, f"rows={[ (r.get('head_dev_deg'), r.get('head_up')) for r in rows]}")

# ================= S2 路点改写(不改配置) =================
wps = [mk_wp(q) for q in A2_Q]
snap = json.dumps(wps)
new, n = flow._j7_fixed_wps(wps, 0, -180.0)
ok = (n == 1 and new[0] is wps[0]
      and new[1]["joints_deg"][:6] == wps[1]["joints_deg"][:6]
      and abs(new[1]["joints_deg"][6] - (70.8 - 180.0)) < 1e-9
      and new[1].get("_j7_fix") == -180.0
      and json.dumps(wps) == snap)
new3, n3 = flow._j7_fixed_wps([mk_wp(q) for q in A2_Q3], 0, -180.0)
newt, nt = flow._j7_fixed_wps([mk_wp(q) for q in A2_Q3[1:]], 1, -180.0)
new1, n1 = flow._j7_fixed_wps([mk_wp(A2_Q[0])], 0, -180.0)
bad = None
try:
    flow._j7_fixed_wps([{"joints_deg": [1, 2, 3, 4, 5, 6, 7]},
                        {"joints_deg": [1, 2, 3, 4, 5, 6]}], 0, -180.0)
except ValueError as e:
    bad = str(e)
ok = (ok and n3 == 2 and all(abs(w["_j7_fix"]) == 180.0 for w in new3[1:])
      and nt == 2                          # wp_range=(2,None) 的分段: 全部带偏置
      and n1 == 0                          # 只有点1 的分段: 无处可转
      and bool(bad))
report("S2 路点改写: 点1 不动,点2 起 J7−180;入参/配置字典不被改;"
       "分段基准正确;非 7 轴报错", ok)

# ================= S3 自检 =================
wps = [mk_wp(q) for q in A2_Q]
r0 = flow.j7_fix_check("armleft", wps, 0, -180.0)
FK.fault = "pos"
r_pos = flow.j7_fix_check("armleft", wps, 0, -180.0)
FK.fault = "axis"
r_axis = flow.j7_fix_check("armleft", wps, 0, -180.0)
FK.fault = None
Q_LIM = [A2_Q[0], A2_Q[1][:6] + [-20.0]]      # 点2 示教 J7=−20° → 减 180° 出限位
w_lim = [mk_wp(q) for q in Q_LIM]
r_lim = flow.j7_fix_check("armleft", w_lim, 0, -180.0)
FK.fault = "nolimits"
r_fb = flow.j7_fix_check("armleft", w_lim, 0, -180.0)
r_fb_ok = flow.j7_fix_check("armleft", wps, 0, -180.0)
FK.fault = "err"
err = None
try:
    flow.j7_fix_check("armleft", wps, 0, -180.0)
except RobotError as e:
    err = str(e)
FK.fault = None
ok = (r0 is None and r_pos and "法兰位置偏了" in r_pos
      and r_axis and "不是绕吸嘴轴自转" in r_axis
      and r_lim and "超出限位" in r_lim and "J7=-200.0" in r_lim
      and r_fb and "超出" in r_fb and r_fb_ok is None and bool(err))
report("S3 自检: 真·绕吸嘴轴自转且在限位内才通过;位置漂/轴错/J7 越限(±179°,"
       "含 fk 不带限位时的兜底)都被拦;正运动学不可用抛 RobotError", ok,
       f"越限提示: {r_lim}")

cfg = mk_cfg()
pf = lambda c: flow.upright_fix_preflight(c)           # noqa: E731
c_off, c_skip = mk_cfg(enabled=False), mk_cfg(skip=True)
c_1 = mk_cfg(a2=[A2_Q[0]])
ok = (pf(cfg) is None and pf(c_off) is None and pf(c_skip) is None
      and pf(c_1) is None)
cfg_bad = mk_cfg(a2=Q_LIM)
FK.fault = "err"
r_unavail = pf(cfg)
FK.fault = None
ok = ok and bool(pf(cfg_bad)) and "颠倒袋转正自检做不了" in r_unavail
report("S3b 启动自检入口: 关着/跳过吸取/A2 不足 2 点 = 不查;开着且合格 = 通过;"
       "越限/正运动学不可用 = 给出原因", ok)

# ================= S4 play_action 带 j7_fix =================
calls = []
rn = Runner(mk_cfg(), calls)
lo = mk_loop(rn, [])
ret = lo.play_action("A2_place", wp_range=(0, 2), j7_fix=-180.0)
t = rn.robot.trajs
rec = rn.runlog.of("action")
cfgsnap = json.dumps(rn.cfg["arms"]["armleft"]["actions"]["A2_place"])
ok = (len(t) == 1 and len(t[0]) == 2
      and t[0][0] == [float(v) for v in A2_Q[0]]                 # 点1 原样
      and t[0][1][:6] == [float(v) for v in A2_Q[1][:6]]         # 点2 只有 J7 变
      and abs(t[0][1][6] - (70.8 - 180.0)) < 1e-9
      and ret == -180.0 and len(rec) == 1
      and rec[0]["j7_fix_deg"] == -180.0
      and "颠倒袋转正" in text(lo.logs)
      and json.dumps(rn.cfg["arms"]["armleft"]["actions"]["A2_place"]) == cfgsnap
      and lo._j7_checked is True)
report("S4a 关节回放带 j7_fix: 下发 [点1 原样, 点2 J7−180°],回报 −180;"
       "配置未改;日志/事件带标记;自检已做", ok)

rn.robot.trajs.clear()
ret2 = lo.play_action("A2_place", wp_range=(0, 2))
ok = (ret2 == 0.0 and rn.robot.trajs == [[[float(v) for v in q] for q in A2_Q]]
      and rn.runlog.of("action")[-1]["j7_fix_deg"] is None)
report("S4b 不带 j7_fix(第二摞正立袋/回 A1): 下发的就是示教关节,回报 0", ok)

rn.robot.trajs.clear()
lo.logs.clear()
ret3 = lo.play_action("A2_place", wp_range=(0, 1), j7_fix=-180.0)
ok = (ret3 == 0.0 and rn.robot.trajs == [[[float(v) for v in A2_Q[0]]]]
      and "无处可转" in text(lo.logs))
ret4 = lo.play_action("A2_place", wp_range=(2, None), j7_fix=-180.0)
ok = ok and ret4 == 0.0 and len(rn.robot.trajs) == 1     # 空分段: 不动、回报 0
report("S4c 没有第 2 个路点的分段: 原样走 + 提示,回报 0;空分段不动", ok)

# 自检不过: 出发前停线,一条轨迹都不发
calls = []
rn = Runner(mk_cfg(a2=Q_LIM), calls)
lo = mk_loop(rn, [])
err = None
try:
    lo.play_action("A2_place", wp_range=(0, 2), j7_fix=-180.0)
except ValueError as e:
    err = str(e)
ok = (bool(err) and "颠倒袋转正自检未过" in err and "超出限位" in err
      and rn.robot.trajs == [] and lo._j7_checked is False)
report("S4d 自检不过: 抛错停线,臂一条轨迹都没发(此时还在吸取位)", ok,
       f"{(err or '')[:60]}…")

# 重锚段(笛卡尔): 目标姿态跟着绕工具Z 转
calls = []
rn = Runner(mk_cfg(a2=A2_Q3), calls)
lo = mk_loop(rn, [])
mt = []
lo.move_target = lambda pos, rpy, name="move", **kw: mt.append(
    (list(pos), list(rpy)))
lo._j7_checked = True
lo._gate_offset = np.array([0.010, 0.0, 0.0])
ret = lo.play_action("A2_place", reanchor=True, j7_fix=-180.0)
good = len(mt) == 3 and ret == -180.0
for i, (pos, rpy) in enumerate(mt):
    taught = mk_wp(A2_Q3[i])["end_pose"]
    R_t = quat_to_R(*taught["orientation"])
    R_want = R_t if i == 0 else R_t @ rpy_deg_to_R(0, 0, -180.0)
    pos_want = [taught["position"][k] + [0.010, 0.0, 0.0][k] for k in range(3)]
    good = (good
            and np.allclose(rpy_deg_to_R(*rpy), R_want, atol=1e-9)
            and np.allclose(pos, pos_want, atol=1e-12))
report("S4e 重锚段: 点1 示教姿态,点2/点3 姿态绕工具Z −180°(否则 IK 会把袋拧回"
       "颠倒);位置 = 示教 + 闸门Δ,不受转正影响", good, f"{len(mt)} 段笛卡尔")

# 启动PBVS 平移后的关节表同样不被改
calls = []
rn = Runner(mk_cfg(), calls)
lo = mk_loop(rn, [])
sh = [dict(w) for w in (mk_wp(A2_Q[0]), mk_wp(A2_Q[1]))]
for w in sh:
    w["joints_deg"][0] += 2.0
lo._shifted_wps = {("A2_place", "L"): sh}
lo._startup_delta = np.zeros(3)      # 真实运行里两者由 _latch_startup_delta 一起置
snap = json.dumps(sh)
lo.play_action("A2_place", wp_range=(0, 2), j7_fix=-180.0)
ok = (json.dumps(sh) == snap
      and abs(rn.robot.trajs[0][1][0] - (A2_Q[1][0] + 2.0)) < 1e-9
      and abs(rn.robot.trajs[0][1][6] - (70.8 - 180.0)) < 1e-9)
report("S4f 启动PBVS 平移关节表 + j7_fix: 在平移关节之上再改 J7,原表不被改", ok)

# ================= S5 _gate_or_skip 的跳过 =================
gate_calls = []
calls = []
rn = Runner(mk_cfg(), calls)
lo = mk_loop(rn, gate_calls)
lo._gate_or_skip("A2_place", "align", "裁剪放料区", skip_reason="这袋转正了")
lo._gate_or_skip("A2_place", "align", "裁剪放料区")
skips = rn.runlog.of("gate_skip")
ok = (gate_calls == ["裁剪放料区"]
      and len(skips) == 1 and skips[0]["reason"] == "upright_fix"
      and "跳过" in text(lo.logs))
report("S5 闸门跳过: 给了原因就不测(记 gate_skip[upright_fix]);没给照常测", ok)


def run_cutter(enabled, devs):
    """裁剪左臂循环跑一轮(单臂左测): devs = 两次吸取拿到袋的袋头偏角。"""
    calls, gate_calls = [], []
    rn = Runner(mk_cfg(enabled=enabled), calls)
    cut = type("Cut", (), {})()
    cut.lift_home_top = lambda: calls.append("cut:home")
    cut.lift_middle = lambda: calls.append("cut:mid")
    cut.begin_push_cycle = lambda d: (calls.append(f"cut:push:{d}"), "tok")[1]
    cut.wait = lambda tok: calls.append("cut:wait")
    rn.cutter = cut
    lo = mk_loop(rn, gate_calls)
    lo.single_shot, lo.max_cycles = True, 1
    queue = [dict(label=f"L1-{i}", head_dev_deg=d) for i, d in enumerate(devs, 1)]

    def fake_scan(from_current=False):
        lo._note_upright(queue.pop(0))        # 真实 _note_upright: 按偏角定 J7 转角
    lo.scan_and_pick = fake_scan
    cfgsnap = json.dumps(rn.cfg["arms"]["armleft"]["actions"])
    lo._loop_left_cutter()
    return lo, rn, gate_calls, calls, cfgsnap


lo, rn, gates, calls, snap = run_cutter(True, [UP, DOWN])
t = rn.robot.trajs
acts = [a["action"] for a in rn.runlog.of("action")]
fixes = [a.get("j7_fix_deg") for a in rn.runlog.of("action")]
skips = rn.runlog.of("gate_skip", reason="upright_fix")
ok = (len(t) == 4
      and acts == ["A1_transfer", "A2_place", "A1_transfer", "A2_place"]
      # 第①摞(颠倒): 点1 原样,点1→点2 段里 J7 −180°
      and t[1][0] == [float(v) for v in A2_Q[0]]
      and abs(t[1][1][6] - (70.8 - 180.0)) < 1e-9
      and t[1][1][:6] == [float(v) for v in A2_Q[1][:6]]
      # 回 A1 的关节回放: J7 回到示教的 106.4°(不带偏置)
      and t[2] == [[float(v) for v in A1_Q]]
      # 第②摞(正立): 原样
      and t[3] == [[[float(v) for v in q] for q in A2_Q]][0]
      and fixes == [None, -180.0, None, None]
      and len(skips) == 1                    # 只有转正的那一摞跳过 A2 闸门
      and gates == ["裁剪放料区"]            # 正立的那摞照常对准
      and calls.count("vac:release") == 2
      and lo.cycles == 1 and lo._bag_j7_deg == 0.0
      and json.dumps(rn.cfg["arms"]["armleft"]["actions"]) == snap)
report("S6a 裁剪循环·开关开: 第①摞颠倒→A2 点2 J7−180°、其 A2 闸门跳过;"
       "回 A1 的 J7 回示教值;第②摞正立→原样、照常对准;配置未改", ok,
       f"j7_fix={fixes} 闸门调用={gates}")

lo, rn, gates, calls, _ = run_cutter(False, [UP, UP])
t = rn.robot.trajs
ok = (all(abs(tr[-1][6] - (70.8 if i in (1, 3) else 106.381)) < 1e-6
          for i, tr in enumerate(t))
      and t[1] == [[[float(v) for v in q] for q in A2_Q]][0]
      and t[3] == t[1]
      and not rn.runlog.of("gate_skip", reason="upright_fix")
      and gates == ["裁剪放料区"] * 2
      and any("没勾" in s for s in lo.logs))
report("S6b 裁剪循环·开关关: 两摞都按示教关节走、闸门照常 —— 与改动前逐位一致"
       "(只在日志里提一句这袋颠倒)", ok)


def run_classic(enabled):
    calls, gate_calls = [], []
    rn = Runner(mk_cfg(enabled=enabled, cutter=False), calls)
    lo = mk_loop(rn, gate_calls)
    lo.single_shot, lo.max_cycles = True, 1
    lo._pick_or_skip = lambda tag, from_current=True: \
        lo._note_upright({"label": "L1-4", "head_dev_deg": UP})
    lo._loop_left()
    return lo, rn, gate_calls, calls


lo, rn, gates, calls = run_classic(True)
t = rn.robot.trajs
ok = (len(t) == 2 and t[0] == [[float(v) for v in A1_Q]]
      and t[1] == [[[float(v) for v in q] for q in A2_Q]][0]    # 不转: 原样
      and gates == ["中间件"]
      and "filled" in calls and lo._bag_j7_deg == 0.0
      and any("只在裁剪方案" in s for s in lo.logs))
report("S6c 经典循环(非裁剪)·开关开: 不转 —— A2 按示教关节原样回放,"
       "日志说明只在裁剪方案生效(经典 A2 是笛卡尔重锚,带不了 180° 自转)", ok)
lo, rn, gates, calls = run_classic(False)
ok = (rn.robot.trajs[1] == [[[float(v) for v in q] for q in A2_Q]][0]
      and gates == ["中间件"] and lo._bag_j7_deg == 0.0)
report("S6d 经典循环·开关关: A2 原样,行为与改动前一致", ok)

# ================= S7 臂占位(裁剪机构测试) =================
calls = []
rn = Runner(mk_cfg(), calls)
rn.timing = {}
sim = flow.SimArmLoop(rn, "armleft")
sim.say = lambda s: None
sim.check_abort = lambda: None
sim._sim_plan = lambda name, wp_range, bin: flow._SimPlan(0.02, 2)
r = sim.play_action("A2_place", wp_range=(0, 2), j7_fix=0.0)
ok = (r == 0.0 and rn.robot.trajs == []
      and len(rn.runlog.of("move", move_kind="sim")) == 1)
report("S7 臂占位: play_action 接受 j7_fix 关键字(占位不碰机器人)", ok)

# ================= S8 启动自检接进 FlowRunner.start =================
tmp = Path(tempfile.mkdtemp(prefix="flupright_"))
shutil.copytree(WEB / "flow_data" / "flows", tmp / "flows")
shutil.copy(WEB / "flow_data" / "flow_active.json", tmp / "flow_active.json")
REAL_FLOWS, REAL_ACTIVE = flow_store.FLOWS_DIR, flow_store.ACTIVE_MARK_PATH
REAL_LOGROOT = flow_runlog.LOG_ROOT
flow_store.FLOWS_DIR = tmp / "flows"
flow_store.ACTIVE_MARK_PATH = tmp / "flow_active.json"
flow_runlog.LOG_ROOT = tmp / "logs"
orig_name = json.loads(REAL_ACTIVE.read_text(encoding="utf-8")).get("name")


def real_sha():
    p = REAL_FLOWS / f"{orig_name}.json"
    return hashlib.sha256(p.read_bytes()).hexdigest() if p.is_file() else "missing"


sha0 = real_sha()
flow_store.set_active_flow(flow_store.create_flow("__upright_t__"))
# 临时方案换成一份自洽的裁剪方案(左臂闸门停用,与现场流水线3 一致),再开转正
flow_store.save_config(flow_store._deep_merge(
    json.loads(json.dumps(flow_store.DEFAULTS)),
    json.loads(json.dumps(mk_cfg(enabled=True, left_gate=False)))))
c = flow_store.load_config()
ok = (c["arms"]["armleft"]["upright_fix"]["enabled"] is True
      and len(c["arms"]["armleft"]["actions"]["A2_place"]["waypoints"]) == 2)
report("S8a 临时方案: 转正开关经存储落盘(默认键由 DEFAULTS 补齐)", ok)

fr = flow.FlowRunner()
started = []


def _stop_at_arms(self, cfg, robot, only_arm, step_mode):
    """替身: 走到这里说明前置检查(含颠倒袋转正自检)已全部放行。"""
    started.append(only_arm)
    raise RuntimeError("__stop__")


flow.FlowRunner._start_arms = _stop_at_arms


def try_start(only):
    try:
        fr.start(None, only=only)
    except flow.FlowError as e:                  # FlowError 是 RuntimeError 子类,先判
        return f"blocked:{e}"
    except RuntimeError as e:
        return f"reached:{e}"
    return "returned"


res_ok = try_start("left")
res_r = try_start("right")
c = flow_store.load_config()
c["arms"]["armleft"]["actions"]["A2_place"]["waypoints"][1]["joints_deg"][6] = -20.0
flow_store.save_config(c)
res_bad = try_start("left")
res_dual = try_start(None)
n_started = len(started)
ok = (res_ok.startswith("reached") and res_r.startswith("reached")
      and "颠倒袋转正" in res_bad and "超出限位" in res_bad
      and res_bad.startswith("blocked") and res_dual.startswith("blocked")
      and n_started == 2)
report("S8 启动自检: 左臂单测/双臂启动前先查(J7 越限 → 前置检查未通过、不起"
       "线程);右臂单测不查;合格则放行", ok, f"{res_bad[:70]}…")

# ================= S9 配置存储 + 就绪清单 =================
u = flow_store.load_config()["arms"]["armleft"]["upright_fix"]
ok = u == {"enabled": True, "j7_deg": -180.0}
flow_store.update_config({"armleft": {"upright_fix": {"j7_deg": -178.5}}})
u = flow_store.load_config()["arms"]["armleft"]["upright_fix"]
ok = ok and u == {"enabled": True, "j7_deg": -178.5}
flow_store.update_config({"armleft": {"cam_role": "left"}})      # 不带该键不清掉
ok = ok and flow_store.load_config()["arms"]["armleft"]["upright_fix"] == u
rej = []
for bad_v in ({"enabled": "false"}, {"j7_deg": 0}, {"j7_deg": 400},
              {"j7_deg": None}, {"j7_deg": "abc"}, {"enabled": 1}):
    s = hashlib.sha256(flow_store.active_path().read_bytes()).hexdigest()
    msg = None
    try:
        flow_store.update_config({"armleft": {"upright_fix": bad_v}})
    except ValueError as e:
        msg = str(e)
    rej.append(bool(msg) and hashlib.sha256(
        flow_store.active_path().read_bytes()).hexdigest() == s)
ok = ok and all(rej)
flow_store.update_config({"armleft": {"upright_fix": {"enabled": False}}})
report("S9a 存储: 默认关/−180°;可改可读;非法值(字符串开关、0、400、null…)"
       "被拒且不落盘", ok)

# 就绪清单: 按开关/流程形态逐项提示
c = json.loads(json.dumps(mk_cfg()))


def warns(c, only=None):
    return [w for w in flow_store.readiness(c, only=only)["warnings"]
            if "颠倒袋转正" in w]


w_on, w_off = warns(c), warns(mk_cfg(enabled=False))
w_skip = warns(mk_cfg(skip=True))
w_1 = warns(mk_cfg(a2=[A2_Q[0]]))
w_r = warns(c, only="armright")
w_nc = warns(mk_cfg(cutter=False))
w_nogate = warns(mk_cfg(left_gate=False))
ok = (len(w_on) == 2 and any("已启用" in s for s in w_on)
      and any("同时启用" in s and "不做对准" in s for s in w_on)
      and not w_off and len(w_skip) == 1 and "只能开一个" in w_skip[0]
      and len(w_1) == 1 and "无处可转" in w_1[0]
      and not w_r
      and len(w_nc) == 2 and any("不生效" in s and "未启用裁剪编排" in s
                                 for s in w_nc)
      and len(w_nogate) == 1 and "已启用" in w_nogate[0])
report("S9b 就绪清单: 开着→提示已启用;与跳过视觉吸取冲突/A2 不足 2 点/非裁剪"
       "方案→点明不生效;关着/右臂单测→不提;左臂闸门停用→不提冲突", ok,
       f"on={len(w_on)} off={len(w_off)} skip={len(w_skip)} a2=1:{len(w_1)}")

# ================= 收尾 =================
flow_store.FLOWS_DIR, flow_store.ACTIVE_MARK_PATH = REAL_FLOWS, REAL_ACTIVE
flow_runlog.LOG_ROOT = REAL_LOGROOT
same = real_sha() == sha0
shutil.rmtree(tmp, ignore_errors=True)
report("S10 测试全程未改动真实激活方案文件", same)
n_fail = sum(1 for _, ok in RESULTS if not ok)
print(f"\n==== {len(RESULTS) - n_fail}/{len(RESULTS)} 通过 ====")
sys.exit(1 if n_fail else 0)
