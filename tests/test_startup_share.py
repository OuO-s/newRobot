#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""启动误差跨臂共享(gate.share_startup,2026-12-01)离线回归。

右臂启动PBVS 定标出的刚体运动换算到左臂基座系后沿用给左臂。不连机器人/
相机/Jetson;IK/FK 用"末端位置=关节前三维"的假模型替身;配置存储指向临时
副本(真实 flow_data 只读,收尾核指纹)。
用法: /usr/bin/python3 -I tests/test_startup_share.py"""
import hashlib
import json
import math
import shutil
import site
import sys
import tempfile
import threading
import time
import xml.etree.ElementTree as ET
from pathlib import Path

sys.path.append(site.getusersitepackages())     # -I 隔离模式下补回依赖目录
WEB = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(WEB))

import numpy as np                              # noqa: E402

import flow                                    # noqa: E402
import flow_store                              # noqa: E402
from robot_client import RobotError            # noqa: E402

RESULTS = []


def report(name, ok, info=""):
    RESULTS.append((name, bool(ok)))
    print(f"[{'PASS' if ok else 'FAIL'}] {name}  {info}")


# ---------- 配置存储指向临时副本 ----------
tmp = Path(tempfile.mkdtemp(prefix="flowshare_"))
shutil.copytree(WEB / "flow_data" / "flows", tmp / "flows")
shutil.copy(WEB / "flow_data" / "flow_active.json", tmp / "flow_active.json")
REAL_FLOWS, REAL_ACTIVE = flow_store.FLOWS_DIR, flow_store.ACTIVE_MARK_PATH
flow_store.FLOWS_DIR = tmp / "flows"
flow_store.ACTIVE_MARK_PATH = tmp / "flow_active.json"


def real_active_sha():
    name = json.loads(REAL_ACTIVE.read_text(encoding="utf-8")).get("name", "")
    p = REAL_FLOWS / f"{name}.json"
    return hashlib.sha256(p.read_bytes()).hexdigest() if p.is_file() else "missing"


sha_before_all = real_active_sha()


# ---------- IK/FK 假模型: 末端位置 = 关节前三维 ----------
def fake_plan(arm, q_deg, *, op, timeout=20.0, **params):
    if op == "fk":
        return {"ok": True, "pos_m": [float(v) for v in q_deg[:3]],
                "quat": [0.0, 0.0, 0.0, 1.0]}
    if op == "target":
        t = [float(v) for v in params["target_pos_m"]]
        return {"ok": True,
                "waypoints_deg": [[t[0], t[1], t[2], 0.0, 0.0, 0.0, 0.0]]}
    raise AssertionError(f"意外 op={op}")


flow.plan_cartesian_path = fake_plan


def axis_rot(axis, deg):
    """罗德里格斯: 绕单位轴转 deg°。"""
    a = np.asarray(axis, float)
    a = a / np.linalg.norm(a)
    th = math.radians(deg)
    K = np.array([[0, -a[2], a[1]], [a[2], 0, -a[0]], [-a[1], a[0], 0]])
    return np.eye(3) + math.sin(th) * K + (1 - math.cos(th)) * K @ K


def wp(x, y, z):
    return {"joints_deg": [x, y, z, 0.0, 0.0, 0.0, 0.0],
            "end_pose": {"position": [x, y, z],
                         "orientation": [0.0, 0.0, 0.0, 1.0]}}


L_PTS = {"A1_transfer": [wp(-0.41, 0.07, 0.32)],
         "A2_place": [wp(-0.42, -0.17, 0.32), wp(-0.42, -0.17, 0.22)]}
R_PTS = {"B0_pre": [], "B1_approach": [],
         "B2_pick": [wp(-0.43, -0.18, 0.0), wp(-0.43, -0.15, 0.0),
                     wp(-0.43, -0.04, 0.01)],
         "B3_transfer": [wp(-0.43, -0.19, 0.015), wp(-0.36, -0.30, 0.16),
                         wp(-0.41, -0.28, 0.27)],
         "B4_place": [wp(-0.42, -0.03, 0.28)],
         "B5_extra": [wp(-0.36, -0.16, 0.16)]}
R_TAIL = {"B3_transfer": [wp(-0.36, 0.10, 0.16)],
          "B4_place": [wp(-0.42, 0.12, 0.28)],
          "B5_extra": [wp(-0.36, 0.14, 0.16)]}
D_MM = (12.3, -45.6, 7.8)                       # 右臂实测 Δ(有正有负)


def mk_cfg(share=False, mode="startup", bins=True, cutter=True):
    def acts(pts, tails=None):
        return {n: {"title": n, "waypoints": [dict(w) for w in ws],
                    "speed": None, "vacuum": None,
                    "bins": {"split": 2 if n == "B3_transfer" else 0,
                             "tail": [dict(w) for w in ((tails or {}).get(n) or [])]}}
                for n, ws in pts.items()}
    return {
        "gate": {"mode": mode, "rot_min_deg": 0.5, "share_startup": share},
        "move": {"reanchor_min_mm": 0.5},
        "cutter": {"enabled": cutter, "sim": True},
        "arms": {
            "armleft": {"actions": acts(L_PTS)},
            "armright": {
                "actions": acts(R_PTS, R_TAIL),
                "bins": {"enabled": bins, "rounds_per": 1, "only": "auto"},
                "align": {"enabled": True,
                          "ref": {"p_base": [0, 0, 0],
                                  "R_marker_base": np.eye(3).tolist()},
                          "obs_pose": {"joints_deg": [1, 2, 3, 0, 0, 0, 0]}}},
        },
    }


class _RL:
    def __init__(self):
        self.events = []

    def event(self, *a, **kw):
        self.events.append((a, kw))

    def line(self, s):                        # SimArmLoop 走真实 say → runlog.line
        pass

    def of(self, kind):
        return [kw for a, kw in self.events if a and a[0] == kind]


class _Hand:
    def wait_fixture(self, want, loop=None):
        pass

    def set_filled(self, by):
        pass


class Runner:
    """FlowRunner 替身: 只提供本功能会碰到的属性。"""

    def __init__(self, cfg):
        self.cfg = cfg
        self.robot = object()
        self.cutter = object() if cfg["cutter"]["enabled"] else None
        self.handoff = _Hand()
        self.abort_event = threading.Event()
        self.runlog = _RL()
        self.arms = {}

    def cutter_on(self):
        return self.cutter is not None

    def note(self, s):
        pass

    def _step_gate(self, arm):
        pass


def mk_loop(runner, arm):
    lo = flow.ArmLoop(runner, arm)
    lo.say = lambda s: None
    lo.check_abort = lambda: None            # 等待里不查软停(个别用例单独打开)
    runner.arms[arm] = lo
    return lo


def latched_right(runner, rot=None):
    """右臂按"闸门实测"定标: Δ=D_MM,rot=(轴,角度,参考码位置) 可选。"""
    lo = mk_loop(runner, "armright")
    lo._startup_meas_d = np.array(D_MM) / 1000.0
    if rot is not None:
        ax, ang, piv = rot
        lo._startup_meas_dR = axis_rot(ax, ang)
        lo._startup_meas_dtheta = float(ang)
        lo._startup_meas_daxis = np.asarray(ax, float)
        lo._startup_meas_marker = np.asarray(piv, float)
    lo._latch_startup_delta()
    return lo


def taught_delta(loop, name, bin_="L", i=0):
    """重解后第 i 个路点的末端位置 − 示教位置(假模型: 关节前三维即位置)。"""
    a = loop.runner.cfg["arms"][loop.arm]["actions"][name]
    base = flow_store.effective_waypoints(a, bin_)[i]["end_pose"]["position"]
    new = loop._shifted_wps[(name, bin_)][i]["joints_deg"][:3]
    return np.array(new) - np.array(base)


R, O = flow._R2L_R, flow._R2L_ORG
DL = np.array([D_MM[0], -D_MM[1], -D_MM[2]]) / 1000.0   # Δ 换算到左臂系

# ================= T1 常量与 URDF 一致 =================
URDF = Path("/home/user/fd_ws/install/tl_robot_description/share/"
            "tl_robot_description/urdf/y2_p_dt_710vg_description.urdf")
if URDF.is_file():
    def _rpy_R(r, p, y):                     # URDF rpy 单位=弧度
        cr, sr = math.cos(r), math.sin(r)
        cp, sp = math.cos(p), math.sin(p)
        cy, sy = math.cos(y), math.sin(y)
        Rx = np.array([[1, 0, 0], [0, cr, -sr], [0, sr, cr]])
        Ry = np.array([[cp, 0, sp], [0, 1, 0], [-sp, 0, cp]])
        Rz = np.array([[cy, -sy, 0], [sy, cy, 0], [0, 0, 1]])
        return Rz @ Ry @ Rx

    _root = ET.parse(URDF).getroot()
    _J = {j.find("child").get("link"): j for j in _root.findall("joint")}

    def _T(link):
        o = _J[link].find("origin")
        return (_rpy_R(*[float(v) for v in o.get("rpy").split()]),
                np.array([float(v) for v in o.get("xyz").split()]))

    (_RLw, tL), (_RRw, tR) = (_T("left_tl_robot_link0"),
                              _T("right_tl_robot_link0"))
    uR, uO = _RLw.T @ _RRw, _RLw.T @ (tR - tL)
    report("T1 两臂基座变换常量=URDF 推导值(绕X 180°;右基座原点在左系 z−30mm)",
           np.allclose(uR, R, atol=1e-4) and np.allclose(uO, O, atol=1e-6),
           f"URDF org_mm={np.round(uO * 1000, 4).tolist()}")
else:
    report("T1 两臂基座变换常量=URDF 推导值", True, "SKIP: 本机无 URDF")

# ================= T2 向量换算 =================
_v = np.array([12.3, -4.5, 7.8])
report("T2 向量换算 x 同号、y/z 取反(正交 det=1 自逆)",
       np.allclose(R @ _v, [12.3, 4.5, -7.8]) and abs(np.linalg.det(R) - 1) < 1e-12
       and np.allclose(R @ R.T, np.eye(3)) and np.allclose(R @ R, np.eye(3)))

# ================= T3 刚体运动的相似变换(数值证明) =================
rng = np.random.default_rng(20261201)
worst = worst_ax = 0.0
for _ in range(200):
    ax = rng.normal(size=3)
    ax /= np.linalg.norm(ax)
    ang = float(rng.uniform(-60, 60))
    dR = axis_rot(ax, ang)
    off = rng.uniform(-0.06, 0.06, 3)
    piv = rng.uniform(-0.6, 0.2, 3)
    left = flow._right_motion_to_left(
        {"off": off, "dR": dR, "dtheta": ang, "daxis": ax, "pivot": piv,
         "src": "实测码位移"})
    for p in rng.uniform(-0.6, 0.4, (5, 3)):
        pr = piv + dR @ (p - piv) + off           # 右系: 运动后的点
        q = O + R @ p                             # 同一物理点的左系坐标
        ql = (left["pivot"] + left["dR"] @ (q - left["pivot"])
              + left["off"])                      # 左系: 沿用后的点
        worst = max(worst, float(np.linalg.norm(O + R @ pr - ql)))
    a_l, ax_l = flow._rot_angle_axis(left["dR"])
    ax_s = ax if ang >= 0 else -ax                 # 角度恒正,轴带转向
    worst_ax = max(worst_ax, abs(a_l - abs(ang)),
                   float(np.linalg.norm(ax_l - R @ ax_s)))
report("T3 同一刚体运动在两系间精确等价(200 组随机 Δ/转轴/转动中心)",
       worst < 1e-9 and worst_ax < 1e-6,
       f"位置闭合差 max {worst:.1e} m;轴角映射偏差 max {worst_ax:.1e}")

# ================= T4 右臂自测定标 =================
rn = Runner(mk_cfg())
rgt = latched_right(rn)
keys = set(rgt._shifted_wps)
_ok = (keys == {("B2_pick", "L"), ("B3_transfer", "L"), ("B3_transfer", "R"),
                ("B4_place", "L"), ("B4_place", "R"), ("B5_extra", "L"),
                ("B5_extra", "R")}
       and all(np.allclose(taught_delta(rgt, n, b, i), np.array(D_MM) / 1000.0)
               for n, b in keys
               for i in range(len(rgt._shifted_wps[(n, b)])))
       and np.allclose(rgt._startup_applied["off"], np.array(D_MM) / 1000.0)
       and rgt._startup_applied["dR"] is None
       and rgt._startup_applied["src"] == "实测码位移")
_fix = rn.runlog.of("startup_fix")
report("T4 右臂自测: 全部动作(含双仓两套)按 Δ 重解,留下 _startup_applied",
       _ok and len(_fix) == 1 and _fix[0]["delta_src"] == "实测码位移"
       and "shared_from" not in _fix[0], f"{len(keys)} 套路点")

# ================= T5 左臂沿用 =================
rn = Runner(mk_cfg())
rgt = latched_right(rn)
lft = mk_loop(rn, "armleft")
said = []
lft.say = said.append
lft._latch_startup_delta(adopt=flow._right_motion_to_left(rgt._startup_applied))
_ok = (set(lft._shifted_wps) == {("A1_transfer", "L"), ("A2_place", "L")}
       and all(np.allclose(taught_delta(lft, n, "L", i), DL)
               for n, i in (("A1_transfer", 0), ("A2_place", 0), ("A2_place", 1)))
       and not np.allclose(DL, np.array(D_MM) / 1000.0)      # 取反确有区别
       and any("左臂沿用右臂Δ" in s and "右臂系 Δ=[12.3, -45.6, 7.8]mm" in s
               for s in said))
_sh = rn.runlog.of("startup_fix")[-1]
report("T5a 纯平移: 左臂全部路点按 [dx,−dy,−dz] 重解(不是原样照搬)",
       _ok and _sh.get("shared_from") == "armright"
       and _sh.get("source_delta_mm") == [12.3, -45.6, 7.8]
       and np.allclose(_sh["delta_mm"], DL * 1000.0),
       f"左臂系 Δ={np.round(DL * 1000, 2).tolist()} mm")

# 带码转: 左臂任一示教点 p_L 对应的物理点,在右系做同一刚体运动,再换回
# 左系 —— 必须恰等于左臂沿用后的点位
rn = Runner(mk_cfg())
_ax = np.array([0.2, 0.9, -0.3])
_ax /= np.linalg.norm(_ax)
_piv = np.array([-0.5193, 0.214, 0.2177])
rgt = latched_right(rn, rot=(_ax, 6.0, _piv))
lft = mk_loop(rn, "armleft")
lft._latch_startup_delta(adopt=flow._right_motion_to_left(rgt._startup_applied))
_w = 0.0
for name in ("A1_transfer", "A2_place"):
    for i, w in enumerate(lft._shifted_wps[(name, "L")]):
        p_L = np.array(L_PTS[name][i]["end_pose"]["position"])
        p_R = R.T @ (p_L - O)
        pr = _piv + axis_rot(_ax, 6.0) @ (p_R - _piv) + np.array(D_MM) / 1000.0
        _w = max(_w, float(np.linalg.norm(np.array(w["joints_deg"][:3])
                                           - (O + R @ pr))))
report("T5b 带码转: 左臂沿用后的点位=同一物理刚体位移(平移+绕参考码转)",
       _w < 1e-9 and lft._startup_applied["dR"] is not None
       and abs(lft._startup_applied["dtheta"] - 6.0) < 1e-9,
       f"闭合差 {_w:.1e} m")

# ================= T6 死区: 右臂没真挪 → 没东西可共享 =================
rn = Runner(mk_cfg())
r1 = mk_loop(rn, "armright")
r1._startup_meas_d = np.array([0.0001, 0.00005, 0.0])
r1._latch_startup_delta()
_ok = r1._shifted_wps == {} and r1._startup_applied is None
r2 = mk_loop(rn, "armright")
r2._startup_meas_d = np.array([0.01, 0.0, 0.0])
r2._startup_meas_dR = axis_rot([0, 1, 0], 0.3)        # < rot_min 0.5°
r2._startup_meas_dtheta = 0.3
r2._startup_meas_daxis = np.array([0.0, 1.0, 0.0])
r2._startup_meas_marker = np.zeros(3)
r2._latch_startup_delta()
_ok = _ok and r2._startup_applied["dR"] is None \
    and r2._startup_applied["dtheta"] is None \
    and np.allclose(r2._startup_applied["off"], [0.01, 0, 0])
r3 = mk_loop(rn, "armright")
r3._startup_meas_d = np.array([0.0002, 0.0, 0.0])     # 平移在死区、码转了
r3._startup_meas_dR = axis_rot([0, 1, 0], 5.0)
r3._startup_meas_dtheta = 5.0
r3._startup_meas_daxis = np.array([0.0, 1.0, 0.0])
r3._startup_meas_marker = np.zeros(3)
r3._latch_startup_delta()
_ok = _ok and np.allclose(r3._startup_applied["off"], 0.0) \
    and r3._startup_applied["dR"] is not None
report("T6 Δ 在死区=未定标(无可共享);码转<rot_min 不传播;只传旋转时 off 归零", _ok)

# ================= T7 _adopt_shared_startup 行为矩阵 =================
def adopted_left(share, right):
    rn = Runner(mk_cfg(share=share))
    if right is not None:
        right(rn)
    lft = mk_loop(rn, "armleft")
    return rn, lft, lft._adopt_shared_startup()


def _r_latched(rn):
    r = latched_right(rn)
    r.startup_done.set()


def _r_unlatched(rn):
    mk_loop(rn, "armright").startup_done.set()


rn, lft, got = adopted_left(False, _r_latched)
report("T7a 开关关: 不等、不沿用、左臂状态原样(零行为变化)",
       got is False and lft._shifted_wps is None and lft.phase == "idle"
       and not rn.runlog.of("startup_share"))
rn, lft, got = adopted_left(True, None)
report("T7b 右臂没在跑(单臂左测): 立即返回,不卡死",
       got is False and lft._shifted_wps is None
       and rn.runlog.of("startup_share")[-1]["result"] == "no_source")
rn = Runner(mk_cfg(share=True))
rn.cfg["arms"]["armright"]["actions"]["B2_pick"]["waypoints"] = []
_r = mk_loop(rn, "armright")        # 右臂在跑,但按 _loop_right 的判据它不会
_r.startup_done.clear()             # 做启动PBVS —— 回执永不来,等=死等
lft = mk_loop(rn, "armleft")
got = lft._adopt_shared_startup()
report("T7c 右臂本次不做启动PBVS(B2_pick 无路点): 不等(等=死等)",
       got is False and not _r.startup_done.is_set() and lft.phase == "idle"
       and rn.runlog.of("startup_share")[-1]["result"] == "no_source")
rn, lft, got = adopted_left(True, _r_latched)
_ev = rn.runlog.of("startup_share")[-1]
report("T7d 右臂已定标: 左臂沿用并重解,事件带两臂 Δ",
       got is True and set(lft._shifted_wps) == {("A1_transfer", "L"),
                                                 ("A2_place", "L")}
       and all(np.allclose(taught_delta(lft, n, "L", i), DL)
               for n, i in (("A1_transfer", 0), ("A2_place", 0), ("A2_place", 1)))
       and _ev["result"] == "adopted"
       and np.allclose(_ev["right_delta_mm"], D_MM)
       and np.allclose(_ev["left_delta_mm"], DL * 1000.0))
rn, lft, got = adopted_left(True, _r_unlatched)
report("T7e 右臂量过但未定标(停用/无参考/死区): 左臂不动,按自身配置",
       got is False and lft._shifted_wps is None
       and rn.runlog.of("startup_share")[-1]["result"] == "none")
rn = Runner(mk_cfg(share=True))
latched_right(rn)                        # 右臂已定标,但回执还没发(还在收尾)
lft = mk_loop(rn, "armleft")
lft.check_abort = lambda: flow.ArmLoop.check_abort(lft)          # 真实软停检查
_box = {}


def _run():
    try:
        _box["got"] = lft._adopt_shared_startup()
    except BaseException as e:                                   # noqa: BLE001
        _box["err"] = type(e).__name__


_th = threading.Thread(target=_run, daemon=True)
_th.start()
time.sleep(0.4)
blocked = _th.is_alive() and "got" not in _box and lft.phase == "wait_pbvs_share"
rn.abort_event.set()                                             # 软停
_th.join(3.0)
report("T7f 右臂未量完: 左臂阻塞等待(相位 wait_pbvs_share),软停即 _Abort 退出",
       blocked and not _th.is_alive() and _box.get("err") == "_Abort"
       and lft._shifted_wps is None)

# ================= T8 _startup_pbvs 的收尾保证 =================
def sp(cfg):
    rn = Runner(cfg)
    lo = mk_loop(rn, "armright")
    return rn, lo


_, lo = sp(mk_cfg(mode="verify"))
lo._startup_pbvs("B2_pick", "align", "裁剪取料位")
_ok = lo.startup_done.is_set() and lo._shifted_wps is None
c = mk_cfg()
c["arms"]["armright"]["align"]["enabled"] = False
rn, lo = sp(c)
lo._startup_pbvs("B2_pick", "align", "裁剪取料位")
_ok = _ok and lo.startup_done.is_set() and lo._shifted_wps == {} \
    and rn.runlog.of("gate_skip")[-1]["reason"] == "startup_disabled"
c = mk_cfg()
c["arms"]["armright"]["align"]["ref"] = None
rn, lo = sp(c)
lo._startup_pbvs("B2_pick", "align", "裁剪取料位")
_ok = _ok and lo.startup_done.is_set() \
    and rn.runlog.of("gate_skip")[-1]["reason"] == "startup_noref"
rn, lo = sp(mk_cfg())


def _boom(*a, **k):
    raise RobotError("回观察位失败")


lo._goto_obs_pose = _boom
_err = None
try:
    lo._startup_pbvs("B2_pick", "align", "裁剪取料位")
except RobotError as e:
    _err = e
report("T8a 启动PBVS 各出口(非startup/停用/无参考/抛错)都置 startup_done",
       _ok and _err is not None and lo.startup_done.is_set())
rn = Runner(mk_cfg(share=True))                # 开关开着才算测到"不等死"
rn.timing_obs = lambda lo: 0.0
sim = flow.SimArmLoop(rn, "armright")
rn.arms["armright"] = sim                      # 登记进 arms,左臂才知道它在跑
sim._sim_sleep = lambda s: 0.0
sim._startup_pbvs("B2_pick", "align", "裁剪取料位")
simL = flow.SimArmLoop(rn, "armleft")
rn.arms["armleft"] = simL
simL._sim_sleep = lambda s: 0.0
_got = simL._adopt_shared_startup()
report("T8b 裁剪机构测试(臂占位): 右臂占位后出回执但无定标,左臂等到回执不沿用、不等死",
       sim.startup_done.is_set() and sim._startup_applied is None
       and _got is False and simL._shifted_wps is None
       and rn.runlog.of("startup_share")[-1]["result"] == "none")

# ================= T9 _loop_left_cutter: 何时等、A1 是否带 Δ =================
def run_left_cutter(share, right_latched):
    rn = Runner(mk_cfg(share=share))
    calls = []
    cut = type("Cut", (), {})()
    cut.lift_home_top = lambda: calls.append("cut:home")
    cut.lift_middle = lambda: calls.append("cut:mid")
    cut.begin_push_cycle = lambda d: (calls.append(f"cut:push:{d}"), "tok")[1]
    cut.wait = lambda tok: calls.append("cut:wait")
    rn.cutter = cut
    rn.vacuum = lambda lo, ev: calls.append(f"vac:{ev}")
    if right_latched:
        _r_latched(rn)
    lft = mk_loop(rn, "armleft")
    lft.single_shot, lft.max_cycles = True, 1
    lft.post_grip = lambda slot: calls.append(f"grip:{slot}")
    lft._cutter_aborted = lambda fn, *a, abort_cb=None: fn(*a)
    lft._cut_step = lambda *a, **k: None
    lft._spawn = lambda fn, name: fn()
    lft.play_action = lambda name, **kw: calls.append(
        ("play", name, frozenset(lft._shifted_wps) if lft._shifted_wps else None))
    lft.scan_and_pick = lambda from_current=False: calls.append("pick")
    lft._gate_or_skip = lambda *a, **k: calls.append(f"gate:{a[0]}")
    lft._mark_cycle = lambda **k: calls.append("mark")
    lft.set_phase = lambda p: calls.append(f"phase:{p}")
    flow.ArmLoop._loop_left_cutter(lft)
    return lft, calls


lft, calls = run_left_cutter(True, True)
_first_a1 = next(i for i, c in enumerate(calls)
                 if isinstance(c, tuple) and c[1] == "A1_transfer")
_waits = [i for i, c in enumerate(calls) if c == "phase:wait_pbvs_share"]
_ok = (len(_waits) == 1 and _waits[0] < _first_a1
       and calls.index("cut:home") < _waits[0]            # 回零没被等待拖住
       and calls[_first_a1][2] == frozenset({("A1_transfer", "L"),
                                             ("A2_place", "L")})
       and all(c[2] for c in calls if isinstance(c, tuple))   # 之后全程带 Δ
       and calls.count(("play", "A1_transfer", calls[_first_a1][2])) == 2
       and "mark" in calls and lft.cycles == 1)
report("T9a 开关开+右臂已定标: 首轮 A1 之前等一次并沿用,A1/A2 全程按 Δ 回放",
       _ok, f"等待相位@{_waits}, 首个 A1@{_first_a1}")
lft, calls = run_left_cutter(False, True)
_first = next(c for c in calls if isinstance(c, tuple))
_ok = ("phase:wait_pbvs_share" not in calls and _first[2] is None
       and lft._shifted_wps is None and "mark" in calls)
report("T9b 开关关: 循环里不等待、不沿用(与改动前逐位一致)", _ok)

# ================= T10 配置存储与就绪检查 =================
# 存储用例在临时库里的**空白方案**上做: 不依赖激活方案里存的是什么
# (流水线4 已把开关打开,拿它当"默认值"样本会随现场数据时过时不过)
orig_active = flow_store.active_flow()
flow_store.set_active_flow(flow_store.create_flow("__share_t10__"))
_ok = flow_store.DEFAULTS["gate"].get("share_startup") is False
_ok = _ok and flow_store.load_config()["gate"]["share_startup"] is False
flow_store.update_config({"gate": {"share_startup": True}})
_ok = _ok and flow_store.load_config()["gate"]["share_startup"] is True
flow_store.update_config({"gate": {"mode": "startup"}})      # 不带该键不清掉
_ok = _ok and flow_store.load_config()["gate"]["share_startup"] is True
_s1 = hashlib.sha256(flow_store.active_path().read_bytes()).hexdigest()
_rej = None
try:
    flow_store.update_config({"gate": {"share_startup": "false"}})
except ValueError as e:
    _rej = str(e)
_s2 = hashlib.sha256(flow_store.active_path().read_bytes()).hexdigest()
report("T10a 存储: 默认关;true 可存可读;其他更新不清掉;'false'字符串被拒且不落盘",
       _ok and _rej and _s1 == _s2, f"拒绝原因: {_rej}")


flow_store.set_active_flow(orig_active)       # 就绪检查用真实方案数据
flow_store.delete_flow("__share_t10__")


def ready(**patch):
    c = flow_store.load_config()
    c["gate"].update({"mode": "startup", "share_startup": True})
    c["cutter"].update({"enabled": True, "sim": True})
    ra = c["arms"]["armright"]
    ra["align"].update({"enabled": True, "ref": {"p_base": [0, 0, 0]}})
    for k, v in patch.items():
        c["gate"][k] = v
    return c


def sh(cfg, only=None):                       # 只看"启动误差共享"类提示
    return [w for w in flow_store.readiness(cfg, only=only)["warnings"]
            if "启动误差共享" in w]


def simw(cfg, only=None):                     # 只看 SIM+左臂 的升降台提醒
    return [w for w in flow_store.readiness(cfg, only=only)["warnings"]
            if "SIM + 左臂" in w]


_ok = any("已启用" in x for x in sh(ready())) and bool(simw(ready()))
_ok = _ok and any("单臂左测" in x for x in sh(ready(), only="armleft"))
_ok = _ok and not sh(ready(), only="armright")
_ok = _ok and not sh(ready(share_startup=False)) and bool(simw(ready(share_startup=False)))
_ok = _ok and not simw(ready(), only="armright")
c = ready()
c["gate"]["mode"] = "verify"
_ok = _ok and any("不是『启动测一次』" in x for x in sh(c))
c = ready()
c["cutter"]["enabled"] = False
_ok = _ok and any("裁剪编排未启用" in x for x in sh(c))
c = ready()
c["arms"]["armright"]["align"]["enabled"] = False
_ok = _ok and any("右臂 PBVS 未启用" in x for x in sh(c))
report("T10b 就绪检查: 生效/不生效各分支都有对应提示;SIM+左臂运行有升降台高度提醒",
       _ok)

# ================= 收尾 =================
flow_store.FLOWS_DIR, flow_store.ACTIVE_MARK_PATH = REAL_FLOWS, REAL_ACTIVE
same = real_active_sha() == sha_before_all
shutil.rmtree(tmp, ignore_errors=True)
report("T11 测试全程未改动真实激活方案文件", same)
n_fail = sum(1 for _, ok in RESULTS if not ok)
print(f"\n==== {len(RESULTS) - n_fail}/{len(RESULTS)} 通过 ====")
sys.exit(1 if n_fail else 0)
