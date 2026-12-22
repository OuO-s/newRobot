#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""流水线「点位调试」模式(flow_debug.py,2026-12-22)离线回归。

不连机器人/相机/Jetson: 桩机器人(瞬时到位,可卡住模拟"正在走")+ 假逆解
(末端位置=关节前三位 mm,姿态=绕基座 Y 的角放在 J4,逆解保留种子 J5~J7),
对准闸门用桩(模拟测到位移并真走一次 move_target)——定标/回放/重解/扣 Δ
全是 flow.py / flow_debug.py 的真实代码。配置与运行日志指向临时副本
(真实 flow_data / logs 只读,收尾核指纹)。R 组换成网页同款常驻逆解,对
流水线3 真实右臂路点 + 两次真实 Δ 跑往返(纯运动学,不动臂)。

S 组要 import app: 先 source ROS、不带 -I 跑;导入不了会 SKIP。

自带改坏对照: DBG_MUTANT=1..6 分别把逆变换/顺走规则/回程校验/去等待/
整机位姿比对/扣 Δ 本身 改坏,对应用例必须变红(变异没被杀死才算失败)。
用法: /usr/bin/python3 tests/test_flow_debug.py"""
import asyncio
import hashlib
import inspect
import json
import math
import os
import shutil
import site
import sys
import tempfile
import threading
import time
from pathlib import Path

sys.path.append(site.getusersitepackages())     # -I 隔离模式下补回依赖目录
WEB = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(WEB))
os.environ.setdefault("IK_URDF_MODEL", "y2_p_dt_710vg")   # 与 app.py 同款: 钉死 DT 模型

import numpy as np                              # noqa: E402

import flow                                    # noqa: E402
import flow_debug                              # noqa: E402
import flow_runlog                             # noqa: E402
import flow_store                              # noqa: E402
from robot_client import RobotError            # noqa: E402

RESULTS = []
MUTANT = int(os.environ.get("DBG_MUTANT") or 0)


def report(name, ok, info=""):
    RESULTS.append((name, bool(ok)))
    print(f"[{'PASS' if ok else 'FAIL'}] {name}  {info}", flush=True)


def sha(path: Path) -> str:
    return hashlib.sha256(path.read_bytes()).hexdigest() if path.is_file() \
        else "missing"


def close_enough(a, b, tol=1e-9):
    return abs(float(a) - float(b)) <= tol


# ---------- 配置 / 运行日志指向临时副本 ----------
tmp = Path(tempfile.mkdtemp(prefix="flowdbg_"))
shutil.copytree(WEB / "flow_data" / "flows", tmp / "flows")
shutil.copy(WEB / "flow_data" / "flow_active.json", tmp / "flow_active.json")
REAL = (flow_store.FLOWS_DIR, flow_store.ACTIVE_MARK_PATH, flow_runlog.LOG_ROOT)
sha_before = {p.name: sha(p) for p in REAL[0].glob("*.json")}
real_debug_logs_before = len(list(REAL[2].glob("run_*debug_*"))) \
    if REAL[2].is_dir() else 0
flow_store.FLOWS_DIR = tmp / "flows"
flow_store.ACTIVE_MARK_PATH = tmp / "flow_active.json"
flow_runlog.LOG_ROOT = tmp / "logs"

# ---------- 假模型: 末端位置 = 关节前三位(mm), 姿态 = J4(绕基座 Y 的角) ----------
IDQ = [0.0, 0.0, 0.0, 1.0]


def yaw_quat(deg):
    h = math.radians(float(deg)) / 2.0
    return [0.0, math.sin(h), 0.0, math.cos(h)]


def yaw_deg(quat):
    return math.degrees(2.0 * math.atan2(float(quat[1]), float(quat[3])))


def RY(deg):
    t = math.radians(float(deg))
    return np.array([[math.cos(t), 0.0, math.sin(t)],
                     [0.0, 1.0, 0.0],
                     [-math.sin(t), 0.0, math.cos(t)]])


def fwd_ref(pos, quat, off, dR, pivot):
    """流水线正变换的独立参照(纯 numpy,不经被测代码): 绕参考码转 dR,再平移。"""
    p = np.asarray(pos, float)
    if dR is None:
        return p + np.asarray(off, float), yaw_quat(yaw_deg(quat))
    c = np.asarray(pivot, float)
    ang = math.degrees(math.atan2(dR[0, 2], dR[0, 0]))
    return dR @ (p - c) + c + np.asarray(off, float), \
        yaw_quat(yaw_deg(quat) + ang)


def inv_ref(pos, quat, off, dR, pivot):
    """fwd_ref 的逆(独立写一遍)。"""
    p = np.asarray(pos, float)
    if dR is None:
        return p - np.asarray(off, float), yaw_quat(yaw_deg(quat))
    c = np.asarray(pivot, float)
    ang = math.degrees(math.atan2(dR[0, 2], dR[0, 0]))
    return dR.T @ (p - np.asarray(off, float) - c) + c, \
        yaw_quat(yaw_deg(quat) - ang)


FAKE = {}
REAL_PLAN = flow.plan_cartesian_path


def fake_reset(**kw):
    FAKE.update({"lowres_m": 0.0003, "lowres_deg": 0.2, "fail": None,
                 "n": 0, "drift_on": (), "jump_on": (), "fail_on": ()})
    FAKE.update(kw)


def fake_plan(arm, q_deg, *, op, timeout=20.0, **params):
    if op == "fk":
        return {"ok": True,
                "pos_m": [float(v) / 1000.0 for v in q_deg[:3]],
                "quat": yaw_quat(q_deg[3])}
    assert op == "target", op
    FAKE["n"] += 1
    if FAKE["fail"] or FAKE["n"] in FAKE["fail_on"]:
        raise RobotError(FAKE["fail"] or "逆解规划失败: 跳解护栏: "
                         "关节最大变化 267.0° > 45°(解分支翻转)")
    t = [float(v) for v in params["target_pos_m"]]
    # 目标姿态角: 从旋转矩阵取绕基座 Y 的角(不依赖项目 rpy 约定的分量顺序)
    R = flow.rpy_deg_to_R(*[float(v) for v in params["target_rpy_deg"]])
    j3 = math.degrees(math.atan2(R[0, 2], R[0, 0]))
    cur = [float(v) / (1.0 if params.get("cur_pos_m") else 1000.0)
           for v in (params.get("cur_pos_m") or q_deg[:3])]
    cj3 = (yaw_deg(params["cur_quat"]) if params.get("cur_quat")
           else float(q_deg[3]))
    if max(abs(t[i] - cur[i]) for i in range(3)) < FAKE["lowres_m"] \
            and abs(j3 - cj3) < FAKE["lowres_deg"]:
        raise RobotError("逆解规划失败: 目标与当前位姿几乎一致"
                         "(最大关节变化 0.240°),无需运动")
    sol = [t[0] * 1000.0, t[1] * 1000.0, t[2] * 1000.0, j3] \
        + [float(v) for v in q_deg[4:]]
    if FAKE["n"] in FAKE["drift_on"]:
        sol[0] += 2.0                   # 逆解"没走到": 末端偏 2mm
    if FAKE["n"] in FAKE["jump_on"]:
        sol[6] += 40.0                  # 解跳到别的分支: J7 差 40°
    return {"ok": True, "waypoints_deg": [sol]}


flow.plan_cartesian_path = fake_plan


class FakeRobot:
    """桩机器人: move_robotarm_traj 瞬时到位并记下轨迹;hold 设了就卡在
    移动里(模拟"正在走");offline 时读写都报错。"""

    def __init__(self):
        self.q = {"armleft": [0.0] * 7, "armright": [0.0] * 7}
        self.moves = []                 # [(臂, 轨迹)], 轨迹 = 关节表
        self.hold = None
        self.offline = False

    def _chk(self):
        if self.offline:
            raise RobotError("机器人未连接")

    def get_joint_angles_fast(self, arm):
        self._chk()
        return list(self.q[arm])

    def get_joint_angles(self):
        self._chk()
        return {a: list(q) for a, q in self.q.items()}

    def get_end_poses(self):
        self._chk()
        return {a: {"position": [v / 1000.0 for v in q[:3]],   # 与假逆解同口径
                    "orientation": yaw_quat(q[3])}
                for a, q in self.q.items()}

    def move_robotarm_traj(self, arm, traj, *a, **k):
        self._chk()
        self.moves.append((arm, [[float(v) for v in p] for p in traj]))
        if self.hold is not None:
            self.hold.wait(5.0)
        self.q[arm] = [float(v) for v in traj[-1]]


class Owner:
    cameras = object()
    finder = object()


ROBOT = FakeRobot()
PIVOT = [-0.503, 0.015, 0.198]            # 参考码在右臂基座系的位置
GATE = {"d": (12.3, -45.6, 7.8), "th": 8.0, "calls": 0}


def fake_align_gate(self, which="align", where=None):
    """桩闸门: 模拟测到码相对参考挪了 d(mm) 并转了 th°(绕基座 Y),T2 把臂
    真的修过去(走 flow.move_target + 假逆解),再把测量值钉给启动定标。"""
    GATE["calls"] += 1
    d = np.asarray(GATE["d"], float) / 1000.0
    cur = self.end_pose()
    q1 = yaw_quat(yaw_deg(cur["orientation"]) + GATE["th"])
    try:
        self.move_target([cur["position"][i] + d[i] for i in range(3)],
                         flow.quat_to_rpy_deg(q1), "align_fix0")
    except RobotError as e:
        if "几乎一致" not in str(e) and "无需运动" not in str(e):
            raise
    self._startup_meas_d = d.copy()
    if GATE["th"]:
        self._startup_meas_dR = RY(GATE["th"])
        self._startup_meas_dtheta = GATE["th"]
        self._startup_meas_daxis = np.array([0.0, 1.0, 0.0])
    else:
        self._startup_meas_dR = None
        self._startup_meas_dtheta = None
        self._startup_meas_daxis = None
    self._startup_meas_marker = np.asarray(PIVOT, float)
    return {"tier": "T2"}


flow.ArmLoop.align_gate = fake_align_gate


# ---------- 方案配置 ----------
def wp(x, y, z, j3=0.0, **extra):
    """路点: 末端位置用米(与真机一致),关节前三位按 mm 存(与假逆解同口径)。"""
    return {"joints_deg": [x * 1000.0, y * 1000.0, z * 1000.0, j3, 0.0, 0.0, 0.0],
            "end_pose": {"position": [x, y, z], "orientation": yaw_quat(j3)},
            "created": "2026-12-01 10:00:00", **extra}


R_PTS = {"B0_pre": [], "B1_approach": [],
         "B2_pick": [wp(-0.438, -0.180, -0.000, -58.0),
                     wp(-0.436, -0.057, 0.006, -56.0,
                        center=True, wait_s=0.5)],
         "B3_transfer": [wp(-0.428, -0.187, 0.015, -62.0),
                         wp(-0.355, -0.301, 0.158, 6.0),
                         wp(-0.413, -0.275, 0.272, 7.0)],
         "B4_place": [wp(-0.410, -0.235, 0.273, 7.0)],
         "B5_extra": [wp(-0.355, -0.301, 0.158, 16.0, wait_s=0.8)]}
R_TAIL = {"B3_transfer": [wp(-0.36, 0.10, 0.16, 5.0)],
          "B4_place": [wp(-0.41, 0.12, 0.27, 3.0)],
          "B5_extra": [wp(-0.36, 0.14, 0.16, 4.0),
                       wp(-0.36, 0.15, 0.20, 9.0)]}
OBS = {"joints_deg": [500.0, 200.0, 300.0, 0.0, 0.0, 0.0, 0.0],
       "end_pose": {"position": [0.5, 0.2, 0.3], "orientation": list(IDQ)},
       "created": "2026-11-27 10:00:00", "note": "t"}
REF = {"p_base": list(PIVOT), "key": "qr:A-1-1", "z_cam_mm": 360.0,
       "p_cam": [0.0, 0.3, 0.01], "created": "2026-11-27 11:00:47",
       "R_marker_base": np.eye(3).tolist(), "joints_deg": OBS["joints_deg"]}
L_PTS = {"A1_transfer": [wp(0.1, 0.3, 0.6, 30.0)],
         "A2_place": [wp(-0.33, 0.09, 0.42, 20.0), wp(-0.29, -0.08, 0.43, 5.0)]}


def _act(pts, bins=None, vacuum=None):
    a = {"title": "t", "waypoints": [dict(w) for w in pts], "speed": None,
         "vacuum": vacuum, "linear": False}
    if bins is not None:
        a["bins"] = bins
    return a


def right_acts(pts=None, tails=None):
    pts, tails = (pts or R_PTS), (tails or R_TAIL)
    out = {}
    for n in flow_store.ACTIONS_META["armright"]:
        b = None
        if n in flow_store.BIN_ACTIONS:
            b = {"split": 2 if n == "B3_transfer" else 0,
                 "tail": [dict(w) for w in (tails.get(n) or [])]}
            if n == "B4_place":
                b["low"] = {"L": [], "R": [wp(-0.40, -0.23, 0.25, 2.0)]}
        out[n] = _act(pts.get(n, []), b,
                      {"event": "grab", "at": "end"} if n == "B5_extra"
                      else None)
    return out


def mk_cfg(*, share=False, mode="startup", right_enabled=True,
           right_ref=True, cutter=True, left_enabled=False, left_ref=False,
           obs=True, pts=None):
    ra = {"enabled": right_enabled, "marker": {"type": "qr"},
          "marker_size_mm": 37.4}
    if right_ref:
        ra["ref"] = json.loads(json.dumps(REF))
    if obs:
        ra["obs_pose"] = json.loads(json.dumps(OBS))
    la = {"enabled": left_enabled, "marker": {"type": "qr"},
          "marker_size_mm": 37.4}
    if left_ref:
        la["ref"] = json.loads(json.dumps(REF))
    return {
        "gate": {"mode": mode, "share_startup": share, "rot_min_deg": 0.5},
        "move": {"reanchor_min_mm": 0.5, "joint_tol_deg": 1.5,
                 "move_timeout_s": 10.0},
        "cutter": {"enabled": cutter, "sim": True},
        "arms": {
            "armleft": {"cam_role": "left", "align": la,
                        "actions": {n: _act(list(w)) for n, w in L_PTS.items()}},
            "armright": {"cam_role": "right", "align": ra,
                         "actions": right_acts(pts),
                         "bins": {"enabled": True, "rounds_per": 2,
                                  "only": "auto",
                                  "two_level": {"L": False, "R": True}}},
        },
    }


def write_cfg(cfg, name="T"):
    flow_store.FLOWS_DIR.mkdir(parents=True, exist_ok=True)
    (flow_store.FLOWS_DIR / f"{name}.json").write_text(
        json.dumps(cfg, ensure_ascii=False), encoding="utf-8")
    flow_store.ACTIVE_MARK_PATH.write_text(json.dumps({"name": name}),
                                           encoding="utf-8")


def scheme_sha():
    return sha(flow_store.active_path())


def reset_all():
    """清掉全部会话并等它们的线程收尾。"""
    old = [s for s in flow_debug.SESSIONS.values() if s is not None]
    flow_debug.exit_all("测试收尾")
    for s in old:
        if s.thread is not None:
            s.thread.join(5.0)
    flow_debug.SESSIONS.update({"armleft": None, "armright": None})
    flow_debug.LAST_EXIT.clear()
    flow_debug.BODY_STATE = None
    ROBOT.hold = None
    ROBOT.offline = False


def wait_idle(s, timeout=8.0):
    t0 = time.time()
    while s is not None and s.busy and time.time() - t0 < timeout:
        time.sleep(0.02)
    return s is not None and not s.busy


def start(arm="armright", pbvs=True):
    out = flow_debug.start(arm, ROBOT, Owner(), pbvs)
    s = flow_debug.SESSIONS.get(arm)
    assert s is not None and wait_idle(s), "调试线程没收尾"
    return out, s


def goto(s, action, b="L", low=False, i=0):
    r = flow_debug.goto("armright", action, b, low, i)
    assert wait_idle(s), "到点线程没收尾"
    return r


def ej(s, action, b, low, effs):
    """期望关节: 流水线回放该组合时实际走的路点表里第 effs 个。"""
    lst = s._play_list(flow_store.load_config(), action, b, low)
    return [lst[e]["joints_deg"] for e in effs]


def cur_ep(arm="armright"):
    return ROBOT.get_end_poses()[arm]


def cur_q(arm="armright"):
    return ROBOT.get_joint_angles()[arm]


def is_400(fn):
    try:
        fn()
        return False, None
    except Exception as e:                           # noqa: BLE001
        return getattr(e, "status_code", None) == 400, e


# ===========================================================================
# G0 假模型自检
# ===========================================================================
def t_g0():
    ok = True
    for ang in (-80.0, -58.0, 0.0, 8.0, 30.0):
        r = flow.quat_to_rpy_deg(yaw_quat(ang))
        fake_reset()
        out = fake_plan("armright", [100.0, 200.0, 300.0, 0.0, 4.0, 5.0, 6.0],
                        op="target", target_pos_m=[-0.4, -0.1, 0.05],
                        target_rpy_deg=list(r),
                        cur_pos_m=[0.1, 0.2, 0.3], cur_quat=list(IDQ))
        fk = fake_plan("armright", out["waypoints_deg"][0], op="fk")
        ok = ok and np.allclose(fk["pos_m"], [-0.4, -0.1, 0.05]) \
            and close_enough(yaw_deg(fk["quat"]), ang, 1e-6) \
            and out["waypoints_deg"][0][4:] == [4.0, 5.0, 6.0]
    # 独立参照与被测的正/逆变换在"任何位姿"上互逆
    off = np.array([0.029, -0.039, 0.007])
    dR = RY(8.28)
    for pos in ([0.1, 0.3, 0.6], [-0.436, -0.057, 0.006], [0.5, 0.2, 0.3]):
        for ang in (-58.0, 6.0, 125.0):
            p2, q2 = flow_debug._fwd_pose(pos, yaw_quat(ang), off, dR, PIVOT)
            rp, rq = fwd_ref(pos, yaw_quat(ang), off, dR, PIVOT)
            p3, q3 = flow_debug._inv_pose(p2, q2, off, dR, PIVOT)
            ok = ok and np.allclose(p2, rp, atol=1e-12) \
                and close_enough(yaw_deg(q2), yaw_deg(rq), 1e-9) \
                and np.allclose(p3, pos, atol=1e-12) \
                and close_enough(yaw_deg(q3), ang, 1e-9)
    report("G0 自检: 姿态约定、假逆解正反一致、正/逆变换互逆", ok)


# ===========================================================================
# G1 没进调试: 一切照旧
# ===========================================================================
def t_g1():
    reset_all()
    fake_reset()
    write_cfg(mk_cfg())
    q, ep = cur_q(), cur_ep()
    q2, ep2, info = flow_debug.adapt_record("armright", q, ep)
    report("G1 没进调试: 示教位姿原样(不扣 Δ)",
           q2 == q and ep2 == ep and ep2 is not ep
           and info == {"shifted": False})
    ok = False
    try:
        flow_debug.goto("armright", "B2_pick", "L", False, 0)
    except ValueError as e:
        ok = "还没开始" in str(e)
    flow_debug.check_idle()
    b = flow_debug.brief(flow_store.load_config())
    bare = flow.ArmLoop.__new__(flow.ArmLoop)
    report("G1 没进调试: 试跑不带 Δ / 到点被拒 / 停与退出是空操作",
           ok and flow_debug.inject_shift("armright", bare) is False
           and not hasattr(bare, "_shifted_wps")
           and flow_debug.stop("armright")["stopped"] == 0
           and flow_debug.exit("armright")["ok"])
    report("G1 brief: 没会话; 右臂启动会做 PBVS、左臂不会(本方案左臂停用)",
           b["sessions"] == {}
           and b["expected"] == {"armleft": False, "armright": True}
           and b["gate_mode"] == "startup", b)


# ===========================================================================
# G2 右臂带 PBVS 进调试: 按流水线同一段代码定标
# ===========================================================================
def gate_default():
    GATE.update(d=(12.3, -45.6, 7.8), th=8.0, calls=0)


def t_g2():
    reset_all()
    fake_reset()
    write_cfg(mk_cfg())
    gate_default()
    n0 = len(ROBOT.moves)
    out, s = start()
    ap = s.loop._startup_applied
    report("G2 带 PBVS 进调试: 就绪并锁存 Δ(平移 + 绕码转)",
           s.state == "ready" and not s.busy and s.pbvs
           and ap is not None and ap["dR"] is not None
           and out["session"]["state"] in ("ready", "calibrating"),
           f"state={s.state}")
    st = s.status()
    report("G2 状态报 Δ=实测码位移、转角、路点表套数",
           st["delta_mm"] == [12.3, -45.6, 7.8] and st["rot_deg"] == 8.0
           and st["n_lists"] == 8 and st["hint"] is None, st["delta_mm"])
    # 臂的走法: 先回观察位(关节回放),再被闸门修到"对准码"的位置
    m0, m1 = ROBOT.moves[n0], ROBOT.moves[n0 + 1]
    cur = cur_ep()
    okm = (m0[0] == "armright" and m0[1] == [OBS["joints_deg"]]
           and m1[0] == "armright"
           and np.allclose(cur["position"],
                           np.array(OBS["joints_deg"][:3]) / 1000.0
                           + np.array(GATE["d"]) / 1000.0)
           and close_enough(yaw_deg(cur["orientation"]), GATE["th"]))
    report("G2 定标走法 = 回观察位 → 闸门修正(流水线 _loop_right 同款)", okm)
    off = np.array(GATE["d"]) / 1000.0
    dR = RY(GATE["th"])
    raw = flow_store.load_config()
    bad, rows = [], 0
    for action, b, low in s._combos():
        n = len(s._store_list(raw, action, b, low))
        for i in range(n):
            rows += 1
            eff = s._eff_index(raw, action, b, low, i)
            taught = s._eff_list(raw, action, b, low)[eff]["end_pose"]
            got = s.run_pose(raw, action, b, low, i)
            rp, rq = fwd_ref(taught["position"], taught["orientation"],
                             off, dR, PIVOT)
            if not (np.allclose(got[0], rp, atol=1e-12)
                    and close_enough(yaw_deg(got[1]), yaw_deg(rq), 1e-9)):
                bad.append((action, b, low, i))
            if st["run"].get(flow_debug._row_id(action, b, low, i)) != [
                    round(v * 1000) for v in rp]:
                bad.append(("run", action, b, low, i))
    report("G2 每行「实跑」位姿 = 示教位姿的刚体变换(独立参照逐点比对)",
           not bad and rows == 12, f"{rows} 行 {bad[:3]}")
    sj = s.loop._shifted_wps[("B2_pick", "L")][0]["joints_deg"]
    p, q = fwd_ref(R_PTS["B2_pick"][0]["end_pose"]["position"],
                   R_PTS["B2_pick"][0]["end_pose"]["orientation"],
                   off, dR, PIVOT)
    report("G2 平移关节表: J1~J4 = 实跑位置与姿态, J5~J7 沿用示教",
           np.allclose(sj[:3], np.asarray(p) * 1000.0, atol=1e-9)
           and close_enough(sj[3], yaw_deg(q), 1e-9)
           and sj[4:] == R_PTS["B2_pick"][0]["joints_deg"][4:])
    logs = list(flow_runlog.LOG_ROOT.glob("run_*_debug_armright.*"))
    report("G2 调试记一册日志 tag=debug_armright",
           len(logs) == 2 and logs[0].stem.endswith("debug_armright"))
    report("G2 进调试前备份了方案文件",
           len(list(flow_store.FLOWS_DIR.glob("T.json.bak_debug_*"))) == 1)
    return s


# ===========================================================================
# G3 顺走: 停在上一点只走这一段, 否则从点 1 顺走
# ===========================================================================
def t_g3(s):
    n0 = len(ROBOT.moves)
    r = goto(s, "B2_pick", "L", False, 1)
    ok = (r["moved"] and "从点 1 顺走" in r["note"]
          and len(ROBOT.moves) == n0 + 1
          and ROBOT.moves[-1][1] == ej(s, "B2_pick", "L", False, [0, 1]))
    report("G3 不在任何点上点「点2」: 从点 1 顺走, 停在含 Δ 的点2", ok, r)
    st = s.status()
    report("G3 状态认出臂停在 B2 点2",
           st["at"] == {"action": "B2_pick", "bin": "L", "low": False,
                        "index": 1, "id": "B2_pick|L|0|1"}, st["at"])
    report("G3 到点后读数: 离该点实跑位 0mm / 0°",
           st["offset_mm"] == [0.0, 0.0, 0.0] and st["offset_deg"] == 0.0
           and st["target"]["id"] == "B2_pick|L|0|1"
           and st["pose"]["pos_mm"] == [round(v * 1000, 1)
                                        for v in cur_ep()["position"]])
    n0 = len(ROBOT.moves)
    r = goto(s, "B2_pick", "L", False, 0)
    ok = (len(ROBOT.moves) == n0 + 1
          and ROBOT.moves[-1][1] == ej(s, "B2_pick", "L", False, [0]))
    report("G3 在点2上点「点1」(往回): 走到点1 这一段", ok, r)
    n0 = len(ROBOT.moves)
    r = goto(s, "B2_pick", "L", False, 1)
    ok = (r["moved"] and "只走这一段" in r["note"]
          and len(ROBOT.moves) == n0 + 1
          and len(ROBOT.moves[-1][1]) == 1
          and ROBOT.moves[-1][1] == ej(s, "B2_pick", "L", False, [1]))
    report("G3 停在点1上点「点2」: 只走这一段(轨迹里只有目标点)", ok, r)
    n0 = len(ROBOT.moves)
    r = goto(s, "B2_pick", "L", False, 1)
    report("G3 已在该点再点: 不动",
           (not r["moved"]) and len(ROBOT.moves) == n0, r)
    ROBOT.q["armright"] = list(ej(s, "B2_pick", "L", False, [0])[0])
    ROBOT.q["armright"][6] += 5.0                  # 点动挪出 3° 容差
    n0 = len(ROBOT.moves)
    r = goto(s, "B2_pick", "L", False, 1)
    ok = (len(ROBOT.moves) == n0 + 1
          and ROBOT.moves[-1][1] == ej(s, "B2_pick", "L", False, [0, 1]))
    report("G3 点动挪出容差后再点「点2」: 不算停在上一点, 从点 1 顺走", ok, r)
    # 右仓尾段: 行下标是尾段内序号, 顺走换算到共享段之后
    n0 = len(ROBOT.moves)
    r = goto(s, "B3_transfer", "R", False, 0)
    ok = ("B3_transfer[右仓] 点3" in r["note"]
          and len(ROBOT.moves) == n0 + 1
          and ROBOT.moves[-1][1] == ej(s, "B3_transfer", "R", False, [0, 1, 2]))
    report("G3 右仓尾段的行: 下标换算到共享段之后(点3)", ok, r)
    st = s.status()
    report("G3 右仓尾段点上的「所在行」映射回右仓那几行",
           st["at"]["bin"] == "R" and st["at"]["index"] == 0
           and st["at"]["id"] == "B3_transfer|R|0|0", st["at"])
    goto(s, "B3_transfer", "L", False, 1)             # 共享段点2
    st = s.status()
    report("G3 共享段的点属于左仓那几行(行映射)",
           st["at"]["bin"] == "L" and st["at"]["index"] == 1
           and st["at"]["id"] == "B3_transfer|L|0|1", st["at"])
    n0 = len(ROBOT.moves)
    r = goto(s, "B3_transfer", "R", False, 0)
    ok = ("只走这一段" in r["note"] and len(ROBOT.moves) == n0 + 1
          and ROBOT.moves[-1][1] == ej(s, "B3_transfer", "R", False, [2]))
    report("G3 停在共享段末点(点2)上点右仓点3: 只走这一段", ok, r)
    n0 = len(ROBOT.moves)
    r = goto(s, "B4_place", "R", True, 0)
    ok = ("B4_place[右仓低位] 点1" in r["note"]
          and len(ROBOT.moves) == n0 + 1
          and ROBOT.moves[-1][1] == ej(s, "B4_place", "R", True, [0]))
    report("G3 分层放料「第 1 次低位」那套点也能到", ok, r)
    bad = []
    for args, kw in ((("B2_pick", "L", False, 5), "越界"),
                     (("A1_transfer", "L", False, 0), "没有动作"),
                     (("B2_pick", "R", False, 0), "右仓尾段"),
                     (("B2_pick", "L", True, 0), "分层放料")):
        try:
            flow_debug.goto("armright", *args)
            bad.append(args)
        except ValueError as e:
            if kw not in str(e):
                bad.append((args, str(e)))
    try:
        flow_debug.goto("armleft", "A1_transfer", "L", False, 0)
        bad.append("armleft")
    except ValueError as e:
        if "还没开始" not in str(e):
            bad.append(str(e))
    report("G3 参数不合法 / 没进调试的臂: 到点被拒且臂不动", not bad, bad)


# ===========================================================================
# G4 到点动作 = 纯运动
# ===========================================================================
def t_g4(s):
    vac = []
    s.runner.vacuum = lambda *a, **k: vac.append(a)
    n0, t0 = len(ROBOT.moves), time.time()
    r = goto(s, "B5_extra", "L", False, 0)            # 配了真空吸取 + 0.8s 等待
    dt = time.time() - t0
    report("G4 到点动作不触发真空、不做「到点等待」(配了也照走)",
           not vac and dt < 0.75 and len(ROBOT.moves) == n0 + 1
           and "wait" not in json.dumps(r), f"{dt:.2f}s")
    raw_wp = s.loop._shifted_wps[("B5_extra", "L")][0]
    report("G4 平移关节表本身还带着等待/真空配置(试跑带 Δ 时照常)",
           raw_wp.get("wait_s") == 0.8
           and "wait_s" not in s._view[("B5_extra", "L")][0]
           and flow_store.load_config()["arms"]["armright"]["actions"][
               "B5_extra"]["vacuum"] == {"event": "grab", "at": "end"}
           and s.runner.cfg["arms"]["armright"]["actions"]["B5_extra"][
               "vacuum"] is None)


# ===========================================================================
# G5 扣 Δ 记录
# ===========================================================================
def t_g5(s):
    goto(s, "B2_pick", "L", False, 1)
    base = list(cur_q())
    ROBOT.q["armright"] = [base[0] + 2.0, base[1] - 1.5,
                           base[2] + 1.0, base[3] + 1.5] + base[4:]
    cq, ce = cur_q(), cur_ep()
    fake_reset()
    q2, ep2, info = flow_debug.adapt_record("armright", cq, ce)
    off = np.array(GATE["d"]) / 1000.0
    dR = RY(GATE["th"])
    rp, rq = inv_ref(ce["position"], ce["orientation"], off, dR, PIVOT)
    report("G5 扣 Δ 记录: 位姿逆变换回示教系(独立参照), 关节以当前关节为种子",
           info == {"shifted": True, "lowres": False}
           and np.allclose(ep2["position"], rp, atol=1e-12)
           and close_enough(yaw_deg(ep2["orientation"]), yaw_deg(rq), 1e-9)
           and close_enough(q2[3], yaw_deg(rq), 1e-9)
           and q2[4:] == cq[4:] and FAKE["n"] == 2, info)
    old_tbl = s.loop._shifted_wps[("B2_pick", "L")]
    flow_store.overwrite_waypoint("armright", "B2_pick", 1, q2, ep2)
    st = s.status()                      # 路点签名变了 → 自动重算
    new = s.loop._shifted_wps[("B2_pick", "L")][1]
    ok = (len(s.loop._shifted_wps[("B2_pick", "L")]) == 2
          and s.loop._shifted_wps[("B2_pick", "L")] is not old_tbl
          and np.allclose(new["end_pose"]["position"], ce["position"],
                          atol=1e-12)
          and close_enough(yaw_deg(new["end_pose"]["orientation"]),
                           yaw_deg(ce["orientation"]), 1e-9)
          and close_enough(new["joints_deg"][3], cq[3], 1e-9)
          and new["joints_deg"][4:] == cq[4:]
          and st["run"]["B2_pick|L|0|1"] == [round(v * 1000)
                                             for v in ce["position"]]
          and any("路点有改动" in x for x in st["lines"]))
    report("G5 记录后关节表已重算: 下次定标臂回到现在的位置", ok)
    stored = flow_store.load_config()["arms"]["armright"]["actions"][
        "B2_pick"]["waypoints"][1]
    report("G5 落盘的是示教系的点; 覆盖保留 ●中点 与 ⏱到点等待, 记 updated",
           np.allclose(stored["end_pose"]["position"], rp, atol=1e-12)
           and stored.get("center") is True and stored.get("wait_s") == 0.5
           and "updated" in stored
           and stored["created"] == "2026-12-01 10:00:00", stored)
    st = s.status()
    report("G5 记录后臂正好停在新点位上(所在行 + 读数偏差 0)",
           st["at"] and st["at"]["id"] == "B2_pick|L|0|1"
           and st["offset_mm"] == [0.0, 0.0, 0.0], st.get("at"))
    # 微调后的点再"到这": 点动挪开后到这 = 回到刚记录的位置
    ROBOT.q["armright"] = list(cq)
    ROBOT.q["armright"][6] += 6.0
    r = goto(s, "B2_pick", "L", False, 1)
    report("G5 点动挪开再点「点2」: 回到刚记录的位置",
           r["moved"] and len(ROBOT.moves[-1][1]) == 2
           and np.allclose(ROBOT.moves[-1][1][-1][:4], cq[:4], atol=1e-6)
           and ROBOT.moves[-1][1][-1][4:] == cq[4:], r)


# ===========================================================================
# G6 记录的拒绝分支(不落盘)
# ===========================================================================
def t_g6(s):
    before = scheme_sha()
    goto(s, "B2_pick", "L", False, 0)
    base = list(cur_q())
    ROBOT.q["armright"] = [base[0] + 3.0] + base[1:]
    cq, ce = cur_q(), cur_ep()
    for kw, want in (({"fail": "逆解规划失败: 跳解护栏: 关节最大变化 "
                      "267.0° > 45°(解分支翻转)"}, "逆解失败"),
                     ({"drift_on": {1}}, "逆解不准"),
                     ({"drift_on": {2}}, "位置差 2.00mm"),
                     ({"jump_on": {2}}, "关节差 40.00°")):
        fake_reset(**kw)
        got, err = None, None
        try:
            flow_debug.adapt_record("armright", cq, ce)
        except ValueError as e:
            got, err = want in str(e), e
        report(f"G6 回程校验拦下 {want}(不落盘)",
               bool(got) and scheme_sha() == before, err)
    fake_reset()
    q2, ep2, info = flow_debug.adapt_record("armright", cq, ce)
    report("G6 恢复后同一位置能正常记录", info["shifted"] is True)
    webapp = t_g6.webapp
    if webapp is not None:
        keep_robot = webapp.STATE.robot
        webapp.STATE.robot = ROBOT
        ROBOT.q["armright"] = list(cq)
        fake_reset(fail_on={1})
        ok, e = is_400(lambda: webapp.flow_teach_waypoint_overwrite(
            webapp.FlowWpDelBody(arm="armright", action="B2_pick",
                                 index=0, bin="L")))
        fake_reset(fail_on={1})
        ok2, e2 = is_400(lambda: webapp.flow_teach_waypoint(
            webapp.FlowArmActionBody(arm="armright", action="B0_pre")))
        fake_reset()
        st = flow_store.load_config()["arms"]["armright"]["actions"]
        report("G6 覆盖/加点端点: 校验不过回 400, 方案文件没被写",
               ok and ok2 and scheme_sha() == before
               and st["B0_pre"]["waypoints"] == []
               and not np.allclose(st["B2_pick"]["waypoints"][0]
                                   ["end_pose"]["position"],
                                   ce["position"]), (e, e2))
        webapp.STATE.robot = keep_robot
    else:
        report("G6 覆盖/加点端点: 校验不过回 400(SKIP: 导入不了 app)", True)


t_g6.webapp = None


# ===========================================================================
# G7 Δ 小于运动分辨率 / 在死区内
# ===========================================================================
def t_g7():
    reset_all()
    write_cfg(mk_cfg())
    GATE.update(d=(0.6, 0.0, 0.0), th=0.0, calls=0)
    fake_reset(lowres_m=0.0008)
    _, s = start()
    tbl = s.loop._shifted_wps
    ok = (s.state == "ready" and bool(tbl)
          and tbl[("B2_pick", "L")][0]["joints_deg"]
          == R_PTS["B2_pick"][0]["joints_deg"]
          and np.allclose(s.loop._startup_applied["off"], [0.0006, 0, 0]))
    st = s.status()
    report("G7 Δ(0.6mm) 小于运动分辨率: 照常锁存, 平移关节=原关节(与流水线同款)",
           ok and st["delta_mm"] == [0.6, 0.0, 0.0] and st["n_lists"] == 8)
    goto(s, "B2_pick", "L", False, 0)
    fake_reset(lowres_m=0.0008)
    q2, ep2, info = flow_debug.adapt_record("armright", cur_q(), cur_ep())
    ok = (info == {"shifted": True, "lowres": True} and q2 == cur_q()
          and np.allclose(ep2["position"],
                          np.array(cur_ep()["position"]) - [0.0006, 0, 0],
                          atol=1e-12))
    report("G7 原地记录: 关节不动、位姿仍扣 Δ(下次定标低于分辨率不平移=回到原位)",
           ok, info)
    reset_all()
    write_cfg(mk_cfg())
    GATE.update(d=(0.3, 0.0, 0.0), th=0.0, calls=0)
    fake_reset(lowres_m=0.0008)
    _, s = start()
    st = s.status()
    q2, ep2, info = flow_debug.adapt_record("armright", cur_q(), cur_ep())
    report("G7 Δ 在死区内(0.3mm<0.5mm): 不带 Δ, 记录按原位姿",
           st["delta_mm"] is None and "死区" in (st["hint"] or "")
           and not s.loop._shifted_wps and info["shifted"] is False
           and ep2 == cur_ep(), st["hint"])


# ===========================================================================
# G8 路点被别的按钮改了 → 下次自检自动重算
# ===========================================================================
def t_g8():
    reset_all()
    write_cfg(mk_cfg())
    gate_default()
    fake_reset()
    _, s = start()
    p2 = ej(s, "B2_pick", "L", False, [1])[0]
    flow_store.delete_waypoint("armright", "B2_pick", 0)      # 没经过调试的编辑
    st = s.status()
    ok = (len(s.loop._shifted_wps[("B2_pick", "L")]) == 1
          and "B2_pick|L|0|1" not in st["run"] and st["state"] == "ready"
          and any("路点有改动" in x for x in st["lines"]))
    report("G8 别的按钮删了点: 下次自检自动重算平移关节表", ok)
    n0 = len(ROBOT.moves)
    r = goto(s, "B2_pick", "L", False, 0)
    report("G8 重算后到点走的是新表", len(ROBOT.moves) == n0 + 1
           and ROBOT.moves[-1][1] == [p2], r)
    # 重算失败(某个点平移后重解不出): 会话转「失败」并带原话, 不再出到点
    fake_reset(fail="逆解规划失败: 跳解护栏: 关节最大变化 267.0° > 45°")
    flow_store.delete_waypoint("armright", "B3_transfer", 1)
    st = s.status()
    ok = False
    try:
        flow_debug.goto("armright", "B3_transfer", "L", False, 0)
    except ValueError as e:
        ok = "还没就绪" in str(e)
    q2, ep2, info = flow_debug.adapt_record("armright", cur_q(), cur_ep())
    fake_reset()
    report("G8 重算失败: 会话转失败并带原因, 到点被拒, 记录退回原位姿并提醒",
           st["state"] == "failed" and "267.0°" in (st["error"] or "")
           and "左臂沿用" not in (st["error"] or "")
           and ok and info["shifted"] is False
           and "没有扣 Δ" in info.get("warn", ""), st["error"])


# ===========================================================================
# G9 会话失效
# ===========================================================================
def t_g9():
    reset_all()
    write_cfg(mk_cfg())
    gate_default()
    fake_reset()
    _, s = start()
    flow_store.update_config({"gate": {"tol_xy_mm": 3.5}})
    st = s.status()
    report("G9 改了闸门参数: 会话自动失效并说明原因",
           st["state"] == "closed" and "闸门参数" in st["reason"]
           and flow_debug.SESSIONS["armright"] is None
           and "闸门参数" in flow_debug.LAST_EXIT["armright"]["reason"],
           st)
    b = flow_debug.brief(flow_store.load_config())
    report("G9 失效后 brief 里不再有它, last_exit 带原因给界面提示",
           b["sessions"] == {} and "armright" in b["last_exit"])
    reset_all()
    write_cfg(mk_cfg())
    gate_default()
    fake_reset()
    _, s = start()
    ref2 = json.loads(json.dumps(REF))
    ref2["p_base"] = [-0.50, 0.01, 0.20]
    flow_store.save_align_ref("armright", "align", ref2)
    st = s.status()
    report("G9 重录了对准参考: 旧 Δ 不再对应, 会话失效",
           st["state"] == "closed" and "参考" in st["reason"], st["reason"])
    _, s = start()
    write_cfg(mk_cfg(), name="T2")            # 换方案
    st = s.status()
    report("G9 换了方案: 会话失效",
           st["state"] == "closed" and "方案" in st["reason"], st["reason"])
    # 整机挪了(底盘/升降/腰): Δ 过期
    SNAP = {"chassis_pose": [10.58, 7.00, -0.1488], "lift": 0.697,
            "waist": 0.01}
    reset_all()                                # reset_all 会清 BODY_STATE: 先清再挂
    flow_debug.BODY_STATE = lambda: dict(SNAP)
    write_cfg(mk_cfg())
    gate_default()
    fake_reset()
    _, s = start()
    SNAP.update({"chassis_pose": [10.58 + 1e-6, 7.00, -0.1488],
                 "waist": 0.013})             # 定位噪声 / 腰读数量化抖动
    ok = s.status()["state"] == "ready"
    # 12-22 13:09 真机误杀的回归: 底盘地图位姿是激光定位的估计量, 整机静止时它也会
    # 自己修正(实测那次前后两次启动定标的 Δ 只差 0.5mm) —— 这种"跳一下"不能算挪了
    SNAP.update({"chassis_pose": [10.60, 7.02, -0.1488 + 0.0175]})
    st = s.status()
    report("G9 底盘定位估计自己修正了 2cm/1°(整机没动): 会话照常, 不失效",
           st["state"] == "ready" and st["delta_mm"] == [12.3, -45.6, 7.8]
           and not flow_debug.LAST_EXIT, st.get("state"))
    SNAP["chassis_pose"] = [10.70, 7.00, -0.1488]
    st = s.status()
    report("G9 底盘开了 12cm(真去了别处): 粗兜底生效, 会话失效",
           ok and st["state"] == "closed" and "底盘位置" in st["reason"],
           st["reason"])
    for label, mut, want in (
            ("升降抬了 5cm", {"lift": 0.747}, "升降"),
            ("底盘转了 4°", {"chassis_pose": [10.58, 7.0, -0.1488 + 0.0698]},
             "底盘朝向"),
            ("腰转了 2°", {"waist": 2.01}, "腰关节")):
        SNAP.update({"chassis_pose": [10.58, 7.00, -0.1488],
                     "lift": 0.697, "waist": 0.01})
        reset_all()
        flow_debug.BODY_STATE = lambda: dict(SNAP)
        write_cfg(mk_cfg())
        gate_default()
        fake_reset()
        _, s = start()
        SNAP.update(mut)
        st = s.status()
        report(f"G9 {label}: 会话失效", st["state"] == "closed"
               and want in st["reason"], st["reason"])
    # 不开 PBVS 的会话没有 Δ 可过期: 只认方案
    reset_all()
    flow_debug.BODY_STATE = lambda: dict(SNAP)
    write_cfg(mk_cfg())
    fake_reset()
    _, s = start(pbvs=False)
    SNAP["chassis_pose"] = [11.0, 7.0, 0.0]
    flow_store.save_align_ref("armright", "align", ref2)
    flow_store.update_config({"gate": {"tol_xy_mm": 3.5}})
    ok = s.status()["state"] == "ready"
    write_cfg(mk_cfg(), name="T2")
    st = s.status()
    report("G9 不开 PBVS 的会话: 整机挪了/重录参考/改闸门都不影响, 换方案才失效",
           ok and st["state"] == "closed" and "方案" in st["reason"])
    flow_debug.BODY_STATE = None


# ===========================================================================
# G10 不开 PBVS(第一次录位置)
# ===========================================================================
def t_g10():
    reset_all()
    write_cfg(mk_cfg())
    gate_default()
    fake_reset()
    n0, GATE["calls"] = len(ROBOT.moves), 0
    out, s = start(pbvs=False)
    st = s.status()
    report("G10 不开 PBVS: 臂不动、Δ=0、立即就绪",
           st["state"] == "ready" and not s.busy and not s.pbvs
           and st["delta_mm"] is None and len(ROBOT.moves) == n0
           and GATE["calls"] == 0 and "不开 PBVS" in st["hint"]
           and s.thread is None, st["hint"])
    report("G10 不开 PBVS: 每行「实跑」= 原示教",
           st["run"]["B2_pick|L|0|1"] == [-436, -57, 6]
           and st["run"]["B3_transfer|R|0|0"] == [-360, 100, 160]
           and st["run"]["B4_place|R|1|0"] == [-400, -230, 250])
    r = goto(s, "B2_pick", "L", False, 1)
    report("G10 不开 PBVS: 到点走原示教关节",
           ROBOT.moves[-1][1] == [w["joints_deg"] for w in R_PTS["B2_pick"]],
           r)
    q2, ep2, info = flow_debug.adapt_record("armright", cur_q(), cur_ep())
    report("G10 不开 PBVS: 记录按原位姿",
           info["shifted"] is False and q2 == cur_q() and ep2 == cur_ep())
    reset_all()
    write_cfg(mk_cfg())
    gate_default()
    fake_reset()
    flow_debug.start("armright", ROBOT, Owner(), None)
    s = flow_debug.SESSIONS["armright"]
    wait_idle(s)
    report("G10 pbvs 缺省 = 按方案配置(右臂启用且有参考 → 带 PBVS)",
           s.pbvs and bool(s.loop._shifted_wps))


# ===========================================================================
# G11 带 PBVS 进调试但这一臂其实没得定标 / 经典流程 / 没记观察位
# ===========================================================================
def t_g11():
    for label, cfg, want in (
            ("没录参考", mk_cfg(right_ref=False), "未录参考"),
            ("PBVS 停用", mk_cfg(right_enabled=False), "已停用"),
            ("逐站对准模式", mk_cfg(mode="verify"), "没有启动 Δ")):
        reset_all()
        write_cfg(cfg)
        gate_default()
        fake_reset()
        n0, GATE["calls"] = len(ROBOT.moves), 0
        _, s = start(pbvs=True)
        st = s.status()
        report(f"G11 {label}: 不定标、臂不动、没 Δ, 并说明原因",
               st["state"] == "ready" and st["delta_mm"] is None
               and len(ROBOT.moves) == n0 and GATE["calls"] == 0
               and want in (st["hint"] or "")
               and flow_debug.expects_shift(flow_store.load_config(),
                                            "armright") is False,
               st["hint"])
    pts = dict(R_PTS)
    pts["B1_approach"] = [wp(-0.45, 0.16, 0.16, 11.0),
                          wp(-0.44, 0.25, 0.16, 10.0)]
    reset_all()
    write_cfg(mk_cfg(cutter=False, obs=False, pts=pts))
    gate_default()
    fake_reset()
    n0 = len(ROBOT.moves)
    _, s = start(pbvs=True)
    cur = cur_ep()
    exp = np.array([-0.44, 0.25, 0.16]) + np.array(GATE["d"]) / 1000.0
    report("G11 经典流程右臂: 先到 B1 末点(观察位)再测并定标",
           GATE["calls"] == 1 and ROBOT.moves[n0][1] == [
               w["joints_deg"] for w in pts["B1_approach"]]
           and np.allclose(cur["position"], exp)
           and bool(s.loop._shifted_wps), cur["position"])
    reset_all()
    write_cfg(mk_cfg(obs=False))
    gate_default()
    fake_reset()
    n0 = len(ROBOT.moves)
    _, s = start(pbvs=True)
    report("G11 裁剪方案没记观察位: 先就位 B2 点1(兼观察位)再定标",
           ROBOT.moves[n0][1] == [R_PTS["B2_pick"][0]["joints_deg"]]
           and GATE["calls"] == 1 and bool(s.loop._shifted_wps))


# ===========================================================================
# G12 左臂
# ===========================================================================
def t_g12():
    reset_all()
    write_cfg(mk_cfg())
    gate_default()
    fake_reset()
    n0 = len(ROBOT.moves)
    _, s = start("armleft", pbvs=True)
    st = s.status()
    report("G12 左臂 PBVS 停用且不共享(流水线3 现状): 没 Δ、臂不动、说明原因",
           st["state"] == "ready" and st["delta_mm"] is None
           and len(ROBOT.moves) == n0 and "未启用" in st["hint"]
           and st["can_adopt"] is False, st["hint"])
    r = flow_debug.goto("armleft", "A2_place", "L", False, 1)
    assert wait_idle(s)
    report("G12 左臂照样能逐点停(A2 两点)", ROBOT.moves[-1][0] == "armleft"
           and ROBOT.moves[-1][1] == [w["joints_deg"]
                                      for w in L_PTS["A2_place"]], r)
    reset_all()
    write_cfg(mk_cfg(share=True))
    gate_default()
    fake_reset()
    start("armright")
    n0 = len(ROBOT.moves)
    _, sl = start("armleft", pbvs=True)
    stl = sl.status()
    ok = (stl["delta_mm"] == [12.3, 45.6, -7.8] and stl["rot_deg"] == 8.0
          and stl["adopted"] is True and len(ROBOT.moves) == n0
          and stl["can_adopt"] is False)
    report("G12 勾了『左臂沿用右臂启动误差』: 左臂直接沿用右臂调试会话的 Δ"
           "(换算到左臂基座系: x 同号 y/z 取反), 臂不动", ok, stl["delta_mm"])
    got = sl.run_pose(flow_store.load_config(), "A1_transfer", "L", False, 0)
    rp, rq = fwd_ref(L_PTS["A1_transfer"][0]["end_pose"]["position"],
                     L_PTS["A1_transfer"][0]["end_pose"]["orientation"],
                     np.array([12.3, 45.6, -7.8]) / 1000.0, RY(-8.0),
                     [-0.503, -0.015, -0.228])
    report("G12 左臂平移关节表 = 同一刚体位移在左臂基座系的效果(独立参照)",
           np.allclose(got[0], rp, atol=1e-12)
           and close_enough(yaw_deg(got[1]), yaw_deg(rq), 1e-9))
    # 同一秒内重名的日志册会带 _1/_2 后缀, 通配要放宽(只认不带后缀的名字会时好时坏)
    ok = any('"startup_share"' in p.read_text(encoding="utf-8")
             for p in flow_runlog.LOG_ROOT.glob("run_*_debug_armleft*.jsonl"))
    report("G12 左臂日志册记了沿用事件", ok)
    start("armright")
    stl = sl.status()
    report("G12 右臂重新定标: 左臂沿用的会话随之失效并说明原因",
           stl["state"] == "closed" and "右臂重新开始调试" in stl["reason"],
           stl["reason"])
    reset_all()
    write_cfg(mk_cfg(share=True))
    gate_default()
    fake_reset()
    _, sl = start("armleft", pbvs=True)            # 右臂还没进调试
    stl = sl.status()
    okx = False
    try:
        flow_debug.adopt("armleft")
    except ValueError as e:
        okx = "先点右臂" in str(e)
    ok0 = (stl["state"] == "ready" and stl["delta_mm"] is None
           and "沿用右臂Δ" in (stl["hint"] or "") and okx)
    start("armright")
    ok1 = sl.status()["can_adopt"] is True
    flow_debug.adopt("armleft")
    stl = sl.status()
    report("G12 左臂先进、右臂后进: 等右臂定标后再点「沿用右臂Δ」",
           ok0 and ok1 and stl["delta_mm"] == [12.3, 45.6, -7.8]
           and stl["adopted"] is True and stl["can_adopt"] is False)
    ok = False
    try:
        flow_debug.adopt("armright")
    except ValueError as e:
        ok = "只有左臂" in str(e)
    reset_all()
    write_cfg(mk_cfg(share=True))
    gate_default()
    fake_reset()
    start("armright")
    start("armleft", pbvs=False)
    ok2 = False
    try:
        flow_debug.adopt("armleft")
    except ValueError as e:
        ok2 = "不开 PBVS" in str(e)
    report("G12 右臂不能「沿用」; 「不开 PBVS」进的调试也不能沿用(提示重新带 PBVS 进)",
           ok and ok2)


# ===========================================================================
# G13 调试动作在走时的互锁 / 软停 / 急停 / 退出 / 掉线
# ===========================================================================
def _raises(fn, exc) -> bool:
    try:
        fn()
        return False
    except exc:
        return True


def t_g13():
    reset_all()
    write_cfg(mk_cfg())
    gate_default()
    fake_reset()
    _, s = start()
    ROBOT.hold = threading.Event()
    n0 = len(ROBOT.moves)
    flow_debug.goto("armright", "B2_pick", "L", False, 1)     # 卡在移动里
    time.sleep(0.15)
    bare = flow.ArmLoop.__new__(flow.ArmLoop)
    ok = (s.busy and _raises(flow_debug.check_idle, flow_debug.DebugBusy)
          and _raises(lambda: flow_debug.goto("armright", "B2_pick", "L",
                                              False, 0),
                      flow_debug.DebugBusy)
          and _raises(lambda: flow_debug.adapt_record("armright", cur_q(),
                                                      cur_ep()),
                      flow_debug.DebugBusy)
          and _raises(lambda: flow_debug.start("armleft", ROBOT, Owner(),
                                               False),
                      flow_debug.DebugBusy)
          and flow_debug.inject_shift("armright", bare) is False)
    flow_debug.check_idle("armleft")            # 另一条臂的入口不受影响
    st = flow_debug.brief(flow_store.load_config())["sessions"]["armright"]
    report("G13 调试动作在走: 同臂到点/记录/试跑带Δ、另一臂开调试都被拒; 状态报 busy",
           ok and st["busy"] is True)
    st = flow_debug.stop("armright")
    ROBOT.hold.set()
    ROBOT.hold = None
    ok = wait_idle(s) and st["stopped"] == 1 and not s.closed \
        and s.status()["state"] == "ready" and len(ROBOT.moves) == n0 + 1
    report("G13 「停」= 软停: 当前这一段走完就停, 会话保留", ok, st)
    r = goto(s, "B2_pick", "L", False, 0)
    report("G13 软停之后再点「到这」照常能走(上一次的停不残留)",
           r["moved"] and ROBOT.moves[-1][1] == ej(s, "B2_pick", "L", False,
                                                   [0]), r)
    reset_all()
    cfg = mk_cfg()
    cfg["arms"]["armright"]["actions"]["B2_pick"]["linear"] = True
    write_cfg(cfg)
    gate_default()
    fake_reset()
    _, s = start()
    ROBOT.hold = threading.Event()
    n0 = len(ROBOT.moves)
    flow_debug.goto("armright", "B2_pick", "L", False, 1)
    time.sleep(0.15)
    flow_debug.stop("armright")
    ROBOT.hold.set()
    ROBOT.hold = None
    ok = (wait_idle(s) and len(ROBOT.moves) == n0 + 1
          and ROBOT.moves[-1][1] == ej(s, "B2_pick", "L", False, [0])
          and any("已停" in x for x in s.status()["lines"]))
    report("G13 直线动作多段: 「停」在下一个路点停下, 不继续走完", ok)
    ROBOT.hold = threading.Event()
    n0 = len(ROBOT.moves)
    flow_debug.goto("armright", "B2_pick", "L", False, 1)
    time.sleep(0.15)
    flow_debug.abort_all()                      # 急停
    ROBOT.hold.set()
    ROBOT.hold = None
    report("G13 急停(abort_all): 当前点走完不再往下走",
           wait_idle(s) and len(ROBOT.moves) == n0 + 1)
    ROBOT.hold = threading.Event()
    flow_debug.goto("armright", "B2_pick", "L", False, 0)
    time.sleep(0.15)
    flow_debug.exit("armright")
    ok = _raises(lambda: flow_debug.goto("armright", "B2_pick", "L", False, 1),
                 ValueError)
    # 动作还没走完: 这一会话仍算"在走" —— 马上重开调试/启动流水线都会被拒
    # (定标的第一下动作会跟还没走完的这一段撞)
    still = (_raises(flow_debug.check_idle, flow_debug.DebugBusy)
             and _raises(lambda: flow_debug.start("armright", ROBOT, Owner(),
                                                  False),
                         flow_debug.DebugBusy)
             and flow_debug.SESSIONS["armright"] is s)
    ROBOT.hold.set()
    ROBOT.hold = None
    th = s.thread
    if th is not None:
        th.join(5.0)
    gone = (flow_debug.SESSIONS["armright"] is None
            and not _raises(flow_debug.check_idle, flow_debug.DebugBusy))
    report("G13 动作在走时退出调试: 会话立即作废, 在走的那一段走完即收尾", ok and gone)
    report("G13 退出后动作没走完之前: 仍算在走(重开调试被拒), 走完才放开", still)
    flow_debug.start("armright", ROBOT, Owner(), False)
    s2 = flow_debug.SESSIONS["armright"]
    ROBOT.offline = True
    st = s2.status()
    flow_debug.goto("armright", "B2_pick", "L", False, 0)
    wait_idle(s2)
    st2 = s2.status()
    ROBOT.offline = False
    report("G13 读不到关节(臂掉线): 状态不出读数、到点失败有原因不崩",
           st["pose"] is None and st["at"] is None
           and "未连接" in (st2["error"] or "") and st2["state"] == "ready",
           st2["error"])


# ===========================================================================
# G15 开调试途中恰好有状态轮询打进来(12-22 12:55 真机: 左臂会话刚开就"自己退出")
# ===========================================================================
def t_g15():
    """真机经过: 会话进了会话表、指纹还没置的那几十毫秒(正在备份方案文件)里,被
    网页 1Hz 的状态轮询查到, 当场判成"配置变了"关掉。现在会话初始化完才进表。"""
    reset_all()
    write_cfg(mk_cfg())
    gate_default()
    fake_reset()
    seen = []
    orig = flow_debug.DebugSession._backup_scheme

    def spy(self):
        seen.append(any(x is self for x in flow_debug.SESSIONS.values()))
        #  ^ 正在建的这个会话, 在备份方案文件这一刻进没进会话表
        flow_debug.brief(flow_store.load_config())   # = 网页的状态轮询此刻打进来
        flow_debug.check_idle()
        return orig(self)

    flow_debug.DebugSession._backup_scheme = spy
    try:
        _, sl = start("armleft", pbvs=False)
        okl = (sl.status()["state"] == "ready"
               and flow_debug.SESSIONS["armleft"] is sl and not sl.closed)
        _, sr = start("armright", pbvs=True)
        okr = (sr.status()["state"] == "ready" and bool(sr.loop._shifted_wps)
               and flow_debug.SESSIONS["armright"] is sr and GATE["calls"] == 1)
    finally:
        flow_debug.DebugSession._backup_scheme = orig
    report("G15 开调试途中恰好有状态轮询打进来: 会话不被误判「配置变了」"
           "(不开 PBVS 的左臂 / 带 PBVS 的右臂)",
           seen == [False, False] and okl and okr
           and not flow_debug.LAST_EXIT,
           f"备份方案文件时本会话已在表里? {seen}")


# ===========================================================================
# G14 flow_store.overwrite_waypoint 保留 ●中点 / ⏱到点等待
# ===========================================================================
def t_g14():
    reset_all()
    write_cfg(mk_cfg())
    pose = {"position": [0.1, 0.2, 0.3], "orientation": list(IDQ)}
    flow_store.record_waypoint("armright", "B0_pre", [0.0] * 7, pose)
    flow_store.mark_center("armright", "B0_pre", 0, True)
    flow_store.set_waypoint_wait("armright", "B0_pre", 0, 1.5)
    wp_new = flow_store.overwrite_waypoint("armright", "B0_pre", 0, [1.0] * 7,
                                           pose, bin="L")
    st = flow_store.load_config()["arms"]["armright"]["actions"][
        "B0_pre"]["waypoints"][0]
    report("G14 覆盖路点只换位姿: ●中点 与 ⏱到点等待 原样保留",
           st.get("center") is True and st.get("wait_s") == 1.5
           and st["joints_deg"] == [1.0] * 7 and "updated" in st
           and wp_new is not None and "created" in st)


# ===========================================================================
# S 组: app.py 的端点与钩子(要 import app)
# ===========================================================================
class _Flow:
    running = False

    def __init__(self):
        self.started = []
        self.cameras = object()
        self.finder = object()

    def start(self, robot, **kw):
        self.started.append(kw)
        return {"ok": True}

    def abort(self, why="", alarm=False):
        pass

    def note(self, m):
        pass


class _Tour:
    active = False
    running = False
    arm_manual_blocked = False


def t_s(webapp):
    reset_all()
    write_cfg(mk_cfg())
    gate_default()
    fake_reset()
    keep = (webapp._FLOW, webapp._TOUR, webapp.STATE.robot,
            webapp._TEST_PLAY, webapp._cutter_preflight,
            webapp._PICK_PROVIDER, webapp.STATE.chassis_obj)
    F, T = _Flow(), _Tour()
    P = type("P", (), {"shutdown": lambda self: None})()
    webapp._FLOW, webapp._TOUR, webapp._PICK_PROVIDER = F, T, P
    webapp.STATE.robot = ROBOT
    webapp._cutter_preflight = lambda: {"ok": True, "notes": []}
    webapp.STATE.chassis_obj = None

    def is_409(fn):
        try:
            fn()
            return False, None
        except Exception as e:                       # noqa: BLE001
            return getattr(e, "status_code", None) == 409, e

    class _Ch:
        cur = None

        def get_current_action(self):
            return self.cur
    try:
        # 底盘有动作在进行: 不许开始调试 / 到点(定标锁存的 Δ 只在整机静止时成立)
        webapp.STATE.chassis_obj = _Ch()
        n0 = len(ROBOT.moves)
        _Ch.cur = {"action_id": 7}
        c1, e1 = is_409(lambda: webapp.flow_debug_start(
            webapp.FlowDbgStartBody(arm="armright", pbvs=False)))
        c2, e2 = is_409(lambda: webapp.flow_debug_goto(
            webapp.FlowDbgGotoBody(arm="armright", action="B2_pick", index=0)))
        _Ch.cur = None
        webapp.flow_debug_start(webapp.FlowDbgStartBody(arm="armright", pbvs=False))
        s0 = flow_debug.SESSIONS["armright"]
        flow_debug.exit("armright")
        report("S0 底盘有动作在进行: 开始调试/到点被拒(409), 不建会话; 底盘静止才放行",
               c1 and c2 and "底盘有动作" in str(e1) + str(e2)
               and s0 is not None and len(ROBOT.moves) == n0, (str(e1), str(e2)))
        # 底盘/升降/腰的运动入口(12-22 13:9x 第 2 版): 调试动作在走就拒(409)且不下发;
        # 空闲会话当场作废, 原因留给页面提示
        class _Ch:
            def __init__(self):
                self.calls = []

            def get_current_action(self):
                return None

            def move_to(self, *a, **k):
                self.calls.append("move_to")
                return 0

            def move_by(self, *a, **k):
                self.calls.append("move_by")
                return 0

        ch = _Ch()
        webapp.STATE.chassis_obj = ch
        body_calls = []
        for name in ("lift_move_velocity", "move_joint_waist_head"):
            setattr(ROBOT, name, (lambda n: (lambda *a, **k: body_calls.append(n)
                                             or {"ok": True}))(name))
        flow_debug.LAST_EXIT.clear()
        start("armleft", pbvs=False)
        asyncio.run(webapp.chassis_move_to(webapp.ChassisMoveToBody(x=1.0, y=2.0)))
        ok = (flow_debug.SESSIONS["armleft"] is None and ch.calls == ["move_to"]
              and "底盘移动" in flow_debug.LAST_EXIT["armleft"]["reason"])
        start("armleft", pbvs=False)
        asyncio.run(webapp.lift_velocity(webapp.LiftVelocityBody(direction=1)))
        ok = ok and flow_debug.SESSIONS["armleft"] is None \
            and "升降移动" in flow_debug.LAST_EXIT["armleft"]["reason"]
        start("armleft", pbvs=False)
        asyncio.run(webapp.waist_move(webapp.WaistBody(angle=5.0)))
        ok = (ok and flow_debug.SESSIONS["armleft"] is None
              and body_calls == ["lift_move_velocity", "move_joint_waist_head"]
              and "腰关节转动" in flow_debug.LAST_EXIT["armleft"]["reason"])   # 原因表每个臂只留最新一条
        report("S0b 经本网页动底盘/升降/腰: 空闲的调试会话当场作废并记原因", ok,
               flow_debug.LAST_EXIT.get("armleft"))
        _, s = start("armright", pbvs=True)
        ROBOT.hold = threading.Event()
        webapp.flow_debug_goto(webapp.FlowDbgGotoBody(
            arm="armright", action="B5_extra", index=0))
        time.sleep(0.15)
        ch.calls.clear()
        body_calls.clear()
        rej = []
        for name, fn in (
                ("底盘 move_to", lambda: asyncio.run(webapp.chassis_move_to(
                    webapp.ChassisMoveToBody(x=1.0, y=2.0)))),
                ("底盘摇杆", lambda: asyncio.run(webapp.chassis_joystick(
                    webapp.ChassisJoystickBody(direction=1)))),
                ("升降", lambda: asyncio.run(webapp.lift_velocity(
                    webapp.LiftVelocityBody(direction=1)))),
                ("腰", lambda: asyncio.run(webapp.waist_move(
                    webapp.WaistBody(angle=5.0))))):
            good, e = is_409(fn)
            if not good:
                rej.append((name, repr(e)))
        ROBOT.hold.set()
        ROBOT.hold = None
        wait_idle(s)
        report("S0c 调试动作在走: 底盘/升降/腰的指令被拒且不下发, 会话保留",
               not rej and not ch.calls and not body_calls
               and flow_debug.SESSIONS["armright"] is s, rej)
        reset_all()                       # 清掉 S0c 留下的右臂会话
        write_cfg(mk_cfg())
        gate_default()
        fake_reset()
        pl = webapp._flow_config_payload()
        report("S1 /api/flow/config 载荷带 debug 块(界面据此出路点行的「到这」)",
               "debug" in pl and pl["debug"]["expected"] == {
                   "armleft": False, "armright": True}
               and pl["debug"]["sessions"] == {})
        ok = False
        try:
            webapp.flow_debug_goto(webapp.FlowDbgGotoBody(
                arm="armright", action="B2_pick", index=0))
        except Exception as e:                           # noqa: BLE001
            ok = getattr(e, "status_code", None) == 400
        webapp.flow_debug_start(webapp.FlowDbgStartBody(arm="armright",
                                                        pbvs=True))
        s = flow_debug.SESSIONS["armright"]
        wait_idle(s)
        pl = webapp._flow_config_payload()
        st = webapp.flow_debug_status()
        report("S2 开始调试端点 + 状态端点: 就绪带 Δ; 没进调试点「到这」回 400",
               ok and pl["debug"]["sessions"]["armright"]["state"] == "ready"
               and pl["debug"]["sessions"]["armright"]["n_lists"] == 8
               and st["sessions"]["armright"]["delta_mm"] == [12.3, -45.6, 7.8])
        r = webapp.flow_debug_goto(webapp.FlowDbgGotoBody(
            arm="armright", action="B2_pick", bin="L", index=1))
        wait_idle(s)
        ok = (r["ok"] and r["moved"]
              and ROBOT.moves[-1][1] == ej(s, "B2_pick", "L", False, [0, 1]))
        ok2, _ = is_400(lambda: webapp.flow_debug_goto(webapp.FlowDbgGotoBody(
            arm="armright", action="B2_pick", index=1, level=2)))
        ok3, _ = is_400(lambda: webapp.flow_debug_goto(webapp.FlowDbgGotoBody(
            arm="armright", action="B2_pick", index=9)))
        report("S3 到点端点: 走平移后的关节; 沿用旧字段/越界的拦截", ok and ok2 and ok3)
        r = webapp.flow_action_play(webapp.FlowArmActionBody(
            arm="armright", action="B3_transfer"))
        webapp._TEST_PLAY["thread"].join(6.0)
        ok = (r["debug_shift"] is True
              and ROBOT.moves[-1][1] == ej(s, "B3_transfer", "L", False,
                                           [0, 1, 2]))
        webapp._TEST_PLAY = {}
        report("S4 调试中 ▶试跑: 走平移后的关节(其余不变)", ok, r)
        webapp.flow_debug_exit(webapp.FlowArmBody(arm="armright"))
        r = webapp.flow_action_play(webapp.FlowArmActionBody(
            arm="armright", action="B3_transfer"))
        webapp._TEST_PLAY["thread"].join(6.0)
        ok = (r["debug_shift"] is False
              and ROBOT.moves[-1][1] == [w["joints_deg"]
                                         for w in R_PTS["B3_transfer"]])
        webapp._TEST_PLAY = {}
        report("S4 退出调试后 ▶试跑: 回原示教关节(旧行为)", ok, r)
        # 调试动作在走: 会动臂的入口全部 409, 流水线不启动
        webapp.flow_debug_start(webapp.FlowDbgStartBody(arm="armright"))
        s = flow_debug.SESSIONS["armright"]
        wait_idle(s)
        ROBOT.hold = threading.Event()
        webapp.flow_debug_goto(webapp.FlowDbgGotoBody(
            arm="armright", action="B5_extra", index=0))
        time.sleep(0.15)
        jog = webapp.CartJogBody(arm="armright", axis="x", distance=0.01)
        rot = webapp.CartRotateBody(arm="armright", axis="rz", angle_deg=5.0)
        mv = webapp.CartMoveToBody(arm="armright", pos=[0, 0, 0.3],
                                   rpy=[0, 0, 0])
        jj = webapp.JointJogBody(arm="armright", joint=0, delta=1.0)
        al = webapp.FlowAlignBody(arm="armright", which="align")
        entry = {
            "▶试跑": lambda: webapp.flow_action_play(
                webapp.FlowArmActionBody(arm="armright",
                                         action="B2_pick")),
            "笛卡尔点动": lambda: asyncio.run(webapp.cartesian_jog(jog)),
            "笛卡尔旋转": lambda: asyncio.run(webapp.cartesian_rotate(rot)),
            "笛卡尔目标移动": lambda: asyncio.run(
                webapp.cartesian_move_to(mv)),
            "关节点动": lambda: asyncio.run(webapp.arm_joint_jog(jj)),
            "回观察位并测": lambda: asyncio.run(webapp.flow_align_goto(al)),
            "回观察位并修正": lambda: asyncio.run(webapp.flow_align_fix(al)),
            "一步到位": lambda: asyncio.run(webapp.pick_scan(
                webapp.PickScanBody(replay=True))),
            "本臂重新开始调试": lambda: webapp.flow_debug_start(
                webapp.FlowDbgStartBody(arm="armright")),
            "启动流水线": lambda: asyncio.run(webapp.flow_start(
                webapp.FlowStartBody(arms="cutter"))),
            "协作内启动流水线": lambda: webapp._tour_start_flow(2),
        }
        rejected = {}
        for name, fn in entry.items():
            try:
                fn()
                rejected[name] = "放行了"
            except Exception as e:                       # noqa: BLE001
                code = getattr(e, "status_code", None)
                if code != 409 and not (name == "协作内启动流水线"
                                        and type(e) is RuntimeError):
                    rejected[name] = repr(e)
        report("S5 调试动作在走: 试跑/点动/目标移动/对准/一步到位/重开调试/"
               "启动流水线/协作启动 全部被拒, 流水线没被启动",
               not rejected and F.started == [], rejected)
        st = webapp.flow_debug_stop(webapp.FlowArmBody(arm="armright"))
        ROBOT.hold.set()
        ROBOT.hold = None
        wait_idle(s)
        report("S5 停止端点: 软停后会话还在", st["stopped"] == 1
               and flow_debug.SESSIONS["armright"] is s)
        out = asyncio.run(webapp.flow_start(webapp.FlowStartBody(arms="cutter")))
        report("S6 空闲时启动流水线: 调试会话先清掉, 再启动",
               out == {"ok": True} and flow_debug.SESSIONS["armright"] is None
               and len(F.started) == 1 and F.started[0]["only"] == "cutter")
        start("armleft", pbvs=False)
        out = webapp._tour_start_flow(2)
        report("S6 协作里启动流水线同样先清会话", flow_debug.SESSIONS["armleft"]
               is None and len(F.started) == 2)
        ok, _ = is_400(lambda: webapp.flow_debug_adopt(
            webapp.FlowArmBody(arm="armleft")))
        report("S7 沿用端点: 没会话时回 400", ok)
        report("S8 急停端点里带上了调试会话的收尾",
               "flow_debug.abort_all()" in inspect.getsource(
                   webapp.arm_emergency_stop))
    finally:
        ROBOT.hold = None
        th = (webapp._TEST_PLAY or {}).get("thread")
        if th is not None:
            th.join(5.0)
        reset_all()
        (webapp._FLOW, webapp._TOUR, webapp.STATE.robot,
         webapp._TEST_PLAY, webapp._cutter_preflight,
         webapp._PICK_PROVIDER, webapp.STATE.chassis_obj) = keep


# ===========================================================================
# R1 网页同款常驻逆解: 流水线3 真实右臂路点 + 两次真实 Δ 的往返
# ===========================================================================
def _fk(real, q):
    out = real("armright", [float(v) for v in q], op="fk")
    return out["pos_m"], out["quat"]


def _rot_of(quat) -> float:
    """任意姿态四元数 -> 旋转角(度), 只用来比两个姿态差多少。"""
    R = flow.quat_to_R(*[float(v) for v in quat])
    return math.degrees(math.acos(max(-1.0, min(
        1.0, (float(np.trace(R)) - 1.0) / 2.0))))


def t_r1():
    flow.plan_cartesian_path = REAL_PLAN
    try:
        REAL_PLAN("armright", [0.0] * 7, op="fk")
    except RobotError as e:
        if getattr(e, "planner_unavailable", False):
            report("R1 (SKIP: 逆解环境不可用)", True)
            return
        raise
    reset_all()
    flow_store.set_active_flow("流水线3")
    raw = flow_store.load_config()
    ra = raw["arms"]["armright"]
    if not (ra.get("align") or {}).get("ref"):
        report("R1 (SKIP: 流水线3 右臂没有参考)", True)
        return
    pivot = np.asarray(ra["align"]["ref"]["p_base"], float)
    s = flow_debug.DebugSession("armright", None, Owner(), True)
    s.runner.cfg = raw
    axis = np.array([0.0, -1.0, 0.0])          # 两次实测都是绕 -Y
    K = np.array([[0.0, -axis[2], axis[1]], [axis[2], 0.0, -axis[0]],
                  [-axis[1], axis[0], 0.0]])
    # log_dj = 12-21 那次真实运行日志(logs/flow 的 startup_fix 事件)里 B2 点1 的
    # 定标关节变化: 离线定标必须复现它 —— 证明这里跑的与线上流水线是同一段计算
    for label, off_mm, deg, log_dj in (
            ("16:37", [29.04, 0.0, -38.64], 8.28, 20.85),
            ("15:53", [47.17, 0.0, -22.86], 9.55, 32.82)):
        th = math.radians(deg)
        dR = np.eye(3) + math.sin(th) * K + (1.0 - math.cos(th)) * K @ K
        off = np.array(off_mm) / 1000.0
        s._reset_shift()
        s.runner.cfg = raw
        s.loop._latch_startup_delta(adopt={          # 真实定标代码 + 真实逆解
            "off": off, "dR": dR, "dtheta": deg, "daxis": axis,
            "pivot": pivot, "src": "t"})
        table = s.loop._shifted_wps
        worst = (0.0, 0.0, 0.0)
        n = fails = 0
        rng = np.random.default_rng(20261222)
        for key, wps in table.items():
            for i, w in enumerate(wps):
                qs = np.array(w["joints_deg"], float)
                for amp in (0.0, 2.5, 2.5):          # 原地记录 + 微调两组
                    qc = qs + (rng.uniform(-amp, amp, 7) if amp else 0.0)
                    pos, quat = _fk(REAL_PLAN, qc)
                    n += 1
                    try:
                        sol, ep2, info = s.unshift_record(
                            qc, {"position": pos, "orientation": quat})
                    except ValueError:
                        fails += 1
                        continue
                    # 下次流水线定标: 新示教点按同一刚体运动再平移一次
                    p2, q2 = flow_debug._fwd_pose(
                        ep2["position"], ep2["orientation"], off, dR, pivot)
                    out = REAL_PLAN(
                        "armright", sol, op="target",
                        target_pos_m=[float(v) for v in p2],
                        target_rpy_deg=flow.quat_to_rpy_deg(q2),
                        cur_pos_m=ep2["position"],
                        cur_quat=ep2["orientation"])
                    qs2 = np.array(out["waypoints_deg"][-1], float)
                    pf, qf = _fk(REAL_PLAN, qs2)
                    res = (float(np.linalg.norm(
                        np.asarray(pf) - np.asarray(pos))) * 1000.0,
                        float(np.max(np.abs(qs2 - qc))),
                        abs(_rot_of(qf) - _rot_of(quat)))
                    worst = tuple(max(a, b) for a, b in zip(worst, res))
        dj = float(np.max(np.abs(np.array(
            table[("B2_pick", "L")][0]["joints_deg"])
            - np.array(ra["actions"]["B2_pick"]["waypoints"][0]["joints_deg"]))))
        # B2 点1 此后被重示教过就不比日志了(数会合法地变), 只作参考
        w0 = ra["actions"]["B2_pick"]["waypoints"][0]
        untouched = max(w0.get("created") or "",
                        w0.get("updated") or "") < "2026-12-21 16:37:00"
        report(f"R1 {label} 真实 Δ({off_mm}mm+{deg}°): 全部 {len(table)} 套真实路点"
               f" {n} 次扣 Δ 记录 → 下次定标回到记录位置; 定标关节变化复现线上日志",
               len(table) == 8 and fails == 0 and worst[0] <= 0.3
               and worst[1] <= flow_debug.RT_JOINT_DEG and worst[2] <= 0.05
               and (not untouched or abs(dj - log_dj) <= 0.02),
               f"位置差 ≤{worst[0]:.3f}mm 关节差 ≤{worst[1]:.2f}° "
               f"姿态差 ≤{worst[2]:.3f}°; 定标时 B2 点1 关节变化 {dj:.2f}°"
               f"(12-21 那次运行日志记的是 {log_dj}°"
               + ("" if untouched else "; 点位之后重示教过, 仅参考)"))
    flow.plan_cartesian_path = fake_plan


# ===========================================================================
# 改坏对照
# ===========================================================================
MUTANTS = {1: ("G5", "逆变换不做旋转"), 2: ("G3", "顺走规则"),
           3: ("G6", "回程校验"), 4: ("G4", "到点动作去真空/去等待"),
           5: ("G9", "整机位姿比对"), 6: ("G5", "记录不扣 Δ")}


def apply_mutant() -> bool:
    if not MUTANT:
        return True
    if MUTANT == 1:
        flow_debug._inv_pose = lambda pos, quat, off, dR, pivot: (
            np.asarray(pos, float) - off, [float(v) for v in quat])
    elif MUTANT == 2:
        flow_debug.DebugSession._at_in = lambda self, raw, a, b, low: None
    elif MUTANT == 3:
        flow_debug.RT_POS_MM = flow_debug.RT_ROT_DEG = \
            flow_debug.RT_JOINT_DEG = 1e9
    elif MUTANT == 4:
        flow_debug._strip = lambda raw, arm: __import__("copy").deepcopy(raw)
    elif MUTANT == 5:
        flow_debug._body_moved = lambda a, b: ""
    elif MUTANT == 6:
        flow_debug.DebugSession.unshift_record = lambda self, q, ep: (
            list(q), ep, {"shifted": True, "lowres": False})
    else:
        return False
    return True


def group(prefix, fn, *a):
    """跑一组用例。组内抛异常 = 这组失败并继续往下跑: 改坏对照要的是干净的
    结论(哪组抓到了),不是一个 traceback。"""
    try:
        return fn(*a)
    except Exception as e:                           # noqa: BLE001
        report(f"{prefix} (这组跑到一半出异常: {type(e).__name__}: "
               f"{str(e)[:140]})", False)
        return None


def main():
    if not apply_mutant():
        print(f"未知 DBG_MUTANT={MUTANT}")
        return 2
    webapp = None
    try:
        import app as webapp_mod                       # noqa: E402
        webapp = webapp_mod
    except Exception as e:                             # noqa: BLE001
        print(f"(SKIP 接口段: 导入 app 失败: {e})")
    try:
        t_g0()
        t_g1()
        s = group("G2", t_g2)
        if s is None:
            report("G3~G6 (SKIP: G2 没建起调试会话)", False)
        else:
            group("G3", t_g3, s)
            group("G4", t_g4, s)
            group("G5", t_g5, s)
            t_g6.webapp = webapp
            group("G6", t_g6, s)
        for name, fn in (("G7", t_g7), ("G8", t_g8), ("G9", t_g9),
                         ("G10", t_g10), ("G11", t_g11), ("G12", t_g12),
                         ("G13", t_g13), ("G14", t_g14), ("G15", t_g15)):
            group(name, fn)
        if webapp is not None:
            group("S", t_s, webapp)
        if not MUTANT:
            group("R1", t_r1)
    finally:
        reset_all()
        ROBOT.hold = None
        flow_store.FLOWS_DIR, flow_store.ACTIVE_MARK_PATH, flow_runlog.LOG_ROOT \
            = REAL
    failed = [n for n, ok in RESULTS if not ok]
    print(f"—— 共 {len(RESULTS)} 项, 失败 {len(failed)} 项"
          + (f": {failed}" if failed else ""))
    same = all(sha(REAL[0] / k) == v for k, v in sha_before.items())
    real_logs = REAL[2]
    leaked = (len(list(real_logs.glob("run_*debug_*")))
              - real_debug_logs_before) if real_logs.is_dir() else 0
    print(f"—— 真实方案文件指纹{'未变' if same else '变了!'}, "
          f"真实日志目录新增调试册 {leaked}")
    if MUTANT:
        want = MUTANTS[MUTANT][0]
        killed = any(n.startswith(want) and not ok for n, ok in RESULTS)
        print(f"—— 变异 {MUTANT}({MUTANTS[MUTANT][1]}): "
              f"{'已被杀死' if killed else '没被杀死!!'}")
        return 0 if (killed and same and not leaked) else 1
    return 0 if (not failed and same and not leaked) else 1


if __name__ == "__main__":
    sys.exit(main())
