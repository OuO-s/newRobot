#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""校准期间左臂限速并行(gate.left_cal_speed_pct,2026-12-15)离线回归。

右臂启动PBVS 进行期间左臂不再干等: 限速并行回 A1/扫描/吸取;升降台与"沿用
右臂启动误差"推迟到吸完第①摞之后;校准前吸不到则沿用后回校准好的 A1 重吸
一次。配套: 启动前预检确认升降在最高点 → 流水线轮首的"启动回零"免掉。

用**真实的** FlowRunner / ArmLoop(生效判据、限速入口、相位、循环汇总、挂起点
都是真代码),碰硬件的原语(机构/臂/相机)换成按时间记账的桩;IK/FK 用"末端
位置=关节前三维"的假模型。不连机器人/相机/Jetson;配置存储指向临时副本
(真实 flow_data 只读,收尾核指纹)。
用法: /usr/bin/python3 -I tests/test_cal_parallel.py"""
import hashlib
import json
import math
import shutil
import site
import sys
import tempfile
import threading
import time
import traceback
from pathlib import Path

sys.path.append(site.getusersitepackages())     # -I 隔离模式下补回依赖目录
WEB = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(WEB))

import numpy as np                              # noqa: E402

import cutter_client as cc                      # noqa: E402
import flow                                     # noqa: E402
import flow_runlog                             # noqa: E402
import flow_store                              # noqa: E402

RESULTS = []


def report(name, ok, info=""):
    RESULTS.append((name, bool(ok)))
    print(f"[{'PASS' if ok else 'FAIL'}] {name}  {info}", flush=True)


# ---------- 配置存储指向临时副本 ----------
tmp = Path(tempfile.mkdtemp(prefix="flowcalpar_"))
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

# 全局速度固定 100(真实 speed_data 里用户随时会改)
flow.speed_store.get_speed = lambda arm: 100


# ---------- IK/FK 假模型: 末端位置 = 关节前三维 ----------
def fake_plan(arm, q_deg, *, op, timeout=20.0, **params):
    if op == "fk":
        return {"ok": True, "pos_m": [float(v) for v in q_deg[:3]],
                "quat": [0.0, 0.0, 0.0, 1.0]}
    if op == "target":
        t = [float(v) for v in params["target_pos_m"]]
        return {"ok": True, "waypoints_deg": [[t[0], t[1], t[2], 0.0, 0.0, 0.0, 0.0]]}
    raise AssertionError(f"意外 op={op}")


flow.plan_cartesian_path = fake_plan


def wp(x, y, z):
    return {"joints_deg": [x, y, z, 0.0, 0.0, 0.0, 0.0],
            "end_pose": {"position": [x, y, z],
                         "orientation": [0.0, 0.0, 0.0, 1.0]}}


L_PTS = {"A1_transfer": [wp(-0.41, 0.07, 0.32)],
         "A2_place": [wp(-0.42, -0.17, 0.32), wp(-0.42, -0.17, 0.22)]}
R_PTS = {"B0_pre": [], "B1_approach": [], "B2_pick": [wp(-0.43, -0.18, 0.0)],
         "B3_transfer": [wp(-0.43, -0.19, 0.015)],
         "B4_place": [wp(-0.42, -0.03, 0.28)], "B5_extra": []}
D_MM = (12.3, -45.6, 7.8)                       # 右臂实测 Δ(有正有负)
MOVE = {"reanchor_min_mm": 0.5, "joint_tol_deg": 1.5, "move_timeout_s": 60.0,
        "xy_res_tol_mm": 8.0, "z_res_tol_mm": 5.0,
        "place_xy_tol_mm": 2.5, "place_z_tol_mm": 3.0}


def mk_cfg(par=0, share=False, wait=False, mode="startup", pbvs=True,
           b2=True, has_ref=True):
    def acts(pts):
        return {n: {"title": n, "waypoints": [dict(w) for w in ws],
                    "speed": None, "vacuum": None,
                    "bins": {"split": 0, "tail": []}}
                for n, ws in pts.items()}
    rpts = dict(R_PTS)
    if not b2:
        rpts["B2_pick"] = []
    return {
        "gate": {"mode": mode, "rot_min_deg": 0.5, "share_startup": share,
                 "left_wait_cal": wait, "left_cal_speed_pct": par},
        "move": dict(MOVE),
        "cutter": {"enabled": True, "sim": True},
        "safety": {"center_serialize": False},
        "arms": {
            "armleft": {"actions": acts(L_PTS)},
            "armright": {
                "actions": acts(rpts),
                "bins": {"enabled": False, "rounds_per": 1, "only": "auto"},
                "align": {"enabled": pbvs,
                          "ref": ({"p_base": [0, 0, 0],
                                   "R_marker_base": np.eye(3).tolist()}
                                  if has_ref else None),
                          "obs_pose": {"joints_deg": [1, 2, 3, 0, 0, 0, 0]}}},
        },
    }


class _RL:
    def __init__(self):
        self.events, self.lines = [], []

    def event(self, *a, **kw):
        self.events.append((tuple(a), kw))

    def line(self, s):
        self.lines.append(s)

    def of(self, kind):
        return [kw for a, kw in self.events if a and a[0] == kind]


class _Cut:
    """裁剪机构替身: 每个会动的机构步记(名字, 时刻)。"""

    def __init__(self, calls):
        self._c = calls
        self.sim = True

    def lift_home_top(self, abort_cb=None):
        self._c.append(("cut:home", time.monotonic()))

    def lift_middle(self, abort_cb=None):
        self._c.append(("cut:mid", time.monotonic()))

    def begin_push_cycle(self, d, abort_cb=None):
        self._c.append((f"cut:push:{d}", time.monotonic()))
        return "tok"

    def wait(self, tok, abort_cb=None):
        self._c.append(("cut:wait", time.monotonic()))


class _HoldStop(Exception):
    """桩 hold: 记下挂起参数后用它打断臂线程(真实 hold 会一直阻塞)。"""


def latched_right(rn, latched=True):
    """右臂循环: 可选按"闸门实测"定标(Δ=D_MM)。startup_done 不置位,由用例控制。"""
    lo = flow.ArmLoop(rn, "armright")
    lo.say = lambda s: None
    if latched:
        lo._startup_meas_d = np.array(D_MM) / 1000.0
        lo._latch_startup_delta()
    rn.arms["armright"] = lo
    return lo


def arm_seq(calls):
    """只留臂的事件序列(去掉并行的机构步与真空指令)。"""
    return [x for x in seq(calls) if not x.startswith(("cut:", "vac:"))]


def t_of(calls, name):
    """calls 里第一条该事件的时刻: 机构步/真空按名字,回放按 play:<动作名>。"""
    for c in calls:
        key = (f"play:{c[1]}" if c[0] == "play"
               else f"pick#{c[1]}" if c[0] == "pick" else c[0])
        if key == name:
            return c[-1]
    return None


def shifted_keys(loop):
    return frozenset(loop._shifted_wps) if loop._shifted_wps else None


def mk_env(par=0, share=False, wait=False, fail_picks=0, **kw):
    """真实 FlowRunner + 真实左/右 ArmLoop; 机构/臂回放/吸取是记时间戳的桩;
    机构后台线程真起线程(升降台要等右臂校准,同步跑会卡死)。"""
    calls, threads = [], []
    rn = flow.FlowRunner()
    rn.cfg = mk_cfg(par=par, share=share, wait=wait, **kw)
    rn.robot = object()
    rn.cutter = _Cut(calls)
    rn.handoff.fixture = "EMPTY"
    rn.runlog = _RL()
    rn.arms = {}
    rn.holds = []
    rn.vacuum = lambda arm, ev, *a, **k: calls.append((f"vac:{ev}", time.monotonic()))

    def _hold(arm, **k):
        rn.holds.append(k)
        raise _HoldStop()

    def _hmc(arm, bag=None, aim=None, reason=""):
        rn.holds.append({"key": "bag_unreachable", "reason": reason})
        raise _HoldStop()

    rn.hold, rn.hold_for_manual_check = _hold, _hmc
    lft = flow.ArmLoop(rn, "armleft")
    lft.single_shot, lft.max_cycles = True, 1
    lft._gate_or_skip = lambda *a, **k: None
    lft._cutter_aborted = lambda fn, *a, abort_cb=None: fn(*a)

    def _spawn(fn, name):
        t = threading.Thread(target=fn, daemon=True, name=name)
        threads.append(t)
        t.start()

    lft._spawn = _spawn
    lft.play_action = lambda name, **kw: calls.append(
        ("play", name, shifted_keys(lft), time.monotonic()))
    n_pick = [0]

    def _scan(from_current=False):
        n_pick[0] += 1
        calls.append(("pick", n_pick[0], time.monotonic()))
        if n_pick[0] <= fail_picks:      # 走真实 _scan_or_hold → _hold_no_target
            lft._scan_or_hold({}, from_current, rescan=False)

    lft.scan_and_pick = _scan
    lft._scan_for_pick = lambda pcfg, from_current, rescan=False: []
    rn.arms["armleft"] = lft
    return rn, lft, calls, threads


def run_bg(fn):
    box = {}

    def _go():
        try:
            fn()
        except BaseException as e:                               # noqa: BLE001
            box["err"] = type(e).__name__

    th = threading.Thread(target=_go, daemon=True)
    th.start()
    return th, box


def wait_until(pred, timeout=4.0):
    t0 = time.monotonic()
    while time.monotonic() - t0 < timeout:
        if pred():
            return True
        time.sleep(0.01)
    return bool(pred())


def join_all(threads, timeout=5.0):
    for t in threads:
        t.join(timeout)
    return all(not t.is_alive() for t in threads)


def seq(calls):
    """只留事件名的序列(play 带动作名),去掉时刻。"""
    out = []
    for c in calls:
        if c[0] == "play":
            out.append(f"play:{c[1]}")
        elif c[0] == "pick":
            out.append(f"pick#{c[1]}")
        else:
            out.append(c[0])
    return out


# ================= S 存储 =================
orig_active = flow_store.active_flow()
flow_store.set_active_flow(flow_store.create_flow("__calpar_s__"))
_ok = flow_store.DEFAULTS["gate"].get("left_cal_speed_pct") == 0
_ok = _ok and flow_store.load_config()["gate"]["left_cal_speed_pct"] == 0
flow_store.update_config({"gate": {"left_cal_speed_pct": 30}})
_ok = _ok and flow_store.load_config()["gate"]["left_cal_speed_pct"] == 30
flow_store.update_config({"gate": {"mode": "startup", "ignore_y": True}})   # 不带该键不清掉
_ok = _ok and flow_store.load_config()["gate"]["left_cal_speed_pct"] == 30
_cl = [flow_store.update_config({"gate": {"left_cal_speed_pct": v}})["gate"]
       ["left_cal_speed_pct"] for v in (150, -5, None, "", "45", 30.7, True, 0)]
_s1 = hashlib.sha256(flow_store.active_path().read_bytes()).hexdigest()
_rej = None
try:
    flow_store.update_config({"gate": {"left_cal_speed_pct": "abc"}})
except ValueError as e:
    _rej = str(e)
_s2 = hashlib.sha256(flow_store.active_path().read_bytes()).hexdigest()
report("S1 存储: 默认 0=关;30 可存可读;其他更新不清掉;钳位 0~100、空值当关;"
       "'abc' 被拒且不落盘",
       _ok and _cl == [100, 0, 0, 0, 45, 30, 1, 0] and _rej and _s1 == _s2,
       f"钳位结果 {_cl}; 拒绝原因: {_rej}")
flow_store.set_active_flow(orig_active)
flow_store.delete_flow("__calpar_s__")

# ================= C 生效判据(真实 FlowRunner.cal_source / cal_speed_cap) =================
rn = flow.FlowRunner()
rn.cfg, rn.arms = mk_cfg(), {}
_ok = (rn._cal_par_pct() == 0 and rn.cal_source() is None
       and rn.cal_speed_cap("armleft") is None)
rn.cfg = mk_cfg(par=30)
rgt = latched_right(rn, latched=False)
_ok = _ok and rn.cal_source() is rgt and rn.cal_speed_cap("armleft") == 30
_ok = _ok and rn.cal_speed_cap("armright") is None      # 只限左臂
rgt.startup_done.set()                                  # 右臂收尾 → 解除
_ok = _ok and rn.cal_speed_cap("armleft") is None
report("C1 默认关: 不限速;开了: 右臂没收尾时左臂上限 30、右臂不限;"
       "右臂 startup_done 一置位即解除", _ok)

_bad = []
for tag, kw, right in (
        ("left_wait_cal 优先", dict(par=30, wait=True), True),
        ("模式非 startup", dict(par=30, mode="verify"), True),
        ("右臂 PBVS 停用", dict(par=30, pbvs=False), True),
        ("右臂无参考", dict(par=30, has_ref=False), True),
        ("右臂 B2_pick 无路点", dict(par=30, b2=False), True),
        ("右臂没在跑(单臂左测)", dict(par=30), False)):
    r = flow.FlowRunner()
    r.cfg, r.arms = mk_cfg(**kw), {}
    if right:
        latched_right(r, latched=False)
    _bad.append((tag, r.cal_source() is None and r.cal_speed_cap("armleft") is None))
r = flow.FlowRunner()                                    # 壳对象没有回执事件
r.cfg, r.arms = mk_cfg(par=30), {}
r.arms["armright"] = object()
_bad.append(("右臂壳无 startup_done", r.cal_source() is None))
report("C2 不生效的六种情形都不限速(与旧行为一致): "
       + "; ".join(t for t, _ in _bad), all(o for _, o in _bad),
       str([t for t, o in _bad if not o]))

r = flow.FlowRunner()
r.cfg, r.arms = mk_cfg(par=250), {}
_ok = r._cal_par_pct() == 100
r.cfg = mk_cfg(par=1)
_ok = _ok and r._cal_par_pct() == 1
r.cfg = {"gate": None}                                   # cfg 极简桩也不炸
_ok = _ok and r._cal_par_pct() == 0
report("C3 上限钳位 1~100;配置残缺按 0", _ok)

# ================= V 限速入口: 真实 play_action / move_target 下发的速度 =================
def speed_env(par=30, done=False, stub_runner=False):
    segs = []
    state = {"pos": [0.0, 0.0, 0.0], "q": [0.0] * 7}

    class _R:
        def move_robotarm_traj(self, arm, traj, block, timeout, speed, **kw):
            segs.append((arm, speed))
            state["q"] = [float(v) for v in traj[-1]]
            state["pos"] = list(state["q"][:3])

    if not stub_runner:
        rn = flow.FlowRunner()
        rn.cfg, rn.arms = mk_cfg(par=par), {}
    else:
        class _H:
            center_enabled = False
            center_owner = None

            def enter_center(self, *a, **k):
                pass

            def exit_center(self, *a, **k):
                pass

            def wait_center_free(self, *a, **k):
                pass

        class _SR:                                     # 老测试替身: 没有 cal_* 方法
            def __init__(self):
                self.cfg, self.arms = mk_cfg(par=par), {}
                self.abort_event = threading.Event()
                self.runlog = _RL()
                self.handoff = _H()

            def _step_gate(self, arm):
                pass

        rn = _SR()
    rn.robot = _R()
    if not hasattr(rn, "runlog") or not isinstance(rn.runlog, _RL):
        rn.runlog = _RL()
    lo = flow.ArmLoop(rn, "armleft")
    lo.end_pose = lambda: {"position": list(state["pos"]),
                           "orientation": [0.0, 0.0, 0.0, 1.0]}
    lo.q_deg = lambda: list(state["q"])
    rn.arms["armleft"] = lo
    if not stub_runner:
        rgt = latched_right(rn, latched=False)
        if done:
            rgt.startup_done.set()
    return rn, lo, segs


rn, lo, segs = speed_env(par=30)
rn.cfg["arms"]["armleft"]["actions"]["A1_transfer"]["speed"] = 50   # 动作级覆盖也要被钳
lo.play_action("A1_transfer")
lo.move_target([-0.30, 0.0, 0.30], [0, 0, 0], "t1")
lo.move_target([-0.30, 0.0, 0.31], [0, 0, 0], "t2", speed=20)
_in = list(segs)
_notes_in = [s for s in rn.runlog.lines if "校准期间左臂限速" in s]
lo._traj([wp(1, 2, 3)], lo._cal_speed(100), "t3")           # 关节回放同入口
rgt = rn.arms["armright"]
rgt.startup_done.set()
lo.play_action("A1_transfer")
lo.move_target([-0.30, 0.0, 0.32], [0, 0, 0], "t4")
_after = list(segs[len(_in) + 1:])
report("V1 右臂校准中: 关节回放/笛卡尔段/动作级覆盖 全部钳到 min(原速,30);"
       "提示只出一次;右臂收尾后下一段起恢复 100 并提示一次",
       _in == [("armleft", 30), ("armleft", 30), ("armleft", 20)]
       and segs[len(_in)] == ("armleft", 30)
       and _after == [("armleft", 50), ("armleft", 100)]     # 动作级覆盖 50 原样恢复
       and len(_notes_in) == 1
       and sum("恢复原速" in s for s in rn.runlog.lines) == 1,
       f"校准中 {_in} + {segs[len(_in)]}; 收尾后 {_after}")

rn, lo, segs = speed_env(par=30, done=True)
lo.play_action("A1_transfer")
lo.move_target([-0.30, 0.0, 0.30], [0, 0, 0], "t1")
report("V2 右臂早已收尾才轮到左臂: 全程原速,不出任何限速/恢复提示",
       segs == [("armleft", 100), ("armleft", 100)]
       and not any("限速" in s or "恢复原速" in s for s in rn.runlog.lines),
       f"{segs}")

rn, lo, segs = speed_env(par=0)
lo.play_action("A1_transfer")
lo.move_target([-0.30, 0.0, 0.30], [0, 0, 0], "t1")
report("V3 没开(0): 右臂没收尾也不限速(旧行为)", segs == [("armleft", 100)] * 2,
       str(segs))

rn, lo, segs = speed_env(par=30, stub_runner=True)
lo.say = lambda s: None
lo.play_action("A1_transfer")
lo.move_target([-0.30, 0.0, 0.30], [0, 0, 0], "t1")
report("V4 老测试替身 runner(没有 cal_speed_cap): 不报错、不限速", segs == [("armleft", 100)] * 2,
       str(segs))

# ================= L 左臂裁剪循环: 时序 =================
def run_left(rn, lft):
    return run_bg(lft._loop_left_cutter)


# ---- L0 没开(默认): 与改动前逐位一致 ----
rn, lft, calls, threads = mk_env(par=0)
latched_right(rn, latched=False)                  # 右臂"正在校准"(回执未置位)
th, box = run_left(rn, lft)
done = wait_until(lambda: not th.is_alive(), 6.0) and "err" not in box
_ok = (done and lft.cycles == 1 and not rn.arms["armright"].startup_done.is_set()
       and seq(calls)[:5] == ["cut:home", "cut:mid", "play:A1_transfer", "pick#1",
                              "play:A2_place"]
       and not any("限速" in s for s in rn.runlog.lines)
       and "wait_pbvs_share" not in [p for p, _ in lft.last_cycle_rec["phases"]])
join_all(threads)
report("L0 没开(默认 0): 右臂校准中左臂照常立即开跑、不限速、轮首回零照发"
       "(零行为变化)", _ok, f"{seq(calls)[:6]} err={box.get('err')}")

rn, lft, calls, threads = mk_env(par=0, share=True)
rgt = latched_right(rn)                            # 已定标但还没收尾
th, box = run_left(rn, lft)
blocked = (wait_until(lambda: lft.phase == "wait_pbvs_share", 2.0)
           and "play:A1_transfer" not in seq(calls) and "cut:home" in seq(calls))
rgt.startup_done.set()
done = wait_until(lambda: not th.is_alive(), 6.0) and "err" not in box
plays = [c for c in calls if c[0] == "play"]
join_all(threads)
report("L0b 没开 + 沿用右臂启动误差: 仍在 A1 之前等右臂量完,首个 A1 就带 Δ"
       "(与改动前一致)",
       blocked and done and plays and all(p[2] for p in plays)
       and seq(calls)[:2] == ["cut:home", "cut:mid"],
       f"轮首被挡={blocked}; 首个 A1 带 Δ={bool(plays and plays[0][2])}")

# ---- L1 开了 + 没勾沿用: 左臂全程不等右臂;升降台等校准收尾 ----
rn, lft, calls, threads = mk_env(par=30)
rgt = latched_right(rn, latched=False)
th, box = run_left(rn, lft)
reached = wait_until(lambda: "play:A2_place" in seq(calls), 4.0)
t_set = time.monotonic()
mid_before = "cut:mid" in seq(calls)
rgt.startup_done.set()
done = wait_until(lambda: not th.is_alive(), 8.0) and "err" not in box
join_all(threads)
t_mid = t_of(calls, "cut:mid")
t_a2 = t_of(calls, "play:A2_place")
report("L1 开了·没勾沿用: 右臂校准中左臂已走完 A1→吸→A2(一步没等);"
       "升降台等右臂收尾后才降",
       reached and not mid_before and done and t_mid is not None
       and t_mid >= t_set and t_a2 < t_set
       and seq(calls)[:4] == ["cut:home", "play:A1_transfer", "pick#1", "play:A2_place"]
       and lft._shifted_wps is None
       and not any("校准期间左臂限速:" in s for s in rn.runlog.lines)  # 回放是桩,不出限速提示
       and any("升降台等右臂启动PBVS 校准收尾再降到中间点" in s for s in rn.runlog.lines),
       f"前几步 {seq(calls)[:5]}; 升降早于收尾={mid_before}")

# ---- L2 开了 + 勾沿用 + 右臂定标: 第①摞从不带 Δ 的 A1 吸,A2 前才等并沿用 ----
rn, lft, calls, threads = mk_env(par=30, share=True)
rgt = latched_right(rn)
th, box = run_left(rn, lft)
picked = wait_until(lambda: "pick#1" in seq(calls), 4.0)
wait_until(lambda: lft.phase == "wait_pbvs_share", 2.0)
blocked = (th.is_alive() and "err" not in box
           and "play:A2_place" not in seq(calls)
           and "cut:mid" not in seq(calls))
time.sleep(0.45)                                    # 右臂校准还要一会儿
t_set = time.monotonic()
rgt.startup_done.set()
done = wait_until(lambda: not th.is_alive(), 8.0) and "err" not in box
join_all(threads)
plays = [c for c in calls if c[0] == "play"]
_sh = rn.runlog.of("startup_share")
_ph = [p for p, _ in lft.last_cycle_rec["phases"]] if lft.last_cycle_rec else []
report("L2a 开了+沿用+右臂已定标: 第①摞从不带 Δ 的 A1 吸(校准中就开跑);"
       "吸完停在『去 A2 之前』等右臂收尾",
       picked and blocked and plays and plays[0][1] == "A1_transfer"
       and plays[0][2] is None, f"首个 A1 带 Δ={bool(plays and plays[0][2])}; "
       f"被挡={blocked}")
report("L2b 右臂收尾后: 等待处沿用 Δ,A2 带校准去放;第②摞的 A1/A2 也带 Δ;"
       "等待相位 wait_pbvs_share 记在吸第①摞之后、A2 之前;升降台收尾后才降",
       done and len(_sh) == 1 and _sh[0]["result"] == "adopted"
       and _sh[0]["waited_s"] >= 0.3
       and [p[1] for p in plays] == ["A1_transfer", "A2_place", "A2_place",
                                     "A1_transfer", "A2_place", "A2_place"]
       and all(p[2] for p in plays[1:])
       and plays[1][2] == frozenset({("A1_transfer", "L"), ("A2_place", "L")})
       and "wait_pbvs_share" in _ph
       and t_of(calls, "pick#1") < t_of(calls, "play:A2_place") < t_set + 9.9
       and t_of(calls, "play:A2_place") >= t_set,
       f"等待 {_sh[0]['waited_s'] if _sh else '-'}s; 相位 {_ph}")
t_mid = t_of(calls, "cut:mid")
report("L2c 升降台在右臂收尾之后才降(机构动作不抢在测码期间)",
       t_mid is not None and t_mid >= t_set,
       f"升降 @{round((t_mid or 0) - t_set, 2)}s(相对右臂收尾)")

# ---- L3 右臂早已收尾: 去 A2 前零等待、不进等待相位 ----
rn, lft, calls, threads = mk_env(par=30, share=True)
rgt = latched_right(rn)
rgt.startup_done.set()
th, box = run_left(rn, lft)
done = wait_until(lambda: not th.is_alive(), 8.0) and "err" not in box
join_all(threads)
plays = [c for c in calls if c[0] == "play"]
_sh = rn.runlog.of("startup_share")
_ph = [p for p, _ in lft.last_cycle_rec["phases"]]
report("L3 右臂早已收尾: 第①摞仍从未带 Δ 的 A1 吸;去 A2 前直接沿用(零等待、"
       "不进等待相位、不出『请勿按停止』);A2 带 Δ",
       done and len(_sh) == 1 and _sh[0]["result"] == "adopted"
       and _sh[0]["waited_s"] < 0.1 and "wait_pbvs_share" not in _ph
       and plays[0][2] is None and all(p[2] for p in plays[1:])
       and not any("请勿按停止" in s for s in rn.runlog.lines),
       f"沿用等待 {_sh[0]['waited_s'] if _sh else '-'}s; 相位 {_ph[:6]}")

# ---- L4 勾沿用但右臂没定标: 无 Δ 可沿用,A2 按示教位 ----
rn, lft, calls, threads = mk_env(par=30, share=True)
rgt = latched_right(rn, latched=False)
rgt.startup_done.set()
th, box = run_left(rn, lft)
done = wait_until(lambda: not th.is_alive(), 8.0) and "err" not in box
join_all(threads)
plays = [c for c in calls if c[0] == "play"]
_sh = rn.runlog.of("startup_share")
report("L4 勾沿用但右臂没定标: 左臂无 Δ 可沿用,全程按示教回放,不卡死",
       done and all(p[2] is None for p in plays) and lft._shifted_wps is None
       and len(_sh) == 1 and _sh[0]["result"] == "none",
       f"{seq(calls)[:6]}")

# ---- L5 启动回零: 预检确认在最高点 → 免掉 ----
rn, lft, calls, threads = mk_env(par=30, share=True)
latched_right(rn, latched=False).startup_done.set()
rn.lift_home_confirmed = True
th, box = run_left(rn, lft)
done = wait_until(lambda: not th.is_alive(), 8.0) and "err" not in box
join_all(threads)
_home = [s for s in rn._cut_steps if s["step"] == "lift_home"]
report("L5a 预检已确认升降在最高点: 轮首不再发回零指令,账本仍记一条 0ms 的"
       " lift_home(报告/轮次取数不受影响)",
       done and "cut:home" not in seq(calls) and len(_home) == 1
       and _home[0]["ok"] and _home[0]["dur"] < 0.05
       and any("预检已确认升降在最高点" in s for s in rn.runlog.lines),
       f"{seq(calls)[:3]}; 账本 {_home}")
rn, lft, calls, threads = mk_env(par=0)
latched_right(rn, latched=False).startup_done.set()   # 没有预检确认(默认 False)
th, box = run_left(rn, lft)
done = wait_until(lambda: not th.is_alive(), 8.0) and "err" not in box
join_all(threads)
report("L5b 没经过预检确认(默认): 轮首照常发回零指令",
       done and "cut:home" in seq(calls), str(seq(calls)[:3]))

# ---- L6 校准前吸不到(没检到袋): 等校准、沿用后回校准好的 A1 重吸 ----
rn, lft, calls, threads = mk_env(par=30, share=True, fail_picks=1)
rgt = latched_right(rn)
th, box = run_left(rn, lft)
wait_until(lambda: len([c for c in calls if c[0] == "pick"]) >= 1, 4.0)
wait_until(lambda: lft.phase == "wait_pbvs_share", 2.0)
blocked = (th.is_alive() and "err" not in box and rn.holds == []
           and "play:A2_place" not in seq(calls))
time.sleep(0.35)
rgt.startup_done.set()
done = wait_until(lambda: not th.is_alive(), 8.0) and "err" not in box
join_all(threads)
plays = [c for c in calls if c[0] == "play"]
report("L6a 没检到袋: 不挂起不报警,停在『等校准』相位;右臂收尾后沿用 Δ、"
       "回校准好的 A1 重吸成功,再去 A2 放",
       blocked and done and rn.holds == [] and lft.cycles == 1
       and arm_seq(calls) == ["play:A1_transfer", "pick#1", "play:A1_transfer",
                              "pick#2", "play:A2_place", "play:A2_place",
                              "play:A1_transfer", "pick#3", "play:A2_place",
                              "play:A2_place"]
       and [p[1] for p in plays[:3]] == ["A1_transfer", "A1_transfer", "A2_place"]
       and plays[0][2] is None and all(p[2] for p in plays[1:])
       and len(rn.runlog.of("startup_share")) == 1
       and rn.runlog.of("startup_share")[0]["result"] == "adopted"
       and rn.runlog.of("startup_share")[0]["waited_s"] >= 0.3
       and any("校准前吸取未成" in s for s in rn.runlog.lines)
       and "wait_pbvs_share" in [p for p, _ in lft.last_cycle_rec["phases"]],
       f"{arm_seq(calls)}; 挂起 {rn.holds}")

# ---- L7 吸不到但无 Δ 可沿用: 回原流程重试,仍吸不到就照常挂起 ----
for tag, share, latched in (("没勾沿用", False, True),
                             ("右臂没定标", True, False)):
    rn, lft, calls, threads = mk_env(par=30, share=share, fail_picks=3)
    rgt = latched_right(rn, latched=latched)
    rgt.startup_done.set()                         # 校准已收尾: 折返处零等待
    th, box = run_left(rn, lft)
    wait_until(lambda: not th.is_alive(), 8.0)
    join_all(threads)
    report(f"L7 吸不到·{tag}: 回原流程再试一次,仍吸不到 → 照常挂起"
           "(pick_no_target),不去 A2",
           not th.is_alive() and box.get("err") == "_HoldStop"
           and len(rn.holds) == 1 and rn.holds[0].get("code") == "pick_no_target"
           and "play:A2_place" not in seq(calls)
           and len([c for c in calls if c[0] == "pick"]) == 2,
           f"吸取次数 {len([c for c in calls if c[0] == 'pick'])}; "
           f"挂起代码 {rn.holds[0].get('code') if rn.holds else None}")

# ---- L8 规划不出(_manual_check_skip): 没动过才折返,动过照常人工挂起 ----
rn, lft, calls, threads = mk_env(par=30, share=True)
row = {"label": "L1-3", "layer": 1, "slot": 3}


def _try(*a, **k):
    try:
        lft._manual_check_skip(row, [0, 0, 0], "IK failed at waypoint", *a, **k)
        return "passed"            # 没折返: 走到了人工挂起(桩打断臂线程)
    except flow._RetryPickAfterCal as e:
        return f"retry:{e}"
    except _HoldStop:
        return "passed"


lft._pre_cal_retry = True
r1 = _try()                         # 校准前吸取 · 臂还在 A1 → 折返
r2 = _try(moved=True)               # 已先走到过渡点 → 不折返
lft._pre_cal_retry = False
r3 = _try()                         # 平时 → 人工挂起
_ok = (r1.startswith("retry:") and "L1-3" in r1 and "IK failed" in r1
       and r2 == "passed" and r3 == "passed" and len(rn.holds) == 2
       and all(h.get("key") == "bag_unreachable" for h in rn.holds))
src = (WEB / "flow.py").read_text(encoding="utf-8")
_i_gate = src.index('go(av_pos, av_rpy, "direct_gate")')
_i_aim = src.index('go(aim, tgt_rpy, "direct")')
_i_moved = src.index("self._manual_check_skip(row, aim, str(e), moved=True)")
_ok = _ok and _i_gate < _i_aim < _i_moved and src.count("moved=True)") == 1
report("L8 规划不出: 校准前吸取且臂还在 A1 → 折返重吸(不挂起);已先走到过渡点"
       "(moved=True,只在过渡点→袋心那一处)或平时 → 照常人工挂起",
       _ok, f"三次调用: {r1[:48]} / {r2} / {r3}")

# ---- L9 去 A2 前等校准时按软停 ----
rn, lft, calls, threads = mk_env(par=30, share=True)
rgt = latched_right(rn)
th, box = run_left(rn, lft)
wait_until(lambda: lft.phase == "wait_pbvs_share", 4.0)
rn.abort_event.set()
th.join(5.0)
join_all(threads)
report("L9 吸完第①摞等右臂校准时按软停: 以 _Abort 退出,没去 A2、没沿用",
       not th.is_alive() and box.get("err") == "_Abort"
       and "play:A2_place" not in seq(calls) and lft._shifted_wps is None
       and rn.runlog.of("startup_share") == [], f"err={box.get('err')}")

# ---- L10 单臂左测 / 右臂不做启动PBVS: 整套不生效 ----
rn, lft, calls, threads = mk_env(par=30, share=True, fail_picks=3)
th, box = run_left(rn, lft)                       # 没有右臂循环
wait_until(lambda: not th.is_alive(), 8.0)
join_all(threads)
report("L10a 单臂左测: 不限速、不等;吸不到直接照常挂起(不多试一次)",
       box.get("err") == "_HoldStop" and rn.holds
       and rn.holds[0].get("code") == "pick_no_target"
       and len([c for c in calls if c[0] == "pick"]) == 1
       and rn.runlog.of("startup_share")[0]["result"] == "no_source",
       f"吸取次数 {len([c for c in calls if c[0] == 'pick'])}")
rn, lft, calls, threads = mk_env(par=30, share=True, pbvs=False)
latched_right(rn, latched=False).startup_done.set()
th, box = run_left(rn, lft)
done = wait_until(lambda: not th.is_alive(), 8.0) and "err" not in box
join_all(threads)
plays = [c for c in calls if c[0] == "play"]
report("L10b 右臂 PBVS 停用(启动时不测码): 不限速,沿用时机照旧在 A1 之前",
       done and "cut:mid" in seq(calls)
       and seq(calls)[:3] == ["cut:home", "cut:mid", "play:A1_transfer"]
       and all(p[2] is None for p in plays), str(seq(calls)[:4]))

# ================= H 预检: lift_at_top + start() 消费 =================
PFG = {"enabled": True, "sim": False, "ws_url": "ws://fake:8765",
       "push_speed_rpm": 2400, "lift_speed_rpm": 600,
       "push_timeout_s": 9, "lift_timeout_s": 7}


def done(leg, result, pulses=None, ms=100, ok=True):
    legd = {"leg": leg, "result": result, "ms": ms}
    if pulses is not None:
        legd["pulses"] = pulses
    return {"type": "done", "ok": ok, "ms": ms, "legs": [legd]}


class FakeFlow:
    scripts = {}

    def __init__(self, cfg, log=None):
        self.cfg, self.url, self.sim = cfg, cfg.get("ws_url"), bool(cfg.get("sim"))
        self.calls, self.closed = [], False
        self._st, self._run = list(FakeFlow.scripts["status"]), list(FakeFlow.scripts["run"])

    def status(self):
        v = self._st.pop(0) if self._st else {"busy": False, "lift": {"at_top": True, "pos": 0}}
        if isinstance(v, Exception):
            raise v
        return v

    _t_push = property(lambda f: float(f.cfg.get("push_timeout_s", 90.0)))
    _t_lift = property(lambda f: float(f.cfg.get("lift_timeout_s", 60.0)))

    def _push_speed(self):
        return float(self.cfg.get("push_speed_rpm") or 0) or None

    def _lift_args(self, direction, extra=None):
        return {"dir": direction, "speed": float(self.cfg.get("lift_speed_rpm") or 0)}

    def run(self, *a, **k):
        self.calls.append(a)
        v = self._run.pop(0) if self._run else done("right", "limit_pos", 0)
        if isinstance(v, Exception):
            raise v
        return v

    def close(self):
        self.closed = True


def _mk(cfg, log=None):
    f = FakeFlow(cfg, log)
    f.ws = f                                   # ws.run(url, cmd, …) 转给 run(…)
    return f


_g = cc.preflight.__globals__
_saved_cf = _g["CutterFlow"]
_g["CutterFlow"] = _mk
try:
    st_home = {"busy": False, "lift": {"at_top": True, "pos": 11876}}
    st_low = {"busy": False, "lift": {"at_top": False, "pos": -3247}}
    FakeFlow.scripts = {"status": [st_home, st_home], "run": [done("right", "limit_pos", 0)]}
    r1 = cc.preflight(PFG)                         # 本来就在顶
    FakeFlow.scripts = {"status": [st_low, st_home], "run": [
        done("right", "limit_pos", 0), done("up", "limit_pos", 15039)]}
    r2 = cc.preflight(PFG)                         # 不在顶 → 归位后复核在顶
    FakeFlow.scripts = {"status": [st_home, {"busy": False, "lift": {"at_top": False,
                                                            "pos": 11876}}],
                        "run": [done("right", "limit_pos", 0)]}
    r3 = cc.preflight(PFG)                         # 复核读数矛盾
    FakeFlow.scripts = {"status": [st_low], "run": [
        done("right", "limit_pos", 0), done("up", "comms", None, 30000, ok=False)]}
    r4 = cc.preflight(PFG)                         # 升降不可控(阻断)
    r5 = cc.preflight({"enabled": True, "sim": True, "ws_url": "ws://x"})
    r6 = cc.preflight({"enabled": False, "ws_url": "ws://x"})
finally:
    _g["CutterFlow"] = _saved_cf
report("H1 预检 lift_at_top: 在顶/归位后复核在顶 = True;复核矛盾/被阻断/SIM/未启用"
       " = False",
       r1["lift_at_top"] is True and r2["lift_at_top"] is True
       and r3["ok"] and r3["lift_at_top"] is False
       and not r4["ok"] and r4["lift_at_top"] is False
       and r5["lift_at_top"] is False and r6["lift_at_top"] is False,
       f"{[r.get('lift_at_top') for r in (r1, r2, r3, r4, r5, r6)]}")

src_app = (WEB / "app.py").read_text(encoding="utf-8")
report("H2 app.py 两条启动入口(网页 ▶ / 协作线程)都把预检结论交给 FlowRunner",
       src_app.count('_FLOW.preflight_lift_top = bool(pf.get("lift_at_top"))') == 2
       and "pf = _cutter_preflight()" in src_app, "")

# ================= E 端到端(SIM): start() 消费预检结论,轮首回零真的免掉 =================
import alert_center                             # noqa: E402


def t_e2e():
    tmpd = Path(tempfile.mkdtemp(prefix="calpar_e2e_"))
    saved = (flow_store.FLOWS_DIR, flow_store.ACTIVE_MARK_PATH, flow_runlog.LOG_ROOT)
    src = saved[0] / "流水线3.json"
    if not src.is_file():
        report("E1 端到端", True, "SKIP: 没有流水线3 方案")
        return
    rn = None
    try:
        (tmpd / "flows").mkdir()
        (tmpd / "logs").mkdir()
        cfg = json.loads(src.read_text(encoding="utf-8"))
        cfg["cutter"]["sim"] = True
        (tmpd / "flows" / "流水线3.json").write_text(
            json.dumps(cfg, ensure_ascii=False), encoding="utf-8")
        (tmpd / "flow_active.json").write_text('{"name": "流水线3"}', encoding="utf-8")
        flow_store.FLOWS_DIR, flow_store.ACTIVE_MARK_PATH = tmpd / "flows", tmpd / "flow_active.json"
        flow_runlog.LOG_ROOT = tmpd / "logs"
        res = {}
        for confirmed in (True, False):
            rn = flow.FlowRunner()
            rn.alert_center = alert_center.AlertCenter(config_path=tmpd / "alerts.json")
            rn.alert_center.register_resumer("flow", rn._resume_from_alert)
            rn.preflight_lift_top = confirmed
            rn.start(None, only="cutter", rounds=1)
            consumed = (rn.lift_home_confirmed is confirmed
                        and rn.preflight_lift_top is False)
            wait_until(lambda: any(s["step"] == "lift_home" for s in rn._cut_steps), 90.0)
            home = [s for s in rn._cut_steps if s["step"] == "lift_home"]
            rn.stop()
            wait_until(lambda: not rn.running, 15.0)
            res[confirmed] = (consumed, home[0]["dur"] if home else None,
                              rn.lift_home_confirmed)
        report("E1 SIM 端到端: 预检确认在顶 → start() 消费(用完即清)→ 轮首回零"
               " 0ms 免动;没确认 → 照常回零(SIM 占位 2.5s);停线后标记复位",
               res[True][0] and res[True][1] is not None and res[True][1] < 0.3
               and res[False][1] is not None and res[False][1] >= 2.0
               and res[True][2] is False and res[False][2] is False,
               f"确认: {res[True]}; 未确认: {res[False]}")
    except Exception:                                       # noqa: BLE001
        traceback.print_exc()
        report("E1 SIM 端到端", False, "见上面的堆栈")
        if rn is not None and rn.running:
            rn.stop()
    finally:
        (flow_store.FLOWS_DIR, flow_store.ACTIVE_MARK_PATH, flow_runlog.LOG_ROOT) = saved
        shutil.rmtree(tmpd, ignore_errors=True)


t_e2e()

# ================= R 就绪检查提示 =================
def warns(cfg, only=None):
    return flow_store.readiness(flow_store._deep_merge(
        flow_store.DEFAULTS, cfg), only=only)["warnings"]


def has(ws, s):
    return any(s in w for w in ws)


_w = warns(mk_cfg())
report("R1 没开(默认): 仍是『同时动作』提示,并指路限速%;不出『限速并行已启用』",
       has(_w, "同时动作") and has(_w, "校准期间左臂不动")
       and has(_w, "校准期间左臂限速%") and not has(_w, "限速并行已启用"))
_w = warns(mk_cfg(par=30, share=True))
report("R2 开了+沿用: 提示已启用(含 30% 与吸不到重吸);沿用提示写明推迟到吸完第①摞",
       has(_w, "校准期间左臂限速并行已启用(30%)") and has(_w, "重吸一次")
       and has(_w, "沿用推迟到吸完") and not has(_w, "未勾选")
       and not has(_w, "同时动作"))
_w = warns(mk_cfg(par=30))
report("R3 开了但没勾沿用: 提示 A2 按示教位放、不应用校准(中性说法,不劝人勾)",
       has(_w, "限速并行已启用") and has(_w, "没勾『左臂沿用右臂启动误差』")
       and has(_w, "A2 按示教位放") and has(_w, "去 A2 前也不等校准"))
_w = warns(mk_cfg(par=30, wait=True))
report("R4 开了但同时勾了『校准期间左臂不动』: 后者优先,另出一条说明限速不生效",
       has(_w, "校准期间左臂不动已启用") and has(_w, "优先")
       and not has(_w, "限速并行已启用"))
for tag, cfg, only, key in (
        ("闸门模式非 startup", mk_cfg(par=30, mode="verify"), None, "不是『启动测一次』"),
        ("单臂左测", mk_cfg(par=30), "armleft", "单臂左测"),
        ("右臂 PBVS 停用", mk_cfg(par=30, pbvs=False), None, "右臂 PBVS 未启用"),
        ("裁剪编排未启用", dict(mk_cfg(par=30), cutter={"enabled": False}), None, None)):
    _w = warns(cfg, only=only)
    report(f"R5 开了但{tag}: 不出『已启用』"
           + (f",说明{key}" if key else ""), not has(_w, "限速并行已启用")
           and (key is None or has(_w, key)), "")
_w = warns(mk_cfg(par=30), only="armright")
report("R6 右臂单测: 不出任何左臂校准相关提示", _w == [] or not has(_w, "限速"),
       str(_w)[:160])

_p3 = REAL_FLOWS / "流水线3.json"
if _p3.is_file():
    _c = flow_store._deep_merge(
        flow_store.DEFAULTS, json.loads(_p3.read_text(encoding="utf-8")))
    _c["cutter"]["sim"] = True
    _c["gate"]["left_cal_speed_pct"] = 30
    _w1 = flow_store.readiness(_c)["warnings"]                 # 现网: 左臂不动已勾
    _c["gate"]["left_wait_cal"] = False
    _w2 = flow_store.readiness(_c)["warnings"]                 # 取消勾选后
    report("R7 真实流水线3 配置(只读): 填 30% 后,『左臂不动』仍勾 → 提示优先;"
           "取消勾选 → 限速并行已启用,并提醒没勾『沿用右臂启动误差』",
           has(_w1, "优先") and has(_w2, "限速并行已启用(30%)")
           and has(_w2, "没勾『左臂沿用右臂启动误差』"), "")
else:
    report("R7 真实流水线3 配置", True, "SKIP: 无该方案文件")

# ================= U 网页/报告接线 =================
_html = (WEB / "static" / "index.html").read_text(encoding="utf-8")
_js = (WEB / "static" / "app.js").read_text(encoding="utf-8")
_ok = ('id="flLeftCalSpeed"' in _html and "校准期间左臂限速%" in _html
       and "getElementById('flLeftCalSpeed').value = g.left_cal_speed_pct ?? 0" in _js
       and "left_cal_speed_pct: +document.getElementById('flLeftCalSpeed').value || 0" in _js
       and "function flCalPar(cfg)" in _js and "function flAdoptBox(r)" in _js
       and "wait_pbvs_share:" in _js
       and "if (startup && g.share_startup && !par)" in _js
       and "put(flAdoptBox(r));" in _js)
_ok = _ok and flow_runlog._ARM_STEPS["armleft"] is not None and any(
    lbl == "$wait" and "wait_pbvs_share" in ps
    for lbl, ps in flow_runlog._ARM_STEPS["armleft"])
report("U1 网页: 参数卡输入框(读+存)/动作列表标注按模式现算/等待相位徽章"
       "/报告页归『等待』都已接线", _ok)

# ================= 收尾 =================
_sha = real_active_sha()
report("Z 真实激活方案文件未被触碰", _sha == sha_before_all)
bad = [n for n, ok in RESULTS if not ok]
print(f"\n{'全部通过' if not bad else '未通过: ' + '; '.join(bad)}"
      f" ({len(RESULTS) - len(bad)}/{len(RESULTS)})", flush=True)
shutil.rmtree(tmp, ignore_errors=True)
sys.exit(1 if bad else 0)
