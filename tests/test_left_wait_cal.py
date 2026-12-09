#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""校准期间左臂不动(gate.left_wait_cal,2026-12-03)离线回归。

右臂启动PBVS(回观察位→测码修正→定标)期间左臂不做任何动作: 左臂线程首轮
第一件事等右臂 startup_done,连裁剪机构的启动回零/降中间点一起押后。用桩
替身跑真实的 _loop_left_cutter,记录每个"会动的东西"(机构/夹爪/回放/吸取)
的时间戳,断言它们全部排在右臂收尾之后;各不生效分支断言"不等、不卡死"。
不连机器人/相机/Jetson;配置存储指向临时副本(真实 flow_data 只读,收尾核
指纹)。用法: /usr/bin/python3 -I tests/test_left_wait_cal.py"""
import hashlib
import json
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

import flow                                    # noqa: E402
import flow_runlog                             # noqa: E402
import flow_store                              # noqa: E402
from robot_client import RobotError            # noqa: E402

RESULTS = []


def report(name, ok, info=""):
    RESULTS.append((name, bool(ok)))
    print(f"[{'PASS' if ok else 'FAIL'}] {name}  {info}")


# ---------- 配置存储指向临时副本 ----------
tmp = Path(tempfile.mkdtemp(prefix="flowlwc_"))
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


def wp(x, y, z):
    return {"joints_deg": [x, y, z, 0.0, 0.0, 0.0, 0.0],
            "end_pose": {"position": [x, y, z],
                         "orientation": [0.0, 0.0, 0.0, 1.0]}}


L_PTS = {"A1_transfer": [wp(-0.41, 0.07, 0.32)],
         "A2_place": [wp(-0.42, -0.17, 0.32)]}          # 1 点=2 点示教语义
R_PTS = {"B0_pre": [], "B1_approach": [], "B2_pick": [wp(-0.43, -0.18, 0.0)],
         "B3_transfer": [wp(-0.43, -0.19, 0.015)],
         "B4_place": [wp(-0.42, -0.03, 0.28)], "B5_extra": []}


def mk_cfg(wait=False, mode="startup", cutter=True, share=False,
           pbvs=True, b2=True):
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
                 "left_wait_cal": wait},
        "move": {"reanchor_min_mm": 0.5},
        "cutter": {"enabled": cutter, "sim": True},
        "safety": {"center_serialize": False},
        "arms": {
            "armleft": {"actions": acts(L_PTS)},
            "armright": {
                "actions": acts(rpts),
                "bins": {"enabled": False, "rounds_per": 1, "only": "auto"},
                "align": {"enabled": pbvs,
                          "ref": {"p_base": [0, 0, 0]},
                          "obs_pose": {"joints_deg": [1, 2, 3, 0, 0, 0, 0]}}},
        },
    }


class _RL:
    def __init__(self):
        self.events = []

    def event(self, *a, **kw):
        self.events.append((tuple(a), kw))

    def line(self, s):
        pass

    def of(self, kind):
        return [kw for a, kw in self.events if a and a[0] == kind]


class _Hand:
    def __init__(self, calls):
        self.calls = calls

    def enter_center(self, loop, wp_level=False):
        pass

    def exit_center(self, arm):
        pass

    def set_filled(self, by):
        pass

    def wait_fixture(self, want, loop=None):
        pass


class _Cut:
    """裁剪机构替身: 每个会动的机构步记(名字, 时刻)。"""

    def __init__(self, calls):
        self._c = calls

    def lift_home_top(self):
        self._c.append(("cut:home", time.monotonic()))

    def lift_middle(self):
        self._c.append(("cut:mid", time.monotonic()))

    def begin_push_cycle(self, d):
        self._c.append((f"cut:push:{d}", time.monotonic()))
        return "tok"

    def wait(self, tok):
        self._c.append(("cut:wait", time.monotonic()))


class Runner:
    """FlowRunner 替身: 只提供左臂裁剪循环与本功能会碰到的属性。"""

    def __init__(self, cfg, calls):
        self.cfg = cfg
        self.robot = object()
        self.cutter = _Cut(calls) if cfg["cutter"]["enabled"] else None
        self.handoff = _Hand(calls)
        self.abort_event = threading.Event()
        self.runlog = _RL()
        self.arms = {}
        self.calls = calls
        self._on_cycle_done = lambda lo: None

    def cutter_on(self):
        return self.cutter is not None

    def note(self, s):
        pass

    def _step_gate(self, arm):
        pass

    def vacuum(self, lo, ev, **kw):
        self.calls.append((f"vac:{ev}", time.monotonic()))


def mk_left(rn, calls, real_abort=False):
    """左臂裁剪循环用的 ArmLoop: 相位/循环汇总用真的(要核等待进账),
    碰硬件的原语全换桩,每个桩记时间戳。"""
    lo = flow.ArmLoop(rn, "armleft")
    lo.single_shot, lo.max_cycles = True, 1
    lo.say = lambda s: None
    if not real_abort:
        lo.check_abort = lambda: None          # 个别用例单独打开真实软停检查
    lo.post_grip = lambda slot: calls.append((f"grip:{slot}", time.monotonic()))
    lo.play_action = lambda name, **kw: calls.append((f"play:{name}",
                                                      time.monotonic()))
    lo.scan_and_pick = lambda from_current=False: calls.append(
        ("pick", time.monotonic()))
    lo._gate_or_skip = lambda *a, **k: None
    lo._cut_step = lambda *a, **k: None
    lo._cutter_aborted = lambda fn, *a, abort_cb=None: fn(*a)
    lo._spawn = lambda fn, name: fn()          # 机构线程同步跑,时序确定
    lo._has_center_marks = lambda names: False
    rn.arms.setdefault("armleft", lo)
    return lo


def mk_right(rn):
    lo = flow.ArmLoop(rn, "armright")
    lo.say = lambda s: None
    lo.check_abort = lambda: None
    rn.arms["armright"] = lo
    return lo


def run_bg(fn):
    """后台跑循环,返回 (线程, 结果盒);盒里 err=异常类型名。"""
    box = {}

    def _go():
        try:
            fn()
        except BaseException as e:                               # noqa: BLE001
            box["err"] = type(e).__name__

    th = threading.Thread(target=_go, daemon=True)
    th.start()
    return th, box


def finishes(th, box, timeout=4.0):
    """线程在限时内正常收口(没卡死、没抛错)。"""
    th.join(timeout)
    return (not th.is_alive()) and "err" not in box


def names(calls):
    return [n for n, _ in calls]


# ================= S1 存储 =================
orig_active = flow_store.active_flow()
flow_store.set_active_flow(flow_store.create_flow("__lwc_t1__"))
_ok = flow_store.DEFAULTS["gate"].get("left_wait_cal") is False
_ok = _ok and flow_store.load_config()["gate"]["left_wait_cal"] is False
_ok = _ok and flow_store.update_config(
    {"gate": {"left_wait_cal": True}})["gate"]["left_wait_cal"] is True
flow_store.update_config({"gate": {"ignore_y": True}})   # 不带该键不清掉
_ok = _ok and flow_store.load_config()["gate"]["left_wait_cal"] is True
_s1 = hashlib.sha256(flow_store.active_path().read_bytes()).hexdigest()
_rej = None
try:
    flow_store.update_config({"gate": {"left_wait_cal": "false"}})
except ValueError as e:
    _rej = str(e)
_s2 = hashlib.sha256(flow_store.active_path().read_bytes()).hexdigest()
report("S1 存储: 默认关;true 可存可读;其他更新不清掉;'false'字符串被拒且不落盘",
       _ok and _rej and _s1 == _s2, f"拒绝原因: {_rej}")
flow_store.set_active_flow(orig_active)
flow_store.delete_flow("__lwc_t1__")

# ================= L1 开关关: 零行为变化 =================
calls = []
rn = Runner(mk_cfg(wait=False), calls)
mk_right(rn)                      # 右臂"正在校准"(回执未置位)—— 关着也不等
lo = mk_left(rn, calls)
th, box = run_bg(lo._loop_left_cutter)
report("L1 开关关(默认): 右臂回执未置位也不等,左臂照常立即开跑(零行为变化)",
       finishes(th, box) and not rn.runlog.of("startup_wait")
       and "wait_pbvs_cal" not in [p for p, _ in lo.last_cycle_rec["phases"]]
       and names(calls)[:3] == ["grip:start", "cut:home", "cut:mid"],
       f"前几步 {names(calls)[:4]}")

# ================= L2 开关开: 右臂校准期间左臂一步不动 =================
calls = []
rn = Runner(mk_cfg(wait=True), calls)
rgt = mk_right(rn)
lo = mk_left(rn, calls)
th, box = run_bg(lo._loop_left_cutter)
time.sleep(0.6)
blocked = (th.is_alive() and "err" not in box and calls == []
           and lo.phase == "wait_pbvs_cal")
t_done = time.monotonic()
rgt.startup_done.set()            # 右臂"定标完成"
report("L2a 右臂校准中: 左臂阻塞在 wait_pbvs_cal,机构/夹爪/回放/吸取一步没动",
       blocked, f"0.6s 时已发生的调用 {names(calls)}")
done = finishes(th, box)
_ev = rn.runlog.of("startup_wait")
_ph = dict(lo.last_cycle_rec["phases"]) if lo.last_cycle_rec else {}
rec = lo.last_cycle_rec or {}
report("L2b 右臂收尾后左臂才开跑: 所有动作时刻 ≥ 回执时刻,顺序=整形→回零→"
       "降中间→吸…;startup_wait 事件与相位/等待账都记上",
       done and blocked and calls
       and min(t for _, t in calls) >= t_done
       and names(calls)[:3] == ["grip:start", "cut:home", "cut:mid"]
       and len(_ev) == 1 and _ev[0]["waited_s"] >= 0.55
       and _ph.get("wait_pbvs_cal", 0.0) >= 0.55
       and rec.get("wait_s", 0.0) >= 0.55 and rec.get("work_s", 9.9) < 0.55
       and lo.cycles == 1,
       f"等了 {_ev[0]['waited_s'] if _ev else '-'}s;相位 {_ph}")

# ================= L3~L6 该等的才等,其余一律不等(不卡死) =================
cases = []


def no_wait(tag, cfg, right=None, pre=None):
    c = []
    r = Runner(cfg, c)
    if right is not None:
        right(r)
    if pre is not None:
        pre(r)
    l = mk_left(r, c)
    t, b = run_bg(l._loop_left_cutter)
    ok = finishes(t, b) and not r.runlog.of("startup_wait")
    cases.append((tag, ok, names(c)[:2]))


no_wait("L3 开关开·右臂已收尾", mk_cfg(wait=True),
        right=lambda r: mk_right(r).startup_done.set())
no_wait("L4 开关开·右臂没在跑(单臂左测)", mk_cfg(wait=True), right=None)
no_wait("L5 开关开·右臂 B2_pick 无路点(它不做启动PBVS,等=死等)",
        mk_cfg(wait=True, b2=False), right=mk_right)
no_wait("L6 开关开·闸门模式非 startup", mk_cfg(wait=True, mode="verify"),
        right=mk_right)
for tag, ok, head in cases:
    report(f"{tag}: 不等、不卡死", ok, f"前几步 {head}")

# ================= L7 软停能打断等待 =================
calls = []
rn = Runner(mk_cfg(wait=True), calls)
mk_right(rn)
lo = mk_left(rn, calls, real_abort=True)       # 真实 check_abort
th, box = run_bg(lo._loop_left_cutter)
time.sleep(0.3)
still = th.is_alive() and calls == []
rn.abort_event.set()                           # ⏹ 软停
th.join(3.0)
report("L7 等待中按软停: 以 _Abort 退出,左臂全程没动过",
       still and not th.is_alive() and box.get("err") == "_Abort" and calls == []
       and not rn.runlog.of("startup_wait"))

# ================= L8 右臂各出口都放行(回执必达) =================
calls = []
rn = Runner(mk_cfg(wait=True, pbvs=False), calls)     # 右臂 PBVS 停用
rgt = mk_right(rn)
rgt._startup_pbvs("B2_pick", "align", "裁剪取料位")   # 停用=秒回
lo = mk_left(rn, calls)
t1, b1 = run_bg(lo._loop_left_cutter)
ok1 = (finishes(t1, b1) and not rn.runlog.of("startup_wait")
       and rgt._shifted_wps == {})
calls = []
rn = Runner(mk_cfg(wait=True), calls)
rgt = mk_right(rn)


def _boom(*a, **k):
    raise RobotError("回观察位到位验证失败")


rgt._goto_obs_pose = _boom
_err = None
try:
    rgt._startup_pbvs("B2_pick", "align", "裁剪取料位")
except RobotError as e:
    _err = e
lo = mk_left(rn, calls)
t2, b2 = run_bg(lo._loop_left_cutter)
report("L8 右臂启动PBVS 停用/中途抛错也算收尾: 回执照发,左臂不会死等",
       ok1 and _err is not None and rgt.startup_done.is_set()
       and finishes(t2, b2) and not rn.runlog.of("startup_wait"))

# ================= L9 与启动误差共享同开: 只等一遍 =================
calls = []
rn = Runner(mk_cfg(wait=True, share=True), calls)
rgt = mk_right(rn)
lo = mk_left(rn, calls)
th, box = run_bg(lo._loop_left_cutter)
time.sleep(0.5)
rgt.startup_done.set()
done = finishes(th, box)
_w = rn.runlog.of("startup_wait")
_sh = rn.runlog.of("startup_share")
report("L9 与『左臂沿用右臂启动误差』同开: 先在校准等待处等,共享处不再等第二遍",
       done and len(_w) == 1 and len(_sh) == 1 and _sh[0]["waited_s"] < 0.15
       and [p for p, _ in lo.last_cycle_rec["phases"]][:2] ==
       ["idle", "wait_pbvs_cal"],
       f"校准等待 {_w[0]['waited_s'] if _w else '-'}s,共享等待 "
       f"{_sh[0]['waited_s'] if _sh else '-'}s")

# ================= L10 端到端: 右臂真实 _startup_pbvs 收尾才放行 =================
calls = []
rn = Runner(mk_cfg(wait=True), calls)
rn.timing_obs = lambda lo_: 0.4              # 回观察位占位 0.4s(真机 0.5~2.6s)
sim = flow.SimArmLoop(rn, "armright")        # 走真实 _startup_pbvs 包装
rn.arms["armright"] = sim
sim.say = lambda s: None
sim.check_abort = lambda: None
_gate = sim.align_gate


def _gate_rec(*a, **k):
    r = _gate(*a, **k)
    calls.append(("right:pbvs_done", time.monotonic()))   # 测量刚结束
    return r


sim.align_gate = _gate_rec
lo = mk_left(rn, calls)
tl = run_bg(lo._loop_left_cutter)[0]
tr = run_bg(lambda: sim._startup_pbvs("B2_pick", "align", "裁剪取料位"))[0]
tl.join(5.0)
tr.join(5.0)
t_gate = next((t for n, t in calls if n == "right:pbvs_done"), None)
left_ts = [t for n, t in calls if n != "right:pbvs_done"]
report("L10 端到端: 左臂第一个动作晚于右臂测码结束(右臂走真实 _startup_pbvs)",
       t_gate is not None and left_ts and min(left_ts) >= t_gate
       and not tl.is_alive() and lo.cycles == 1
       and rn.runlog.of("startup_wait")[0]["waited_s"] >= 0.35,
       f"左臂首动作晚于测码结束 {round(min(left_ts) - t_gate, 3) if left_ts else '-'}s")

# ================= R 就绪检查提示 =================
def warns(cfg, only=None):
    return flow_store.readiness(flow_store._deep_merge(
        flow_store.DEFAULTS, cfg), only=only)["warnings"]


def has(ws, s):
    return any(s in w for w in ws)


_w = warns(mk_cfg())
report("R1 没勾 + 右臂启动时会测码: 提示左臂会同时动作、可勾『校准期间左臂不动』",
       has(_w, "同时动作") and has(_w, "校准期间左臂不动") and not has(_w, "已启用"))
_w = warns(mk_cfg(wait=True))
report("R2 勾了且生效: 提示已启用(左臂等校准收尾,冷启动多等),不再提示同时动作",
       has(_w, "校准期间左臂不动已启用") and not has(_w, "同时动作"))
_w = warns(mk_cfg(wait=True, mode="verify"))
report("R3 勾了但闸门模式不是 startup: 提示不生效",
       has(_w, "不是『启动测一次』") and not has(_w, "已启用"))
_w = warns(mk_cfg(wait=True, cutter=False))
report("R4 勾了但裁剪编排未启用: 提示不生效", has(_w, "裁剪编排未启用"))
_w = warns(mk_cfg(wait=True), only="armleft")
report("R5 单臂左测: 提示右臂不运行、左臂不等", has(_w, "单臂左测"))
_w = warns(mk_cfg(wait=True, pbvs=False))
report("R6 勾了但右臂 PBVS 停用: 提示右臂不测码、左臂不等",
       has(_w, "右臂 PBVS 未启用"))
_w = warns(mk_cfg(), only="armright")
_w2 = warns(mk_cfg(), only="armleft")
_w3 = warns(mk_cfg(mode="verify"))
report("R7 右臂单测/左臂单测/非 startup: 不出『同时动作』提示",
       not has(_w, "同时动作") and not has(_w2, "同时动作")
       and not has(_w3, "同时动作"))

# 真实流水线3 配置(只读;SIM 仅为免探 Jetson)
_p3 = REAL_FLOWS / "流水线3.json"
if _p3.is_file():
    _c = flow_store._deep_merge(
        flow_store.DEFAULTS, json.loads(_p3.read_text(encoding="utf-8")))
    _c["cutter"]["sim"] = True
    # 12-09: 真实方案里这一项早已勾上 —— 用例要验的是"未勾时出什么提示",显式置False
    # 再测,不依赖用户配置当前的状态
    _c["gate"]["left_wait_cal"] = False
    _w = flow_store.readiness(_c)["warnings"]
    _c["gate"]["left_wait_cal"] = True
    _w2 = flow_store.readiness(_c)["warnings"]
    report("R8 真实流水线3 配置: 未勾出『同时动作』提示;勾上后出『已启用』",
           has(_w, "同时动作") and has(_w2, "已启用") and not has(_w2, "同时动作"))
else:
    report("R8 真实流水线3 配置", True, "SKIP: 无该方案文件")

# ================= U 网页/报告接线 =================
_html = (WEB / "static" / "index.html").read_text(encoding="utf-8")
_js = (WEB / "static" / "app.js").read_text(encoding="utf-8")
_ok = ('id="flLeftWaitCal"' in _html and "校准期间左臂不动" in _html
       and "getElementById('flLeftWaitCal').checked = !!g.left_wait_cal" in _js
       and "left_wait_cal: document.getElementById('flLeftWaitCal').checked" in _js
       and "wait_pbvs_cal:" in _js)
_steps = flow_runlog._ARM_STEPS["armleft"]
_ok = _ok and any(lbl == "$wait" and "wait_pbvs_cal" in ps
                  for lbl, ps in _steps) \
    and flow_runlog._KIND_CN.get("startup_wait") is not None
report("U1 网页复选框(读+存)/相位徽章/报告页归『等待』/导出类型名都已接线", _ok)

# ================= 收尾 =================
_sha = real_active_sha()
report("Z 真实激活方案文件未被触碰", _sha == sha_before_all)
bad = [n for n, ok in RESULTS if not ok]
print(f"\n{'全部通过' if not bad else '未通过: ' + '; '.join(bad)}"
      f" ({len(RESULTS) - len(bad)}/{len(RESULTS)})")
shutil.rmtree(tmp, ignore_errors=True)
sys.exit(1 if bad else 0)
