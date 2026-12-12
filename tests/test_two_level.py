#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""B4 分层放料(arms.armright.bins.two_level,2026-12-10)离线回归。

语义(当日按用户要求定稿): **原点位 = 高位**(左仓=waypoints,右仓=bins.tail;
第 2 次起走它,也是不启用时的默认行为),『第 1 次(低位)』路点存在
B4_place.bins.low[仓],启用后**每次到仓(每 K 轮一组)的第 1 轮**走它、组内其余轮走高位的原点位
(2026-12-11 用户: 每次到仓都要分层);左右仓分别启停。
不连机器人/相机/Jetson;回放用桩 _traj 记录下发的关节;IK/FK 用"末端位置=关节
前三维"的假模型替身;配置存储指向临时副本(真实 flow_data 只读,收尾核指纹)。
用法: /usr/bin/python3 -I tests/test_two_level.py(不带 -I 才多跑接口段 S12)"""
import hashlib
import json
import shutil
import site
import sys
import tempfile
import threading
from pathlib import Path

sys.path.append(site.getusersitepackages())     # -I 隔离模式下补回依赖目录
WEB = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(WEB))

import numpy as np                              # noqa: E402

import flow                                    # noqa: E402
import flow_store                              # noqa: E402

RESULTS = []
LA, RA, DA = "⬅", "➡", "⬇"       # ⬅ ➡ ⬇(码点写,不靠手敲)


def report(name, ok, info=""):
    RESULTS.append((name, bool(ok)))
    print(f"[{'PASS' if ok else 'FAIL'}] {name}  {info}")


# ---------- 配置存储指向临时副本 ----------
tmp = Path(tempfile.mkdtemp(prefix="flow2lvl_"))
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


def wp(tag):
    """tag 写在关节 1 和末端 x 上(假模型里两者同数),一眼认出是哪套路点。"""
    return {"joints_deg": [tag, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0],
            "end_pose": {"position": [tag, 0.0, 0.0],
                         "orientation": [0.0, 0.0, 0.0, 1.0]}}


def fake_plan(arm, q_deg, *, op, timeout=20.0, **params):
    """IK/FK 假模型: 末端位置 = 关节前三维。"""
    if op == "fk":
        return {"ok": True, "pos_m": [float(v) for v in q_deg[:3]],
                "quat": [0.0, 0.0, 0.0, 1.0]}
    if op == "target":
        t = [float(v) for v in params["target_pos_m"]]
        return {"ok": True,
                "waypoints_deg": [[t[0], t[1], t[2], 0.0, 0.0, 0.0, 0.0]]}
    raise AssertionError(f"意外 op={op}")


flow.plan_cartesian_path = fake_plan


def mk_cfg(two=(False, False), k=2, only="auto", bins=True, low=(1, 1)):
    """右臂手搭配置: B4 高位(原点位) 左仓=[20] 右仓=[30];
    低位(第 1 次) 左仓=[40,41…] 右仓=[50,51…]。"""
    def act(ws, tail=None, split=0):
        return {"title": "t", "waypoints": [dict(w) for w in ws],
                "speed": None, "vacuum": None,
                "bins": {"split": split,
                         "tail": [dict(w) for w in (tail or [])]}}

    cfg = {
        "gate": {"mode": "startup", "rot_min_deg": 0.5},
        "move": {"reanchor_min_mm": 0.5},
        "cutter": {"enabled": True, "sim": True},
        "safety": {"center_serialize": False},
        "arms": {"armright": {
            "actions": {
                "B0_pre": act([]),
                "B1_approach": act([]),
                "B2_pick": act([wp(1.0), wp(2.0), wp(3.0)]),
                "B3_transfer": act([wp(10.0), wp(11.0), wp(12.0)],
                                   tail=[wp(13.0)], split=2),
                "B4_place": act([wp(20.0)], tail=[wp(30.0)]),
                "B5_extra": act([wp(60.0)], tail=[wp(61.0), wp(62.0)]),
            },
            "bins": {"enabled": bins, "rounds_per": k, "only": only,
                     "two_level": {"L": bool(two[0]), "R": bool(two[1])}},
            "align": {"enabled": True, "ref": {"p_base": [0, 0, 0]}},
            "vacuum_grab": {"mode": "manual"},
            "vacuum_release": {"mode": "manual"},
            "post_grippers": {},
        }},
    }
    cfg["arms"]["armright"]["actions"]["B4_place"]["bins"]["low"] = {
        "L": [wp(40.0 + i) for i in range(low[0])],
        "R": [wp(50.0 + i) for i in range(low[1])]}
    return cfg


class _RL:
    def __init__(self):
        self.events, self.lines = [], []

    def event(self, *a, **kw):
        self.events.append((tuple(a), kw))

    def line(self, s):
        self.lines.append(s)

    def of(self, kind):
        return [kw for a, kw in self.events if a and a[0] == kind]


class _Hand:
    center_enabled = False
    center_owner, center_wp_level = None, False

    def wait_fixture(self, want, loop=None):
        pass

    def enter_center(self, loop, wp_level=False):
        pass

    def exit_center(self, arm):
        pass

    def set_empty(self, by):
        pass

    def set_filled(self, by):
        pass


class Runner:
    """FlowRunner 替身: 只提供本功能会碰到的属性(不碰相机/告警中心)。"""

    def __init__(self, cfg):
        self.cfg = cfg
        self.robot = object()
        self.cutter = object()                  # 走裁剪分支(与流水线3一致)
        self.handoff = _Hand()
        self.abort_event = threading.Event()
        self.runlog = _RL()
        self.arms = {}
        self.timing = {}

    def cutter_on(self):
        return True

    def note(self, s):
        pass

    def _step_gate(self, arm):
        pass

    def _on_cycle_done(self, loop):
        pass

    def timing_action(self, arm, name, wp_range, bin, n_wp):
        return 0.1 * max(1, int(n_wp or 1))


def mk_loop(cfg, cls=flow.ArmLoop):
    """右臂 loop + 替身 runner。真回放类把 _traj 换成记录桩(记动作名 +
    各路点关节1);臂占位类保留原 _traj(走占位睡眠并落 move 事件),只把
    睡眠换成不真睡。"""
    rn = Runner(cfg)
    lo = cls(rn, "armright")
    rn.arms["armright"] = lo
    trajs = []
    if cls is flow.SimArmLoop:
        lo._sim_sleep = lambda s: 0.0           # 占位不真睡
    else:
        lo._traj = lambda wps, speed, name: trajs.append(
            (name, [w["joints_deg"][0] for w in wps]))
    return lo, rn, trajs


def b4_of(trajs):
    return [t[1][0] for t in trajs if t[0] == "B4_place"]


def raises(fn, exc=ValueError):
    try:
        fn()
    except exc as e:
        return str(e)
    return ""


# ================= S1 存储 =================
orig_active = flow_store.active_flow()
flow_store.set_active_flow(flow_store.create_flow("__tl_t__"))
c = flow_store.load_config()
_ok = (c["arms"]["armright"]["bins"].get("two_level") == {"L": False, "R": False}
       and c["arms"]["armright"]["actions"]["B4_place"]["bins"].get("low")
       == {"L": [], "R": []}
       and "high" not in c["arms"]["armright"]["actions"]["B4_place"]["bins"])
report("S1a 默认: 两个仓的分层放料都关;B4 的『第 1 次(低位)』两仓皆空;"
       "没有旧版遗留的 high 键", _ok)

c = flow_store.update_config(
    {"armright": {"bins": {"two_level": {"L": True}}}})
_ok = (c["arms"]["armright"]["bins"]["two_level"] == {"L": True, "R": False}
       and flow_store.load_config()["arms"]["armright"]["bins"]["two_level"]
       == {"L": True, "R": False})
_s1 = hashlib.sha256(flow_store.active_path().read_bytes()).hexdigest()
_rej = raises(lambda: flow_store.update_config(
    {"armright": {"bins": {"two_level": {"R": "false"}}}}))
_s2 = hashlib.sha256(flow_store.active_path().read_bytes()).hexdigest()
c = flow_store.update_config({"armright": {"bins": {"two_level": {"R": True}}}})
_ok = _ok and bool(_rej) and _s1 == _s2 \
    and c["arms"]["armright"]["bins"]["two_level"] == {"L": True, "R": True}
report("S1b 开关: true 可存可读;只带一个仓另一仓保持;'false' 字符串被拒且不落盘",
       _ok, f"拒绝原因: {_rej}")

a = c["arms"]["armright"]["actions"]["B4_place"]
before = json.dumps([a["waypoints"], a["bins"]["tail"], a["bins"]["split"]],
                    sort_keys=True)
pose = {"position": [0, 0, 0], "orientation": [0, 0, 0, 1]}
flow_store.record_waypoint("armright", "B4_place", [9] * 7, pose, bin="L", low=True)
flow_store.record_waypoint("armright", "B4_place", [8] * 7, pose, bin="R", low=True)
flow_store.record_waypoint("armright", "B4_place", [7] * 7, pose, bin="L", low=True)
a = flow_store.load_config()["arms"]["armright"]["actions"]["B4_place"]
_ok = ([w["joints_deg"][0] for w in flow_store.low_waypoints(a, "L")] == [9.0, 7.0]
       and [w["joints_deg"][0] for w in flow_store.low_waypoints(a, "R")] == [8.0]
       and before == json.dumps([a["waypoints"], a["bins"]["tail"],
                                 a["bins"]["split"]], sort_keys=True)
       and flow_store.effective_waypoints(a, "L") == a["waypoints"]
       and flow_store.effective_waypoints(a, "R") == a["bins"]["tail"])
report("S1c 示教: low=True 加点只进该仓低位表(左/右各归各);"
       "高位=原点位与右仓尾段不动", _ok)

flow_store.overwrite_waypoint("armright", "B4_place", 0, [6] * 7, pose,
                              bin="L", low=True)
flow_store.move_waypoint("armright", "B4_place", 0, 1, bin="L", low=True)   # 7,6
flow_store.set_waypoint_wait("armright", "B4_place", 1, 1.5, bin="L", low=True)
flow_store.mark_center("armright", "B4_place", 1, True, bin="L", low=True)
flow_store.delete_waypoint("armright", "B4_place", 0, bin="L", low=True)    # 6(带等待/中点)
a = flow_store.load_config()["arms"]["armright"]["actions"]["B4_place"]
h = flow_store.low_waypoints(a, "L")
_ok = ([w["joints_deg"][0] for w in h] == [6.0] and h[0].get("wait_s") == 1.5
       and h[0].get("center") is True and "updated" in h[0]
       and before == json.dumps([a["waypoints"], a["bins"]["tail"],
                                 a["bins"]["split"]], sort_keys=True))
flow_store.clear_action("armright", "B4_place", bin="L", low=True)
a = flow_store.load_config()["arms"]["armright"]["actions"]["B4_place"]
_ok = _ok and not flow_store.low_waypoints(a, "L") \
    and len(flow_store.low_waypoints(a, "R")) == 1 \
    and before == json.dumps([a["waypoints"], a["bins"]["tail"],
                              a["bins"]["split"]], sort_keys=True)
report("S1d 覆盖/移动/等待/中点/删除/清空: 都只作用于低位表;高位原点位一字不动", _ok)

_r1 = raises(lambda: flow_store.record_waypoint(
    "armright", "B3_transfer", [1] * 7, pose, bin="L", low=True))
_r2 = raises(lambda: flow_store.record_waypoint(
    "armleft", "A2_place", [1] * 7, pose, bin="L", low=True))
_r3 = raises(lambda: flow_store.clear_action(
    "armright", "B5_extra", bin="R", low=True))
report("S1e 分层放料只认右臂 B4_place: B3/左臂 A2/B5 传 low=True 一律拒绝",
       _r1 and _r2 and _r3, f"{_r1} | {_r2} | {_r3}")

# 12-10 上午那版把这套点存在 bins.high: 空的读进来就清掉,有内容的原样留着
p = flow_store.active_path()
d = json.loads(p.read_text(encoding="utf-8"))
d["arms"]["armright"]["actions"]["B4_place"]["bins"]["high"] = {"L": [], "R": []}
p.write_text(json.dumps(d, ensure_ascii=False), encoding="utf-8")
_gone = "high" not in flow_store.load_config()["arms"]["armright"]["actions"][
    "B4_place"]["bins"]
d["arms"]["armright"]["actions"]["B4_place"]["bins"]["high"] = {"L": [wp(1.0)], "R": []}
p.write_text(json.dumps(d, ensure_ascii=False), encoding="utf-8")
_kept = "high" in flow_store.load_config()["arms"]["armright"]["actions"][
    "B4_place"]["bins"]
report("S1f 旧键 bins.high: 空的读进来即清掉;万一有内容则不动(不替用户扔数据)",
       _gone and _kept)

b4 = json.loads(json.dumps(
    flow_store.load_config()["arms"]["armright"]["actions"]["B4_place"]))
b4["bins"].pop("high", None)
b4["bins"]["low"] = {"L": [], "R": []}
h0 = flow_store.action_hash({"arms": {"armright": {"actions": {
    "B4_place": b4}}}}, "armright", "B4_place")
old = __import__("hashlib").sha1(json.dumps(
    [b4["waypoints"], b4["bins"].get("tail")], sort_keys=True).encode()
).hexdigest()[:8]
b4["bins"]["low"]["L"] = [wp(1.0)]
h1 = flow_store.action_hash({"arms": {"armright": {"actions": {
    "B4_place": b4}}}}, "armright", "B4_place")
report("S1g action_hash: 没示教低位时与引入前同值;低位一变 hash 就变",
       h0 == old and h1 != old, f"{h0} → {h1}")

# ================= S2 就绪清单 =================
flow_store.set_active_flow(orig_active)        # 真实流水线3 的临时副本(双仓已启用)


def rd(only=None):
    c = flow_store.load_config()
    c["cutter"] = {"enabled": True, "sim": True}   # 不去探真 Jetson
    r = flow_store.readiness(c, only=only)
    return ([m for m in r["missing"] if "分层" in m],
            [w for w in r["warnings"] if "分层" in w])


flow_store.update_config({"armright": {"bins": {
    "enabled": True, "only": "auto", "two_level": {"L": True, "R": False}}}})
try:
    flow_store.clear_action("armright", "B4_place", bin="L", low=True)
except ValueError:
    pass                                      # 本来就空: _teach_wps 已保证表在
m0, w0 = rd()
_ok = (len(m0) == 1 and "未示教" in m0[0] and (LA + "左仓") in m0[0]
       and "第 1 次(低位)" in m0[0] and not w0
       and rd("armright")[0] and not rd("armleft")[0])
report("S2a 勾了左仓但低位未示教: 拦启动(双臂/单臂右测拦,单臂左测不拦)", _ok,
       str(m0))
flow_store.update_config({"armright": {"bins": {"only": "R"}}})
m1, w1 = rd()
_ok = (not m1 and len(w1) == 1 and "仓选择锁定" in w1[0] and "不生效" in w1[0])
report("S2b 锁定只跑右仓时左仓的低位未示教不算阻断(本次运行不走左仓),只提示",
       _ok, str(w1))
flow_store.update_config({"armright": {"bins": {"only": "auto"}}})
flow_store.record_waypoint("armright", "B4_place", [5] * 7, pose, bin="L", low=True)
m2, w2 = rd()
_ok = (not m2 and len(w2) == 1 and "每次到该仓(每 2 轮一次)的第 1 轮" in w2[0]
       and "其余轮走高位的原点位" in w2[0])
report("S2c 启用且已示教: 放行,提示每次到仓(每 K 轮一次)的第 1 轮走低位、其余轮走高位原点位",
       _ok, str(w2))
flow_store.update_config({"armright": {"bins": {"enabled": False}}})
m3, w3 = rd()
_ok = (not m3 and len(w3) == 1 and "双仓投放未启用" in w3[0])
report("S2d 双仓投放停用时分层放料不生效: 只提示不拦", _ok, str(w3))
flow_store.update_config({"armright": {"bins": {
    "enabled": True, "two_level": {"L": False, "R": False}}}})
m4, w4 = rd()
report("S2e 两仓都没勾: 就绪清单一个字不提(原行为)", not m4 and not w4)
flow_store.delete_flow("__tl_t__")

# ================= S3 层号序列 =================
lo, rn, trajs = mk_loop(mk_cfg(two=(True, True)))
for cyc in range(6):                         # 左左 右右 左左(轮次 6,每仓 K=2)
    lo.cycles = cyc
    lo.play_action("B4_place", reanchor=True)
seq = b4_of(trajs)
a = rn.runlog.of("action")
_ok = (seq == [40.0, 20.0, 50.0, 30.0, 40.0, 20.0]
       and [k.get("bin") for k in a] == list("LLRRLL")
       and [k.get("level") for k in a] == [1, 2, 1, 2, 1, 2]
       and any("[" + LA + "左仓·第1次低位]" in x for x in rn.runlog.lines)
       and any("[" + RA + "右仓·第1次低位]" in x for x in rn.runlog.lines))
report("S3 两仓都启用: 每次到仓的第 1 轮走低位点、组内其余轮走原点位(高位);"
       "再次到仓又从低位开始;动作事件带仓与高度层(1 低/2 高),日志点明低位",
       _ok, f"B4 路点 {seq}")

# 用户 12-11 的原话场景: 跑 8 轮,K=2 —— 第 3、4 轮右仓 低/高,第 7、8 轮又到右仓,同样 低/高
lo, rn, trajs = mk_loop(mk_cfg(two=(True, True)))
for cyc in range(8):
    lo.cycles = cyc
    lo.play_action("B4_place", reanchor=True)
a = rn.runlog.of("action")
report("S3b 跑 8 轮(K=2): 左仓 低/高 → 右仓 低/高 → 左仓 低/高 → 右仓 低/高"
       "(第 7、8 轮再次到右仓照样分层)",
       b4_of(trajs) == [40.0, 20.0, 50.0, 30.0, 40.0, 20.0, 50.0, 30.0]
       and [k.get("bin") for k in a] == list("LLRRLLRR")
       and [k.get("level") for k in a] == [1, 2, 1, 2, 1, 2, 1, 2],
       f"B4 路点 {b4_of(trajs)}")
lo, rn, trajs = mk_loop(mk_cfg(two=(True, True), k=3))
for cyc in range(6):                         # 左×3 右×3
    lo.cycles = cyc
    lo.play_action("B4_place", reanchor=True)
report("S3c K=3: 每组 3 轮 = 低 / 高 / 高(只有两种程度,组内第 3 轮起沿用高位)",
       b4_of(trajs) == [40.0, 20.0, 20.0, 50.0, 30.0, 30.0], f"B4 路点 {b4_of(trajs)}")
lo, rn, trajs = mk_loop(mk_cfg(two=(True, True), k=1))
for cyc in range(4):                         # 左 右 左 右: 每次到仓只有一轮
    lo.cycles = cyc
    lo.play_action("B4_place", reanchor=True)
report("S3d K=1: 每轮都换仓 = 每轮都是'到仓的第 1 轮',全走低位",
       b4_of(trajs) == [40.0, 50.0, 40.0, 50.0], f"B4 路点 {b4_of(trajs)}")

# ================= S4 关着 = 原行为 =================
lo, rn, trajs = mk_loop(mk_cfg(two=(False, False)))
for cyc in range(4):
    lo.cycles = cyc
    lo.play_action("B4_place", reanchor=True)
a = rn.runlog.of("action")
_ok = (b4_of(trajs) == [20.0, 20.0, 30.0, 30.0]
       and [k.get("level") for k in a] == [2, 2, 2, 2]
       and not any("低位" in x for x in rn.runlog.lines))
report("S4a 两仓都没勾: 每次都走原点位(高位),日志无『低位』字样(与引入前一致)",
       _ok, f"B4 路点 {b4_of(trajs)}")
lo, rn, trajs = mk_loop(mk_cfg(two=(True, True), bins=False))
for cyc in range(4):
    lo.cycles = cyc
    lo.play_action("B4_place", reanchor=True)
report("S4b 双仓投放没启用: 勾了也不生效,恒走原点位(不分仓就只有左仓)",
       b4_of(trajs) == [20.0] * 4, f"B4 路点 {b4_of(trajs)}")

# ================= S5 仓选择锁定 =================
lo, rn, trajs = mk_loop(mk_cfg(two=(True, True), only="R"))
for cyc in range(3):
    lo.cycles = cyc
    lo.play_action("B4_place", reanchor=True)
report("S5 锁定只跑右仓(K=2): 低位 → 原点位 → 低位(每 K 轮算到一次仓)",
       b4_of(trajs) == [50.0, 30.0, 50.0], f"B4 路点 {b4_of(trajs)}")

# ================= S6 低位未示教 =================
lo, rn, trajs = mk_loop(mk_cfg(two=(True, True), low=(0, 1)))
msg = raises(lambda: lo.play_action("B4_place"))   # 左仓第 1 次: 低位是空的
report("S6 勾了但低位未示教: 到仓第 1 轮就不动臂直接报错(不当空动作跳过、也不偷偷"
       "改走高位)",
       not trajs and "未示教" in msg and (LA + "左仓·第1次低位") in msg, msg)

# ================= S7 试跑显式层号 =================
lo, rn, trajs = mk_loop(mk_cfg(two=(False, False)))
lo.play_action("B4_place", bin="R", level=1)
lo.play_action("B4_place", bin="R", level=2)
lo.run_once("B4_place", "L", True)
lo.run_once("B4_place", "L")
_e3 = raises(lambda: lo.play_action("B4_place", level=3))
_e0 = raises(lambda: lo.play_action("B4_place", level=0))
_ex = raises(lambda: lo.play_action("B3_transfer", level=1))    # 别的动作: 忽略层号
report("S7 试跑: level=1 走该仓低位(没勾开关也能单测)、level=2/缺省走原点位;"
       "B4 的层号只收 1/2;别的动作忽略层号照常回放",
       b4_of(trajs) == [50.0, 30.0, 40.0, 20.0] and bool(_e3) and bool(_e0)
       and not _ex and len(trajs) == 5 and trajs[-1][0] == "B3_transfer",
       f"B4 路点 {b4_of(trajs)};level=3 → {_e3}")

# ================= S8 启动PBVS 定标: 低位路点一并重解 =================
D_MM = (12.3, -45.6, 7.8)
base_keys = {("B2_pick", "L"), ("B3_transfer", "L"), ("B3_transfer", "R"),
             ("B4_place", "L"), ("B4_place", "R"), ("B5_extra", "L"),
             ("B5_extra", "R")}
lo, rn, trajs = mk_loop(mk_cfg(two=(True, True)))
lo._startup_meas_d = np.array(D_MM) / 1000.0
lo._latch_startup_delta()
keys = set(lo._shifted_wps or {})
ll = lo._shifted_wps.get(("B4_place", "L", 1))
lr = lo._shifted_wps.get(("B4_place", "R", 1))
_fix = rn.runlog.of("startup_fix")
_ok = (keys == base_keys | {("B4_place", "L", 1), ("B4_place", "R", 1)}
       and ll and lr
       and abs(ll[0]["joints_deg"][0] - (40.0 + D_MM[0] / 1000.0)) < 1e-9
       and abs(lr[0]["joints_deg"][0] - (50.0 + D_MM[0] / 1000.0)) < 1e-9
       and "B4_place·第1次低位" in _fix[0]["actions"]
       and "B4_place[右仓]·第1次低位" in _fix[0]["actions"])
lo.play_action("B4_place", bin="L", level=1)      # 定标后低位回放走平移关节
lo.play_action("B4_place", bin="R", level=1)
lo.play_action("B4_place", bin="L", level=2)      # 高位(原点位)那份键不变、照走
_ok = _ok and abs(b4_of(trajs)[0] - (40.0 + D_MM[0] / 1000.0)) < 1e-9 \
    and abs(b4_of(trajs)[1] - (50.0 + D_MM[0] / 1000.0)) < 1e-9 \
    and abs(b4_of(trajs)[2] - (20.0 + D_MM[0] / 1000.0)) < 1e-9
report("S8a 两仓都启用: 定标时两仓低位路点各重解一份(键带层号 1),之后低位回放"
       "走平移关节;原点位那份照旧", _ok, f"{len(keys)} 套路点")

lo, rn, trajs = mk_loop(mk_cfg(two=(True, False)))
lo._startup_meas_d = np.array(D_MM) / 1000.0
lo._latch_startup_delta()
k_on = set(lo._shifted_wps)
lo, rn, trajs = mk_loop(mk_cfg(two=(False, False)))
lo._startup_meas_d = np.array(D_MM) / 1000.0
lo._latch_startup_delta()
report("S8b 只勾左仓: 只多左仓低位那一份;两仓都没勾: 键集与引入前逐一相同",
       k_on == base_keys | {("B4_place", "L", 1)}
       and set(lo._shifted_wps) == base_keys)

c = mk_cfg(two=(True, False))
bad = wp(41.0)
del bad["end_pose"]
c["arms"]["armright"]["actions"]["B4_place"]["bins"]["low"]["L"] = [bad]
lo, rn, trajs = mk_loop(c)
lo._startup_meas_d = np.array(D_MM) / 1000.0
msg = raises(lambda: lo._latch_startup_delta())
report("S8c 低位路点缺位姿: 定标当场报错并点明是哪一套(此时臂还在观察位)",
       "B4_place左仓·第1次低位 点1 缺 end_pose" in msg, msg)

# ================= S9 臂占位(裁剪机构测试) =================
lo, rn, trajs = mk_loop(mk_cfg(two=(True, True), low=(2, 1)),
                        cls=flow.SimArmLoop)
lo.play_action("B4_place")                  # 左仓: 到仓第 1 轮,低位 2 点
lo.cycles = 1                               # 同一次到仓的第 2 轮
lo.play_action("B4_place")                  # 左仓: 到仓第 2 轮,原点位 1 点
pts = [(k.get("name"), k.get("seg_points")) for k in rn.runlog.of("move")]
report("S9 臂占位: 占位预算按实际走的那一套路点数算(低位 2 点 → 原点位 1 点)",
       pts == [("B4_place", 2), ("B4_place", 1)], str(pts))

# ================= S10 _loop_right 端到端(单臂右测 4 循环) =================
lo, rn, trajs = mk_loop(mk_cfg(two=(True, True)))
lo.single_shot, lo.max_cycles = True, 4
lo._startup_pbvs = lambda *a, **k: None
flow.ArmLoop._loop_right(lo)
acts = rn.runlog.of("action")
order = [k["action"] for k in acts if k["action"].startswith(("B3", "B4", "B5"))]
b4ev = [k for k in acts if k["action"] == "B4_place"]
_ok = (b4_of(trajs) == [40.0, 20.0, 50.0, 30.0]
       and lo.cycles == 4 and len(b4ev) == 4
       and [k.get("bin") for k in b4ev] == list("LLRR")
       and [k.get("level") for k in b4ev] == [1, 2, 1, 2]
       and order == ["B3_transfer", "B4_place", "B5_extra"] * 4
       and all(k.get("status") == "ok" for k in b4ev)
       and any("[" + LA + "左仓·第1次低位]" in x for x in rn.runlog.lines)
       and any("[" + RA + "右仓·第1次低位]" in x for x in rn.runlog.lines)
       and [k.get("bin") for k in rn.runlog.of("cycle")] == list("LLRR"))
report("S10a 右臂循环 4 轮: B4 低位→高位→低位→高位,B3→B4→B5 步序不变,"
       "循环照常收口", _ok, f"B4 路点 {b4_of(trajs)}")
lo, rn, trajs = mk_loop(mk_cfg(two=(False, False)))
lo.single_shot, lo.max_cycles = True, 4
lo._startup_pbvs = lambda *a, **k: None
flow.ArmLoop._loop_right(lo)
b4ev = [k for k in rn.runlog.of("action") if k["action"] == "B4_place"]
report("S10b 两仓都没勾: 4 轮 B4 全走原点位(与引入前一致)",
       b4_of(trajs) == [20.0, 20.0, 30.0, 30.0]
       and [k.get("level") for k in b4ev] == [2, 2, 2, 2], f"B4 路点 {b4_of(trajs)}")

# ================= S12 接口层(app.py;导入不了 app 就跳过) =================
def t_api():
    """示教/试跑端点把 low 透传下去;旧页面带的 level=2 被拦(配置仍是临时副本,
    机器人/回放全是桩)。"""
    try:
        import app as webapp                 # noqa: E402  (需要 fastapi)
        import flow_runlog                   # noqa: E402
        from fastapi import HTTPException    # noqa: E402
    except Exception as e:                               # noqa: BLE001
        report("S12 接口层: 导入 app 失败,跳过", True, f"SKIP({e})")
        return
    fake = type("_Robot", (), {})()
    fake.get_joint_angles = lambda: {"armright": [1.0] * 7, "armleft": [1.0] * 7}
    fake.get_end_poses = lambda: {a: {
        "position": [0.1, 0.2, 0.3], "orientation": [0.0, 0.0, 0.0, 1.0]}
        for a in ("armright", "armleft")}
    flow_store.clear_action("armright", "B4_place", bin="L", low=True)   # S2 留的 1 点
    saved = (webapp._pick_robot, webapp.ArmLoop, webapp._TEST_PLAY,
             webapp.flow_runlog.RunLogger)
    plays = []

    class _Loop:                            # 试跑线程的臂替身: 只记参数
        def __init__(self, runner, arm):
            self.runner, self.arm = runner, arm

        def run_once(self, action, bin="L", low=False):
            plays.append((action, bin, low))

        def status(self):
            return {}

    webapp._pick_robot = lambda: fake
    webapp.ArmLoop = _Loop
    webapp.flow_runlog.RunLogger = lambda **kw: flow_runlog.NullLogger()
    try:
        B, D = webapp.FlowArmActionBody, webapp.FlowWpDelBody
        WM, WW, WC = (webapp.FlowWpMoveBody, webapp.FlowWpWaitBody,
                      webapp.FlowCenterMarkBody)
        W = webapp
        a_now = lambda: flow_store.load_config()["arms"]["armright"][
            "actions"]["B4_place"]                                     # noqa: E731
        n0 = len(flow_store.low_waypoints(a_now(), "R"))
        r = W.flow_teach_waypoint(B(arm="armright", action="B4_place",
                                    bin="R", low=True))
        ok_add = (r["bin"] == "R" and r["low"] is True and r["count"] == n0 + 1
                  and len(flow_store.low_waypoints(a_now(), "R")) == n0 + 1)
        tail0 = len(a_now()["bins"]["tail"])
        r1 = W.flow_teach_waypoint(B(arm="armright", action="B4_place",
                                     bin="R"))                # 不带 low=原点位(高位)
        r1b = W.flow_teach_waypoint(B(arm="armright", action="B4_place",
                                      bin="R", level=1))       # 旧页面原点位列: level=1 照收
        tail_n = len(a_now()["bins"]["tail"])
        for i in (tail_n - 1, tail_n - 2):                       # 撤回这两次加点
            W.flow_teach_waypoint_del(D(arm="armright", action="B4_place",
                                        index=i, bin="R"))
        ok_add = (ok_add and r1["low"] is False and r1["count"] == tail0 + 1
                  and r1b["low"] is False and tail_n == tail0 + 2
                  and len(a_now()["bins"]["tail"]) == tail0)
        try:
            flow_store.clear_action("armright", "B4_place", bin="R", low=True)
        except ValueError:
            pass
        e = []
        for fn in (lambda: W.flow_teach_waypoint_overwrite(
                       D(arm="armright", action="B4_place", index=0,
                         bin="L", low=True)),
                   lambda: W.flow_teach_waypoint_wait(
                       WW(arm="armright", action="B4_place", index=0,
                          seconds=1.5, bin="L", low=True)),
                   lambda: W.flow_teach_center_mark(
                       WC(arm="armright", action="B4_place", index=0,
                          center=True, bin="L", low=True)),
                   lambda: W.flow_teach_waypoint_move(
                       WM(arm="armright", action="B4_place", index=0,
                          offset=1, bin="L", low=True)),
                   lambda: W.flow_teach_waypoint(
                       B(arm="armright", action="B3_transfer", bin="L", low=True)),
                   lambda: W.flow_teach_waypoint(
                       B(arm="armleft", action="A2_place", bin="L", low=True)),
                   lambda: W.flow_teach_waypoint(
                       B(arm="armright", action="B4_place", level=3)),
                   lambda: W.flow_teach_waypoint(
                       B(arm="armright", action="B4_place", bin="R", level=2)),
                   lambda: W.flow_teach_waypoint_del(
                       D(arm="armright", action="B4_place", index=0,
                         bin="R", level=2))):
            try:
                fn()
                e.append("没拒")
            except HTTPException as ex:
                e.append(ex.status_code)
        report("S12a 加点带 low=True 只进该仓低位表;不带/旧 level=1=原点位;"
               "越界/别的动作/别的臂/level=3/旧页面的 level=2(加点和删点)一律 400",
               ok_add and e == [400] * 9, f"状态码 {e}")
        for _ in range(2):
            W.flow_teach_waypoint(B(arm="armright", action="B4_place",
                                    bin="L", low=True))
        W.flow_teach_waypoint_wait(WW(arm="armright", action="B4_place",
                                      index=0, seconds=1.5, bin="L", low=True))
        W.flow_teach_center_mark(WC(arm="armright", action="B4_place",
                                    index=0, center=True, bin="L", low=True))
        W.flow_teach_waypoint_move(WM(arm="armright", action="B4_place",
                                      index=0, offset=1, bin="L", low=True))
        r = W.flow_teach_waypoint_overwrite(D(arm="armright", action="B4_place",
                                              index=1, bin="L", low=True))
        W.flow_teach_clear(B(arm="armright", action="B4_place",
                             bin="L", low=True))
        hl = flow_store.low_waypoints(a_now(), "L")
        report("S12b 左仓低位 2 点: 等待/中点/移动/覆盖逐项生效,清空只清低位;"
               "高位原点位没动",
               len(hl) == 0 and "waypoint" in r
               and len(flow_store.low_waypoints(a_now(), "R")) == 0
               and len(a_now()["waypoints"]) == 1
               and len(a_now()["bins"]["tail"]) == tail0, f"清空后 {len(hl)} 点")
        r = W.flow_action_play(B(arm="armright", action="B4_place",
                                 bin="R", low=True))
        W._TEST_PLAY["thread"].join(2.0)
        r1 = W.flow_action_play(B(arm="armright", action="B4_place"))
        W._TEST_PLAY["thread"].join(2.0)
        r2 = W.flow_action_play(B(arm="armright", action="B4_place", level=1))
        W._TEST_PLAY["thread"].join(2.0)
        try:
            W.flow_action_play(B(arm="armright", action="B4_place", level=2))
            code = "没拒"
        except HTTPException as ex:
            code = ex.status_code
        report("S12c 试跑: low=True 传到 run_once(动作,仓,低位);不带/旧 level=1"
               "=原点位;旧页面的 level=2 拒",
               r["low"] is True and r1["low"] is False and code == 400
               and plays[-3:] == [("B4_place", "R", True),
                                  ("B4_place", "L", False),
                                  ("B4_place", "L", False)], str(plays[-3:]))
    finally:
        (webapp._pick_robot, webapp.ArmLoop, webapp._TEST_PLAY,
         webapp.flow_runlog.RunLogger) = saved


t_api()

# ================= 收尾 =================
flow_store.FLOWS_DIR, flow_store.ACTIVE_MARK_PATH = REAL_FLOWS, REAL_ACTIVE
same = real_active_sha() == sha_before_all
shutil.rmtree(tmp, ignore_errors=True)
report("S11 测试全程未改动真实激活方案文件", same)
n_fail = sum(1 for _, ok in RESULTS if not ok)
print(f"\n==== {len(RESULTS) - n_fail}/{len(RESULTS)} 通过 ====")
sys.exit(1 if n_fail else 0)
