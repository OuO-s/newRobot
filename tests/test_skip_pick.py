#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""左臂跳过视觉吸取(arms.armleft.skip_pick,2026-12-01)离线回归。

只测 PBVS/放料位用: A1 到位后不检测、不吸取,直接去 A2。用桩替身跑真实的
_loop_left_cutter / _loop_left,断言吸取调用次数与一轮步序;配置存储指向临时
副本(真实 flow_data 只读,收尾核指纹)。不连机器人/相机/Jetson。
用法: /usr/bin/python3 -I tests/test_skip_pick.py"""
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

import flow                                    # noqa: E402
import flow_store                              # noqa: E402

RESULTS = []


def report(name, ok, info=""):
    RESULTS.append((name, bool(ok)))
    print(f"[{'PASS' if ok else 'FAIL'}] {name}  {info}")


# ---------- 配置存储指向临时副本 ----------
tmp = Path(tempfile.mkdtemp(prefix="flowskip_"))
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
         "A2_place": [wp(-0.42, -0.17, 0.32)]}
R_PTS = {"B0_pre": [], "B1_approach": [], "B2_pick": [wp(-0.43, -0.18, 0.0)],
         "B3_transfer": [wp(-0.43, -0.19, 0.015)], "B4_place": [wp(-0.42, -0.03, 0.28)],
         "B5_extra": []}


def mk_cfg(skip=False, cutter=True):
    def acts(pts):
        return {n: {"title": n, "waypoints": [dict(w) for w in ws],
                    "speed": None, "vacuum": None,
                    "bins": {"split": 0, "tail": []}}
                for n, ws in pts.items()}
    return {
        "gate": {"mode": "startup", "rot_min_deg": 0.5, "share_startup": False},
        "move": {"reanchor_min_mm": 0.5},
        "cutter": {"enabled": cutter, "sim": True},
        "safety": {"center_serialize": False},
        "arms": {
            "armleft": {"actions": acts(L_PTS), "skip_pick": skip},
            "armright": {
                "actions": acts(R_PTS),
                "bins": {"enabled": False, "rounds_per": 1, "only": "auto"},
                "align": {"enabled": True, "ref": {"p_base": [0, 0, 0]},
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
        self.calls.append("filled")

    def wait_fixture(self, want, loop=None):
        pass


class Runner:
    def __init__(self, cfg, calls):
        self.cfg = cfg
        self.robot = object()
        self.cutter = object() if cfg["cutter"]["enabled"] else None
        self.handoff = _Hand(calls)
        self.abort_event = threading.Event()
        self.runlog = _RL()
        self.arms = {}
        self.calls = calls
        self.vacuum = lambda lo, ev: calls.append(f"vac:{ev}")

    def cutter_on(self):
        return self.cutter is not None

    def note(self, s):
        pass

    def _step_gate(self, arm):
        pass


def run_left(loop_fn, skip, cutter):
    """单臂左测跑一轮: 返回 (调用序列, runlog, loop)。"""
    calls = []
    rn = Runner(mk_cfg(skip=skip, cutter=cutter), calls)
    cut = type("Cut", (), {})()
    cut.lift_home_top = lambda: calls.append("cut:home")
    cut.lift_middle = lambda: calls.append("cut:mid")
    cut.begin_push_cycle = lambda d: (calls.append(f"cut:push:{d}"), "tok")[1]
    cut.wait = lambda tok: calls.append("cut:wait")
    rn.cutter = cut if cutter else None
    lo = flow.ArmLoop(rn, "armleft")
    lo.single_shot, lo.max_cycles = True, 1
    lo.say = lambda s: None
    lo.check_abort = lambda: None
    lo.set_phase = lambda p: None
    lo.post_grip = lambda slot: None
    lo.play_action = lambda name, **kw: calls.append(f"play:{name}")
    lo.scan_and_pick = lambda from_current=False: calls.append("pick")
    lo._gate_or_skip = lambda *a, **k: None
    lo._mark_cycle = lambda **k: None
    lo._has_center_marks = lambda names: False
    lo._cutter_aborted = lambda fn, *a, abort_cb=None: fn(*a)
    lo._cut_step = lambda *a, **k: None
    lo._spawn = lambda fn, name: fn()
    loop_fn(lo)
    return calls, rn.runlog, lo


# ================= S1 存储 =================
orig_active = flow_store.active_flow()
flow_store.set_active_flow(flow_store.create_flow("__skip_t1__"))
_ok = flow_store.DEFAULTS["arms"]["armleft"].get("skip_pick") is False
_ok = _ok and flow_store.load_config()["arms"]["armleft"]["skip_pick"] is False
_ok = _ok and flow_store.update_config(
    {"armleft": {"skip_pick": True}})["arms"]["armleft"]["skip_pick"] is True
flow_store.update_config({"armleft": {"cam_role": "left"}})      # 不带该键不清掉
_ok = _ok and flow_store.load_config()["arms"]["armleft"]["skip_pick"] is True
_s1 = hashlib.sha256(flow_store.active_path().read_bytes()).hexdigest()
_rej = None
try:
    flow_store.update_config({"armleft": {"skip_pick": "false"}})
except ValueError as e:
    _rej = str(e)
_s2 = hashlib.sha256(flow_store.active_path().read_bytes()).hexdigest()
report("S1 存储: 默认关;true 可存可读;其他更新不清掉;'false'字符串被拒且不落盘",
       _ok and _rej and _s1 == _s2, f"拒绝原因: {_rej}")
flow_store.set_active_flow(orig_active)
flow_store.delete_flow("__skip_t1__")

# ================= S2/S3 裁剪左臂循环 =================
def plays(calls):
    return [c for c in calls if c.startswith("play:")]


calls, rl, lo = run_left(flow.ArmLoop._loop_left_cutter, skip=True, cutter=True)
_sk = rl.of("action_skip")
_ok = ("pick" not in calls
       and plays(calls) == ["play:A1_transfer", "play:A2_place", "play:A2_place",
                           "play:A1_transfer", "play:A2_place", "play:A2_place"]
       and calls.count("vac:release") == 2       # 两次断真空照发 → 料仓校验不误停
       and lo.cycles == 1
       and [k["action"] for k in _sk] == ["pick1", "pick2"]
       and all(k["reason"] == "skip_pick" for k in _sk))
report("S2 裁剪循环·跳过开: 两处吸取都不调用,A1→A2 步序完整,一轮正常收口",
       _ok, f"步序 {plays(calls)}")
calls, rl, lo = run_left(flow.ArmLoop._loop_left_cutter, skip=False, cutter=True)
_ok = calls.count("pick") == 2 and not rl.of("action_skip") and lo.cycles == 1
report("S3 裁剪循环·跳过关: 吸取照常调用 2 次(与改动前一致)", _ok)

# ================= S4 经典左臂循环 =================
calls, rl, lo = run_left(flow.ArmLoop._loop_left, skip=True, cutter=False)
_ok = ("pick" not in calls
       and plays(calls) == ["play:A1_transfer", "play:A2_place"]
       and "filled" in calls and lo.cycles == 1
       and [k["action"] for k in rl.of("action_skip")] == ["pick"])
report("S4a 经典循环·跳过开: 不吸取,A1→A2→置 FILLED 照常", _ok)
calls, rl, lo = run_left(flow.ArmLoop._loop_left, skip=False, cutter=False)
_ok = calls.count("pick") == 1 and not rl.of("action_skip") and lo.cycles == 1
report("S4b 经典循环·跳过关: 吸取照常调用 1 次(与改动前一致)", _ok)

# ================= S5 臂占位(裁剪机构测试)同样遵守 =================
calls = []
rn = Runner(mk_cfg(skip=True), calls)
sim = flow.SimArmLoop(rn, "armleft")
sim.scan_and_pick = lambda from_current=False: calls.append("pick")
sim._pick_or_skip("pick1")
rn.cfg["arms"]["armleft"]["skip_pick"] = False
sim._pick_or_skip("pick2")
report("S5 臂占位替身: 跳过开不调用吸取,关掉后原样调用", calls == ["pick"])

# ================= S6 就绪检查 =================
def skip_warn(only=None, skip=True):
    c = flow_store.load_config()
    c["arms"]["armleft"]["skip_pick"] = skip
    c["cutter"] = {"enabled": True, "sim": True}
    return [w for w in flow_store.readiness(c, only=only)["warnings"]
            if "视觉吸取已跳过" in w]


_ok = bool(skip_warn()) and bool(skip_warn("armleft"))
_ok = _ok and not skip_warn("armright") and not skip_warn(skip=False)
report("S6 就绪检查: 跳过开且左臂运行才提示(双臂/单臂左测有,单臂右测无,关着无)",
       _ok)

# ================= 收尾 =================
flow_store.FLOWS_DIR, flow_store.ACTIVE_MARK_PATH = REAL_FLOWS, REAL_ACTIVE
same = real_active_sha() == sha_before_all
shutil.rmtree(tmp, ignore_errors=True)
report("S7 测试全程未改动真实激活方案文件", same)
n_fail = sum(1 for _, ok in RESULTS if not ok)
print(f"\n==== {len(RESULTS) - n_fail}/{len(RESULTS)} 通过 ====")
sys.exit(1 if n_fail else 0)
