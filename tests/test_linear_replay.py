#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""动作『直线到达』(actions.<动作>.linear,2026-12-10)离线回归。

开了的动作不走关节插值,各路点按示教位姿走笛卡尔直线(ArmLoop._traj_linear →
move_target,与吸取下探同一原语)。不连机器人/相机/Jetson: 回放用桩 _traj /
move_target 记录;IK/FK 用"末端位置=关节前三维"的假模型;最后一组用网页同款
逆解(ik_helper 常驻服务)对真实点位做纯运动学规划,不动机器人。
配置存储指向临时副本(真实 flow_data 只读,收尾核指纹)。
用法: /usr/bin/python3 -I tests/test_linear_replay.py"""
import hashlib
import json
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
os.environ.setdefault("IK_URDF_MODEL", "y2_p_dt_710vg")   # 与 app.py 同款: 钉死 DT 模型

import numpy as np                              # noqa: E402

import flow                                    # noqa: E402
import flow_store                              # noqa: E402
from robot_client import RobotError            # noqa: E402

RESULTS = []


def report(name, ok, info=""):
    RESULTS.append((name, bool(ok)))
    print(f"[{'PASS' if ok else 'FAIL'}] {name}  {info}")


# ---------- 配置存储指向临时副本 ----------
tmp = Path(tempfile.mkdtemp(prefix="flowlin_"))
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
IDQ = [0.0, 0.0, 0.0, 1.0]


def wp(tag, **extra):
    """tag 写在关节 1 和末端 x 上(假模型里两者同数),一眼认出是哪个路点。"""
    return {"joints_deg": [tag, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0],
            "end_pose": {"position": [tag, 0.0, 0.0], "orientation": list(IDQ)},
            **extra}


def fake_plan(arm, q_deg, *, op, timeout=20.0, **params):
    """IK/FK 假模型: 末端位置 = 关节前三维。"""
    if op == "fk":
        return {"ok": True, "pos_m": [float(v) for v in q_deg[:3]], "quat": list(IDQ)}
    if op == "target":
        t = [float(v) for v in params["target_pos_m"]]
        return {"ok": True, "waypoints_deg": [[t[0], t[1], t[2], 0.0, 0.0, 0.0, 0.0]]}
    raise AssertionError(f"意外 op={op}")


flow.plan_cartesian_path = fake_plan


def mk_cfg(linear=False, wait=False, single=False):
    """右臂手搭配置: B4 两点 [20, 21];linear=动作『直线到达』开关。"""
    def act(ws, **extra):
        return {"title": "t", "waypoints": [dict(w) for w in ws], "speed": None,
                "vacuum": None, **extra}

    b4 = act([wp(20.0)] if single else
             [wp(20.0), wp(21.0, **({"wait_s": 0.01} if wait else {}))])
    b4["linear"] = bool(linear)
    return {
        "gate": {"mode": "startup", "rot_min_deg": 0.5},
        "move": {"reanchor_min_mm": 0.5, "joint_tol_deg": 1.5,
                 "place_xy_tol_mm": 2.5, "place_z_tol_mm": 3.0},
        "cutter": {"enabled": True, "sim": True},
        "safety": {"center_serialize": False},
        "arms": {"armright": {
            "actions": {
                "B0_pre": act([]), "B1_approach": act([]), "B2_pick": act([wp(1.0)]),
                "B3_transfer": act([wp(10.0), wp(11.0)]),
                "B4_place": b4,
                "B5_extra": act([wp(60.0)]),
            },
            "bins": {"enabled": False},
            "align": {"enabled": True, "ref": {"p_base": [0, 0, 0]}},
            "vacuum_grab": {"mode": "manual"},
            "vacuum_release": {"mode": "manual"},
            "post_grippers": {},
        }},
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
    """FlowRunner 替身: 只提供本功能会碰到的属性。"""

    def __init__(self, cfg):
        self.cfg = cfg
        self.robot = object()
        self.cutter = object()
        self.handoff = _Hand()
        self.abort_event = threading.Event()
        self.runlog = _RL()
        self.arms = {}
        self.timing = {}
        self.waits = []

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


    def _sleep_abort(self, s):
        self.waits.append(float(s))            # 路点到点等待: 不真睡


def mk_loop(cfg, cls=flow.ArmLoop, at=None):
    """右臂 loop + 替身 runner。关节段(_traj)与直线段(move_target)都换成记录桩;
    at=桩的"当前末端位姿"(缺省=远处 [9,9,9])。"""
    rn = Runner(cfg)
    lo = cls(rn, "armright")
    rn.arms["armright"] = lo
    trajs, mt = [], []
    if cls is flow.SimArmLoop:
        lo._sim_sleep = lambda s: 0.0
    else:
        lo._traj = lambda wps, speed, name: trajs.append(
            (name, [w["joints_deg"][0] for w in wps]))
        lo.move_target = lambda pos, rpy, name="move", **kw: mt.append(
            (name, [float(v) for v in pos], [float(v) for v in rpy], kw))
    pose = at or {"position": [9.0, 9.0, 9.0], "orientation": list(IDQ)}
    lo.end_pose = lambda: json.loads(json.dumps(pose))
    return lo, rn, trajs, mt


def raises(fn, exc=Exception):
    try:
        fn()
    except exc as e:
        return e
    return None


# ================= S1 存储 =================
orig_active = flow_store.active_flow()
flow_store.set_active_flow(flow_store.create_flow("__lin_t__"))
c = flow_store.load_config()
_ok = all(a.get("linear") is False
          for arm in ("armleft", "armright")
          for a in c["arms"][arm]["actions"].values())
_ok = _ok and flow_store.set_action_linear("armright", "B4_place", True) is True
c = flow_store.load_config()
_ok = _ok and c["arms"]["armright"]["actions"]["B4_place"]["linear"] is True \
    and c["arms"]["armright"]["actions"]["B3_transfer"]["linear"] is False \
    and c["arms"]["armleft"]["actions"]["A2_place"]["linear"] is False
_w = [x for x in flow_store.readiness(c)["warnings"] if "直线到达" in x]
_ok = _ok and len(_w) == 1 and "armright B4_place" in _w[0]
flow_store.set_action_linear("armright", "B4_place", False)
_ok = _ok and not [x for x in flow_store.readiness()["warnings"] if "直线到达" in x]
_bad = raises(lambda: flow_store.set_action_linear("armright", "B9_x", True),
              ValueError)
report("S1 存储: 默认关;开/关可存可读且不动路点;开着时就绪清单列出来;"
       "未知动作拒绝", _ok and _bad is not None, str(_bad))
flow_store.set_active_flow(orig_active)        # 真实方案的临时副本: 开关不动路点
_raw = json.dumps(flow_store.load_config()["arms"]["armright"]["actions"]["B4_place"],
                  sort_keys=True)
flow_store.set_action_linear("armright", "B4_place", True)
_raw2 = json.dumps({k: v for k, v in flow_store.load_config()["arms"]["armright"][
    "actions"]["B4_place"].items() if k != "linear"}, sort_keys=True)
_raw0 = json.dumps({k: v for k, v in json.loads(_raw).items() if k != "linear"},
                   sort_keys=True)
flow_store.set_action_linear("armright", "B4_place", False)
report("S1b 真实方案的临时副本: 开『直线到达』只多一个键,路点/双仓/低位等一字不动",
       _raw2 == _raw0 and flow_store.load_config()["arms"]["armright"]["actions"][
           "B4_place"]["linear"] is False)
flow_store.delete_flow("__lin_t__")

# ================= S2 回放走哪条路 =================
lo, rn, trajs, mt = mk_loop(mk_cfg(False))
lo.play_action("B4_place")
a = rn.runlog.of("action")[0]
off_info = [t[0] for t in trajs]
off_ok = (len(trajs) == 1 and trajs[0][1] == [20.0, 21.0] and not mt
          and a["mode"] == "joint"
          and any(": 回放 2 个路点" in x for x in rn.runlog.lines))
lo, rn, trajs, mt = mk_loop(mk_cfg(True))
lo.play_action("B4_place")
a = rn.runlog.of("action")[0]
on_ok = (not trajs and [m[0] for m in mt] == ["B4_place·直线p0", "B4_place·直线p1"]
          and [m[1] for m in mt] == [[20.0, 0.0, 0.0], [21.0, 0.0, 0.0]]
          and mt[0][3].get("tol_xy_mm") == 2.5 and mt[0][3].get("tol_z_mm") == 3.0
          and a["mode"] == "linear" and a["status"] == "ok"
          and any(": 直线回放 2 个路点" in x for x in rn.runlog.lines))
report("S2 关=关节回放(_traj,原行为);开=逐路点走笛卡尔直线(move_target,示教位姿"
       "+放置容差);日志/事件模式随之区分", off_ok and on_ok,
       f"关: {off_info} | 开: {[m[0] for m in mt]}")

lo, rn, trajs, mt = mk_loop(mk_cfg(True, wait=True))
lo.play_action("B4_place")
report("S3 路点到点等待照常生效(等待点断段,等完再走下一点)",
       [m[0] for m in mt] == ["B4_place·直线p0", "B4_place·直线p1"]
       and any("点2 到点,等 0.01s" in x for x in rn.runlog.lines) and rn.waits == [0.01],
       str([x for x in rn.runlog.lines if "到点" in x]))

# ================= S4 启动PBVS 平移过的路点 =================
D_MM = (12.3, -45.6, 7.8)
lo, rn, trajs, mt = mk_loop(mk_cfg(True))
lo._startup_meas_d = np.array(D_MM) / 1000.0
lo._latch_startup_delta()
lo.play_action("B4_place")
report("S4 启动PBVS 定标后: 直线段的目标是平移后的位姿(示教位姿+Δ)",
       [m[1] for m in mt] == [[20.0 + D_MM[0] / 1000, D_MM[1] / 1000, D_MM[2] / 1000],
                              [21.0 + D_MM[0] / 1000, D_MM[1] / 1000, D_MM[2] / 1000]]
       and not trajs, str([m[1] for m in mt]))

# ================= S5 已在示教位 → 跳过 =================
lo, rn, trajs, mt = mk_loop(mk_cfg(True), at={"position": [20.0, 0.0, 0.0],
                                              "orientation": list(IDQ)})
lo.play_action("B4_place")
report("S5 臂已停在该路点(试跑时常见): 这一点跳过不动,只走后面的点",
       [m[0] for m in mt] == ["B4_place·直线p1"]
       and any("点1 已在示教位,直线段跳过" in x for x in rn.runlog.lines),
       str([m[0] for m in mt]))
lo, rn, trajs, mt = mk_loop(mk_cfg(True), at={"position": [20.0, 0.0, 0.0],
                                              "orientation": [0.0, 0.3826834, 0.0, 0.9238795]})
lo.play_action("B4_place")
report("S5b 位置相同但姿态不同(差 45°): 不算到位,照走直线",
       [m[0] for m in mt] == ["B4_place·直线p0", "B4_place·直线p1"], str([m[0] for m in mt]))

# ================= S6 规划器报"几乎一致" =================
lo, rn, trajs, mt = mk_loop(mk_cfg(True, single=True),
                           at={"position": [20.0015, 0.0015, 0.0],
                               "orientation": list(IDQ)})


def _nz(pos, rpy, name="move", **kw):
    raise RobotError("逆解规划失败: 目标与当前位姿几乎一致(最大关节变化 0.300°),无需运动")


lo.move_target = _nz
e = raises(lambda: lo.play_action("B4_place"), RobotError)
report("S6 位姿差 2mm(超 same_pose 的 1.5mm、在放置容差内)且规划器报『几乎一致』:"
       "按放置容差复核后算到位,不报错", e is None and any("已算到位" in x for x in rn.runlog.lines),
       str(e))
lo, rn, trajs, mt = mk_loop(mk_cfg(True, single=True),
                           at={"position": [20.009, 0.0, 0.0],
                               "orientation": list(IDQ)})
lo.move_target = _nz
e = raises(lambda: lo.play_action("B4_place"), RobotError)
report("S6b 位姿差 9mm(超放置容差)时规划器报『几乎一致』: 照样报错停住",
       e is not None and "几乎一致" in str(e), str(e))

# ================= S7 规划失败: 提示点明开关 =================
lo, rn, trajs, mt = mk_loop(mk_cfg(True))
lo.move_target = lambda *a, **k: (_ for _ in ()).throw(
    RobotError("逆解规划失败: 跳解护栏: 关节最大变化 70.0° > 45°(解分支翻转)"))
e = raises(lambda: lo.play_action("B4_place"), RobotError)
a = rn.runlog.of("action")[0]
report("S7 直线段规划失败: 停线,报错带『直线到达』与退回办法;事件记 error",
       e is not None and "跳解护栏" in str(e) and "『直线到达』" in str(e)
       and "改回关节回放" in str(e) and a["status"] == "error", str(e))

# ================= S8 闸门Δ锚在时重锚优先 =================
lo, rn, trajs, mt = mk_loop(mk_cfg(True))
lo._gate_offset = np.array([0.01, 0.0, 0.0])
lo.play_action("B4_place", reanchor=True)
a = rn.runlog.of("action")[0]
report("S8 有闸门Δ锚(重锚)时仍走重锚: 目标=示教位姿+Δ,模式 reanchor",
       [m[0] for m in mt] == ["B4_place·重锚p0", "B4_place·重锚p1"]
       and mt[0][1] == [20.01, 0.0, 0.0] and a["mode"] == "reanchor", str(mt))

# ================= S8b 颠倒袋转正的那一段不走直线 =================
lo, rn, trajs, mt = mk_loop(mk_cfg(True))
lo._j7_fix_selftest = lambda *a, **k: None   # 启动自检另有回归(假 FK 不带工具轴)
lo.play_action("B4_place", j7_fix=-30.0)
a = rn.runlog.of("action")[0]
report("S8b 段里带 J7 自转(颠倒袋转正): 自动按关节回放(直线规划带不了腕部自转),"
       "不调用直线段,日志说明", len(trajs) == 1 and not mt and a["mode"] == "joint"
       and a["j7_fix_deg"] == -30.0
       and any("本段带颠倒袋转正 —— 按关节回放" in x for x in rn.runlog.lines),
       f"joint={len(trajs)} linear={len(mt)} mode={a['mode']}")

# ================= S9 臂占位(裁剪机构测试) =================
lo, rn, trajs, mt = mk_loop(mk_cfg(True), cls=flow.SimArmLoop)
lo.play_action("B4_place")
pts = [(k.get("name"), k.get("seg_points")) for k in rn.runlog.of("move")]
report("S9 臂占位: 直线回放同样只占位(不读位姿、不规划),按路点数睡",
       pts == [("B4_place", 2)], str(pts))

# ================= S10 右臂循环端到端 =================
lo, rn, trajs, mt = mk_loop(mk_cfg(True))
lo.single_shot, lo.max_cycles = True, 1
lo._startup_pbvs = lambda *a, **k: None
flow.ArmLoop._loop_right(lo)
seq = ([t[0] for t in trajs], [m[0] for m in mt])
report("S10 右臂循环: B3/B5 关节回放不变,只有开了直线的 B4 走直线段,循环照常收口",
       seq == (["B2_pick", "B2_pick", "B3_transfer", "B5_extra"],
               ["B4_place·直线p0", "B4_place·直线p1"])
       and lo.cycles == 1, str(seq))

# ================= S11 接口层(app.py;导入不了就跳过) =================
def t_api():
    try:
        import app as webapp                 # noqa: E402  (需要 fastapi)
        from fastapi import HTTPException    # noqa: E402
    except Exception as e:                               # noqa: BLE001
        report("S11 接口层: 导入 app 失败,跳过", True, f"SKIP({e})")
        return
    try:
        r = webapp.flow_action_linear(webapp.FlowLinearBody(
            arm="armright", action="B4_place", linear=True))
        r2 = webapp.flow_action_linear(webapp.FlowLinearBody(
            arm="armright", action="B4_place", linear=False))
        bad = raises(lambda: webapp.flow_action_linear(webapp.FlowLinearBody(
            arm="armright", action="B9_x", linear=True)), HTTPException)
        bad_arm = raises(lambda: webapp.flow_action_linear(webapp.FlowLinearBody(
            arm="nope", action="B4_place", linear=True)), HTTPException)
        report("S11 接口: POST /api/flow/action/linear 开/关落盘;未知动作/非法臂 400",
               r["ok"] is True and r["linear"] is True and r2["linear"] is False
               and flow_store.load_config()["arms"]["armright"]["actions"][
                   "B4_place"]["linear"] is False
               and bad is not None and bad.status_code == 400
               and bad_arm is not None and bad_arm.status_code == 400)
    finally:
        pass


t_api()

# ================= S12 真实点位: 网页同款逆解做纯运动学直线规划 =================
def t_real_points():
    """对激活方案里示教过的 B3 末点→B4 点(各仓/各层)做直线逆解 —— 只算不动。
    逆解环境不可用(缺 tl_kinematics/URDF)就跳过。"""
    try:
        from cartesian import IkServer, plan_cartesian_path
        from pick_flow import quat_to_rpy_deg
    except Exception as e:                               # noqa: BLE001
        report("S12 真实点位直线可解: 导入逆解失败,跳过", True, f"SKIP({e})")
        return
    try:
        d = flow_store.load_config()["arms"]["armright"]["actions"]
        if not d["B4_place"]["waypoints"]:
            report("S12 真实点位直线可解: 方案里 B4 没有点,跳过", True)
            return
        b3 = d["B3_transfer"]
        tails = (b3.get("bins") or {}).get("tail") or []
        ends = {"左仓": b3["waypoints"][-1] if b3["waypoints"] else None,
                "右仓": tails[-1] if tails else None}
        tg = {"左仓·高位": (d["B4_place"]["waypoints"] or [None])[0],
              "右仓·高位": ((d["B4_place"].get("bins") or {}).get("tail") or [None])[0]}
        for bk, nm in (("L", "左仓"), ("R", "右仓")):
            lw = flow_store.low_waypoints(d["B4_place"], bk)
            if lw:
                tg[nm + "·低位"] = lw[0]
        q = lambda w: [float(v) for v in w["joints_deg"]]
        pe = lambda w: [float(v) for v in w["end_pose"]["position"]]
        qu = lambda w: [float(v) for v in w["end_pose"]["orientation"]]
        worst, n_ok, info = 0.0, 0, []
        for name, tgt in tg.items():
            if tgt is None:
                continue
            cur = ends["左仓" if name.startswith("左仓") else "右仓"]
            if cur is None:
                continue
            out = plan_cartesian_path(
                "armright", q(cur), op="target", target_pos_m=pe(tgt),
                target_rpy_deg=quat_to_rpy_deg(qu(tgt)),
                cur_pos_m=pe(cur), cur_quat=qu(cur))
            traj = out.get("waypoints_deg") or []
            dq = max(abs(a - b) for a, b in zip(traj[-1], q(tgt))) if traj else 999.0
            worst = max(worst, dq)
            n_ok += 1
            info.append(f"{name} {len(traj)}点")
        report(f"S12 真实点位: {n_ok} 组 B3 末点→B4 点的直线逆解全部可解,"
               "末点与示教关节一致(真机走完落回示教位形)", n_ok >= 1 and worst < 0.5,
               f"最大关节差 {worst:.2f}°; " + ", ".join(info))
    except Exception as e:                               # noqa: BLE001
        report("S12 真实点位直线可解", False, f"{type(e).__name__}: {e}")
    finally:
        try:
            IkServer.shutdown()
        except Exception:                                # noqa: BLE001
            pass


t_real_points()

# ================= 收尾 =================
flow_store.FLOWS_DIR, flow_store.ACTIVE_MARK_PATH = REAL_FLOWS, REAL_ACTIVE
same = real_active_sha() == sha_before_all
shutil.rmtree(tmp, ignore_errors=True)
report("S13 测试全程未改动真实激活方案文件", same)
n_fail = sum(1 for _, ok in RESULTS if not ok)
print(f"\n==== {len(RESULTS) - n_fail}/{len(RESULTS)} 通过 ====")
sys.exit(1 if n_fail else 0)
