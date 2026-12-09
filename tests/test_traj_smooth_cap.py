#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""自动吸取笛卡尔段"平滑过点 + 计划限速"回归(2026-12-09):
固件更新后下探/回位一顿一顿(厂商 streaming_waypoint_dwell_s=0.02 让逆解
路点逐段起停),且新固件跟踪误差监控从高速刹车时掐断轨迹(tracking fault)。
解法: 自动吸取的笛卡尔 IK 段传 waypoint_dwell_s=0(连续)+ plan_speed_cap=35
(插值限速 ≤63°/s,落在实测安全带)。本测试守:
1) 桥 _traj_dwell: 缺省沿用厂商值;请求显式带则以请求为准;非 block/不过点→0
2) 桥 _plan_speed: 带 cap 取 min(speed,cap);不带=原速;非法 cap 忽略
3) robot_client.move_robotarm_traj: 两个参数传了才进桥请求;PICK_CARTESIAN_KW 值
4) 调用点: 笛卡尔段(pick_flow._run_seg / flow.move_target)带 **PICK_CARTESIAN_KW;
   关节回放(示教/扫描位/观察位/参考位/tour)都不带
5) 机制(装了厂商库才跑): 同组路点,驻留0.02→多段走停;驻留0→一段;限速35%→
   峰值≤63°/s 且比不限速慢
用法: /usr/bin/python3 -I tests/test_traj_smooth_cap.py
      (带 ROS 环境跑才执行第 5 组机制用例)"""
import ast
import math
import re
import site
import sys
from pathlib import Path

WEB = Path(__file__).resolve().parent.parent
sys.path.append(site.getusersitepackages())
sys.path.insert(0, str(WEB))

FAILS = []


def check(name, cond, detail=""):
    print(("PASS " if cond else "FAIL ") + name
          + (f"  [{detail}]" if detail and not cond else ""))
    if not cond:
        FAILS.append(name)


def _fn_from_module(filename, fn_name):
    """从需要 ROS 环境的模块里单独取出一个纯函数(不 import 整个模块)。"""
    tree = ast.parse((WEB / filename).read_text(encoding="utf-8"))
    for node in tree.body:
        if isinstance(node, ast.FunctionDef) and node.name == fn_name:
            mod = ast.Module(body=[node], type_ignores=[])
            ns = {}
            exec(compile(ast.fix_missing_locations(mod), filename, "exec"), ns)
            return ns[fn_name]
    raise AssertionError(f"{filename} 里没有函数 {fn_name}")


def t_bridge_dwell():
    d = _fn_from_module("camera_bridge.py", "_traj_dwell")
    check("bridge dwell: 缺省沿用厂商值 0.02", d({}, True, 0.02) == 0.02)
    check("bridge dwell: 非阻塞→0", d({"block": 0}, True, 0.02) == 0.0)
    check("bridge dwell: 不连续过点→0", d({}, False, 0.02) == 0.0)
    check("bridge dwell: 请求带 0 → 0(笛卡尔段)", d({"waypoint_dwell_s": 0.0}, True, 0.02) == 0.0)
    check("bridge dwell: 请求带 None 视同 0", d({"waypoint_dwell_s": None}, True, 0.02) == 0.0)
    check("bridge dwell: 负数钳到 0", d({"waypoint_dwell_s": -1}, True, 0.02) == 0.0)
    check("bridge dwell: 请求正值以请求为准", d({"waypoint_dwell_s": 0.05}, True, 0.02) == 0.05)


def t_bridge_plan_speed():
    p = _fn_from_module("camera_bridge.py", "_plan_speed")
    check("bridge cap: 带 cap 取 min(speed,cap)", p(65, {"plan_speed_cap": 35}) == 35)
    check("bridge cap: speed 已低于 cap 用 speed", p(20, {"plan_speed_cap": 35}) == 20)
    check("bridge cap: 不带 cap = 原速", p(65, {}) == 65)
    check("bridge cap: cap=0 视为不限", p(65, {"plan_speed_cap": 0}) == 65)
    check("bridge cap: 非法 cap 忽略", p(65, {"plan_speed_cap": "x"}) == 65)
    check("bridge cap: 负 cap 忽略", p(65, {"plan_speed_cap": -5}) == 65)
    check("bridge cap: 至少 1%", p(65, {"plan_speed_cap": 0.4}) == 65)  # int(0.4)=0→不限


def t_client():
    import robot_client
    kw = robot_client.pick_cartesian_kw
    check("client: pick_cartesian_kw(None) 只平滑不限速",
          kw(None) == {"waypoint_dwell_s": 0.0}, str(kw(None)))
    check("client: pick_cartesian_kw(35) = 平滑 + 限速 35",
          kw(35) == {"waypoint_dwell_s": 0.0, "plan_speed_cap": 35}, str(kw(35)))
    check("client: cap<=0/非法 = 不限速",
          kw(0) == kw(-5) == kw("x") == kw(None) == {"waypoint_dwell_s": 0.0})
    check("client: cap 钳位到 1..100", kw(500)["plan_speed_cap"] == 100)
    check("client: 每次返回新 dict(调用方可安全改)",
          kw(35) is not kw(35))
    sent = []

    def fake_post(path, body, read_timeout=None):
        sent.append(body)
        return {"ok": True, "stage": "result", "message": "ok"}
    orig = robot_client._bridge_post
    robot_client._bridge_post = fake_post
    try:
        rob = object.__new__(robot_client.TianlianRobot)
        rob.move_robotarm_traj("armleft", [[0.0] * 7, [1.0] * 7], 1, 5.0, 65)   # 关节回放
        rob.move_robotarm_traj("armleft", [[0.0] * 7, [1.0] * 7], 1, 5.0, 65,
                               **kw(35))                                          # 笛卡尔
        rob.move_robotarm_traj("armleft", [[0.0] * 7], 1, 5.0, 65,
                               waypoint_dwell_s=-3, plan_speed_cap=0)            # 边界
    finally:
        robot_client._bridge_post = orig
    check("client: 关节回放不带这两个键",
          "waypoint_dwell_s" not in sent[0] and "plan_speed_cap" not in sent[0])
    check("client: 笛卡尔带 dwell=0 + cap=35",
          sent[1].get("waypoint_dwell_s") == 0.0 and sent[1].get("plan_speed_cap") == 35)
    check("client: speed 仍是原速(限速只在桥内插值)", sent[1]["speed"] == 65)
    check("client: 负 dwell 钳 0、cap=0 不进 body",
          sent[2].get("waypoint_dwell_s") == 0.0 and "plan_speed_cap" not in sent[2])


def _call_args(src, start):
    depth, i = 1, start
    while i < len(src) and depth:
        depth += (src[i] == "(") - (src[i] == ")")
        i += 1
    return src[start:i - 1]


def t_call_sites():
    """按'所在函数'核对每个 move_robotarm_traj 调用点是否带 PICK_CARTESIAN_KW。"""
    expect = {
        ("pick_flow.py", "scan_once"): False,          # 回放扫描位(关节)
        ("pick_flow.py", "_run_seg"): True,            # 吸取页笛卡尔段
        ("pick_flow.py", "_replay_joints"): False,     # 悬停位/收拢(关节)
        ("pick_flow.py", "_run_inner"): False,         # 回放扫描位(关节)
        ("flow.py", "_traj"): False,                   # 示教动作回放
        ("flow.py", "move_target"): True,              # 流水线全部笛卡尔段
        ("flow.py", "_goto_obs_pose"): False,          # 回观察位(关节)
        ("flow.py", "goto_align_ref"): False,          # 回对准参考位(关节)
        ("tour.py", "move_arm_to"): False,             # 底盘协作到位姿态(关节)
    }
    # 两个笛卡尔调用点: pick_flow._run_seg 写 **pick_cartesian_kw(cfg.get(...));
    # flow.move_target 先算 cart_kw = pick_cartesian_kw(...) 再 **cart_kw
    MARK = ("PICK_CARTESIAN_KW", "pick_cartesian_kw(", "cart_kw")
    seen = {}
    for fn in {k[0] for k in expect}:
        src = (WEB / fn).read_text(encoding="utf-8")
        lines = src.splitlines()
        cur = None
        for i, line in enumerate(lines):
            m = re.match(r"\s*def (\w+)\(", line)
            if m and (len(line) - len(line.lstrip())) <= 4:
                cur = m.group(1)
            if "move_robotarm_traj(" in line and "def move_robotarm_traj" not in line:
                off = sum(len(x) + 1 for x in lines[:i]) + line.index("move_robotarm_traj(") + len("move_robotarm_traj(")
                args = _call_args(src, off)
                seen.setdefault((fn, cur), []).append(
                    any(m in args for m in MARK))
    for (fn, func), want in expect.items():
        got = seen.get((fn, func))
        check(f"调用点 {fn}:{func} {'带' if want else '不带'} PICK_CARTESIAN_KW",
              bool(got) and all(h == want for h in got),
              str(got))
    flow_with = [k for k, v in seen.items() if k[0] == "flow.py" and any(v)]
    check("flow.py 只有 move_target 带(其余关节回放不带)",
          flow_with == [("flow.py", "move_target")], str(flow_with))


def t_config_and_arm_scope():
    """限速值来自『物料检测』页配置 plan_speed_cap;右臂的 move_target 不限速。"""
    import pick_store
    check("config: 默认 35、钳位 5..100、存成整数",
          pick_store.DEFAULTS.get("plan_speed_cap") == 35
          and pick_store._CLAMP.get("plan_speed_cap") == (5, 100))
    orig_cfg = Path(pick_store.__file__).with_name("pick_data") / "pick_config.json"
    orig_load, orig_save = pick_store.load_config, pick_store.save_config
    mem = {}
    pick_store.load_config = lambda: dict(mem)
    pick_store.save_config = lambda c: mem.update(c)
    try:
        c = pick_store.update_config({"plan_speed_cap": 999})
        check("config: 超范围钳到 100 且为 int", c["plan_speed_cap"] == 100
              and isinstance(c["plan_speed_cap"], int), repr(c["plan_speed_cap"]))
        c = pick_store.update_config({"plan_speed_cap": 1})
        check("config: 低于下限钳到 5", c["plan_speed_cap"] == 5, repr(c["plan_speed_cap"]))
        c = pick_store.update_config({"plan_speed_cap": 47.6})
        check("config: 小数四舍五入成整数", c["plan_speed_cap"] == 48,
              repr(c["plan_speed_cap"]))
    finally:
        pick_store.load_config, pick_store.save_config = orig_load, orig_save
    # flow.move_target: 左臂带 cap、右臂不带 —— 用真实 ArmLoop + 桩,只看下发给桥的参数
    import flow
    seen = {}

    class _R:
        def move_robotarm_traj(self, arm, traj, block, timeout, speed, **kw):
            seen[arm] = kw
    class _RL:
        def event(self, *a, **k): pass
        def line(self, s): pass
    orig = (flow.plan_cartesian_path, pick_store.load_config)
    try:
        for arm in ("armleft", "armright"):
            rn = flow.FlowRunner(); rn.robot = _R(); rn.runlog = _RL()
            rn.cfg = {"move": {"move_timeout_s": 30.0, "xy_res_tol_mm": 8.0,
                               "z_res_tol_mm": 5.0}}
            lo = flow.ArmLoop(rn, arm)
            lo.end_pose = lambda: {"position": [0.1, 0.2, 0.3],
                                   "orientation": [0, 0, 0, 1]}
            lo.q_deg = lambda: [0.0] * 7
            flow.plan_cartesian_path = lambda *a, **k: {"waypoints_deg": [[0.0] * 7] * 6}
            pick_store.load_config = lambda: {"plan_speed_cap": 35}
            lo.move_target([0.1, 0.2, 0.3], [0.0, 0.0, 0.0], "t")   # 目标=当前位: 只看下发的参数
        check("flow.move_target: 左臂带 平滑+限速35",
              seen.get("armleft") == {"waypoint_dwell_s": 0.0, "plan_speed_cap": 35},
              str(seen.get("armleft")))
        check("flow.move_target: 右臂只平滑、不限速",
              seen.get("armright") == {"waypoint_dwell_s": 0.0}, str(seen.get("armright")))
        # pick_flow._run_seg 读同一配置
        import pick_flow as pf
        arm = _R()
        j = object.__new__(pf.PickJob)
        j.robot, j.cfg, j.arm = arm, {"move_timeout_s": 30.0, "plan_speed_cap": 35,
                                      "xy_res_tol_mm": 8.0, "z_res_tol_mm": 5.0}, "armleft"
        j.dry_run, j._path = False, []          # _path: 原路返回用的来路记录
        j._check_abort = lambda: None; j._set_phase = lambda p, pc: None
        j._say = lambda m: None
        j._plan_seg = lambda pos, rpy: [[0.0] * 7] * 6
        j._end_pose = lambda: {"position": [0.11, 0.2, 0.3],
                               "orientation": [0, 0, 0, 1]}
        import speed_store
        orig_sp = speed_store.get_speed; speed_store.get_speed = lambda a: 65
        try:
            seen.clear(); j._run_seg("direct", [0.11, 0.2, 0.3], [0.0, 0.0, 0.0], 80)
        finally:
            speed_store.get_speed = orig_sp
        check("pick_flow._run_seg: 读本页配置(平滑+限速35)",
              seen.get("armleft") == {"waypoint_dwell_s": 0.0, "plan_speed_cap": 35},
              str(seen.get("armleft")))
    finally:
        flow.plan_cartesian_path, pick_store.load_config = orig
    html = (WEB / "static" / "index.html").read_text(encoding="utf-8")
    js = (WEB / "static" / "app.js").read_text(encoding="utf-8")
    check("ui: 页面有 吸取限速% 输入框且 JS 已接(回填+保存)",
          'id="pkPlanCap"' in html and html.count("吸取限速%") == 1
          and "pkPlanCap').value = c.plan_speed_cap" in js
          and "plan_speed_cap: +document.getElementById('pkPlanCap').value" in js)


def t_mechanism():
    """厂商库真跑: 同组逆解路点(直线典型形状),验证平滑与限速的实际效果。"""
    try:
        from fd_arm_api.trajectory_interpolator import (
            interpolate_trajectory_smooth, motion_limits_from_speed_percent)
    except Exception as e:                                # noqa: BLE001
        print(f"SKIP mechanism(无厂商库: {type(e).__name__})")
        return
    import numpy as np
    q0 = np.array([-109.5, -65.8, -6.2, 35.6, 26.4, 119.3, 108.0])
    q1 = q0 + np.array([12.0, -20.0, -4.0, 38.0, -9.0, -25.0, -8.0])
    wps = [((q0 + (q1 - q0) * (k / 15)) + np.sin(k / 15 * math.pi) * 2.0).tolist()
           for k in range(1, 16)]
    W = [[math.radians(v) for v in w] for w in wps]
    q0r = [math.radians(v) for v in q0.tolist()]

    def stats(pct, dwell):
        mv, ma = motion_limits_from_speed_percent(pct)
        D = np.array(interpolate_trajectory_smooth(
            W, q0r, mv, ma, dt=0.01, through_waypoints=True, waypoint_dwell_s=dwell))
        sp = (np.abs(np.degrees(np.diff(D, axis=0))) / 0.01).max(axis=1)
        moving = sp > 0.05 * sp.max()
        runs, prev = 0, True
        for m in moving:
            if m and not prev:
                runs += 1
            prev = m
        return runs, sp.max(), (len(D) - 1) * 0.01
    r_dwell = stats(65, 0.02)
    r_smooth = stats(65, 0.0)
    r_cap = stats(35, 0.0)
    check("机制: 驻留 0.02 → 走停多段(≥10)", r_dwell[0] >= 10, str(r_dwell))
    check("机制: 驻留 0 → 一段连续", r_smooth[0] == 1, str(r_smooth))
    # 合成路点的峰值(81°/s)比真实逆解直线(115~117°/s)低,只断言"高于安全带"
    check("机制: 平滑@65% 峰值高于安全带 63°/s(不限速会进故障区)",
          r_smooth[1] > 63.5, str(r_smooth))
    check("机制: 限速 35% 峰值 ≤63°/s(安全带)", r_cap[1] <= 63.5, str(r_cap))
    check("机制: 限速 35% 仍是一段连续", r_cap[0] == 1, str(r_cap))
    check("机制: 限速比不限速慢", r_cap[2] > r_smooth[2],
          f"cap={r_cap[2]:.2f}s smooth={r_smooth[2]:.2f}s")


def main():
    t_bridge_dwell()
    t_bridge_plan_speed()
    t_client()
    t_call_sites()
    t_config_and_arm_scope()
    t_mechanism()
    print()
    if FAILS:
        print(f"FAILED {len(FAILS)}: {FAILS}")
        sys.exit(1)
    print("ALL PASS")


if __name__ == "__main__":
    main()
