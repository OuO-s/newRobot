#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""整箱吸取·安全返回回归(2026-11-30/12-01):
1) R_to_quat/rpy_to_quat 数值正确(预检/位姿比较靠它)
2) 吸完原路返回: 返回目标 = 实跑下探段的逆序 + 下探前位姿;direct 即
   "袋位→扫描位"一段直线;不出现任何下探时没走过的目标
3) 返回途中规划失败 → 立即停,之后零运动
4) 干跑不返回
5) 独立"回扫描位"(return_only): 一段直线到扫描位末端位姿;关节位形
   接近才收拢,偏离大则只告警不动
6) precheck_rows 可达标注(打桩 plan_cartesian_path)
用虚拟臂(会"走到"规划目标)跑真实的 _run_seg/_run_inner,不替换它们。
用法: /usr/bin/python3 -I tests/test_pick_return_safety.py"""
import math
import site
import sys
import threading
from collections import deque
from pathlib import Path

import numpy as np

sys.path.append(site.getusersitepackages())
sys.path.insert(0, str(Path(__file__).resolve().parent.parent))
import pick_flow as pf                     # noqa: E402
import pick_store                          # noqa: E402

FAILS = []


def check(name, cond, detail=""):
    print(("PASS " if cond else "FAIL ") + name
          + (f"  [{detail}]" if detail and not cond else ""))
    if not cond:
        FAILS.append(name)


def close(a, b, tol=1e-9):
    return len(a) == len(b) and all(abs(x - y) <= tol for x, y in zip(a, b))


# ---------------------------------------------------------------- 1) 四元数
def t_quat():
    rng = np.random.default_rng(7)
    worst = 0.0
    for _ in range(300):
        R = pf.rpy_deg_to_R(*rng.uniform(-180, 180, 3))
        worst = max(worst, float(np.abs(pf.quat_to_R(*pf.R_to_quat(R)) - R).max()))
    check("quat: R→q→R 往返(300 随机旋转)", worst < 1e-9, f"max err {worst:.2e}")
    rpy = [90.63, -11.28, -1.32]
    q = pf.rpy_to_quat(rpy)
    back = pf.R_to_rpy_deg(pf.quat_to_R(*q))
    check("quat: rpy→q→rpy(现场对准姿态)", close(back, rpy, 1e-6), str(back))


# ---------------------------------------------------------------- 虚拟臂
SCAN_Q = [-118.7, -82.1, -2.9, 85.9, 27.1, 88.3, 96.0]
SCAN_POS = [0.108, 0.285, 0.606]
SCAN_RPY = [90.6, -11.3, -1.3]
ROWS = [{"order": 1, "layer": 0, "cls": "back", "conf": 0.9, "z_mm": 300,
         "p_base": [0.041, -0.274, 0.804]},
        {"order": 2, "layer": 1, "cls": "back", "conf": 0.9, "z_mm": 300,
         "p_base": [-0.035, -0.273, 0.416]}]


def mk_cfg(**over):
    cfg = {"arm": "armleft", "hover_mm": 6.0, "cruise_clearance_mm": 40.0,
           "residual_mm": [1.64, 89.62, 0.0], "per_bag_residual_mm": {},
           "press_mm": 5.0, "max_press_mm": 10.0, "hold_s": 0.0,
           "settle_s": 0.0, "align": None, "max_horiz_m": 0.8,
           "max_dz_m": 0.35, "xy_res_tol_mm": 8.0, "z_res_tol_mm": 5.0,
           "move_timeout_s": 60.0, "motion_mode": "direct",
           "return_mode": "safe", "vacuum": {"mode": "manual"},
           "scan_pose": {"joints_deg": list(SCAN_Q), "created": "t",
                         "end_pose": {"position": list(SCAN_POS),
                                      "orientation": pf.rpy_to_quat(SCAN_RPY)}},
           "hover_pose": None, "conf": 0.5}
    cfg.update(over)
    return cfg


class FakeArm:
    """pos/quat 随 move_robotarm_traj 跳到最近一次规划目标;记录每次运动。"""

    def __init__(self, pos, rpy, joints):
        self.pos, self.rpy = list(pos), list(rpy)
        self.joints, self.moves, self.plans = list(joints), [], []
        self.fail_when = None             # fn(name, pos, rpy) → True 表示逆解失败
        self.trajs = []

    def plan(self, job, pos, rpy):
        name = job.phase
        bad = bool(self.fail_when and self.fail_when(name, list(pos), list(rpy)))
        self.plans.append((name, [float(v) for v in pos], [float(v) for v in rpy], bad))
        if bad:
            raise pf.RobotError("逆解规划失败: stub")
        self._next = list(pos), list(rpy)
        return [[0.0] * 7] * 6

    def move_robotarm_traj(self, arm, traj, block, timeout, speed):
        self.trajs.append([list(w) for w in traj])
        if hasattr(self, "_next"):
            self.pos, self.rpy = self._next
            del self._next
        else:                              # 关节回放: 关节跳到目标,位姿按目标关节算
            self.joints = [float(v) for v in traj[-1]]
        self.moves.append([round(v, 4) for v in self.pos])

    def get_end_poses(self):
        return {"armleft": {"position": list(self.pos),
                            "orientation": pf.rpy_to_quat(self.rpy)}}

    def get_joint_angles(self):
        return {"armleft": list(self.joints)}


def mk_job(cfg, arm, **kw):
    j = object.__new__(pf.PickJob)
    j.robot, j.provider, j.cfg, j.arm = arm, None, cfg, "armleft"
    j.bag_index, j.press_mm, j.hold_s = kw.get("bag_index"), None, None
    j.dry_run = bool(kw.get("dry_run", False))
    j.use_last_scan = bool(kw.get("use_last_scan", True))
    j.return_only = bool(kw.get("return_only", False))
    j.abort_event = threading.Event()
    j.phase, j.pct, j.error, j.result = "init", 0, None, None
    j.log, j.started_at, j._done, j._path = deque(maxlen=300), 0.0, False, []
    j._plan_seg = lambda pos, rpy: arm.plan(j, pos, rpy)
    return j


def with_scan(fn):
    """临时替换 load_last_scan / load_handeye_T(测试用)。"""
    orig_l, orig_h = pick_store.load_last_scan, pick_store.load_handeye_T
    pick_store.load_last_scan = lambda: {"rows": [dict(r) for r in ROWS],
                                         "saved_at": "t"}
    pick_store.load_handeye_T = lambda: np.eye(4)
    try:
        return fn()
    finally:
        pick_store.load_last_scan, pick_store.load_handeye_T = orig_l, orig_h


def ret_plans(arm):
    return [(n, p, r) for n, p, r, _bad in arm.plans if n.startswith("return")]


# ---------------------------------------------------------------- 2) 原路返回
def t_return_direct():
    def run():
        cfg = mk_cfg()
        arm = FakeArm(SCAN_POS, SCAN_RPY, SCAN_Q)
        j = mk_job(cfg, arm, bag_index=2)
        j.run()
        check("direct: 任务成功", j.phase == "done", f"{j.phase} {j.error}")
        appr = [(p, r) for n, p, r, _bad in arm.plans if not n.startswith("return")]
        ret = ret_plans(arm)
        names = [n for n, *_ in arm.plans]
        check("direct: 下探段 = direct + press", [n for n, *_ in arm.plans
                                                   if not n.startswith("return")]
              == ["direct", "press"], str(names))
        check("direct: 返回段名顺序", [n for n, *_ in ret]
              == ["return-1", "return-2"], str(names))
        # 逆序: 先退 press 回 aim,再一段直线回下探前位姿
        check("direct: return-1 = 下探终点(aim,先把下压量退回来)",
              close(ret[0][1], appr[0][0], 1e-9) and close(ret[0][2], appr[0][1], 1e-6),
              str(ret[0]))
        check("direct: return-2 = 下探前位姿(扫描位)",
              close(ret[1][1], SCAN_POS, 1e-9) and close(ret[1][2], SCAN_RPY, 1e-6),
              str(ret[1]))
        check("direct: 返回目标全部来自下探来路",
              all(any(close(p, a[0], 1e-9) for a in appr) or close(p, SCAN_POS, 1e-9)
                  for _, p, _ in ret), str([p for _, p, _ in ret]))
        # "原地竖直抬起"那种目标是下探没走过的 —— 必须不出现
        lifted = [p for _, p, _ in ret
                  if abs(p[0] - appr[0][1][0]) < 1e-9 and abs(p[1] - appr[0][1][1]) < 1e-9
                  and abs(p[2] - appr[0][1][2]) > 1e-3]
        check("direct: 无'原地竖直抬起'目标", not lifted, str(lifted))
        check("direct: 最终停在扫描位", close(arm.pos, SCAN_POS, 1e-9), str(arm.pos))
        check("direct: result.returned", (j.result or {}).get("returned") is True)
        check("direct: 规划次数 = 下探 2 + 返回 2", len(arm.plans) == 4, str(len(arm.plans)))
    with_scan(run)


def t_return_corridor():
    def run():
        cfg = mk_cfg(motion_mode="corridor", press_mm=0.0)
        arm = FakeArm(SCAN_POS, SCAN_RPY, SCAN_Q)
        j = mk_job(cfg, arm, bag_index=2)
        j.run()
        check("corridor: 任务成功", j.phase == "done", f"{j.phase} {j.error}")
        appr = [(p, r) for n, p, r, _bad in arm.plans if not n.startswith("return")]
        ret = ret_plans(arm)
        # 降段目标 = 当前位置(跳过);其余逆序: 平移 → 升 → 下探前位姿
        want = [appr[1][0], appr[0][0], SCAN_POS]
        got = [p for _, p, _ in ret]
        check("corridor: 返回 = 平移/升 逆序 + 下探前位姿",
              len(got) == len(want) and all(close(g, w, 1e-9) for g, w in zip(got, want)),
              f"{[[round(v, 3) for v in g] for g in got]} vs {[[round(v, 3) for v in w] for w in want]}")
    with_scan(run)


def t_return_none():
    def run():
        cfg = mk_cfg(return_mode="none")
        arm = FakeArm(SCAN_POS, SCAN_RPY, SCAN_Q)
        j = mk_job(cfg, arm, bag_index=2)
        j.run()
        check("none: 不返回(臂留在袋位)", j.phase == "done" and not ret_plans(arm)
              and (j.result or {}).get("returned") is False, str(arm.plans))
    with_scan(run)


# ---------------------------------------------------------------- 3) 返回失败即停
def t_return_fail_stops():
    def run():
        cfg = mk_cfg()
        arm = FakeArm(SCAN_POS, SCAN_RPY, SCAN_Q)

        def fail_when(name, pos, rpy):
            return name.startswith("return") and abs(pos[2] - SCAN_POS[2]) < 1e-6
        arm.fail_when = fail_when           # 回扫描位那一段逆解失败
        j = mk_job(cfg, arm, bag_index=2)
        j.run()
        n_before = len(arm.moves)
        check("fail: 任务判失败", j.phase == "failed" and "逆解规划失败" in (j.error or ""),
              f"{j.phase} {j.error}")
        check("fail: 停在失败段之前(已退 press,未回扫描位)",
              len(ret_plans(arm)) == 2 and len(arm.moves) == 3 and n_before == 3,
              f"plans={len(arm.plans)} moves={len(arm.moves)}")
        check("fail: 无任何兜底/替代路径段", [n for n, *_ in arm.plans].count("return-3") == 0,
              str([n for n, *_ in arm.plans]))
    with_scan(run)


# ---------------------------------------------------------------- 4) 干跑
def t_dry_run():
    def run():
        cfg = mk_cfg()
        arm = FakeArm(SCAN_POS, SCAN_RPY, SCAN_Q)
        j = mk_job(cfg, arm, bag_index=2, dry_run=True)
        j.run()
        check("dry: 成功且臂零运动", j.phase == "done" and not arm.moves,
              f"{j.phase} moves={arm.moves}")
        check("dry: 日志说明跳过返回",
              any("干跑: 跳过安全返回" in m for m in j.log), str(list(j.log)[-3:]))
        check("dry: 不规划返回段", not ret_plans(arm), str([n for n, *_ in arm.plans]))
    with_scan(run)


# ---------------------------------------------------------------- 5) 独立回扫描位
def t_return_only():
    def run():
        cfg = mk_cfg()
        bag_pos = [-0.033, -0.183, 0.422]
        bag_rpy = [90.6, -11.3, -1.3]
        # (a) 关节位形与扫描位接近 → 收拢(微动)
        arm = FakeArm(bag_pos, bag_rpy, [v + d for v, d in zip(SCAN_Q, [3, -2, 1, 2, -1, 4, 2])])
        j = mk_job(cfg, arm, return_only=True)
        j.run()
        ret = ret_plans(arm)
        check("only: 一段直线到扫描位末端位姿", len(ret) == 1
              and close(ret[0][1], SCAN_POS, 1e-9) and close(ret[0][2], SCAN_RPY, 1e-6),
              str(ret))
        check("only: 成功", j.phase == "done", f"{j.phase} {j.error}")
        check("only: 位形接近 → 收拢到示教关节", close(arm.joints, SCAN_Q, 1e-9),
              str(arm.joints))
        check("only: 末位=扫描位", close(arm.pos, SCAN_POS, 1e-9))
        # (b) 位形偏离大 → 不做关节回放,只告警
        arm = FakeArm(bag_pos, bag_rpy, [v + d for v, d in zip(SCAN_Q, [60, 0, 0, 0, 0, 0, 0])])
        j = mk_job(cfg, arm, return_only=True)
        j.run()
        check("only: 位形偏离 60° → 不回放关节", j.phase == "done"
              and not close(arm.joints, SCAN_Q, 1e-9)
              and any("不做关节回放" in m for m in j.log), f"{j.phase} {j.error}")
        check("only: 末位仍在扫描位(笛卡尔)", close(arm.pos, SCAN_POS, 1e-9), str(arm.pos))
    with_scan(run)


def t_return_only_no_scan():
    def run():
        cfg = mk_cfg(scan_pose=None)
        arm = FakeArm(SCAN_POS, SCAN_RPY, SCAN_Q)
        j = mk_job(cfg, arm, return_only=True)
        j.run()
        check("only: 未示教扫描位 → 拒绝且零运动",
              j.phase == "failed" and not arm.moves and not arm.plans,
              f"{j.phase} {j.error}")
    with_scan(run)


def t_same_pose():
    def run():
        arm = FakeArm(SCAN_POS, SCAN_RPY, SCAN_Q)
        j = mk_job(mk_cfg(), arm)
        now = {"position": [0.108, 0.285, 0.606],
               "orientation": pf.rpy_to_quat(SCAN_RPY)}
        check("same: 命中", j._same_pose(now, SCAN_POS, SCAN_RPY))
        # 下压量级(5mm,沿工具轴)必须判"不同" → 原路返回会先把它退回来
        now["position"] = [0.108, 0.280, 0.605]
        check("same: 差 5mm 不命中(下压段不会被跳过)",
              not j._same_pose(now, SCAN_POS, SCAN_RPY))
        now["position"] = [0.108, 0.2845, 0.606]
        check("same: 差 0.5mm 命中", j._same_pose(now, SCAN_POS, SCAN_RPY))
        now["position"] = list(SCAN_POS)
        # 欧拉角 ±180 环绕: 同一姿态的不同数值表示应判同
        check("same: 角差按 ±180 归一",
              j._same_pose(now, SCAN_POS, [90.6, -11.3, 358.7]))
        check("same: 角差 3° 不命中(默认 1°)",
              not j._same_pose(now, SCAN_POS, [90.6, -11.3, -4.3]))
        check("same: 宽松容差由调用方指定",
              j._same_pose(now, SCAN_POS, [90.6, -11.3, -4.3], rpy_tol_deg=5.0))
    with_scan(run)


# ---------------------------------------------------------------- 6) 预检
def t_precheck():
    orig_plan = pf.plan_cartesian_path
    calls = []

    def fake_plan(arm, q, *, op, target_pos_m=None, target_rpy_deg=None, **kw):
        calls.append((list(target_pos_m), list(target_rpy_deg), list(kw["cur_pos_m"])))
        if target_pos_m[2] > 0.7:
            raise pf.RobotError("超工作空间")
        return {"waypoints_deg": [[0.0] * 7]}

    pf.plan_cartesian_path = fake_plan

    class R:
        def get_joint_angles(self):
            return {"armleft": list(SCAN_Q)}

    try:
        cfg = mk_cfg()
        ep = {"position": list(SCAN_POS), "orientation": pf.rpy_to_quat(SCAN_RPY)}
        out = pf.precheck_rows(R(), cfg, [dict(r) for r in ROWS], ep)
        check("precheck: 不可达/可达标注", out[0].get("reachable") is False
              and out[1].get("reachable") is True)
        check("precheck: 不可达带原因", "超工作空间" in out[0].get("precheck_note", ""))
        aim, rpy, cur = calls[1]
        check("precheck: aim = 袋心 + 残差 + hover",
              close(aim, [-0.035 + 0.00164, -0.273 + 0.08962, 0.416 + 0.006], 1e-9),
              str(aim))
        check("precheck: 无对准时保持当前姿态作目标", close(rpy, SCAN_RPY, 1e-6), str(rpy))
        check("precheck: 起点用扫描位实际末端", close(cur, SCAN_POS, 1e-9))
        # 原始行不被 precheck 之外的键污染
        check("precheck: 行键", set(out[1]) >= {"order", "p_base", "reachable"})
    finally:
        pf.plan_cartesian_path = orig_plan


# ---------------------------------------------------------------- 7) 扫描端点接线
def t_scan_endpoint():
    """真实 /api/pick/scan 处理函数 + 真实逆解预检;只替换取帧与机器人
    (不碰相机/臂),last_scan 指向临时副本。"""
    import asyncio
    import shutil
    import tempfile
    try:
        import app as webapp
    except Exception as e:                                # noqa: BLE001
        print(f"SKIP scan endpoint(导入 app 失败: {e})")
        return
    orig = (webapp.scan_once, webapp._pick_robot, webapp._FLOW,
            webapp.precheck_rows, pick_store.LAST_SCAN_PATH)
    tmp_dir = Path(tempfile.mkdtemp())
    tmp_scan = tmp_dir / "last_scan.json"
    real_scan = pick_store.LAST_SCAN_PATH
    if real_scan.is_file():
        shutil.copy(real_scan, tmp_scan)

    class R:
        def get_joint_angles(self):
            return {"armleft": list(SCAN_Q)}

    class Flow:
        running = False

    def fake_scan(robot, provider, cfg, *, replay, say=None):
        rows = [dict(r) for r in ROWS]
        pick_store.save_last_scan({"rows": rows, "T_base_ee": {
            "position": list(SCAN_POS),
            "orientation": pf.rpy_to_quat(SCAN_RPY)}})
        return {"rows": [dict(r) for r in rows], "rejected": [],
                "image_b64": None, "synced": True,
                "end_pose": {"position": list(SCAN_POS),
                             "orientation": pf.rpy_to_quat(SCAN_RPY)}}

    orig_load = pick_store.load_config
    try:
        pick_store.LAST_SCAN_PATH = tmp_scan
        webapp.scan_once, webapp._pick_robot, webapp._FLOW = fake_scan, (lambda: R()), Flow()

        # (a) 预检关: 行里不该有 reachable
        pick_store.load_config = lambda: mk_cfg(precheck_after_scan=False)
        out = asyncio.run(webapp.pick_scan(webapp.PickScanBody(replay=False)))
        check("endpoint: 预检关 → 无 reachable 标注",
              len(out["rows"]) == len(ROWS)
              and all("reachable" not in r for r in out["rows"]), str(out["rows"]))

        # (b) 预检开: 行里带 reachable(真/假由真实逆解决定),无错误
        pick_store.load_config = lambda: mk_cfg(precheck_after_scan=True)
        out = asyncio.run(webapp.pick_scan(webapp.PickScanBody(replay=False)))
        reach = [r.get("reachable") for r in out["rows"]]
        check("endpoint: 预检开 → 每行有 reachable 且无错误",
              len(reach) == len(ROWS) and all(isinstance(v, bool) for v in reach)
              and "precheck_error" not in out, str(reach))
        saved = pick_store.load_last_scan()
        check("endpoint: 预检标注写回 last_scan",
              bool(saved) and all("reachable" in r for r in saved.get("rows", [])))

        # (c) 预检崩了 → 扫描结果照常返回,只在 precheck_error 里说明
        def boom(*a, **k):
            raise RuntimeError("预检内部炸了")
        webapp.precheck_rows = boom
        out = asyncio.run(webapp.pick_scan(webapp.PickScanBody(replay=False)))
        check("endpoint: 预检异常不拖垮扫描",
              len(out["rows"]) == len(ROWS)
              and "RuntimeError" in out.get("precheck_error", "")
              and all("reachable" not in r for r in out["rows"]), str(out.get("precheck_error")))
    finally:
        (webapp.scan_once, webapp._pick_robot, webapp._FLOW,
         webapp.precheck_rows, pick_store.LAST_SCAN_PATH) = orig
        pick_store.load_config = orig_load
        shutil.rmtree(tmp_dir, ignore_errors=True)


def main():
    t_quat()
    t_return_direct()
    t_return_corridor()
    t_return_none()
    t_return_fail_stops()
    t_dry_run()
    t_return_only()
    t_return_only_no_scan()
    t_same_pose()
    t_precheck()
    t_scan_endpoint()
    print()
    if FAILS:
        print(f"FAILED {len(FAILS)}: {FAILS}")
        sys.exit(1)
    print("ALL PASS")


if __name__ == "__main__":
    main()
