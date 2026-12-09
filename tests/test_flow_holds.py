#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""流水线「外部问题 → 暂停等人工 → 恢复」离线回归(2026-12-09 告警中心改造)。
不连机器人/相机/Jetson,不写用户的 logs/flow。

  A 无可吸目标: 没检到 / 重扫仍没有 / 取帧·检测出错 / 能吸的都跳过了
    —— 挂起 + 警报(不停线);补料后「继续」= 重扫接着吸;软停可打断
  B 料量预警(不暂停): 需求口径、同 key 只有一条、够了自动撤、被无目标警报覆盖
  C 裁剪机构故障: 回零/升中间/推①受理/推①等待/推②受理/推②完成/电磁阀
    每个点的 挂起 → 「继续」后重发该步 或 确认后继续;机构还在动时不放行;
    暂停期间手动面板放行标记;软停作废;最后一轮推②失败直接警报
  D 异常停线发警报(急停不发)
  E 启动被裁剪机构拦下: 警报 + 「重新启动」入口(协作启动不带);新启动收旧警报
  F 检测服务连不上 → DepthError(扫描阶段暂停而不是异常停线)
运行: /usr/bin/python3 tests/test_flow_holds.py"""
import copy
import site
import sys
import threading
import time
import urllib.error
from pathlib import Path

sys.path.append(site.getusersitepackages())
sys.path.insert(0, str(Path(__file__).resolve().parent.parent))

import alert_center                     # noqa: E402
import flow                             # noqa: E402
import flow_store                       # noqa: E402
import pick_flow as pf                  # noqa: E402
import pick_store                       # noqa: E402

FAILS = []


def check(name, cond, detail=""):
    print(("PASS " if cond else "FAIL ") + name
          + (f"  [{str(detail)[:400]}]" if detail and not cond else ""))
    if not cond:
        FAILS.append(name)


def mk_center():
    return alert_center.AlertCenter(
        config_path=Path("/nonexistent/alerts.json"))


class _RL:
    def __init__(self):
        self.events, self.lines = [], []

    def event(self, kind, arm=None, **kw):
        self.events.append((kind, arm, kw))

    def line(self, s):
        self.lines.append(s)


SCAN_POS = [0.1296, 0.2845, 0.6362]
SCAN_RPY = [90.63, -11.28, -1.32]


def _row(x, y, z, **kw):
    r = {"p_base": [float(x), float(y), float(z)], "cls": "back",
         "conf": 0.9, "z_mm": 480.0, "index": 1}
    r.update(kw)
    return r


def mk_rows(n=2):
    return pf.order_bags([_row(-0.07 + 0.16 * i, -0.200 - 0.045 * i,
                               0.805 - 0.30 * i, index=i + 1)
                          for i in range(n)])


def mk_pick_cfg(**over):
    cfg = {"arm": "armleft", "hover_mm": 6.0, "cruise_clearance_mm": 40.0,
           "residual_mm": [0, 0, 0], "per_bag_residual_mm": {},
           "press_mm": 0.0, "hold_s": 0.0, "settle_s": 0.0, "align": None,
           "max_horiz_m": 0.8, "max_dz_m": 0.35, "motion_mode": "direct",
           "return_mode": "none", "vacuum": {"mode": "manual"},
           "scan_pose": {"joints_deg": [0.0] * 6}, "hover_pose": None}
    cfg.update(over)
    return cfg


# ============================================================ A. 无可吸目标
def run_scan(scans, cfg, on_hold, *, plan_fail=None, wait_s=8.0):
    """线程里跑真实 ArmLoop.scan_and_pick(真实 FlowRunner.hold + 独立告警中心)。
    scans=每次扫描的结果: list=检到的行;Exception=这次扫描抛它。用完重复最后一份。
    每出现一次新的挂起调一次 on_hold(rn, lo, hold)。"""
    rn = flow.FlowRunner()
    rn.alert_center = mk_center()
    rn.alert_center.register_resumer("flow", rn._resume_from_alert)
    rn._running = True
    rn.robot = object()
    rn.runlog = _RL()
    lo = flow.ArmLoop(rn, "armleft")
    rn.arms = {"armleft": lo}
    lo.end_pose = lambda: {"position": list(SCAN_POS),
                           "orientation": pf.rpy_to_quat(SCAN_RPY)}
    calls, st = [], {"scans": 0, "direct": 0}

    def move_target(pos_m, rpy_deg, name="move", **kw):
        calls.append((name, [round(float(v), 4) for v in pos_m]))
        if name == "direct":
            st["direct"] += 1
            if plan_fail and plan_fail(st["direct"]):
                e = flow.RobotError(f"{name}: 逆解规划失败: IK failed at waypoint 3")
                e.plan_failed = True
                raise e
    lo.move_target = move_target
    rn.vacuum = lambda a, ev, vac=None, hold_s=None: calls.append(("vac", ev))
    rn._calls_ref = calls                      # on_hold 里查"到这一刻臂动过没有"
    orig = (flow.scan_once, pick_store.load_config)

    def fake_scan(robot, provider, pcfg, *, replay, say=None):
        i = st["scans"]
        st["scans"] = i + 1
        sc = scans[min(i, len(scans) - 1)]
        if isinstance(sc, BaseException):
            raise sc
        return {"rows": copy.deepcopy(sc), "rejected": [], "image_b64": None,
                "synced": True, "end_pose": lo.end_pose()}
    flow.scan_once = fake_scan
    pick_store.load_config = lambda: cfg
    box = {}

    def target():
        try:
            lo.scan_and_pick(from_current=True)
        except BaseException as e:                       # noqa: BLE001
            box["err"] = e
    th = threading.Thread(target=target, daemon=True)
    th.start()
    holds, ids = [], set()
    try:
        t0 = time.time()
        while th.is_alive() and time.time() - t0 < wait_s:
            h = rn.manual_check_hold()
            if h is not None and h["signal_id"] not in ids:
                ids.add(h["signal_id"])
                holds.append(h)
                on_hold(rn, lo, h)
            time.sleep(0.01)
        if th.is_alive():
            rn.abort_event.set()
            th.join(5)
        return {"rn": rn, "lo": lo, "calls": calls, "err": box.get("err"),
                "alive": th.is_alive(), "holds": holds, "n_scans": st["scans"]}
    finally:
        flow.scan_once, pick_store.load_config = orig


def resume(rn, lo, h):
    rn.resume_manual_check(signal_id=h["signal_id"], note="已处理")


def t_no_target():
    rows = mk_rows(2)
    cfg = mk_pick_cfg()
    top = rows[0]["label"]

    # ---- A1. 一开始就没检到 → 挂起;补料后继续 → 重扫 → 吸 ----
    snap = {}

    def look(rn, lo, h):
        time.sleep(0.05)                      # 等相位写完
        snap.update(phase=lo.phase, calls=list(rn._calls_ref),
                    sig=rn.alert_center.active()[0], status=rn.status())
        resume(rn, lo, h)
    r = run_scan([[], rows], cfg, look)
    sig = snap.get("sig") or {}
    check("无目标 A1: 没检到 → 挂起(臂零运动、手上无料),相位 wait_no_target",
          r["err"] is None and len(r["holds"]) == 1
          and r["holds"][0]["key"] == "pick_no_target"
          and snap.get("phase") == "wait_no_target"
          and snap.get("calls") == [],
          f"{repr(r['err'])} {r['holds']} {snap.get('calls')}")
    check("无目标 A1: 警报 code=pick_no_target、带暂停登记(owner=flow, action=rescan)、文案让补料",
          sig.get("code") == "pick_no_target" and sig.get("level") == "alarm"
          and sig.get("title") == "无可吸目标"
          and (sig.get("hold") or {}).get("owner") == "flow"
          and (sig.get("hold") or {}).get("action") == "rescan"
          and (sig.get("hold") or {}).get("label") == "▶ 继续(重新扫描)"
          and "请补料" in sig.get("message", "")
          and "流水线已暂停" in sig.get("message", ""), str(sig)[:300])
    check("无目标 A1: status 透出 holds(前端/外部系统据此给「继续」)",
          len((snap.get("status") or {}).get("holds") or []) == 1
          and (snap.get("status") or {})["holds"][0]["key"] == "pick_no_target"
          and (snap.get("status") or {}).get("cutter_manual") is False,
          str((snap.get("status") or {}).get("holds")))
    check("无目标 A1: 继续后重扫 1 次(共 2 次扫描),吸到队首并吸取,警报已收",
          r["n_scans"] == 2 and [c[0] for c in r["calls"]] == ["direct", "vac"]
          and r["rn"].alert_center.active() == []
          and (r["rn"].alert_center.snapshot()["history"][0].get("acked_by")
               == "resume"), f"{r['n_scans']} {r['calls']}")

    # ---- A2. 补了料还是没检到 → 再挂起,是一条新警报(重新提醒) ----
    r = run_scan([[], [], rows], cfg, resume)
    ids = [h["signal_id"] for h in r["holds"]]
    check("无目标 A2: 继续后仍没检到 → 再挂起一次,新信号(两次 id 不同),第三次才吸到",
          len(ids) == 2 and ids[0] != ids[1] and r["err"] is None
          and r["n_scans"] == 3 and [c[0] for c in r["calls"]] == ["direct", "vac"],
          f"{ids} {repr(r['err'])} {r['calls']}")

    # ---- A3. 取帧/深度/检测服务出错(DepthError)→ 同样挂起,原因写进警报 ----
    snap = {}

    def look2(rn, lo, h):
        snap["sig"] = rn.alert_center.active()[0]
        resume(rn, lo, h)
    r = run_scan([pf.DepthError("检测服务无响应(127.0.0.1:7100): refused"),
                  rows], cfg, look2)
    sig = snap.get("sig") or {}
    check("无目标 A3: 扫描抛 DepthError(相机/检测服务)→ 挂起而不是异常停线,原因入警报",
          r["err"] is None and len(r["holds"]) == 1
          and r["holds"][0]["key"] == "pick_no_target"
          and "检测服务无响应" in (sig.get("reason") or "")
          and [c[0] for c in r["calls"]] == ["direct", "vac"],
          f"{repr(r['err'])} {sig.get('reason')}")
    check("无目标 A3: 检测出错时也顺带清掉料量预警(警报已覆盖)",
          r["rn"].alert_center.active("warn") == [])

    # ---- A4. 挂起中软停 → _Abort,挂起信号作废(不留点不动的「继续」) ----
    r = run_scan([[]], cfg, lambda rn, lo, h: rn.abort_event.set())
    check("无目标 A4: 挂起中软停 → _Abort,无真空,挂起与警报都已作废",
          isinstance(r["err"], flow._Abort) and not r["alive"]
          and "vac" not in [c[0] for c in r["calls"]]
          and r["rn"].hold_status() == [] and r["rn"].alert_center.active() == []
          and r["rn"].alert_center.snapshot()["history"][0].get("acked_by") == "stop",
          f"{repr(r['err'])} {r['rn'].alert_center.active()}")

    # ---- A5. 能吸的都跳过了 → 挂起;处理后继续 → 已跳过的全部重新尝试 ----
    snap = {}

    def look3(rn, lo, h):
        if h["key"] != "pick_no_target":
            resume(rn, lo, h)
            return
        snap["sig"] = rn.alert_center.active()[0]
        snap["deferred"] = [d["label"] for d in rn.pick_deferred]
        resume(rn, lo, h)
    r = run_scan([rows], cfg, look3, plan_fail=lambda n: n <= 2)
    sig = snap.get("sig") or {}
    check("全跳过: 两袋各挂起确认后 → 第 3 次挂起『无可吸目标』,警报点名已跳过的袋",
          [h["key"] for h in r["holds"]]
          == ["bag_unreachable", "bag_unreachable", "pick_no_target"]
          and snap.get("deferred") == [rows[0]["label"], rows[1]["label"]]
          and rows[0]["label"] in sig.get("message", "")
          and rows[1]["label"] in sig.get("message", ""), str(snap.get("deferred")))
    check("全跳过: 继续后跳过表清空、重扫,队首重新尝试并吸到(不再是停线)",
          r["err"] is None and r["rn"].pick_deferred == []
          and [c[0] for c in r["calls"]] == ["direct", "direct", "direct", "vac"]
          and r["calls"][-2][1][0] == round(rows[0]["p_base"][0], 4),
          f"{repr(r['err'])} {r['calls']}")

    # ---- A6. 信号 id 不符不放行 ----
    snap = {}

    def wrong(rn, lo, h):
        snap["r"] = rn.resume_manual_check(signal_id=h["signal_id"] + 100)
        time.sleep(0.5)
        snap["still"] = rn.manual_check_hold() is not None
        resume(rn, lo, h)
    r = run_scan([[], rows], cfg, wrong)
    check("无目标: 信号 id 不符 → 不放行并说明,挂起仍在;给对 id 才放行",
          (snap.get("r") or {}).get("resumed") is False
          and "不是当前挂起" in (snap.get("r") or {}).get("note", "")
          and snap.get("still") and r["err"] is None, str(snap.get("r")))


# ============================================================ B. 料量预警
def mk_warn_loop(*, cutter=False, tag="pick", cycles=0, max_cycles=None):
    rn = flow.FlowRunner()
    rn.alert_center = mk_center()
    rn.cfg = {"cutter": {"enabled": cutter}, "arms": {"armleft": {}}}
    lo = flow.ArmLoop(rn, "armleft")
    lo._pick_tag, lo.cycles, lo.max_cycles = tag, cycles, max_cycles
    lo.say = lambda m: None
    return rn, lo


def t_low_material():
    cases = [
        ("经典·连续·pick1", dict(), {"per": 1, "idx": 1, "need_this": 1, "rounds_left": None, "need": 2}),
        ("裁剪·连续·pick2", dict(cutter=True, tag="pick2"), {"per": 2, "idx": 2, "need_this": 1, "rounds_left": None, "need": 3}),
        ("裁剪·3 轮·第 2 轮 pick1", dict(cutter=True, cycles=1, max_cycles=3), {"per": 2, "idx": 1, "need_this": 2, "rounds_left": 2, "need": 4}),
        ("裁剪·3 轮·第 2 轮 pick2", dict(cutter=True, tag="pick2", cycles=1, max_cycles=3), {"per": 2, "idx": 2, "need_this": 1, "rounds_left": 2, "need": 3}),
        ("裁剪·最后一轮 pick2", dict(cutter=True, tag="pick2", cycles=2, max_cycles=3), {"per": 2, "idx": 2, "need_this": 1, "rounds_left": 1, "need": 1}),
        ("经典·单臂测试 1 轮", dict(cycles=0, max_cycles=1), {"per": 1, "idx": 1, "need": 1}),
        ("经典·标签不规范 → 按 pick1", dict(tag="weird", cycles=0, max_cycles=2), {"idx": 1, "need": 2}),
    ]
    for name, kw, want in cases:
        _, lo = mk_warn_loop(**kw)
        d = lo.pick_material_need()
        check(f"料量口径: {name} → {want}", all(d.get(k) == v for k, v in want.items()), str(d))

    rn, lo = mk_warn_loop()                       # 经典·连续: 本轮 1 + 下一轮 1 = 需 2
    check("料量预警: 够了不发", lo._warn_low_material(2) is None
          and rn.alert_center.active() == [])
    s1 = lo._warn_low_material(1)
    check("料量预警: 只剩 1 袋(需 2)→ 发 1 条 warn(不挂起),文案点明还差几袋",
          s1 is not None and s1["level"] == "warn"
          and s1["code"] == "pick_low_material" and s1["title"] == "料量不足"
          and "可吸 1 袋" in s1["message"] and "还差 1 袋" in s1["message"]
          and "不暂停" in s1["message"] and s1.get("hold") is None, str(s1)[:200])
    s2 = lo._warn_low_material(1)
    check("料量预警: 每次扫描都发也不刷屏 —— 同 key 刷新同一条(新文案只留最新)",
          s2["id"] == s1["id"] and s2["count"] == 2
          and len(rn.alert_center.active()) == 1, str(s2)[:120])
    rn.clear_warning("pick_low_material")
    lo._warn_low_material(3)
    check("料量预警: 人工补上料后自动撤掉(不用确认)", rn.alert_center.active() == []
          and rn.alert_center.snapshot()["history"][0].get("acked_by") == "flow")
    lo._warn_low_material(1)
    # 流水线没在运行(_running=False): hold 无从挂起,直接抛 _Abort —— 但警报已发出,
    # 之前的料量预警已被它覆盖(这条用例只验这一点)
    rn.runlog, rn.arms = _RL(), {"armleft": lo}
    lo.set_phase = lambda p: None
    try:
        lo._hold_no_target(reason="检测为空")
    except flow._Abort:
        pass
    check("料量预警: 箱空了的警报一出,预警随即收掉(被警报覆盖)",
          [s["code"] for s in rn.alert_center.active("warn")] == [])


# ============================================================ C. 裁剪机构故障
import cutter_client                     # noqa: E402


class _Stall(flow.CutterError):
    """推杆没推到底的替身(仅在 cutter_client 还没有 CutterStall 时用;按类名兜底)。"""

    def __init__(self, msg, lift_moved=False):
        super().__init__(msg)
        self.lift_moved = lift_moved


_Stall.__name__ = "CutterStall"


def stall_err(msg="裁剪[推杆往返(异步)] 去程没到左限位(降速重推后仍未到)",
              lift_moved=False):
    """优先用真实的 cutter_client.CutterStall(签名与 jetson 侧回包一致)。"""
    cls = getattr(cutter_client, "CutterStall", None)
    if cls is not None and cls is not _Stall:
        return cls(msg, lift_moved=lift_moved, retry_speed=60)
    return _Stall(msg, lift_moved=lift_moved)


class FakeCutter:
    """CutterFlow 替身: 记调用;fail[名]=接下来几次抛 CutterError;可设 busy。
    fail_wait_at / stall_wait_at = 第几次 wait(从 1 数)抛 普通故障 / 推杆没推到底。"""
    sim = False
    url = "ws://fake"

    def __init__(self):
        self.calls, self.fail, self.busy = [], {}, False
        self.lift_gate = None                  # 设了 Event: lift_middle 先等它
        self.wait_n = 0
        self.fail_wait_at, self.stall_wait_at = set(), set()
        self.stall_lift_moved = False          # True = 旧版 Jetson 的兜底识别形态

    def _rec(self, name):
        self.calls.append(name)
        k = self.fail.get(name, 0)
        if k:
            self.fail[name] = k - 1
            raise flow.CutterError(f"裁剪[{name}] 模拟失败(超时)")

    def status(self):
        return {"busy": self.busy}

    def stop(self):
        self.calls.append("stop")

    def lift_home_top(self, abort_cb=None):
        self._rec("lift_home_top")

    def lift_middle(self, abort_cb=None):
        if self.lift_gate is not None:
            self.lift_gate.wait(3.0)
        self._rec("lift_middle")

    def begin_push_cycle(self, lift_dir=None, abort_cb=None):
        self._rec(f"begin:{lift_dir}")
        return len(self.calls)

    def wait(self, handle, abort_cb=None):
        self._rec("wait")
        self.wait_n += 1
        if self.wait_n in self.stall_wait_at:
            raise stall_err(lift_moved=self.stall_lift_moved)
        if self.wait_n in self.fail_wait_at:
            raise flow.CutterError("裁剪[推杆往返(异步)] 超时 —— 机构状态未知")

    def valve(self, on, port="C", abort_cb=None):
        self._rec(f"valve:{on}")

    def close(self):
        pass


class FakeHandoff:
    def __init__(self):
        self.fixture, self.events = "EMPTY", []
        self.center_owner = None

    def set_filled(self, by):
        self.events.append(("FILLED", by))
        self.fixture = "FILLED"

    def set_empty(self, by):
        self.events.append(("EMPTY", by))
        self.fixture = "EMPTY"

    def wait_fixture(self, want, loop=None):
        self.events.append(("wait", want))
        if want == "EMPTY" and self.fixture == "FILLED":
            self.set_empty("armright")         # 替身右臂: 等的过程中取走
        if self.fixture != want:
            raise AssertionError(f"等待 {want} 但夹具是 {self.fixture}")

    def enter_center(self, *a, **kw):
        pass

    def exit_center(self, *a, **kw):
        pass

    def wait_center_free(self, *a, **kw):
        pass


def mk_loop(cutter, *, single_shot=True, max_cycles=1, real_vacuum=False):
    """真实 ArmLoop + 真实 FlowRunner.hold,只换硬件原语/_spawn(同步)。"""
    rn = flow.FlowRunner()
    rn.alert_center = mk_center()
    rn.alert_center.register_resumer("flow", rn._resume_from_alert)
    rn._running = True
    rn.robot = object()
    rn.runlog = _RL()
    rn.cfg = {"cutter": {"enabled": True, "middle_revs": 11},
              "gate": {"hold_grab_s": 0.0, "hold_open_s": 0.0},
              "arms": {"armleft": {"actions": {
                  "A2_place": {"waypoints": [{}, {}], "vacuum": None}}}}}
    rn.cutter = cutter
    hand = FakeHandoff()
    rn.handoff = hand
    lo = flow.ArmLoop(rn, "armleft")
    lo.single_shot, lo.max_cycles = single_shot, max_cycles
    calls = []

    def play_action(name, **kw):
        calls.append(f"play:{name}")
        if name == "A2_place" and kw.get("wp_range") == (0, 2) \
                and cutter.lift_gate is not None:
            cutter.lift_gate.set()              # 臂去 A2 点2 了: 让升降线程这时才报错
        return None
    lo.play_action = play_action
    lo.post_grip = lambda slot: calls.append(f"grip:{slot}")
    lo._pick_or_skip = lambda tag, **kw: (calls.append(f"pick:{tag}"),
                                          setattr(lo, "_pick_tag", tag))
    lo._gate_or_skip = lambda *a, **kw: calls.append(f"gate:{a[0]}")
    lo._wait_right_cal = lambda: False
    lo._adopt_shared_startup = lambda: None
    lo._mark_cycle = lambda **kw: calls.append("mark_cycle")
    if not real_vacuum:
        rn.vacuum = lambda arm, ev, vac=None, hold_s=None: calls.append(f"vac:{ev}")
    lo.calls = calls
    lo.async_lift = False

    def _spawn(fn, name):
        if lo.async_lift and name.startswith("cutter-liftmid"):
            threading.Thread(target=fn, daemon=True, name=name).start()
        else:
            fn()
    lo._spawn = _spawn
    rn.arms = {"armleft": lo}
    return rn, lo, hand


def run_loop(rn, lo, on_hold=None, wait_s=8.0):
    box = {}

    def target():
        try:
            lo._loop_left_cutter()
        except BaseException as e:                       # noqa: BLE001
            box["err"] = e
            import traceback
            box["tb"] = traceback.format_exc().strip().splitlines()[-4:]
            print("  !! 左臂线程异常:", repr(e))
            for ln in box["tb"]:
                print("     ", ln)
    th = threading.Thread(target=target, daemon=True)
    th.start()
    holds, ids = [], set()
    t0 = time.time()
    while th.is_alive() and time.time() - t0 < wait_s:
        h = rn.manual_check_hold()
        if h is not None and h["signal_id"] not in ids:
            ids.add(h["signal_id"])
            holds.append(h)
            (on_hold or (lambda rn_, lo_, h: rn_.resume_manual_check()))(rn, lo, h)
        time.sleep(0.01)
    if th.is_alive():
        rn.abort_event.set()
        th.join(5)
    kinds = [k for k, a, kw in rn.runlog.events]
    return {"err": box.get("err"), "alive": th.is_alive(), "holds": holds,
            "kinds": kinds, "calls": lo.calls}


def finish_ok(r, hand):
    return (r["err"] is None and not r["alive"]
            and hand.events and hand.events[-1] == ("FILLED", "armleft")
            and [k for k in r["kinds"] if k == "abort"] == [])


def t_cutter_faults():
    # ---- C0. 一切正常: 没有挂起、没有警报(改动不碰正常编排) ----
    cut = FakeCutter()
    rn, lo, hand = mk_loop(cut)
    r = run_loop(rn, lo)
    check("机构 C0: 机构一切正常 → 零挂起、零警报,一轮照常走完",
          finish_ok(r, hand) and r["holds"] == [] and rn.alert_center.active() == []
          and cut.calls == ["lift_home_top", "lift_middle", "begin:down", "wait",
                            "begin:up", "wait"], f"{r['err']} {cut.calls}")

    # ---- C1. 启动回零失败 → 挂起;继续 → 重发成功 ----
    cut = FakeCutter()
    cut.fail["lift_home_top"] = 1
    rn, lo, hand = mk_loop(cut)
    snap = {}

    def look(rn_, lo_, h):
        snap["hold"] = dict(rn_.manual_check_hold())
        snap["calls"] = list(lo_.calls)
        snap["manual"] = rn_.cutter_manual_ok()
        resume(rn_, lo_, h)
    r = run_loop(rn, lo, look)
    h = snap.get("hold") or {}
    check("机构 C1: 启动回零失败 → 挂起(臂还没动),code=cutter_fault、action=retry、标题点明是哪一步",
          finish_ok(r, hand) and len(r["holds"]) == 1
          and h.get("key") == "cutter_fault" and h.get("code") == "cutter_fault"
          and h.get("action") == "retry"
          and "升降回零" in (h.get("title") or "")
          and snap.get("calls") == ["grip:start"],   # 只有循环首步的夹爪整形,机构/臂都还没动
          f"{r['err']} {h} {snap.get('calls')}")
    check("机构 C1: 「继续」后重发同一步(回零共发了 2 次: 失败 1 + 成功 1),手动面板放行",
          cut.calls[:2] == ["lift_home_top", "lift_home_top"]
          and snap.get("manual") is True and snap.get("hold", {}).get("cutter_manual") is True,
          f"{cut.calls} {snap.get('manual')}")
    st = [(s["step"], s["ok"]) for s in rn._cut_steps if s["step"] == "lift_home"]
    check("机构 C1: 机构步账本: 失败一条 + 重发成功一条",
          st == [("lift_home", False), ("lift_home", True)], str(st))

    # ---- C2. 机构还在动(人工刚用面板发了指令)→ 不放行,说明原因;停了再放行 ----
    cut = FakeCutter()
    cut.fail["lift_home_top"] = 1
    rn, lo, hand = mk_loop(cut)
    snap = {}

    def busy_then_free(rn_, lo_, h):
        if "r1" in snap:
            resume(rn_, lo_, h)
            return
        cut.busy = True
        snap["r1"] = rn_.resume_manual_check(signal_id=h["signal_id"])
        snap["still"] = rn_.manual_check_hold() is not None
        cut.busy = False
        resume(rn_, lo_, h)                    # 机构停住了: 再点继续才放行
    r = run_loop(rn, lo, busy_then_free)
    check("机构 C2: 机构还在执行动作时点继续 → 不放行(说明原因),挂起仍在;停了再放行",
          finish_ok(r, hand) and (snap.get("r1") or {}).get("resumed") is False
          and "还有动作在执行" in (snap.get("r1") or {}).get("note", "")
          and snap.get("still") is True and len(r["holds"]) == 1, str(snap))

    # ---- C3. 升降→中间点失败(吸取期间就报了)→ 吸完第①摞就地挂起(还没去放料区);
    #          人工复位后继续: 不重发升降,直接往下走 ----
    cut = FakeCutter()
    cut.fail["lift_middle"] = 1
    rn, lo, hand = mk_loop(cut)
    snap = {}

    def look3(rn_, lo_, h):
        time.sleep(0.05)
        snap.update(hold=dict(rn_.manual_check_hold()), calls=list(lo_.calls),
                    phase=lo_.phase)
        resume(rn_, lo_, h)
    r = run_loop(rn, lo, look3)
    h = snap.get("hold") or {}
    check("机构 C3: 升降→中间点失败 → 吸完第①摞就挂起(此时还没去 A2、没放料),相位 wait_alert",
          finish_ok(r, hand) and len(r["holds"]) == 1
          and h.get("action") == "continue"
          and "升降→中间点" in (h.get("title") or "")
          and h.get("resume_label") == "▶ 继续(机构已复位)"
          and snap.get("calls") == ["grip:start", "play:A1_transfer", "pick:pick1",
                                   "grip:A1_transfer"]
          and snap.get("phase") == "wait_alert", f"{r['err']} {h} {snap.get('calls')}")
    check("机构 C3: 文案教人怎么复位;继续后不重发升降(只发过 1 次),推①照常",
          "升降台恢复到中间点" in (h.get("fix") or "")
          and cut.calls.count("lift_middle") == 1 and "begin:down" in cut.calls,
          f"{h.get('fix')} {cut.calls}")

    # ---- C3b. 升降失败报得晚(第①摞已经放了才发现)→ 在"等推①"处挂起;
    #          人工复位后继续 = 重发推① ----
    cut = FakeCutter()
    cut.lift_gate = threading.Event()
    cut.fail["lift_middle"] = 1
    rn, lo, hand = mk_loop(cut)
    lo.async_lift = True
    snap = {}

    def look3b(rn_, lo_, h):
        time.sleep(0.05)
        snap.update(hold=dict(rn_.manual_check_hold()), calls=list(lo_.calls),
                    phase=lo_.phase)
        resume(rn_, lo_, h)
    r = run_loop(rn, lo, look3b)
    h = snap.get("hold") or {}
    check("机构 C3b: 升降失败在第①摞放完之后才报 → 在『等推①』处挂起(第2摞已在手)",
          finish_ok(r, hand) and len(r["holds"]) == 1
          and h.get("action") == "retry" and "升降→中间点" in (h.get("title") or "")
          and snap.get("calls", [])[-3:] == ["pick:pick2", "grip:A1_transfer",
                                             "play:A2_place"]
          and snap.get("phase") == "wait_alert", f"{r['err']} {h} {snap.get('calls')}")
    check("机构 C3b: 文案提醒把第①摞放回托盘;继续后才第一次发推①(begin:down 共 1 次)",
          "第1摞在托盘上" in (h.get("fix") or "")
          and cut.calls.count("begin:down") == 1, f"{h.get('fix')} {cut.calls}")

    # ---- C4. 推①受理失败 → 挂起;继续 → 重发 ----
    cut = FakeCutter()
    cut.fail["begin:down"] = 1
    rn, lo, hand = mk_loop(cut)
    snap = {}

    def look4(rn_, lo_, h):
        snap.update(hold=dict(rn_.manual_check_hold()), phase=lo_.phase)
        resume(rn_, lo_, h)
    r = run_loop(rn, lo, look4)
    h = snap.get("hold") or {}
    check("机构 C4: 推①受理失败 → 挂起(action=retry,标题『推①』);继续后重发,共 2 次",
          finish_ok(r, hand) and len(r["holds"]) == 1 and h.get("action") == "retry"
          and "推①" in (h.get("title") or "")
          and cut.calls.count("begin:down") == 2, f"{r['err']} {h} {cut.calls}")

    # ---- C5. 推①没完成(超时/未安全完成)→ 挂起;人工确认机构到位后继续放第②摞 ----
    cut = FakeCutter()
    cut.fail_wait_at = {1}                     # 第一次 wait = 推①的等待
    rn, lo, hand = mk_loop(cut)
    snap = {}

    def look5(rn_, lo_, h):
        snap.update(hold=dict(rn_.manual_check_hold()), calls=list(lo_.calls))
        resume(rn_, lo_, h)
    r = run_loop(rn, lo, look5)
    h = snap.get("hold") or {}
    check("机构 C5: 推①未完成 → 挂起(action=continue,不重发);此时只放了第①摞",
          finish_ok(r, hand) and len(r["holds"]) == 1 and h.get("action") == "continue"
          and "推①" in (h.get("title") or "")
          and (snap.get("calls") or []).count("vac:release") == 1
          and (snap.get("calls") or [])[-1] == "play:A2_place", f"{r['err']} {h} {snap.get('calls')}")
    check("机构 C5: 继续后放第②摞、推②、置 FILLED,一轮走完",
          r["calls"].count("vac:release") == 2 and "begin:up" in cut.calls)

    # ---- C6. 推②受理失败 → 挂起;继续 → 重发 ----
    cut = FakeCutter()
    cut.fail["begin:up"] = 1
    rn, lo, hand = mk_loop(cut)
    r = run_loop(rn, lo)
    check("机构 C6: 推②受理失败 → 挂起(两摞都已放);继续后重发推②(共 2 次),置 FILLED",
          finish_ok(r, hand) and len(r["holds"]) == 1
          and r["holds"][0]["action"] == "retry"
          and cut.calls.count("begin:up") == 2
          and r["calls"].count("vac:release") == 2, f"{r['err']} {r['holds']} {cut.calls}")

    # ---- C7. 第 1 轮推②没完成 → 第 2 轮吸完第①摞时就挂起;继续 = 置 FILLED 让
    #          右臂来取 → 取走后升降到中间点 → 回到正常编排 ----
    cut = FakeCutter()
    cut.fail_wait_at = {2}                     # 第二次 wait = 第 1 轮推②的完成等待
    rn, lo, hand = mk_loop(cut, single_shot=False, max_cycles=2)
    snap = {}

    def look7(rn_, lo_, h):
        time.sleep(0.05)
        snap.update(hold=dict(rn_.manual_check_hold()), calls=list(lo_.calls),
                    filled=[e for e in hand.events if e[0] == "FILLED"])
        resume(rn_, lo_, h)
    r = run_loop(rn, lo, look7)
    h = snap.get("hold") or {}
    check("机构 C7: 上一轮推②没完成 → 第 2 轮吸完第①摞(还没去 A2)就挂起,此时没置过 FILLED",
          finish_ok(r, hand) and len(r["holds"]) == 1
          and "推②" in (h.get("title") or "")
          and h.get("resume_label") == "▶ 继续(右臂来取)"
          and snap.get("filled") == []
          # 第 1 轮 A2 走了 4 段;第 2 轮到挂起时只走了 A1+吸取,还没去 A2
          and (snap.get("calls") or []).count("play:A2_place") == 4
          and (snap.get("calls") or [])[-3:] == ["play:A1_transfer", "pick:pick1",
                                                "grip:A1_transfer"],
          f"{r['err']} {h} {snap.get('calls')}")
    check("机构 C7: 继续后置 FILLED → 右臂取走(EMPTY)→ 升降到中间点 → 第 2 轮走完并置 FILLED",
          [e for e in hand.events].count(("FILLED", "armleft")) == 2
          and ("wait", "EMPTY") in hand.events
          and cut.calls.count("lift_middle") == 2
          and r["calls"].count("mark_cycle") == 2, f"{hand.events} {cut.calls}")

    # ---- C8. 最后一轮推②失败: 没有下一轮来接 → 直接发一条警报(不带暂停) ----
    cut = FakeCutter()
    cut.fail_wait_at = {2}                     # 最后一轮推②的完成等待失败
    rn, lo, hand = mk_loop(cut)
    r = run_loop(rn, lo)
    act = rn.alert_center.active()
    check("机构 C8: 最后一轮推②失败 → 循环正常收尾,但发 cutter_fault 警报(不带暂停):没置 FILLED",
          r["err"] is None and not r["alive"] and r["holds"] == []
          and len(act) == 1 and act[0]["code"] == "cutter_fault"
          and act[0].get("hold") is None and "没置 FILLED" in act[0]["message"]
          and ("FILLED", "armleft") not in hand.events, f"{r['err']} {act}")

    # ---- C11. 推①没推到底(推杆去程没到左限位,CutterStall): 机构状态确定 ——
    #          人工清完卡料后「继续」= 重发推①(联动降)再等一遍 ----
    cut = FakeCutter()
    cut.stall_wait_at = {1}
    rn, lo, hand = mk_loop(cut)
    snap = {}

    def look11(rn_, lo_, h):
        snap.update(hold=dict(rn_.manual_check_hold()), sig=rn_.alert_center.active()[0])
        resume(rn_, lo_, h)
    r = run_loop(rn, lo, look11)
    h, sig = snap.get("hold") or {}, snap.get("sig") or {}
    check("推杆没推到底 C11: 推①卡推 → 挂起(标题『推杆没推到底』,action=retry),原因带 Jetson 的 why",
          finish_ok(r, hand) and len(r["holds"]) == 1 and h.get("action") == "retry"
          and "推杆没推到底" in (h.get("title") or "")
          and h.get("resume_label") == "▶ 继续(重发这一步)"
          and "去程没到左限位" in (sig.get("reason") or ""),
          f"{r['err']} {h}")
    check("推杆没推到底 C11: 文案不要求人工复位升降台;继续后重发推①(begin:down 共 2 次),等两遍",
          "升降台恢复到中间点" not in (h.get("fix") or "")
          and "卡料" in (h.get("fix") or "")
          and cut.calls.count("begin:down") == 2 and cut.calls.count("wait") == 3
          and r["calls"].count("vac:release") == 2, f"{h.get('fix')} {cut.calls}")

    # ---- C12. 第 1 轮推②没推到底 → 第 2 轮开头挂起;「继续」= 重发推②(联动升),
    #          完成自动置 FILLED —— 不用人工升升降台,然后右臂来取、本轮照常 ----
    cut = FakeCutter()
    cut.stall_wait_at = {2}
    rn, lo, hand = mk_loop(cut, single_shot=False, max_cycles=2)
    snap = {}

    def look12(rn_, lo_, h):
        time.sleep(0.05)
        snap.update(hold=dict(rn_.manual_check_hold()),
                    filled=[e for e in hand.events if e[0] == "FILLED"],
                    calls=list(lo_.calls))
        resume(rn_, lo_, h)
    r = run_loop(rn, lo, look12)
    h = snap.get("hold") or {}
    check("推杆没推到底 C12: 上一轮推②卡推 → 第 2 轮吸完第①摞就挂起(标题『推杆没推到底(推②)』,重发推②)",
          finish_ok(r, hand) and len(r["holds"]) == 1
          and "推杆没推到底" in (h.get("title") or "") and "推②" in (h.get("title") or "")
          and h.get("resume_label") == "▶ 继续(重发推②)"
          and h.get("action") == "retry" and snap.get("filled") == []
          and "升降台" not in (h.get("fix") or "").replace("升降没动", ""),
          f"{r['err']} {h}")
    check("推杆没推到底 C12: 继续后重发推②(begin:up 共 3 次: 第1轮首发+重发、第2轮自己的)并置 FILLED;"
          "右臂取走、升降到中间点,第 2 轮走完",
          cut.calls.count("begin:up") == 3 and cut.calls.count("wait") == 5   # 含被拦下的那次
          and [e for e in hand.events].count(("FILLED", "armleft")) == 2
          and cut.calls.count("lift_middle") == 2
          and r["calls"].count("mark_cycle") == 2, f"{hand.events} {cut.calls}")

    # ---- C13. 旧版 Jetson 兜底识别的"没推到底"(lift_moved=True: 联动已走完、升降已动)
    #          不重发 —— 按普通故障: 推①处人工确认后继续放第②摞;推②处置 FILLED 让右臂来取 ----
    cut = FakeCutter()
    cut.stall_wait_at = {1}
    cut.stall_lift_moved = True
    rn, lo, hand = mk_loop(cut)
    snap = {}

    def look13(rn_, lo_, h):
        snap.update(hold=dict(rn_.manual_check_hold()))
        resume(rn_, lo_, h)
    r = run_loop(rn, lo, look13)
    h = snap.get("hold") or {}
    check("没推到底 C13: 升降已动过的形态不重发 —— 推①处按普通故障(action=continue),原因仍带『去程没到左限位』",
          finish_ok(r, hand) and len(r["holds"]) == 1 and h.get("action") == "continue"
          and "未完成" in (h.get("title") or "")
          and "去程没到左限位" in (h.get("reason") or "")
          and cut.calls.count("begin:down") == 1, f"{r['err']} {h} {cut.calls}")
    check("没推到底 C13: 文案不写『升降没动』(联动其实已走完),提醒这一摞可能没剪透",
          "升降没动" not in (h.get("fix") or "") and "没剪透" in (h.get("fix") or "")
          and "升降已在最低点" in (h.get("fix") or ""), h.get("fix"))
    cut = FakeCutter()
    cut.stall_wait_at = {2}
    cut.stall_lift_moved = True
    rn, lo, hand = mk_loop(cut, single_shot=False, max_cycles=2)
    snap = {}

    def look13b(rn_, lo_, h_):
        snap["h"] = dict(rn_.manual_check_hold())
        resume(rn_, lo_, h_)
    r = run_loop(rn, lo, look13b)
    h = snap.get("h") or {}
    check("没推到底 C13: 推②处升降已动过 → 人工确认后置 FILLED 让右臂来取(不重发推②: 两轮各一次,共 2 次 begin:up)",
          finish_ok(r, hand) and len(r["holds"]) == 1 and h.get("action") == "continue"
          and h.get("resume_label") == "▶ 继续(右臂来取)"
          and cut.calls.count("begin:up") == 2, f"{r['err']} {h} {cut.calls}")
    check("没推到底 C13: 推②处的文案同样提醒没剪透、不写『升降没动』",
          "没剪透" in (h.get("fix") or "") and "升降没动" not in (h.get("fix") or ""),
          h.get("fix"))

    # ---- C9. 挂起中软停 → _Abort;挂起信号作废,没置 FILLED ----
    cut = FakeCutter()
    cut.fail["lift_home_top"] = 9
    rn, lo, hand = mk_loop(cut)
    r = run_loop(rn, lo, lambda rn_, lo_, h: rn_.abort_event.set())
    check("机构 C9: 挂起中软停 → _Abort,臂线程收尾,挂起与警报作废,没置 FILLED",
          isinstance(r["err"], flow._Abort) and not r["alive"]
          and rn.hold_status() == [] and rn.alert_center.active() == []
          and rn.alert_center.snapshot()["history"][0].get("acked_by") == "stop"
          and hand.events == [], f"{repr(r['err'])} {rn.alert_center.active()}")

    # ---- C10. 电磁阀指令失败 → 挂起;继续 → 重发同一条指令 ----
    for ev, on in (("grab", True), ("release", False)):
        cut = FakeCutter()
        cut.fail[f"valve:{on}"] = 1
        rn, lo, hand = mk_loop(cut, real_vacuum=True)
        snap = {}

        def look10(rn_, lo_, h):
            snap.update(hold=dict(rn_.manual_check_hold()), manual=rn_.cutter_manual_ok())
            rn_.resume_manual_check()
        box = {}
        th = threading.Thread(
            target=lambda: (rn.vacuum(lo, ev, vac={"mode": "valve"},
                                      hold_s=0.0)), daemon=True)
        th.start()
        t0 = time.time()
        while th.is_alive() and time.time() - t0 < 5:
            h = rn.manual_check_hold()
            if h is not None and "hold" not in snap:
                look10(rn, lo, h)
            time.sleep(0.01)
        th.join(2)
        h = snap.get("hold") or {}
        check(f"电磁阀 {ev}: 指令失败 → 挂起(valve_fault,action=retry);继续后重发同一条指令(共 2 次)",
              not th.is_alive() and h.get("code") == "valve_fault"
              and h.get("action") == "retry" and h.get("key") == "valve_fault"
              and cut.calls.count(f"valve:{on}") == 2
              and rn.alert_center.active() == [],
              f"{h} {cut.calls}")
        check(f"电磁阀 {ev}: 放行后不再挂起、真空事件照常落日志",
              [k for k, a, kw in rn.runlog.events if k == "vacuum"] == ["vacuum"]
              and [k for k, a, kw in rn.runlog.events].count("manual_wait") == 1)
    cut = FakeCutter()
    cut.fail["valve:True"] = 1
    rn, lo, hand = mk_loop(cut, real_vacuum=True)
    flags = []
    th = threading.Thread(target=lambda: rn.vacuum(
        lo, "grab", vac={"mode": "valve"}, hold_s=0.0), daemon=True)
    th.start()
    t0 = time.time()
    while th.is_alive() and time.time() - t0 < 5:
        if rn.manual_check_hold() is not None:
            flags.append(rn.cutter_manual_ok())   # 吸取时的阀故障: 可能与升降/推①并行 → 不放行手动面板
            rn.resume_manual_check()
        time.sleep(0.05)
    th.join(2)
    check("电磁阀 grab: 挂起期间不放行裁剪手动面板(可能正与升降/推①并行)",
          flags and all(f is False for f in flags), str(flags))
    rn2, lo2, _ = mk_loop(FakeCutter(), real_vacuum=True)
    rn2.cutter.fail["valve:True"] = 1
    rn2._running = False
    try:
        rn2.vacuum(lo2, "grab", vac={"mode": "valve"}, hold_s=0.0)
        raised = None
    except flow.CutterError as e:
        raised = e
    check("电磁阀: 没在运行(单动作试跑)时无从挂起 → 照旧上抛(试跑报失败)",
          raised is not None, str(raised))


# ============================================================ D/E. 停线警报 / 启动被拦
def t_abort_and_start():
    rn = flow.FlowRunner()
    rn.alert_center = mk_center()
    rn._running, rn.runlog, rn.robot = True, _RL(), object()
    lo = flow.ArmLoop(rn, "armleft")
    rn.arms = {"armleft": lo}
    rn.handoff = FakeHandoff()

    def run_with(exc):
        rn.alert_center.reset()
        rn.abort_event.clear()
        rn._failed = None
        lo._loop = lambda: (_ for _ in ()).throw(exc)
        lo.run()
        return [s["code"] for s in rn.alert_center.active("alarm")]

    codes = run_with(flow.RobotError("跟随轨迹失败: tracking fault: J4 error 6.61 deg"))
    check("停线警报 D1: 臂运动失败停线 → 发 flow_stopped 警报(不带暂停),文案带原因",
          codes == ["flow_stopped"]
          and "tracking fault" in rn.alert_center.active()[0]["message"]
          and rn.alert_center.active()[0].get("hold") is None
          and rn._failed.startswith("跟随轨迹失败"), str(rn.alert_center.active()))
    sig = rn.raise_alert(code="bag_unreachable", message="深度基准差")
    codes = run_with(pf.PickUnreachableError({"order": 1}, reason="深度基准差", signal=sig))
    check("停线警报 D2: 失败前已为同一件事发过信号(深度基准护栏)→ 不重复发 flow_stopped",
          [c for c in codes if c == "flow_stopped"] == [], str(codes))
    rn.abort_event.clear()
    rn._running = True
    rn.alert_center.reset()
    rn.abort("急停")
    check("停线警报 D3: 急停等人工触发的停线不再发警报(人就在按按钮)",
          rn.alert_center.active() == [] and rn._failed == "急停")

    # ---- E. 启动被"裁剪机构连不上"拦下 ----
    cfg = {"cutter": {"enabled": True}}
    orig = (flow_store.load_config, flow_store.readiness)
    flow_store.load_config = lambda: cfg
    flow_store.readiness = lambda c, only=None: {
        "ok": False, "missing": ["裁剪机构不可达 ws://x (timeout) —— 检查 Jetson 上"
                                 " ws_control.py 是否在跑"], "warnings": []}
    try:
        rn = flow.FlowRunner()
        rn.alert_center = mk_center()
        stale = rn.alert_center.raise_alert(code="flow_stopped", source="flow",
                                            message="上一条的停线警报")
        rn.alert_center.set_hold(stale["id"], {"owner": "flow", "action": "retry",
                                               "since": 0})
        rn.alert_center.raise_alert(level="warn", key="pick_low_material",
                                    source="flow", message="旧的料量预警")
        rn.alert_center.raise_alert(code="bag_unreachable", source="pick",
                                    message="物料检测页的信号(不归流水线管)")
        raised = None
        try:
            rn.start(None, only=None, rounds=4)
        except flow.FlowStartBlocked as e:
            raised = e
        act = rn.alert_center.active()
        check("启动 E1: 裁剪机构连不上 → 不启动(FlowStartBlocked),发 cutter_unreachable 警报,"
              "带「重新启动流水线」入口并记住这次的启动参数",
              raised is not None and raised.cutter and "裁剪机构" in str(raised)
              and len(act) == 2 and act[0]["code"] == "cutter_unreachable"
              and act[0]["level"] == "alarm"
              and (act[0].get("hold") or {}).get("owner") == "flow_restart"
              and (act[0].get("hold") or {}).get("label") == "▶ 重新启动流水线"
              and act[0]["extra"]["restart"] == {"step_mode": False, "arms": None,
                                                 "rounds": 4, "valve_real": False},
              str(act)[:300])
        check("启动 E1: 上一条运行留下的警报(含暂停登记/预警)被收掉;别的来源(物料检测页)不动",
              [s["code"] for s in act] == ["cutter_unreachable", "bag_unreachable"]
              and act[1]["source"] == "pick")
        r = rn.alert_center.resume(signal_id=act[0]["id"])
        check("启动 E1: 这条警报没有登记 flow_restart 恢复函数(由 app.py 登记)→ 放行被拒并说明",
              r["resumed"] is False and "没有登记恢复入口" in r["note"], str(r))
        rn.alert_center.reset()
        try:
            rn.start(None, only=None, rounds=2, auto_restart=False)
            raised = None
        except flow.FlowStartBlocked as e:
            raised = e
        act = rn.alert_center.active()
        check("启动 E2: 协作线程里启动(auto_restart=False)→ 只发警报,不带「重新启动」",
              raised is not None and len(act) == 1
              and act[0]["code"] == "cutter_unreachable" and act[0].get("hold") is None
              and "restart" not in (act[0].get("extra") or {}), str(act))
        s1 = rn.alert_center.raise_start_blocked(message="又没起来", restart={"rounds": 1})
        s2 = rn.alert_center.raise_start_blocked(message="还是没起来", restart={"rounds": 1})
        check("启动 E3: 反复重启仍被拦 → 刷新同一条(计数递增),不堆一排旧警报",
              s2["id"] == s1["id"] and s2["count"] == 2, f"{s1['id']} {s2['id']}")
        # 前置检查缺的不是裁剪机构(配置没示教等): 照旧只报错,不发这类警报
        flow_store.readiness = lambda c, only=None: {
            "ok": False, "missing": ["左臂扫描位未示教"], "warnings": []}
        rn.alert_center.reset()
        try:
            rn.start(None, only="left", rounds=1)
            raised = None
        except flow.FlowStartBlocked as e:
            raised = e
        check("启动 E4: 前置检查缺的是配置项(非裁剪机构)→ 只拦下报错,不发警报",
              raised is not None and not raised.cutter and rn.alert_center.active() == [])
    finally:
        flow_store.load_config, flow_store.readiness = orig


# ============================================================ F. 检测服务连不上
def t_detect_service():
    class _Resp:
        def __init__(self, body):
            self._b = body

        def __enter__(self):
            return self

        def __exit__(self, *a):
            return False

        def read(self):
            return self._b
    import numpy as np
    img = np.zeros((8, 8, 3), dtype="uint8")
    orig = pf.urllib.request.urlopen
    try:
        pf.urllib.request.urlopen = lambda req, timeout: _Resp(b'{"ok": true, "detections": []}')
        check("检测服务 F1: 正常回包原样返回", pf.detect_via_pose_service(img)["ok"] is True)
        for exc, want in ((urllib.error.URLError("Connection refused"), "检测服务无响应"),
                          (TimeoutError("timed out"), "检测服务无响应"),
                          (ConnectionResetError("reset"), "检测服务无响应")):
            def boom(req, timeout, _e=exc):
                raise _e
            pf.urllib.request.urlopen = boom
            err = None
            try:
                pf.detect_via_pose_service(img)
            except Exception as e:                           # noqa: BLE001
                err = e
            check(f"检测服务 F2: {type(exc).__name__} → DepthError({want})",
                  isinstance(err, pf.DepthError) and want in str(err), repr(err))
        pf.urllib.request.urlopen = lambda req, timeout: _Resp(b"<html>503</html>")
        err = None
        try:
            pf.detect_via_pose_service(img)
        except Exception as e:                               # noqa: BLE001
            err = e
        check("检测服务 F3: 回包不是 JSON → DepthError(检测服务无响应)",
              isinstance(err, pf.DepthError), repr(err))
        pf.urllib.request.urlopen = lambda req, timeout: _Resp(b'{"ok": false, "error": "no model"}')
        err = None
        try:
            pf.detect_via_pose_service(img)
        except Exception as e:                               # noqa: BLE001
            err = e
        check("检测服务 F4: 服务回了 ok=false → DepthError(检测失败: 原因不变)",
              isinstance(err, pf.DepthError) and "检测失败: no model" in str(err), repr(err))
    finally:
        pf.urllib.request.urlopen = orig


def main():
    for fn in (t_no_target, t_low_material, t_cutter_faults,
               t_abort_and_start, t_detect_service):
        print(f"\n===== {fn.__name__} =====")
        fn()
    print("\n" + ("ALL PASS" if not FAILS else f"FAILED {len(FAILS)}: {FAILS}"))
    return 0 if not FAILS else 1


if __name__ == "__main__":
    sys.exit(main())
