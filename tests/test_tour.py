#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""底盘流水线协作编排器离线回归(tour.py + tour_store.py,2026-12-01)。

假底盘/假机器人/假流水线跑真实的 TourRunner,断言调用顺序、暂停点与可选
恢复动作,以及几条安全硬约束:
  • 行驶前两臂必在离开姿态(启动时、暂停中人工挪臂后都先收臂)
  • 流水线"被手停"不算"本站干完",绝不前往下一站
  • 离开姿态失败只有 重试/终止,期间没有任何底盘动作
  • 到位偏差自动重走后仍超差 → 暂停,不伸臂
存储指向临时目录(不碰真实 tour_data/),不连机器人/底盘/相机/Jetson。
用法: /usr/bin/python3 -I tests/test_tour.py"""
import csv
import json
import math
import site
import sys
import tempfile
import threading
import time
from pathlib import Path
from types import SimpleNamespace

sys.path.append(site.getusersitepackages())     # -I 隔离模式下补回依赖目录
WEB = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(WEB))

import tour                                       # noqa: E402
import tour_store                                 # noqa: E402
from slamtec_client import SlamtecError           # noqa: E402

RESULTS = []


def report(name, ok, info=""):
    RESULTS.append((name, bool(ok)))
    print(f"[{'PASS' if ok else 'FAIL'}] {name}  {info}")


def wait_for(cond, timeout=8.0):
    t0 = time.time()
    while time.time() - t0 < timeout:
        if cond():
            return True
        time.sleep(0.005)
    return False


# ---------- 存储/时序: 全部指向临时、调快 ----------
tmp = Path(tempfile.mkdtemp(prefix="tour_"))
tour_store.TOUR_DIR = tmp / "tour_data"
tour_store.CONFIG_PATH = tour_store.TOUR_DIR / "tour_config.json"
_OLD_TIMING = (tour.POLL_S, tour.FLOW_POLL_S, tour.SETTLE_S)
tour.POLL_S, tour.FLOW_POLL_S, tour.SETTLE_S = 0.01, 0.01, 0.01

ARMS = ("armleft", "armright")
LEAVE = {"armleft": [10.0, 20.0, 30.0, 40.0, 50.0, 60.0, 70.0],
         "armright": [-10.0, -20.0, -30.0, -40.0, -50.0, -60.0, -70.0]}
ARRIVE = {"armleft": [5.0, 15.0, 25.0, 35.0, 45.0, 55.0, 65.0],
          "armright": [-5.0, -15.0, -25.0, -35.0, -45.0, -55.0, -65.0]}
HOME = [0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0]
POSES = {w: {a: {"joints_deg": list(j), "end_pose": None,
                 "created": "2026-12-01 00:00:00"} for a, j in d.items()}
         for w, d in (("arrive", ARRIVE), ("leave", LEAVE))}


def stn(name, x, work=True, turn=True):
    return {"name": name, "x": x, "y": -7.5, "yaw": 3.14, "turn": turn,
            "work": work, "source": "poi"}


ROUTE = [stn("000", 0.0, work=False), stn("001", 2.9), stn("002", 5.8),
         stn("000", 0.0, work=False)]


# ---------- 假件 ----------
class FakeRobotError(Exception):
    pass


class FakeChassis:
    """每次 move_to 按.plan 顺序取一个"行为";plan 空了就正常到达。
    行为: ("ok", dx, dy, dyaw) 到达(可带偏差) / ("fail",) / ("abort",) /
    ("working",) 一直在跑 / ("lost", n) 前 n 次查询通信错误 / ("404idle", dx…) /
    ("404busy",) 记录没了且别的动作在跑 / ("404lost",) 一直查不到 / ("weird",)。"""

    def __init__(self, x=99.0, y=99.0, yaw=0.0):
        self.ev, self.x, self.y, self.yaw = [], x, y, yaw
        self.aid, self.plan, self.beh, self.ticks = 100, [], None, 0
        self.target, self.current = (0.0, 0.0, None), None
        self.cancelled, self.moves, self.modes = 0, 0, None

    def move_to(self, x, y, yaw=None, precise=True, mode=0,
                ignore_dynamic=False, speed_ratio=None):
        self.moves += 1
        self.aid += 1
        self.current, self.target = self.aid, (x, y, yaw)
        self.beh = self.plan.pop(0) if self.plan else ("ok", 0.0, 0.0, 0.0)
        self.ticks, self.modes = 0, (mode, ignore_dynamic, speed_ratio)
        self.ev.append(("drive", round(x, 2)))
        return self.aid

    def _arrive(self, dx=0.0, dy=0.0, dyaw=0.0):
        x, y, yaw = self.target
        self.x, self.y, self.current = x + dx, y + dy, None
        if yaw is not None:
            self.yaw = yaw + dyaw

    @staticmethod
    def _st(aid, status, result, reason=""):
        return {"action_id": aid, "state": {"status": status, "result": result,
                                            "reason": reason}}

    def get_action(self, aid):
        self.ticks += 1
        k = self.beh[0]
        if k == "ok":
            self._arrive(*self.beh[1:])
            return self._st(aid, 4, 0)
        if k == "fail":
            return self._st(aid, 4, -1, "no path")
        if k == "abort":
            return self._st(aid, 4, -2)
        if k == "working":                      # 永远在跑(超时/暂停用)
            return self._st(aid, 1, None)
        if k == "lost":                         # 前 n 次查询通信错误
            if self.ticks <= self.beh[1]:
                raise SlamtecError(f"GET /actions/{aid} 失败: ConnectionError")
            self._arrive()
            return self._st(aid, 4, 0)
        if k == "404idle":                      # 记录被清理, 底盘已空闲
            self._arrive(*self.beh[1:])
            raise SlamtecError(f"GET /actions/{aid} HTTP 404")
        if k in ("404busy", "404lost"):
            if k == "404busy":
                self.current = self.aid + 500   # 别的动作在跑
            raise SlamtecError(f"GET /actions/{aid} HTTP 404")
        if k == "weird":                        # 状态形状看不懂, 几拍后正常
            if self.ticks < 6:
                return {"foo": "bar"}
            self._arrive()
            return self._st(aid, 4, 0)
        raise AssertionError(k)

    def get_current_action(self):
        if self.beh and self.beh[0] == "404lost":
            raise SlamtecError("GET /actions/:current 失败")
        return ({"action_id": self.current, "action_name": "move_to"}
                if self.current else None)

    def get_pose(self):
        return {"x": self.x, "y": self.y, "z": 0.0, "yaw": self.yaw}

    def cancel_action(self):
        self.cancelled += 1
        self.current = None


class FakeRobot:
    def __init__(self, joints=None):
        self.ev = []
        self.q = {a: list(HOME if joints is None else joints.get(a, HOME))
                  for a in ARMS}
        self.stall_targets = {a: [] for a in ARMS}   # 落到这些目标上会卡住不动
        self.stall_first = {a: 0 for a in ARMS}      # 前 n 次运动卡住(测补走)
        self.move_sleep = {}                         # 模拟运动耗时
        self.starts, self.moves = [], []

    def get_joint_angles_fast(self, arm, max_age_ms=250):
        return list(self.q[arm])

    def get_joint_angles(self):
        return {a: list(self.q[a]) for a in ARMS}

    def get_end_poses(self):
        return {a: {"position": [0.0, 0.0, 0.0], "orientation": [0, 0, 0, 1]}
                for a in ARMS}

    def move_robotarm_traj(self, arm, traj, block=1, timeout=30.0, speed=15):
        tgt = [float(v) for v in traj[-1]]
        kind = ("leave" if tgt == LEAVE[arm] else
                "arrive" if tgt == ARRIVE[arm] else "other")
        self.ev.append((kind, arm))
        self.starts.append((arm, time.monotonic()))
        self.moves.append((arm, [list(p) for p in traj]))
        self.move_sleep.get(arm, 0.0) and time.sleep(self.move_sleep[arm])
        if self.stall_first[arm] > 0:
            self.stall_first[arm] -= 1              # 这一发没动
        elif tgt in self.stall_targets[arm]:
            pass                                    # 卡住不动
        else:
            self.q[arm] = tgt
        return {"success": True}


class FakeFlow:
    """每次 begin() 从.script 取一个结果;空了就正常跑满。
    ("done", n[, 拍数]) / ("fail", 原因) / ("stopped", 已完成轮数=被手停) /
    ("hold",)=一直跑到被 stop() / ("raise", 异常)。"""

    def __init__(self):
        self.ev, self.running = [], False
        self.abort_event = threading.Event()
        self._threads = []
        self.done, self.failed, self.script = 0, None, []
        self.starts = self.stops = self._ticks = self._dur = 0
        self._out, self.ever = None, False

    def begin(self, n):
        self.starts += 1
        self.ev.append(("flow", n))
        self.abort_event.clear()
        self.failed, self.done, self.ever = None, 0, True
        out = self.script.pop(0) if self.script else ("done", n)
        if out[0] == "raise":
            raise out[1]
        self._out, self._ticks = out, 0
        self._dur = out[2] if len(out) > 2 else 2
        self.running = True
        return {"ok": True}

    def _finish(self, out):
        self.running = False
        if out[0] == "done":
            self.done = out[1]
        elif out[0] == "fail":
            self.failed = out[1]
        elif out[0] == "stopped":            # 被手停: 只完成了 k 轮
            self.done = out[1]
            self.abort_event.set()

    def status(self):
        if self.running:
            self._ticks += 1
            if self._out[0] != "hold" and self._ticks >= self._dur:
                self._finish(self._out)
        return {"running": self.running, "failed": self.failed,
                "rounds": {"done": self.done} if self.ever else None,
                "arms": {a: {"phase": "cycle_gap", "cycles": self.done}
                         for a in ARMS}}

    def stop(self):
        self.stops += 1
        self._finish(("stopped", 0))
        return {"ok": True}

    def abort(self, why):
        self.failed, self.running = why, False
        self.abort_event.set()


class NoReadRobot:
    """臂下电: 关节读不到、运动被拒。"""

    def get_joint_angles_fast(self, arm, max_age_ms=250):
        raise FakeRobotError("bridge down")

    def get_joint_angles(self):
        raise FakeRobotError("机械臂未初始化")

    def move_robotarm_traj(self, *a, **k):
        raise FakeRobotError("机械臂未初始化")


# ---------- 夹具 ----------
def setup(name, route=None, settings=None, robot=None, ch=None, ff=None,
          lift=None, poses=None, reloc=None):
    """假件先由调用方配好再传入;这里给它们挂共享事件表并启动协作。
    reloc = 假的到站重定位(TourDeps.relocalize),不给就是没接入。"""
    ev = []
    robot = robot if robot is not None else FakeRobot()
    ch = ch if ch is not None else FakeChassis()
    ff = ff if ff is not None else FakeFlow()
    for fake in (robot, ch, ff, reloc):
        if fake is not None:
            fake.ev = ev
    deps = tour.TourDeps(robot=robot, ch=ch, flow=ff, start_flow=ff.begin,
                         flow_stop=ff.stop, active_flow=lambda: "测试方案",
                         cancel_chassis=ch.cancel_action, lift_check=lift,
                         relocalize=reloc)
    r = tour.TourRunner(tmp / "logs" / name)
    base = json.loads(json.dumps(tour_store.DEFAULTS["settings"]))
    r.start(route if route is not None else ROUTE, {**base, **(settings or {})},
            deps, poses or POSES, [])
    return SimpleNamespace(r=r, robot=robot, ch=ch, ff=ff, ev=ev, deps=deps)


def finish(t, timeout=10.0):
    """等协作到达稳定态(paused / done / stopped)并返回 status。
    暂停态下运行线程按设计一直活着等恢复动作,所以不能等线程结束;
    刚 resume 过的话先等它离开暂停态,再等下一次稳定。"""
    if t.r.status()["state"] == "paused":
        assert wait_for(lambda: t.r.status()["state"] != "paused", timeout), \
            "没离开暂停态"
    assert wait_for(lambda: t.r.status()["state"] in ("paused", "done", "stopped"),
                    timeout), "协作没有到达稳定态"
    if t.r.status()["state"] in ("done", "stopped"):
        assert wait_for(lambda: not t.r.alive, timeout), "协作线程没有结束"
    time.sleep(0.02)                      # 让收尾日志/CSV 落定
    return t.r.status()


def canon(ev):
    """双臂同时走时两条臂事件的先后不确定 → 相邻同类事件按臂名排序。"""
    out, i = [], 0
    while i < len(ev):
        if ev[i][0] in ("leave", "arrive"):
            j = i
            while j < len(ev) and ev[j][0] == ev[i][0]:
                j += 1
            out.extend(sorted(ev[i:j], key=lambda e: e[1]))
            i = j
        else:
            out.append(ev[i])
            i += 1
    return out


def count(ev, kind, value=None):
    return sum(1 for e in ev if e[0] == kind and (value is None or e[1] == value))


def after(ev, mark):
    """ev 中最后一次 mark 之后的事件。"""
    idx = max(i for i, e in enumerate(ev) if e[:2] == tuple(mark))
    return ev[idx + 1:]


def hold_at_drive(t):
    assert wait_for(lambda: t.r.status()["step"] == "drive" and t.ch.moves >= 1,
                    5.0), "没进入行驶步"


def hold_at_flow(t):
    assert wait_for(lambda: t.r.status()["step"] == "flow" and t.ff.running,
                    5.0), "没进入流水线步"


# ===========================================================================
# 1. 默认路线完整时序
# ---------------------------------------------------------------------------
t = setup("t01")
st = finish(t)
exp = [("leave", "armleft"), ("leave", "armright"), ("drive", 0.0),
       ("drive", 2.9), ("arrive", "armleft"), ("arrive", "armright"),
       ("flow", 1), ("leave", "armleft"), ("leave", "armright"),
       ("drive", 5.8), ("arrive", "armleft"), ("arrive", "armright"),
       ("flow", 1), ("leave", "armleft"), ("leave", "armright"),
       ("drive", 0.0)]
got = canon(t.ev)
report("1a 默认路线: 出发姿态→000 停靠→001(到位姿态/流水线/离开姿态)→002 同→回 000→done",
       st["state"] == "done" and got == exp, f"\n     got={got}")
report("1b 0 号点不跑流水线(流水线只在工位启动 2 次)", t.ff.starts == 2)
report("1c 完成计数=2 站, 全程无暂停/错误", st["stations_done"] == 2
       and st["paused_step"] is None and not st["last_error"])
report("1d 启动时先把两臂从任意位收进离开姿态(头两个动作都是收臂)",
       t.ev[0][0] == "leave" and t.ev[1][0] == "leave")

# 2. 已在离开姿态 → 跳过出发姿态;已在站容差内 → 跳过行驶
ch = FakeChassis(x=0.0, y=-7.5, yaw=3.14)
t = setup("t02", robot=FakeRobot(joints=LEAVE), ch=ch)
st = finish(t)
ev = canon(t.ev)
report("2a 两臂已在离开姿态 → 不做出发姿态, 第一个动作就是驶向 001",
       ev[0] == ("drive", 2.9) and count(ev, "leave") == 4, f"ev={ev}")
report("2b 启动时已在 000 容差内 → 跳过这一段行驶(只在最后回 000 时驶向它)",
       count(ev, "drive", 0.0) == 1 and ch.moves == 3)
report("2c 末站 000(只停靠)走完即 done", st["state"] == "done")

# 3~8. 行驶各类结局 → 暂停于「行驶」, 可选动作固定; 不误判
for word, plan in (("失败", [("fail",)]), ("被取消", [("abort",)])):
    ch = FakeChassis()
    ch.plan = plan
    t = setup(f"t03_{word}", ch=ch)
    st = finish(t)
    ok = (st["state"] == "paused" and st["paused_step"] == "drive"
          and tuple(st["resume_actions"]) == tour.ACT_DRIVE
          and word in st["paused_reason"] and t.ff.starts == 0
          and ch.cancelled == 0)
    report(f"3 行驶{word} → 暂停于行驶(不取消、不伸臂), 可选 {tour.ACT_DRIVE}", ok,
           f"reason={st['paused_reason']}")
    if word == "失败":
        t.r.resume("retry_leg")
        report("3b 「重新前往本站」→ 恢复并跑完", finish(t)["state"] == "done")

ch = FakeChassis()
ch.plan = [("working",)]
t = setup("t05", ch=ch, settings={"leg_timeout_s": 0.2})
st = finish(t)
report("5 行驶超时 → 取消导航并暂停于行驶", st["state"] == "paused"
       and st["paused_step"] == "drive" and "超时" in st["paused_reason"]
       and ch.cancelled >= 1, st["paused_reason"])

ch = FakeChassis()
ch.plan = [("lost", 3)]
t = setup("t06a", ch=ch)
st = finish(t)
report("6a 行驶中短暂通信错误(3 次,低于阈值)不误判, 恢复后正常到达",
       st["state"] == "done" and ch.cancelled == 0, st["state"])
ch = FakeChassis()
ch.plan = [("404lost",)]
t = setup("t06b", ch=ch)
st = finish(t)
report("6b 底盘连续失联 → 判「底盘失联」暂停并取消导航(不把报错当到达)",
       st["state"] == "paused" and st["paused_step"] == "drive"
       and "失联" in st["paused_reason"] and ch.cancelled >= 1, st["paused_reason"])

ch = FakeChassis()
ch.plan = [("404idle",)]
t = setup("t07", ch=ch)
st = finish(t)
report("7 action 记录被清理(404)且底盘空闲 → 交给位姿校验, 正常继续",
       st["state"] == "done", st["state"])

ch = FakeChassis()
ch.plan = [("404busy",)]
t = setup("t08", ch=ch)
st = finish(t)
report("8 行驶被别的底盘动作抢占 → 暂停, 且不替别人取消那个动作",
       st["state"] == "paused" and "抢占" in st["paused_reason"]
       and ch.cancelled == 0, st["paused_reason"])

ch = FakeChassis()
ch.plan = [("weird",)]
t = setup("t08b", ch=ch)
st = finish(t)
report("8b action 状态形状看不懂 → 不盲等, 交给位姿校验后照常跑完",
       st["state"] == "done", st["state"])

# 9~11. 到位偏差
ch = FakeChassis()
ch.plan = [("ok", 0.3, 0.0, 0.0), ("ok", 0.0, 0.0, 0.0)]
t = setup("t09", ch=ch)
st = finish(t)
report("9a 到位偏差 30cm → 自动重新前往一次后通过, 不暂停、不伸臂就重走",
       st["state"] == "done" and count(t.ev, "drive", 0.0) == 3 and ch.moves == 5,
       f"moves={ch.moves}")

ch = FakeChassis()
ch.plan = [("ok", 0.3, 0.0, 0.0), ("ok", 0.3, 0.0, 0.0)]
t = setup("t10", ch=ch)
st = finish(t)
ok = (st["state"] == "paused" and st["paused_step"] == "arrive_check"
      and tuple(st["resume_actions"]) == tour.ACT_ARRIVE
      and "到位偏差过大" in st["paused_reason"] and "位置偏差 30.0cm" in st["paused_reason"]
      and t.ff.starts == 0 and count(t.ev, "arrive") == 0)
report("10a 重走后仍超差 → 暂停于到位校验, 没伸臂也没跑流水线", ok, st["paused_reason"])
t.r.resume("force_continue")
st = finish(t)
report("10b 「忽略偏差继续」→ 记下当时实测偏差, 照常跑完", st["state"] == "done"
       and any("忽略到位偏差" in ln for ln in st["log"])
       and any("实测" in ln and "30.0cm" in ln for ln in st["log"]),
       [ln for ln in st["log"] if "忽略" in ln or "实测" in ln])

ch = FakeChassis()
ch.plan = [("ok", 0.0, 0.0, 0.5), ("ok", 0.0, 0.0, 0.5)]
t = setup("t11", ch=ch)
st = finish(t)
report("11 位置准但朝向差 28.6°(>5°) → 同样暂停, 提示里带朝向",
       st["state"] == "paused" and "朝向差 28.6°" in st["paused_reason"],
       st["paused_reason"])

# 12~15. 流水线
ff = FakeFlow()
ff.script = [("fail", "右臂 B2_pick 到位验证失败")]
t = setup("t12", ff=ff)
st = finish(t)
ok = (st["state"] == "paused" and st["paused_step"] == "flow"
      and tuple(st["resume_actions"]) == tour.ACT_FLOW
      and "异常停线" in st["paused_reason"] and "右臂 B2_pick" in st["paused_reason"])
report("12a 流水线异常停线 → 暂停于流水线, 不去下一站", ok, st["paused_reason"])
n0 = count(t.ev, "drive")
t.r.resume("rerun_flow")
st = finish(t)
report("12b 「重跑本站流水线」→ 再次启动并跑完(共启动 3 次 / 之后再去 002、回 000)",
       st["state"] == "done" and ff.starts == 3 and count(t.ev, "drive") == n0 + 2,
       f"starts={ff.starts} drives={count(t.ev, 'drive')}")

ff = FakeFlow()
ff.script = [("stopped", 0)]
t = setup("t13", ff=ff)
st = finish(t)
ok = (st["state"] == "paused" and st["paused_step"] == "flow"
      and "没跑满" in st["paused_reason"] and t.ch.moves == 2
      and count(t.ev, "drive", 5.8) == 0)
report("13a 流水线被手停(0/1 轮) → 暂停, 绝不前往下一站", ok, st["paused_reason"])
t.r.resume("skip_station")
st = finish(t)
i = t.ev.index(("flow", 1))
report("13b 「跳过本站」→ 仍先摆好离开姿态才驶向下一站, 并跑完全程",
       st["state"] == "done" and ff.starts == 2
       and canon(t.ev[i + 1:i + 4]) == [("leave", "armleft"),
                                        ("leave", "armright"), ("drive", 5.8)],
       f"after-flow={canon(t.ev[i + 1:i + 5])}")

ff = FakeFlow()
ff.script = [("raise", RuntimeError("相机会话建立失败"))]
t = setup("t14", ff=ff)
st = finish(t)
report("14 流水线启动失败 → 暂停于流水线(可重跑/跳过/终止)", st["state"] == "paused"
       and "流水线启动失败" in st["paused_reason"]
       and "相机会话建立失败" in st["paused_reason"]
       and tuple(st["resume_actions"]) == tour.ACT_FLOW, st["paused_reason"])

ff = FakeFlow()
ff.script = [("stopped", 1)]
t = setup("t15", ff=ff)
st = finish(t)
report("15 每站 1 轮、停之前那轮已跑完(1/1) → 算本站完成, 照常去下一站",
       st["state"] == "done" and st["stations_done"] == 2, st["state"])

# 16~17. 到位姿态
rob = FakeRobot()
rob.stall_targets["armright"] = [ARRIVE["armright"]]
t = setup("t16", robot=rob)
st = finish(t)
ok = (st["state"] == "paused" and st["paused_step"] == "arrive_pose"
      and tuple(st["resume_actions"]) == tour.ACT_ARRIVE_POSE
      and "右臂" in st["paused_reason"] and "到位验证失败" in st["paused_reason"]
      and t.ff.starts == 0 and st["arms"]["armleft"] == "ok"
      and st["arms"]["armright"] == "failed")
report("16a 到位姿态右臂不到位 → 暂停(左臂已到位、右臂标失败), 流水线没启动", ok,
       f"{st['paused_reason']} | arms={st['arms']}")
rob.stall_targets["armright"] = []
t.r.resume("retry")
st = finish(t)
report("16b 排除后「重试本步」→ 通过并跑完", st["state"] == "done"
       and t.ff.starts == 2)

rob = FakeRobot()
rob.stall_targets["armright"] = [ARRIVE["armright"]]
t = setup("t17", robot=rob)
finish(t)
rob.stall_targets["armright"] = []            # 人工排除了卡滞
t.r.resume("skip_pose")
st = finish(t)
report("17 「跳过姿态直接跑流水线」→ 本站不再摆到位姿态就启动流水线, 下一站照常",
       st["state"] == "done" and t.ff.starts == 2 and count(t.ev, "arrive") == 5,
       f"starts={t.ff.starts} arrive事件={count(t.ev, 'arrive')}")

# 18. 离开姿态失败: 只有 重试/终止, 绝不行驶
rob = FakeRobot()
rob.stall_targets["armright"] = [LEAVE["armright"]]
t = setup("t18", robot=rob)
st = finish(t)
report("18a 启动时收臂失败 → 暂停于出发姿态, 只有 重试/终止, 没有任何底盘动作",
       st["state"] == "paused" and st["paused_step"] == "depart_pose"
       and tuple(st["resume_actions"]) == tour.ACT_POSE and t.ch.moves == 0,
       f"actions={st['resume_actions']} moves={t.ch.moves}")
rob.stall_targets["armright"] = []
t.r.resume("retry")
report("18b 排除后重试 → 收好臂才出发并跑完", finish(t)["state"] == "done")

rob = FakeRobot()
rob.stall_targets["armright"] = [LEAVE["armright"]]
t = setup("t18c", robot=rob)
finish(t)
t.r.terminate("人工终止")
st = finish(t)
report("18c 收臂失败选「终止」→ stopped, 全程底盘没动",
       st["state"] == "stopped" and t.ch.moves == 0)

rob = FakeRobot(joints=LEAVE)
rob.stall_targets["armright"] = [LEAVE["armright"]]
t = setup("t18d", robot=rob)
st = finish(t)
report("18d 流水线跑完后离开姿态失败 → 暂停于离开姿态, 只有 重试/终止, 不再行驶",
       st["state"] == "paused" and st["paused_step"] == "leave_pose"
       and tuple(st["resume_actions"]) == tour.ACT_POSE and t.ch.moves == 2,
       f"step={st['paused_step']} actions={st['resume_actions']} moves={t.ch.moves}")

# 19. 双臂同时 / 顺序
rob = FakeRobot()
rob.move_sleep["armleft"] = 0.2
t = setup("t19a", robot=rob, settings={"arm_order": "left_first"})
st = finish(t)
gaps = [b[1] - a[1] for a, b in zip(rob.starts, rob.starts[1:])
        if a[0] == "armleft" and b[0] == "armright"]
report("19a 先左后右(共 5 个姿态步): 每次右臂都在左臂走完(≥0.2s)之后才动",
       st["state"] == "done" and len(gaps) == 5 and min(gaps) >= 0.15,
       f"n={len(gaps)} min_gap={min(gaps) if gaps else None}")

rob = FakeRobot()
rob.move_sleep["armright"] = 0.2
t = setup("t19b", robot=rob, settings={"arm_order": "right_first"})
st = finish(t)
gaps = [b[1] - a[1] for a, b in zip(rob.starts, rob.starts[1:])
        if a[0] == "armright" and b[0] == "armleft"]
report("19b 先右后左: 每次左臂都在右臂走完之后才动",
       st["state"] == "done" and len(gaps) == 5 and min(gaps) >= 0.15,
       f"n={len(gaps)} min_gap={min(gaps) if gaps else None}")

rob = FakeRobot()
rob.stall_targets["armleft"] = [LEAVE["armleft"]]
t = setup("t19c", robot=rob, settings={"arm_order": "left_first"})
st = finish(t)
report("19c 顺序走时前者失败 → 后者不动(右臂一次都没下发)",
       st["state"] == "paused" and not [m for m in rob.moves if m[0] == "armright"])

rob = FakeRobot()
rob.move_sleep = {a: 0.2 for a in ARMS}
t = setup("t19d", robot=rob)
st = finish(t)
pair = sorted(rob.starts[:2], key=lambda s: s[1])
report("19d 同时走(默认): 两臂几乎同时起步",
       st["state"] == "done" and pair[0][0] != pair[1][0]
       and pair[1][1] - pair[0][1] < 0.1, f"gap={pair[1][1] - pair[0][1]:.3f}s")

rob = FakeRobot()
rob.stall_targets["armright"] = [ARRIVE["armright"]]
t = setup("t19e", robot=rob)
st = finish(t)
report("19e 同时走一臂失败 → 整步失败并暂停; 另一臂已到到位姿态, 失败臂停在原位(离开姿态)",
       st["state"] == "paused" and rob.q["armleft"] == ARRIVE["armleft"]
       and rob.q["armright"] == LEAVE["armright"],
       f"L={rob.q['armleft'] == ARRIVE['armleft']} R={rob.q['armright'] == LEAVE['armright']}")

# 20. 行驶中暂停 → 取消导航; 人工挪臂后「重新前往」先收臂
ch = FakeChassis()
ch.plan = [("working",)]
t = setup("t20", ch=ch)
hold_at_drive(t)
t.r.pause("人工暂停")
st = finish(t)
report("20a 行驶中暂停 → 取消导航, 暂停于行驶", st["state"] == "paused"
       and st["paused_step"] == "drive" and "人工暂停" in st["paused_reason"]
       and ch.cancelled >= 1 and tuple(st["resume_actions"]) == tour.ACT_DRIVE,
       st["paused_reason"])
t.robot.q["armleft"] = list(HOME)            # 暂停期间人工把左臂挪出离开姿态
t.r.resume("retry_leg")
st = finish(t)
tail = canon(t.ev[t.ev.index(("drive", 0.0)) + 1:])
report("20b 暂停中人工挪臂后选「重新前往」→ 行驶前自动先把臂收回去, 再重走本站(自检生效)",
       st["state"] == "done" and tail[:3] == [("leave", "armleft"),
                                              ("drive", 0.0), ("drive", 2.9)],
       f"tail={tail[:3]}")

# 21. 流水线中暂停 → 先软停流水线并等它停下
ff = FakeFlow()
ff.script = [("hold",)]
t = setup("t21", ff=ff)
hold_at_flow(t)
t.r.pause("底盘页⏹")
st = finish(t)
report("21a 流水线中暂停 → 软停流水线(等它真正停下), 暂停于流水线",
       st["state"] == "paused" and st["paused_step"] == "flow"
       and ff.stops >= 1 and not ff.running and "已软停" in st["paused_reason"],
       st["paused_reason"])
ff.script = [("done", 1)]
t.r.resume("rerun_flow")
st = finish(t)
report("21b 「重跑本站流水线」→ 再次启动并跑完", st["state"] == "done"
       and ff.starts == 3, f"starts={ff.starts}")

# 22. 摆姿态途中暂停 → 不打断, 走完再在行驶前停住
rob = FakeRobot()
rob.move_sleep = {a: 0.5 for a in ARMS}
t = setup("t22", robot=rob)
assert wait_for(lambda: len(rob.starts) >= 1, 5.0), "臂没动"
t.r.pause("人工暂停")
st = finish(t)
report("22a 摆姿态途中暂停 → 不打断臂段, 两臂收好后停在行驶之前",
       st["state"] == "paused" and st["paused_step"] == "drive"
       and t.ch.moves == 0 and rob.q["armleft"] == LEAVE["armleft"]
       and rob.q["armright"] == LEAVE["armright"], f"step={st['paused_step']}")
t.r.resume("retry_leg")
report("22b 「重新前往」→ 正常跑完", finish(t)["state"] == "done")

# 23. 终止 / 急停 / 进程退出
ff = FakeFlow()
ff.script = [("hold",)]
t = setup("t23a", ff=ff)
hold_at_flow(t)
t.r.terminate("人工终止")
st = finish(t)
report("23a 流水线中终止 → 软停流水线, 状态 stopped, 之后不再摆离开姿态",
       st["state"] == "stopped" and ff.stops >= 1 and st["resume_actions"] == []
       and not [e for e in after(t.ev, ("flow", 1)) if e[0] == "leave"])

ff = FakeFlow()
ff.script = [("hold",)]
t = setup("t23b", ff=ff)
hold_at_flow(t)
t.r.abort("急停")
st = finish(t)
report("23b 急停(流水线中)→ stopped 不可恢复; 补发流水线中止; 协作线程不碰底盘/臂",
       st["state"] == "stopped" and ff.failed == "急停" and t.ch.cancelled == 0
       and st["estop"] is True
       and not [e for e in after(t.ev, ("flow", 1)) if e[0] in ("leave", "arrive")],
       f"failed={ff.failed} cancelled={t.ch.cancelled}")

ch = FakeChassis()
ch.plan = [("working",)]
t = setup("t23c", ch=ch)
hold_at_drive(t)
t.r.abort("急停")
st = finish(t)
report("23c 急停(行驶中)→ 取消导航并 stopped", st["state"] == "stopped"
       and ch.cancelled >= 1)

ch = FakeChassis()
ch.plan = [("working",)]
t = setup("t23d", ch=ch)
hold_at_drive(t)
t.r.shutdown()
st = finish(t)
report("23d webapp 退出(shutdown,行驶中)→ 停运行线程并取消导航",
       st["state"] == "stopped" and ch.cancelled >= 1)

# 23e. 暂停面板里的「终止」走的是恢复接口 → 必须真的终止, 不能被当成"跳过并继续"
ch = FakeChassis()
ch.plan = [("fail",)]
t = setup("t23e", ch=ch)
st = finish(t)
assert "terminate" in st["resume_actions"]
t.r.resume("terminate")
st = finish(t)
report("23e 暂停点上选「终止协作」(经恢复接口)→ stopped, 之后没有任何动作",
       st["state"] == "stopped" and not t.r.active and ch.moves == 1
       and t.ff.starts == 0 and count(t.ev, "leave") == 2, f"state={st['state']}")

# 23f. 终止(流水线中)不等流水线臂线程: 即使它还挂着也立刻收尾
ff = FakeFlow()
ff.script = [("hold",)]
t = setup("t23f", ff=ff)
hold_at_flow(t)
hang = threading.Thread(target=lambda: time.sleep(8.0), daemon=True)
hang.start()
ff._threads = [hang]                 # 一条 8s 内不会退出的"臂线程"
t.r.terminate("人工终止")
st = finish(t, timeout=3.0)
report("23f 流水线中终止 → 只发软停就收尾, 不被没退出的臂线程拖住", st["state"] == "stopped"
       and ff.stops >= 1 and hang.is_alive())

# 23g. 暂停请求落在摆姿态途中、而该步随后失败: 恢复后不能被残留的暂停请求再暂停一次
rob = FakeRobot()
rob.move_sleep = {a: 0.3 for a in ARMS}
rob.stall_targets["armright"] = [LEAVE["armright"]]
t = setup("t23g", robot=rob)
assert wait_for(lambda: len(rob.starts) >= 1, 5.0)
t.r.pause("人工暂停")                # 这一发在臂段途中发出, 该步随后会失败
st = finish(t)
ok1 = st["state"] == "paused" and st["paused_step"] == "depart_pose"
rob.stall_targets["armright"] = []
t.r.resume("retry")
st = finish(t)
report("23g 途中积压的暂停请求在恢复后被丢弃(不会刚重试就又暂停)",
       ok1 and st["state"] == "done" and st["paused_step"] is None,
       f"first_pause={ok1} final={st['state']}")

# 23h. 启动瞬间即"运行中"(互锁不留空窗)
ch = FakeChassis()
ch.plan = [("working",)]
t = setup("t23h", ch=ch)
s0 = t.r.status()
report("23h start() 返回时状态已是 running(互锁立即生效)", s0["state"] == "running"
       and t.r.active, s0["state"])
t.r.terminate("x")
finish(t)

# 24. 圈数
t = setup("t24", route=[stn("001", 2.9), stn("000", 0.0, work=False)],
          settings={"rounds": 2})
st = finish(t)
report("24 圈数=2 → 站序重复两遍(4 段行驶 / 2 次流水线), 最终 done",
       st["state"] == "done" and t.ch.moves == 4 and t.ff.starts == 2,
       f"moves={t.ch.moves} flows={t.ff.starts}")

# 25. 升降检查(裁剪方案且非 SIM 时才注入 lift_check)
box = {"top": False}
t = setup("t25a", lift=lambda: box["top"])
st = finish(t)
report("25a 离开前升降未回顶 → 暂停于出发姿态(臂已先收好), 不出发",
       st["state"] == "paused" and st["paused_step"] == "depart_pose"
       and "升降未回顶" in st["paused_reason"] and t.ch.moves == 0
       and t.robot.q["armright"] == LEAVE["armright"], st["paused_reason"])
box["top"] = True
t.r.resume("retry")
report("25b 升回最高后重试 → 通过并跑完", finish(t)["state"] == "done")


def _boom():
    raise RuntimeError("ws 连不上")


t = setup("t25c", lift=_boom)
st = finish(t)
report("25c 升降状态查不到 → 暂停「升降状态未知」, 不出发",
       st["state"] == "paused" and "升降状态未知" in st["paused_reason"]
       and t.ch.moves == 0, st["paused_reason"])

# 26. 臂下电
t = setup("t26", robot=NoReadRobot())
st = finish(t)
report("26 臂下电(关节读不到)→ 收臂步骤失败并暂停, 不行驶",
       st["state"] == "paused" and st["paused_step"] == "depart_pose"
       and t.ch.moves == 0, st["paused_reason"])

# 27. start / resume 的参数检查
ch = FakeChassis()
ch.plan = [("working",)]
t = setup("t27", ch=ch)
hold_at_drive(t)
try:
    t.r.start(ROUTE, dict(tour_store.DEFAULTS["settings"]), t.deps, POSES)
    msg = "no error"
except ValueError as e:
    msg = str(e)
report("27a 线程还在跑时再 start → 拒绝", "仍在运行" in msg, msg)
t.r.pause("x")
finish(t)
for action, want in (("retry", "不支持"), ("nope", "未知")):
    try:
        t.r.resume(action)
        msg = "no error"
    except ValueError as e:
        msg = str(e)
    report(f"27b 暂停于行驶时 resume({action!r}) → 拒绝({want})", want in msg, msg)
report("27c 暂停于行驶时不允许的「跳过姿态」也不在可选里",
       "skip_pose" not in t.r.status()["resume_actions"])
t.r.terminate("x")
finish(t)
try:
    t.r.resume("retry_leg")
    msg = "no error"
except ValueError as e:
    msg = str(e)
report("27d 未暂停时 resume → 拒绝", "未处于暂停" in msg, msg)
report("27e 结束后 active/running/chassis_manual_ok 都复位",
       not t.r.active and not t.r.running and not t.r.chassis_manual_ok
       and not t.r.driving)

# 28. store
def _raises(fn):
    try:
        fn()
        return ""
    except ValueError as e:
        return str(e)


out = tour_store.update_config({"stations": ROUTE, "poses": POSES,
                                "settings": {"rounds": 2, "flow_rounds": 4,
                                             "arm_order": "left_first"}})
report("28a update_config 接受合法路线/姿态/设置并落盘", out["settings"]["rounds"] == 2)
cfg = tour_store.load_config()
report("28b 读回一致(路线 4 站 / 姿态 4 个 / 未改的设置保持默认)",
       cfg["stations"] == ROUTE
       and all(tour_store.pose_ok(cfg["poses"][w][a])
               for w in tour_store.WHICHES for a in ARMS)
       and cfg["settings"]["rounds"] == 2
       and cfg["settings"]["arm_order"] == "left_first"
       and cfg["settings"]["nav_mode"] == 0)
bad = (("rounds", -1), ("rounds", 1.5), ("flow_rounds", -1), ("arm_order", "both2"),
       ("nav_mode", 4), ("speed_ratio", 0), ("speed_ratio", True),
       ("leg_timeout_s", 1), ("arrive_tol_m", 1), ("arrive_tol_deg", 0),
       ("pose_timeout_s", 5000), ("nope", 1))
report("28c 非法设置逐项拒绝(文件内容不变)",
       all(_raises(lambda k=k, v=v: tour_store.update_config({"settings": {k: v}}))
           for k, v in bad) and tour_store.load_config() == cfg)
report("28d 非法站点逐项拒绝", all(
    _raises(lambda s=s: tour_store.update_config({"stations": [s]})) for s in (
        {"name": ""}, {"name": "a"}, {"name": "a", "x": 1.0, "y": "b"},
        {"name": "a", "x": 1.0, "y": 2.0, "work": "yes"},
        {"name": "a", "x": 1.0, "y": 2.0, "source": "x"},
        {"name": "a", "x": float("nan"), "y": 2.0})))
report("28e 非法姿态/未知字段拒绝",
       _raises(lambda: tour_store.update_config(
           {"poses": {"arrive": {"armleft": {"joints_deg": [1, 2, 3]}}}})) != ""
       and _raises(lambda: tour_store.update_config({"poses": {"nope": {}}})) != ""
       and _raises(lambda: tour_store.update_config({"what": 1})) != "")
report("28f set_pose 记录/清除(臂名接受中文)",
       tour_store.pose_ok(tour_store.set_pose(
           "arrive", "左臂", POSES["arrive"]["armleft"])["arrive"]["armleft"])
       and tour_store.set_pose("arrive", "armleft", None)["arrive"]["armleft"] is None)
pois = [{"id": "1", "metadata": {"display_name": "001"},
         "pose": {"x": 2.95, "y": -7.5, "yaw": 3.0}},
        {"id": "2", "metadata": {"display_name": " 002 "},
         "pose": {"x": 5.8, "y": -7.5, "yaw": 3.14}}]
new, notes = tour_store.refresh_poi_coords(ROUTE, pois)
report("28g 星标坐标刷新: 001 被拖动过→更新; 000 已不存在→保留并提示; 002 没变→不提示",
       abs(new[1]["x"] - 2.95) < 1e-9 and abs(new[1]["yaw"] - 3.0) < 1e-9
       and new[0]["x"] == 0.0 and len(notes) == 3 and "已不存在" in notes[0]
       and "坐标已按星标更新" in notes[1] and "已不存在" in notes[2], notes)
S0 = tour_store.DEFAULTS["settings"]
rd = tour_store.readiness({"stations": [], "poses": POSES, "settings": S0})
report("28h readiness: 空路线 + 没有工位 → 2 条缺项、无警告",
       rd["ok"] is False and len(rd["missing"]) == 2 and rd["warnings"] == [], rd)
rd = tour_store.readiness({"stations": ROUTE,
                           "poses": {"arrive": {"armleft": None, "armright": None},
                                     "leave": POSES["leave"]},
                           "settings": {**S0, "rounds": 0}})
report("28i readiness: 缺到位姿态 → 缺项; 圈数 0 → 无限循环提示",
       len(rd["missing"]) == 2 and "到位姿态" in rd["missing"][0]
       and any("无限循环" in w for w in rd["warnings"]), rd)
tour_store.CONFIG_PATH.write_text("{not json", encoding="utf-8")
report("28j 配置文件损坏 → 回默认不抛", tour_store.load_config() == tour_store.DEFAULTS)
tour_store.update_config({"stations": ROUTE, "poses": POSES})

# 29. CSV 日志
ch = FakeChassis()
ch.plan = [("fail",)]
t = setup("t29", ch=ch)
finish(t)
t.r.resume("retry_leg")
st = finish(t)
text = t.r._log_path.read_text(encoding="utf-8")
BOM = "\ufeff"
body = text[1:] if text.startswith(BOM) else text
rows = list(csv.DictReader(body.splitlines()))
report("29a CSV: BOM 只出现一次 + 表头正确 + 每步一行",
       text.startswith(BOM) and text.count(BOM) == 1
       and body.splitlines()[0] == ",".join(tour.CSV_COLS) and len(rows) > 10,
       f"rows={len(rows)}")
res = {r["结果"] for r in rows}
report("29b CSV 含暂停/恢复事件行, 末行为结束=完成, 流水线行备注带方案与起止时刻",
       {"暂停", "恢复"} <= res and rows[-1]["阶段"] == "结束"
       and rows[-1]["结果"] == "完成"
       and any(r["阶段"] == "流水线" and "方案=测试方案" in r["备注"]
               and "启动=" in r["备注"] for r in rows))
report("29c status.recent 与 CSV 同步(含结束行)",
       any(r["阶段"] == "结束" for r in st["recent"])
       and all(h in st["recent"][-1] for h in tour.CSV_COLS))

# 30. 纯函数
pa = tour.parse_action
report("30a parse_action 兼容嵌套/扁平/字符串/空",
       pa({"state": {"status": 4, "result": -1, "reason": "x"}}) == (4, -1, "x")
       and pa({"status": "Running", "result": "Success"}) == ("Running", "Success", "")
       and pa(None) == (None, None, ""))
report("30b _status_done / _result_ok",
       tour._status_done(0) is False and tour._status_done(1) is False
       and tour._status_done(3) is False and tour._status_done(4) is True
       and tour._status_done("working") is False and tour._status_done("paused") is False
       and tour._status_done("done") is True and tour._status_done("??") is None
       and tour._result_ok(0) and tour._result_ok(None) and tour._result_ok("success")
       and not tour._result_ok(-1) and not tour._result_ok(-2)
       and not tour._result_ok("aborted"))
report("30c wrap_yaw 归一化到 (-π, π]",
       abs(tour.wrap_yaw(3 * math.pi - 0.1) - (math.pi - 0.1)) < 1e-9
       and abs(tour.wrap_yaw(-3 * math.pi + 0.2) - (-math.pi + 0.2)) < 1e-9
       and abs(tour.wrap_yaw(-math.pi - 0.2) - (math.pi - 0.2)) < 1e-9)

rob = FakeRobot(joints=LEAVE)
r = tour.move_arm_to(rob, "armleft", LEAVE["armleft"], tol_deg=1.5,
                     timeout_s=5.0, speed=15)
report("30d move_arm_to: 已在容差内 → 直接跳过, 不下发运动",
       r["skipped"] is True and rob.moves == [], r)

rob = FakeRobot()
rob.stall_first["armleft"] = 1                    # 第一发没动
r = tour.move_arm_to(rob, "armleft", ARRIVE["armleft"], tol_deg=1.5,
                     timeout_s=5.0, speed=15)
report("30e move_arm_to: 第一发没到位 → 补走发 [当前关节, 目标] 后到位",
       r["ok"] and not r["skipped"] and len(rob.moves) == 2
       and len(rob.moves[1][1]) == 2 and rob.moves[1][1][0] == HOME
       and rob.q["armleft"] == ARRIVE["armleft"], rob.moves)

rob = FakeRobot()
rob.stall_targets["armleft"] = [ARRIVE["armleft"]]
try:
    tour.move_arm_to(rob, "armleft", ARRIVE["armleft"], tol_deg=1.5,
                     timeout_s=5.0, speed=15)
    ok = False
except tour.TourError as e:
    ok = e.code == "arm_pos"
report("30f move_arm_to: 补走后仍超差 → TourError(arm_pos)", ok)

# 31. 暂停点决定能否人工挪底盘/动臂
ch = FakeChassis()
ch.plan = [("working",)]
t = setup("t31a", ch=ch)
hold_at_drive(t)
report("31a 行驶步中: driving=True, 不许人工挪底盘、不许动臂",
       t.r.running and t.r.driving and not t.r.chassis_manual_ok)
t.r.pause("x")
finish(t)
report("31b 暂停在行驶(双臂已收好)→ 允许人工遥控底盘脱困, 仍不许动臂",
       not t.r.driving and t.r.chassis_manual_ok and t.r.arm_manual_blocked)
t.r.terminate("x")
finish(t)

rob = FakeRobot()
rob.stall_targets["armright"] = [ARRIVE["armright"]]
t = setup("t31c", robot=rob)
finish(t)
report("31c 暂停在到位姿态(臂可能伸在外面)→ 不许人工挪底盘, 但可以动臂处理",
       not t.r.chassis_manual_ok and not t.r.arm_manual_blocked)
t.r.terminate("x")
finish(t)
report("31d 终止后所有限制解除", not t.r.active and not t.r.chassis_manual_ok
       and not t.r.arm_manual_blocked)

# 32. 每站流水线轮次 = 0: 只到位不跑流水线(所有站只停靠, 双臂保持收好)
t = setup("t32a", settings={"flow_rounds": 0})
st = finish(t)
ev = canon(t.ev)
report("32a 轮次=0 → 整条路线只做 行驶+到位校验, 不摆到位姿态、不启动流水线",
       st["state"] == "done" and t.ff.starts == 0 and count(ev, "arrive") == 0
       and count(ev, "leave") == 2                  # 只有启动时那次收臂
       and [e for e in ev if e[0] == "drive"] == [("drive", 0.0), ("drive", 2.9), ("drive", 5.8), ("drive", 0.0)]
       and t.ch.moves == 4, f"ev={ev}")
report("32b 日志明确写出只到位模式, 且没有任何流水线启动记录",
       any("只到位不跑流水线" in ln for ln in st["log"])
       and not any("启动流水线" in ln for ln in st["log"]))

poses0 = {"arrive": {"armleft": None, "armright": None}, "leave": POSES["leave"]}
t = setup("t32c", robot=FakeRobot(joints=LEAVE), settings={"flow_rounds": 0}, poses=poses0)
st = finish(t)
report("32c 只到位模式: 没有到位姿态也能跑(两臂已在离开姿态则全程不动臂)",
       st["state"] == "done" and t.ch.moves == 4 and t.ev == [("drive", 0.0), ("drive", 2.9), ("drive", 5.8), ("drive", 0.0)],
       f"ev={t.ev}")

# 硬闸: 轮次为 0 时即使被误调用, 也绝不把 0 传给流水线(0 在流水线里=连续不限轮)
t = setup("t32d", settings={"flow_rounds": 0})
st = finish(t)
try:
    t.r._flow_step(stn("001", 2.9))
    guard = "no error"
except tour.TourError as e:
    guard = e.code
report("32d 硬闸: _flow_step 在轮次=0 时直接拒绝, start_flow 从未被调用",
       guard == "flow_rounds" and t.ff.starts == 0, guard)

report("32e 设置: flow_rounds 接受 0, 拒绝 -1 与 100",
       tour_store.update_config({"settings": {"flow_rounds": 0}})["settings"]["flow_rounds"] == 0
       and _raises(lambda: tour_store.update_config({"settings": {"flow_rounds": -1}})) != ""
       and _raises(lambda: tour_store.update_config({"settings": {"flow_rounds": 100}})) != ""
       and tour_store.update_config({"settings": {"flow_rounds": 1}})["settings"]["flow_rounds"] == 1)
S0 = tour_store.DEFAULTS["settings"]
rd = tour_store.readiness({"stations": [stn("001", 2.9)], "poses": poses0,
                           "settings": {**S0, "flow_rounds": 0}})
report("32f 只到位模式的前置: 不要求到位姿态、不要求勾了工位; 仍要求离开姿态; 给出提示",
       rd["ok"] and any("只到位" in w for w in rd["warnings"]), rd)
rd = tour_store.readiness({"stations": [stn("001", 2.9)], "poses": POSES,
                           "settings": {**S0, "flow_rounds": 0, "arrive_retries": 1}})
rd2 = tour_store.readiness({"stations": [stn("001", 2.9)],
                            "poses": {"arrive": POSES["arrive"], "leave": {"armleft": None, "armright": None}},
                            "settings": {**S0, "flow_rounds": 0}})
report("32g 只到位模式仍必须有离开姿态(行驶前靠它判断臂已收好)",
       rd2["ok"] is False and rd2["missing"] == ["未记录离开姿态·左臂", "未记录离开姿态·右臂"], rd2)
rd = tour_store.readiness({"stations": [stn("001", 2.9)], "poses": poses0,
                           "settings": {**S0, "flow_rounds": 2}})
report("32h 轮次>0 时照旧要求到位姿态(行为不变)",
       rd["ok"] is False and len(rd["missing"]) == 2 and "到位姿态" in rd["missing"][0], rd)

# 33. 到站重定位(12-07 上线): 行驶完先纠偏, 再做到位校验; 只在配置的那一站
class FakeReloc:
    """假的到站重定位(app.py 注入的那种签名): 记调用参数, 按 .plan 给结果。
    plan 项: "ok" 成功 / "fail" 没做成 / "raise" 抛 SlamtecError /
             ("block", evt) 一直等 evt(每拍调 on_tick, 用来测这一步中暂停)。"""
    def __init__(self, plan=None):
        self.plan, self.calls, self.ticks = list(plan or []), [], 0

    def __call__(self, x, y, half, tmo, on_tick=None):
        self.calls.append((round(x, 2), round(y, 2), half, tmo))
        self.ev.append(("reloc", round(x, 2)))
        kind = self.plan.pop(0) if self.plan else "ok"
        if isinstance(kind, tuple) and kind[0] == "block":
            while not kind[1].is_set():
                self.ticks += 1
                if on_tick:
                    on_tick()
                time.sleep(0.005)
        elif on_tick:
            on_tick()
        if kind == "fail":
            return {"ok": False, "reason": "超时: 底盘 20s 内没完成重定位,已取消"}
        if kind == "raise":
            raise SlamtecError("POST /api/core/motion/v1/actions HTTP 400")
        return {"ok": True, "quality_before": 63, "quality_after": 67,
                "shift_cm": 0.4, "dyaw_deg": 0.1, "seconds": 0.7}


REL = {"reloc_station": "000"}
t = setup("t33a", settings=REL, reloc=FakeReloc())
st = finish(t)
ev = canon(t.ev)
drives = [i for i, e in enumerate(ev) if e[0] == "drive"]
report("33a 配置 000 站: 每次走到 000(路线里出现两次)都重定位, 参数=站点坐标 ±2m/20s",
       st["state"] == "done" and t.deps.relocalize.calls == [(0.0, -7.5, 2.0, 20)] * 2,
       f"calls={t.deps.relocalize.calls} state={st['state']}")
report("33b 顺序: 重定位紧跟在开到 000 的行驶之后; 开到别的站(001/002)不重定位",
       all(ev[i + 1][:2] == ("reloc", 0.0) for i in drives if ev[i][1] == 0.0)
       and all(ev[i + 1][0] != "reloc" for i in drives if ev[i][1] != 0.0)
       and count(ev, "reloc") == 2, f"ev={ev}")
report("33c 日志写明可信区域与纠偏结果",
       any("到站重定位: 可信区域 「000」±2m" in ln for ln in st["log"])
       and any("重定位成功: 质量 63→67,修正 0.4cm/0.1°" in ln for ln in st["log"]))
rows = list(csv.reader(open(t.r._log_path, encoding="utf-8-sig")))
report("33d CSV 每次重定位一行(阶段=重定位, 结果=完成)",
       sum(1 for r in rows if len(r) > 9 and r[4] == "重定位" and r[8] == "完成") == 2,
       t.r._log_path)

t = setup("t33e", reloc=FakeReloc())
st = finish(t)
report("33e 没配置站名(默认空): 一次都不重定位, 时序与以前一致",
       st["state"] == "done" and t.deps.relocalize.calls == [], st["state"])
t = setup("t33f", settings={"reloc_station": "999"}, reloc=FakeReloc())
st = finish(t)
report("33f 配置的站不在路线里: 不重定位(启动前置检查会给出警告)",
       st["state"] == "done" and t.deps.relocalize.calls == [], st["state"])
t = setup("t33g", settings={**REL, "reloc_half_m": 0, "reloc_timeout_s": 7},
          reloc=FakeReloc())
st = finish(t)
report("33g 可信区域 0 = 全图; 自定义超时原样传给重定位",
       st["state"] == "done" and t.deps.relocalize.calls[0][:2] == (0.0, -7.5)
       and t.deps.relocalize.calls[0][2:] == (0.0, 7)
       and any("可信区域 全图,超时 7s" in ln for ln in st["log"]), t.deps.relocalize.calls)

rc = FakeReloc(plan=["fail"])
t = setup("t33h", settings=REL, reloc=rc)
st = finish(t)
report("33h 重定位没做成 → 暂停在「重定位」步, 可选 重试/跳过重定位/终止",
       st["state"] == "paused" and st["paused_step"] == "relocalize"
       and st["resume_actions"] == ["retry", "skip_reloc", "terminate"]
       and "到站重定位没做成: 超时" in st["paused_reason"], st)
report("33i 暂停在重定位步: 双臂已收好 → 允许人工挪底盘、不许动臂",
       t.r.chassis_manual_ok and t.r.arm_manual_blocked)
t.r.resume("retry")
st = finish(t)
report("33j 「重试本步」→ 再做一次重定位, 成功后继续跑完(终点 000 再做一次, 共 3 次调用)",
       st["state"] == "done" and len(rc.calls) == 3
       and st["step_marks"]["relocalize"] == "done", (st["state"], rc.calls))

rc = FakeReloc(plan=["fail"])
t = setup("t33k", settings=REL, reloc=rc)
finish(t)
t.r.resume("skip_reloc")
st = finish(t)
ev = canon(t.ev)
report("33k 「跳过重定位继续」→ 本站不再重定位, 照做到位校验并跑完(终点 000 照做, 共 2 次调用)",
       st["state"] == "done" and len(rc.calls) == 2
       and any("跳过重定位继续" in ln for ln in st["log"]), (st["state"], rc.calls))

rc = FakeReloc(plan=["raise"])
t = setup("t33l", settings=REL, reloc=rc)
st = finish(t)
report("33l 重定位时底盘通信错误 → 暂停并说明原因",
       st["state"] == "paused" and st["paused_step"] == "relocalize"
       and "重定位时底盘通信错误" in st["paused_reason"], st["paused_reason"])
t.r.terminate("x")
finish(t)

gate = threading.Event()
rc = FakeReloc(plan=[("block", gate)])
t = setup("t33m", settings=REL, reloc=rc)
assert wait_for(lambda: t.r.status()["step"] == "relocalize" and rc.calls, 5.0), \
    "没进入重定位步"
t.r.pause("x")
st = finish(t)
report("33m 重定位进行中人工 ⏸ → 这一暂停请求被消费, 停在「重定位」步",
       st["state"] == "paused" and st["paused_step"] == "relocalize", st)
gate.set()
t.r.terminate("x")
finish(t)

t = setup("t33n", settings=REL)
st = finish(t)
report("33n 配了重定位但运行环境没接入(app.py 没装配)→ 明确报错暂停, 不悄悄跳过",
       st["state"] == "paused" and "运行环境没接入重定位" in st["paused_reason"],
       st["paused_reason"])
t.r.terminate("x")
finish(t)

report("33o 常量: 步骤/中文名/收臂步/恢复动作都登记了重定位",
       "relocalize" in tour.STEPS and tour.STEPS[tour.STEPS.index("drive") + 1] == "relocalize"
       and tour.STEP_CN["relocalize"] == "重定位" and "relocalize" in tour.STOWED_STEPS
       and "skip_reloc" in tour.ACTIONS and tour.ACTIONS_CN["skip_reloc"] == "跳过重定位继续"
       and tour.ACT_RELOC == ("retry", "skip_reloc", "terminate"))
s33 = tour_store.update_config({"settings": {"reloc_station": " 000 ", "reloc_half_m": 3.5,
                                              "reloc_timeout_s": 9}})["settings"]
report("33p 设置项: 站名/半边长/超时可存可读, 非法值拒绝",
       {"reloc_station", "reloc_half_m", "reloc_timeout_s"} <= set(tour_store.DEFAULTS["settings"])
       and (s33["reloc_station"], s33["reloc_half_m"], s33["reloc_timeout_s"]) == ("000", 3.5, 9)
       and _raises(lambda: tour_store.update_config({"settings": {"reloc_station": 5}})) != ""
       and _raises(lambda: tour_store.update_config({"settings": {"reloc_half_m": 11}})) != ""
       and _raises(lambda: tour_store.update_config({"settings": {"reloc_timeout_s": 2}})) != ""
       and tour_store.update_config({"settings": {"reloc_station": ""}})["settings"]["reloc_station"] == "")

tour.POLL_S, tour.FLOW_POLL_S, tour.SETTLE_S = _OLD_TIMING
n_ok = sum(1 for _, ok in RESULTS if ok)
print(f"\n==== {n_ok}/{len(RESULTS)} 通过 ====")
sys.exit(1 if n_ok != len(RESULTS) else 0)
