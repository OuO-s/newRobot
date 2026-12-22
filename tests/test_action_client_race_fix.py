#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""rclpy ActionClient 应答竞态修补 离线回归(2026-12-22)。

背景见 action_client_race_fix.py 的模块说明:一条臂走完当前动作后原地停 60s 再
自己继续,根因是 Humble rclpy 的 send_goal_async 先 publish 后登记,应答线程抢在
登记之前把回执当"多出来的"丢弃。

覆盖:
  A 假基类(复刻 Humble 的"先 publish 后登记"时序,不需要 ROS)
    A1 不修补 + 登记前让出 GIL → 应答被丢弃,调用方一个都等不到(复现线上现象)
    A2 修补后同样条件 → 全部完成,且每次打一条 ARM_PROXY_RACE_AVOIDED
    A3 取结果 / 取消 两条同构路径同样盖住
    A2b 连续发送被卡住 → 结果照样正确;SEND_SLOW 记满,RACE_AVOIDED 会少计(口径见下)
    A3 取结果 / 取消 两条同构路径同样盖住
    A4 正常路径(不让出) → 修补版零丢弃,且不打任何留证(无假阳性)
    A5 随机卡顿压测 → 零丢弃、零挂死
       a) 单线程发一条等一条: SEND_SLOW 是完整口径(卡过 >5ms 的每次都记)
       b) 三线程并发: 只看结果正确

留证口径:SEND_SLOW 记"发布线程在发送+登记这段被卡住"的全部次数;RACE_AVOIDED 只记
"回执已经在登记完成前被应答线程取走"的那些。连续发送/多臂并发时,应答线程卡在上一条
分发里等锁、不会去取后面的回执(同一把锁的另一种保护),那些回执轮到处理时登记早已
完成,不计入 RACE_AVOIDED。
    A6 发送途中抛异常 → 异常照常抛出、锁已释放,后续发送不受影响
    A7 基类 execute 不是协程函数时也正常工作(换版本防护)
  B 安装与接入
    B1 install() 把 module.ActionClient 换成原版的子类;幂等;缺 ActionClient 抛异常
    B2 camera_bridge._arm_client 在构造 ArmClient 之前调用 _install_action_client_race_fix
    B3 _install_action_client_race_fix 装不上时不抛(打一行后照旧用原版)
  C 带环境才跑(--ros):真实 rclpy + 厂商原版 ArmClient 对假 fd_arm_server
    C1 原版客户端正常路径可用(基线)
    C2 [仅提示] 原版客户端在"发布后登记前"被卡住 → timeout(证明本机库确有此竞态)
    C3 修补版 + 同样被卡住 → 全部成功并留证
    C4 修补版 + 纯线程争用 → 全部成功
    C5 真实 camera_bridge 模块: _arm_client 装上修补、_arm_move_traj 端到端可用

用法: /usr/bin/python3 -I tests/test_action_client_race_fix.py
      先 source ROS 与 fd_ws 环境再加 --ros 跑 C 组(自动切到隔离域 91,不碰机器人的域 25)
"""
import ast
import asyncio
import inspect
import queue
import random
import sys
import threading
import time
import types
from pathlib import Path

WEB = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(WEB))

import action_client_race_fix as fix  # noqa: E402

FAILS = []


def check(name, cond, detail=""):
    print(("PASS " if cond else "FAIL ") + name
          + (f"  [{detail}]" if detail and not cond else ""))
    if not cond:
        FAILS.append(name)


# ---------------------------------------------------------------------------
# 假基类: 只保留与竞态有关的 Humble ActionClient 时序
#   发布线程: _publish(C 层已发出) → after_publish() → 登记
#   应答线程: take_data() 取到应答立即 execute() → 查不到登记就丢
# ---------------------------------------------------------------------------
class _Future:
    def __init__(self):
        self._ev = threading.Event()
        self._result = None

    def set_result(self, r):
        self._result = r
        self._ev.set()

    def done(self):
        return self._ev.is_set()

    def result(self, timeout=None):
        self._ev.wait(timeout)
        return self._result


class _GoalId:
    def __init__(self, n):
        self.uuid = bytes([n % 250 + 1]) * 16


class FakeBase:
    LATENCY = 0.004                       # "服务端"应答延迟(秒)

    def __init__(self):
        self._pending_goal_requests = {}
        self._goal_sequence_number_to_goal_id = {}
        self._pending_result_requests = {}
        self._pending_cancel_requests = {}
        self._seq = {"goal": 0, "result": 0, "cancel": 0}
        self._q = queue.Queue()
        self._handles = {}                # (kind, seq) -> 带 goal_id 的句柄
        self.dropped = 0                  # = "Ignoring unexpected ... response" 的次数

    def after_publish(self, kind):        # 测试注入点: publish 之后、登记之前
        pass

    def _publish(self, kind):
        self._seq[kind] += 1
        seq = self._seq[kind]
        threading.Timer(self.LATENCY, self._q.put, ((kind, seq, "ok"),)).start()
        return seq

    def _register(self, kind, seq):
        fut = _Future()
        getattr(self, "_pending_%s_requests" % kind)[seq] = fut
        return fut

    def send_goal_async(self, goal, feedback_callback=None, goal_uuid=None):
        gid = _GoalId(self._seq["goal"] + 1)
        seq = self._publish("goal")
        self.after_publish("goal")
        fut = self._register("goal", seq)
        self._goal_sequence_number_to_goal_id[seq] = gid
        self._handles[("goal", seq)] = types.SimpleNamespace(goal_id=gid)
        return fut

    def _get_result_async(self, goal_handle):
        seq = self._publish("result")
        self.after_publish("result")
        return self._register("result", seq)

    def _cancel_goal_async(self, goal_handle):
        seq = self._publish("cancel")
        self.after_publish("cancel")
        return self._register("cancel", seq)

    def take_data(self):
        try:
            return self.take_from(self._q.get(timeout=0.01))
        except queue.Empty:
            return {}

    @staticmethod
    def take_from(item):
        kind, seq, resp = item
        return {kind: (seq, resp)}

    def _dispatch(self, taken_data):
        kind, (seq, resp) = next(iter(taken_data.items()))
        fut = getattr(self, "_pending_%s_requests" % kind).get(seq)
        if fut is None:
            self.dropped += 1
            return
        fut.set_result(self._handles.get((kind, seq), resp))

    async def execute(self, taken_data):
        self._dispatch(taken_data)


def _stall(kind):
    time.sleep(0.03)                      # 让出 GIL 30ms: 足够应答到达并被应答线程处理


class FakeStall(FakeBase):
    after_publish = staticmethod(_stall)


class FakeStallResult(FakeBase):
    @staticmethod
    def after_publish(kind):
        if kind in ("result", "cancel"):   # 取结果、取消这两条同构路径
            _stall(kind)


class FakeStallSync(FakeStall):           # execute 不是协程函数的基类
    def execute(self, taken_data):
        self._dispatch(taken_data)


class FakeBoom(FakeBase):
    boom = False

    def send_goal_async(self, goal, feedback_callback=None, goal_uuid=None):
        if FakeBoom.boom:
            self._publish("goal")         # 已发出,登记之前抛异常
            raise RuntimeError("boom-after-publish")
        return super().send_goal_async(goal, feedback_callback, goal_uuid)


class Harness:
    """一个"应答线程": 取到应答立刻分发,与真实 executor 的时序一致。"""

    def __init__(self, client_cls):
        self.c = client_cls()
        self._stop = threading.Event()
        self._t = threading.Thread(target=self._loop, daemon=True)
        self._t.start()

    def _loop(self):
        while not self._stop.is_set():
            data = self.c.take_data()
            if data:
                out = self.c.execute(data)
                if inspect.isawaitable(out):
                    asyncio.run(out)

    def close(self):
        self._stop.set()
        self._t.join(2)


def _wait_all(futs, timeout=3.0):
    end = time.time() + timeout
    return all(f.result(timeout=max(0.0, end - time.time())) is not None for f in futs)


def _arm(name="armright"):
    return types.SimpleNamespace(arm_name=name)


# --------------------------------------------------------------------------- A
def a1_unpatched_reproduces():
    h = Harness(FakeStall)
    try:
        futs = [h.c.send_goal_async(_arm()) for _ in range(10)]
        time.sleep(0.3)
        check("A1 不修补: 回执被当成多出来的丢弃(10/10)", h.c.dropped == 10, f"dropped={h.c.dropped}")
        check("A1 不修补: 调用方一个都等不到(= 线上空等到超时)", not any(f.done() for f in futs))
    finally:
        h.close()


def a2_patched_survives():
    lines = []
    Safe = fix.make_race_safe(FakeStall, log=lines.append)
    h = Harness(Safe)
    try:
        # 隔离场景(发一条、等它完成、歇一下再发下一条): 应答线程空闲,回执在登记完成前就被取走
        futs = []
        for _ in range(10):
            futs.append(h.c.send_goal_async(_arm()))
            futs[-1].result(3.0)
            time.sleep(0.02)                 # 让应答线程把这一条分发完、回到空闲
        race = [l for l in lines if l.startswith(fix.RACE_AVOIDED_TAG)]
        slow = [l for l in lines if l.startswith(fix.SLOW_TAG)]
        check("A2 修补后: 10 个目标全部拿到回执", all(f.done() for f in futs) and not h.c.dropped,
              f"dropped={h.c.dropped}")
        check("A2 留证: 窗口被撑开 10 次 → SEND_SLOW 10 条(带 gc 计数、标对了臂)",
              len(slow) == 10 and all("gc=" in l and "kind=goal" in l and "arm=armright" in l for l in slow),
              slow[:1])
        check("A2 留证: 回执先到 10 次 → RACE_AVOIDED 10 条,类型/臂都对",
              len(race) == 10 and all("kind=goal" in l and "arm=armright" in l for l in race),
              f"{len(race)} {race[:1]}")
        import re
        win = [float(m.group(1)) for l in race for m in [re.search(r"window_ms=([0-9.]+)", l)] if m]
        take = [float(m.group(1)) for l in race for m in [re.search(r"take_ms=([0-9.]+)", l)] if m]
        check("A2 留证: 时长如实(登记 ≥20ms 才完成,回执 <10ms 就到了)",
              len(win) == 10 and min(win) >= 20.0 and len(take) == 10 and max(take) < 10.0,
              f"win_min={min(win) if win else None} take_max={max(take) if take else None}")
    finally:
        h.close()


def a2b_back_to_back_sends():
    """连续发送: 应答线程卡在上一条的分发里等锁,不会去取后面的回执 —— 同一把锁的
    另一种保护。结果必须正确、SEND_SLOW 必须记满;RACE_AVOIDED 会少计,不作条数断言。"""
    lines = []
    Safe = fix.make_race_safe(FakeStall, log=lines.append)
    h = Harness(Safe)
    try:
        futs = [h.c.send_goal_async(_arm()) for _ in range(20)]
        ok = _wait_all(futs)
        time.sleep(0.05)
        slow = [l for l in lines if l.startswith(fix.SLOW_TAG)]
        race = [l for l in lines if l.startswith(fix.RACE_AVOIDED_TAG)]
        check("A2b 连续发送 · 被卡住: 20 个目标全部完成、零丢弃", ok and not h.c.dropped,
              f"dropped={h.c.dropped}")
        check("A2b 连续发送: SEND_SLOW 如实记满 20 条", len(slow) == 20, len(slow))
        print(f"     (连续发送时 RACE_AVOIDED 记到 {len(race)}/20;其余是应答线程等锁期间没去取回执,同样没出事)")
    finally:
        h.close()


def a3_result_and_cancel_paths():
    # 取结果: 不修补
    h = Harness(FakeStallResult)
    try:
        handles = [f.result(3.0) for f in [h.c.send_goal_async(_arm("armleft")) for _ in range(5)]]
        rfuts = [h.c._get_result_async(hd) for hd in handles]
        time.sleep(0.2)
        check("A3 取结果 · 不修补: 结果回执被丢弃", h.c.dropped == 5 and not any(f.done() for f in rfuts),
              f"dropped={h.c.dropped}")
    finally:
        h.close()
    # 取结果 + 取消: 修补
    lines = []
    Safe = fix.make_race_safe(FakeStallResult, log=lines.append)
    h = Harness(Safe)
    try:
        handles = []
        for _ in range(5):                    # 发一条等一条(隔离场景)
            handles.append(h.c.send_goal_async(_arm("armleft")).result(3.0))
            time.sleep(0.02)
        rfuts = []
        for hd in handles:                    # 取结果
            rfuts.append(h.c._get_result_async(hd))
            rfuts[-1].result(3.0)
            time.sleep(0.02)
        cfuts = []
        for hd in handles:                    # 取消
            cfuts.append(h.c._cancel_goal_async(hd))
            cfuts[-1].result(3.0)
            time.sleep(0.02)
        time.sleep(0.05)
        check("A3 取结果/取消 · 修补后: 全部拿到回执",
              all(f.done() for f in rfuts + cfuts) and not h.c.dropped, f"dropped={h.c.dropped}")
        res = [l for l in lines if l.startswith(fix.RACE_AVOIDED_TAG) and "kind=result" in l]
        can = [l for l in lines if l.startswith(fix.RACE_AVOIDED_TAG) and "kind=cancel" in l]
        check("A3 留证: result 5 条且标对了臂(沿用 goal 的臂)",
              len(res) == 5 and all("arm=armleft" in l for l in res), f"{len(res)} {res[:1]}")
        check("A3 留证: cancel 5 条", len(can) == 5, f"cancel={len(can)}")
    finally:
        h.close()


def a4_normal_path_no_false_positive():
    lines = []
    Safe = fix.make_race_safe(FakeBase, log=lines.append)
    h = Harness(Safe)
    try:
        futs = []
        ths = [threading.Thread(target=lambda: futs.extend(
            h.c.send_goal_async(_arm()) for _ in range(100))) for _ in range(3)]
        for t in ths:
            t.start()
        for t in ths:
            t.join(10)
        ok = _wait_all(futs)
        time.sleep(0.05)
        check("A4 正常路径: 300 个目标全部完成、零丢弃", len(futs) == 300 and ok and not h.c.dropped)
        check("A4 正常路径: 不打任何留证(无假阳性)", lines == [], f"lines={len(lines)}")
    finally:
        h.close()


def a5_stress_with_random_stalls():
    lines = []
    rnd = random.Random(3)

    class FakeRnd(FakeBase):
        @staticmethod
        def after_publish(kind):
            if rnd.random() < 0.5:
                time.sleep(rnd.uniform(0.0, 0.012))    # 0~12ms: 一部分比应答延迟(4ms)长

    Safe = fix.make_race_safe(FakeRnd, log=lines.append)

    # a) 单发布线程、发一条等一条: 窗口每撑开一次 SEND_SLOW 记一条(完整口径)
    h = Harness(Safe)
    n = 300
    stuck = []

    def seq_worker():
        for _ in range(n):
            f = h.c.send_goal_async(_arm())
            hd = f.result(5.0)
            if hd is None:
                stuck.append("goal")
                return
            if h.c._get_result_async(hd).result(5.0) is None:
                stuck.append("result")
                return
            time.sleep(0.002)

    t = threading.Thread(target=seq_worker)
    t.start()
    t.join(150)
    finished = not t.is_alive()
    time.sleep(0.05)
    h.close()
    slow = [l for l in lines if l.startswith(fix.SLOW_TAG)]
    check("A5a 单线程随机卡顿(发一条等一条): 300 目标 + 300 取结果全部完成、零丢弃、无挂死",
          finished and not stuck and not h.c.dropped, f"finished={finished} stuck={stuck}")
    check("A5a SEND_SLOW 是完整口径: 卡过 >5ms 的发送都记到了(≥100 条)", len(slow) >= 100,
          f"slow={len(slow)}")

    # b) 三发布线程: 结果照样正确。留证会少计(应答线程等锁期间不取后面的回执),不作条数断言
    lines.clear()
    h = Harness(Safe)
    futs = []
    lock = threading.Lock()

    def worker():
        local = []
        for _ in range(700):
            f = h.c.send_goal_async(_arm("armleft"))
            local.append(f)
            hd = f.result(5.0)
            if hd is None:
                break
            local.append(h.c._get_result_async(hd))
        with lock:
            futs.extend(local)

    ths = [threading.Thread(target=worker) for _ in range(3)]
    t0 = time.time()
    for t in ths:
        t.start()
    for t in ths:
        t.join(60)
    alive = all(not t.is_alive() for t in ths)
    ok = _wait_all(futs)
    h.close()
    check("A5b 三线程随机卡顿压测: 2100 目标 + 2100 取结果全部完成、零丢弃、无挂死",
          alive and len(futs) == 4200 and ok and not h.c.dropped,
          f"futs={len(futs)} dropped={h.c.dropped} alive={alive} {time.time() - t0:.1f}s")
    print(f"     (压测 {time.time() - t0:.1f}s; SEND_SLOW {sum(l.startswith(fix.SLOW_TAG) for l in lines)} 条, "
          f"RACE_AVOIDED {sum(l.startswith(fix.RACE_AVOIDED_TAG) for l in lines)} 条)")


def a6_exception_releases_lock():
    Safe = fix.make_race_safe(FakeBoom)
    h = Harness(Safe)
    try:
        FakeBoom.boom = True
        raised = False
        try:
            h.c.send_goal_async(_arm())
        except RuntimeError:
            raised = True
        FakeBoom.boom = False
        check("A6 发送途中抛异常: 照常抛给调用方", raised)
        f = h.c.send_goal_async(_arm())
        time.sleep(0.05)
        # 中途抛异常的那次没登记,它的回执被丢是正确的;之后的发送必须正常
        check("A6 异常之后锁已释放: 后续发送正常完成(只丢了中途失败那一条的回执)",
              f.result(3.0) is not None and h.c.dropped == 1, f"dropped={h.c.dropped}")
    finally:
        FakeBoom.boom = False
        h.close()


def a7_sync_execute_base():
    Safe = fix.make_race_safe(FakeStallSync)
    h = Harness(Safe)
    try:
        futs = [h.c.send_goal_async(_arm()) for _ in range(5)]
        check("A7 基类 execute 非协程时: 修补版同样生效", _wait_all(futs) and not h.c.dropped)
    finally:
        h.close()


# --------------------------------------------------------------------------- B
class _Orig(FakeBase):
    """占位的"原版 ActionClient": 带 execute,好让 install() 真的包一层。"""


def b1_install():
    mod = types.SimpleNamespace(__name__="fake_arm_client", ActionClient=_Orig)
    cls = fix.install(mod, log=lambda s: None)
    check("B1 install: module.ActionClient 换成原版的子类",
          mod.ActionClient is cls and issubclass(cls, _Orig) and cls is not _Orig)
    check("B1 install: 标记可供诊断查询", fix.is_race_safe(cls) and fix.is_race_safe(cls()) and not fix.is_race_safe(_Orig))
    again = fix.install(mod)
    check("B1 install: 幂等(重复安装不再包一层)", again is cls)
    raised = False
    try:
        fix.install(types.SimpleNamespace(__name__="no_ac"))
    except Exception:                                      # noqa: BLE001
        raised = True
    check("B1 install: module 没有 ActionClient 时抛异常(交给调用方兜底)", raised)
    raised = False
    try:
        fix.install(types.SimpleNamespace(__name__="not_ac", ActionClient=int))
    except TypeError:
        raised = True
    check("B1 install: 传入的不是 ActionClient 时拒绝包装并说明原因", raised)


def b2_bridge_hooks_before_arm_client():
    src = (WEB / "camera_bridge.py").read_text(encoding="utf-8")
    fn = next(n for n in ast.parse(src).body
              if isinstance(n, ast.FunctionDef) and n.name == "_arm_client")
    order = []
    for n in ast.walk(fn):
        if isinstance(n, ast.Call):
            name = getattr(n.func, "id", None) or getattr(n.func, "attr", None)
            if name in ("_install_action_client_race_fix", "ArmClient"):
                order.append((n.lineno, name))
    order.sort()
    names = [n for _, n in order]
    check("B2 桥接入: _arm_client 构造 ArmClient 之前先装修补",
          "_install_action_client_race_fix" in names and "ArmClient" in names
          and names.index("_install_action_client_race_fix") < names.index("ArmClient"), names)


def _fn_from_bridge(fn_name):
    """从需要 ROS 环境的模块里单独取出一个函数(不 import 整个模块)。"""
    tree = ast.parse((WEB / "camera_bridge.py").read_text(encoding="utf-8"))
    for node in tree.body:
        if isinstance(node, ast.FunctionDef) and node.name == fn_name:
            ns = {"os": __import__("os")}
            exec(compile(ast.Module(body=[node], type_ignores=[]), "camera_bridge.py", "exec"), ns)
            return ns[fn_name]
    raise AssertionError(f"camera_bridge.py 里没有函数 {fn_name}")


def b3_bridge_hook_is_fail_safe():
    fn = _fn_from_bridge("_install_action_client_race_fix")
    out = []
    saved = {k: sys.modules.get(k) for k in ("fd_arm_api", "fd_arm_api.arm_client")}
    try:
        # a) 厂商库导入不了 → 不抛
        sys.modules["fd_arm_api"] = None
        sys.modules.pop("fd_arm_api.arm_client", None)
        raised = False
        try:
            with_print = {"print": lambda *a, **k: out.append(" ".join(str(x) for x in a))}
            exec("pass")
            import builtins
            real_print = builtins.print
            builtins.print = with_print["print"]
            try:
                fn()
            finally:
                builtins.print = real_print
        except Exception:                                  # noqa: BLE001
            raised = True
        check("B3 桥接入: 厂商库导入失败时不抛(照旧用原版)", not raised and any("UNAVAILABLE" in o for o in out), out)
        # b) 有厂商库 → 装上并打一行
        out.clear()
        fake_mod = types.SimpleNamespace(__name__="fake_arm_client", ActionClient=_Orig)
        pkg = types.ModuleType("fd_arm_api")
        pkg.arm_client = fake_mod
        sys.modules["fd_arm_api"] = pkg
        sys.modules["fd_arm_api.arm_client"] = fake_mod
        import builtins
        real_print = builtins.print
        builtins.print = lambda *a, **k: out.append(" ".join(str(x) for x in a))
        try:
            fn()
        finally:
            builtins.print = real_print
        check("B3 桥接入: 正常时装上修补并打一行 ARM_PROXY_RACE_FIX",
              fix.is_race_safe(fake_mod.ActionClient) and any("ARM_PROXY_RACE_FIX" in o for o in out), out)
    finally:
        for k, v in saved.items():
            if v is None:
                sys.modules.pop(k, None)
            else:
                sys.modules[k] = v


# --------------------------------------------------------------------------- C
def ros_group():
    import os
    import contextlib
    import io
    import math
    # -I 隔离模式会忽略环境里的 PYTHONPATH(source setup.bash 设的 overlay 路径),这里手动补回
    for p in os.environ.get("PYTHONPATH", "").split(os.pathsep):
        if p and p not in sys.path:
            sys.path.append(p)
    # 隔离域: 机器人栈在域 25,这里用 91 + 仅回环,互不可见(须在 rclpy.init 之前)
    os.environ["ROS_DOMAIN_ID"] = "91"
    os.environ["ROS_LOCALHOST_ONLY"] = "1"
    import rclpy
    from rclpy.action import ActionServer, GoalResponse
    from rclpy.executors import SingleThreadedExecutor
    from fd_msgs.action import ArmFollowTrajectory
    from fd_msgs.srv import ArmSetSpeed
    import fd_arm_api.arm_client as ac
    from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint

    rclpy.init()
    srv = rclpy.node.Node("tl_race_fix_fake_arm_server")
    srv_exec = SingleThreadedExecutor()
    srv_exec.add_node(srv)
    threading.Thread(target=srv_exec.spin, daemon=True).start()

    def goal_cb(uuid):
        return GoalResponse.ACCEPT

    def execute_cb(gh):
        time.sleep(0.05)
        r = ArmFollowTrajectory.Result()
        r.result_code = ArmFollowTrajectory.Result.RESULT_SUCCESS
        r.message = "ok"
        r.final_joint_positions_rad = [0.0] * 7
        gh.succeed()
        return r

    def speed_cb(req, resp):
        resp.success = True
        resp.message = "ok"
        return resp

    ActionServer(srv, ArmFollowTrajectory, "/fd_arm/follow_trajectory",
                 execute_callback=execute_cb, goal_callback=goal_cb)
    srv.create_service(ArmSetSpeed, "/fd_arm/set_speed", speed_cb)
    time.sleep(1.5)                        # 等发现

    def traj(seed=0, n=40):
        msg = JointTrajectory()
        t = 0.0
        for k in range(n):
            pt = JointTrajectoryPoint()
            pt.positions = [math.radians(2.0 * ((k * (j + 2) + seed) % 7 - 3)) for j in range(7)]
            pt.time_from_start.sec = int(t)
            pt.time_from_start.nanosec = int((t - int(t)) * 1e9)
            msg.points.append(pt)
            t += 0.01
        return msg

    class Window:
        """在 C 层 publish 之后、Python 登记之前让出 GIL: 人为撑开竞态窗口。"""

        def __init__(self, real, ms):
            self._real, self._ms = real, ms

        def __getattr__(self, name):
            return getattr(self._real, name)

        def send_goal_request(self, req):
            seq = self._real.send_goal_request(req)
            time.sleep(self._ms / 1000.0)
            return seq

    # C1 基线: 原版客户端正常路径
    client = ac.ArmClient(node=None)
    time.sleep(0.8)
    r0 = [client.follow_trajectory("armright", traj(k), timeout_sec=5.0, pre_interpolated=True)
          for k in range(20)]
    check("C1 原版客户端 · 正常路径: 20 个目标全部成功", all(r.success for r in r0),
          [r.message for r in r0 if not r.success][:2])

    # C2 [仅提示] 原版客户端 + 撑开窗口
    client._follow._client_handle = Window(client._follow._client_handle, 50)
    r1 = [client.follow_trajectory("armright", traj(k), timeout_sec=2.0, pre_interpolated=True)
          for k in range(6)]
    bad1 = [r for r in r1 if not r.success]
    print(f"INFO C2 原版客户端 · 发布后登记前被卡 50ms: {len(bad1)}/6 失败 "
          f"({sorted({r.message for r in bad1})}) —— 失败才说明本机 rclpy 确有此竞态")
    client.destroy()

    # C3 修补版 + 撑开窗口
    lines = []
    orig_ac = ac.ActionClient            # 留着给 C5: 让桥模块在"没装过"的状态下自己装一遍
    fix.install(ac, log=lines.append)
    client = ac.ArmClient(node=None)
    time.sleep(0.8)
    client._follow._client_handle = Window(client._follow._client_handle, 50)
    r2 = [client.follow_trajectory("armleft", traj(k), timeout_sec=2.0, pre_interpolated=True)
          for k in range(8)]
    time.sleep(0.1)
    race = [l for l in lines if l.startswith(fix.RACE_AVOIDED_TAG)]
    slow = [l for l in lines if l.startswith(fix.SLOW_TAG)]
    check("C3 修补版 · 同样被卡 50ms: 8 个目标全部成功", all(r.success for r in r2),
          [r.message for r in r2 if not r.success][:2])
    check("C3 修补版 · 回执先到 8 次全部留证(RACE_AVOIDED)且标对了臂",
          len(race) == 8 and all("kind=goal" in l and "arm=armleft" in l for l in race),
          f"{len(race)} {race[:1]}")
    check("C3 修补版 · 窗口被撑开 8 次全部留证(SEND_SLOW, ≥50ms)",
          len(slow) == 8 and all("window_ms=5" in l and "kind=goal" in l for l in slow),
          f"{len(slow)} {slow[:1]}")

    # C4 修补版 · 纯线程争用
    client.destroy()
    fix.install(ac, log=lines.append)      # 幂等
    client = ac.ArmClient(node=None)
    time.sleep(0.8)
    stop = threading.Event()

    def hog():
        while not stop.is_set():
            x = 0
            for k in range(900):
                x += k * k % 7
            time.sleep(0.0004)

    hogs = [threading.Thread(target=hog, daemon=True) for _ in range(2)]
    for t in hogs:
        t.start()
    res = []
    lk = threading.Lock()

    def arm_worker(arm, n):
        for k in range(n):
            r = client.follow_trajectory(arm, traj(k, 20 + 12 * (k % 5)), timeout_sec=5.0,
                                         pre_interpolated=True)
            with lk:
                res.append(r)
            time.sleep(0.01)

    ths = [threading.Thread(target=arm_worker, args=(a, 120)) for a in ("armleft", "armright")]
    for t in ths:
        t.start()
    for t in ths:
        t.join(240)
    stop.set()
    done = all(not t.is_alive() for t in ths)
    bad4 = [r for r in res if not r.success]
    check("C4 修补版 · 纯线程争用: 240 个目标全部成功、无挂死", done and len(res) == 240 and not bad4,
          f"n={len(res)} done={done} bad={[r.message for r in bad4][:2]}")
    client.destroy()

    # C5 真实 camera_bridge 模块
    import importlib.util
    ac.ActionClient = orig_ac            # 还原成"没装过",桥模块里的安装才会用它自己的 print
    spec = importlib.util.spec_from_file_location("tl_bridge_under_test", WEB / "camera_bridge.py")
    bridge = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(bridge)
    with contextlib.redirect_stdout(io.StringIO()) as cap0:
        client = bridge._arm_client()
    boot = cap0.getvalue().splitlines()
    check("C5 桥: _arm_client 之后厂商客户端的 action client 是修补版",
          client is not None and fix.is_race_safe(client._follow)
          and fix.is_race_safe(client._move_loc) and fix.is_race_safe(client._move_tgt),
          f"err={bridge.ARM_PROXY['err']}")
    q0 = [5.0, -10.0, 20.0, 30.0, -5.0, 60.0, 0.0]
    out = []
    with contextlib.redirect_stdout(io.StringIO()) as cap:
        client._follow._client_handle = Window(client._follow._client_handle, 50)
        code, body = bridge._arm_move_traj({
            "arm": "armright", "trajectory_deg": [[v + 1.0 for v in q0], [v + 2.0 for v in q0]],
            "speed": 35, "timeout": 5.0, "block": 1, "q_init_deg": q0})
        time.sleep(0.1)
        code_d, body_d = bridge._arm_move_traj({
            "arm": "armright", "trajectory_deg": [[v + 1.0 for v in q0]],
            "speed": 35, "timeout": 5.0, "block": 1, "q_init_deg": q0, "dry_run": 1})
        out = cap.getvalue().splitlines()
    check("C5 桥: _arm_move_traj 端到端(发布后被卡 50ms)仍成功",
          code == 200 and body.get("ok") is True and body.get("stage") == "result",
          f"code={code} body={body}")
    check("C5 桥: dry_run 只插值不下发", code_d == 200 and body_d.get("dry_run") is True, body_d)
    check("C5 桥: 留证经桥的 print 落到桥日志(RACE_AVOIDED + SEND_SLOW,标对了臂)",
          any(l.startswith(fix.RACE_AVOIDED_TAG) and "kind=goal" in l and "arm=armright" in l for l in out)
          and any(l.startswith(fix.SLOW_TAG) and "arm=armright" in l for l in out), out[-4:])
    check("C5 桥: 启动时打了 ARM_PROXY_RACE_FIX installed", any(
        l.startswith("ARM_PROXY_RACE_FIX installed") for l in boot), boot[-2:])
    client.destroy()
    srv_exec.shutdown()
    srv.destroy_node()
    rclpy.shutdown()


def main():
    a1_unpatched_reproduces()
    a2_patched_survives()
    a2b_back_to_back_sends()
    a3_result_and_cancel_paths()
    a4_normal_path_no_false_positive()
    a5_stress_with_random_stalls()
    a6_exception_releases_lock()
    a7_sync_execute_base()
    b1_install()
    b2_bridge_hooks_before_arm_client()
    b3_bridge_hook_is_fail_safe()
    if "--ros" in sys.argv[1:]:
        ros_group()
    else:
        print("INFO 未加 --ros: 跳过 C 组(真实 rclpy 机制验证)")
    print(("ALL PASS" if not FAILS else f"{len(FAILS)} FAIL: {FAILS}"))
    return 1 if FAILS else 0


if __name__ == "__main__":
    sys.exit(main())
