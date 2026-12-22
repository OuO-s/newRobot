#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""rclpy(Humble) ActionClient 应答竞态修补 —— 运动代理专用。

为什么需要它(2026-12-16 查实,12-22 上线):
流水线里一条臂把当前动作走完后原地停 60s,再自己接着跑(或被人工停掉),
网页没有任何报错。签名在桥日志里成对出现:
  [WARN] [...] [fd_arm_api_py_client]: Ignoring unexpected goal response. There may
          be more than one action server for the action '/fd_arm/follow_trajectory'
  ARM_PROXY_RESULT_RECOVERED <arm> err=0.00deg raw_msg=timeout
服务端 fd_arm_server.log 里这条轨迹其实正常"开始 → 成功"——指令到了、也做了,
丢的只是"目标已接受"这声回执,而且是丢在本进程里。

成因:Humble 的 ActionClient.send_goal_async() 先在 C 层把目标 publish 出去,
之后才在 Python 里登记"这个序号的应答我在等"。桥进程多线程共用一把 GIL
(相机图像回调 / 预览推流 / 双臂运动处理 / rclpy 应答线程),发布线程若恰在
publish 之后、登记之前让出 GIL 且迟迟拿不回来(超过一个应答往返),应答线程
就先把这条应答处理掉:查不到登记 → 当成"多出来的"丢弃。调用方于是空等到
超时(= move_timeout_s,60s),最后被桥的 result 丢失自愈按位置校验放行。
_get_result_async() / _cancel_goal_async() 结构完全相同。

修法:"发送 + 登记"与应答分发 execute() 互斥。应答可以先到、先被 take_data()
取走(无害),但分发一定排在登记之后。不动厂商代码:构造 ArmClient 之前把
fd_arm_api.arm_client.ActionClient 换成这里的修补版子类即可(见 install)。

留证两种,都进桥日志,全部埋点包在 try 里(任何异常都不影响运动):
  ARM_PROXY_SEND_SLOW    kind=goal arm=armright window_ms=53.2 gc=0/0/1
      发布线程在"发送 + 登记"这段里被卡住超过 5ms(正常不到 1ms)——窗口被撑开
      的每一次都记,window_ms = 这段耗时,gc = 期间各代回收次数。看"到底多常发生、
      卡多久、是不是垃圾回收"以这条为准。
  ARM_PROXY_RACE_AVOIDED kind=goal arm=armright window_ms=53.2 take_ms=1.1 gc=0/0/1
      回执已经在登记完成之前被应答线程取走 = 没有修补时这一次就会丢、停臂 60s。
      take_ms = 回执被取走的时刻(相对开始发送)。
      注意会少计:应答线程等锁期间不会去取后面的回执,那些回执轮到处理时登记
      早已完成,不再算"本会出事"(结果照样正确)。

回归:tests/test_action_client_race_fix.py
  /usr/bin/python3 -I tests/test_action_client_race_fix.py          # 不需要 ROS
  (带 ROS 环境再加 --ros: 用厂商原版 ArmClient 对假服务端做机制验证,自动切到隔离域 91)
"""
from __future__ import annotations

import inspect
import threading
import time

RACE_AVOIDED_TAG = "ARM_PROXY_RACE_AVOIDED"
SLOW_TAG = "ARM_PROXY_SEND_SLOW"
SLOW_WINDOW_S = 0.005     # "发送 + 登记"超过这个耗时就算被卡住(正常 <1ms)
_KINDS = ("goal", "cancel", "result")
_MAX_WIN = 64          # 留证字典上限(应答真丢了、永远等不到分发时不至于无界增长)


def _noop(_msg: str) -> None:
    pass


def _gc3():
    """各代回收次数;拿不到就记 0(只用于留证,不影响主流程)。"""
    try:
        import gc
        st = gc.get_stats()
        return (st[0]["collections"], st[1]["collections"], st[2]["collections"])
    except Exception:                                        # noqa: BLE001
        return (0, 0, 0)


def is_race_safe(obj) -> bool:
    """obj 是 ActionClient 实例或类时,返回它是否已是修补版。"""
    cls = obj if inspect.isclass(obj) else type(obj)
    return bool(getattr(cls, "_race_safe", False))


def make_race_safe(base, log=_noop):
    """基于 rclpy ActionClient(或测试用的同构假基类)生成修补版子类。

    base: rclpy.action.ActionClient(Humble 版,登记在 publish 之后)
    log:  留证日志函数(桥里传 print,进 camera_bridge.log)
    """
    if not callable(getattr(base, "execute", None)):
        raise TypeError(f"{base!r} 不像 ActionClient(没有 execute),拒绝包装")
    lock = threading.RLock()       # 各 action client 实例共用:多锁互斥没有意义,一把足够

    class RaceSafeActionClient(base):
        _reg_lock = lock
        _race_log = staticmethod(log)

        def __init__(self, *args, **kwargs):
            super().__init__(*args, **kwargs)
            self._win = {}            # (kind, seq) -> (t_start, t_registered, arm, gc0)
            self._taken = {}          # (kind, seq) -> 应答被 take_data 取走的时刻
            self._arm_by_goal = {}    # goal_id(bytes) -> arm   给 result 留证标臂用

        # ---- 发布线程: 发送 + 登记,整体与分发互斥 ----
        # t0 取在拿到锁之后: 等别的臂发送完的那段不算本次的"发送+登记"耗时。
        def send_goal_async(self, *args, **kwargs):
            goal = args[0] if args else kwargs.get("goal")
            with self._reg_lock:
                t0, g0 = time.perf_counter(), _gc3()
                fut = base.send_goal_async(self, *args, **kwargs)
                self._win_end("goal", fut, t0, g0, getattr(goal, "arm_name", "?"))
                return fut

        def _get_result_async(self, goal_handle, *args, **kwargs):
            gid = getattr(goal_handle, "goal_id", None)
            arm = self._arm_by_goal.get(bytes(getattr(gid, "uuid", ())), "?")
            with self._reg_lock:
                t0, g0 = time.perf_counter(), _gc3()
                fut = base._get_result_async(self, goal_handle, *args, **kwargs)
                self._win_end("result", fut, t0, g0, arm)
                return fut

        def _cancel_goal_async(self, goal_handle, *args, **kwargs):
            with self._reg_lock:
                t0, g0 = time.perf_counter(), _gc3()
                fut = base._cancel_goal_async(self, goal_handle, *args, **kwargs)
                self._win_end("cancel", fut, t0, g0, "?")
                return fut

        def _win_end(self, kind, fut, t0, g0, arm):
            """登记刚完成: 窗口过宽就留证,并记下窗口交给随后的 execute 判定。"""
            try:
                t_end = time.perf_counter()
                if t_end - t0 > SLOW_WINDOW_S:
                    # 发布线程在"发送 + 登记"这段里被卡住了 = 竞态窗口被撑开的时刻。
                    # 没有修补时,只要卡得比一个应答往返长就会丢回执。
                    self._race_log(
                        f"{SLOW_TAG} kind={kind} arm={arm} "
                        f"window_ms={(t_end - t0) * 1000:.1f} "
                        f"gc={'/'.join(str(b - a) for a, b in zip(g0, _gc3()))}")
                pend = getattr(self, "_pending_%s_requests" % kind, None)
                seq = None
                if isinstance(pend, dict) and fut is not None:
                    for k, v in pend.items():
                        if v is fut:
                            seq = k
                            break
                if seq is None:
                    return
                win = self._win
                if len(win) >= _MAX_WIN:
                    for k in list(win)[:16]:
                        win.pop(k, None)
                win[(kind, seq)] = (t0, t_end, arm, g0)
            except Exception:                                # noqa: BLE001
                pass

        # ---- 应答线程: 取走应答不打锁,分发必须等登记完成 ----
        def take_data(self):
            data = base.take_data(self)
            if data:
                try:
                    taken = self._taken
                    if len(taken) >= _MAX_WIN:
                        for k in list(taken)[:16]:
                            taken.pop(k, None)
                    now = time.perf_counter()
                    for kind in _KINDS:
                        item = data.get(kind) if isinstance(data, dict) else None
                        if item:
                            taken[(kind, item[0])] = now
                except Exception:                            # noqa: BLE001
                    pass
            return data

        def _report(self, taken_data):
            """分发完成后对照: 应答是否在登记完成之前就被取走了。"""
            try:
                if not taken_data or not isinstance(taken_data, dict):
                    return
                for kind in _KINDS:
                    item = taken_data.get(kind)
                    if not item:
                        continue
                    key = (kind, item[0])
                    t_take = self._taken.pop(key, None)
                    rec = self._win.pop(key, None)
                    if kind == "goal" and rec is not None:
                        ids = getattr(self, "_goal_sequence_number_to_goal_id", None)
                        gid = ids.get(item[0]) if isinstance(ids, dict) else None
                        if gid is not None:
                            self._arm_by_goal[bytes(getattr(gid, "uuid", ()))] = rec[2]
                            if len(self._arm_by_goal) > _MAX_WIN:
                                for k in list(self._arm_by_goal)[:16]:
                                    self._arm_by_goal.pop(k, None)
                    if rec is None or t_take is None or t_take >= rec[1]:
                        continue          # 登记完成后应答才到: 正常
                    self._race_log(
                        f"{RACE_AVOIDED_TAG} kind={kind} arm={rec[2]} "
                        f"window_ms={(rec[1] - rec[0]) * 1000:.1f} "
                        f"take_ms={(t_take - rec[0]) * 1000:.1f} "
                        f"gc={'/'.join(str(b - a) for a, b in zip(rec[3], _gc3()))}")
            except Exception:                                # noqa: BLE001
                pass

    # execute 的形态跟基类走(Humble 是 async def):换版本也不至于因为可等待与否出错
    if inspect.iscoroutinefunction(base.execute):
        async def _execute(self, taken_data):
            with self._reg_lock:
                try:
                    await base.execute(self, taken_data)
                finally:
                    self._report(taken_data)
    else:
        def _execute(self, taken_data):
            with self._reg_lock:
                try:
                    return base.execute(self, taken_data)
                finally:
                    self._report(taken_data)
    _execute.__name__ = "execute"
    RaceSafeActionClient.execute = _execute
    return RaceSafeActionClient


def install(module=None, log=_noop):
    """把 module.ActionClient 换成修补版。须在构造 ArmClient 之前调用。

    module 缺省 = fd_arm_api.arm_client(厂商 ArmClient 用它构造全部 action client)。
    返回修补后的类;已装过则原样返回(幂等)。module 没有 ActionClient 时抛异常,
    由调用方决定是否继续(桥里:打一行后照旧用原版,运动不受影响)。"""
    if module is None:
        import fd_arm_api.arm_client as module               # noqa: PLW2901
    base = getattr(module, "ActionClient", None)
    if base is None:
        raise RuntimeError(f"{module.__name__} 没有 ActionClient")
    if getattr(base, "_race_safe", False):
        return base
    cls = make_race_safe(base, log=log or _noop)
    cls._race_safe = True
    module.ActionClient = cls
    return cls
