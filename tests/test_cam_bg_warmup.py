#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""左相机深度后台预热 + FlowCameras 按角色分锁 离线回归测试(2026-12-14)。

覆盖:
  C1 按角色分锁: left 慢速建深度会话(0.5s)期间, right 建彩色会话不被阻塞
  C2 同角色并发: left 后台预热进行中, 首次扫描调 get("left", need_depth=True)
     在同一角色锁上等待并复用同一个 DepthSession(绝不重复建会话/抢租约)
  C3 停线防泄漏: left 正在 start() 途中调用 shutdown() → 建完后因代数变化
     自动调用 s.stop() 释放租约, 不入池, 抛 DepthError
  C4 双臂启动并行: FlowRunner._start_arms(only_arm=None) 不等待左深度预热就
     立刻起双臂线程, 右臂立刻开始且拿到 right 会话, 左相机后台预热完成后入池
  C5 后台预热失败: 不炸后台线程、不阻断右臂, 记录告警日志, 后续扫描可重试
  C6 单臂左测仍同步预热(失败时同步抛 DepthError); 右臂单测只热右彩色;
     裁剪机构测试不碰相机
"""
from __future__ import annotations

import os
import sys
import threading
import time
from unittest import mock

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))

import flow
from depth_provider import DepthError


class _FakeDepthSession:
    """可控耗时/失败的 DepthSession 替身, 记录 start/stop 调用次数。"""

    def __init__(self, role: str, client_prefix: str = "webapp_flow_",
                 *, delay_by_role=None, fail_roles=None,
                 on_start_enter=None, created_list=None):
        self.role = role
        self.client_prefix = client_prefix
        self.is_running = False
        self._lease_ok = False
        self.alive = False
        self.color_age_s = 0.0
        self.stopped = 0
        self._delay_by_role = delay_by_role or {}
        self._fail_roles = set(fail_roles or ())
        self._on_start_enter = on_start_enter
        if created_list is not None:
            created_list.append(self)

    def start(self, need_depth: bool = True):
        if self._on_start_enter is not None:
            self._on_start_enter(self.role, need_depth)
        d = float(self._delay_by_role.get(self.role, 0.0))
        if d > 0:
            time.sleep(d)
        if self.role in self._fail_roles:
            raise DepthError(f"{self.role} 模拟建连失败")
        self.is_running = True
        self._lease_ok = bool(need_depth)
        self.alive = True
        self.color_age_s = 0.01
        return {"role": self.role, "depth_leased": need_depth}

    def stop(self):
        self.stopped += 1
        self.is_running = False
        self.alive = False
        self._lease_ok = False


def _patch_session(**kw):
    def _factory(role, client_prefix="webapp_flow_"):
        return _FakeDepthSession(role, client_prefix, **kw)
    return mock.patch.multiple(
        flow,
        DepthSession=_factory,
        ensure_ros_env=lambda: None,
    )


def test_c1_per_role_lock_parallel():
    left_entered = threading.Event()
    cams = flow.FlowCameras()
    res = {}

    def _on_enter(role, _nd):
        if role == "left":
            left_entered.set()

    with _patch_session(delay_by_role={"left": 0.45, "right": 0.03},
                        on_start_enter=_on_enter):
        t_left = threading.Thread(
            target=lambda: res.__setitem__("left", cams.get("left", need_depth=True)))
        t_left.start()
        assert left_entered.wait(timeout=2.0), "left 未进入 start"

        t0 = time.monotonic()
        rs = cams.get("right", need_depth=False)
        right_dt = time.monotonic() - t0
        t_left.join(timeout=3.0)

    assert right_dt < 0.20, f"right 被 left 阻塞了: {right_dt:.3f}s"
    assert rs.role == "right" and res["left"].role == "left"
    cams.shutdown()
    print(f"[PASS] C1 按角色分锁: left 预热 0.45s 期间 right 仅 {right_dt:.3f}s 返回")


def test_c2_same_role_dedup():
    left_entered = threading.Event()
    created = []
    cams = flow.FlowCameras()
    got = []

    def _on_enter(role, _nd):
        if role == "left":
            left_entered.set()

    with _patch_session(delay_by_role={"left": 0.30},
                        on_start_enter=_on_enter, created_list=created):
        t1 = threading.Thread(
            target=lambda: got.append(cams.get("left", need_depth=True)))
        t1.start()
        assert left_entered.wait(timeout=2.0)
        # 后台预热尚未结束, 模拟左臂扫描并发调 as_pick_provider
        adapter = cams.as_pick_provider("left")
        s2 = adapter.start_session("left")
        t1.join(timeout=3.0)

    assert len(created) == 1, f"同角色建了多个会话: {len(created)}"
    assert len(got) == 1 and got[0] is s2, "未复用同一个会话对象"
    assert adapter.session is s2
    cams.shutdown()
    print("[PASS] C2 同角色并发: 仅建 1 个会话且扫描线程等待并复用同一对象")


def test_c3_shutdown_during_start_no_leak():
    left_entered = threading.Event()
    created = []
    cams = flow.FlowCameras()
    err_box = []

    def _on_enter(role, _nd):
        if role == "left":
            left_entered.set()

    def _worker():
        try:
            cams.get("left", need_depth=True)
        except Exception as e:
            err_box.append(e)

    with _patch_session(delay_by_role={"left": 0.30},
                        on_start_enter=_on_enter, created_list=created):
        t = threading.Thread(target=_worker)
        t.start()
        assert left_entered.wait(timeout=2.0)

        t0 = time.monotonic()
        cams.shutdown()                   # 不应被 0.3s 的 left.start() 卡住
        shut_dt = time.monotonic() - t0
        t.join(timeout=3.0)

    assert shut_dt < 0.10, f"shutdown 被 start 卡住: {shut_dt:.3f}s"
    assert len(created) == 1
    assert created[0].stopped == 1, f"租约泄漏! stopped={created[0].stopped}"
    assert "left" not in cams._sessions, "过期会话不应入池"
    assert err_box and isinstance(err_box[0], DepthError)
    print(f"[PASS] C3 停线防泄漏: shutdown {shut_dt:.3f}s 返回, 建完后自动 stop 释放租约")


def _minimal_cfg():
    return {
        "gate": {"mode": "startup", "left_wait_cal": True},
        "move": {"speed": 15},
        "safety": {"center_serialize": False},
        "cutter": {"enabled": False},
        "arms": {
            "armleft": {"cam_role": "left", "actions": {}},
            "armright": {"cam_role": "right", "actions": {}},
        },
    }


def _make_runner():
    r = flow.FlowRunner()
    r.cfg = _minimal_cfg()
    r.rounds = None
    return r


def test_c4_dual_start_background_warmup():
    created = []
    arm_started = {}
    right_cam_dt = {}
    stop_arms = threading.Event()

    class _StubArmLoop:
        def __init__(self, runner, arm):
            self.runner = runner
            self.arm = arm
            self.single_shot = False
            self.max_cycles = None

        def run(self):
            arm_started[self.arm] = time.monotonic()
            if self.arm == "armright":
                t0 = time.monotonic()
                self.runner.cameras.get("right", need_depth=False)
                right_cam_dt["dt"] = time.monotonic() - t0
            stop_arms.wait(timeout=3.0)

    runner = _make_runner()

    with _patch_session(delay_by_role={"left": 0.45, "right": 0.02},
                        created_list=created), \
            mock.patch.object(flow, "ArmLoop", _StubArmLoop), \
            mock.patch.object(flow.pick_store, "load_config",
                              return_value={"cam_role": "left"}):
        t0 = time.monotonic()
        out = runner._start_arms(runner.cfg, None, None, False)
        start_dt = time.monotonic() - t0
        assert out["ok"] is True
        assert start_dt < 0.20, f"双臂 _start_arms 被左相机预热阻塞了: {start_dt:.3f}s"

        # 等待右臂拿到 right 相机且后台左预热完成
        runner._warmup_thread.join(timeout=3.0)
        left_in_pool = runner.pick_adapter.session
        stop_arms.set()
        for t in list(runner._threads):
            t.join(timeout=3.0)
        runner._finish()

    assert "armright" in arm_started and "armleft" in arm_started
    assert right_cam_dt["dt"] < 0.15, f"右臂取右相机受阻: {right_cam_dt['dt']:.3f}s"
    assert left_in_pool is not None and left_in_pool.role == "left"
    assert any("后台预热完成" in m for m in runner.log)
    print(f"[PASS] C4 双臂启动并行: _start_arms 仅 {start_dt:.3f}s 返回, "
          f"右臂取相机 {right_cam_dt['dt']:.3f}s, 左预热后台完成")


def test_c5_bg_warmup_failure_nonfatal_and_retryable():
    fail_once = {"left": True}
    attempts = {"left": 0}
    stop_arms = threading.Event()

    class _FailOnceSession(_FakeDepthSession):
        def start(self, need_depth: bool = True):
            if self.role == "left":
                attempts["left"] += 1
                if fail_once["left"]:
                    fail_once["left"] = False
                    time.sleep(0.05)
                    raise DepthError("首启模拟失败")
            return super().start(need_depth=need_depth)

    class _StubArmLoop:
        def __init__(self, runner, arm):
            self.runner = runner
            self.arm = arm
            self.single_shot = False
            self.max_cycles = None

        def run(self):
            stop_arms.wait(timeout=3.0)

    runner = _make_runner()

    with mock.patch.multiple(flow, DepthSession=_FailOnceSession,
                             ensure_ros_env=lambda: None), \
            mock.patch.object(flow, "ArmLoop", _StubArmLoop), \
            mock.patch.object(flow.pick_store, "load_config",
                              return_value={"cam_role": "left"}):
        runner._start_arms(runner.cfg, None, None, False)
        runner._warmup_thread.join(timeout=2.0)
        assert runner._running is True, "后台预热失败不应导致停线"
        assert any("后台预热失败" in m for m in runner.log)
        # 首次扫描重试应成功
        s = runner.pick_adapter.start_session("left")
        assert s.is_running and s._lease_ok
        stop_arms.set()
        for t in list(runner._threads):
            t.join(timeout=3.0)
        runner._finish()

    assert attempts["left"] == 2
    print("[PASS] C5 后台预热失败: 不炸线程不阻断运行, 首次扫描可正常重试成功")


def test_c6_single_arm_and_sim_modes():
    created = []

    class _NoopArmLoop:
        def __init__(self, runner, arm):
            self.runner = runner
            self.arm = arm
            self.single_shot = False
            self.max_cycles = None

        def run(self):
            pass

    # 单臂左测: 仍同步预热, 失败同步抛 DepthError
    r_left = _make_runner()
    with _patch_session(fail_roles={"left"}, created_list=created), \
            mock.patch.object(flow, "ArmLoop", _NoopArmLoop), \
            mock.patch.object(flow.pick_store, "load_config",
                              return_value={"cam_role": "left"}):
        try:
            r_left._start_arms(r_left.cfg, None, "armleft", False)
            raise AssertionError("单臂左测失败应同步抛 DepthError")
        except DepthError:
            pass

    # 单臂右测: 只热右彩色, 不动左深度
    created.clear()
    r_right = _make_runner()
    with _patch_session(created_list=created), \
            mock.patch.object(flow, "ArmLoop", _NoopArmLoop), \
            mock.patch.object(flow.pick_store, "load_config",
                              return_value={"cam_role": "left"}):
        r_right._start_arms(r_right.cfg, None, "armright", False)
        for t in list(r_right._threads):
            t.join(timeout=2.0)
        r_right._finish()
    assert [s.role for s in created] == ["right"] and not created[0]._lease_ok

    # 裁剪机构测试(arm_sim): 不碰相机
    created.clear()
    r_sim = _make_runner()
    r_sim.arm_sim = True
    with _patch_session(created_list=created), \
            mock.patch.object(flow, "SimArmLoop", _NoopArmLoop):
        r_sim._start_arms(r_sim.cfg, None, None, False)
        for t in list(r_sim._threads):
            t.join(timeout=2.0)
        r_sim._finish()
    assert created == [] and r_sim.pick_adapter is None
    print("[PASS] C6 单臂左测同步拦 503 / 右测只热右彩 / 裁剪测试不碰相机")


if __name__ == "__main__":
    test_c1_per_role_lock_parallel()
    test_c2_same_role_dedup()
    test_c3_shutdown_during_start_no_leak()
    test_c4_dual_start_background_warmup()
    test_c5_bg_warmup_failure_nonfatal_and_retryable()
    test_c6_single_arm_and_sim_modes()
    print("\nALL PASS (6/6)")
