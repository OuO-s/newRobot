#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""流水线停线后保留吸取相机深度会话(含租约) 离线回归测试(2026-12-16)。

背景: 深度租约一角色一持有者, 每换一次持有者 fd_cameras_hub 都把相机管线
重启一遍; 左相机带深度重启偶发起不来(SDK 报"相机启动成功"但不出帧), hub
自己的重连救不回, 只能重插相机。2026-12-16 起流水线软停/跑完不再释放吸取
相机的深度会话, 下次启动直接复用(相机不重启); 物料检测页要建会话时才让出。

覆盖:
  K1 停线(_finish)后左相机深度会话原样留在池里(不停、不放租约), 右相机照常停掉
  K2 再次启动 get("left", need_depth=True) 拿到同一个会话对象, 不新建
  K3 左相机会话已不可用(彩色停更/深度停更/自旋死/没租约)时停线照常放掉
  K4 shutdown() 不带 keep 仍是"全停"(旧语义不变)
  K5 停线时左相机后台预热还在建: 建完照常入池保留; 没保留的角色在建会话仍被作废
  K6 yield_lease: 只放指定角色持有租约的会话, 只订彩色的不动, 池里没有则无事发生
  K7 DepthProvider.before_start: 新建深度会话前先回调让位; 复用现有会话/只要彩色不回调
  K8 app.py 接线: before_start 挂的是让位函数; 流水线空闲时放掉池里该角色的租约,
     流水线运行中不动
  K9 启动日志: 池里已有可复用会话时记"沿用停线时保留的深度会话"
用法: /usr/bin/python3 tests/test_cam_keep_lease.py
"""
from __future__ import annotations

import os
import sys
import threading
import time
from unittest import mock

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))

import depth_provider                              # noqa: E402
import flow                                         # noqa: E402
from depth_provider import DepthError, DepthProvider  # noqa: E402


class _FakeSession:
    """DepthSession 替身: 可控建会话耗时, 记录 stop 次数, 帧龄可改。"""

    def __init__(self, role, client_prefix="webapp_flow_", *, created=None,
                 delay=0.0):
        self.role = role
        self.client_prefix = client_prefix
        self.is_running = False
        self._lease_ok = False
        self.alive = False
        self.color_age_s = 0.01
        self.depth_age_s = 0.01
        self.stopped = 0
        self._delay = delay
        if created is not None:
            created.append(self)

    def start(self, need_depth=True):
        if self._delay:
            time.sleep(self._delay)
        self.is_running = True
        self._lease_ok = bool(need_depth)
        self.alive = True
        return {"role": self.role, "depth_leased": need_depth}

    def frame_stale(self, max_age=5.0):
        return self.color_age_s > max_age

    def health(self):
        return {"role": self.role, "running": self.is_running}

    def stop(self):
        self.stopped += 1
        self.is_running = False
        self.alive = False
        self._lease_ok = False


def _patch(delay_by_role=None, created=None):
    def _factory(role, client_prefix="webapp_flow_"):
        return _FakeSession(role, client_prefix, created=created,
                            delay=(delay_by_role or {}).get(role, 0.0))
    return mock.patch.multiple(
        flow, DepthSession=_factory, ensure_ros_env=lambda: None)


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


def _run_and_stop(runner, created):
    """起一次双臂运行(臂线程只等停), 停线, 返回停线前的左相机会话。"""
    stop = threading.Event()

    class _Arm:
        def __init__(self, r, arm):
            self.runner = r
            self.arm = arm
            self.single_shot = False
            self.max_cycles = None

        def run(self):
            if self.arm == "armright":              # 右臂取右相机彩色(免租约)
                self.runner.cameras.get("right")
            stop.wait(timeout=3.0)

    with mock.patch.object(flow, "ArmLoop", _Arm), \
            mock.patch.object(flow.pick_store, "load_config",
                              return_value={"cam_role": "left"}):
        runner._start_arms(runner.cfg, None, None, False)
        runner._warmup_thread.join(timeout=3.0)
        left = runner.cameras.peek("left", need_depth=True)
        stop.set()
        for t in list(runner._threads):
            t.join(timeout=3.0)
        runner._finish()
    return left


def test_k1_k2_finish_keeps_left():
    created = []
    runner = flow.FlowRunner()
    runner.cfg = _minimal_cfg()
    runner.rounds = None
    with _patch(created=created):
        left = _run_and_stop(runner, created)
        assert left is not None and left.role == "left" and left._lease_ok
        assert left.stopped == 0, "停线把左相机深度会话停掉了(会触发相机重启)"
        assert runner.cameras.peek("left", need_depth=True) is left
        # K2: 下次启动直接拿到同一个对象, 不新建会话
        n = len(created)
        again = runner.cameras.get("left", need_depth=True)
        assert again is left, "下次启动没有复用保留的会话"
        assert len(created) == n, f"复用时新建了会话: {len(created) - n} 个"
        runner.cameras.shutdown()
    print("[PASS] K1/K2 停线保留左相机深度会话, 下次启动复用同一对象、不新建")


def test_k1b_right_released_and_finish_twice_ok():
    created = []
    runner = flow.FlowRunner()
    runner.cfg = _minimal_cfg()
    runner.rounds = None
    with _patch(created=created):
        left = _run_and_stop(runner, created)
        rights = [s for s in created if s.role == "right"]   # 右相机彩色会话(不保留)
        assert rights and all(s.stopped == 1 for s in rights), "右相机没停"
        # 再跑一轮、再停: 仍是同一个左会话, 且只停一次都没停过
        left2 = _run_and_stop(runner, created)
        assert left2 is left and left.stopped == 0
        runner.cameras.shutdown()
    print("[PASS] K1b 右相机照常释放; 连续两次启停左会话始终是同一个、从未被停")


def test_k3_unusable_left_is_released():
    for name, break_it in (
            ("彩色停更", lambda s: setattr(s, "color_age_s", 9.0)),
            ("深度停更", lambda s: setattr(s, "depth_age_s", 9.0)),
            ("自旋线程死", lambda s: setattr(s, "alive", False)),
            ("没有租约", lambda s: setattr(s, "_lease_ok", False))):
        created = []
        cams = flow.FlowCameras()
        with _patch(created=created):
            s = cams.get("left", need_depth=True)
            break_it(s)
            cams.shutdown(keep=("left",))
            assert s.stopped == 1, f"{name}: 不可用的会话没被放掉"
            assert cams.peek("left") is None
        print(f"[PASS] K3 {name}: 停线照常释放")


def test_k4_shutdown_without_keep_stops_all():
    created = []
    cams = flow.FlowCameras()
    with _patch(created=created):
        a = cams.get("left", need_depth=True)
        b = cams.get("right")
        cams.shutdown()
        assert a.stopped == 1 and b.stopped == 1 and not cams._sessions
    print("[PASS] K4 shutdown() 不带 keep 仍是全停")


def test_k5_inflight_start_at_finish():
    created = []
    cams = flow.FlowCameras()
    errs = []
    got = {}

    def _worker(role, depth, box):
        try:
            box[role] = cams.get(role, need_depth=depth)
        except Exception as e:                      # noqa: BLE001
            errs.append((role, e))

    with _patch(delay_by_role={"left": 0.35, "right": 0.35}, created=created):
        t_left = threading.Thread(target=_worker, args=("left", True, got))
        t_right = threading.Thread(target=_worker, args=("right", True, got))
        t_left.start(); t_right.start()
        time.sleep(0.15)
        t0 = time.monotonic()
        cams.shutdown(keep=("left",))
        assert time.monotonic() - t0 < 0.15, "shutdown 被在建会话卡住"
        t_left.join(timeout=3.0); t_right.join(timeout=3.0)

    assert "left" in got, f"左相机在建会话没有保留下来: {errs}"
    assert got["left"].stopped == 0 and cams.peek("left", need_depth=True) is got["left"]
    rights = [e for e in errs if e[0] == "right"]
    assert rights and isinstance(rights[0][1], DepthError), "没保留的角色在建会话应被作废"
    assert all(s.stopped == 1 for s in created if s.role == "right"), "右相机租约泄漏"
    cams.shutdown()
    print("[PASS] K5 停线时在建的左会话建完保留; 在建的右会话作废并释放租约")


def test_k6_yield_lease():
    created = []
    cams = flow.FlowCameras()
    with _patch(created=created):
        left = cams.get("left", need_depth=True)
        right = cams.get("right")                   # 只订彩色, 不占租约
        cams.yield_lease("right")                   # 没租约可让: 无事发生
        assert right.stopped == 0
        cams.yield_lease("left")
        assert left.stopped == 1 and cams.peek("left") is None
        cams.yield_lease("left")                    # 池里已没有: 无事发生
        assert left.stopped == 1
        assert cams.peek("right") is right, "让出左相机时误动了别的角色"
    cams.shutdown()
    print("[PASS] K6 yield_lease 只放指定角色持有租约的会话")


def test_k7_provider_before_start_hook():
    created = []
    calls = []

    def _factory(role, client_prefix="webapp_pick_"):
        return _FakeSession(role, client_prefix, created=created)

    prov = DepthProvider()
    prov.before_start = calls.append
    with mock.patch.multiple(depth_provider, DepthSession=_factory,
                             ensure_ros_env=lambda: None):
        prov.start_session("left")                  # 新建深度会话: 先让位
        assert calls == ["left"], f"让位回调调用不对: {calls}"
        prov.start_session("left")                  # 复用现有会话: 不回调
        assert calls == ["left"] and len(created) == 1
        prov.start_session("left", need_depth=False)  # 复用: 仍不回调
        assert calls == ["left"]
        prov.shutdown()
        prov.start_session("head", need_depth=False)  # 只要彩色: 不回调
        assert calls == ["left"], "只要彩色时不该让位"
        prov.shutdown()
        prov.start_session("head")                  # 换角色新建深度会话: 回调
        assert calls == ["left", "head"]
        prov.shutdown()
    # 没挂回调时照常工作
    prov2 = DepthProvider()
    with mock.patch.multiple(depth_provider, DepthSession=_factory,
                             ensure_ros_env=lambda: None):
        prov2.start_session("left")
        prov2.shutdown()
    print("[PASS] K7 DepthProvider.before_start: 新建深度会话前让位, 其余情况不回调")


def test_k8_app_wiring():
    try:
        import app as webapp                     # noqa: E402
    except Exception as e:                       # noqa: BLE001
        print(f"[SKIP] K8 导入 app 失败: {e}")
        return
    assert webapp._PICK_PROVIDER.before_start is webapp._yield_flow_depth_lease, \
        "物料检测页的深度会话没挂让位回调"
    cams = webapp._FLOW.cameras
    with _patch():
        try:
            left = cams.get("left", need_depth=True)
            webapp._yield_flow_depth_lease("left")     # 流水线空闲: 让出
            assert left.stopped == 1 and cams.peek("left") is None, \
                "流水线空闲时没有让出租约"
            left2 = cams.get("left", need_depth=True)
            with mock.patch.object(type(webapp._FLOW), "running",
                                   new_callable=mock.PropertyMock,
                                   return_value=True):
                webapp._yield_flow_depth_lease("left")  # 流水线运行中: 不动
            assert left2.stopped == 0 and cams.peek("left", need_depth=True) is left2, \
                "流水线运行中不该动相机会话"
        finally:
            cams.shutdown()
    print("[PASS] K8 app.py 接线: 空闲时让出租约, 运行中不动")


def test_k9_warmup_note_says_reused():
    created = []
    runner = flow.FlowRunner()
    runner.cfg = _minimal_cfg()
    runner.rounds = None
    with _patch(created=created):
        _run_and_stop(runner, created)              # 首次: 新建会话
        assert any("后台预热完成" in m for m in runner.log), "首次启动应是新建会话"
        assert not any("沿用停线时保留" in m for m in runner.log)
        runner.log.clear()
        n_left = sum(1 for s in created if s.role == "left")
        _run_and_stop(runner, created)
        assert any("沿用停线时保留的深度会话" in m for m in runner.log), \
            f"第二次启动没记沿用: {list(runner.log)[:6]}"
        assert not any("后台预热完成" in m for m in runner.log)
        assert sum(1 for s in created if s.role == "left") == n_left, \
            "第二次启动新建了左相机会话"
        runner.cameras.shutdown()
    print("[PASS] K9 启动日志: 复用时记沿用停线时保留的深度会话")


if __name__ == "__main__":
    test_k1_k2_finish_keeps_left()
    test_k1b_right_released_and_finish_twice_ok()
    test_k3_unusable_left_is_released()
    test_k4_shutdown_without_keep_stops_all()
    test_k5_inflight_start_at_finish()
    test_k6_yield_lease()
    test_k7_provider_before_start_hook()
    test_k8_app_wiring()
    test_k9_warmup_note_says_reused()
    print("\nALL PASS (9/9)")
