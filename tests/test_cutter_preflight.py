#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""裁剪机构『启动前预检 + 不在位先归位』离线回归(2026-12-09)。
不连 Jetson、不碰真机: CutterFlow/probe 全部换成假的。

用法: /usr/bin/python3 -I tests/test_cutter_preflight.py
覆盖:
  cutter_client.preflight      —— 未启用/SIM 跳过; 连不上/正忙/驱动器无应答 阻断
                                  且不再发运动; 已在原位只发一条被限位挡住的
                                  push right; 不在位 → 自动回右限位/升到最高;
                                  Jetson 头一下误判 position 时重发; 控不了 阻断
  flow_store._cutter_readiness —— 状态包读不到升降位置 = 阻断(只读不动机器)
  app._cutter_preflight / flow_start —— 预检不过: 臂一步不动(HTTP 400);
                                  通过: 归位记录写进运行日志"""
import asyncio
import site
import sys
from pathlib import Path

sys.path.append(site.getusersitepackages())
WEB = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(WEB))

import cutter_client as cc             # noqa: E402

RESULTS = []


def check(name, ok, info=""):
    RESULTS.append((name, bool(ok)))
    print(f"[{'PASS' if ok else 'FAIL'}] {name}  {info}")


CFG = {"enabled": True, "sim": False, "ws_url": "ws://fake:8765",
       "push_speed_rpm": 2400, "lift_speed_rpm": 600,
       "push_timeout_s": 9, "lift_timeout_s": 7}


def done(leg, result, pulses=None, ms=100, ok=True):
    legd = {"leg": leg, "result": result, "ms": ms}
    if pulses is not None:
        legd["pulses"] = pulses
    return {"type": "done", "ok": ok, "ms": ms, "legs": [legd]}


class FakeFlow:
    """假的 CutterFlow: status 按脚本依次吐, run 按脚本依次回并记账。"""
    scripts = {}          # 每个用例重设: {"status": [...], "run": [...]}

    def __init__(self, cfg, log=None):
        self.cfg = cfg
        self.url = cfg.get("ws_url")
        self.sim = bool(cfg.get("sim"))
        self.calls = []                      # (cmd, timeout, args)
        self.closed = False
        self._st = list(FakeFlow.scripts["status"])
        self._run = list(FakeFlow.scripts["run"])

    def status(self):
        if self.sim:
            return {"busy": False, "sim": True}
        v = self._st.pop(0) if self._st else {"busy": False, "lift": {"at_top": True, "pos": 0}}
        if isinstance(v, Exception):
            raise v
        return v

    @property
    def _t_push(self):
        return float(self.cfg.get("push_timeout_s", 90.0))

    @property
    def _t_lift(self):
        return float(self.cfg.get("lift_timeout_s", 60.0))

    def _push_speed(self):
        return float(self.cfg.get("push_speed_rpm") or 0) or None

    @property
    def _lift_speed(self):
        return float(self.cfg.get("lift_speed_rpm") or 0) or None

    def _lift_args(self, direction, extra=None):
        return {"dir": direction, "speed": self._lift_speed}

    def run(self, *a, **k):
        self.calls.append(("run",) + a[1:])
        v = self._run.pop(0) if self._run else done("right", "limit_pos", 0)
        if isinstance(v, Exception):
            raise v
        return v

    def close(self):
        self.closed = True


class FakeWS:
    """假的 CutterWS: 真实的 run 签名 (url, cmd, timeout, args), 转给 FakeFlow 记账。"""

    def __init__(self, flow):
        self.flow = flow

    def run(self, url, cmd, timeout, args):
        return self.flow.run(url, cmd, timeout, args)


LAST = {}          # 最近一次 preflight 新建的假 CutterFlow


def _mk(cfg, log=None):
    f = FakeFlow(cfg, log)
    f.ws = FakeWS(f)
    LAST["flow"] = f
    return f


def use(status, run):
    FakeFlow.scripts = {"status": list(status), "run": list(run)}
    LAST.clear()


def t_skip():
    cc.preflight.__globals__["CutterFlow"] = _mk
    LAST.clear()
    r = cc.preflight({"enabled": False, "ws_url": "ws://x"})
    check("未启用裁剪方案: 预检空操作, 不连 Jetson", r["ok"] and not r["notes"]
          and not LAST, str(r))
    r = cc.preflight({"enabled": True, "sim": True})
    check("SIM: ok 且说明跳过(不连真机)", r["ok"] and "SIM" in r["notes"][0]
          and not r["missing"] and not LAST, str(r))


def t_block():
    st_home = {"busy": False, "lift": {"at_top": True, "pos": 11876}}
    # 连不上
    use([cc.CutterError("裁剪指令 status 等待响应超时 2.5s")], [])
    r = cc.preflight(CFG)
    f = LAST["flow"]
    check("连不上: 阻断, 一条运动都不发", not r["ok"] and "连不上" in r["missing"][0]
          and not f.calls and f.closed, str(r))
    # 正忙
    use([{"busy": True, "job": {"cmd": "push"}}], [])
    r = cc.preflight(CFG)
    check("机构正忙: 阻断, 不发运动", not r["ok"] and "正在进行" in r["missing"][0]
          and not LAST["flow"].calls, str(r))
    # 驱动器无应答: 没有 lift 节 / pos 为空
    for st, nm in (({"busy": False}, "状态包没有升降位置"),
                   ({"busy": False, "lift": {"at_top": False, "pos": None}}, "升降位置为空")):
        use([st], [])
        r = cc.preflight(CFG)
        check(f"驱动器无应答({nm}): 阻断, 不发运动",
              not r["ok"] and "驱动器无应答" in r["missing"][0]
              and not LAST["flow"].calls, str(r["missing"]))


def t_home():
    st_home = {"busy": False, "lift": {"at_top": True, "pos": 11876}}
    # 都在原位: 只发一条 push right(被右限位挡住不动), 不发升降
    use([st_home, st_home], [done("right", "limit_pos", 0, 130)])
    r = cc.preflight(CFG)
    f = LAST["flow"]
    check("都在原位: ok; 只发 1 条 push(right), 不发升降",
          r["ok"] and len(f.calls) == 1 and f.calls[0][1] == "push", str(f.calls))
    check("push 参数: 单程回右限位 + 配的推杆速度(不是往返/联动)",
          f.calls and f.calls[0][3] == {"mode": "right", "speed": 2400.0}
          and f.calls[0][2] == 9.0, str(f.calls))
    check("记录『推杆在原位, 未动』『升降在最高点, 未动』",
          any("推杆在原位" in n for n in r["notes"])
          and any("升降在最高点" in n for n in r["notes"]), str(r["notes"]))
    # 推杆不在原位(走到一半停下的): 第一次被 Jetson 误判 position → 重发 → 真到限位
    # 升降不在顶: 第一次又误判 → 重发 → 到顶
    st_low = {"busy": False, "lift": {"at_top": False, "pos": -3247}}
    use([st_low, st_home],
        [done("right", "position", 37, 128),      # 触发后 128ms 被记成走完, 电机其实在走
         done("right", "limit_pos", 43210, 1900),
         done("up", "position", 21, 128),
         done("up", "limit_pos", 15039, 1700)])
    r = cc.preflight(CFG)
    f = LAST["flow"]
    check("不在位: 推杆/升降各自重发直到限位停, 顺序 push,push,lift,lift",
          r["ok"] and [c[1] for c in f.calls] == ["push", "push", "lift", "lift"],
          str(f.calls))
    check("升降回原位: 指令 lift up(不带免动判断) + 升降超时/速度",
          f.calls[2][2] == 7.0 and f.calls[2][3] == {"dir": "up", "speed": 600.0},
          str(f.calls[2:3]))
    check("记录两条归位(带推杆实际走的脉冲数)",
          any("已自动回到右限位" in n and "43210" in n for n in r["notes"])
          and any("已自动升到最高" in n for n in r["notes"]), str(r["notes"]))


def t_uncontrollable():
    st_home = {"busy": False, "lift": {"at_top": True, "pos": 11876}}
    # 推杆指令失败(485 无应答/驱动器锁住)
    use([st_home], [done("right", "error", None, 1204, ok=False)])
    r = cc.preflight(CFG)
    check("推杆不可控(error): 阻断, 之后不再发任何指令",
          not r["ok"] and "推杆不可控" in r["missing"][0]
          and len(LAST["flow"].calls) == 1, str(r["missing"]))
    # Jetson 侧异常(error(5) 之类)
    use([st_home], [{"type": "done", "ok": False, "ms": 0,
                     "legs": [{"leg": "?", "result": "error"}],
                     "error": "error(5, 'Input/output error')"}])
    r = cc.preflight(CFG)
    check("推杆指令异常(旧句柄 I/O error): 阻断", not r["ok"]
          and "推杆不可控" in r["missing"][0], str(r["missing"]))
    # 重发 PF_TRIES 次仍 position(到不了右限位)
    use([st_home], [done("right", "position", 50000, 1900)] * cc.PF_TRIES)
    r = cc.preflight(CFG)
    check(f"推杆几次后仍不是限位停: 阻断(发了 {cc.PF_TRIES} 次)",
          not r["ok"] and "推杆不可控" in r["missing"][0]
          and len(LAST["flow"].calls) == cc.PF_TRIES, str(r["missing"]))
    # 升降控不了
    st_low = {"busy": False, "lift": {"at_top": False, "pos": -3247}}
    use([st_low], [done("right", "limit_pos", 0, 130), done("up", "comms", None, 30000, ok=False)])
    r = cc.preflight(CFG)
    check("升降不可控(comms): 阻断", not r["ok"] and "升降不可控" in r["missing"][0],
          str(r["missing"]))
    # ws 被拒(busy): CutterError → 阻断而不是抛出去
    use([st_home], [cc.CutterError("裁剪指令 push 被拒: busy")])
    r = cc.preflight(CFG)
    check("运动指令被 Jetson 拒: 阻断(不向上抛)", not r["ok"]
          and "推杆不可控" in r["missing"][0], str(r["missing"]))


def t_recheck():
    st_home = {"busy": False, "lift": {"at_top": True, "pos": 11876}}
    # 归位后复核: 升降上限位读数矛盾 → 只提示不拦(流程轮首还会回零)
    st_odd = {"busy": False, "lift": {"at_top": False, "pos": 11876}}
    use([st_home, st_odd], [done("right", "limit_pos", 0, 130)])
    r = cc.preflight(CFG)
    check("复核时上限位读数矛盾: ok + 提示(不拦)", r["ok"]
          and any("矛盾" in n for n in r["notes"]), str(r))
    # 复核时驱动器又读不到 → 阻断(通讯不稳)
    use([st_home, {"busy": False, "lift": {"pos": None}}],
        [done("right", "limit_pos", 0, 130)])
    r = cc.preflight(CFG)
    check("复核时又读不到驱动器: 阻断", not r["ok"] and "复核" in r["missing"][0],
          str(r["missing"]))


def t_readiness():
    import flow_store
    cc_orig = cc.probe
    try:
        cc.probe = lambda url, timeout=2.0: {"busy": False, "lift": {"at_top": True, "pos": 5}}
        m, _w = flow_store._cutter_readiness(dict(CFG))
        check("readiness: 驱动器应答正常 → 无阻断", not m, str(m))
        cc.probe = lambda url, timeout=2.0: {"busy": False, "lift": {"at_top": False, "pos": None}}
        m, _w = flow_store._cutter_readiness(dict(CFG))
        check("readiness: 读不到升降位置 → 阻断(只读, 没发运动)",
              len(m) == 1 and "驱动器无应答" in m[0], str(m))
        cc.probe = lambda url, timeout=2.0: {"busy": False}
        m, _w = flow_store._cutter_readiness(dict(CFG))
        check("readiness: 状态包没有 lift 节 → 阻断", len(m) == 1 and "驱动器无应答" in m[0],
              str(m))

        def _boom(url, timeout=2.0):
            raise cc.CutterError("连不上")
        cc.probe = _boom
        m, _w = flow_store._cutter_readiness(dict(CFG))
        check("readiness: 连不上 → 阻断(原行为不变)", len(m) == 1 and "连不上" in m[0], str(m))

        def _never(url, timeout=2.0):
            raise AssertionError("SIM 不该探活")
        cc.probe = _never
        m, w = flow_store._cutter_readiness(dict(CFG, sim=True))
        check("readiness: SIM 不探活、只提示", not m and any("SIM" in x for x in w), str((m, w)))
    finally:
        cc.probe = cc_orig


def t_app():
    try:
        import app as webapp
    except Exception as e:                                   # noqa: BLE001
        print(f"SKIP app(导入 app 失败: {e!r})")
        return
    orig = (webapp.cutter_client.preflight, webapp.flow_store.load_config,
            webapp._FLOW, webapp._PICK_PROVIDER, webapp._PICK_JOB,
            webapp._tour_guard_active, webapp._pick_robot)
    notes = []

    class _Prov:
        def shutdown(self):
            notes.append("shutdown")

    class _Flow:
        def start(self, *a, **k):
            notes.append("start")
            return {"ok": True}

        def note(self, msg):
            notes.append("note:" + msg)

    class _Job:
        _done = True

    try:
        webapp._PICK_PROVIDER = _Prov()
        webapp._FLOW = _Flow()
        webapp._PICK_JOB = None
        webapp._tour_guard_active = lambda: None
        webapp._pick_robot = lambda: object()
        webapp.flow_store.load_config = lambda: {"cutter": dict(CFG)}
        # ① 预检不过: 拦住启动, 臂一步不动, 相机也不交棒
        notes.clear()
        webapp.cutter_client.preflight = lambda cfg: {
            "ok": False, "missing": ["裁剪机构连不上或无应答: x"], "notes": []}
        try:
            asyncio.run(webapp.flow_start(webapp.FlowStartBody()))
            raised = ""
        except Exception as e:                               # noqa: BLE001
            raised = f"{type(e).__name__}:{getattr(e, 'status_code', '')}:{e.detail if hasattr(e, 'detail') else e}"
        check("flow_start: 预检不过 → HTTP 400, 不交棒相机、不启动",
              raised.startswith("HTTPException:400") and notes == [], raised + str(notes))
        # ② 预检自己出 bug: 也拦住(不能带病启动)
        def _bug(cfg):
            raise RuntimeError("boom")
        webapp.cutter_client.preflight = _bug
        try:
            asyncio.run(webapp.flow_start(webapp.FlowStartBody()))
            raised = ""
        except Exception as e:                               # noqa: BLE001
            raised = f"{type(e).__name__}:{getattr(e, 'status_code', '')}"
        check("flow_start: 预检异常 → 同样拦住", raised == "HTTPException:400" and notes == [],
              raised)
        # ③ 通过: 启动, 归位记录写进运行日志
        webapp.cutter_client.preflight = lambda cfg: {
            "ok": True, "missing": [], "notes": ["推杆不在原位,已自动回到右限位(走了 43210 脉冲)"]}
        notes.clear()
        out = asyncio.run(webapp.flow_start(webapp.FlowStartBody()))
        check("flow_start: 通过 → 交棒相机 → 启动 → 运行日志记下归位",
              out == {"ok": True} and notes == ["shutdown", "start",
                                                 "note:裁剪预检: 推杆不在原位,已自动回到右限位(走了 43210 脉冲)"],
              str(notes))
        # ④ 裁剪机构测试(臂不动)同样先过预检
        webapp.cutter_client.preflight = lambda cfg: {
            "ok": False, "missing": ["推杆不可控: x"], "notes": []}
        notes.clear()
        try:
            asyncio.run(webapp.flow_start(webapp.FlowStartBody(arms="cutter")))
            raised = ""
        except Exception as e:                               # noqa: BLE001
            raised = f"{type(e).__name__}:{getattr(e, 'status_code', '')}"
        check("flow_start(裁剪机构测试): 预检不过同样拦住", raised == "HTTPException:400"
              and notes == [], raised)
        # ⑤ 协作线程入口: 预检不过抛普通异常(不是 HTTPException), 不启动
        webapp.cutter_client.preflight = lambda cfg: {
            "ok": False, "missing": ["升降不可控: x"], "notes": []}
        notes.clear()
        old_robot = webapp.STATE.robot
        webapp.STATE.robot = object()
        try:
            webapp._tour_start_flow(2)
            raised = ""
        except Exception as e:                               # noqa: BLE001
            raised = type(e).__name__
        finally:
            webapp.STATE.robot = old_robot
        check("_tour_start_flow: 预检不过 → ValueError, 不交棒不启动",
              raised == "ValueError" and notes == [], raised + str(notes))
    finally:
        (webapp.cutter_client.preflight, webapp.flow_store.load_config, webapp._FLOW,
         webapp._PICK_PROVIDER, webapp._PICK_JOB, webapp._tour_guard_active,
         webapp._pick_robot) = orig


def main():
    for t in (t_skip, t_block, t_home, t_uncontrollable, t_recheck, t_readiness, t_app):
        print(f"--- {t.__name__}")
        t()
    bad = [n for n, ok in RESULTS if not ok]
    print(f"\n{len(RESULTS) - len(bad)}/{len(RESULTS)} 通过"
          + (f"; 失败: {bad}" if bad else ""))
    return 1 if bad else 0


if __name__ == "__main__":
    sys.exit(main())
