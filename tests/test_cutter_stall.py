#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""网页侧『推杆去程丢步 → CutterStall(接挂起/报警)』+『重推速度百分比』离线回归
(2026-12-09)。不连 Jetson(假 CutterWS), 配置存储指向临时副本。

用法: /usr/bin/python3 -I tests/test_cutter_stall.py
覆盖:
  - push/cycle 指令带 retry_speed(推速×百分比; 推速 0 按 Jetson 默认 1200); 升降指令不带
  - Jetson 新版: 重推到位 → 不抛, 记 ⚠; 重推仍不到 → CutterStall(lift_moved=False)
  - Jetson 旧版: ok=True 但去程腿 position → CutterStall(lift_moved=True)
  - 升降腿的 position(读早了的误标)、其它失败(回程 error)不误判成丢步
  - cutter.retry_speed_pct 配置: 默认 50, 10~100 可存, 越界/非数字被拒
  - 与挂起机制的约定: isinstance(e, CutterError) 且 e.lift_moved 是 bool"""
import shutil
import site
import sys
import tempfile
from pathlib import Path

sys.path.append(site.getusersitepackages())
WEB = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(WEB))

import cutter_client as cc             # noqa: E402
import flow_store                      # noqa: E402

RESULTS = []


def check(name, ok, info=""):
    RESULTS.append((name, bool(ok)))
    print(f"[{'PASS' if ok else 'FAIL'}] {name}  {info}")


# ---------- 配置存储指向临时副本 ----------
tmp = Path(tempfile.mkdtemp(prefix="stalltest_"))
shutil.copytree(WEB / "flow_data" / "flows", tmp / "flows")
shutil.copy(WEB / "flow_data" / "flow_active.json", tmp / "flow_active.json")
flow_store.FLOW_DIR, flow_store.FLOWS_DIR = tmp, tmp / "flows"
flow_store.ACTIVE_MARK_PATH = tmp / "flow_active.json"


class FakeWS:
    """假的 CutterWS: run/begin 记下指令参数, run/wait 按脚本依次回 done。"""
    script = []

    def __init__(self):
        self.calls = []

    def run(self, url, cmd, timeout, args, abort_cb=None):
        self.calls.append((cmd, dict(args)))
        return FakeWS.script.pop(0)

    def begin(self, url, cmd, args=None, ack_timeout=4.0, abort_cb=None):
        self.calls.append((cmd, dict(args or {})))
        return 7

    def wait(self, url, handle, timeout, abort_cb=None):
        return FakeWS.script.pop(0)

    def close(self):
        pass


cc.CutterWS = FakeWS
WHY = "去程没到左限位(丢步或被卡): 降速重推仍未到"       # 与 Jetson STALL_WHY 同文


def leg(name, result, **kw):
    return dict({"leg": name, "result": result, "ms": 100}, **kw)


def mk(log, **cfg):
    FakeWS.script = []
    return cc.CutterFlow(dict({"enabled": True, "sim": False, "ws_url": "ws://x",
                               "lift_speed_rpm": 600}, **cfg), log=log)


def t_args():
    f = mk(None, push_speed_rpm=2400, retry_speed_pct=50)
    FakeWS.script = [{"ok": True, "legs": [leg("left", "limit_neg"), leg("right", "limit_pos")]}]
    f.push_cycle()
    FakeWS.script = [{"ok": True, "legs": [leg("push_left", "limit_neg"), leg("lift_down", "limit_neg"),
                                           leg("push_right", "limit_pos")]}]
    f.push_cycle("down")
    f.begin_push_cycle("up")
    c = f.ws.calls
    check("push/cycle 带 retry_speed=推速×50%(2400→1200)",
          c[0][1] == {"speed": 2400.0, "retry_speed": 1200}
          and c[1][1] == {"lift_dir": "down", "speed": 2400.0, "lift_speed": 600.0, "retry_speed": 1200}
          and c[2][1] == {"lift_dir": "up", "speed": 2400.0, "lift_speed": 600.0, "retry_speed": 1200},
          str(c))
    FakeWS.script = [{"ok": True, "legs": [leg("down", "position")]}]
    f.lift_middle()
    check("升降指令不带 retry_speed", "retry_speed" not in f.ws.calls[-1][1], str(f.ws.calls[-1]))
    for pct, push, want in ((None, 2400, None), (30, 2400, 720), (100, 2400, 2400), (50, 0, 600),
                            ("60", 1500, 900), (5, 2400, None), (150, 2400, None), ("abc", 2400, None),
                            (50, 2400, 1200)):
        f = mk(None, **({"push_speed_rpm": push} if push is not None else {}),
               **({} if pct is None else {"retry_speed_pct": pct}))
        FakeWS.script = [{"ok": True, "legs": []}]
        f.push_cycle()
        got = f.ws.calls[-1][1].get("retry_speed")
        check(f"重推速度: 百分比={pct!r} 推速={push} → {want}", got == want, str(got))


def t_new_jetson():
    log = []
    f = mk(log.append, push_speed_rpm=2400, retry_speed_pct=50)
    # 重推到位: 不抛, 记 ⚠
    FakeWS.script = [{"ok": True, "retried": {"ok": True, "speed": 1200, "ms": 1683},
                      "legs": [leg("push_left", "limit_neg", retry=1), leg("lift_down", "position", ms=10),
                               leg("push_right", "limit_pos")]}]
    out = f.push_cycle("down")
    check("新版·重推到位: 不抛, 运行日志记 ⚠ 和重推速度",
          out.get("ok") and any("⚠" in s and "1200" in s and "重推到位" in s for s in log)
          and any("降速重推到位" in s for s in log), " | ".join(log)[-200:])
    # 重推仍不到: CutterStall(lift_moved=False)
    log.clear()
    FakeWS.script = [{"ok": False, "retried": {"ok": False, "speed": 1200},
                      "legs": [leg("push_left", "error", why=WHY, retry={"ok": False, "speed": 1200}),
                               leg("push_home", "limit_pos")]}]
    e = None
    try:
        f.push_cycle("down")
    except Exception as ex:                                   # noqa: BLE001
        e = ex
    check("新版·重推仍不到 → CutterStall(lift_moved=False), 带重推速度",
          isinstance(e, cc.CutterStall) and isinstance(e, cc.CutterError) and e.lift_moved is False
          and e.retry_speed == 1200 and e.raw.get("ok") is False, repr(e)[:160])
    check("故障文案: 说明推杆已回原位/升降没动 + 现场怎么办 + 继续=重发",
          e is not None and "没到左限位" in str(e) and "推杆已回原位" in str(e)
          and "升降没动" in str(e) and "卡料" in str(e) and "继续" in str(e), str(e))
    check("CutterAborted 不受影响(软停仍是被中止, 不是丢步)",
          issubclass(cc.CutterAborted, cc.CutterError) and not issubclass(cc.CutterAborted, cc.CutterStall))


def t_old_jetson():
    f = mk(None, push_speed_rpm=2400)
    FakeWS.script = [{"ok": True, "legs": [leg("push_left", "position", pulses=-50000),
                                           leg("lift_down", "position", ms=10),
                                           leg("push_right", "limit_pos")]}]
    e = None
    try:
        f.push_cycle("down")
    except Exception as ex:                                   # noqa: BLE001
        e = ex
    check("旧版·去程 position 且 ok=True → CutterStall(lift_moved=True, 联动已走完)",
          isinstance(e, cc.CutterStall) and e.lift_moved is True and "升降已动" in str(e),
          repr(e)[:150])
    # wait() 路径(异步推①)
    f = mk(None, push_speed_rpm=2400)
    FakeWS.script = [{"ok": True, "legs": [leg("push_left", "position")]}]
    f.begin_push_cycle("down")
    e = None
    try:
        f.wait(7)
    except Exception as ex:                                   # noqa: BLE001
        e = ex
    check("旧版·异步 wait() 同样抛 CutterStall", isinstance(e, cc.CutterStall), repr(e)[:100])
    # 手动推杆往返
    f = mk(None, push_speed_rpm=2400)
    FakeWS.script = [{"ok": True, "legs": [leg("left", "position"), leg("right", "limit_pos")]}]
    e = None
    try:
        f.push_cycle()
    except Exception as ex:                                   # noqa: BLE001
        e = ex
    check("旧版·手动推杆往返去程 position → CutterStall", isinstance(e, cc.CutterStall), repr(e)[:100])


def t_not_stall():
    f = mk(None, push_speed_rpm=2400)
    # 升降腿 position(触发后读早了的误标)不是丢步
    FakeWS.script = [{"ok": True, "legs": [leg("push_left", "limit_neg"), leg("lift_down", "position", ms=10),
                                           leg("push_right", "limit_pos")]}]
    ok = True
    try:
        f.push_cycle("down")
    except cc.CutterError:
        ok = False
    check("升降腿 position(误标)不判丢步", ok)
    # 回程失败: 普通 CutterError, 不是 CutterStall
    FakeWS.script = [{"ok": False, "legs": [leg("push_left", "limit_neg"),
                                           leg("push_right", "error", why="回程指令被拒或无应答")]}]
    e = None
    try:
        f.push_cycle("down")
    except Exception as ex:                                   # noqa: BLE001
        e = ex
    check("回程失败 → 普通 CutterError(不是 CutterStall)",
          isinstance(e, cc.CutterError) and not isinstance(e, cc.CutterStall), repr(e)[:120])
    # 预检用的回右限位不受影响(status 临时换成假的, 查完恢复)
    FakeWS.script = [{"type": "status", "busy": False, "lift": {"at_top": True, "pos": 5}},
                     {"ok": True, "legs": [leg("right", "limit_pos", pulses=0, ms=130)]},
                     {"type": "status", "busy": False, "lift": {"at_top": True, "pos": 5}}]
    real_status = cc.CutterFlow.status
    cc.CutterFlow.status = lambda self: FakeWS.script.pop(0)
    try:
        r = cc.preflight({"enabled": True, "ws_url": "ws://x", "push_speed_rpm": 2400,
                          "retry_speed_pct": 50})
    finally:
        cc.CutterFlow.status = real_status
    check("启动预检的『回右限位』不受丢步判定影响", r["ok"] and "retry_speed" not in f.ws.calls[-1][1],
          str(r))
    s = cc._legs_cn({"legs": [leg("push_left", "error", why=WHY), leg("push_home", "limit_pos"),
                              leg("push_right", "limit_pos", retry=1)]})
    check("日志摘要带上原因/重推到位", WHY in s and "降速重推到位" in s, s)


def t_config():
    d = flow_store.DEFAULTS["cutter"]
    check("配置默认 retry_speed_pct=50", d.get("retry_speed_pct") == 50, str(d.get("retry_speed_pct")))
    flow_store.update_config({"cutter": {"enabled": True}})
    flow_store.update_config({"cutter": {"push_speed_rpm": 2400, "retry_speed_pct": 30}})
    got = flow_store.load_config()["cutter"]
    check("30 可存可读, 其它裁剪配置不受影响",
          got["retry_speed_pct"] == 30 and got["push_speed_rpm"] == 2400 and got["enabled"] is True,
          str({k: got[k] for k in ("retry_speed_pct", "push_speed_rpm", "enabled")}))
    bad = []
    for v in (5, 150, -10, "abc", None):
        try:
            flow_store.update_config({"cutter": {"retry_speed_pct": v}})
            bad.append(None)
        except (ValueError, TypeError) as ex:
            bad.append(str(ex)[:40])
    check("越界/非数字被拒, 配置未被改动",
          all(bad) and flow_store.load_config()["cutter"]["retry_speed_pct"] == 30, str(bad))
    for v in (10, 100):
        flow_store.update_config({"cutter": {"retry_speed_pct": v}})
        got = flow_store.load_config()["cutter"]["retry_speed_pct"]
        check(f"边界 {v} 可存", got == v, str(got))


def main():
    for t in (t_args, t_new_jetson, t_old_jetson, t_not_stall, t_config):
        print(f"--- {t.__name__}")
        t()
    bad = [n for n, ok in RESULTS if not ok]
    print(f"\n{len(RESULTS) - len(bad)}/{len(RESULTS)} 通过" + (f"; 失败: {bad}" if bad else ""))
    return 1 if bad else 0


if __name__ == "__main__":
    sys.exit(main())
