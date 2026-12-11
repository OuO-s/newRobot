#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""「继续」放行的去向回归(2026-12-10 事故)。

事故: 用户两次遇到左臂"某袋不可达"挂起,点横幅「继续」都没放行(提示"流水线当前
没有在等人工处理"),只能按停止。原因: FlowRunner.__init__ 里往告警中心登记
"owner=flow 的恢复入口 = 我",而登记表是全进程一张 —— 单动作试跑
(app.flow_action_play)每次都新建一个一次性 FlowRunner,把常驻 _FLOW 的入口顶掉了;
之后 /api/alerts/resume 全发给那个手里没有挂起的空对象。

这里用**真实的** app._FLOW 与全局告警中心复现(不跑流水线、不动臂、不写用户的
运行日志: 挂起按 FlowRunner.hold() 同样的方式手工登记;试跑只做到"新建一次性
FlowRunner"这一步),并带对照证明老写法确实会被顶掉、直连流水线的旧接口不受影响。
运行(需先 source ROS,同 test_alert_center): /usr/bin/python3 tests/test_resume_routing.py"""
import sys
import tempfile
import threading
import time
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent.parent))

import alert_center                     # noqa: E402

FAILS = []


def check(name, cond, detail=""):
    print(("PASS " if cond else "FAIL ") + name
          + (f"  [{str(detail)[:500]}]" if detail and not cond else ""), flush=True)
    if not cond:
        FAILS.append(name)


def main():
    try:
        import app as webapp
        import flow
    except Exception as e:                                   # noqa: BLE001
        print(f"SKIP(导入 app 失败: {e})")
        return 0
    C = alert_center.ALERTS
    F = webapp._FLOW
    saved = (dict(C._resumers), C._config_path, F._running, dict(F._holds),
             F.abort_event.is_set())
    C._config_path = Path(tempfile.mkdtemp(prefix="rr_")) / "a.json"
    C.reset()
    try:
        def fake_hold(label):
            """按 FlowRunner.hold() 的登记方式给常驻 _FLOW 造一次挂起(不起线程)。"""
            F._running = True
            F.abort_event.clear()
            ev = threading.Event()
            sig = F.raise_alert(
                code="bag_unreachable", arm="armleft",
                message=f"物料 {label} 直线规划不可达 —— 流水线已暂停,处理完点「继续」")
            h = {"arm": "armleft", "signal_id": sig["id"],
                 "key": "bag_unreachable", "code": "bag_unreachable",
                 "title": None, "label": label, "reason": "", "bag": None,
                 "resume_label": "▶ 继续(跳过这袋)", "fix": "", "action": "skip",
                 "cutter_manual": False, "check": None, "note": "",
                 "since": time.time(), "_ev": ev}
            with F._hold_lock:
                F._holds["armleft"] = h
            C.set_hold(sig["id"], {"owner": "flow", "arm": "armleft",
                                   "action": "skip", "label": "▶ 继续(跳过这袋)",
                                   "since": time.time()})
            return sig["id"], ev

        def drop_hold():
            with F._hold_lock:
                F._holds.clear()
            C.clear(force=True)

        fn = C._resumers.get("flow")
        check("恢复入口 owner=flow 绑的是 app 的常驻 _FLOW(不是某个一次性对象)",
              fn == F._resume_from_alert, repr(fn))

        # ---- 对照: 老写法(每个 FlowRunner 构造时都登记自己)确实会被顶掉 ----
        sid, ev = fake_hold("L1-12")
        throw = flow.FlowRunner()                      # 单动作试跑建的一次性对象
        C.register_resumer("flow", throw._resume_from_alert)   # ← 老 __init__ 的行为
        r = webapp.alerts_resume(webapp.AlertResumeBody(signal_id=sid, note="继续"))
        check("对照·老写法: 试跑的一次性对象顶掉入口后,「继续」回 200 但没放行"
              "(提示『流水线当前没有在等人工处理』)—— 就是 12-10 用户遇到的",
              r["resumed"] is False and not ev.is_set()
              and "没有在等人工处理" in r["note"], str(r))
        r2 = webapp.flow_manual_check_resume(
            webapp.FlowManualResumeBody(signal_id=sid, note="继续"))
        check("对照·直连流水线的旧接口(/api/flow/manual_check/resume)不经登记表,"
              "同样情况下照常放行 —— 前端回退走的就是它",
              r2["resumed"] is True and ev.is_set() and C.holds() == [], str(r2))
        drop_hold()
        C.register_resumer("flow", F._resume_from_alert)      # 恢复成修复后的状态

        # ---- 修复后: 挂起之后有人点试跑(新建一次性 FlowRunner),「继续」仍放行常驻 _FLOW ----
        sid, ev = fake_hold("L1-12")
        throw = flow.FlowRunner()                      # flow_action_play 就这么做
        throw.robot, throw.cfg = object(), {}
        for _ in range(3):                             # 多试跑几次也一样
            flow.FlowRunner()
        check("修复后: 新建一次性的 FlowRunner 不再改动恢复入口",
              C._resumers.get("flow") == F._resume_from_alert)
        r = webapp.alerts_resume(webapp.AlertResumeBody(signal_id=sid, note="已处理"))
        check("修复后: 挂起之后点过试跑,横幅「继续」照常放行常驻流水线的那次挂起",
              r["resumed"] is True and ev.is_set() and C.holds() == []
              and r["results"][0].get("key") == "bag_unreachable", str(r))
        drop_hold()

        # ---- 先试跑、后挂起(今天的真实顺序: 13:2x 试跑两次 → 13:40 才挂起) ----
        for _ in range(2):
            t = flow.FlowRunner()
            t.robot, t.cfg = object(), {}
        sid, ev = fake_hold("L1-1")
        r = webapp.alerts_resume(webapp.AlertResumeBody(signal_id=sid, note="继续"))
        check("修复后: 先试跑过、后来才挂起(12-10 的真实顺序),「继续」照常放行",
              r["resumed"] is True and ev.is_set() and C.holds() == [], str(r))
        drop_hold()
    finally:
        try:
            drop_hold()
        except Exception:                                   # noqa: BLE001
            pass
        C.reset()
        res, C._config_path, F._running, holds, ab = saved
        C._resumers.clear()
        C._resumers.update(res)
        F._holds.clear()
        F._holds.update(holds)
        F.abort_event.set() if ab else F.abort_event.clear()
        C._webhook_url = C._load_webhook()
    print("\n" + ("ALL PASS" if not FAILS else f"FAILED {len(FAILS)}: {FAILS}"))
    return 0 if not FAILS else 1


if __name__ == "__main__":
    sys.exit(main())
