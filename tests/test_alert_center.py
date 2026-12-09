#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""告警中心(alert_center.py)离线回归 —— 不碰机器人/相机/Jetson/用户的配置文件。
覆盖: 两级信号与排序 / 同 key 刷新与级别只升不降 / 清除与历史留痕 / 暂停登记 /
不能只消警 / 放行(恢复函数登记、异常、按 id/owner/arm 筛选)/ 启动被拦入口 /
监听器与 webhook 事件 / 旧接口(InterventionHub.emit·ack·status)兼容。
运行: /usr/bin/python3 tests/test_alert_center.py"""
import copy
import sys
import tempfile
import threading
import time
from http.server import BaseHTTPRequestHandler, HTTPServer
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent.parent))
import alert_center                     # noqa: E402
import intervention                    # noqa: E402

FAILS = []


def check(name, ok, detail=""):
    print(f"[{'PASS' if ok else 'FAIL'}] {name}" + ("" if ok else f"  → {detail}"))
    if not ok:
        FAILS.append(name)


def mk():
    return alert_center.AlertCenter(
        config_path=Path(tempfile.mkdtemp(prefix="al_")) / "alert.json")


def t_basic():
    c = mk()
    check("空中心: 无活跃信号 / 无暂停", c.active() == [] and c.holds() == []
          and c.active_signal() is None)
    a = c.raise_alert(code="cutter_fault", source="flow", arm="armleft",
                      message="裁剪[推①] 失败")
    check("raise alarm → 活跃第一条, event=raised, 字段齐",
          a["id"] == 1 and a["event"] == "raised" and a["level"] == "alarm"
          and a["code"] == "cutter_fault" and a["source"] == "flow"
          and a["arm"] == "armleft" and a["active"] is True
          and a["hold"] is None and a["count"] == 1 and a["created_at"],
          str(a))
    w = c.raise_alert(level="warn", key="pick_low_material", source="flow",
                      message="料量预警: 剩 3 袋")
    a2 = c.raise_alert(code="pick_no_target", source="flow",
                       message="无可吸目标")
    act = c.active()
    check("排序: alarm 在前,同级新的在前;warn 排最后",
          [s["id"] for s in act] == [a2["id"], a["id"], w["id"]],
          str([(s["id"], s["level"]) for s in act]))
    check("active_signal = 最严重的那条(兼容旧接口)",
          c.active_signal()["id"] == a2["id"])
    check("active(level) 按级别筛",
          [s["id"] for s in c.active("warn")] == [w["id"]]
          and len(c.active("alarm")) == 2)
    st = c.status(include_history=False)
    check("兼容 status(): active=bool, signal=最严重, 不带 history",
          st["active"] is True and st["signal"]["id"] == a2["id"]
          and "history" not in st and st["webhook_url"] == "", str(st))
    check("未知级别按 alarm 处理",
          c.raise_alert(level="boom", message="x")["level"] == "alarm")
    snap = c.snapshot()
    check("snapshot(): active/paused/history/resume_api",
          len(snap["active"]) == 4 and snap["paused"] == []
          and len(snap["history"]) == 4
          and snap["resume_api"] == "/api/alerts/resume", str(snap)[:200])
    snap["active"][0]["message"] = "改不动原件"
    check("返回的都是副本: 改快照不影响中心内部状态",
          c.active()[0]["message"] != "改不动原件")
    # 默认文案: 不给 message → 袋不可达的旧文案(兼容 PickJob/测试的用法)
    d = mk().emit(code="bag_unreachable", source="pick", arm="armleft",
                  bag={"label": "L1-3", "layer": 1, "slot": 3, "order": 1,
                       "p_base": [0.1, 0.2, 0.3], "z_mm": 480.0, "cls": "front"},
                  aim_m=[-0.07, -0.11, 0.81], reason="IK failed")
    check("不给 message: 默认文案点名袋+原因(旧行为);bag/aim 整理过",
          "L1-3" in d["message"] and "需要人工干预" in d["message"]
          and d["bag"]["label"] == "L1-3" and d["bag"]["layer"] == 1
          and d["bag"]["p_base_mm"] == [100.0, 200.0, 300.0]
          and d["aim_mm"] == [-70.0, -110.0, 810.0], str(d))


def t_keyed():
    c = mk()
    w1 = c.raise_alert(level="warn", key="pick_low_material", source="flow",
                       message="剩 3 袋", extra={"n": 3})
    w2 = c.raise_alert(level="warn", key="pick_low_material", source="flow",
                       message="剩 2 袋", reason="不够下一轮", extra={"n": 2})
    check("同 key 再 raise = 刷新同一条(不新开): id 不变、count+1、文案/原因/extra 更新",
          w2["id"] == w1["id"] and w2["event"] == "updated"
          and w2["count"] == 2 and w2["message"] == "剩 2 袋"
          and w2["reason"] == "不够下一轮" and w2["extra"]["n"] == 2
          and len(c.active()) == 1, str(w2))
    up = c.raise_alert(level="alarm", key="pick_low_material", source="flow",
                       message="一袋都没有了")
    check("同 key 级别只升不降: warn → alarm 生效",
          up["level"] == "alarm" and c.active()[0]["level"] == "alarm")
    c.raise_alert(level="warn", key="pick_low_material", source="flow",
                  message="又降回预警?")
    check("同 key 级别只升不降: alarm → warn 不降级(文案仍刷新)",
          c.active()[0]["level"] == "alarm"
          and c.active()[0]["message"] == "又降回预警?")
    n_before = len(c.snapshot()["history"])
    check("刷新不往历史里重复塞条目",
          len([h for h in c.snapshot()["history"]
               if h.get("key") == "pick_low_material"]) == 1 and n_before == 1)
    r = c.clear(key="pick_low_material", by="flow", note="料够了", why="gone")
    h = c.snapshot()["history"][0]
    check("clear(key) → 清掉并在历史留痕(谁/何时/原因)",
          r["cleared"] == [w1["id"]] and c.active() == []
          and h["active"] is False and h["acked_by"] == "flow"
          and h["note"] == "料够了" and h["cleared_why"] == "gone"
          and h["acked_at"], str(h))
    again = c.raise_alert(level="warn", key="pick_low_material",
                          message="又不够了")
    check("清掉后同 key 再 raise = 新信号(新 id,横幅会重新提示)",
          again["event"] == "raised" and again["id"] != w1["id"])


def t_hold_resume():
    c = mk()
    got = []

    def resumer(sig, note):
        got.append((sig["id"], note))
        if sig["id"] == 99:
            raise RuntimeError("boom")
        c.clear(signal_id=sig["id"], by="resume", note=note, force=True,
                why="resumed")
        return {"ok": True, "resumed": True, "note": f"继续#{sig['id']}"}

    c.register_resumer("flow", resumer)
    r = c.resume()
    check("resume: 没有暂停中的环节 → resumed=False + 说明",
          r["resumed"] is False and "没有" in r["note"], str(r))
    s1 = c.raise_alert(code="pick_no_target", source="flow", arm="armleft",
                       message="无可吸目标")
    out = c.set_hold(s1["id"], {"owner": "flow", "action": "rescan",
                                "label": "▶ 继续(重新扫描)", "fix": "请补料",
                                "since": time.time()})
    check("set_hold → 信号带 hold(对外不带 since、带 waited_s)",
          out["hold"]["owner"] == "flow" and out["hold"]["action"] == "rescan"
          and out["hold"]["label"] == "▶ 继续(重新扫描)"
          and "since" not in out["hold"] and out["hold"]["waited_s"] >= 0.0,
          str(out["hold"]))
    time.sleep(1.1)
    hs = c.holds()
    check("holds(): 一条暂停,带 signal_id/臂/已等秒数(会走)",
          len(hs) == 1 and hs[0]["signal_id"] == s1["id"]
          and hs[0]["arm"] == "armleft" and hs[0]["waited_s"] >= 1.0
          and hs[0]["message"] == "无可吸目标", str(hs))
    check("snapshot().paused 同步",
          c.snapshot()["paused"][0]["signal_id"] == s1["id"])
    a = c.ack(signal_id=s1["id"])
    check("暂停中的信号不能只 ack 消警(会留下没人放行的暂停)",
          a["cleared"] is False and "resume" in a["note"]
          and c.active_signal()["id"] == s1["id"], str(a))
    r = c.clear(signal_id=s1["id"], by="operator", note="想直接消掉")
    check("clear() 默认跳过暂停中的信号(skipped_held 点名)",
          r["cleared"] == [] and r["skipped_held"] == [s1["id"]]
          and c.active_signal()["id"] == s1["id"], str(r))
    r = c.resume(signal_id=s1["id"] + 100)
    check("resume 按 id 筛: 不是暂停中的那条 → 不放行、恢复函数没被调",
          r["resumed"] is False and not got, str(r))
    r = c.resume(owner="nobody")
    check("resume 按 owner 筛: 没有匹配 → 不放行", r["resumed"] is False)
    r = c.resume(signal_id=s1["id"], note="已补料")
    check("resume → 调 owner 登记的恢复函数(带信号副本+备注),汇总 resumed/note",
          r["resumed"] is True and got == [(s1["id"], "已补料")]
          and r["results"][0]["note"] == "继续#1" and r["note"] == "继续#1"
          and c.active() == [], str(r))
    s2 = c.raise_alert(code="x", message="没登记恢复入口")
    c.set_hold(s2["id"], {"owner": "ghost", "action": "retry", "since": 0})
    r = c.resume()
    check("resume: owner 没登记恢复函数 → 不放行并说明",
          r["resumed"] is False and "没有登记恢复入口" in r["note"], str(r))
    s3 = c.raise_alert(code="y", message="恢复函数抛异常")
    c.set_hold(s3["id"], {"owner": "flow", "action": "retry", "since": 0})
    c.register_resumer("flow", lambda sig, note: 1 / 0)
    r = c.resume(signal_id=s3["id"])
    check("resume: 恢复函数抛异常 → 接住,ok=False 带原因,不往外抛",
          r["resumed"] is False and r["results"][0]["ok"] is False
          and "ZeroDivisionError" in r["note"], str(r))
    # 两臂同时各挂各的: 按 arm 放行只动一条
    c2 = mk()
    calls = []
    c2.register_resumer("flow", lambda s, n: (calls.append(s["arm"]),
                                              c2.clear(signal_id=s["id"],
                                                       force=True), None)[0:0]
                       or {"resumed": True})
    for arm in ("armleft", "armright"):
        s = c2.raise_alert(code="bag_unreachable", source="flow", arm=arm,
                           message=f"{arm} 有袋不可达")
        c2.set_hold(s["id"], {"owner": "flow", "action": "skip", "since": 0})
    r = c2.resume(arm="armright")
    check("两臂同时挂起: 按 arm 放行只放一臂,另一臂还挂着",
          r["resumed"] is True and calls == ["armright"]
          and [h["arm"] for h in c2.holds()] == ["armleft"], str(c2.holds()))
    r = c2.resume()
    check("不带筛选 = 放行全部暂停中的环节", r["resumed"] is True
          and calls == ["armright", "armleft"] and c2.holds() == [])


def t_start_blocked():
    c = mk()
    s = c.raise_start_blocked(
        message="裁剪机构不可达,流水线未启动", reason="ws 连不上",
        restart={"step_mode": False, "arms": None, "rounds": 4,
                 "valve_real": False}, code="cutter_unreachable")
    h = c.holds()[0]
    check("启动被拦: 带「重新启动」入口,extra 存着上次的启动参数",
          s["code"] == "cutter_unreachable" and s["title"] == "启动被拦"
          and h["owner"] == "flow_restart" and h["action"] == "restart"
          and h["label"] == "▶ 重新启动流水线"
          and s["extra"] == {"start_blocked": True, "restart": {
              "step_mode": False, "arms": None, "rounds": 4,
              "valve_real": False}}, str(s))
    s2 = c.clear(force=True, by="x")
    _ = s2
    s3 = c.raise_start_blocked(message="协作里启动失败", reason="r")
    check("启动被拦但不给 restart(协作里启动) → 只是警报,不带「重新启动」",
          c.holds() == [] and s3["extra"] == {"start_blocked": True})


def t_listeners_webhook():
    c = mk()
    got = []
    c.add_listener(got.append)
    s = c.raise_alert(code="a", message="第一条")
    c.raise_alert(key="k", level="warn", message="预警")
    c.raise_alert(key="k", level="warn", message="预警刷新")
    check("监听器: raised 与 updated 都回调,带 event 字段",
          [g["event"] for g in got] == ["raised", "raised", "updated"],
          str([g["event"] for g in got]))
    got[0]["message"] = "改不动"
    check("监听器拿到的是副本", c.active_signal()["message"] != "改不动")
    payload = []

    class H(BaseHTTPRequestHandler):
        def do_POST(self):
            n = int(self.headers.get("Content-Length") or 0)
            payload.append(json_loads(self.rfile.read(n) or b"{}"))
            self.send_response(200)
            self.end_headers()

        def log_message(self, *a):
            pass
    srv = HTTPServer(("127.0.0.1", 0), H)
    threading.Thread(target=srv.serve_forever, daemon=True).start()
    try:
        c.set_webhook(f"http://127.0.0.1:{srv.server_port}/hook")
        check("webhook 地址保存并回读(非法协议被拒)",
              c.snapshot()["webhook_url"].endswith("/hook")
              and c._config_path.is_file())
        try:
            c.set_webhook("ftp://x")
            bad = None
        except ValueError as e:
            bad = str(e)
        check("非 http(s) 的 webhook 地址被拒", bad is not None and "http" in bad)
        sw = c.raise_alert(code="wtest", message="带 webhook 的信号")
        c.clear(signal_id=sw["id"], by="operator", note="处理完", why="acked")
        for _ in range(100):
            if len(payload) >= 2:
                break
            time.sleep(0.05)
        check("webhook: raised 与 cleared 各收到一次,带 event 与信号字段",
              len(payload) == 2 and payload[0]["event"] == "raised"
              and payload[0]["code"] == "wtest"
              and payload[1]["event"] == "cleared"
              and payload[1]["acked_by"] == "operator"
              and payload[1]["note"] == "处理完", str(payload)[:300])
        check("webhook: 同 key 刷新(updated)不推送(避免每轮扫描刷屏)",
              not any(p.get("event") == "updated" for p in payload))
    finally:
        srv.shutdown()
        srv.server_close()
    c.remove_listener(got.append)
    n = len(got)
    c.clear()
    check("移除监听器后不再回调", len(got) == n)


def json_loads(b):
    import json
    return json.loads(b)


def t_compat():
    check("intervention.HUB 就是全局告警中心(同一个实例)",
          intervention.HUB is alert_center.ALERTS
          and intervention.HUB is alert_center.HUB)
    check("InterventionHub 是 AlertCenter 的旧名",
          intervention.InterventionHub is alert_center.AlertCenter)
    check("format_bag_info / format_unreachable_message 从 intervention 仍可导入",
          intervention.format_bag_info is alert_center.format_bag_info
          and intervention.format_unreachable_message
          is alert_center.format_unreachable_message)
    hub = intervention.InterventionHub(config_path=Path("/nonexistent/iv.json"))
    sig = hub.emit(code="test", source="manual",
                   message="【测试】通道验证")
    check("旧 emit: 自定义文案/代码原样透出,alarm 级",
          sig["code"] == "test" and sig["message"] == "【测试】通道验证"
          and sig["level"] == "alarm" and sig["key"] is None)
    sig2 = hub.emit(code="bag_unreachable", source="flow", arm="armleft",
                    bag=None, reason="目标未知")
    check("旧 emit: 没有袋信息也能发(文案退化为『目标物料』)",
          "目标物料" in sig2["message"] and sig2["bag"] is None, sig2["message"])
    r = hub.ack()
    check("旧 ack 不带 id = 消最严重的那条(这里是较新的 sig2)",
          r["cleared"] is True and r["signal"]["id"] == sig2["id"]
          and [s["id"] for s in hub.active()] == [sig["id"]], str(r))
    r = hub.ack(signal_id=99)
    check("旧 ack 带错 id 不清除", r["cleared"] is False and r["signal"]["id"] == sig["id"])
    r = hub.ack(signal_id=sig["id"], acked_by="operator", note="看过了")
    check("旧 ack 带对 id → 清除并留痕",
          r["cleared"] is True and r["signal"]["acked_by"] == "operator"
          and r["signal"]["note"] == "看过了" and hub.active() == [])
    r = hub.ack()
    check("无活跃信号时 ack 是空操作", r["cleared"] is False and r["signal"] is None)
    hub.emit(code="x", message="reset 用")
    hub.reset()
    check("reset() 清空活跃与历史", hub.active() == [] and hub.snapshot()["history"] == [])
    c = mk()
    orig = {"a": [1]}
    s = c.raise_alert(code="e", message="extra 深拷贝", extra=orig)
    orig["a"].append(2)
    check("extra 深拷贝: 调用方事后改自己的 dict 不影响信号",
          s["extra"]["a"] == [1], str(s["extra"]))
    _ = copy.deepcopy(s)


def t_api():
    """/api/alerts* 与相关旧接口(app.py)。导入不了 app 就跳过(不连任何硬件)。"""
    try:
        import app as webapp
        from fastapi import HTTPException
    except Exception as e:                                   # noqa: BLE001
        print(f"SKIP api(导入 app 失败: {e})")
        return
    import flow
    C = alert_center.ALERTS
    saved = (C._config_path, dict(C._resumers), webapp._FLOW, webapp._MAIN_LOOP,
             webapp._cutter_flow_of_active_cfg, webapp.flow_start)
    C._config_path = Path(tempfile.mkdtemp(prefix="al_api_")) / "a.json"
    C.reset()
    loop = None
    try:
        r = webapp.alerts_get()
        check("API: GET /api/alerts 空快照(active/paused/history/webhook_url/resume_api)",
              r["ok"] and r["active"] == [] and r["paused"] == []
              and r["history"] == [] and r["webhook_url"] == ""
              and r["resume_api"] == "/api/alerts/resume", str(r)[:200])
        w = webapp.alerts_test(webapp.AlertTestBody(level="warn"))
        a = webapp.alerts_test(webapp.AlertTestBody())
        r = webapp.alerts_get()
        check("API: 测试信号 warn/alarm 两条,active 里 alarm 排在前",
              w["level"] == "warn" and a["level"] == "alarm"
              and [s["level"] for s in r["active"]] == ["alarm", "warn"]
              and all(s["source"] == "manual" for s in r["active"]), str(r["active"])[:200])
        h = webapp.health()
        check("API: /api/health 带 alerts 摘要(各级 code + 暂停清单)",
              h["alerts"] == {"alarm": ["test"], "warn": ["test"], "paused": []}
              and h["intervention"]["level"] == "alarm", str(h.get("alerts")))
        wid = [s for s in r["active"] if s["level"] == "warn"][0]["id"]
        rr = webapp.alerts_ack(webapp.AlertAckBody(signal_id=wid, note="知道了"))
        check("API: ack 按 signal_id 只清那一条", rr["cleared"] == [wid]
              and [s["level"] for s in webapp.alerts_get()["active"]] == ["alarm"])
        rr = webapp.alerts_ack(webapp.AlertAckBody())
        check("API: ack 不带 id/ key = 清最严重的那条 → 没有活跃警报了",
              rr["cleared"] is True and webapp.alerts_get()["active"] == [])
        rr = webapp.alerts_resume(webapp.AlertResumeBody())
        check("API: 当前没有暂停 → resume 回 resumed=False 并说明",
              rr["resumed"] is False and "没有" in rr["note"], str(rr))

        # ---- 流水线挂起: 兼容接口新字段 / 不能只消警 / resume 放行 ----
        class _FF:
            def __init__(self):
                self.calls = []

            def resume_hold(self, signal_id=None, note=""):
                self.calls.append((signal_id, note))
                C.clear(signal_id=signal_id, by="resume", force=True, note=note,
                        why="resumed")
                return {"ok": True, "resumed": True}

            def manual_check_hold(self):
                return None
        ff = _FF()
        webapp._FLOW = ff
        C.register_resumer("flow",
                           lambda sig, note: ff.resume_hold(sig["id"], note))
        s = C.raise_alert(code="pick_no_target", source="flow", arm="armleft",
                          message="无可吸目标")
        C.set_hold(s["id"], {"owner": "flow", "arm": "armleft",
                             "action": "rescan", "label": "▶ 继续(重新扫描)",
                             "since": time.time()})
        old = webapp.intervention_get()
        check("API: 旧 GET /api/intervention 旧字段不变 + 新增 alerts/paused",
              old["active"] is True and old["signal"]["id"] == s["id"]
              and len(old["alerts"]) == 1
              and old["paused"][0]["signal_id"] == s["id"]
              and old["paused"][0]["label"] == "▶ 继续(重新扫描)",
              str(old)[:240])
        check("API: /api/health 的 paused 指到这条信号",
              webapp.health()["alerts"]["paused"] == [{
                  "signal_id": s["id"], "owner": "flow", "arm": "armleft",
                  "action": "rescan", "code": "pick_no_target"}],
              str(webapp.health()["alerts"]))
        rr = webapp.alerts_ack(webapp.AlertAckBody())
        rr2 = webapp.alerts_ack(webapp.AlertAckBody(signal_id=s["id"]))
        rr3 = webapp.intervention_ack(webapp.InterventionAckBody())
        check("API: 暂停中的信号不能只 ack(新旧接口都拒),点名叫去 resume",
              rr["cleared"] is False and "resume" in rr["note"]
              and rr2["cleared"] == [] and rr2["skipped_held"] == [s["id"]]
              and rr3["cleared"] is False
              and webapp.alerts_get()["paused"], f"{rr} {rr2} {rr3}")
        rr = webapp.alerts_resume(webapp.AlertResumeBody(signal_id=s["id"] + 50))
        check("API: resume 的 signal_id 对不上 → 不放行,说明谁在暂停(#id),恢复函数没被调",
              rr["resumed"] is False and "不是当前暂停" in rr["note"]
              and f"#{s['id']}" in rr["note"] and not ff.calls,
              str(rr))
        rr = webapp.alerts_resume(webapp.AlertResumeBody(signal_id=s["id"],
                                                         note="已补料"))
        check("API: resume → 调到流水线的放行(带备注),暂停与警报一并收掉",
              rr["resumed"] is True and ff.calls == [(s["id"], "已补料")]
              and webapp.alerts_get()["paused"] == []
              and webapp.alerts_get()["active"] == [], str(rr))

        # ---- 启动被拦的「重新启动」: 原样再走 /api/flow/start 那套 ----
        calls = []

        async def fake_start(body):
            calls.append(body)
            return {"ok": True, "started": True}
        webapp.flow_start = fake_start
        webapp._MAIN_LOOP = None
        s = C.raise_start_blocked(
            code="cutter_unreachable", message="裁剪机构不可控,流水线未启动",
            restart={"step_mode": False, "arms": None, "rounds": 4,
                     "valve_real": False})
        rr = webapp.alerts_resume(webapp.AlertResumeBody(signal_id=s["id"]))
        check("API: 主事件循环没就绪 → 重新启动被拒并说明(不抛)",
              rr["resumed"] is False and "主事件循环" in rr["note"], str(rr))
        import asyncio
        loop = asyncio.new_event_loop()
        threading.Thread(target=loop.run_forever, daemon=True).start()
        webapp._MAIN_LOOP = loop
        rr = webapp.alerts_resume(webapp.AlertResumeBody(signal_id=s["id"]))
        check("API: 重新启动 = 用上次的启动参数调 /api/flow/start 端点,成功后收掉警报",
              rr["resumed"] is True and len(calls) == 1
              and isinstance(calls[0], webapp.FlowStartBody)
              and calls[0].rounds == 4 and calls[0].arms is None
              and C.active() == [], f"{rr} {calls}")
        check("API: 新启动参数回填进回执(flow)",
              rr["results"][0].get("flow") == {"ok": True, "started": True},
              str(rr["results"]))

        async def fail_start(body):
            raise HTTPException(status_code=400, detail="裁剪机构预检未通过: 还是不通")
        webapp.flow_start = fail_start
        s2 = C.raise_start_blocked(code="cutter_unreachable",
                                   message="又被拦了", restart={"rounds": 1})
        rr = webapp.alerts_resume(webapp.AlertResumeBody(signal_id=s2["id"]))
        check("API: 重新启动仍被拦 → resumed=False 带原因;警报留着(还能再试)",
              rr["resumed"] is False and "仍未启动" in rr["note"]
              and "还是不通" in rr["note"] and C.holds()
              and C.holds()[0]["signal_id"] == s2["id"], str(rr))
        C.clear(force=True)

        # ---- 裁剪手动面板: 运行中拒绝,因机构故障挂起时放行 ----
        class _CF:
            def __init__(self):
                self.log = []

            def status(self):
                return {"busy": False}

            def stop(self):
                return {"ok": True}

            def lift_highest(self):
                self.log.append("lift_highest")
                return {"ok": True}

            def close(self):
                pass

        class _F2:
            def __init__(self):
                self.running, self.cm = True, False

            def cutter_manual_ok(self):
                return self.cm
        cf, f2 = _CF(), _F2()
        webapp._FLOW = f2
        webapp._cutter_flow_of_active_cfg = lambda: cf

        def code_of(fn):
            try:
                out = fn()
                return 200 if out.get("ok", True) else out
            except HTTPException as e:
                return e.status_code
        check("面板: 流水线运行中(没挂起)→ 运动类指令 409;查状态/全停照常",
              code_of(lambda: webapp.flow_cutter_cmd(
                  webapp.FlowCutterCmdBody(cmd="lift_highest"))) == 409
              and code_of(lambda: webapp.flow_cutter_cmd(
                  webapp.FlowCutterCmdBody(cmd="status"))) == 200
              and code_of(lambda: webapp.flow_cutter_cmd(
                  webapp.FlowCutterCmdBody(cmd="stop"))) == 200 and cf.log == [])
        f2.cm = True
        check("面板: 因裁剪机构故障挂起(cutter_manual_ok)→ 运动类指令放行",
              code_of(lambda: webapp.flow_cutter_cmd(
                  webapp.FlowCutterCmdBody(cmd="lift_highest"))) == 200
              and cf.log == ["lift_highest"])
        f2.cm, f2.running = False, False
        check("面板: 流水线没运行 → 照常放行", code_of(lambda: webapp.flow_cutter_cmd(
            webapp.FlowCutterCmdBody(cmd="lift_highest"))) == 200)
        rn = flow.FlowRunner()
        check("FlowRunner.cutter_manual_ok: 没在运行恒为 False(不会误放行面板)",
              rn.cutter_manual_ok() is False)

        # ---- webhook 新旧路径同一份配置 ----
        try:
            webapp.alerts_webhook(webapp.InterventionHookBody(webhook_url="javascript:alert(1)"))
            bad = None
        except HTTPException as e:
            bad = e.status_code
        check("API: /api/alerts/webhook 非法地址 → 400",
              bad == 400 and webapp.alerts_get()["webhook_url"] == "")
    finally:
        if loop is not None:
            loop.call_soon_threadsafe(loop.stop)
        C.reset()
        (C._config_path, res, webapp._FLOW, webapp._MAIN_LOOP,
         webapp._cutter_flow_of_active_cfg, webapp.flow_start) = saved
        C._resumers.clear()
        C._resumers.update(res)
        C._webhook_url = C._load_webhook()


def main():
    for fn in (t_basic, t_keyed, t_hold_resume, t_start_blocked,
               t_listeners_webhook, t_compat, t_api):
        print(f"\n===== {fn.__name__} =====")
        fn()
    print("\n" + ("ALL PASS" if not FAILS else f"FAILED: {FAILS}"))
    return 0 if not FAILS else 1


if __name__ == "__main__":
    sys.exit(main())
