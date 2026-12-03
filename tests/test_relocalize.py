#!/usr/bin/env python3
"""自动重定位(RecoverLocalizationAction)离线回归:假底盘,不起 webapp/不连真机。

背景(2026-12-02):底盘页「🔄 自动重定位」原先下发 ManualRelocalizationAction ——
按 docs.slamtec.com「创建新的运动行为」的说明,那是"被人推着走的同时找回定位"的
推车重定位,机器人自己不会动,所以按下去毫无反应。正确的是 RecoverLocalizationAction
(旋转/静止 + 超时)。本回归盯三件事:
  A. 线上实际发出的请求体(经真实 HTTP,不是看函数参数);
  B. 请求体与文档 Swagger 定义一致(仓库里有文档副本时才跑);
  C. 接口各出口(未连接/协作/巡逻/超时钳位/快照失败/下发失败)。
运行: /usr/bin/python3 tests/test_relocalize.py
"""
import asyncio
import json
import sys
import threading
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

import app  # noqa: E402
from slamtec_client import SlamtecChassis, SlamtecError  # noqa: E402


def check(name, ok, extra=""):
    print(f"[{'PASS' if ok else 'FAIL'}] {name} {extra}")
    return bool(ok)


# --------------------------------------------------------------- A. 线上请求体
class _Recorder(BaseHTTPRequestHandler):
    seen = []
    reply = 200

    def do_POST(self):                      # noqa: N802  (http.server 约定)
        body = self.rfile.read(int(self.headers.get("Content-Length") or 0))
        _Recorder.seen.append((self.path, json.loads(body or b"null")))
        out = json.dumps({"action_id": 77} if _Recorder.reply == 200
                         else {"message": "Can not create action"}).encode()
        self.send_response(_Recorder.reply)
        self.send_header("Content-Type", "application/json")
        self.send_header("Content-Length", str(len(out)))
        self.end_headers()
        self.wfile.write(out)

    def log_message(self, *_a):             # 别往 stderr 刷访问日志
        pass


def wire():
    """起一个只在本机回环上的假 Slamware,返回 (客户端, 关闭函数)。"""
    srv = ThreadingHTTPServer(("127.0.0.1", 0), _Recorder)
    th = threading.Thread(target=srv.serve_forever, daemon=True)
    th.start()
    _Recorder.seen, _Recorder.reply = [], 200
    ch = SlamtecChassis("127.0.0.1", srv.server_address[1])
    return ch, srv.shutdown


def part_a():
    good = True
    ch, stop = wire()
    try:
        aid = ch.relocalize(True, 30000)
        path, body = _Recorder.seen[-1]
        good &= check("A1 旋转重定位:请求体=文档 RecoverLocalizationActionOptions",
                      path == "/api/core/motion/v1/actions" and aid == 77 and body == {
                          "action_name": "slamtec.agent.actions.RecoverLocalizationAction",
                          "options": {"relocalization_options": {
                              "recover_movement_type": "RotateOnly",
                              "max_recover_time": 30000}}},
                      json.dumps(body, ensure_ascii=False))

        ch.relocalize(rotate=False, timeout_ms=12345)
        body = _Recorder.seen[-1][1]
        good &= check("A2 静止重定位:NoMove + 自定义超时",
                      body["options"]["relocalization_options"] ==
                      {"recover_movement_type": "NoMove", "max_recover_time": 12345})

        good &= check("A3 不带 area = 全局重定位",
                      "area" not in body["options"] and "area" not in body["options"]["relocalization_options"])

        ch.manual_relocalize()
        body = _Recorder.seen[-1][1]
        good &= check("A4 推车重定位单独成法,参数必须为空(文档)",
                      body == {"action_name": "slamtec.agent.actions.ManualRelocalizationAction"},
                      json.dumps(body, ensure_ascii=False))

        ch.relocalize()
        body = _Recorder.seen[-1][1]["options"]["relocalization_options"]
        good &= check("A5 默认 = 旋转 + 30s", body == {"recover_movement_type": "RotateOnly",
                                                  "max_recover_time": 30000})

        _Recorder.reply = 400
        try:
            ch.relocalize()
            raised = ""
        except SlamtecError as e:
            raised = str(e)
        good &= check("A6 固件拒收(400) → SlamtecError", "HTTP 400" in raised, raised)
    finally:
        stop()
    return good


# ------------------------------------------------------- B. 与文档定义一致
def part_b():
    spec_path = Path(__file__).resolve().parents[2] / "extracted" / "slamtec_openapi.json"
    if not spec_path.is_file():
        print(f"[SKIP] B 文档副本不存在: {spec_path}")
        return True
    spec = json.loads(spec_path.read_text(encoding="utf-8"))
    schemas = spec.get("components", {}).get("schemas", {})
    opts = schemas.get("RecoverLocalizationActionOptions")
    desc = (spec["paths"]["/api/core/motion/v1/actions"]["post"]["requestBody"]
            ["content"]["application/json"]["schema"]["properties"]["action_name"]["description"])
    good = check("B1 文档列有该动作", "slamtec.agent.actions.RecoverLocalizationAction" in desc and opts is not None)
    if not opts:
        return good
    props, ropts = opts["properties"], opts["properties"]["relocalization_options"]["properties"]
    ch, stop = wire()
    try:
        for rotate in (True, False):
            ch.relocalize(rotate, 1000)
        ch.manual_relocalize()
    finally:
        stop()
    bodies = [b for _, b in _Recorder.seen]
    manual = bodies[2]
    unknown = [k for b in bodies[:2] for k in b["options"] if k not in props]
    unknown += [k for b in bodies[:2] for k in b["options"]["relocalization_options"] if k not in ropts]
    good &= check("B2 我们发的每个字段文档里都有", not unknown, str(unknown))
    kinds = [b["options"]["relocalization_options"]["recover_movement_type"] for b in bodies[:2]]
    good &= check("B3 运动方式在文档枚举内",
                  set(kinds) == set(ropts["recover_movement_type"]["enum"]), str(kinds))
    good &= check("B4 推车重定位不带参数(文档:对应参数为空)",
                  "options" not in manual and "ManualRelocalizationAction" in desc
                  and "被推动" in desc)
    return good


# ------------------------------------------------------------- C. 接口出口
class FakeChassis:
    def __init__(self, quality=67, quality_err=False, pose_err=False, reloc_err=False):
        self.quality, self.quality_err, self.pose_err, self.reloc_err = (
            quality, quality_err, pose_err, reloc_err)
        self.reloc_calls = []

    def get_pose(self):
        if self.pose_err:
            raise SlamtecError("连接 1.2.3.4 失败: Timeout")
        return {"x": 1.0, "y": 2.0, "yaw": 0.5}

    def get_localization_quality(self):
        if self.quality_err:
            raise SlamtecError("GET /api/core/slam/v1/localization/quality HTTP 404")
        return self.quality

    def relocalize(self, rotate=True, timeout_ms=30000):
        self.reloc_calls.append((rotate, timeout_ms))
        if self.reloc_err:
            raise SlamtecError("POST /api/core/motion/v1/actions HTTP 400")
        return 555


class FakeTour:
    def __init__(self, active, chassis_manual_ok):
        self.active, self.chassis_manual_ok = active, chassis_manual_ok


class FakePatrol:
    def __init__(self, running):
        self.running = running

    def done(self):
        return not self.running


def call(rotate=True, timeout_s=30.0):
    return asyncio.run(app.chassis_relocalize(app.ChassisRelocalizeBody(rotate=rotate, timeout_s=timeout_s)))


async def expect_http(coro, code):
    try:
        await coro
        return None
    except app.HTTPException as e:
        return e.status_code


def part_c():
    good = True
    st0, tour0, task0 = app.STATE.chassis_obj, app._TOUR, app.PATROL.get("task")
    ch = FakeChassis()
    try:
        app.STATE.chassis_obj = None
        code = asyncio.run(expect_http(app.chassis_relocalize(app.ChassisRelocalizeBody()), 409))
        good &= check("C1 底盘未连接 → 409", code == 409, str(code))

        app.STATE.chassis_obj = ch
        app._TOUR = FakeTour(active=True, chassis_manual_ok=False)
        code = asyncio.run(expect_http(app.chassis_relocalize(app.ChassisRelocalizeBody()), 409))
        good &= check("C2 协作进行中且双臂没收好 → 409 且不下发", code == 409 and not ch.reloc_calls)

        app._TOUR = FakeTour(active=True, chassis_manual_ok=True)
        r = call()
        good &= check("C3 协作暂停且允许手动动底盘 → 放行", r.get("action_id") == 555)

        app._TOUR = tour0
        app.PATROL["task"] = FakePatrol(running=True)
        ch.reloc_calls.clear()
        code = asyncio.run(expect_http(app.chassis_relocalize(app.ChassisRelocalizeBody()), 409))
        good &= check("C4 巡逻运行中 → 409 且不下发", code == 409 and not ch.reloc_calls)

        app.PATROL["task"] = FakePatrol(running=False)
        ch.reloc_calls.clear()
        r = call(rotate=False, timeout_s=12)
        good &= check("C5 正常下发:返回动作号 + 下发前位姿/定位质量",
                      r == {"ok": True, "action_id": 555, "rotate": False, "timeout_s": 12.0,
                            "pose_before": {"x": 1.0, "y": 2.0, "yaw": 0.5}, "quality_before": 67}
                      and ch.reloc_calls == [(False, 12000)], json.dumps(r, ensure_ascii=False))

        ch.reloc_calls.clear()
        r = call(timeout_s=1)
        good &= check("C6 超时下限 5s", r["timeout_s"] == 5.0 and ch.reloc_calls[-1][1] == 5000)
        r = call(timeout_s=999)
        good &= check("C6 超时上限 120s", r["timeout_s"] == 120.0 and ch.reloc_calls[-1][1] == 120000)

        app.STATE.chassis_obj = old = FakeChassis(quality_err=True)
        r = call()
        good &= check("C7 固件没有定位质量接口 → 质量为空,重定位照常下发",
                      r["quality_before"] is None and r["action_id"] == 555 and len(old.reloc_calls) == 1)

        app.STATE.chassis_obj = broken = FakeChassis(pose_err=True)
        code = asyncio.run(expect_http(app.chassis_relocalize(app.ChassisRelocalizeBody()), 502))
        good &= check("C8 下发前读位姿失败(底盘失联) → 502 且不下发",
                      code == 502 and not broken.reloc_calls)

        app.STATE.chassis_obj = rej = FakeChassis(reloc_err=True)
        code = asyncio.run(expect_http(app.chassis_relocalize(app.ChassisRelocalizeBody()), 502))
        good &= check("C9 固件拒收 → 502", code == 502 and len(rej.reloc_calls) == 1)

        app.STATE.chassis_obj = dflt = FakeChassis()
        body = app.ChassisRelocalizeBody()          # 旧前端不带请求体 = 默认旋转 30s
        r = asyncio.run(app.chassis_relocalize(body))
        good &= check("C10 空请求体默认:旋转 + 30s", dflt.reloc_calls == [(True, 30000)]
                      and r["rotate"] is True and r["timeout_s"] == 30.0)

        # D. 定位状态快照
        app.STATE.chassis_obj = FakeChassis()
        r = asyncio.run(app.chassis_loc_status())
        good &= check("D1 loc_status:位姿 + 质量", r == {"pose": {"x": 1.0, "y": 2.0, "yaw": 0.5}, "quality": 67})
        app.STATE.chassis_obj = FakeChassis(quality_err=True)
        r = asyncio.run(app.chassis_loc_status())
        good &= check("D2 loc_status:无质量接口 → 质量为空", r["quality"] is None and r["pose"]["x"] == 1.0)
        app.STATE.chassis_obj = None
        code = asyncio.run(expect_http(app.chassis_loc_status(), 409))
        good &= check("D3 loc_status:未连接 → 409", code == 409)
        app.STATE.chassis_obj = FakeChassis(pose_err=True)
        code = asyncio.run(expect_http(app.chassis_loc_status(), 502))
        good &= check("D4 loc_status:底盘失联 → 502", code == 502)
    finally:
        app.STATE.chassis_obj, app._TOUR, app.PATROL["task"] = st0, tour0, task0
    return good


if __name__ == "__main__":
    ok = True
    for name, fn in (("A", part_a), ("B", part_b), ("C", part_c)):
        print(f"===== {name} =====")
        ok &= fn()
    print("ALL PASS" if ok else "有失败用例")
    sys.exit(0 if ok else 1)
