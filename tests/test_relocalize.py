#!/usr/bin/env python3
"""自动重定位(RecoverLocalizationAction)离线回归:假底盘,不起 webapp/不连真机。

背景(2026-12-02):底盘页「🔄 自动重定位」原先下发 ManualRelocalizationAction ——
按 docs.slamtec.com 那是"被人推着走的同时找回定位"的推车重定位,机器人自己不会动。
换成 RecoverLocalizationAction 后真机实测(Hermes 5.2.1):
  • 静止重定位(NoMove)在当前位置 ±2m 的"可信区域"里 0.7s 成功;不给区域(全图)2.5s;
  • "原地旋转"(RotateOnly)本机固件不转,动作一直挂着;
  • 做不成时(区域框错/旋转模式)底盘不按 max_recover_time 结束,挂了约 2 分钟才报失败
    → 必须由 webapp 替它收尾(slamtec_client.relocalize_blocking)。
本回归盯:
  A. 线上实际发出的请求体(经真实 HTTP);
  B. 请求体与文档 Swagger 定义一致(仓库里有文档副本时才跑);
  P. 纯函数(可信区域矩形 / 动作结束与结果判读);
  R. relocalize_blocking 的每个出口(成功/超时取消/被顶掉/失败/取消/查不到/通信错误/中途放弃);
  E. app.py: 手动按钮接口、状态接口、协作到站注入、可信区域、导航到达钩子、互锁。
运行: /usr/bin/python3 tests/test_relocalize.py
"""
import asyncio
import json
import sys
import threading
import time
import traceback
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path
from types import SimpleNamespace

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

import app  # noqa: E402
import slamtec_client as sc  # noqa: E402
from slamtec_client import SlamtecChassis, SlamtecError  # noqa: E402
import tour_store  # noqa: E402

sc.RELOC_RESET_DELAY_S = 0.01          # 测试里缩短"重置后等窗口期"的延时(真机窗口见下方 R20)


def check(name, ok, extra=""):
    print(f"[{'PASS' if ok else 'FAIL'}] {name} {extra}")
    return bool(ok)


class _Paused(Exception):
    """冒充 tour._Paused(实现按类名识别)。"""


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
    threading.Thread(target=srv.serve_forever, daemon=True).start()
    _Recorder.seen, _Recorder.reply = [], 200
    return SlamtecChassis("127.0.0.1", srv.server_address[1]), srv.shutdown


AREA_1_2 = {"x": -1.0, "y": 0.0, "width": 4.0, "height": 4.0}       # (1,2) ±2m


def part_a():
    good = True
    ch, stop = wire()
    try:
        aid = ch.relocalize()
        path, body = _Recorder.seen[-1]
        good &= check("A1 默认:静止重定位(NoMove)+20s,不带区域",
                      path == "/api/core/motion/v1/actions" and aid == 77 and body == {
                          "action_name": "slamtec.agent.actions.RecoverLocalizationAction",
                          "options": {"relocalization_options": {
                              "recover_movement_type": "NoMove",
                              "max_recover_time": 20000}}},
                      json.dumps(body, ensure_ascii=False))

        area = {"x": -1.0, "y": 0.0, "width": 4.0, "height": 4.0}
        ch.relocalize(rotate=True, timeout_ms=12345, area=area)
        body = _Recorder.seen[-1][1]
        good &= check("A2 旋转模式 + 自定义超时 + 可信区域(原样放进 options.area)",
                      body["options"] == {"area": area, "relocalization_options": {
                          "recover_movement_type": "RotateOnly", "max_recover_time": 12345}})

        ch.manual_relocalize()
        body = _Recorder.seen[-1][1]
        good &= check("A3 推车重定位单独成法,参数必须为空(文档)",
                      body == {"action_name": "slamtec.agent.actions.ManualRelocalizationAction"},
                      json.dumps(body, ensure_ascii=False))

        _Recorder.reply = 400
        try:
            ch.relocalize()
            raised = ""
        except SlamtecError as e:
            raised = str(e)
        good &= check("A4 固件拒收(400) → SlamtecError", "HTTP 400" in raised, raised)
        _Recorder.reply = 200
        ok_reset = ch.reset_localization_status()
        path, body = _Recorder.seen[-1]
        good &= check("A5 重置定位状态: POST localization/status/:reset",
                      ok_reset is True and path == "/api/core/slam/v1/localization/status/:reset",
                      path)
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
    good = check("B1 文档列有该动作", "slamtec.agent.actions.RecoverLocalizationAction" in desc
                 and opts is not None)
    if not opts:
        return good
    props, ropts = opts["properties"], opts["properties"]["relocalization_options"]["properties"]
    rect = schemas["Rectangle"]["properties"]
    ch, stop = wire()
    try:
        for rotate in (True, False):
            ch.relocalize(rotate, 1000)
        ch.relocalize(area=sc.reloc_area((3, 4), 2))
        ch.manual_relocalize()
    finally:
        stop()
    bodies = [b for _, b in _Recorder.seen]
    plain, with_area, manual = bodies[:2], bodies[2], bodies[3]
    unknown = [k for b in plain for k in b["options"] if k not in props]
    unknown += [k for b in plain for k in b["options"]["relocalization_options"] if k not in ropts]
    good &= check("B2 我们发的每个字段文档里都有", not unknown, str(unknown))
    kinds = [b["options"]["relocalization_options"]["recover_movement_type"] for b in plain]
    good &= check("B3 运动方式在文档枚举内",
                  set(kinds) == set(ropts["recover_movement_type"]["enum"]), str(kinds))
    good &= check("B4 可信区域矩形的字段与文档 Rectangle 一致",
                  set(with_area["options"]["area"]) == set(rect)
                  and set(with_area["options"]) == {"area", "relocalization_options"})
    good &= check("B5 推车重定位不带参数(文档:对应参数为空)",
                  "options" not in manual and "被推动" in desc)
    return good


# ------------------------------------------------------------- P. 纯函数
def part_p():
    good = True
    good &= check("P1 可信区域:中心+半边长 → 角点矩形",
                  sc.reloc_area((1.0, 2.0), 2.0) == AREA_1_2)
    good &= check("P1 半边长 0 / 负数 → None(全图)",
                  sc.reloc_area((1.0, 2.0), 0) is None and sc.reloc_area((1, 2), -1) is None)
    fin = sc.action_finished
    good &= check("P2 动作结束判读:数字 0/1/3 未结束, >=4 结束, None 结束",
                  [fin(None)] + [fin({"state": {"status": s}}) for s in (0, 1, 3, 4, 5)]
                  == [True, False, False, False, True, True])
    good &= check("P2 英文状态串 / 扁平结构",
                  [fin({"state": {"status": s}}) for s in ("running", "Working", "waiting", "pending")]
                  == [False] * 4
                  and [fin({"state": {"status": s}}) for s in ("Done", "FAILED", "aborted")] == [True] * 3
                  and fin({"status": "running"}) is False and fin({"foo": 1}) is False)
    res = sc.action_result
    good &= check("P3 结果判读:0/缺省/success 成功; -2/aborted 取消; 其余失败",
                  [res({"result": r}) for r in (0, None, "", "Success", -2, "aborted", -1,
                                                "failed", "timeout")]
                  == ["ok", "ok", "ok", "ok", "aborted", "aborted", "failed", "failed", "failed"]
                  and res(None) == "ok")
    return good


# ------------------------------------------------- R. relocalize_blocking
RUN = {"status": 1, "result": None, "reason": ""}


class RelocChassis:
    """假底盘:relocalize 建动作 77;get_action 按 script 逐拍回放,用完回 final。
    current: "ours" 当前动作就是 77 / "other" 已被别的动作顶掉 / None(默认)空闲。"""

    def __init__(self, script=None, final=None, current=None, pose_shift=(0.03, 0.0, 0.1),
                 q=(63, 67), err_at=None, after=None, finals=None, reset_err=None):
        self.script = list(script or [])
        self.final = final or {"status": 4, "result": 0}
        self.finals = list(finals or [])  # 每次下发一个动作的最终结果(逐个取;用完回 final)
        self.resets, self.reset_err = 0, reset_err
        self.events = []                           # [("reloc", t) / ("reset", t)]: 看重试的先后与间隔
        self.current = current
        self.shift, self.q = pose_shift, list(q)
        self.pose = {"x": 1.0, "y": 2.0, "yaw": 0.5, "z": 0.0}
        self.calls, self.cancels, self.n_get, self.n_pose = [], 0, 0, 0
        self.err_at = dict(err_at or {})  # {第几次 get_action: 异常文本}
        self.after = after                # relocalize 之后当前动作变成谁(None=不变)
        self.relocalize_err = None

    def get_pose(self):
        self.n_pose += 1
        if self.n_pose > 1 and self.shift:      # 重定位之后的快照:位姿被修正了一点
            return {**self.pose, "x": self.pose["x"] + self.shift[0],
                    "y": self.pose["y"] + self.shift[1], "yaw": self.pose["yaw"] + self.shift[2]}
        return dict(self.pose)

    def get_localization_quality(self):
        return self.q.pop(0) if self.q else 70

    def relocalize(self, rotate=False, timeout_ms=20000, area=None):
        if self.relocalize_err:
            raise SlamtecError(self.relocalize_err)
        self.calls.append((rotate, timeout_ms, area))
        self.events.append(("reloc", time.time()))
        if self.after is not None:
            self.current = self.after
        return 77

    def get_action(self, aid):
        self.n_get += 1
        if self.n_get in self.err_at:
            raise SlamtecError(self.err_at[self.n_get])
        if self.script:
            s = self.script.pop(0)
            return {"action_id": aid,
                    "action_name": "slamtec.agent.actions.RecoverLocalizationAction",
                    "stage": "ROTATING", "state": dict(s)}
        f = self.finals.pop(0) if self.finals else self.final
        return {"action_id": aid, "state": dict(f)}

    def reset_localization_status(self):
        self.resets += 1                           # 调用过就计数(失败也算)
        self.events.append(("reset", time.time()))
        if self.reset_err:
            raise SlamtecError(self.reset_err)
        return True

    def get_current_action(self):
        return None if self.current is None else {"action_id": 77 if self.current == "ours" else 99}

    def cancel_action(self):
        self.cancels += 1
        self.current = None


def _real_reset_delay():
    """测试为了快把已加载模块里的延时改小了;这里从源码读出真机用的那个值。"""
    import re
    m = re.search(r"^RELOC_RESET_DELAY_S = ([0-9.]+)", Path(sc.__file__).read_text(encoding="utf-8"), re.M)
    return float(m.group(1)) if m else -1.0


def run_blocking(ch, **kw):
    kw.setdefault("poll_s", 0.01)
    kw.setdefault("timeout_s", 0.2)
    return sc.relocalize_blocking(ch, **kw)


def part_r():
    good = True
    ch = RelocChassis(script=[RUN, RUN])
    ticks = []
    out = run_blocking(ch, on_tick=ticks.append)
    good &= check("R1 成功:ok、区域以当前位姿为中心、前后快照与修正量、每拍有回调、不取消",
                  out["ok"] and out["reason"] == "" and not out["timed_out"] and not out["lost"]
                  and ch.calls == [(False, 200, AREA_1_2)]
                  and out["area"] == AREA_1_2 and out["action_id"] == 77
                  and out["quality_before"] == 63 and out["quality_after"] == 67
                  and out["pose_before"]["x"] == 1.0 and out["pose_after"]["x"] == 1.03
                  and out["shift_cm"] == 3.0 and out["dyaw_deg"] == 5.7
                  and len(ticks) == 3 and ticks[0]["state"]["status"] == 1
                  and ch.cancels == 0,
                  json.dumps({k: out.get(k) for k in ("ok", "shift_cm", "dyaw_deg", "seconds")},
                             ensure_ascii=False))

    ch = RelocChassis()
    out = run_blocking(ch, center=(10, 20), half_m=1.5, rotate=True, timeout_s=0.2)
    good &= check("R2 指定中心/半边长/旋转模式:区域跟着中心走,旋转标志原样下发",
                  ch.calls == [(True, 200, {"x": 8.5, "y": 18.5, "width": 3.0, "height": 3.0})]
                  and out["rotate"] is True and out["ok"])
    ch = RelocChassis()
    run_blocking(ch, half_m=0)
    good &= check("R2 半边长 0 = 全图:请求体不带 area", ch.calls == [(False, 200, None)])
    ch = RelocChassis()
    run_blocking(ch, timeout_s=7.5)
    good &= check("R2 超时秒 → 毫秒整数", ch.calls[0][1] == 7500)

    ch = RelocChassis(script=[RUN] * 500, current="ours")
    t0 = time.time()
    out = run_blocking(ch, timeout_s=0.1)
    took = time.time() - t0
    good &= check("R3 底盘做不成(一直在跑)→ 到 timeout_s 替它取消(当前动作=它才取消)",
                  out["timed_out"] and not out["ok"] and "超时" in out["reason"]
                  and ch.cancels == 1 and 0.09 <= took < 1.0,
                  f"cancels={ch.cancels} 用时 {took:.2f}s reason={out['reason']}")

    ch = RelocChassis(script=[RUN] * 500, current="other")
    out = run_blocking(ch, timeout_s=0.1)
    good &= check("R4 超时但当前动作已被别的动作顶掉 → 不取消(别误杀), 也不算成功(结果未知)",
                  out["preempted"] and not out["timed_out"] and not out["ok"]
                  and ch.cancels == 0 and "被别的动作顶掉" in out["reason"], out["reason"])

    cases = (({"status": 4, "result": -1, "reason": "failed"}, "R5 底盘判失败", "底盘判定失败(failed)"),
             ({"status": 4, "result": -2}, "R6 被取消(⏹)", "已被取消"),
             ({"status": 4, "result": "aborted"}, "R7 result 是英文 aborted", "已被取消"))
    for final, name, want in cases:
        ch = RelocChassis(final=final)
        out = run_blocking(ch)
        good &= check(name, not out["ok"] and want in out["reason"] and ch.cancels == 0,
                      out["reason"])
    for final, name in (({"status": 4, "result": "Success"}, "R8 result 是英文 success"),
                        ({"status": 4}, "R8 result 缺省算成功")):
        out = run_blocking(RelocChassis(final=final))
        good &= check(name, out["ok"], out["reason"])

    ch = RelocChassis(err_at={1: "GET /api/core/motion/v1/actions/77 HTTP 404"})
    out = run_blocking(ch)
    good &= check("R9 底盘查不到该动作(404,底盘重启过)→ lost,不取消",
                  out["lost"] and not out["ok"] and ch.cancels == 0, out["reason"])

    ch = RelocChassis(script=[RUN], current="ours",
                      err_at={2: "GET /api/core/motion/v1/actions/77 失败: ConnectionError"})
    try:
        run_blocking(ch)
        raised = ""
    except SlamtecError as e:
        raised = str(e)
    good &= check("R10 轮询途中通信错误 → 异常抛出,抛之前先取消该动作",
                  "ConnectionError" in raised and ch.cancels == 1, raised)

    ch = RelocChassis(script=[RUN] * 500, current="ours")

    def abort(info):
        if info.get("state", {}).get("status") == 1:
            raise _Paused("人工暂停")
    try:
        run_blocking(ch, on_tick=abort)
        raised = ""
    except _Paused as e:
        raised = str(e)
    good &= check("R11 中途放弃(on_tick 抛异常,如协作 ⏸)→ 先取消该动作再把异常抛出去",
                  raised == "人工暂停" and ch.cancels == 1)

    ch = RelocChassis()
    ch.relocalize_err = "POST /api/core/motion/v1/actions HTTP 400"
    try:
        run_blocking(ch)
        raised = ""
    except SlamtecError as e:
        raised = str(e)
    good &= check("R12 下发就被拒收 → 直接抛出,没什么可取消的", "HTTP 400" in raised and ch.cancels == 0)

    out = run_blocking(RelocChassis(pose_shift=None))
    good &= check("R13 位姿没变化 / 算不出修正量 → ok 不受影响", out["ok"], out["reason"])

    UNHEALTHY = {"status": 4, "result": -1, "reason": "unhealthy"}
    ch = RelocChassis(finals=[UNHEALTHY, {"status": 4, "result": 0}])
    out = run_blocking(ch)
    ev = ch.events
    gap = (t for k, t in ev if k == "reset").__next__() if any(k == "reset" for k, _ in ev) else None
    t_reloc2 = [t for k, t in ev if k == "reloc"][1] if sum(1 for k, _ in ev if k == "reloc") > 1 else None
    good &= check("R14 先重置、等够窗口期延时、再发第二个动作(顺序与间隔都对)",
                  [k for k, _ in ev] == ["reloc", "reset", "reloc"]
                  and gap is not None and t_reloc2 - gap >= sc.RELOC_RESET_DELAY_S * 0.9
                  and t_reloc2 - gap < sc.RELOC_RESET_DELAY_S + 0.5,
                  f"{[k for k, _ in ev]} 间隔 {None if gap is None else round(t_reloc2 - gap, 3)}s")
    good &= check("R14 底盘报定位异常(unhealthy)拒了 → 重置定位状态 → 重试一次成功",
                  out["ok"] and out["reset_done"] and out["attempts"] == 2
                  and ch.resets == 1 and len(ch.calls) == 2
                  and ch.calls[0] == ch.calls[1] and ch.cancels == 0,
                  json.dumps({k: out.get(k) for k in ("ok", "attempts", "reset_done")}, ensure_ascii=False))
    ch = RelocChassis(finals=[UNHEALTHY, UNHEALTHY])
    out = run_blocking(ch)
    good &= check("R15 重试仍被拒 → 不成功、如实说明; 只重试一次(不无限重置)",
                  not out["ok"] and "unhealthy" in out["reason"] and "重试" in out["reason"]
                  and ch.resets == 1 and out["attempts"] == 2 and len(ch.calls) == 2, out["reason"])
    ch = RelocChassis(finals=[UNHEALTHY, {"status": 4, "result": 0}], reset_err="POST :reset 失败")
    out = run_blocking(ch)
    good &= check("R16 重置定位状态失败 → 不再重试, 如实报 unhealthy",
                  not out["ok"] and "unhealthy" in out["reason"] and "重试" not in out["reason"]
                  and ch.resets == 1 and len(ch.calls) == 1, out["reason"])
    ch = RelocChassis(final={"status": 4, "result": -1, "reason": "failed"})
    out = run_blocking(ch)
    good &= check("R17 别的失败原因不去动定位状态", not out["ok"] and ch.resets == 0
                  and out["attempts"] == 1 and not out["reset_done"], out["reason"])
    ch = RelocChassis(finals=[UNHEALTHY, {"status": 4, "result": 0}])
    ch.reset_localization_status = None          # 老的假件/客户端没有这个方法
    out = run_blocking(ch)
    good &= check("R18 客户端没有重置方法 → 不重试, 也不崩", not out["ok"] and out["attempts"] == 1,
                  out["reason"])
    ch = RelocChassis(final=RUN, finals=[UNHEALTHY], after="ours")   # 第一轮被拒, 重试那一轮一直挂着
    out = run_blocking(ch, timeout_s=0.1)
    good &= check("R20 重置后的重试延时落在真机实测的窗口内(0.1~0.7s 之间取值)",
                  0.15 <= _real_reset_delay() <= 0.6, _real_reset_delay())
    good &= check("R19 被拒 → 重置 → 重试那一轮又挂住 → 仍由超时兜底取消",
                  out["reset_done"] and out["timed_out"] and not out["ok"] and out["attempts"] == 2
                  and ch.cancels == 1, (out["reason"], out["attempts"]))
    return good


# ------------------------------------------------- E. app.py 接口与钩子
class FakeTour:
    def __init__(self, active=False, manual_ok=True, settings=None, route=None):
        self.active, self.chassis_manual_ok = active, manual_ok
        self.running = active
        self.settings, self.route = settings, route


class FakePatrol:
    def __init__(self, running):
        self.running = running

    def done(self):
        return not self.running


ZONE_STN = [{"name": "000", "x": 0.0, "y": 0.0, "yaw": 0.0},
            {"name": "001", "x": 2.99, "y": -1.81, "yaw": 3.12}]
ZONE_SET = {**tour_store.DEFAULTS["settings"], "reloc_station": "000"}
ZONE_CFG = {"stations": ZONE_STN, "settings": ZONE_SET}
ZONE_000 = {"x": -2.0, "y": -2.0, "width": 4.0, "height": 4.0}     # 000 站 ±2m


class NavChassis(RelocChassis):
    """在 RelocChassis 上加导航:move_to 建动作 100,结果按 nav_final。"""

    def __init__(self, nav_final=None, **kw):
        kw.setdefault("current", None)          # 导航结束时底盘空闲
        super().__init__(**kw)
        self.nav_final = nav_final or {"status": 4, "result": 0}
        self.nav_calls = []

    def move_to(self, x, y, yaw=None, precise=True, mode=0, ignore_dynamic=False, speed_ratio=None):
        self.nav_calls.append((x, y))
        return 100

    def get_system_parameter(self, _p):          # 到点减速会用到的系统参数读写
        return "1.2"

    def set_system_parameter(self, _p, _v):
        pass

    def get_action(self, aid):
        if aid == 100:
            return {"action_id": 100, "state": dict(self.nav_final)}
        return super().get_action(aid)


async def expect_http(coro, code):
    try:
        await coro
        return None
    except app.HTTPException as e:
        return e.status_code


async def post_reloc(rotate=False, timeout_s=20.0, area_half_m=2.0):
    return await app.chassis_relocalize(app.ChassisRelocalizeBody(
        rotate=rotate, timeout_s=timeout_s, area_half_m=area_half_m))


async def wait_bg():
    """等后台重定位任务(和等导航的任务)都跑完。"""
    for _ in range(3000):
        if not app._RELOC_TASKS and not app._RELOC_NAV_TASKS:
            await asyncio.sleep(0.05)
            return not app._RELOC_TASKS and not app._RELOC_NAV_TASKS
        await asyncio.sleep(0.01)
    return False


async def nav_case(nv, x=0.1, y=0.1, after=None):
    """发一次导航,等后台任务落定。after(): 下发后立刻执行(模拟"导航途中"发生的事)。"""
    app.STATE.chassis_obj = nv
    r = await app.chassis_move_to(app.ChassisMoveToBody(x=x, y=y, yaw=None))
    spawned = bool(app._RELOC_NAV_TASKS)
    if after:
        after()
    settled = await wait_bg()
    return r, spawned, settled


async def part_e_async():
    good = True
    st0, tour0, task0 = app.STATE.chassis_obj, app._TOUR, app.PATROL.get("task")
    lc0 = app.tour_store.load_config
    try:
        ch = RelocChassis()
        app.STATE.chassis_obj = None
        good &= check("E1 底盘未连接 → 409", await expect_http(post_reloc(), 409) == 409)

        app.STATE.chassis_obj = ch
        app._TOUR = FakeTour(active=True, manual_ok=False)
        good &= check("E2 协作进行中且双臂没收好 → 409 且不下发",
                      await expect_http(post_reloc(), 409) == 409 and not ch.calls)
        app._TOUR = tour0

        app.PATROL["task"] = FakePatrol(running=True)
        good &= check("E3 巡逻运行中 → 409 且不下发",
                      await expect_http(post_reloc(), 409) == 409 and not ch.calls)
        app.PATROL["task"] = task0

        app.RELOC.clear(); app.RELOC.update(running=True)
        good &= check("E4 已有一次重定位在进行 → 409 且不下发",
                      await expect_http(post_reloc(), 409) == 409 and not ch.calls)
        app.STATE.chassis_obj = NavChassis()
        r = await app.chassis_move_to(app.ChassisMoveToBody(x=0.1, y=0.1))     # 目标就在 000 的区域里
        good &= check("E4 这时也挂不上'导航到达重定位'钩子(别排队重复做)",
                      r["ok"] and not app._RELOC_NAV_TASKS, r)
        app.RELOC.update(running=False)

        busy = RelocChassis(current="other")
        app.STATE.chassis_obj = busy
        good &= check("E5 底盘有别的动作在跑 → 409 且不下发",
                      await expect_http(post_reloc(), 409) == 409 and not busy.calls)

        def dead_read():
            raise SlamtecError("GET :current 失败")
        dead = RelocChassis()
        dead.get_current_action = dead_read
        app.STATE.chassis_obj = dead
        good &= check("E5 读不到底盘当前动作(失联)→ 502", await expect_http(post_reloc(), 502) == 502)

        app.RELOC.clear(); app.RELOC.update(running=False, action_id=None)
        st = await app.chassis_relocalize_status()
        good &= check("E6 还没发起过: 状态接口说没在跑、没动作号",
                      st["running"] is False and st["action_id"] is None)
        app.RELOC.update(running=True, t0=time.time() - 3)
        st = await app.chassis_relocalize_status()
        good &= check("E6 进行中: 报已用秒数(供页面显示)", st["running"] is True and 2.9 < st["seconds"] < 5,
                      st["seconds"])

        ch = RelocChassis(script=[RUN, RUN])
        app.STATE.chassis_obj = ch
        app.RELOC.clear(); app.RELOC.update(running=False, action_id=None)
        r = await post_reloc(rotate=True, timeout_s=1, area_half_m=50)
        ran = await wait_bg()
        st = await app.chassis_relocalize_status()
        good &= check("E7 手动按钮: 下发即返回, 后台跑完; 旋转标志与钳位(超时≥5s, 范围≤30m)生效",
                      r.get("started") is True and r.get("rotate") is True
                      and ch.calls == [(True, 5000, {"x": -29.0, "y": -28.0,
                                                     "width": 60.0, "height": 60.0})]
                      and ran and st["running"] is False and st["ok"] is True
                      and st["source"] == "手动" and not app._RELOC_TASKS,
                      json.dumps({k: st.get(k) for k in ("ok", "source", "reason", "seconds")},
                                 ensure_ascii=False))

        ch = RelocChassis()
        app.STATE.chassis_obj = ch
        await app.chassis_relocalize(app.ChassisRelocalizeBody())      # 旧前端不带参数
        good &= check("E8 空请求体默认: 静止 + 20s + ±2m(下发给后台任务后参数无误)",
                      await wait_bg() and ch.calls == [(False, 20000, AREA_1_2)])

        ch = RelocChassis(script=[RUN] * 500, after="other")   # 下发时空闲, 之后被别的动作顶掉
        app.STATE.chassis_obj = ch
        await post_reloc(timeout_s=5)
        settled = await wait_bg()
        st = await app.chassis_relocalize_status()
        good &= check("E9 底盘做不成: 后台任务到点收尾, 不成功、不会一直'进行中'",
                      settled and st["running"] is False and st["ok"] is False
                      and not app._RELOC_TASKS, st.get("reason"))

        dead = RelocChassis()
        dead.relocalize_err = "POST /api/core/motion/v1/actions HTTP 400"
        app.STATE.chassis_obj = dead
        await post_reloc()
        await wait_bg()
        st = await app.chassis_relocalize_status()
        good &= check("E10 下发被固件拒收: 原因记进状态(页面看得到), 不留'进行中'",
                      st["running"] is False and st["ok"] is False and "HTTP 400" in st["reason"],
                      st["reason"])

        app.STATE.chassis_obj = RelocChassis()
        r = await app.chassis_loc_status()
        good &= check("E11 loc_status: 直查位姿 + 定位质量",
                      r == {"pose": {"x": 1.0, "y": 2.0, "yaw": 0.5, "z": 0.0}, "quality": 63}, r)

        # 协作到站注入(协作线程里同步调用)
        ch = RelocChassis()
        app.STATE.chassis_obj = ch
        out = app._tour_relocalize(2.99, -1.81, 2.0, 20)
        st = await app.chassis_relocalize_status()
        zone = ch.calls[0][2] if ch.calls else {}
        good &= check("E12 协作到站: 区域以站点坐标为中心、静止、来源标'协作到站'、结果同步给底盘页",
                      out["ok"] and len(ch.calls) == 1 and ch.calls[0][:2] == (False, 20000)
                      and {k: round(v, 6) for k, v in zone.items()}
                      == {"x": 0.99, "y": -3.81, "width": 4.0, "height": 4.0}
                      and st["source"] == "协作到站" and st["running"] is False and st["ok"] is True,
                      ch.calls)

        def pause_tick():
            raise _Paused("人工暂停")
        ch = RelocChassis(after="ours")          # 重定位动作正是底盘当前动作
        app.STATE.chassis_obj = ch
        try:
            app._tour_relocalize(2.99, -1.81, 2.0, 20, pause_tick)
            raised = ""
        except _Paused as e:
            raised = str(e)
        st = await app.chassis_relocalize_status()
        good &= check("E13 协作在重定位途中 ⏸: 异常原样抛给协作线程, 底盘页显示'随协作暂停取消', 动作被取消",
                      raised == "人工暂停" and st["running"] is False and st["ok"] is False
                      and "协作已暂停/终止" in st["reason"] and ch.cancels == 1, st["reason"])

        # 可信区域
        app._TOUR = FakeTour(active=True, settings=ZONE_SET, route=ZONE_STN)
        z = app.reloc_zone()
        good &= check("E14 可信区域(协作运行中用运行时路线): 站点坐标 + 角点矩形",
                      z == {"name": "000", "x0": 0.0, "y0": 0.0, "half_m": 2.0, "timeout_s": 20,
                            **ZONE_000}, z)
        good &= check("E14 命中判定: 框内算(含边界)、框外不算",
                      app._reloc_zone_hit(0.5, -1.9) is not None and app._reloc_zone_hit(-2.0, 2.0) is not None
                      and app._reloc_zone_hit(2.01, 0.0) is None and app._reloc_zone_hit(2.99, -1.81) is None)
        app._TOUR = FakeTour(active=True, settings={**ZONE_SET, "reloc_half_m": 0}, route=ZONE_STN)
        good &= check("E14 半边长 0(全图): 区域没有边框, 导航到达不触发",
                      app.reloc_zone()["width"] is None and app._reloc_zone_hit(0, 0) is None)
        app._TOUR = FakeTour(active=True, settings=ZONE_SET, route=ZONE_STN[1:])
        good &= check("E14 配置的站不在路线里 → None", app.reloc_zone() is None)
        app._TOUR = tour0                       # 协作没在跑 → 读保存的配置
        app.tour_store.load_config = lambda: ZONE_CFG
        good &= check("E14 协作没在跑: 用保存的配置里的站",
                      app.reloc_zone()["name"] == "000" and app._reloc_zone_hit(0.1, 0.1)["name"] == "000")
        app.tour_store.load_config = lambda: {**ZONE_CFG, "settings": tour_store.DEFAULTS["settings"]}
        good &= check("E14 没配置站名 → None(功能关闭)", app.reloc_zone() is None)
        app.tour_store.load_config = lambda: ZONE_CFG

        def boom():
            raise RuntimeError("配置文件坏了")
        app.tour_store.load_config = boom
        good &= check("E14 读配置出错 → 当作没配(不挡住地图/导航)",
                      app.reloc_zone() is None and app._reloc_zone_hit(0, 0) is None)
        app.tour_store.load_config = lambda: ZONE_CFG

        # 导航到达钩子
        nv = NavChassis()
        r, spawned, settled = await nav_case(nv)
        st = await app.chassis_relocalize_status()
        good &= check("E15 导航目标在可信区域里 → 导航成功到位后自动做一次重定位(区域以站点为中心)",
                      r.get("action_id") == 100 and spawned and settled and nv.calls == [(False, 20000, ZONE_000)]
                      and st["source"] == "到达 000" and st["ok"] is True,
                      (spawned, nv.calls, st.get("source")))
        nv = NavChassis()
        r, spawned, settled = await nav_case(nv, x=5.0, y=5.0)
        good &= check("E15 导航目标不在可信区域里 → 不挂到达钩子",
                      r.get("action_id") == 100 and not spawned and nv.calls == [])
        for nav_final, name in (({"status": 4, "result": -1, "reason": "CANNOT_REACH_TARGET"}, "没到位"),
                                ({"status": 4, "result": -2}, "被取消")):
            nv = NavChassis(nav_final=nav_final)
            _, spawned, settled = await nav_case(nv)
            good &= check(f"E15 导航{name} → 不重定位", spawned and settled and nv.calls == [], nv.calls)

        def takeover():                 # 导航还在路上时协作启动并接管了底盘
            app._TOUR = FakeTour(active=True)
        nv = NavChassis()
        try:
            _, spawned, settled = await nav_case(nv, after=takeover)
        finally:
            app._TOUR = tour0
        good &= check("E15 导航到位前协作已启动 → 不重定位(底盘归协作)", spawned and settled and nv.calls == [])

        def other_running():
            app.RELOC.update(running=True)
        nv = NavChassis()
        _, spawned, settled = await nav_case(nv, after=other_running)
        app.RELOC.update(running=False)
        good &= check("E15 到位时已有另一次重定位在进行 → 不重复做", spawned and settled and nv.calls == [])

        nv = NavChassis(current="other")        # 到位时用户已经接着发了别的动作
        _, spawned, settled = await nav_case(nv)
        good &= check("E15 到位时底盘已有新动作(用户接着发了别的)→ 不打断", spawned and settled and nv.calls == [])

        app.RELOC.clear(); app.RELOC.update(running=False, action_id=None)
        nv = NavChassis()
        nv.pose = {"x": 0.12, "y": 0.1, "yaw": 0.0, "z": 0.0}        # 已停在目标旁
        app.STATE.chassis_obj = nv
        r = await app.chassis_move_to(app.ChassisMoveToBody(x=0.1, y=0.1, slowdown=True,
                                                            slow_dist=0.5, slow_speed=0.2))
        settled = await wait_bg()
        good &= check("E15 开着到点减速的导航同样会触发", r.get("ok") is True and settled
                      and nv.calls == [(False, 20000, ZONE_000)], nv.calls)

        app.STATE.chassis_obj = None            # 前置检查会去读底盘, 这里只验警告文案

        # 互锁: 重定位进行中不许启动协作/巡逻
        app.RELOC.update(running=True)
        app._TOUR = FakeTour(active=False)
        try:
            a = await expect_http(app.tour_start(app.TourStartBody()), 409)
            b = await expect_http(app.chassis_patrol_start(app.ChassisPatrolBody(points=[])), 409)
        finally:
            app._TOUR = tour0
        good &= check("E16 重定位进行中: 启动协作 / 启动巡逻都被拒(409)", a == 409 and b == 409, (a, b))
        app.RELOC.clear(); app.RELOC.update(running=False, action_id=None)

        app.STATE.chassis_obj = SimpleNamespace(get_lines=lambda usage: [{"start": {"x": 0, "y": 0}}],
                                                get_rect_areas=lambda usage: [],
                                                get_pois=lambda: [])
        art = await app.chassis_artifacts()
        good &= check("E17 地图工件接口带上可信区域(底盘页地图上的橙框)", art["reloc_zone"] == {
            "name": "000", "x0": 0.0, "y0": 0.0, "half_m": 2.0, "timeout_s": 20, **ZONE_000}
            and art["tracks"] and art["pois"] == [], art.get("reloc_zone"))

        st001 = {"name": "001", "x": 2.99, "y": -1.81, "yaw": 3.12, "turn": True,
                 "work": True, "source": "poi"}
        base = {"stations": [st001], "poses": tour_store.DEFAULTS["poses"]}
        w1 = app._tour_precheck({**base, "settings": {**ZONE_SET}})["warnings"]
        w2 = app._tour_precheck({**base, "settings": tour_store.DEFAULTS["settings"]})["warnings"]
        good &= check("E18 启动前置检查: 配的重定位站不在路线里 → 给警告; 没配 → 不啰嗦",
                      any("到站重定位站「000」不在路线里" in w for w in w1)
                      and not any("到站重定位" in w for w in w2), w1)
    finally:
        app.STATE.chassis_obj, app._TOUR, app.PATROL["task"] = st0, tour0, task0
        app.tour_store.load_config = lc0
        app.RELOC.clear(); app.RELOC.update(running=False, action_id=None)
    return good


def part_e():
    return asyncio.run(part_e_async())


if __name__ == "__main__":
    ok = True
    for name, fn in (("A", part_a), ("B", part_b), ("P", part_p), ("R", part_r), ("E", part_e)):
        print(f"===== {name} =====")
        try:
            ok &= fn()
        except Exception:                                    # noqa: BLE001
            ok = False
            traceback.print_exc()
            print(f"[FAIL] {name} 段脚本异常")
    print("ALL PASS" if ok else "有失败用例")
    sys.exit(0 if ok else 1)
