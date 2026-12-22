#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""后端补丁(流水线「点位调试」,2026-12-22): flow_store.py 1 处 + app.py 的钩子与端点。
配套: flow_debug.py(新模块, 本补丁只引用它)、tests/debug_appjs_patch.py、
tests/debug_html_patch.py。flow.py 一行不改。
用法: /usr/bin/python3 tests/debug_backend_patch.py [web 根目录](缺省=本文件所在仓库)
每处锚点都断言命中次数;打过一次再打会直接拒绝(全部先在内存里改完再落盘)。

app.py 加了什么(都是小插入):
  import flow_debug; 挂整机状态快照来源(调试会话拿它判断整机挪没挪)
  _dbg_guard / _flow_record_pose 两个小帮手
  加路点/覆盖两个示教端点: 落盘前过 _flow_record_pose(调试带 Δ 就扣 Δ)
  ▶试跑: 带 Δ 的调试会话就绪时走平移后的关节
  流水线启动 / 协作里启动流水线: 调试动作在走就拒, 空闲会话先清掉
  急停连调试会话一起收尾; 会动臂的入口(点动/目标移动/对准/一步到位/协作)各加一行忙检查
  /api/flow/config 载荷带 debug 块; 新端点 /api/flow/debug/*(开始调试/到点 先确认底盘静止)"""
import sys
from pathlib import Path

ROOT = Path(sys.argv[1]) if len(sys.argv) > 1 else Path(__file__).resolve().parent.parent
assert (ROOT / "flow_debug.py").is_file(), "先放 flow_debug.py(本补丁引用它)"
assert "import flow_debug" not in (ROOT / "app.py").read_text(encoding="utf-8"), \
    "app.py 已经打过点位调试补丁"


def rep(s: str, old: str, new: str, n: int = 1) -> str:
    assert s.count(old) == n, f"锚点命中 {s.count(old)} 次(应 {n}): {old[:70]!r}"
    return s.replace(old, new)


# ------------------------------------------------------------ flow_store.py
fs = (ROOT / "flow_store.py").read_text(encoding="utf-8")
fs = rep(fs, '''    wp = {"joints_deg": [round(float(v), 3) for v in joints_deg],
          "end_pose": end_pose,
          "created": wps[index].get("created"),
          "updated": time.strftime("%Y-%m-%d %H:%M:%S")}
    wps[index] = wp
    save_config(cfg)
    return wp
''', '''    old = wps[index]
    wp = {"joints_deg": [round(float(v), 3) for v in joints_deg],
          "end_pose": end_pose,
          "created": old.get("created"),
          "updated": time.strftime("%Y-%m-%d %H:%M:%S")}
    # 覆盖只换位姿: 该点的 ●中点标记 / ⏱到点等待 原样带着(2026-12-22;
    # 此前新建 dict 没带上,覆盖一次就悄悄丢 —— 点位调试里覆盖会很频繁)
    for k in ("center", "wait_s"):
        if k in old:
            wp[k] = old[k]
    wps[index] = wp
    save_config(cfg)
    return wp
''')

# ------------------------------------------------------------------ app.py
a = (ROOT / "app.py").read_text(encoding="utf-8")

# import + 整机状态快照来源
a = rep(a, "import flow_runlog\nimport flow_store\nimport alert_center\n",
        "import flow_runlog\nimport flow_store\nimport flow_debug\nimport alert_center\n")
a = rep(a, 'alert_center.ALERTS.register_resumer("flow", _FLOW._resume_from_alert)\n',
        'alert_center.ALERTS.register_resumer("flow", _FLOW._resume_from_alert)\n'
        '# 点位调试(2026-12-22)锁存的启动 Δ 只在整机不动时成立: 调试会话拿这份 1Hz 的\n'
        '# 整机状态快照(底盘位姿/升降/腰)比对,底盘开走或升降动了就让会话失效\n'
        'flow_debug.set_body_state_source(\n'
        '    lambda: STATE.status_poller.snapshot() if STATE.status_poller else None)\n')

# 急停
a = rep(a, '''    if _TEST_PLAY.get("runner") is not None:
        _TEST_PLAY["runner"].abort_event.set()
    if STATE.robot:
        await _call(STATE.robot.arm_stop_all)
''', '''    if _TEST_PLAY.get("runner") is not None:
        _TEST_PLAY["runner"].abort_event.set()
    flow_debug.abort_all()                 # 点位调试的定标/到点线程同样收尾
    if STATE.robot:
        await _call(STATE.robot.arm_stop_all)
''')

# 会动臂的入口: 各加一行忙检查
a = rep(a, '''    arm = _normalize_arm(body.arm)
    if not 0 <= body.joint <= 6:
''', '''    arm = _normalize_arm(body.arm)
    _dbg_guard(arm)
    if not 0 <= body.joint <= 6:
''')
a = rep(a, '''        raise _err("frame 必须是 base/tool")
    deltas = {"x": 0.0, "y": 0.0, "z": 0.0}
''', '''        raise _err("frame 必须是 base/tool")
    _dbg_guard(arm_n)
    deltas = {"x": 0.0, "y": 0.0, "z": 0.0}
''')
a = rep(a, '''        raise _err("frame 必须是 base/tool")
    q = _q_deg(arm_n)
''', '''        raise _err("frame 必须是 base/tool")
    _dbg_guard(arm_n)
    q = _q_deg(arm_n)
''')
a = rep(a, '''        raise _err("pos 和 rpy 必须是 3 元数组")
    cur = _end_pose(arm_n)
''', '''        raise _err("pos 和 rpy 必须是 3 元数组")
    _dbg_guard(arm_n)
    cur = _end_pose(arm_n)
''')
a = rep(a, '        raise _err("双臂流水线运行中,请先停流水线", 409)\n',
        '        raise _err("双臂流水线运行中,请先停流水线", 409)\n    _dbg_guard()\n',
        n=3)

# 两个小帮手
a = rep(a, '''    _tour_guard()      # 协作运行中(含站与站之间): 流水线归协作管,不许手动示教/试跑
''', '''    _tour_guard()      # 协作运行中(含站与站之间): 流水线归协作管,不许手动示教/试跑


def _dbg_guard(arm: str | None = None):
    """点位调试的定标/到点还在走 -> 409(会动臂的入口都过这一道;调试会话
    自己的「停」不走这里)。arm=None 看两条臂。"""
    try:
        flow_debug.check_idle(arm)
    except flow_debug.DebugBusy as e:
        raise _err(str(e), 409) from None


def _flow_record_pose(arm: str, q, pos, quat):
    """示教端点落盘前: 点位调试带 Δ 时把当前位姿换回示教系(没调试=原样)。
    返回 (关节, 末端位姿, 说明);回程校验不过 400,调试动作执行中 409。"""
    try:
        return flow_debug.adapt_record(arm, q, {
            "position": [float(v) for v in pos],
            "orientation": [float(v) for v in quat]})
    except flow_debug.DebugBusy as e:
        raise _err(str(e), 409) from None
    except ValueError as e:
        raise _err(str(e), 400) from None
''')

# 配置载荷带 debug 块
a = rep(a, '''        "flows": {"active": flow_store.active_flow(),
                  "list": flow_store.list_flows()},
    }
''', '''        "flows": {"active": flow_store.active_flow(),
                  "list": flow_store.list_flows()},
        # 点位调试状态(各臂会话/哪些臂启动流水线会做 PBVS);界面据此出路点行的「到这」
        "debug": flow_debug.brief(cfg),
    }
''')

# 加路点 / 覆盖: 落盘前扣 Δ
a = rep(a, '''    try:
        wp = flow_store.record_waypoint(arm, body.action, q,
                                        {"position": [float(v) for v in pos],
                                         "orientation": [float(v)
                                                         for v in quat]},
                                        bin=b, low=low)
''', '''    q, pose, dbg = _flow_record_pose(arm, q, pos, quat)
    try:
        wp = flow_store.record_waypoint(arm, body.action, q, pose,
                                        bin=b, low=low)
''')
a = rep(a, '''    return {"ok": True, "waypoint": wp, "bin": b, "low": low, "count": count}
''', '''    return {"ok": True, "waypoint": wp, "bin": b, "low": low, "count": count,
            "debug": dbg}
''')
a = rep(a, '''    try:
        wp = flow_store.overwrite_waypoint(
            arm, body.action, body.index, q,
            {"position": [float(v) for v in pos],
             "orientation": [float(v) for v in quat]},
            bin=b, low=low)
    except ValueError as e:
        raise _err(str(e), 400)
    return {"ok": True, "waypoint": wp}
''', '''    q, pose, dbg = _flow_record_pose(arm, q, pos, quat)
    try:
        wp = flow_store.overwrite_waypoint(
            arm, body.action, body.index, q, pose, bin=b, low=low)
    except ValueError as e:
        raise _err(str(e), 400)
    return {"ok": True, "waypoint": wp, "debug": dbg}
''')

# ▶试跑带 Δ
a = rep(a, '''        arm = _flow_arm(body.arm)
        runner = FlowRunner()''', '''        arm = _flow_arm(body.arm)
        _dbg_guard(arm)
        runner = FlowRunner()''')
a = rep(a, '''        loop = ArmLoop(runner, arm)
''', '''        loop = ArmLoop(runner, arm)
        # 点位调试带 Δ 时: 这次试跑走平移后的关节(其余不变)
        dbg_shift = flow_debug.inject_shift(arm, loop)
''')
a = rep(a, '''            "low": low}
''', '''            "low": low, "debug_shift": dbg_shift}
''')

# ⚡回观察位并测 / 并修正
a = rep(a, '''    try:
        return await _call(goto_align_ref, robot, _FLOW.cameras,
''', '''    _dbg_guard(arm)
    try:
        return await _call(goto_align_ref, robot, _FLOW.cameras,
''')
a = rep(a, '''    try:
        return await _call(fix_align_gate, robot, _FLOW, arm, which)
''', '''    _dbg_guard(arm)
    try:
        return await _call(fix_align_gate, robot, _FLOW, arm, which)
''')

# 流水线启动
a = rep(a, '''    _tour_guard_active()         # 协作期间流水线归协作管(运行/暂停都不许手动起)
''', '''    _tour_guard_active()         # 协作期间流水线归协作管(运行/暂停都不许手动起)
    _dbg_guard()                 # 点位调试的定标/到点还在走: 不许启动
    flow_debug.exit_all("流水线启动")   # 空闲的调试会话随之结束(流水线会重新定标)
''')

# 新端点
a = rep(a, '''@app.get("/api/flow/status")
def flow_status():
''', '''# ── 点位调试(2026-12-22): 逐点停到含启动 Δ 的实跑位置 → 微调 → 扣 Δ 记录 ──
# 逻辑都在 flow_debug.py;这里的端点只做前置检查与错误码转换。
class FlowDbgStartBody(FlowArmBody):
    # None=按方案配置(这一臂启动流水线时会做启动 PBVS 就带);
    # False=不开 PBVS: 臂不动、Δ=0,到点/覆盖都是原示教点(第一次录位置用)
    pbvs: Optional[bool] = None


class FlowDbgGotoBody(FlowWpDelBody):
    pass            # arm / action / bin / low / index: 与「覆盖」同一套字段


def _dbg_call(fn, *args):
    try:
        return fn(*args)
    except flow_debug.DebugBusy as e:
        raise _err(str(e), 409) from None
    except ValueError as e:
        raise _err(str(e), 400) from None


def _dbg_chassis_idle():
    """底盘有动作正在进行就不许做点位调试: 定标锁存的 Δ 只在整机静止时成立,
    行驶中动臂也不安全(与协作启动的前置检查同一判据)。底盘没连接=不查。"""
    ch = STATE.chassis_obj
    if ch is None:
        return
    try:
        cur = ch.get_current_action()
    except SlamtecError as e:
        raise _err(f"底盘无响应,无法确认整机是否静止: {e}", 409) from None
    if cur:
        raise _err("底盘有动作正在进行,先取消(点位调试要求整机静止)", 409)


@app.post("/api/flow/debug/start")
def flow_debug_start(body: FlowDbgStartBody):
    """开始(或重新开始)该臂的点位调试。带 PBVS: 臂回观察位按流水线同一段
    代码做启动定标(约十秒,臂会动),之后「到这」停在含 Δ 的实跑位置、
    「覆盖」自动扣掉 Δ 再存;不开 PBVS: 臂不动、Δ=0。定标在后台,立即返回。"""
    _flow_guard_moving()
    _tour_guard_active()
    th = _TEST_PLAY.get("thread")
    if th is not None and th.is_alive():
        raise _err("试跑执行中,先停止", 409)
    if _PICK_JOB is not None and not _PICK_JOB._done:
        raise _err("一步到位任务运行中,先停止", 409)
    arm = _flow_arm(body.arm)
    _dbg_chassis_idle()
    return _dbg_call(flow_debug.start, arm, _pick_robot(), _FLOW, body.pbvs)


@app.post("/api/flow/debug/goto")
def flow_debug_goto(body: FlowDbgGotoBody):
    """「到这」: 走到该路点含 Δ 的实跑位置并停住(臂在上一点就只走这一段,
    否则从点 1 顺走;不触发真空、不做到点等待)。运动在后台,立即返回。"""
    _flow_guard_moving()
    arm = _flow_arm(body.arm)
    _dbg_chassis_idle()
    low = _flow_low(arm, body.action, body.low, body.level)
    return _dbg_call(flow_debug.goto, arm, body.action,
                     _flow_bin(body.bin), low, body.index)


@app.post("/api/flow/debug/stop")
def flow_debug_stop(body: FlowArmBody):
    """软停调试动作: 走完当前这一段就停(会话保留)。"""
    return flow_debug.stop(_flow_arm(body.arm))


@app.post("/api/flow/debug/exit")
def flow_debug_exit(body: FlowArmBody):
    """结束该臂的点位调试(正在走的动作请求软停;锁存的 Δ 作废)。"""
    return flow_debug.exit(_flow_arm(body.arm))


@app.post("/api/flow/debug/adopt")
def flow_debug_adopt(body: FlowArmBody):
    """左臂沿用右臂调试会话定标出的 Δ(方案里勾了『左臂沿用右臂启动误差』
    且右臂已带 PBVS 进调试时用;臂不动)。"""
    return _dbg_call(flow_debug.adopt, _flow_arm(body.arm))


@app.get("/api/flow/debug/status")
def flow_debug_status():
    """各臂调试会话状态(界面 1Hz 轮询): Δ、每行路点的实跑位置、
    臂当前位与到目标点的偏差。"""
    return flow_debug.brief()


@app.get("/api/flow/status")
def flow_status():
''')

# 协作: 前置检查 / 姿态试走 / 运行线程里启动流水线
a = rep(a, '''            missing.append("单动作试跑正在进行,先停止")
''', '''            missing.append("单动作试跑正在进行,先停止")
        try:
            flow_debug.check_idle()
        except flow_debug.DebugBusy as e:
            missing.append(str(e))
''')
a = rep(a, '''        raise _err("单动作试跑正在进行,先停止", 409)
    if not STATE.robot:
        raise _err("机器人未连接", 409)
    try:
        which, arm = tour_store.which_arm(body.which, body.arm)
''', '''        raise _err("单动作试跑正在进行,先停止", 409)
    _dbg_guard()
    if not STATE.robot:
        raise _err("机器人未连接", 409)
    try:
        which, arm = tour_store.which_arm(body.which, body.arm)
''')
a = rep(a, '''        raise RuntimeError("每站流水线轮次为 0(只到位不跑流水线),不应启动流水线")
''', '''        raise RuntimeError("每站流水线轮次为 0(只到位不跑流水线),不应启动流水线")
    # 点位调试: 定标/到点还在走就不启动;空闲的调试会话随之结束(与 flow_start 同款)
    try:
        flow_debug.check_idle()
    except flow_debug.DebugBusy as e:
        raise RuntimeError(str(e)) from None
    flow_debug.exit_all("流水线启动")
''')

(ROOT / "flow_store.py").write_text(fs, encoding="utf-8")
(ROOT / "app.py").write_text(a, encoding="utf-8")
print(f"written: flow_store.py(1 处) + app.py({a.count('flow_debug.') + a.count('_dbg_guard')} 处引用) @ {ROOT}")
