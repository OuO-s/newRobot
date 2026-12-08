#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""底盘 + 流水线协作编排器(2026-12-01)。

一条守护线程(tour-run)按顺序执行:
    出发姿态(=离开姿态;两臂已在位则跳过;先收臂 → 再查升降在顶)
    ┌ 每圈、对路线里的每一站 ───────────────────────────────────────────┐
    │ 行驶(已在容差内跳过;每次行驶前自检两臂在离开姿态,不在先收臂)      │
    │   → [重定位](12-02 加;仅 settings.reloc_station 那一站:静止重定位, │
    │     可信区域以该站坐标为中心;车不动;没做成 → 暂停,可重试/跳过)   │
    │   → 到位校验(导航成功 且 实测位置/朝向在容差内)                    │
    │   → 不跑流水线的站(如 0 号点)→ 下一站                             │
    │   → 到位姿态(双臂) → 流水线(激活方案,每站 N 轮,跑到结束)          │
    │   → 离开姿态(双臂;先收臂 → 再查升降在顶)                          │
    └──────────────────────────────────────────────────────────────────┘
    回到起点站 → done

设计要点(都是安全相关的硬约束,改动前先想清楚):
  • 到位判定从严。Slamware action "结束"≠"到位"(precise 到点的固件可接受
    范围本身就有 0.1~0.18m;沿轨遇障还会半途报 done)。这里要求
    status==4 且 result==0,再直读位姿比对目标;偏差自动重走,仍超差就暂停。
  • 行驶前臂必已收好。_ensure_stowed() 在每次行驶前比对两臂与离开姿态,
    不在位(含暂停期间被人工挪过)就先走一遍离开姿态,失败则绝不行驶。
  • 流水线"被手停"≠"本站干完"。结果分类看 FlowRunner 自己收尾用的三个量:
    status().failed / rounds.done / running —— done≥N 才算完成,否则一律
    暂停,不会前往下一站。本模块不修改 flow.py。
  • 任何一步失败/人工⏸ 都进 paused(不离开、臂保持原位),按步骤给出有限
    的恢复动作;离开姿态失败只有 重试/终止。
  • 所有硬件调用都发生在运行线程里;控制方法只置标志。唯一的例外是
    shutdown() 在运行线程 3s 内没停稳时直接取消底盘动作(进程要退了)。

依赖全部经 TourDeps 注入(app.py 负责组装),离线测试用假件即可跑全流程。
日志: logs/chassis_tour/tour_*.csv(每步一行 + 暂停/恢复事件)。
"""
from __future__ import annotations

import contextlib
import copy
import csv
import math
import threading
import time
from collections import deque
from dataclasses import dataclass
from pathlib import Path
from typing import Callable

import speed_store
from slamtec_client import SlamtecError

ARMS = ("armleft", "armright")
ARM_CN = {"armleft": "左臂", "armright": "右臂"}
WHICH_CN = {"arrive": "到位姿态", "leave": "离开姿态"}
ORDER_CN = {"both": "同时走", "left_first": "先左后右", "right_first": "先右后左"}

# 步骤(也是界面步进条的顺序)
STEPS = ("depart_pose", "drive", "relocalize", "arrive_check", "arrive_pose", "flow",
         "leave_pose")
STEP_CN = {"depart_pose": "出发姿态", "drive": "行驶", "relocalize": "重定位",
           "arrive_check": "到位校验", "arrive_pose": "到位姿态", "flow": "流水线",
           "leave_pose": "离开姿态"}

# 恢复动作
ACTIONS = ("retry", "retry_leg", "force_continue", "skip_station",
           "skip_pose", "skip_reloc", "rerun_flow", "terminate")
ACTIONS_CN = {"retry": "重试本步", "retry_leg": "重新前往本站",
              "force_continue": "忽略偏差继续", "skip_station": "跳过本站",
              "skip_pose": "跳过姿态直接跑流水线",
              "skip_reloc": "跳过重定位继续",
              "rerun_flow": "重跑本站流水线", "terminate": "终止协作"}
# 各步暂停时允许的动作
ACT_POSE = ("retry", "terminate")
ACT_DRIVE = ("retry_leg", "skip_station", "terminate")
ACT_RELOC = ("retry", "skip_reloc", "terminate")
ACT_ARRIVE = ("force_continue", "retry_leg", "terminate")
ACT_ARRIVE_POSE = ("retry", "skip_pose", "terminate")
ACT_FLOW = ("rerun_flow", "skip_station", "terminate")

CSV_COLS = ["时间", "圈", "序号", "点位", "阶段", "开始", "结束", "耗时s", "结果", "备注"]

# 暂停在这些步时臂已收好、正等着行驶: 允许人工挪底盘、不许动臂
STOWED_STEPS = ("drive", "relocalize", "arrive_check")

_FLOW_JOIN_S = 240.0        # 等流水线臂线程退出的上限(单段 60s×补走 + 余量)
# 轮询/稳定等待(模块常量只为离线测试能调小;现场用默认值)
POLL_S = 0.5                # 行驶 action 轮询周期
FLOW_POLL_S = 1.0           # 流水线状态轮询周期
SETTLE_S = 0.3              # 臂到位后、读关节前的稳定时间


class TourError(RuntimeError):
    """协作步骤失败。code 供日志/界面分型:
    failed 导航失败 / aborted 被取消 / timeout 超时 / lost 底盘失联 /
    preempted 被其他动作抢占 / arrive_offset 到位偏差 /
    arm_pos 臂不到位 / arm_stuck 臂调用卡住 / arm_read 关节读数异常 /
    flow_start 启动失败 / flow_fault 异常停线 / flow_stopped 未跑满就被停 /
    lift_not_top 升降未回顶 / lift_status 升降状态未知。"""

    def __init__(self, msg: str, code: str = "fail"):
        super().__init__(msg)
        self.code = code


class _Paused(Exception):
    """运行线程内部: 收到暂停请求(在当前步的安全点抛出)。"""


class _Stop(Exception):
    """运行线程内部: 收到终止/急停。"""


# ===========================================================================
# 纯函数助手
# ===========================================================================
def wrap_yaw(a: float) -> float:
    """角度归一化到 (-π, π]。"""
    return (a + math.pi) % (2.0 * math.pi) - math.pi


def parse_action(a) -> tuple:
    """Slamware action 查询结果 → (status, result, reason)。
    兼容 {state:{status,result,reason}} 与扁平 {status,result,reason};
    值可能是数字枚举,也可能是不区分大小写的英文串。"""
    if not isinstance(a, dict):
        return None, None, ""
    st = a.get("state")
    if not isinstance(st, dict):
        st = a
    return st.get("status"), st.get("result"), str(st.get("reason") or "")


_RUN_WORDS = ("run", "work", "wait", "new", "start", "pend", "paus", "busy")
_END_WORDS = ("done", "finish", "complete", "fail", "abort", "cancel",
              "error", "success", "stop")


def _status_done(s):
    """True=已结束 False=进行中 None=看不懂(交给位姿校验兜底)。"""
    if s is None or isinstance(s, bool):
        return None
    if isinstance(s, (int, float)):
        return s >= 4                       # 0 新建 / 1 执行 / 3 暂停 / 4 结束
    if isinstance(s, str):
        low = s.lower()
        if any(k in low for k in _RUN_WORDS):
            return False
        if any(k in low for k in _END_WORDS):
            return True
    return None


def _result_ok(r) -> bool:
    """结束态下 result 是否算成功。0 / 缺省 / success 都放行到"位姿校验"
    —— 到没到位由 check_arrival 说了算;失败/被取消才算失败。"""
    if r is None:
        return True
    if isinstance(r, bool):
        return not r
    if isinstance(r, (int, float)):
        return r == 0
    low = str(r).lower()
    return not any(k in low for k in ("fail", "abort", "cancel", "error", "time"))


def _result_code(r) -> str:
    low = str(r).lower()
    if "abort" in low or "cancel" in low or r == -2:
        return "aborted"
    return "failed"


def _joint_err(q, target) -> float:
    return max(abs(a - b) for a, b in zip(q, target))


def read_joints(robot, arm: str) -> list:
    """读某臂 7 关节(度): 先走相机桥的关节缓存(快),没有再阻塞读 :8000。"""
    q = None
    try:
        q = robot.get_joint_angles_fast(arm)
    except Exception:                                      # noqa: BLE001
        q = None
    if not q:
        data = robot.get_joint_angles()            # 可能抛 RobotError(臂下电等)
        q = data.get(arm) if isinstance(data, dict) else None
    try:
        q = [float(v) for v in (q or [])]
    except (TypeError, ValueError):
        q = []
    if len(q) != 7 or not all(math.isfinite(v) for v in q):
        raise TourError(f"{ARM_CN[arm]}关节读数异常({q})", "arm_read")
    return q


def move_arm_to(robot, arm: str, target, *, tol_deg: float = 1.5,
                timeout_s: float = 60.0, speed=None) -> dict:
    """把一条臂摆到目标关节位并验证到位。
    与流水线 ArmLoop._traj 同一套写法: 发 [目标] → 0.3s 后读数 → 超差则补走,
    补走发 [当前关节, 目标](厂商会吞掉与上一条相同的轨迹)。
    返回 {ok, skipped, err_deg, seconds};不到位抛 TourError(arm_pos)。"""
    t0 = time.time()
    target = [float(v) for v in target]
    cur = read_joints(robot, arm)
    err = _joint_err(cur, target)
    if err <= tol_deg:
        return {"ok": True, "skipped": True, "err_deg": round(err, 2),
                "seconds": 0.0}
    done = False
    for attempt in range(2):
        send = [list(target)]
        if attempt:
            send = [read_joints(robot, arm), list(target)]
        robot.move_robotarm_traj(arm, send, 1, float(timeout_s), speed)
        time.sleep(SETTLE_S)
        err = _joint_err(read_joints(robot, arm), target)
        if err <= tol_deg:
            done = True
            break
    if not done:
        raise TourError(f"{ARM_CN[arm]}到位验证失败(关节差 {err:.1f}° > "
                        f"{tol_deg:g}°,补走后仍超差)", "arm_pos")
    return {"ok": True, "skipped": False, "err_deg": round(err, 2),
            "seconds": round(time.time() - t0, 1)}


def move_arms(robot, targets: dict, order: str = "both", *,
              tol_deg: float = 1.5, timeout_s: float = 60.0,
              speed_of=None, on_phase=None, bail=None,
              join_margin: float = 15.0) -> dict:
    """把若干臂摆到各自关节位。
    order: both = 每臂一线程同时走; left_first / right_first = 顺序走,
           前者失败后者不动。
    on_phase(arm, phase, info): phase = moving / ok / failed / stuck。
    bail(): 返回 True 时不再等臂线程(终止/急停),interrupted=True。
    厂商 move_robotarm_traj 是阻塞调用、拦不住 —— 线程卡住按 stuck 标记;
    join 上限 = 2×timeout + 30(厂商读超时)+ join_margin。
    返回 {ok, results{arm:{…}}, stuck, interrupted};不在这里抛错。"""
    spd = speed_of or speed_store.get_speed
    res: dict = {}

    def _one(arm: str):
        if on_phase:
            on_phase(arm, "moving")
        try:
            r = move_arm_to(robot, arm, targets[arm], tol_deg=tol_deg,
                            timeout_s=timeout_s, speed=spd(arm))
            r["ok"] = True
        except TourError as e:
            r = {"ok": False, "error": str(e)}
        except Exception as e:                              # noqa: BLE001
            r = {"ok": False,
                 "error": f"{ARM_CN[arm]}运动异常({type(e).__name__}: {e})"}
        res[arm] = r
        if on_phase:
            on_phase(arm, "ok" if r["ok"] else "failed", r)

    stuck = interrupted = False
    if order in ("left_first", "right_first"):
        for arm in (ARMS if order == "left_first" else ARMS[::-1]):
            if arm not in targets:
                continue
            _one(arm)
            if not res[arm]["ok"]:
                break                       # 前者失败,后者不动
    else:
        ths = []
        for arm in ARMS:
            if arm not in targets:
                continue
            th = threading.Thread(target=_one, args=(arm,),
                                  name=f"tour-arm-{arm}", daemon=True)
            th.start()
            ths.append((arm, th))
        deadline = time.time() + 2.0 * float(timeout_s) + 30.0 + join_margin
        while any(th.is_alive() for _, th in ths):
            if bail is not None and bail():
                interrupted = True
                break
            for _, th in ths:
                th.join(0.1)
            if time.time() > deadline:
                break
        for arm, th in ths:
            if th.is_alive():
                stuck = True
                res[arm] = {"ok": False, "stuck": True,
                            "error": f"{ARM_CN[arm]}运动调用卡住未返回"}
                if on_phase:
                    on_phase(arm, "stuck", res[arm])
    bad = [a for a in targets if not (res.get(a) or {}).get("ok")]
    return {"ok": not bad and not interrupted, "results": res,
            "stuck": stuck, "interrupted": interrupted}


def _cancel(ch):
    try:
        ch.cancel_action()
    except SlamtecError:
        pass


SPEED_PARAM = "base.max_moving_speed"
# 全局压速锁:base.max_moving_speed 是整机参数,同一时刻只允许一个压速者。
# 巡逻/单次导航(app.py 的 asyncio 锁)是另一个锁 —— 两边互斥靠下面 tick 里的让位。
_SLOW_LOCK = threading.Lock()


def _speed_get(ch) -> float:
    return float(ch.get_system_parameter(SPEED_PARAM))


def _speed_set(ch, v: float) -> None:
    ch.set_system_parameter(SPEED_PARAM, str(v))


@contextlib.contextmanager
def slowdown(ch, stn: dict, dist: float | None, speed: float):
    """到点减速上下文:yield 出压速器(调 .tick();不可用时为 None);离站 < dist 时
    tick() 把全局速度压到 speed,退出 with(任何 return/raise)一律恢复原值并放锁。

    抢不到 _SLOW_LOCK(上一段没放干净/本模块别的线程在压)或读不到原速度 →
    yield None,本段不压速按原速走。压速写入失败抛 TourError(slow_fail):不静默
    换成全速冲过站。
    """
    if dist is None:
        yield None
        return
    if not _SLOW_LOCK.acquire(blocking=False):
        yield None
        return
    sd = _Slowdown(ch, (float(stn["x"]), float(stn["y"])), dist, speed)
    try:
        sd.orig = _speed_get(ch)
    except SlamtecError:
        _SLOW_LOCK.release()
        yield None
        return
    try:
        yield sd
    finally:
        try:
            if sd.slowed:
                _speed_set(ch, sd.orig)
        except SlamtecError:
            pass                      # 底盘失联恢复不了:速度停在末段值,重启底盘复位
        finally:
            _SLOW_LOCK.release()


class _Slowdown:
    def __init__(self, ch, target: tuple, dist: float, speed: float):
        self.ch, self.target = ch, target
        self.dist = max(0.05, float(dist))
        self.speed = max(0.05, float(speed))
        self.orig: float | None = None
        self.slowed = False

    def tick(self) -> None:
        """每个轮询点调用;进圈压速一次。"""
        if self.slowed or self.orig is None:
            return
        p = self.ch.get_pose()
        if math.hypot(p["x"] - self.target[0], p["y"] - self.target[1]) >= self.dist:
            return
        self.slowed = True            # 先置位:写入半成功(车收到了但回包错)也要恢复
        _speed_set(self.ch, self.speed)


def drive_leg(ch, stn: dict, *, nav_mode: int = 0, speed_ratio=None,
              leg_timeout_s: float = 300.0, abort=None, poll_s: float | None = None,
              lost_limit: int = 5, slow_dist: float | None = None,
              slow_speed: float = 0.2) -> dict:
    """导航到一站并等 action 结束(严格版,不像巡逻那样把"报错"当到达)。
    要求 status==4 且 result==0;查不到动作(404)时看底盘当前动作 —— 空闲则
    交给随后的位姿校验裁定,在跑别的动作则算被抢占;其余通信错误连续
    lost_limit 次判"底盘失联"。超时取消导航。
    slow_dist 非 None = 到点减速(见 slowdown());此时轮询加密到 0.1s(1.2m/s 下
    0.5s 一轮会冲过 0.6m 才反应)。压速锁被占则本段不压速,照常返回。
    返回 {action_id, result, reason, seconds[, slowed]};失败抛 TourError。
    abort(): 每个轮询点调用,可抛 _Paused/_Stop(先取消导航再往上抛)。"""
    if abort:
        abort()
    if poll_s is None:
        poll_s = POLL_S
    mode = int(nav_mode or 0)
    ign = mode == 3                        # 3 = 沿轨(严格) + 忽略动态障碍
    yaw = (float(stn["yaw"])
           if stn.get("turn") and stn.get("yaw") is not None else None)
    try:
        aid = ch.move_to(float(stn["x"]), float(stn["y"]), yaw, True,
                         1 if ign else mode, ign, speed_ratio)
    except SlamtecError as e:
        raise TourError(f"导航下发失败: {e}", "failed") from e
    t0 = time.time()
    errs = unknown = 0

    def _done(result: str, reason: str = "", slowed: bool = False) -> dict:
        out = {"action_id": aid, "result": result, "reason": reason,
               "seconds": round(time.time() - t0, 1)}
        if slowed:
            out["slowed"] = True
        return out

    with slowdown(ch, stn, slow_dist, slow_speed) as sd:
      slowed = False
      try:
        while True:
            if abort:
                abort()
            if time.time() - t0 > leg_timeout_s:
                _cancel(ch)
                raise TourError(f"行驶超时({leg_timeout_s:.0f}s),已取消导航",
                                "timeout")
            if sd is not None:
                try:
                    sd.tick()
                except SlamtecError as e:
                    _cancel(ch)
                    raise TourError(f"到点减速压速失败({e})", "slow_fail") from e
                slowed = sd.slowed
            time.sleep(0.1 if sd is not None else poll_s)
            try:
                a = ch.get_action(aid)
            except SlamtecError as e:
                if "HTTP 404" in str(e):
                    try:
                        cur = ch.get_current_action()
                    except SlamtecError as e2:
                        errs += 1
                        if errs >= lost_limit:
                            _cancel(ch)
                            raise TourError(f"底盘失联: {e2}", "lost") from e2
                        continue
                    if cur is None:
                        return _done("unknown", slowed=slowed)     # 已空闲: 交给位姿校验
                    if isinstance(cur, dict) and cur.get("action_id") == aid:
                        continue                     # :current 还报它在跑
                    # 别的动作在跑: 那不是本协作发的,不替别人取消
                    raise TourError("行驶被其他底盘动作抢占", "preempted")
                errs += 1
                if errs >= lost_limit:
                    _cancel(ch)
                    raise TourError(f"底盘失联(连续 {errs} 次查询失败: {e})",
                                    "lost") from e
                continue
            errs = 0
            status, result, reason = parse_action(a)
            done = _status_done(status)
            if done is False:
                continue
            if done is None:
                unknown += 1
                if unknown >= lost_limit:
                    return _done("unknown", slowed=slowed)         # 状态形状看不懂,不盲等
                continue
            if _result_ok(result):
                return _done("ok", reason, slowed)
            raise TourError(
                f"导航{'被取消' if _result_code(result) == 'aborted' else '失败'}"
                f"{('(' + reason + ')') if reason else ''}", _result_code(result))
      except (_Paused, _Stop):
        _cancel(ch)
        raise


def check_arrival(ch, stn: dict, tol_m: float, tol_deg: float) -> dict:
    """直读底盘位姿,比对目标站。返回 {ok, dist_m, yaw_err_deg|None}。"""
    try:
        p = ch.get_pose()
    except SlamtecError as e:
        raise TourError(f"读不到底盘位姿: {e}", "pose_fail") from e
    try:
        px, py = float(p["x"]), float(p["y"])
        pyaw = float(p.get("yaw") or 0.0)
    except (TypeError, KeyError, ValueError):
        raise TourError(f"底盘位姿数据异常: {p}", "pose_fail") from None
    dist = math.hypot(px - float(stn["x"]), py - float(stn["y"]))
    yaw_err = None
    if stn.get("turn") and stn.get("yaw") is not None:
        yaw_err = abs(math.degrees(wrap_yaw(pyaw - float(stn["yaw"]))))
    ok = dist <= tol_m and (yaw_err is None or yaw_err <= tol_deg)
    return {"ok": ok, "dist_m": dist, "yaw_err_deg": yaw_err}


def _fmt_arrival(info: dict, tol_m: float, tol_deg: float) -> str:
    s = f"位置偏差 {info['dist_m'] * 100:.1f}cm(容差 {tol_m * 100:.0f}cm)"
    if info.get("yaw_err_deg") is not None:
        s += f", 朝向差 {info['yaw_err_deg']:.1f}°(容差 {tol_deg:g}°)"
    return s


# ===========================================================================
# 编排器
# ===========================================================================
@dataclass
class TourDeps:
    """运行线程要碰的一切外部东西(app.py 组装;离线测试给假件)。"""
    robot: object                       # TianlianRobot: 摆姿态/读关节
    ch: object                          # SlamtecChassis: 导航/位姿
    flow: object                        # FlowRunner: status()/abort_event
    start_flow: Callable[[int], dict]   # rounds → 启动流水线(阻塞到线程起好)
    flow_stop: Callable[[], dict]       # 流水线软停
    active_flow: Callable[[], str]      # 当前激活方案名
    cancel_chassis: Callable[[], None]  # 取消底盘当前动作(仅 shutdown 兜底用)
    lift_check: Callable[[], bool] | None = None
    # ↑ 离开前查升降: 返回 True=在顶 False=未回顶,抛异常=状态未知;None=不查
    relocalize: Callable[..., dict] | None = None
    # ↑ 到站重定位: (x, y, half_m, timeout_s, on_tick) → slamtec_client.relocalize_blocking
    #   的结果字典(同步阻塞)。None = 运行环境没接入;on_tick 每拍调用,可抛 _Paused


class TourRunner:
    """app.py 单例。start() 起一条运行线程;pause/resume/terminate 只置标志。"""

    def __init__(self, log_dir):
        self.log_dir = Path(log_dir)
        self._lock = threading.RLock()
        self.log: deque = deque(maxlen=400)
        self.recent: deque = deque(maxlen=50)     # 最近若干行 CSV 记录(网页实时表)
        self.st: dict = self._fresh_state()
        self._thread: threading.Thread | None = None
        self.deps: TourDeps | None = None
        self.settings: dict = {}
        self.route: list = []
        self.poses: dict = {}
        self._warnings: list = []
        self._cur_stn: dict | None = None
        self._pause_req: str | None = None
        self._resume_action: str | None = None
        self._resume_evt = threading.Event()
        self._stop_evt = threading.Event()
        self._estop = False
        self._log_path = None
        self._stale_flow_threads: list = []

    @staticmethod
    def _fresh_state() -> dict:
        return {"state": "idle", "step": None, "round": 0, "idx": 0,
                "station": "", "stations_n": 0, "rounds": 0, "stations_done": 0,
                "t0": None, "step_t0": None, "step_marks": {},
                "arms": {a: "-" for a in ARMS}, "paused_step": None,
                "paused_reason": "", "resume_actions": [], "last_error": "",
                "log_file": "", "active_flow": "", "flow": {}}

    # ------------------------------------------------------------ 属性
    @property
    def alive(self) -> bool:
        th = self._thread
        return bool(th and th.is_alive())

    @property
    def running(self) -> bool:
        with self._lock:
            return self.st["state"] == "running" and self.alive

    @property
    def active(self) -> bool:
        """运行或暂停中(占用底盘/臂/流水线)。"""
        with self._lock:
            return self.st["state"] in ("running", "paused")

    @property
    def driving(self) -> bool:
        """正在执行行驶步(此时底盘上的动作是本协作发的)。"""
        with self._lock:
            return self.st["state"] == "running" and self.st["step"] == "drive"

    @property
    def chassis_manual_ok(self) -> bool:
        """暂停在"臂已收好、等行驶"的步 → 允许人工挪底盘(脱困等)。"""
        with self._lock:
            return (self.st["state"] == "paused"
                    and self.st["paused_step"] in STOWED_STEPS)

    @property
    def arm_manual_blocked(self) -> bool:
        """同上场景下臂必须保持收好 → 不许人工动臂。"""
        return self.chassis_manual_ok

    # ------------------------------------------------------------ 控制
    def start(self, route, settings, deps: TourDeps, poses,
              warnings=None) -> dict:
        """启动一轮协作(配置已在接口层校验过)。线程还在跑则 ValueError。"""
        with self._lock:
            if self.alive:
                raise ValueError("协作线程仍在运行")
            self.settings = dict(settings or {})
            self.route = copy.deepcopy(list(route or []))
            self.poses = copy.deepcopy(dict(poses or {}))
            self.deps = deps
            self._warnings = [str(w) for w in (warnings or [])]
            self._cur_stn = None
            self._pause_req = None
            self._resume_action = None
            self._resume_evt.clear()
            self._stop_evt.clear()
            self._estop = False
            self._stale_flow_threads = []
            self.log.clear()
            self.recent.clear()
            self.st = self._fresh_state()
            # 先置"运行中"再起线程: 互锁、重复启动检查从这一刻起就生效
            self.st.update(state="running",
                           stations_n=len(self.route),
                           rounds=int(self.settings.get("rounds", 1) or 0),
                           active_flow=str(deps.active_flow()))
            self.log_dir.mkdir(parents=True, exist_ok=True)
            self._log_path = self._new_log_path()
            self.st["log_file"] = self._log_path.name
            self._thread = threading.Thread(target=self._run, name="tour-run",
                                            daemon=True)
            try:
                self._thread.start()
            except Exception:                                   # noqa: BLE001
                self.st["state"] = "stopped"     # 线程没起来: 不能留在"运行中"卡死互锁
                raise
            return {"ok": True, "stations": len(self.route),
                    "rounds": self.st["rounds"],
                    "log_file": self._log_path.name,
                    "warnings": list(self._warnings)}

    def pause(self, reason: str = "人工暂停") -> dict:
        """⏸ 停下(可继续): 行驶中取消导航;流水线中软停并等它真正停下;
        摆姿态中等本段走完。都由运行线程在安全点执行,这里只登记请求。"""
        with self._lock:
            state = self.st["state"]
            if state == "paused":
                return {"ok": True, "note": "协作已处于暂停"}
            if state != "running" or not self.alive:
                return {"ok": True, "note": "协作未在运行"}
            self._pause_req = reason
        self._log(f"⏸ 请求暂停({reason}): 当前步到安全点后停下")
        return {"ok": True, "note": "已请求暂停(当前步到安全点后生效)"}

    def resume(self, action: str) -> dict:
        if action not in ACTIONS:
            raise ValueError(f"未知恢复动作: {action}")
        with self._lock:
            if self.st["state"] != "paused":
                raise ValueError("协作未处于暂停状态")
            if action not in self.st["resume_actions"]:
                raise ValueError(f"当前暂停点不支持「{ACTIONS_CN[action]}」")
            self._pause_req = None       # 已经停下了: 丢掉还没来得及消费的暂停请求
        if action == "terminate":        # 终止不是"恢复": 直接走终止,不回运行线程
            return self.terminate("暂停点上选择终止")
        with self._lock:
            self._resume_action = action
            self._resume_evt.set()
        return {"ok": True, "action": action}

    def terminate(self, reason: str = "人工终止") -> dict:
        with self._lock:
            if self.st["state"] not in ("running", "paused"):
                return {"ok": True, "note": "协作未在运行"}
            self._stop_evt.set()
            self._resume_evt.set()          # 叫醒暂停等待
        self._log(f"■ 请求终止({reason})")
        return {"ok": True, "note": "已请求终止"}

    def abort(self, why: str = "急停") -> dict:
        """急停用: 同 terminate,但运行线程不再对底盘/臂发任何指令(急停处理
        函数已各管各的);仅补一次非阻塞的流水线中止(见 _flow_step)。
        状态落 stopped,不可恢复。"""
        with self._lock:
            was = self.st["state"] in ("running", "paused")
            self._estop = True
            self._stop_evt.set()
            self._resume_evt.set()
        if was:
            self._log(f"⛔ 急停: 协作终止({why})")
        return {"ok": True}

    def shutdown(self) -> None:
        """webapp 进程退出: 让运行线程停并取消导航;3s 内没停稳则兜底直接取消。"""
        with self._lock:
            driving = (self.st["state"] == "running"
                       and self.st["step"] == "drive")
            self._stop_evt.set()
            self._resume_evt.set()
        th = self._thread
        if th is not None and th.is_alive():
            th.join(3.0)
        if (driving and self.deps is not None and self.deps.ch is not None
                and (th is None or th.is_alive())):
            try:
                self.deps.cancel_chassis()
            except Exception:                              # noqa: BLE001
                pass

    def status(self) -> dict:
        with self._lock:
            st = self.st
            now = time.time()
            return {
                "state": st["state"], "step": st["step"],
                "paused_step": st["paused_step"],
                "paused_reason": st["paused_reason"],
                "resume_actions": list(st["resume_actions"]),
                "round": st["round"], "idx": st["idx"],
                "station": st["station"], "stations_n": st["stations_n"],
                "rounds": st["rounds"],
                "stations_done": st["stations_done"],
                "step_elapsed_s": (round(now - st["step_t0"], 1)
                                   if st["state"] == "running"
                                   and st["step_t0"] else None),
                "elapsed_s": (round(now - st["t0"], 1) if st["t0"] else None),
                "step_marks": dict(st["step_marks"]),
                "arms": dict(st["arms"]), "flow": dict(st["flow"]),
                "active_flow": st["active_flow"], "t0": st["t0"],
                "log": list(self.log)[-80:],
                "recent": list(self.recent)[-30:],
                "last_error": st["last_error"], "log_file": st["log_file"],
                "estop": self._estop,
            }

    # ------------------------------------------------------------ 内部: 状态
    def _set(self, **kw):
        with self._lock:
            self.st.update(kw)

    def _set_arm(self, arm: str, phase: str, _info=None):
        with self._lock:
            self.st["arms"][arm] = phase

    def _mark(self, step: str, mark: str):
        with self._lock:
            self.st["step_marks"][step] = mark

    def _log(self, msg: str):
        with self._lock:
            self.log.append(f"[{time.strftime('%H:%M:%S')}] {msg}")

    def _new_log_path(self):
        base = self.log_dir / time.strftime("tour_%Y%m%d_%H%M%S")
        p, k = base, 0
        while p.with_suffix(".csv").exists():
            k += 1
            p = base.with_name(base.name + f"_{k}")
        return p.with_suffix(".csv")

    def _check_stop(self):
        if self._stop_evt.is_set():
            raise _Stop()

    def _check_pause(self):
        if self._stop_evt.is_set():
            raise _Stop()
        with self._lock:
            req, self._pause_req = self._pause_req, None
        if req is not None:
            raise _Paused(req)

    def _take_pause(self):
        with self._lock:
            req, self._pause_req = self._pause_req, None
        return req

    # ------------------------------------------------------------ 内部: 主循环
    def _run(self):
        try:
            self._main()
        except _Stop:
            self._end("stopped")
        except Exception as e:                              # noqa: BLE001
            self._log(f"‼ 协作异常终止: {type(e).__name__}: {e}")
            with self._lock:
                self.st["last_error"] = f"{type(e).__name__}: {e}"
            self._end("stopped")

    def _end(self, kind: str):
        with self._lock:
            self.st.update(state=kind, paused_step=None, paused_reason="",
                           resume_actions=[], step_t0=None)
            last = self.st["last_error"]
        if kind == "done":
            self._log("✔ 协作完成: 路线已走完")
            self._csv_event("结束", "完成", "")
        elif self._estop:
            self._log("⛔ 协作已终止(急停)")
            self._csv_event("结束", "终止(急停)", last)
        else:
            self._log("■ 协作已终止")
            self._csv_event("结束", "终止", last)

    def _main(self):
        S = self.settings
        rounds = int(S.get("rounds", 1) or 0)
        self._set(state="running", t0=time.time())
        self._log(f"协作开始: {len(self.route)} 站 · 圈数 {rounds or '∞'} · "
                  f"每站流水线 {int(S.get('flow_rounds', 1))} 轮 · 方案"
                  f"「{self.deps.active_flow()}」 · 双臂"
                  f"{ORDER_CN.get(S.get('arm_order'), '同时走')}")
        for w in self._warnings:
            self._log("⚠ " + w)
        r = self._ensure_stowed(0, 0, None)
        if r == "stop":
            raise _Stop()
        if r == "stowed":
            self._log("两臂已在离开姿态,无需出发姿态")
        rnd = 0
        while True:
            self._check_stop()
            if rounds and rnd >= rounds:
                break
            rnd += 1
            self._set(round=rnd)
            rt0 = time.time()
            for idx, stn in enumerate(self.route, 1):
                self._check_stop()
                self._set(idx=idx, station=stn["name"], step_marks={},
                          arms={a: "-" for a in ARMS}, step=None,
                          step_t0=None)
                if self._visit(rnd, idx, stn) == "stop":
                    raise _Stop()
            self._log(f"◎ 第 {rnd} 圈完成(耗时 {time.time() - rt0:.0f}s)")
            self._csv_row("圈", rnd, 0, "—圈结束—", "完成", "", rt0, time.time())
        self._end("done")

    def _visit(self, rnd: int, idx: int, stn: dict) -> str:
        self._cur_stn = stn
        if self._ensure_stowed(rnd, idx, stn) == "stop":
            return "stop"
        # 行驶步每次重试前都重做收臂自检(暂停期间臂可能被人工挪过)
        r = self._do_step("drive", rnd, idx, stn,
                          lambda: self._drive_step(stn), ACT_DRIVE,
                          before_retry=lambda: self._ensure_stowed(rnd, idx, stn))
        if r == "stop":
            return "stop"
        if r == "skip_station":
            return "ok"
        # 到站自动重定位(12-02): 配置的站行驶完先纠偏,再做到位校验 —— 定位漂了的话
        # 先校验会白跑一趟"重新前往",纠偏之后再校验才是真实偏差
        if self._reloc_wanted(stn):
            r = self._do_step("relocalize", rnd, idx, stn,
                              lambda: self._reloc_step(stn), ACT_RELOC)
            if r == "stop":
                return "stop"
        r = self._do_step("arrive_check", rnd, idx, stn,
                          lambda: self._check_step(stn), ACT_ARRIVE)
        if r == "stop":
            return "stop"
        if not stn.get("work"):
            self._log(f"「{stn['name']}」只停靠,不跑流水线")
            return "ok"
        r = self._do_step("arrive_pose", rnd, idx, stn,
                          lambda: self._pose_step("arrive", ARMS, False),
                          ACT_ARRIVE_POSE)
        if r == "stop":
            return "stop"
        r = self._do_step("flow", rnd, idx, stn,
                          lambda: self._flow_step(stn), ACT_FLOW)
        if r == "stop":
            return "stop"
        # 正常完成或"跳过本站": 都必须先摆好离开姿态才行驶
        r = self._do_step("leave_pose", rnd, idx, stn,
                          lambda: self._pose_step("leave", ARMS, True),
                          ACT_POSE)
        return "stop" if r == "stop" else "ok"

    def _do_step(self, step, rnd, idx, stn, fn, actions,
                 before_retry=None) -> str:
        """执行一步;失败/人工⏸ → 暂停等恢复动作,再按动作重试或跳过。
        before_retry(): 重试类动作(重试/重新前往/重跑)之后、真正重跑之前调用,
        返回 "stop" 则本步直接结束 —— 行驶步用它重做"行驶前收臂自检",因为
        暂停期间臂可能被人工挪过。返回 "ok" / "skip_station" / "stop"。"""
        while True:
            self._check_stop()
            pending = self._take_pause()      # 步还没开始就收到了暂停
            if pending is None:
                self._begin_step(step)
                res, out = "ok", {}
                try:
                    out = fn() or {}
                except _Paused as e:
                    res, out = "pause", {"reason": str(e) or "人工暂停"}
                except _Stop:
                    self._finish_step(step, "终止", rnd, idx, out)
                    return "stop"
                except TourError as e:
                    res, out = "fail", {"reason": str(e), "code": e.code}
                except SlamtecError as e:
                    res, out = "fail", {"reason": f"底盘通信错误: {e}",
                                        "code": "slamtec"}
                except Exception as e:                          # noqa: BLE001
                    res, out = "fail", {
                        "reason": f"{type(e).__name__}: {e}", "code": "error"}
                self._finish_step(step, "ok" if res == "ok" else
                                  ("暂停" if res == "pause" else "失败"),
                                  rnd, idx, out)
                if res == "ok":
                    return "ok"
                reason = out["reason"]
            else:
                reason = pending
            if self._stop_evt.is_set():
                return "stop"
            act = self._pause_and_await(step, reason, actions)
            if act == "stop":
                return "stop"
            if act == "terminate":       # 兜底(resume() 已在入口转给 terminate)
                self.terminate("暂停点上选择终止")
                return "stop"
            if act in ("retry", "retry_leg", "rerun_flow"):
                self._log(f"↻ {ACTIONS_CN[act]}")
                if before_retry is not None and before_retry() == "stop":
                    return "stop"
                continue
            self._mark(step, "skip")
            if act == "skip_station":
                self._log(f"⏭ {ACTIONS_CN[act]}")
                return "skip_station"
            if act == "skip_reloc":
                self._log(f"⚠ {ACTIONS_CN[act]}(定位未经纠偏,按当前位姿继续)")
            if act == "skip_pose":
                self._log(f"⏭ {ACTIONS_CN[act]}")
            elif act == "force_continue":
                self._log("⚠ 忽略到位偏差继续(操作员确认)")
                stn = self._cur_stn
                if stn is not None:
                    try:
                        info = check_arrival(self.deps.ch, stn,
                                             float(self.settings["arrive_tol_m"]),
                                             float(self.settings["arrive_tol_deg"]))
                        self._log("   实测 " + _fmt_arrival(
                            info, float(self.settings["arrive_tol_m"]),
                            float(self.settings["arrive_tol_deg"])))
                    except Exception as e:                      # noqa: BLE001
                        self._log(f"   (复查位姿失败: {e})")
            return "ok"

    def _pause_and_await(self, step, reason: str, actions) -> str:
        with self._lock:
            self.st.update(state="paused", paused_step=step,
                           paused_reason=reason,
                           resume_actions=list(actions), last_error=reason)
            self.st["step_marks"][step] = "fail"
            self._pause_req = None       # 已到暂停: 清掉途中积压的暂停请求,免得恢复后又触发
        self._log(f"⏸ 已暂停[{STEP_CN[step]}]: {reason}")
        self._log("   可选: " + " / ".join(ACTIONS_CN[a] for a in actions))
        self._csv_event(STEP_CN[step], "暂停", reason)
        while True:
            woke = self._resume_evt.wait(0.2)
            act = None
            if woke:
                with self._lock:
                    act, self._resume_action = self._resume_action, None
                    self._resume_evt.clear()
                if act is not None:
                    with self._lock:
                        self.st.update(state="running", paused_step=None,
                                       paused_reason="", resume_actions=[],
                                       last_error="")
                    self._csv_event(STEP_CN[step], "恢复",
                                    ACTIONS_CN.get(act, str(act)))
                    return act
            if self._stop_evt.is_set():
                return "stop"

    # ------------------------------------------------------------ 内部: 步骤
    def _ensure_stowed(self, rnd, idx, stn) -> str:
        """行驶前自检: 两臂都在离开姿态才放行;否则先走一遍离开姿态
        (启动时、以及暂停期间被人工挪过臂之后,都靠这里兜住)。"""
        need = []
        for a in ARMS:
            try:
                there = self._arm_at(a, "leave")
            except Exception:                               # noqa: BLE001
                there = False          # 读不到关节 → 当作不在位,交给姿态步报错
            if not there:
                need.append(a)
        if not need:
            return "stowed"
        if len(need) < len(ARMS):
            self._log("、".join(ARM_CN[a] for a in need)
                      + "不在离开姿态,行驶前先收臂")
        return self._do_step("depart_pose", rnd, idx, stn,
                             lambda: self._pose_step("leave", need, True),
                             ACT_POSE)

    def _arm_at(self, arm: str, which: str) -> bool:
        p = (self.poses.get(which) or {}).get(arm)
        if not p:
            raise TourError(f"未记录{WHICH_CN[which]}·{ARM_CN[arm]}", "no_pose")
        q = read_joints(self.deps.robot, arm)
        return _joint_err(q, p["joints_deg"]) <= float(self.settings["pose_tol_deg"])

    def _arrival(self, stn: dict) -> dict:
        return check_arrival(self.deps.ch, stn,
                             float(self.settings["arrive_tol_m"]),
                             float(self.settings["arrive_tol_deg"]))

    def _drive_step(self, stn: dict) -> dict:
        S = self.settings
        info = self._arrival(stn)
        if info["ok"]:
            self._log(f"已在「{stn['name']}」到位容差内,跳过行驶")
            return {"note": "已在位,跳过行驶", "skipped": True}
        tries = int(S.get("arrive_retries", 1)) + 1
        out = {}
        for k in range(tries):
            self._log(f"驶向「{stn['name']}」({stn['x']:.2f}, {stn['y']:.2f})"
                      + (f",第 {k + 1}/{tries} 次" if tries > 1 else "") + " …")
            slow_on = bool(S.get("slowdown"))
            out = drive_leg(
                self.deps.ch, stn, nav_mode=int(S.get("nav_mode", 0) or 0),
                speed_ratio=S.get("speed_ratio"),
                leg_timeout_s=float(S.get("leg_timeout_s", 300)),
                abort=self._check_pause,
                slow_dist=(float(S.get("slow_dist", 0.5)) if slow_on else None),
                slow_speed=float(S.get("slow_speed", 0.2)))
            if slow_on:
                self._log("   到点减速 " + ("已生效" if out.get("slowed")
                                           else "未触发(没进减速圈或压速锁被占,按原速走)"))
            info = self._arrival(stn)
            if info["ok"]:
                break
            if k < tries - 1:
                self._log("到位偏差 " + _fmt_arrival(
                    info, float(S["arrive_tol_m"]), float(S["arrive_tol_deg"]))
                    + f",重新前往({k + 2}/{tries})")
        note = (f"action={out.get('action_id')} 偏差={info['dist_m'] * 100:.0f}cm"
                + (f" 朝向差={info['yaw_err_deg']:.1f}°"
                   if info.get("yaw_err_deg") is not None else ""))
        return {"note": note}

    def _reloc_wanted(self, stn: dict) -> bool:
        """本站是否配置了到站自动重定位。"""
        name = str(self.settings.get("reloc_station") or "").strip()
        return bool(name) and str(stn.get("name") or "").strip() == name

    def _reloc_step(self, stn: dict) -> dict:
        """到站自动重定位: 静止重定位(车不动),可信区域以本站坐标为中心。"""
        S = self.settings
        half = float(S.get("reloc_half_m") or 0.0)
        tmo = float(S.get("reloc_timeout_s") or 20)
        if self.deps.relocalize is None:
            raise TourError("运行环境没接入重定位(app.py 未装配)", "reloc_unavailable")
        where = f"「{stn['name']}」±{half:g}m" if half > 0 else "全图"
        self._log(f"到站重定位: 可信区域 {where},超时 {tmo:g}s(车不动)")
        try:
            out = self.deps.relocalize(float(stn["x"]), float(stn["y"]), half, tmo,
                                       self._check_pause) or {}
        except SlamtecError as e:
            raise TourError(f"重定位时底盘通信错误: {e}", "reloc_fail") from e
        if not out.get("ok"):
            raise TourError(f"到站重定位没做成: {out.get('reason') or '未知原因'}"
                            " — 可「重试本步」;确认定位没问题也可「跳过重定位继续」",
                            "reloc_fail")
        note = (f"质量 {out.get('quality_before')}→{out.get('quality_after')}"
                f",修正 {out.get('shift_cm')}cm/{out.get('dyaw_deg')}°"
                f",用时 {out.get('seconds')}s")
        if out.get("reset_done"):
            note += "(底盘先报定位异常,重置定位状态后重试才成功)"
        self._log("重定位成功: " + note)
        return {"note": note}

    def _check_step(self, stn: dict) -> dict:
        tol_m = float(self.settings["arrive_tol_m"])
        tol_deg = float(self.settings["arrive_tol_deg"])
        info = self._arrival(stn)
        desc = _fmt_arrival(info, tol_m, tol_deg)
        if not info["ok"]:
            raise TourError("到位偏差过大: " + desc
                            + " — 可「重新前往本站」,或确认无误后「忽略偏差继续」",
                            "arrive_offset")
        self._log("到位: " + desc)
        return {"note": desc}

    def _pose_step(self, which: str, arms, lift_guard: bool) -> dict:
        S = self.settings
        label = WHICH_CN[which]
        order = S.get("arm_order", "both")
        targets = {}
        for a in arms:
            p = (self.poses.get(which) or {}).get(a)
            if not p:
                raise TourError(f"未记录{label}·{ARM_CN[a]}", "no_pose")
            targets[a] = [float(v) for v in p["joints_deg"]]
        self._log(f"{label}: " + "、".join(ARM_CN[a] for a in arms)
                  + f" {ORDER_CN.get(order, '同时走')}")
        out = move_arms(self.deps.robot, targets, order,
                        tol_deg=float(S["pose_tol_deg"]),
                        timeout_s=float(S["pose_timeout_s"]),
                        on_phase=self._set_arm,
                        bail=lambda: self._stop_evt.is_set())
        if out["interrupted"]:
            raise _Stop()
        parts = []
        for a in ARMS:
            if a not in targets:
                continue
            r = out["results"].get(a) or {}
            if r.get("ok"):
                parts.append(
                    f"{ARM_CN[a]}" + ("已在位" if r.get("skipped") else
                                      f"到位 {r.get('seconds', 0)}s"))
            else:
                parts.append(f"{ARM_CN[a]}失败({r.get('error', '未知')})")
        if not out["ok"]:
            raise TourError(f"{label}未完成: " + "; ".join(parts),
                            "arm_stuck" if out["stuck"] else "arm_pos")
        self._log(f"✔ {label}: " + " / ".join(parts))
        if lift_guard:
            self._lift_guard()
        return {"note": " / ".join(parts)}

    def _lift_guard(self):
        """离开前(仅裁剪方案且非 SIM,由 deps.lift_check 是否为 None 决定):
        升降必须已在最高点,否则带料台行驶有撞擦风险。"""
        lc = self.deps.lift_check
        if lc is None:
            return
        try:
            at_top = lc()
        except Exception as e:                               # noqa: BLE001
            raise TourError(f"升降状态未知({type(e).__name__}: {e}) — "
                            "检查裁剪机构连接后点「重试本步」", "lift_status") from e
        if at_top is False:
            raise TourError("升降未回顶 — 请到流水线页裁剪面板手动升到最高,"
                            "再点「重试本步」", "lift_not_top")
        self._log("升降已在最高点")

    @staticmethod
    def _flow_brief(s: dict) -> dict:
        s = s if isinstance(s, dict) else {}
        arms = s.get("arms") if isinstance(s.get("arms"), dict) else {}
        rd = s.get("rounds") if isinstance(s.get("rounds"), dict) else {}
        return {"running": bool(s.get("running")),
                "rounds_done": int(rd.get("done") or 0),
                "failed": s.get("failed"),
                "arms": {a: (arms.get(a) or {}).get("phase") for a in ARMS},
                "cycles": {a: (arms.get(a) or {}).get("cycles") for a in ARMS}}

    def _flow_outcome(self, s: dict, n: int) -> str:
        b = self._flow_brief(s)
        cyc = {a: (c if isinstance(c, int) else 0)
               for a, c in (b["cycles"] or {}).items()}
        txt = (f"完成 {b['rounds_done']}/{n} 轮"
               + f"(左臂循环 {cyc.get('armleft', 0)} / 右臂循环 {cyc.get('armright', 0)})")
        if b["failed"]:
            txt += f",异常: {b['failed']}"
        return txt

    def _flow_step(self, stn: dict) -> dict:
        S = self.settings
        n = int(S.get("flow_rounds", 1))
        flow = self.deps.flow
        if any(t.is_alive() for t in self._stale_flow_threads):
            raise TourError("上一轮流水线的臂线程还没停下,稍后再点"
                            "「重跑本站流水线」", "flow_busy")
        scheme = str(self.deps.active_flow())
        t_clock = time.strftime("%H:%M:%S")
        self._log(f"启动流水线「{scheme}」· {n} 轮(相机预热需几秒)…")
        try:
            self.deps.start_flow(n)
        except (_Paused, _Stop):
            raise
        except Exception as e:                               # noqa: BLE001
            raise TourError(f"流水线启动失败: {type(e).__name__}: {e}",
                            "flow_start") from e
        self._set(flow=self._flow_brief(flow.status()))
        try:
            while True:
                self._check_pause()         # 人工⏸/终止 → 先把流水线停下
                s = flow.status() or {}
                self._set(flow=self._flow_brief(s))
                if not s.get("running"):
                    break
                time.sleep(FLOW_POLL_S)
        except (_Paused, _Stop) as e:
            if self._estop:
                # 急停: 不等、不碰臂/底盘。但补一次非阻塞的流水线中止 —— 急停若
                # 落在刚启动(相机预热)期间,急停处理函数那一刻会扑空(流水线还没
                # 置运行位),预热结束后它会照常启动、无人看管
                ab = getattr(flow, "abort", None)
                if ab is not None:
                    try:
                        ab("急停")
                    except Exception:                      # noqa: BLE001
                        pass
                raise
            reason = str(e) if isinstance(e, _Paused) else "终止"
            if not isinstance(e, _Paused):
                # 终止: 只发软停就退出。不再等臂线程 —— 那个等待只为"暂停后可能
                # 重跑"防新旧线程重叠,终止后不存在重跑;等它只会让界面长时间显示运行中
                self._log("■ 终止: 流水线软停(段边界生效),臂停在原位")
                try:
                    self.deps.flow_stop()
                except Exception as e2:                         # noqa: BLE001
                    self._log(f"   flow_stop 异常({e2})")
                raise
            s = self._stop_flow_and_wait(reason)
            self._log(f"流水线已停: {self._flow_outcome(s, n)}")
            raise _Paused(f"{reason}(流水线已软停: "
                          f"{self._flow_outcome(s, n)})") from None
        time.sleep(SETTLE_S)                # 让 flow-watch 跑完 _finish
        s = flow.status() or {}
        self._set(flow=self._flow_brief(s))
        if s.get("failed"):
            raise TourError(f"流水线异常停线: {s['failed']}", "flow_fault")
        done = self._flow_brief(s)["rounds_done"]
        if done < n:
            # 没跑满就被停(手停/线程异常退出): 绝不当成本站完成
            raise TourError(f"流水线没跑满 {n} 轮就停了({self._flow_outcome(s, n)})"
                            " — 不会前往下一站", "flow_stopped")
        with self._lock:
            self.st["stations_done"] += 1
        return {"note": f"方案={scheme} 轮次={n} 完成={done}/{n}"
                        f" 启动={t_clock} 结束={time.strftime('%H:%M:%S')}"}

    def _stop_flow_and_wait(self, why: str) -> dict:
        """软停流水线并等到它的臂线程真正退出。
        FlowRunner.stop() 最多各 join 10s 就收尾(_finish 会清空 _threads),
        臂若还在走当前段线程仍活着 —— 所以先把线程对象留一份引用再 join。"""
        flow = self.deps.flow
        old = [t for t in (getattr(flow, "_threads", None) or [])
               if isinstance(t, threading.Thread)]
        self._log(f"流水线软停({why}): 段边界生效,等它真正停下…")
        try:
            self.deps.flow_stop()
        except Exception as e:                               # noqa: BLE001
            self._log(f"   flow_stop 异常({e}),改为等它自己停")
        deadline = time.time() + _FLOW_JOIN_S
        for t in old:
            t.join(max(0.0, deadline - time.time()))
        alive = [t for t in old if t.is_alive()]
        self._stale_flow_threads = alive
        if alive:
            self._log(f"‼ 有 {len(alive)} 条流水线臂线程 {_FLOW_JOIN_S:.0f}s 后"
                      "仍在运行(重跑前会拦)")
        return flow.status() or {}

    # ------------------------------------------------------------ 内部: 记录
    def _begin_step(self, step):
        with self._lock:
            self.st["step"] = step
            self.st["step_t0"] = time.time()
            self.st["step_marks"][step] = "cur"

    def _finish_step(self, step, result: str, rnd, idx, out: dict):
        with self._lock:
            t0 = self.st["step_t0"]
            self.st["step_t0"] = None
            if result == "ok" and out.get("skipped"):
                self.st["step_marks"][step] = "skip"
            else:
                self.st["step_marks"][step] = ("done" if result == "ok"
                                               else "fail")
            name = self.st["station"]
        t1 = time.time()
        dur = t1 - t0 if t0 else 0.0
        note = str(out.get("note") or out.get("reason") or "")
        if result == "终止":
            symbol = ""            # 收尾日志由 _end 统一打
        else:
            symbol = {"ok": "✔", "暂停": "⏸", "失败": "✖"}[result]
        if symbol:
            self._log(f"{symbol} [{STEP_CN[step]}] "
                      f"{'完成' if result == 'ok' else result} · {dur:.1f}s"
                      + (f" · {note}" if note else ""))
        res = {"ok": "完成", "暂停": "暂停", "失败": "失败", "终止": "终止"}[result]
        self._csv_row(STEP_CN[step], rnd, idx, name, res, note, t0, t1)

    def _csv_row(self, phase, rnd, idx, name, result, note, t0, t1):
        """一行记录: 进网页实时表(recent)并追加到 CSV。"""
        row = {
            "时间": time.strftime("%H:%M:%S", time.localtime(t1)),
            "圈": rnd, "序号": idx, "点位": name or "—", "阶段": phase,
            "开始": (time.strftime("%H:%M:%S", time.localtime(t0)) if t0 else ""),
            "结束": time.strftime("%H:%M:%S", time.localtime(t1)),
            "耗时s": (round(t1 - t0, 1) if t0 else ""),
            "结果": result, "备注": note}
        with self._lock:
            self.recent.append(row)
        if self._log_path is not None:
            self._csv_write(row)

    def _csv_event(self, phase, result, note):
        with self._lock:
            rnd, idx, name = (self.st["round"], self.st["idx"],
                              self.st["station"])
        self._csv_row(phase, rnd, idx, name, result, note, None, time.time())

    def _csv_write(self, row: dict):
        # BOM 只在新建文件时写一次(utf-8-sig 追加模式会把 BOM 插到文件中间)
        try:
            newfile = not self._log_path.exists()
            with self._log_path.open("a", encoding="utf-8", newline="") as f:
                if newfile:
                    f.write("\ufeff")
                w = csv.DictWriter(f, fieldnames=CSV_COLS)
                if newfile:
                    w.writeheader()
                w.writerow({c: row.get(c, "") for c in CSV_COLS})
        except OSError:
            pass
