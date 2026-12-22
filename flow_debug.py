# -*- coding: utf-8 -*-
"""流水线「点位调试」模式(2026-12-22)。

解决的问题: 『启动测一次』(gate.mode=startup)定标后,本臂全部路点被整体
平移(+绕码转)才回放 —— 流水线3 右臂实测量级 Δ≈30/-39mm、转 8.3°,各点实跑
位置比示教偏 20~60mm。于是:
  1. 试跑 一口气跑完整段,多点动作的中间点没法停下来调;
  2. 试跑/覆盖 用的都是不含 Δ 的原示教点,和实跑位置对不上;PBVS 跑过之后
     手动挪臂再覆盖,会把 Δ 烤进点位,下次定标再平移一次就错位。

做法(本模块只做「会话 + 钩子」,定标/回放/重解全部调用 flow.py 现有代码):
  开始调试 -> 每臂一个 DebugSession: 一次性 FlowRunner + 真实 ArmLoop。
      带 PBVS: 按流水线同一段代码做启动定标(ArmLoop._startup_pbvs /
          _gate_or_skip -> _latch_startup_delta),锁存 Δ 与平移关节表;
      不开 PBVS: 臂不动、Δ=0,到点/覆盖都是原示教点(第一次录位置用)。
  到这     -> ArmLoop.play_action(wp_range=...): 停在上一点就只走这一段,
      否则从点 1 顺走;走的是平移后的关节,不触发真空、不做「到点等待」。
  覆盖/加点(调试中) -> 把当前位姿逆变换回示教系再存: 位置/姿态做逆刚体
      变换,关节以当前关节为种子逆解(同分支);存前做回程校验(新点再按
      流水线的正变换平移一次,应回到当前位置),不过当场拒绝。
  试跑(调试中) -> 带上会话的平移关节表,其余不变。

flow.py 一行不改。会话只活在内存里,这几种情况自动结束: 换方案/重录参考/
改闸门参数(Δ 依赖的配置指纹变了);整机挪了 —— 经本网页发底盘/升降/腰的运动指令
时当场结束(确定性),外加升降/腰编码器读数变化、底盘地图位姿变化超过 5cm/3° 的
兜底(锁存的 Δ 只在整机不动时成立;底盘位姿是定位估计量,静止时也会自己修正,
只能粗兜底);流水线启动前清掉全部会话(流水线总会重新定标)。

往返精度(2026-12-22 离线验算: 网页同款常驻逆解 x 流水线3 全部真实右臂路点
x 两次真实 Δ): 停在平移后的点、每关节再微调 ≤±3° 后扣 Δ 记录,下次定标
672 组零失败,回到记录位置的误差 ≤0.14mm;微调 ±6°/关节的极端档 224 组里
2 组重解失败(跳解护栏/贴臂展极限)—— 所以记录时的回程校验不能省。
"""
from __future__ import annotations

import copy
import hashlib
import json
import math
import shutil
import threading
import time
from collections import deque

import numpy as np

import flow
import flow_runlog
import flow_store
from robot_client import RobotError

# 每臂至多一个调试会话。会话自己的锁管全部状态;这个字典只做单键读写(原子)
SESSIONS: dict = {"armleft": None, "armright": None}
# 臂 -> {"at": 时刻, "reason": 原因}: 会话为什么自动结束了,界面提示一次
LAST_EXIT: dict = {}

# 「臂正停在该路点上」的关节容差: 回放到位判据(move.joint_tol_deg=1.5°)再放一倍
AT_TOL_DEG = 3.0
# 记录时的回程校验: 新点按流水线正变换再平移一次,应回到记录时的位置
RT_POS_MM = 1.0        # 末端位置差(实测正常 ≤0.14mm)
RT_ROT_DEG = 0.5       # 姿态差(实测正常 ≤0.003°)
RT_JOINT_DEG = 3.0     # 关节差(实测正常 ≤0.45°;解分支翻转是几十度)

# 锁存的 Δ 只在整机不动时成立(码在工装上、臂基座在整机上): 底盘开走、升降
# 或腰动了,Δ 就过期了。app.py 启动时挂一个取「整机状态快照」的函数(1Hz 缓存,
# 读它零开销);会话每次自检都拿它跟定标那一刻比。
BODY_STATE = None
# (底盘 x m, 底盘 y m, 底盘 yaw rad, 升降 m, 腰 °) 的判定门限。
# ⚠ 底盘那三项只是**很粗的兜底**: 底盘位姿是激光定位在地图里的**估计量**, 整机静止时
# 它也会自己修正 —— 12-22 13:09 实测: 位姿变了 >1cm, 调试会话被判"底盘位置变了"
# 关掉, 而前后两次启动定标(12:56 调试 / 13:10 流水线)测到的 Δ 只差 0.5mm, 整机
# 根本没动。所以平移放到 5cm、转向 3°, 只拦"真的开去了别处"; 经本网页发的底盘/
# 升降/腰指令由 app.py 当场结束会话(确定性的, 不靠位姿估计)。
# 升降/腰是编码器读数, 可靠(静止时腰读数量化抖 0.003°); 升降放宽到 2cm —— 它只改
# 高度方向, 而闸门本来就忽略 y(高度轴)。
BODY_TOL = (0.05, 0.05, 0.0524, 0.02, 0.5)


class DebugBusy(RuntimeError):
    """调试动作(定标/到点)正在执行 —— 这一刻会动臂的入口一律拒绝。"""


def set_body_state_source(fn) -> None:
    """挂整机状态快照的来源(StatusPoller.snapshot: chassis_pose/lift/waist)。"""
    global BODY_STATE
    BODY_STATE = fn


def _fnum(v):
    try:
        return float(v)
    except (TypeError, ValueError):
        return None


def _body_sig():
    """整机位姿指纹;快照拿不到返回 None(= 不查)。缺哪一项哪一项记 None。"""
    if BODY_STATE is None:
        return None
    try:
        d = BODY_STATE() or {}
    except Exception:                                   # noqa: BLE001
        return None
    cp = d.get("chassis_pose")
    cp = cp if isinstance(cp, (list, tuple)) and len(cp) >= 3 else (None,) * 3
    return (_fnum(cp[0]), _fnum(cp[1]), _fnum(cp[2]),
            _fnum(d.get("lift")), _fnum(d.get("waist")))


def _body_moved(a, b) -> str:
    """定标时的整机位姿 vs 现在: 挪过了返回挪的是哪一项(空串=没挪/没法比)。"""
    names = ("底盘位置", "底盘位置", "底盘朝向", "升降", "腰关节")
    moved = ""
    for i, (x, y, t) in enumerate(zip(a or (), b or (), BODY_TOL)):
        if x is None or y is None:
            continue
        if abs(x - y) > t:
            moved = moved or names[i]
    return moved


def _is_lowres(err) -> bool:
    """逆解报「目标与当前位姿几乎一致,无需运动」(低于运动分辨率)。"""
    msg = str(err)
    return ("几乎一致" in msg or "无需运动" in msg
            or "near-zero trajectory" in msg)


def _err_text(e) -> str:
    if isinstance(e, (RobotError, flow.DepthError, ValueError,
                      FileNotFoundError)):
        return str(e)
    return f"{type(e).__name__}: {e}"


def _h(obj) -> str:
    return hashlib.sha1(json.dumps(obj, sort_keys=True, default=str)
                        .encode()).hexdigest()[:16]


def _cfg() -> dict:
    """当前方案配置。返回的字典只读 —— 要改先 deepcopy。每次真读方案文件
    (实测 1.6ms): 不按 mtime 缓存 —— 本机文件 mtime 精度很粗,同一时间片内
    连续两次保存 mtime 相同,缓存会在两次保存之间读到旧配置。"""
    return flow_store.load_config()


def _strip(raw: dict, arm: str) -> dict:
    """到点动作用的配置副本: 本臂动作去掉真空触发与路点的「到点等待」——
    调试到点是纯运动。位姿/关节/直线开关/速度/中点标记原样。"""
    c = copy.deepcopy(raw)
    for a in ((c["arms"].get(arm) or {}).get("actions") or {}).values():
        a["vacuum"] = None
        b = a.get("bins") or {}
        for w in (a.get("waypoints") or []):
            w.pop("wait_s", None)
        for w in (b.get("tail") or []):
            w.pop("wait_s", None)
        for ws in (b.get("low") or {}).values():
            for w in (ws or []):
                w.pop("wait_s", None)
    return c


def _right_pbvs_on(raw: dict) -> bool:
    al = ((raw["arms"].get("armright") or {}).get("align") or {})
    return bool(al.get("enabled", True) and al.get("ref"))


def _delta_fp(raw: dict, arm: str) -> str:
    """Δ 依赖的配置指纹: 方案 / 闸门参数 / 裁剪开关 / 本臂 PBVS 槽位
    (启停、码参数、参考、观察位)。变了 = 锁存的 Δ 不再对应当前配置。"""
    slot = raw["arms"].get(arm) or {}

    def _s(which: str) -> list:
        x = slot.get(which) or {}
        ref = {k: v for k, v in (x.get("ref") or {}).items()
               if k != "snapshot"}
        return [bool(x.get("enabled", True)), x.get("marker"),
                x.get("marker_size_mm"), ref, x.get("obs_pose")]

    return _h([flow_store.active_flow(), raw.get("gate"),
               bool((raw.get("cutter") or {}).get("enabled")),
               _s("align"), _s("align2")])


def _actions_sig(raw: dict, arm: str) -> str:
    """本臂全部路点内容(+直线开关/速度)的签名: 变了说明路点被别的按钮
    改过,平移关节表要重算。"""
    h = hashlib.sha1()
    for name in flow_store.ACTIONS_META[arm]:
        a = raw["arms"][arm]["actions"].get(name) or {}
        h.update(flow_store.action_hash(raw, arm, name).encode())
        h.update(json.dumps([bool(a.get("linear")), a.get("speed")],
                            sort_keys=True).encode())
    return h.hexdigest()[:16]


def expects_shift(raw: dict, arm: str) -> bool:
    """按当前方案配置,这一臂启动流水线时会不会做启动 PBVS(界面据此决定
    「带 PBVS」入口显不显示、不在调试时提不提醒)。"""
    gate = raw.get("gate") or {}
    if gate.get("mode") != "startup":
        return False
    al = ((raw["arms"].get(arm) or {}).get("align") or {})
    if al.get("enabled", True) and al.get("ref"):
        return True
    # 左臂沿用右臂启动误差: 右臂能定标,双臂整线时左臂也就带 Δ
    return bool(gate.get("share_startup") and arm == "armleft"
                and _right_pbvs_on(raw))


def _fwd_pose(pos, quat, off, dR, pivot):
    """示教位姿 -> 实跑位姿。与 ArmLoop._latch_startup_delta._shift_list 同式:
    无旋转=平移 off;有旋转=绕参考码 pivot 按 dR 刚体转再平移。"""
    if dR is None:
        return np.asarray(pos, float) + off, [float(v) for v in quat]
    p2, q2 = flow._rigid_pose(pos, quat, pivot, np.asarray(dR, float))
    return p2 + off, q2


def _inv_pose(pos, quat, off, dR, pivot):
    """_fwd_pose 的逆: 实跑位姿 -> 示教位姿。"""
    if dR is None:
        return np.asarray(pos, float) - off, [float(v) for v in quat]
    return flow._rigid_pose(np.asarray(pos, float) - off, quat, pivot,
                            np.asarray(dR, float).T)


def _rot_deg(qa, qb) -> float:
    ra = flow.quat_to_R(*[float(v) for v in qa])
    rb = flow.quat_to_R(*[float(v) for v in qb])
    c = (float(np.trace(ra.T @ rb)) - 1.0) / 2.0
    return math.degrees(math.acos(max(-1.0, min(1.0, c))))


def _row_id(action: str, bin_: str, low: bool, index: int) -> str:
    """路点行的标识(界面 data-wp 同式): 存储下标口径与示教端点一致。"""
    return f"{action}|{bin_}|{1 if low else 0}|{index}"


def _right():
    s = SESSIONS.get("armright")
    return s if (s is not None and not s.closed) else None


def _right_applied():
    """右臂调试会话已定标并带 Δ 时,返回它实际应用的刚体运动(右基座系)。"""
    s = _right()
    if s is None or s.state != "ready" or not s.loop._shifted_wps:
        return None
    return s.loop._startup_applied


def _right_tag():
    s = _right()
    return (id(s), s.calibrated_at) if s is not None else None


class DebugSession:
    """一条臂的点位调试会话(常驻内存,直到退出/失效/流水线启动)。

    pbvs=True: 按流水线同一段代码做启动定标并锁存 Δ(臂会动);
    pbvs=False: 不做 PBVS,Δ=0,到点/覆盖都是原示教点(第一次录位置用)。
    runner 是一次性的 FlowRunner(独立的 abort/交接/日志册),相机与识别器借用
    常驻对象 —— 与「回观察位并修正」同一做法,不碰流水线自己的状态。"""

    def __init__(self, arm: str, robot, owner, pbvs: bool):
        self.arm = arm
        self.side = "左臂" if arm == "armleft" else "右臂"
        self.robot = robot
        self.pbvs = bool(pbvs)
        self.lock = threading.RLock()
        self.closed = False
        self.busy = False                 # 定标/到点线程在跑
        self.state = "idle"               # calibrating / ready / failed
        self.error: str | None = None
        self.thread: threading.Thread | None = None
        self.calibrated_at: str | None = None   # Δ 定标完成的时刻
        # 非 None: Δ 沿用自右臂会话(右臂会话标识, 它的定标时刻)
        self.adopted_tag = None
        self.hint: str | None = None      # 就绪但没带 Δ 时,说明为什么
        # 最近一次「到这」的目标 (action, bin, low, index): 读数对照用
        self.focus = None
        self.fp = None                    # Δ 依赖的配置指纹
        self.sig = None                   # 本臂路点内容签名
        self.body = None                  # 定标那一刻的整机位姿指纹(见 _body_sig)
        self.lines: deque = deque(maxlen=120)   # 面板日志
        self._view: dict = {}             # 平移关节表去掉「到点等待」的视图
        self.runner = flow.FlowRunner()   # 一次性上下文
        self.runner.robot = robot
        self.runner.cameras = owner.cameras     # 相机/识别器借用常驻 _FLOW
        self.runner.finder = owner.finder
        self.runner.runlog = flow_runlog.RunLogger(tag=f"debug_{arm}")
        self.loop = flow.ArmLoop(self.runner, arm)
        self._say_raw = self.loop.say
        self.loop.say = self._say
        self.runner.note = self._note
        self.runner.cfg = _strip(_cfg(), arm)

    # ------------------------------------------------------------ 日志
    def _say(self, msg: str):
        self.lines.append(f"[{time.strftime('%H:%M:%S')}] {msg}")
        self._say_raw(msg)

    def _note(self, msg: str):
        self.lines.append(f"[{time.strftime('%H:%M:%S')}] {msg}")
        self.runner.runlog.line(f"[flow] {msg}")

    def _load_cfg(self) -> dict:
        """重读方案(路点可能被别的按钮改过),会话换成「去真空/去到点等待」
        的副本;返回原始配置(只读)。"""
        raw = _cfg()
        self.runner.cfg = _strip(raw, self.arm)
        return raw

    # ---------------------------------------------------------- 读臂 / 逆解
    def _q_now(self) -> list:
        q = []
        try:
            q = self.robot.get_joint_angles_fast(self.arm) or []
        except Exception:                               # noqa: BLE001
            q = []
        if not q:
            q = (self.robot.get_joint_angles() or {}).get(self.arm) or []
        if len(q) < 7:
            raise RobotError("关节角读取失败(臂未上电?)")
        return [float(v) for v in q]

    def _fk(self, q):
        out = flow.plan_cartesian_path(self.arm, [float(v) for v in q],
                                       op="fk")
        return [float(v) for v in out["pos_m"]], \
            [float(v) for v in out["quat"]]

    def _ik(self, seed, pos, quat, cur_pos, cur_quat):
        """直线逆解到目标位姿,返回 (目标关节, 是否低于运动分辨率)。
        调用形状与 _latch_startup_delta._shift_list 相同: 种子=起始关节,
        cur=起始的上报位姿。低于运动分辨率时关节原样返回(与定标同款处理)。"""
        try:
            out = flow.plan_cartesian_path(
                self.arm, [float(v) for v in seed], op="target",
                target_pos_m=[float(v) for v in pos],
                target_rpy_deg=flow.quat_to_rpy_deg([float(v) for v in quat]),
                cur_pos_m=[float(v) for v in cur_pos],
                cur_quat=[float(v) for v in cur_quat])
        except RobotError as e:
            if _is_lowres(e):
                return [float(v) for v in seed], True
            raise
        sol = (out.get("waypoints_deg") or [None])[-1]
        if sol is None:
            raise RobotError("逆解未返回轨迹")
        return [float(v) for v in sol], False

    # ---------------------------------------------------------- 路点表定位
    def _store_list(self, raw, action, bin_, low):
        """该行路点所在的存储列表(下标口径与示教端点一致):
        低位 -> bins.low[仓];右仓 -> bins.tail;其余 -> waypoints。"""
        acts = raw["arms"][self.arm]["actions"]
        if action not in flow_store.ACTIONS_META[self.arm] \
                or action not in acts:
            raise ValueError(f"{self.side}没有动作 {action}")
        b = acts[action].get("bins") or {}
        if low:
            if action != flow_store.TWO_LEVEL_ACTION:
                raise ValueError(f"{action} 不支持分层放料(仅 "
                                 f"{flow_store.TWO_LEVEL_ACTION})")
            return list((b.get("low") or {}).get(bin_) or [])
        if bin_ == "R":
            if action not in flow_store.BIN_ACTIONS:
                raise ValueError(f"{action} 不支持右仓尾段")
            return list(b.get("tail") or [])
        return list(acts[action].get("waypoints") or [])

    def _eff_list(self, raw, action, bin_, low):
        act = raw["arms"][self.arm]["actions"].get(action) or {}
        if low:
            return flow_store.low_waypoints(act, bin_)
        return flow_store.effective_waypoints(act, bin_)

    def _split(self, raw, action) -> int:
        b = ((raw["arms"][self.arm]["actions"].get(action) or {})
             .get("bins") or {})
        return int(b.get("split", 0) or 0)

    def _eff_index(self, raw, action, bin_, low, index) -> int:
        """行下标(存储列表内)-> 有效路点表下标: 右仓尾段的点排在共享段之后。"""
        if not low and bin_ == "R":
            return self._split(raw, action) + index
        return index

    def _play_list(self, raw, action, bin_, low) -> list:
        """流水线回放该组合时实际走的路点表(有 Δ=平移关节表,否则示教表)。
        查表顺序照抄 ArmLoop.play_action(含右仓尾段为空时回落左仓那份)。"""
        table = self.loop._shifted_wps or {}
        sh = table.get((action, bin_, 1) if low else (action, bin_))
        if sh is None and bin_ == "R" and not low:
            sh = table.get((action, "L"))
        return sh if sh else self._eff_list(raw, action, bin_, low)

    def _combos(self):
        """本臂界面上会出路点行的全部组合 (动作, 仓, 是否低位)。"""
        for name in flow_store.ACTIONS_META[self.arm]:
            yield name, "L", False
            if name in flow_store.BIN_ACTIONS:
                yield name, "R", False
            if name == flow_store.TWO_LEVEL_ACTION:
                yield name, "L", True
                yield name, "R", True

    def _row_of_eff(self, raw, action, bin_, low, eff) -> dict:
        """有效路点表下标 -> 界面上的行(共享段的点属于左仓那几行)。"""
        if not low and bin_ == "R":
            split = self._split(raw, action)
            if eff < split:
                bin_, eff = "L", eff
            else:
                eff = eff - split
        return {"action": action, "bin": bin_, "low": bool(low),
                "index": int(eff)}

    def _label(self, raw, action, bin_, low, index) -> str:
        n = self._eff_index(raw, action, bin_, low, index) + 1
        tag = ("右仓" if bin_ == "R" else "") + ("低位" if low else "")
        return f"{action}{('[' + tag + ']') if tag else ''} 点{n}"

    def run_pose(self, raw, action, bin_, low, index):
        """该行路点流水线实跑的位姿 (position m, orientation);越界/缺 end_pose
        返回 None。有 Δ 时取平移关节表里的 end_pose(即实跑位姿)。"""
        try:
            if not (0 <= index
                    < len(self._store_list(raw, action, bin_, low))):
                return None
            eff = self._eff_index(raw, action, bin_, low, index)
            wps = self._play_list(raw, action, bin_, low)
            if not (0 <= eff < len(wps)):
                return None
            ep = wps[eff].get("end_pose") or {}
        except ValueError:
            return None
        if not ep.get("position") or not ep.get("orientation"):
            return None
        return ep["position"], ep["orientation"]

    def _run_positions(self, raw) -> dict:
        """每个路点行 -> 实跑位置 mm(行标识见 _row_id)。"""
        out = {}
        for action, bin_, low in self._combos():
            n = len(self._store_list(raw, action, bin_, low))
            for i in range(n):
                rp = self.run_pose(raw, action, bin_, low, i)
                if rp:
                    out[_row_id(action, bin_, low, i)] = [
                        round(float(v) * 1000.0) for v in rp[0]]
        return out

    def _at_in(self, raw, action, bin_, low):
        """臂当前停在有效路点表的第几点(下标);不在任何一点上返回 None。"""
        try:
            q = self._q_now()
        except RobotError:
            return None
        best, hit = 1e9, None
        for i, w in enumerate(self._play_list(raw, action, bin_, low)):
            j = w.get("joints_deg") or []
            if len(j) != len(q):
                continue
            d = max(abs(a - b) for a, b in zip(q, j))
            if d < best:
                best, hit = d, i
        return hit if best <= AT_TOL_DEG else None

    def _at_row(self, raw):
        for action, bin_, low in self._combos():
            eff = self._at_in(raw, action, bin_, low)
            if eff is not None:
                row = self._row_of_eff(raw, action, bin_, low, eff)
                row["id"] = _row_id(action, row["bin"], low, row["index"])
                return row
        return None

    # ------------------------------------------------------ 平移关节表
    def _reset_shift(self):
        self.loop._gate_offset = None
        self.loop._startup_delta = None
        self.loop._shifted_wps = None
        self.loop._startup_applied = None
        self._view = {}

    def _after_latch(self):
        table = self.loop._shifted_wps or {}
        self._view = {k: [{kk: vv for kk, vv in w.items() if kk != "wait_s"}
                          for w in v] for k, v in table.items()}

    def _latch_quiet(self, adopt=None, own: bool = False):
        """重算平移关节表,复用 ArmLoop._latch_startup_delta。「安静」模式:
        配置用原始方案(关节表带「到点等待」—— 试跑带 Δ 时照常等);提示只由
        调用方自己写,不把「左臂沿用右臂Δ」那类字样和事件写进日志册。
        own=True: 重算的是本臂自己锁存的 Δ(不是真沿用对臂)—— 报错里的提示头
        也换回「启动PBVS」。"""
        self._reset_shift()
        saved = (self.runner.cfg, self.runner.runlog, self.loop.say)
        self.runner.cfg = _cfg()
        self.runner.runlog = flow_runlog.NullLogger()
        self.loop.say = lambda m: None
        try:
            self.loop._latch_startup_delta(adopt=adopt)
        except ValueError as e:
            if own:
                raise ValueError(str(e).replace(
                    "启动PBVS·左臂沿用右臂Δ", "启动PBVS")) from None
            raise
        finally:
            self.runner.cfg, self.runner.runlog, self.loop.say = saved

    def _with_raw_cfg(self, fn):
        """定标那一下用原始方案配置: 平移关节表要带着「到点等待」(试跑带 Δ
        时照常等,与流水线回放一致);调用完换回去真空/去等待的副本(到点用)。"""
        self.runner.cfg = _cfg()
        try:
            return fn()
        finally:
            self._load_cfg()

    def _play(self, raw, name, bin_, low, wp_range):
        """到点动作 = ArmLoop.play_action 的一段: 路点来自会话的平移关节表
        (有 Δ 即平移后的),真空已去掉;这一刻连「到点等待」也去掉 ——
        纯运动,到点即停。"""
        table = self.loop._shifted_wps
        if table:
            self.loop._shifted_wps = self._view
        try:
            self.loop.play_action(name, bin=bin_, level=(1 if low else 2),
                                  wp_range=wp_range)
        finally:
            self.loop._shifted_wps = table

    def _backup_scheme(self):
        """进调试前把当前方案文件备份一份(调试中覆盖会很频繁,存错了有处找回)。"""
        try:
            p = flow_store.active_path()
            if p.is_file():
                dst = p.with_name(p.name + ".bak_debug_"
                                  + time.strftime("%Y%m%d_%H%M%S"))
                shutil.copy2(p, dst)
                self._note(f"方案已备份: {dst.name}")
        except Exception as e:                           # noqa: BLE001
            self._note(f"方案备份失败(不影响调试): {e!r}")

    # ---------------------------------------------------------- 定标
    def _calibrate(self):
        """(线程)按流水线同一段代码做启动定标;分支照抄两条臂循环里的调用点。"""
        try:
            raw = self._load_cfg()
            self.fp = self._my_fp(raw)
            self.sig = _actions_sig(raw, self.arm)
            self._calibrate_arm(raw)
            self._finish_calib()
        except flow._Abort:
            self.state, self.error = "failed", "定标被停"
            self._say("调试定标已停,臂停在当前位 —— 点「重新定标」再来")
        except Exception as e:                           # noqa: BLE001
            self.state, self.error = "failed", _err_text(e)
            self._say(f"调试定标失败: {self.error}(臂停在当前位)")
        finally:
            self.busy = False
            if self.closed:
                self._finish_close()

    def _calibrate_arm(self, raw: dict) -> None:
        loop, gate = self.loop, (raw.get("gate") or {})
        cutter = bool((raw.get("cutter") or {}).get("enabled"))
        acts = raw["arms"][self.arm]["actions"]
        slot = raw["arms"][self.arm].get("align") or {}
        if not self.pbvs:
            self.hint = "不开 PBVS:到点/覆盖都是原示教点(第一次录位置用)"
            self._say("点位调试(不开 PBVS): 臂不动,到点/覆盖都是原示教点")
            return
        if gate.get("mode") != "startup":
            self.hint = (f"当前闸门模式是「{gate.get('mode')}」,没有启动 Δ: "
                         "到点/覆盖都按原示教")
            self._say(self.hint)
            return
        if self.arm == "armright":
            if cutter:
                # 与 ArmLoop._loop_right 裁剪分支同款: 有独立观察位自己回去测;
                # 没记则先就位 B2 点1(兼作观察位)再测
                if not slot.get("enabled", True):
                    self.hint = "本臂 PBVS 已停用:到点/覆盖都按原示教"
                elif not slot.get("ref"):
                    self.hint = "本臂 PBVS 未录参考:到点/覆盖都按原示教"
                if not loop._has_obs_pose() and acts["B2_pick"]["waypoints"]:
                    self._say("先到 B2 点1(兼作 PBVS 观察位)")
                    self._play(raw, "B2_pick", "L", False, (0, 1))
                self._with_raw_cfg(lambda: loop._startup_pbvs(
                    "B2_pick", "align", "裁剪取料位"))
            elif (acts["B1_approach"]["waypoints"]
                  and slot.get("enabled", True) and slot.get("ref")):
                # 经典流程: B1 末点就是观察位,到位后测
                n = len(acts["B1_approach"]["waypoints"])
                self._say(f"先到 B1 点{n}(PBVS 观察位)")
                self._play(raw, "B1_approach", "L", False, (0, n))
                self._with_raw_cfg(lambda: loop._gate_or_skip(
                    "B1_approach", "align", "中间件"))
            else:
                self.hint = ("本臂没有可做的启动 PBVS(B1 无路点/PBVS 停用/"
                             "未录参考):到点/覆盖都按原示教")
                self._say(self.hint)
            return
        # 左臂: 先看能不能沿用右臂调试会话的 Δ(流水线双臂整线就是这么做的),
        # 否则本臂 PBVS 启用且有观察位动作就自己测(与 _loop_left_cutter /
        # _loop_left 的调用点同款)
        if gate.get("share_startup") and _right_applied() is not None:
            self._adopt_right(raw)
            return
        if slot.get("enabled", True) and slot.get("ref"):
            obs = "A2_place" if cutter else "A1_transfer"
            if acts[obs]["waypoints"]:
                n = len(acts[obs]["waypoints"])
                self._say(f"先到 {obs.split('_')[0]} 点{n}(PBVS 观察位)")
                self._play(raw, obs, "L", False, (0, n))
                self._with_raw_cfg(lambda: loop._gate_or_skip(
                    obs, "align", "裁剪放料区" if cutter else "中间件"))
                return
            self.hint = (f"{obs.split('_')[0]} 无路点,没有观察位可测: "
                         "到点/覆盖都按原示教")
        else:
            self.hint = "本臂 PBVS 未启用或未录参考:到点/覆盖都按原示教"
        if gate.get("share_startup"):
            self.hint += "(右臂调试定标后可点「沿用右臂Δ」)"
        self._say(self.hint)

    def _adopt_right(self, raw: dict) -> None:
        ap = _right_applied()
        self._say("沿用右臂调试会话定标出的 Δ(『左臂沿用右臂启动误差』已勾选)")
        self._reset_shift()
        self._latch_quiet(adopt=flow._right_motion_to_left(ap))
        self.adopted_tag = _right_tag()
        self.body = _body_sig()
        self.runner.runlog.event(
            "startup_share", self.arm, result="adopted",
            right_delta_mm=[round(float(v) * 1000.0, 2) for v in ap["off"]],
            left_delta_mm=[round(float(v) * 1000.0, 2)
                           for v in self.loop._startup_delta])
        self.hint = None

    def _finish_calib(self) -> None:
        self._after_latch()
        self.calibrated_at = flow_runlog.iso()
        self.state, self.error = "ready", None
        table = self.loop._shifted_wps
        if table:
            ap = self.loop._startup_applied or {}
            self.body = _body_sig()
            off = np.round(np.asarray(ap.get("off", (0, 0, 0)), float)
                           * 1000.0, 1).tolist()
            rot = (f",转 {float(ap['dtheta']):.1f}° 绕基座 "
                   f"{np.round(ap['daxis'], 2).tolist()}"
                   if ap.get("dR") is not None else "")
            self.hint = None
            self._say(f"定标完成: Δ={off}mm{rot};本臂 {len(table)} 套路点"
                      "已平移 —— 「到这」停在实跑位置,「覆盖」自动扣掉 Δ 再存")
        elif not self.hint:
            self.hint = "本次定标 Δ≈0(在死区内):到点/覆盖都按原示教"

    # ---------------------------------------------------------- 到点
    def goto(self, action, bin_, low, index) -> dict:
        """「到这」(请求线程): 臂停在同一路点表的前一点上就只走这一段,否则
        从点 1 顺走到该点。运动在后台线程里跑,这里立即返回。"""
        with self.lock:
            if self.closed:
                raise ValueError("调试会话已结束,请重新「开始调试」")
            if self.busy:
                raise DebugBusy(f"{self.side}调试动作执行中,先等它走完或点「停」")
            self._ensure_fresh()
            if self.closed:
                raise ValueError("调试会话已失效(方案/参考已变),请重新「开始调试」")
            if self.state != "ready":
                raise ValueError("调试会话还没就绪"
                                 + (f": {self.error}" if self.error else ""))
            raw = _cfg()
            n = len(self._store_list(raw, action, bin_, low))
            if not (0 <= index < n):
                raise ValueError(f"路点序号 {index} 越界(共 {n} 个)")
            eff = self._eff_index(raw, action, bin_, low, index)
            at = self._at_in(raw, action, bin_, low)
            self.focus = (action, bin_, bool(low), int(index))
            label = self._label(raw, action, bin_, low, index)
            if at == eff:
                return {"ok": True, "moved": False,
                        "note": f"臂已经停在 {label}"}
            cont = at is not None and at == eff - 1
            # wp_range=(a, b) 回放的是下标 [a, b) 的路点: 续走只含目标点本身
            wp_range = (eff if cont else 0, eff + 1)
            # 上一次软停留下的标志不带进这一次(会话自己的 abort 事件)
            self.runner.abort_event.clear()
            self.busy, self.error = True, None
            self.thread = threading.Thread(
                target=self._goto_run,
                args=(action, bin_, bool(low), int(index), wp_range, cont),
                daemon=True, name=f"flow-debug-goto-{self.arm}")
            self.thread.start()
        return {"ok": True, "moved": True,
                "note": f"{label}: " + ("只走这一段" if cont else "从点 1 顺走")}

    def _goto_run(self, action, bin_, low, index, wp_range, cont):
        try:
            raw = self._load_cfg()
            label = self._label(raw, action, bin_, low, index)
            self._say(f"到点: {label} —— "
                      + ("臂在上一点,只走这一段" if cont else "从点 1 顺走到该点"))
            self._play(raw, action, bin_, low, wp_range)
            where = ("含启动 Δ 的实跑位置" if self.loop._shifted_wps
                     else "原示教位置")
            self._say(f"已停在 {label}({where});微调后点「覆盖」")
        except flow._Abort:
            self._say("调试到点已停:臂停在当前位")
        except Exception as e:                           # noqa: BLE001
            self.error = _err_text(e)
            self._say(f"到点失败: {self.error}(臂停在当前位)")
        finally:
            self.busy = False
            if self.closed:
                self._finish_close()

    # -------------------------------------------------------- 扣 Δ 记录
    def unshift_record(self, q_cur, ep_cur):
        """调试中的示教落盘前调用: 把当前位姿换回示教系 —— 流水线下次定标
        平移后,臂就回到现在这个位置。返回 (关节, 末端位姿, 说明 dict)。
        回程校验不过抛 ValueError,调用方不落盘。"""
        ap = self.loop._startup_applied if self.loop._shifted_wps else None
        if ap is None or ap.get("off") is None:
            return ([float(v) for v in q_cur], copy.deepcopy(ep_cur),
                    {"shifted": False})
        off = np.asarray(ap["off"], float)
        dR, pivot = ap.get("dR"), ap.get("pivot")
        if dR is not None and pivot is None:
            dR = None              # 缺旋转中心: 与定标一致,只按平移处理
        p = [float(v) for v in ep_cur["position"]]
        quat = [float(v) for v in ep_cur["orientation"]]
        seed = [float(v) for v in q_cur]
        # (1) 逆刚体变换回示教系,以当前关节为种子逆解(同分支)
        p_t, q_t = _inv_pose(p, quat, off, dR, pivot)
        try:
            sol, lowres = self._ik(seed, p_t, q_t, p, quat)
        except RobotError as e:
            raise ValueError(
                f"当前位姿扣掉启动 Δ 后逆解失败({_err_text(e)}) —— "
                "这个位置在示教系下不可达或跳解,不能记为流水线点位") from None
        if not lowres:
            # (2) 示教关节的正运动学要落在示教位姿上(逆解真的到了)
            fp, fq = self._fk(sol)
            dpos = float(np.linalg.norm(
                np.asarray(fp) - np.asarray(p_t))) * 1000.0
            drot = _rot_deg(fq, q_t)
            if dpos > RT_POS_MM or drot > RT_ROT_DEG:
                raise ValueError(
                    f"扣 Δ 后的示教位姿逆解不准(末端差 {dpos:.2f}mm/"
                    f"{drot:.2f}°) —— 贴着臂展极限,不能记录;"
                    "把臂往回收一点再试")
        # (3) 回程校验: 新点按流水线的正变换再平移一次,应回到当前位姿
        p2, q2 = _fwd_pose(p_t, q_t, off, dR, pivot)
        try:
            q_sh, _ = self._ik(sol, p2, q2, p_t, q_t)
        except RobotError as e:
            raise ValueError(
                f"回程校验失败: 这个点下次定标时重解不出({_err_text(e)})"
                " —— 不能记录") from None
        fp2, fq2 = self._fk(q_sh)
        dpos = float(np.linalg.norm(
            np.asarray(fp2) - np.asarray(p))) * 1000.0
        drot = _rot_deg(fq2, quat)
        dj = float(np.max(np.abs(np.asarray(q_sh) - np.asarray(seed))))
        if dpos > RT_POS_MM or drot > RT_ROT_DEG or dj > RT_JOINT_DEG:
            raise ValueError(
                "扣 Δ 记录后,下次定标回不到当前位置"
                f"(位置差 {dpos:.2f}mm / 姿态差 {drot:.2f}° / 关节差 {dj:.2f}°)"
                " —— 这个位置贴着臂展极限或解分支不稳;减小挪动量再试")
        return sol, {"position": [float(v) for v in p_t],
                     "orientation": [float(v) for v in q_t]}, \
            {"shifted": True, "lowres": lowres}

    # ------------------------------------------------------ 失效判定
    def _my_fp(self, raw) -> str:
        if self.pbvs:
            return _delta_fp(raw, self.arm)
        return _h([flow_store.active_flow()])     # 不开 PBVS: 只认方案

    def relatch(self) -> None:
        """路点内容变了: 按已锁存的 Δ 重算本臂全部路点的平移关节表。"""
        raw = self._load_cfg()
        ap = self.loop._startup_applied
        if ap is not None and ap.get("off") is not None:
            self._latch_quiet(adopt=ap, own=True)
            self._after_latch()
        self.sig = _actions_sig(raw, self.arm)

    def _ensure_fresh(self) -> bool:
        """会话还作数吗(调用方持锁): Δ 依赖的配置变了 -> 结束会话;路点内容
        变了且空闲 -> 重算平移关节表。返回 False = 会话已结束。"""
        if self.fp is None:            # 还没初始化完(指纹未置): 不下结论
            return not self.closed
        raw = _cfg()
        if self.adopted_tag is not None and self.adopted_tag != _right_tag():
            self._close("右臂调试会话已重新定标或结束,左臂沿用的 Δ 失效 —— "
                        "重新点「沿用右臂Δ」")
            return False
        # 带着才会过期: 整机挪了(底盘/升降/腰),锁存的 Δ 就不对了
        moved = (_body_moved(self.body, _body_sig())
                 if self.loop._shifted_wps else "")
        if moved:
            self._close(f"{moved}变了,定标时锁存的启动 Δ 已失效 —— "
                        "整机停稳后重新「开始调试」")
            return False
        if self._my_fp(raw) != self.fp:
            self._close("方案/PBVS 参考/闸门参数已变,调试会话失效 —— "
                        "请重新「开始调试」")
            return False
        if _actions_sig(raw, self.arm) != self.sig and not self.busy:
            try:
                self.relatch()
                self._say("路点有改动: 已按当前路点重算平移关节表")
            except Exception as e:                           # noqa: BLE001
                self.state, self.error = "failed", _err_text(e)
                self._say(f"重算平移关节表失败: {self.error} —— "
                          "修正该路点后点「重新定标」")
        return not self.closed

    def _target(self, raw, at):
        """读数对照的点: 最近一次「到这」的目标(还在表里),否则臂正停的点。
        返回 (行, 实跑位姿) 或 (None, None)。"""
        cands = []
        if self.focus:
            cands.append({"action": self.focus[0], "bin": self.focus[1],
                          "low": self.focus[2], "index": self.focus[3]})
        if at:
            cands.append(at)
        for c in cands:
            rp = self.run_pose(raw, c["action"], c["bin"], c["low"],
                               c["index"])
            if rp is not None:
                c = dict(c)
                c["id"] = _row_id(c["action"], c["bin"], c["low"], c["index"])
                return c, rp
        return None, None

    # ------------------------------------------------------------ 状态
    def status(self) -> dict:
        with self.lock:
            if self.closed or not self._ensure_fresh() or self.closed:
                return {"arm": self.arm, "state": "closed",
                        "reason": (LAST_EXIT.get(self.arm) or {}).get("reason")}
            raw = _cfg()
            gate = raw.get("gate") or {}
            out = {"arm": self.arm, "state": self.state, "busy": self.busy,
                   "error": self.error, "pbvs": self.pbvs, "hint": self.hint,
                   "calibrated_at": self.calibrated_at,
                   "adopted": self.adopted_tag is not None,
                   "can_adopt": bool(self.arm == "armleft" and self.pbvs
                                     and gate.get("share_startup")
                                     and gate.get("mode") == "startup"
                                     and self.state == "ready"
                                     and _right_applied() is not None
                                     and self.adopted_tag != _right_tag()),
                   "delta_mm": None, "rot_deg": None, "rot_axis": None,
                   "n_lists": 0, "run": {}, "at": None, "pose": None,
                   "target": None, "offset_mm": None, "offset_deg": None,
                   "lines": list(self.lines)[-25:]}
            table = self.loop._shifted_wps
            ap = self.loop._startup_applied if table else None
            if ap is not None and ap.get("off") is not None:
                out["delta_mm"] = [round(float(v) * 1000.0, 1)
                                   for v in ap["off"]]
                if ap.get("dR") is not None:
                    out["rot_deg"] = round(float(ap["dtheta"]), 2)
                    out["rot_axis"] = np.round(ap["daxis"], 2).tolist()
                out["n_lists"] = len(table)
            out["run"] = self._run_positions(raw)
            try:
                q = self._q_now()
                pos, quat = self._fk(q)
                out["pose"] = {
                    "pos_mm": [round(float(v) * 1000.0, 1) for v in pos],
                    "joints": [round(float(v), 2) for v in q]}
                at = self._at_row(raw)
                out["at"] = at
                tgt, tp = self._target(raw, at)
                if tp is not None:
                    out["target"] = tgt
                    out["offset_mm"] = [
                        round((float(pos[i]) - float(tp[0][i])) * 1000.0, 1)
                        for i in range(3)]
                    out["offset_deg"] = round(_rot_deg(quat, tp[1]), 2)
            except Exception:                               # noqa: BLE001
                pass        # 读不到臂(未连接/逆解环境缺): 只是不出读数
            return out

    def _close(self, reason: str, quiet: bool = False):
        with self.lock:
            if self.closed:
                return
            self.closed = True
            self.runner.abort_event.set()
            try:
                self.runner.runlog.line(f"[flow] 调试会话结束: {reason}")
            except Exception:                               # noqa: BLE001
                pass
            if not quiet:
                # 只记「自动退出」的原因,界面提示一次;手动退出/重开不记
                LAST_EXIT[self.arm] = {"at": flow_runlog.iso(),
                                       "reason": reason}
            self._close_reason = reason
            self._finish_close()

    def _finish_close(self):
        """会话已结束、且没有还在跑的动作线程了: 从会话表摘掉、关日志册。
        动作线程还在收尾时由它自己的 finally 调 —— 在那之前会话留在表里、
        check_idle 仍把它当「正在走」: 刚退出的那一段还没走完,不能马上开新会话
        (定标的第一下动作会和它撞)。"""
        th = self.thread
        if th is not None and th.is_alive() \
                and th is not threading.current_thread():
            return
        if SESSIONS.get(self.arm) is self:
            SESSIONS[self.arm] = None
        self.runner.runlog.close(
            f"调试会话结束: {getattr(self, '_close_reason', '')}")


# ===========================================================================
# 模块接口(app.py 调用)
# ===========================================================================
def check_idle(arm: str | None = None) -> None:
    """有调试动作(定标/到点)正在执行就抛 DebugBusy。arm=None 看两条臂 ——
    调试期间同一时间只动一条臂。"""
    for a, s in list(SESSIONS.items()):
        if s is None:
            continue
        if arm is not None and a != arm:
            continue
        if s.busy:          # 已点退出、但动作还在收尾的会话也在表里,同样算忙
            raise DebugBusy(
                f"点位调试动作正在执行({'左臂' if a == 'armleft' else '右臂'}),"
                "先等它走完或点「停」")


def start(arm, robot, owner, pbvs=None) -> dict:
    """开始(或重新开始)该臂的点位调试。pbvs 缺省=按方案配置(这一臂启动
    流水线时会做启动 PBVS 就带);显式 False=不开 PBVS,臂不动、Δ=0。
    带 PBVS 时定标在后台线程里跑(臂会动),这里立即返回。"""
    if arm not in flow_store.ARM_KEYS:
        raise ValueError(f"arm 必须是 {'/'.join(flow_store.ARM_KEYS)}")
    if pbvs is None:
        pbvs = expects_shift(_cfg(), arm)
    check_idle()
    old = SESSIONS.get(arm)
    if old is not None:
        old._close("重新开始调试", quiet=True)
    if arm == "armright":
        for s in list(SESSIONS.values()):
            if s is not None and s.adopted_tag is not None:
                s._close("右臂重新开始调试,左臂沿用的 Δ 已失效 —— "
                         "右臂定标完成后重新点「沿用右臂Δ」")
    s = DebugSession(arm, robot, owner, bool(pbvs))
    s._backup_scheme()
    try:
        with s.lock:
            raw = s._load_cfg()
            s.fp, s.sig = s._my_fp(raw), _actions_sig(raw, arm)
            if not pbvs:
                s._calibrate_arm(raw)
                s._finish_calib()
                SESSIONS[arm] = s
                return {"ok": True, "session": s.status()}
            s.busy, s.state = True, "calibrating"
    except Exception:
        s._close("调试会话没能启动", quiet=True)      # 没进会话表: 只收日志册
        raise
    # ⚠ 会话初始化完(指纹/签名/状态都就位)才放进会话表: 进表的那一刻起网页 1Hz 的
    #   状态轮询就会来查它。12-22 12:55 左臂会话刚进表、指纹还是 None 的那 ~30ms
    #   (正在备份方案文件)里被轮询查到, 当场判成"配置变了"关掉了 —— 用户看到
    #   "没点退出就退出了"。
    # 进表和起线程放在同一把锁里: 轮询/退出都要先拿这把锁, 看到它时线程句柄已就位
    # (否则恰好夹在中间的「退出」会先把它摘掉, 线程再照样起来)
    with s.lock:
        SESSIONS[arm] = s
        s.thread = threading.Thread(target=s._calibrate, daemon=True,
                                    name=f"flow-debug-{arm}")
        s.thread.start()
    return {"ok": True, "session": s.status()}


def goto(arm, action, bin_, low, index) -> dict:
    s = SESSIONS.get(arm)
    if s is None or s.closed:
        raise ValueError("该臂还没开始点位调试")
    return s.goto(action, bin_, low, index)


def stop(arm: str | None = None) -> dict:
    """软停调试动作: 走完当前这一段就停(与试跑的停止同语义)。"""
    n = 0
    for a, s in list(SESSIONS.items()):
        if s is None or s.closed or (arm is not None and a != arm):
            continue
        if s.busy:
            s.runner.abort_event.set()
            n += 1
    return {"ok": True, "stopped": n,
            "note": "已请求停止:走完当前这一段就停" if n
                    else "没有正在执行的调试动作"}


def exit(arm: str) -> dict:
    s = SESSIONS.get(arm)
    if s is None or s.closed:
        return {"ok": True, "note": "该臂没有调试会话"}
    s._close("退出调试", quiet=True)
    return {"ok": True}


def adopt(arm: str) -> dict:
    """左臂沿用右臂调试会话定标出的 Δ(『左臂沿用右臂启动误差』)。臂不动。"""
    if arm != "armleft":
        raise ValueError("只有左臂能沿用右臂定标出的 Δ")
    s = SESSIONS.get("armleft")
    if s is None or s.closed:
        raise ValueError("左臂还没开始点位调试")
    with s.lock:
        if s.busy:
            raise DebugBusy("左臂调试动作执行中,先等它走完或点「停」")
        s._ensure_fresh()
        if s.closed:
            raise ValueError("左臂调试会话已失效,请重新「开始调试」")
        if not s.pbvs:
            raise ValueError("左臂这次是「不开 PBVS」进的调试 —— 退出后用"
                             "「带 PBVS」重新开始,再沿用右臂 Δ")
        if _right_applied() is None:
            raise ValueError("右臂调试会话还没定标完成或没有 Δ —— "
                             "先点右臂「开始调试·带 PBVS」")
        try:
            s._adopt_right(_cfg())
        except Exception as e:                               # noqa: BLE001
            s.state, s.error = "failed", _err_text(e)
            s._say(f"沿用右臂 Δ 失败: {s.error}")
            raise ValueError(f"左臂沿用右臂 Δ 失败: {s.error}") from None
        s.sig = _actions_sig(_cfg(), arm)
        s.state, s.error = "ready", None
        s.calibrated_at = flow_runlog.iso()
        d = np.round(np.asarray(s.loop._startup_delta, float)
                     * 1000.0, 1).tolist()
        s._say(f"已沿用右臂 Δ={d}mm: 左臂全部路点已平移(臂没动)")
    return {"ok": True, "session": s.status()}


def brief(cfg: dict | None = None) -> dict:
    """界面用的一揽子状态: 哪些臂启动流水线会做 PBVS(expected)、各臂会话、
    最近一次自动退出的原因。"""
    raw = cfg or _cfg()
    out = {"expected": {a: expects_shift(raw, a)
                        for a in flow_store.ARM_KEYS},
           "gate_mode": (raw.get("gate") or {}).get("mode"),
           "sessions": {}, "last_exit": dict(LAST_EXIT)}
    for a, s in list(SESSIONS.items()):
        if s is None or s.closed:
            continue
        try:
            out["sessions"][a] = s.status()
        except Exception as e:                               # noqa: BLE001
            out["sessions"][a] = {"state": "failed", "error": _err_text(e)}
    return out


def adapt_record(arm, q, ep):
    """示教端点(加路点/覆盖)落盘前的钩子: 调试会话带 Δ 时把当前位姿换回
    示教系 —— 流水线下次定标平移后,臂就回到现在这个位置。没有会话/不带 Δ
    -> 原样返回。回程校验不过抛 ValueError(调用方不落盘)。"""
    s = SESSIONS.get(arm)
    q, ep = [float(v) for v in q], copy.deepcopy(ep)
    if s is None or s.closed:
        return q, ep, {"shifted": False}
    with s.lock:
        if s.busy:
            raise DebugBusy(f"{s.side}调试动作执行中,先等它走完或点「停」再记录")
        s._ensure_fresh()
        if s.closed or s.state != "ready" or not s.loop._shifted_wps:
            info = {"shifted": False}
            if not s.closed and s.pbvs and s.state != "ready":
                info["warn"] = "调试会话没就绪: 按当前位姿原样记录(没有扣 Δ)"
            return q, ep, info
        return s.unshift_record(q, ep)


def inject_shift(arm, loop) -> bool:
    """试跑带 Δ: 调试会话就绪且带 Δ 时,把会话的平移关节表交给这次试跑的
    ArmLoop(其余不变 —— 真空、到点等待照常,与流水线回放一致)。"""
    s = SESSIONS.get(arm)
    if s is None or s.closed:
        return False
    with s.lock:
        if s.busy or s.state != "ready":
            return False
        s._ensure_fresh()
        if s.closed or s.state != "ready" or not s.loop._shifted_wps:
            return False
        loop._shifted_wps = s.loop._shifted_wps
        loop._startup_delta = s.loop._startup_delta
        return True


def exit_all(reason: str = "流水线启动", quiet: bool = True) -> int:
    """结束全部会话(流水线启动前调: 流水线总会重新定标,调试锁存的 Δ
    不再有意义)。quiet=False 把原因记进 LAST_EXIT —— 网页提示"点位调试已自动
    结束: …"(底盘/升降/腰被挪动时用, 用户得知道为什么)。"""
    n = 0
    for s in list(SESSIONS.values()):
        if s is not None and not s.closed:
            s._close(reason, quiet=quiet)
            n += 1
    return n


def abort_all() -> None:
    """急停: 各会话的运动线程在下一个检查点以 _Abort 收尾。"""
    for s in list(SESSIONS.values()):
        if s is not None and not s.closed:
            s.runner.abort_event.set()
