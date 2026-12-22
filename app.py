# -*- coding: utf-8 -*-
"""天链机器人远程控制 FastAPI 后端(独立模块,无需 PySide6)。

直接运行:
    uvicorn app:app --host 0.0.0.0 --port 8001
或:
    ./run.sh

浏览器访问 http://<host>:8001/ 。

模块内含:
  - robot_client.py / slamtec_client.py   天链 :5000/:8000 + 思岚 REST 封装
  - ik_helper.py / ik_config.py            末端位姿逆解子进程
  - cartesian.py                           笛卡尔增量 + IK 折线规划
  - teach_store.py                         示教文件 JSON 持久化
  - services.py                            纯 Python 业务线程
  - app.py                                 FastAPI 入口
  - static/                                浏览器端 7 Tab
"""
from __future__ import annotations

import asyncio
import csv
import json
import math
import os
import signal
import subprocess
import threading
import time
from contextlib import asynccontextmanager
from pathlib import Path
from typing import Optional

# ik_helper 逆解用 URDF 钉死真机型号(见 ik_helper._resolve_urdf 注释):
# startup.yaml 配的 y2_p_ds_705vg 与 :8000 上报系(实测=y2_p_dt_710vg)不符。
os.environ.setdefault("IK_URDF_MODEL", "y2_p_dt_710vg")

import yaml
from fastapi import FastAPI, HTTPException, Query
from fastapi.middleware.cors import CORSMiddleware
from fastapi.responses import FileResponse, Response, StreamingResponse
from fastapi.staticfiles import StaticFiles
from pydantic import BaseModel

from cartesian import EndPoseFK, cartesian_delta_move, \
    cartesian_delta_move_ik, plan_cartesian_path
from ik_config import IK_HELPER, SYS_PYTHON
from robot_client import RobotError, TianlianRobot
from services import (AppState, CameraStreamService, ChassisService,
                      StatusPoller)
from slamtec_client import (SlamtecChassis, SlamtecError, action_finished,
                            action_result, reloc_area, relocalize_blocking)
from teach_store import TEACH_DIR, TeachFile

import pick_store
from depth_provider import DepthError, DepthProvider
from pick_flow import (PickJob, compute_align_residual, precheck_rows,
                       quat_to_rpy_deg, scan_once)

import flow_runlog
import flow_store
import flow_debug
import alert_center
import intervention
import resume_store
import speed_store
import cutter_client
from cutter_client import CutterError
from flow import (ArmLoop, FlowError, FlowRunner, fix_align_gate,
                  goto_align_ref, record_align_ref, test_align_gate)
import tour
import tour_store
from tour import TourDeps, TourError, TourRunner

STATE = AppState()

# FK 末端位姿快读(报告系;每台 robot 一份,静止时一次性标定安装偏移)
_END_POSE_FK = None

# 一步到位(吸取):深度取流单例 + 当前任务
_PICK_PROVIDER = DepthProvider()
_PICK_JOB: Optional[PickJob] = None
_PICK_LOCK = threading.Lock()

# 双臂流水线(与一步到位模块互斥: 都会动左臂/占相机租约)
_FLOW = FlowRunner()
# 告警中心里 owner="flow" 的恢复入口 = 这个**常驻**的 _FLOW(横幅「继续」/外部系统
# POST /api/alerts/resume 都经它放行流水线的挂起)。只在这里登记一次: 别的代码会
# 新建一次性的 FlowRunner(如单动作试跑),入口不能跟着"谁最后构造谁接管"
# (2026-12-10 事故: 试跑把入口顶掉,横幅「继续」点了不放行)。
alert_center.ALERTS.register_resumer("flow", _FLOW._resume_from_alert)
# 点位调试(2026-12-22)锁存的启动 Δ 只在整机不动时成立: 调试会话拿这份 1Hz 的
# 整机状态快照(底盘位姿/升降/腰)比对,底盘开走或升降动了就让会话失效
flow_debug.set_body_state_source(
    lambda: STATE.status_poller.snapshot() if STATE.status_poller else None)


def _yield_flow_depth_lease(role: str):
    """物料检测页要建深度会话前的让位(挂在 _PICK_PROVIDER.before_start 上)。
    流水线停线后,吸取相机的深度会话连同租约留在 _FLOW.cameras 里(下次启动
    免得 hub 再重启相机,见 FlowCameras.shutdown);这里让它放掉本角色的租约。
    流水线运行中轮不到这里 —— 物料检测接口早已 409。"""
    if _FLOW.running:
        return
    try:
        _FLOW.cameras.yield_lease(role)
    except Exception:                                 # noqa: BLE001
        pass


_PICK_PROVIDER.before_start = _yield_flow_depth_lease

_MAIN_LOOP = None        # uvicorn 主事件循环(lifespan 里记下): 告警中心的「重新启动」
                         # 要从工作线程调异步端点 flow_start,靠它回到主循环
_TEST_PLAY: dict = {}          # 单动作试跑 {"runner","loop","thread"}
_TEST_PLAY_LOCK = threading.Lock()

# 底盘流水线协作(2026-12-01): 底盘到站 → 双臂到位姿态 → 流水线 → 双臂离开姿态
# → 下一站。编排器 tour.py / 配置 tour_store.py;运行/暂停期间占用底盘、双臂和流水线。
TOUR_LOG_DIR = Path(__file__).resolve().parent / "logs" / "chassis_tour"
_TOUR = TourRunner(TOUR_LOG_DIR)

# pose_service 子进程(物料检测)
_POSE_PROC: Optional[subprocess.Popen] = None
_POSE_PORT = 7100
# 推理环境是 old 工程里的 venv(Jetson 版 torch + ultralytics, conda 装不了),
# 与 GUI 侧 app.py 的常量保持一致
POSE_YOLO_ENV_PY = "/home/user/tianlian/old/tianlian/yolo11_env/bin/python"
POSE_YOLO_ENV_SITE = ("/home/user/tianlian/old/tianlian/yolo11_env/"
                      "lib/python3.10/site-packages")
# 多检测模型: models/ 内 *.pt 可在网页热切换(海带 11-21 / 卫龙箱内 pose_v5 11-30 新增),
# 上次选择持久化在 active_model.txt, 物料检测页与双臂流水线吸料共用同一服务。
POSE_MODELS_DIR = Path(__file__).resolve().parent / "models"
POSE_POINTER_FILE = POSE_MODELS_DIR / "active_model.txt"
POSE_MODEL_LABELS = {          # 展示名; 未列出的文件直接显示文件名
    "weilong_pose_best.pt": "魔芋爽袋 896(卫龙 · 默认)",
    "weilong_pose_best_20261005_896.pt": "魔芋爽袋 896(10-05 备份)",
    "haidai_best.pt": "海带(凤池) 640 · 2026-11-21",
    "weilong_pose_v5_best.pt": "魔芋爽袋 箱内 960(pose_v5 · 11-27, conf≥0.5)",
    "weilong_pose_v6_best.pt": "魔芋爽袋 箱内 1280(pose_v6 · 12-04, conf≥0.5)",
}

# camera_bridge 子进程(ROS2 彩色话题直订阅 → 本地 HTTP 帧服务)。
# 走它拿原生 640×480 帧;固件 /imageCapture 会把 4:3 硬拉成 1920×1080(畸变),
# 只作兜底。端口与 GUI 侧一致,外部已在跑(如 GUI 起的)则直接复用。
_CAM_BRIDGE_PORT = 7101
_CAM_BRIDGE_PROC: Optional[subprocess.Popen] = None


def _cam_bridge_alive() -> bool:
    import urllib.request
    try:
        with urllib.request.urlopen(
                f"http://127.0.0.1:{_CAM_BRIDGE_PORT}/health",
                timeout=1.0) as r:
            return r.status == 200
    except Exception:                                  # noqa: BLE001
        return False


def _ensure_cam_bridge() -> dict:
    """确保相机桥接在跑(外部实例优先复用),返回状态描述。"""
    global _CAM_BRIDGE_PROC
    if _cam_bridge_alive():
        return {"ok": True, "external": True, "port": _CAM_BRIDGE_PORT}
    if _CAM_BRIDGE_PROC is not None and _CAM_BRIDGE_PROC.poll() is None:
        return {"ok": True, "starting": True, "port": _CAM_BRIDGE_PORT}
    script = Path(__file__).resolve().with_name("camera_bridge.py")
    if not script.is_file():
        return {"ok": False, "error": f"camera_bridge.py 不存在: {script}"}
    env = os.environ.copy()
    env.pop("PYTHONPATH", None)     # 清掉 webapp 环境残留,避免串版本
    env.pop("PYTHONHOME", None)
    # hub 固定在 domain 25;漏设会落在 0 上永远收不到帧(2026-10-28 实证)
    env.setdefault("ROS_DOMAIN_ID", "25")
    env.setdefault("ROS_LOCALHOST_ONLY", "0")
    # rclpy 只在 ROS2 环境的系统 Python 3.10 里可用(GUI 同款拉起方式)。
    # 2026-11-05 再叠 fd_ws overlay:桥内运动代理需要 fd_arm_api/fd_msgs
    # (follow action 直发,绕开 :8000 在 DDS 风暴下的 5 次往返)。
    cmd = (f"source /opt/ros/humble/setup.bash && "
           f"source ~/fd_ws/install/setup.bash && "
           f"exec /usr/bin/python3 {script} --port {_CAM_BRIDGE_PORT}")
    log_f = open(script.parent / "logs" / "camera_bridge.log", "ab")
    _CAM_BRIDGE_PROC = subprocess.Popen(["/bin/bash", "-c", cmd],
                                        env=env, stdout=log_f,
                                        stderr=subprocess.STDOUT)
    return {"ok": True, "pid": _CAM_BRIDGE_PROC.pid, "port": _CAM_BRIDGE_PORT}


def _stop_cam_bridge() -> None:
    global _CAM_BRIDGE_PROC
    p = _CAM_BRIDGE_PROC
    if p and p.poll() is None:
        try:
            p.send_signal(signal.SIGTERM)
            p.wait(timeout=3)
        except Exception:                              # noqa: BLE001
            try:
                p.kill()
            except Exception:                          # noqa: BLE001
                pass
    _CAM_BRIDGE_PROC = None


def _ensure_end_pose_fk(robot) -> "EndPoseFK":
    """末端位姿 FK 快读:首次用到时静止标定安装偏移(一次 :8000 读数),
    之后毫秒级出报告系位姿。每台 robot 一份(偏移随机不换)。"""
    global _END_POSE_FK
    if _END_POSE_FK is None or _END_POSE_FK.robot is not robot:
        _END_POSE_FK = EndPoseFK(robot)
    return _END_POSE_FK


# ===========================================================================
# Pydantic 请求体
# ===========================================================================
class ConnectBody(BaseModel):
    host: str
    web_port: int = 5000
    arm_port: int = 8000


class ChassisConnectBody(BaseModel):
    host: str
    port: int = 1448


class LiftMoveBody(BaseModel):
    distance: float
    speed: float = 0.02
    direction: int = 0


class LiftVelocityBody(BaseModel):
    direction: int
    speed: float = 0.02


class WaistBody(BaseModel):
    angle: float


class ArmPowerBody(BaseModel):
    robot_name: str = "both"
    speed: int = 15


class PoseSaveBody(BaseModel):
    arm: str
    name: str


class PoseGotoBody(BaseModel):
    arm: str
    name: str
    speed: Optional[int] = None       # None=该臂全局速度(顶栏)
    timeout: float = 90.0


class PoseDeleteBody(BaseModel):
    arm: str
    name: str


class ChassisMoveToBody(BaseModel):
    x: float
    y: float
    yaw: Optional[float] = None
    precise: bool = True
    mode: int = 0
    speed_ratio: Optional[float] = None   # 0.1~1,本次导航速度比例(None=不限制)
    slowdown: bool = False                # 到点减速:离目标 slow_dist 内压全局速度
    slow_dist: float = 0.5                # 开始减速的距离(m)
    slow_speed: float = 0.2               # 末段速度(m/s)


class ChassisJoystickBody(BaseModel):
    direction: Optional[int] = None
    theta: Optional[float] = None
    duration_ms: int = 500


class ChassisRotateBody(BaseModel):
    angle_rad: float


class ChassisGoHomeBody(BaseModel):
    dock: bool = True


class ChassisSetPoseBody(BaseModel):
    x: float
    y: float
    yaw: Optional[float] = None    # 缺省保持当前朝向


class ChassisRelocalizeBody(BaseModel):
    rotate: bool = False           # False=静止重定位(默认,车不动) / True=原地旋转(本机固件实测不转)
    timeout_s: float = 20.0        # 超时(秒):底盘做不成时会一直挂着,到时由 webapp 取消
    area_half_m: float = 2.0       # 可信区域半边长(米),以当前估计位置为中心;0=全图


class ChassisMappingBody(BaseModel):
    enable: bool


class ChassisMaxSpeedBody(BaseModel):
    max_moving_speed: float    # m/s,厂商上限 3.0


class ChassisTracksBody(BaseModel):
    tracks: list[dict] = []    # [{name, points: [{x, y, yaw?}]}]


class ChassisPoiBody(BaseModel):
    name: str
    x: float
    y: float
    yaw: Optional[float] = None


class ChassisPoiEditBody(ChassisPoiBody):
    id: str


class ChassisPoiIdBody(BaseModel):
    id: str


class ChassisPoiImportBody(BaseModel):
    pois: list[dict]          # [{name, x, y, yaw?}]


class CameraStartBody(BaseModel):
    cam: str
    interval_ms: int = 1000


class CartJogBody(BaseModel):
    arm: str                                  # armleft / armright
    axis: str                                  # x / y / z
    distance: float                            # 米
    frame: str = "base"                        # base / tool
    speed: Optional[int] = None               # None=该臂全局速度(顶栏)
    step_m: float = 0.02


class CartRotateBody(BaseModel):
    arm: str
    axis: str                                  # rx / ry / rz
    angle_deg: float
    frame: str = "base"
    speed: Optional[int] = None               # None=该臂全局速度(顶栏)


class CartMoveToBody(BaseModel):
    arm: str
    pos: list[float]                           # [x, y, z] 米
    rpy: list[float]                           # [roll, pitch, yaw] 度
    speed: Optional[int] = None               # None=该臂全局速度(顶栏)
    timeout: float = 30.0


class GripperBody(BaseModel):
    side: str                                  # armleft / armright
    position: float                            # 0=闭合, 1000=张开
    speed: int = 500


class TeachSaveBody(BaseModel):
    kind: str                                  # joint_teach / cartesian_teach
    name: str
    arm: str
    speed: Optional[int] = None               # None=该臂全局速度(顶栏)
    points: list[dict]


class TeachPlayBody(BaseModel):
    name: str
    arm: str
    speed: Optional[int] = None               # None=该臂全局速度(顶栏)


class PoseDetectBody(BaseModel):
    cam: str = "left"
    conf: float = 0.25


class SpeedBody(BaseModel):
    armleft: Optional[int] = None
    armright: Optional[int] = None


# ===========================================================================
# 工具
# ===========================================================================
async def _call(fn, *args, **kwargs):
    return await asyncio.to_thread(fn, *args, **kwargs)


def _err(msg: str, code: int = 400) -> HTTPException:
    return HTTPException(status_code=code, detail=msg)


def _is_preempted(msg: str) -> bool:
    """轨迹被更新的目标抢占(厂商日志详情=preempted)。

    点动/连续操作里,新指令取消旧指令是正常语义:被取消的那次请求会以
    失败返回,但手臂实际在执行新指令——不算错误。"""
    m = msg or ""
    low = m.lower()
    return "preempt" in low or "抢占" in m or "取消" in m


def _normalize_arm(s: str) -> str:
    s = (s or "").strip().lower()
    if s in ("armleft", "左臂", "left"):
        return "armleft"
    if s in ("armright", "右臂", "right"):
        return "armright"
    raise _err("arm 必须是 armleft/armright")


def _speed_of(arm: str, explicit: Optional[int] = None) -> int:
    """速度解析: 请求显式给值用显式值,否则取该臂的全局速度(顶栏)。"""
    if explicit is not None:
        return max(1, min(100, int(explicit)))
    return speed_store.get_speed(arm)


# ---- 底盘流水线协作互锁(仅协作启动后生效;未启动时对既有接口零影响) ----
def _tour_guard():
    """协作运行中: 拒绝会与协作抢底盘/臂/流水线的手动操作。
    暂停中放行(人工处理卡滞: 点动、升降、阀、改参数都行)。"""
    if _TOUR.running:
        raise _err("底盘流水线协作运行中,先 ⏸暂停 或 ■终止 协作", 409)


def _tour_guard_active():
    """协作运行或暂停中一律拒绝: 会自己跑一段的长任务(流水线/试跑/巡逻/
    一步到位)和换方案 —— 恢复协作时不让它撞上正忙着的流水线或被换掉的方案。"""
    if _TOUR.active:
        raise _err("底盘流水线协作进行中(运行/暂停),先 ■终止 协作", 409)


def _tour_guard_arm():
    """臂运动: 运行中拒绝;暂停中仅当停在「行驶/到位校验」步时拒绝 ——
    那时两臂已收好正等着行驶,不许再动。"""
    if _TOUR.running:
        raise _err("底盘流水线协作运行中,先 ⏸暂停 或 ■终止 协作", 409)
    if _TOUR.arm_manual_blocked:
        raise _err("协作暂停中且双臂已收好待行驶,请勿手动动臂"
                   "(确需动臂先 ■终止协作)", 409)


def _tour_guard_chassis():
    """底盘运动: 运行中拒绝;暂停中仅当停在「行驶/到位校验」步(臂已收好)
    时放行,便于人工遥控脱困;其余暂停点臂可能伸在外面,一律拒绝。"""
    if _TOUR.active and not _TOUR.chassis_manual_ok:
        raise _err("底盘流水线协作进行中(双臂可能未收回),禁止手动移动底盘;"
                   "需要先 ■终止协作", 409)


# ===========================================================================
# 生命周期
# ===========================================================================
@asynccontextmanager
async def lifespan(app: FastAPI):
    global _MAIN_LOOP
    _MAIN_LOOP = asyncio.get_running_loop()    # 告警中心的「重新启动」从工作线程回到主循环用
    threading.Thread(target=_auto_resume, name="auto_resume",
                     daemon=True).start()
    yield
    _TOUR.shutdown()               # 协作在跑: 停运行线程,行驶中先取消导航
    _stop_pose_proc()
    _PICK_PROVIDER.shutdown()      # 释放深度租约
    STATE.shutdown()
    _stop_pose_proc()
    _stop_cam_bridge()


app = FastAPI(title="天链机器人远程控制", version="0.1.0", lifespan=lifespan)
app.add_middleware(
    CORSMiddleware,
    allow_origins=["*"],
    allow_methods=["*"],
    allow_headers=["*"],
)


# ===========================================================================
# 健康
# ===========================================================================
@app.get("/api/health")
def health():
    pose_alive = _POSE_PROC.poll() is None if _POSE_PROC else False
    return {
        "ok": True,
        "robot_connected": STATE.robot is not None,
        "chassis_connected": STATE.chassis_obj is not None,
        "camera_active": STATE.camera.active_cams() if STATE.camera else [],
        "pose_service_alive": pose_alive,
        "ik_helper_present": IK_HELPER.is_file() and Path(SYS_PYTHON).is_file(),
        # 人工干预信号(如整箱某袋直线规划不可达): None=无待处理信号
        # (12-09 起 = 告警中心里最严重的那条警报;全量看 alerts / GET /api/alerts)
        "intervention": intervention.HUB.active_signal(),
        # 流水线正挂起等人工确认: None=没在等(外部系统据此调
        # POST /api/flow/manual_check/resume 放行)
        "flow_hold": _FLOW.manual_check_hold(),
        # 告警摘要(2026-12-09): 各级活跃条数 + 暂停中的环节(为空=没有暂停)
        "alerts": {
            "alarm": [s["code"] for s in alert_center.ALERTS.active("alarm")],
            "warn": [s["code"] for s in alert_center.ALERTS.active("warn")],
            "paused": [{"signal_id": h["signal_id"], "owner": h.get("owner"),
                        "arm": h.get("arm"), "action": h.get("action"),
                        "code": h.get("code")}
                       for h in alert_center.ALERTS.holds()],
        },
    }


# ===========================================================================
# 人工干预信号(2026-12-04)—— 兼容接口。12-09 起实现在告警中心(alert_center.py),
# 新接口是下面的 /api/alerts*;这里保留旧路径与旧字段给已有接线:
#   GET  /api/intervention            active(布尔)/signal(最严重的一条)/history/flow_hold
#                                     + 12-09 新增: alerts(全部活跃)/paused(暂停中的)
#   POST /api/intervention/ack        消最严重的一条(暂停中的不能只消警)
#   POST /api/intervention/test|webhook
# ===========================================================================
class InterventionAckBody(BaseModel):
    signal_id: Optional[int] = None   # 给了且与当前活跃信号不符 → 不清除
    note: str = ""


class InterventionHookBody(BaseModel):
    webhook_url: str = ""             # 留空=关闭


@app.get("/api/intervention")
def intervention_get():
    out = intervention.HUB.status()
    snap = alert_center.ALERTS.snapshot()
    # 12-09 新增字段(多信号并存 / 暂停清单);旧字段 active/signal/history 原样保留
    out["alerts"] = snap["active"]
    out["paused"] = snap["paused"]
    # 流水线正因这条信号挂起等人工确认(横幅据此显示「继续」而不是「已处理」)
    out["flow_hold"] = _FLOW.manual_check_hold()
    return out


@app.post("/api/intervention/ack")
def intervention_ack(body: InterventionAckBody):
    return intervention.HUB.ack(acked_by="operator", note=body.note or "",
                                signal_id=body.signal_id)


@app.post("/api/intervention/test")
def intervention_test():
    """发一条测试信号(code=test),用于验证外部接线;同样需要 ack 才消。"""
    return intervention.HUB.emit(code="test", source="manual",
                                 arm="armleft", bag=None,
                                 message="【测试】人工干预信号通道验证 —— "
                                         "点『已处理』清除")


@app.post("/api/intervention/webhook")
def intervention_webhook(body: InterventionHookBody):
    """配置 webhook(触发信号时 POST JSON 到该地址);留空关闭。"""
    try:
        url = intervention.HUB.set_webhook(body.webhook_url or "")
    except (ValueError, OSError) as e:
        raise _err(str(e), 400)
    return {"ok": True, "webhook_url": url}


# ===========================================================================
# 告警中心(2026-12-09,alert_center.py): 全系统警报 + 暂停/恢复的对外接口。
# 任何模块遇到需要人知道的事只调一次 ALERTS.raise_alert;外部系统(调度/上位机/
# 声光报警)只需接这三个:
#   GET  /api/alerts          {active:[…按严重程度排], paused:[…暂停中的], history,
#                             webhook_url}  —— 轮询它,或配 webhook 被动接收
#   POST /api/alerts/resume   {signal_id?, owner?, arm?, note} 放行暂停中的环节:
#                             流水线挂起 → 「继续」(重扫/重发这一步/跳过这袋);
#                             启动被裁剪机构拦下 → 按原参数重新启动
#   POST /api/alerts/ack      {signal_id?|key?, note} 消一条警报(都不给=最严重的)
#   POST /api/alerts/test     {level: warn|alarm}  测试信号
#   POST /api/alerts/webhook  {webhook_url}  留空=关闭;每条信号 raised/cleared 时
#                             POST {"event": …, …信号字段}
# 进程内: alert_center.ALERTS.raise_alert(…) / register_resumer(owner, fn)。
# ===========================================================================
class AlertResumeBody(BaseModel):
    signal_id: Optional[int] = None   # 给了且与当前暂停的信号不符 → 不放行
    owner: Optional[str] = None       # 只放行某个环节: flow=流水线挂起 /
                                      # flow_restart=启动被拦后的重新启动
    arm: Optional[str] = None         # 只放行某一臂的挂起
    note: str = ""


class AlertAckBody(BaseModel):
    signal_id: Optional[int] = None   # signal_id / key 都不给 = 最严重的那条
    key: Optional[str] = None         # 条件型预警的身份(如 pick_low_material)
    note: str = ""


class AlertTestBody(BaseModel):
    level: str = "alarm"              # warn(黄,不停机) / alarm(红)
    code: str = "test"


@app.get("/api/alerts")
def alerts_get():
    return alert_center.ALERTS.snapshot()


@app.post("/api/alerts/resume")
def alerts_resume(body: Optional[AlertResumeBody] = None):
    """放行暂停中的环节(网页横幅「继续」也走这里)。筛选条件取交集,都不给=全部。
    回执 {resumed, results:[…], note}: 没放行时 note 说明原因(机构还在动 /
    信号对不上 / 当前没有暂停)。"""
    body = body or AlertResumeBody()
    return alert_center.ALERTS.resume(
        signal_id=body.signal_id, owner=body.owner, arm=body.arm,
        note=body.note or "")


@app.post("/api/alerts/ack")
def alerts_ack(body: Optional[AlertAckBody] = None):
    """消一条警报。暂停中的信号不能只消(会留下没人放行的暂停)→ 不消并在
    skipped_held 里点名,请改用 resume。"""
    body = body or AlertAckBody()
    c = alert_center.ALERTS
    if body.signal_id is None and body.key is None:
        return c.ack(acked_by="operator", note=body.note or "")
    return c.clear(signal_id=body.signal_id, key=body.key, by="operator",
                   note=body.note or "", why="acked")


@app.post("/api/alerts/test")
def alerts_test(body: Optional[AlertTestBody] = None):
    """发一条测试信号,验证横幅/声音/webhook/外部接线。"""
    body = body or AlertTestBody()
    level = body.level if body.level in alert_center.LEVELS else "alarm"
    if level == "warn":
        msg = "【测试】预警通道验证(黄色,不停机) —— 点「知道了」清除"
    else:
        msg = "【测试】警报通道验证(红色) —— 点「已处理」清除"
    return alert_center.ALERTS.raise_alert(
        level=level, code=body.code or "test", source="manual", arm="armleft",
        title="测试信号", message=msg)


@app.post("/api/alerts/webhook")
def alerts_webhook(body: InterventionHookBody):
    try:
        url = alert_center.ALERTS.set_webhook(body.webhook_url or "")
    except (ValueError, OSError) as e:
        raise _err(str(e), 400)
    return {"ok": True, "webhook_url": url}


@app.post("/api/intervention/ack")
def intervention_ack(body: InterventionAckBody):
    return intervention.HUB.ack(acked_by="operator", note=body.note or "",
                                signal_id=body.signal_id)


@app.post("/api/intervention/test")
def intervention_test():
    """发一条测试信号(code=test),用于验证外部接线;同样需要 ack 才消。"""
    return intervention.HUB.emit(code="test", source="manual",
                                 arm="armleft", bag=None,
                                 message="【测试】人工干预信号通道验证 —— "
                                         "点『已处理』清除")


@app.post("/api/intervention/webhook")
def intervention_webhook(body: InterventionHookBody):
    """配置 webhook(触发信号时 POST JSON 到该地址);留空关闭。"""
    try:
        url = intervention.HUB.set_webhook(body.webhook_url or "")
    except (ValueError, OSError) as e:
        raise _err(str(e), 400)
    return {"ok": True, "webhook_url": url}


# ===========================================================================
# 机器人连接
# ===========================================================================
@app.post("/api/connect")
async def connect_robot(body: ConnectBody):
    STATE.disconnect_robot()
    robot = TianlianRobot(body.host, body.web_port, body.arm_port)
    try:
        ok = await _call(robot.ping_web)
    except RobotError as e:
        raise _err(f"整机网关不可达: {e}", 502)
    if not ok:
        raise _err("整机网关 / 返回非 ok", 502)
    arm_ok = False
    try:
        arm_ok = await _call(robot.ping_arm)
    except RobotError:
        arm_ok = False
    robot._end_pose_hook = _ensure_end_pose_fk(robot).pose
    STATE.robot = robot
    STATE.status_poller = StatusPoller(robot)
    STATE.status_poller.start()
    STATE.camera = CameraStreamService(robot, bridge_ensure=_ensure_cam_bridge)
    # 相机桥接独立于固件连接(直订 ROS 话题),连接整机时顺手确保在跑
    bridge = _ensure_cam_bridge()
    resume_store.save_connect(body.host, body.web_port, body.arm_port)
    return {"ok": True, "host": body.host, "web_port": body.web_port,
            "arm_port": body.arm_port, "arm_ok": arm_ok, "cam_bridge": bridge}


@app.post("/api/disconnect")
def disconnect_robot():
    _tour_guard_active()
    STATE.disconnect_robot()
    return {"ok": True}


# ===========================================================================
# 开机自恢复: 自动重连上次整机 + 恢复相机预览(resume_data/session.json)
# ===========================================================================
_RESUME_RETRY_S = 5.0
_RESUME_MAX_TRIES = 60          # ~5 分钟,等整机网关随开机就绪


def _auto_resume() -> None:
    """启动线程:恢复上次会话。只跑一次,用户先手动连上则以手动为准;
    全部失败则静默退出,等用户手动连接(痕迹在 webapp.log)。"""
    conn = resume_store.get_connect()
    if conn is None:
        return
    for i in range(_RESUME_MAX_TRIES):
        if STATE.robot:
            break
        try:
            robot = TianlianRobot(**conn)
            if robot.ping_web():
                robot._end_pose_hook = _ensure_end_pose_fk(robot).pose
                STATE.robot = robot
                STATE.status_poller = StatusPoller(robot)
                STATE.status_poller.start()
                STATE.camera = CameraStreamService(
                    robot, bridge_ensure=_ensure_cam_bridge)
                print(f"[auto-resume] 整机已自动连接 {conn['host']}"
                      f"(第 {i + 1} 次尝试)", flush=True)
                break
        except Exception:                            # noqa: BLE001
            pass                                     # 网关未就绪,继续等
        time.sleep(_RESUME_RETRY_S)
    if not STATE.camera:
        return
    _ensure_cam_bridge()
    for cam, interval_ms in resume_store.get_cams().items():
        try:
            STATE.camera.start(cam, interval_ms)
            print(f"[auto-resume] 相机 {cam} 预览已恢复"
                  f"(interval {interval_ms}ms)", flush=True)
        except Exception as e:                        # noqa: BLE001
            print(f"[auto-resume] 相机 {cam} 恢复失败: {e}", flush=True)
    # 检测服务若已被 systemd 拉起, 把模型对齐到上次网页选择(热切换自愈)
    threading.Thread(target=_pose_align_model, daemon=True).start()


# ===========================================================================
# 状态
# ===========================================================================
@app.get("/api/status")
def get_status():
    if not STATE.status_poller:
        raise _err("机器人未连接", 409)
    return STATE.status_poller.snapshot()


@app.get("/api/status/stream")
async def status_stream():
    async def gen():
        while True:
            if not STATE.status_poller:
                yield "event: disconnect\ndata: {}\n\n"
                await asyncio.sleep(1.0)
                continue
            snap = STATE.status_poller.snapshot()
            yield f"data: {json.dumps(snap, ensure_ascii=False)}\n\n"
            await asyncio.sleep(1.0)
    return StreamingResponse(gen(), media_type="text/event-stream")


# ===========================================================================
# 全局速度(双臂分别)—— 顶栏唯一入口,所有臂运动默认取这里
# ===========================================================================
@app.get("/api/speed")
def speed_get():
    return speed_store.get_speeds()


@app.post("/api/speed")
def speed_set(body: SpeedBody):
    return {"ok": True, "speeds": speed_store.set_speeds(
        {"armleft": body.armleft, "armright": body.armright})}


# ===========================================================================
# 机械臂
# ===========================================================================
@app.post("/api/arm/power_on")
async def arm_power_on(body: ArmPowerBody):
    _tour_guard_arm()
    if not STATE.robot:
        raise _err("机器人未连接", 409)
    try:
        return await _call(STATE.robot.arm_power_on, body.robot_name, body.speed)
    except RobotError as e:
        raise _err(str(e), 502)


@app.post("/api/arm/power_off")
async def arm_power_off(body: ArmPowerBody):
    _tour_guard_arm()
    if not STATE.robot:
        raise _err("机器人未连接", 409)
    try:
        return await _call(STATE.robot.arm_power_off, body.robot_name)
    except RobotError as e:
        raise _err(str(e), 502)


def _patrol_stop_flag():
    """只置巡逻停止标志,不碰底盘(急停处理函数自己会取消底盘动作)。"""
    st = PATROL.get("st")
    if st and st.get("running"):
        st["stop"] = True


@app.post("/api/arm/emergency_stop")
async def arm_emergency_stop():
    _TOUR.abort("急停")                     # 协作终止(不可恢复),运行线程随即退出
    _FLOW.abort("急停")                     # 流水线在段边界停下
    # 巡逻(2026-12-01 顺带加固): 急停要连巡逻一起停 —— 否则下面取消动作会被
    # _patrol_wait_action 当成"该段已完成"而继续去下一点
    _patrol_stop_flag()
    if _PICK_JOB is not None and not _PICK_JOB._done:
        _PICK_JOB.abort_event.set()
    if _TEST_PLAY.get("runner") is not None:
        _TEST_PLAY["runner"].abort_event.set()
    flow_debug.abort_all()                 # 点位调试的定标/到点线程同样收尾
    if STATE.robot:
        await _call(STATE.robot.arm_stop_all)
        try:
            await _call(STATE.robot.lift_stop)
        except RobotError:
            pass
    if STATE.chassis_obj:
        try:
            await _call(STATE.chassis_obj.cancel_action)
        except SlamtecError:
            pass
    return {"ok": True}


# ===========================================================================
# 升降
# ===========================================================================
@app.get("/api/lift/info")
async def lift_info():
    if not STATE.robot:
        raise _err("机器人未连接", 409)
    try:
        return {"position_m": await _call(STATE.robot.lift_info)}
    except RobotError as e:
        raise _err(str(e), 502)


@app.post("/api/lift/move")
async def lift_move(body: LiftMoveBody):
    _tour_guard()
    _dbg_body_moved("升降移动")
    if not STATE.robot:
        raise _err("机器人未连接", 409)
    try:
        return await _call(STATE.robot.lift_move_position,
                           body.distance, body.speed, body.direction)
    except RobotError as e:
        raise _err(str(e), 502)


@app.post("/api/lift/velocity")
async def lift_velocity(body: LiftVelocityBody):
    _tour_guard()
    _dbg_body_moved("升降移动")
    if not STATE.robot:
        raise _err("机器人未连接", 409)
    try:
        return await _call(STATE.robot.lift_move_velocity,
                           body.direction, body.speed)
    except RobotError as e:
        raise _err(str(e), 502)


@app.post("/api/lift/stop")
async def lift_stop():
    if not STATE.robot:
        raise _err("机器人未连接", 409)
    try:
        return await _call(STATE.robot.lift_stop)
    except RobotError as e:
        raise _err(str(e), 502)


@app.post("/api/lift/homing")
async def lift_homing():
    _tour_guard()
    _dbg_body_moved("升降回零")
    if not STATE.robot:
        raise _err("机器人未连接", 409)
    try:
        return await _call(STATE.robot.lift_homing)
    except RobotError as e:
        raise _err(str(e), 502)


@app.post("/api/lift/clear_error")
async def lift_clear_error():
    if not STATE.robot:
        raise _err("机器人未连接", 409)
    try:
        return await _call(STATE.robot.lift_clear_error)
    except RobotError as e:
        raise _err(str(e), 502)


# ===========================================================================
# 腰 / 头关节
# ===========================================================================
@app.post("/api/waist/move")
async def waist_move(body: WaistBody):
    _tour_guard()
    _dbg_body_moved("腰关节转动")
    if not STATE.robot:
        raise _err("机器人未连接", 409)
    try:
        return await _call(STATE.robot.move_joint_waist_head,
                           "waist", body.angle, 15.0, 0)
    except RobotError as e:
        raise _err(str(e), 502)


@app.post("/api/head/move")
async def head_move(body: WaistBody):
    _tour_guard()
    if not STATE.robot:
        raise _err("机器人未连接", 409)
    try:
        return await _call(STATE.robot.move_joint_waist_head,
                           "head", body.angle, 15.0, 0)
    except RobotError as e:
        raise _err(str(e), 502)



class JointJogBody(BaseModel):
    arm: str                                   # armleft / armright
    joint: int                                 # 0..6
    delta: float                               # 本次增量(度),可正可负
    speed: Optional[int] = None               # None=该臂全局速度(顶栏)
    absolute: Optional[float] = None           # 直接给目标角(优先于 delta)


# 软限位:机械臂 7 关节不绝对禁止旋转,这里只防缠绕/撞限位
JOINT_SOFT_LIMIT_DEG = 175.0

# jog 游标: arm -> {"q": [7 floats], "locked": bool}
#
# 为什么需要游标:伺服有执行时间,每次请求读回的反馈角滞后于上一拍的目标。
# 若按「反馈角 + delta」累加,反馈永远追不上命令 → 原地抖动/不动。
# 游标保存"已命令到的位置",在它之上继续累加,才能真正连续走。
#
# 重同步策略(关键):按住期间 commanded 必然领先 feedback,这是正常的,
# 不能拿 lag 当重同步判据 —— 否则每拍都"重同步"回滞后的反馈,造成抖动。
# 正确判据是「是否有人在游标之外动过」:
#   - 前端按住开始 / 绝对定位 / jog_reset 时,显式置 locked 标记该臂已接管;
#     locked 期间一律以游标为准,不因 lag 重同步。
#   - 若命令下发后失败,解锁让下一拍按反馈重新起步。
#   - unlocked(空闲)且首次调用时,用反馈初始化游标。
_JOG: dict[str, dict] = {}
_JOG_LOCK = threading.Lock()


def _jog_cursor(arm: str) -> dict:
    with _JOG_LOCK:
        return _JOG.setdefault(arm, {"q": None, "locked": False})


def _jog_reset(arm: str) -> None:
    """丢弃游标。下一拍从实时反馈重新起步。"""
    with _JOG_LOCK:
        _JOG.pop(arm, None)


def _jog_actual(arm: str) -> list[float]:
    """读实时反馈角,失败抛 RobotError。"""
    joints = STATE.robot.get_joint_angles()
    if not isinstance(joints, dict) or arm not in joints:
        raise RobotError(f"关节数据中找不到 {arm}(机械臂可能未上电)")
    arr = list(joints[arm])
    if len(arr) < 7:
        raise RobotError(f"关节数据长度异常({len(arr)})")
    return [float(v) for v in arr[:7]]


def _joints_cached(arm: str, max_age_ms: int = 1000) -> tuple[list[float], int] | None:
    """从 camera_bridge 的 /joint_states(100Hz)订阅缓存读关节角。

    返回 (deg×7, age_ms);桥不在/数据过旧/缺关节 → None,调用方回退
    :8000 阻塞读。DDS 风暴期 :8000 服务往返劣化到 0.6~5s,而话题推送
    不受影响(2026-11-05 实测 hz=100 std 0.3ms),高频点动改走这里。
    """
    import urllib.request
    try:
        with urllib.request.urlopen(
                f"http://127.0.0.1:{_CAM_BRIDGE_PORT}/joints",
                timeout=0.5) as r:
            data = json.loads(r.read().decode())
    except Exception:                                      # noqa: BLE001
        return None
    if not data.get("ok"):
        return None
    age = data.get("age_ms")
    deg = data.get("left_deg" if arm == "armleft" else "right_deg")
    if age is None or age < 0 or age > max_age_ms:
        return None
    if not isinstance(deg, list) or len(deg) < 7:
        return None
    return [float(v) for v in deg[:7]], int(age)


@app.post("/api/arm/joint_jog")
async def arm_joint_jog(body: JointJogBody):
    """单关节点动:前端按住时以固定周期连续调用,松手停发。

    delta 模式基于 jog 游标累加(不受反馈滞后影响),absolute 模式直接
    给目标角并重同步游标。

    关节角来源(2026-11-05):游标锁定期间不读 :8000(游标即基准),
    反馈角仅用于展示,优先取 camera_bridge 的 /joint_states 100Hz 订阅
    缓存(本地毫秒级);起步/游标失效时,新鲜缓存(≤150ms)可直接当
    反馈起步,拿不到才回退 :8000 阻塞读(风暴期 0.6~5s)。
    """
    _tour_guard_arm()
    if not STATE.robot:
        raise _err("机器人未连接", 409)
    arm = _normalize_arm(body.arm)
    _dbg_guard(arm)
    if not 0 <= body.joint <= 6:
        raise _err("joint 必须是 0..6")

    cur = _jog_cursor(arm)
    with _JOG_LOCK:
        locked = bool(cur["q"]) and cur["locked"]

    cached = await _call(_joints_cached, arm)     # (deg, age) 或 None
    actual: list[float] | None = None
    if locked:
        src = "cursor"                            # 反馈仅展示,允许旧一些
        if cached:
            actual = cached[0]
    elif cached and cached[1] <= 150:             # 起步:只信新鲜缓存
        actual = cached[0]
        src = "bridge"
    else:
        try:
            actual = await _call(_jog_actual, arm)
        except RobotError as e:
            raise _err(f"读关节角失败: {e}", 502)
        src = "arm_http"

    cur = _jog_cursor(arm)
    with _JOG_LOCK:
        first_touch = cur["q"] is None
        # 未被接管(空闲) → 以反馈为准起步
        q = list(cur["q"]) if (cur["q"] and cur["locked"]) else None

    if q is None:
        if actual is None:
            # 竞态兜底:peek 时游标还在,取锁时被并发清掉且缓存又没值
            try:
                actual = await _call(_jog_actual, arm)
            except RobotError as e:
                raise _err(f"读关节角失败: {e}", 502)
            src = "arm_http"
        q = list(actual)

    with _JOG_LOCK:
        cur = _jog_cursor(arm)
        if body.absolute is not None:
            target = float(body.absolute)
        else:
            target = q[body.joint] + float(body.delta)

        lo, hi = -JOINT_SOFT_LIMIT_DEG, JOINT_SOFT_LIMIT_DEG
        clamped = max(lo, min(hi, target))
        at_limit = (clamped != target) or abs(q[body.joint]) >= hi - 0.5

        q[body.joint] = clamped
        cur["q"] = q
        cur["locked"] = True      # 本次调用接管,后续按游标累加

    try:
        await _call(STATE.robot.move_robotarm_traj, arm, [q], 1, 20.0,
                    _speed_of(arm, body.speed))
    except RobotError as e:
        if _is_preempted(str(e)):
            # 被下一拍/新目标抢占:不算失败,游标保持(新指令在它之上继续)
            return {"ok": True, "arm": arm, "joint": body.joint,
                    "commanded_deg": round(clamped, 3),
                    "actual_deg": (round(actual[body.joint], 3)
                                   if actual else None),
                    "lag_deg": (round(clamped - actual[body.joint], 3)
                                if actual else None),
                    "at_limit": at_limit, "from_feedback": first_touch,
                    "src": src, "preempted": True}
        # 下发失败:解锁,让下一拍按反馈重新起步,避免游标越飘越远
        with _JOG_LOCK:
            _JOG.pop(arm, None)
        raise _err(str(e), 502)

    return {
        "ok": True,
        "arm": arm,
        "joint": body.joint,
        "commanded_deg": round(clamped, 3),   # 已命令到的位置(游标)
        # 实时反馈(缓存不可用时为 null,不代表失败)
        "actual_deg": round(actual[body.joint], 3) if actual else None,
        "lag_deg": (round(clamped - actual[body.joint], 3)
                    if actual else None),
        "at_limit": at_limit,
        "from_feedback": first_touch,
        "src": src,        # cursor=游标 / bridge=话题缓存 / arm_http=:8000
    }


@app.post("/api/arm/jog_reset")
def arm_jog_reset(arm: str = Query("armleft")):
    """丢弃 jog 游标,下次点动从实时反馈重新起步。

    前端在「开始按住」时调用一次,确保不会接着上一次按住的目标继续走;
    松手时也调用,使机械臂停在上次命令的位置,而不是继续累加。
    """
    arm_n = _normalize_arm(arm)
    _jog_reset(arm_n)
    return {"ok": True, "arm": arm_n}


@app.get("/api/arm/joints")
async def arm_joints(arm: str = Query("armleft")):
    """读关节角(只读):优先 /joint_states 话题缓存,回退 :8000。

    返回 src=bridge(带 age_ms)/arm_http,可用于诊断两条链路延迟差。
    """
    arm_n = _normalize_arm(arm)
    cached = await _call(_joints_cached, arm_n, 1000)
    if cached:
        return {"ok": True, "arm": arm_n, "deg": cached[0],
                "src": "bridge", "age_ms": cached[1]}
    try:
        actual = await _call(_jog_actual, arm_n)
    except RobotError as e:
        raise _err(str(e), 502)
    return {"ok": True, "arm": arm_n, "deg": actual, "src": "arm_http"}



# ===========================================================================
# 相机
# ===========================================================================
@app.post("/api/camera/start")
def camera_start(body: CameraStartBody):
    if not STATE.camera:
        raise _err("机器人未连接", 409)
    if body.cam not in ("left", "head", "right"):
        raise _err("cam 必须是 left/head/right")
    _ensure_cam_bridge()          # 桥接可能被停过,开相机前确保在跑
    STATE.camera.start(body.cam, body.interval_ms)
    resume_store.set_cam(body.cam, body.interval_ms)
    return {"ok": True, "cam": body.cam, "interval_ms": body.interval_ms}


@app.get("/api/camera/meta")
def camera_meta():
    """相机元信息:桥接状态 + 每路帧来源/分辨率(src=ros 为原生无畸变)。"""
    return {"bridge": _cam_bridge_alive(), "bridge_port": _CAM_BRIDGE_PORT,
            "cams": STATE.camera.meta_all() if STATE.camera else {}}


@app.post("/api/camera/stop")
def camera_stop(cam: str = Query(...)):
    resume_store.set_cam(cam, None)     # 先落盘:断连时也要记住"已关"
    if not STATE.camera:
        return {"ok": True}
    STATE.camera.stop(cam)
    return {"ok": True, "cam": cam}


@app.get("/api/camera/snapshot")
def camera_snapshot(cam: str = Query("left")):
    if not STATE.camera:
        raise _err("相机未启动", 409)
    data = STATE.camera.latest(cam)
    if not data:
        err = STATE.camera.last_error(cam)
        raise _err(f"相机 {cam} 暂无帧: {err or '未连接'}", 503)
    return StreamingResponse(iter([data]),
                             media_type="image/jpeg" if data[:3] == b"\xff\xd8\xff"
                                          else "image/png")


@app.get("/api/camera/stream")
async def camera_stream(cam: str = Query("left"),
                        fps: int = Query(10, ge=1, le=30)):
    if not STATE.camera:
        raise _err("相机未启动", 409)
    STATE.camera.start(cam, max(100, int(1000 / fps)))

    async def gen():
        boundary = b"--frame\r\n"
        period = 1.0 / fps
        try:
            while True:
                t0 = time.time()
                data = STATE.camera.latest(cam) if STATE.camera else None
                if data:
                    ctype = "image/jpeg" if data[:3] == b"\xff\xd8\xff" \
                            else "image/png"
                    yield (boundary
                           + f"Content-Type: {ctype}\r\n"
                             f"Content-Length: {len(data)}\r\n\r\n".encode()
                           + data + b"\r\n")
                else:
                    await asyncio.sleep(0.1)
                    continue
                remain = period - (time.time() - t0)
                if remain > 0:
                    await asyncio.sleep(remain)
        except asyncio.CancelledError:
            return

    return StreamingResponse(gen(),
                             media_type="multipart/x-mixed-replace; boundary=frame")


# ===========================================================================
# 底盘(Slamware)
# ===========================================================================
@app.post("/api/chassis/connect")
async def chassis_connect(body: ChassisConnectBody):
    STATE.disconnect_chassis()
    ch = SlamtecChassis(body.host, body.port)
    try:
        await _call(ch.ping)
    except SlamtecError as e:
        raise _err(str(e), 502)
    STATE.chassis_obj = ch
    STATE.chassis_service = ChassisService(ch)
    STATE.chassis_service.start()
    return {"ok": True, "host": body.host, "port": body.port}


@app.post("/api/chassis/disconnect")
def chassis_disconnect():
    _tour_guard_active()
    STATE.disconnect_chassis()
    return {"ok": True}


@app.get("/api/chassis/pose")
def chassis_pose():
    if not STATE.chassis_service:
        raise _err("底盘未连接", 409)
    return STATE.chassis_service.pose() or {}


@app.get("/api/chassis/laser")
def chassis_laser():
    if not STATE.chassis_service:
        raise _err("底盘未连接", 409)
    return {"laser_points": STATE.chassis_service.laser()}


@app.get("/api/chassis/map")
async def chassis_map(refresh: bool = False):
    if not STATE.chassis_service:
        raise _err("底盘未连接", 409)
    m = await _call(STATE.chassis_service.grid_map, refresh)
    if not m:
        raise _err("地图加载失败", 502)
    try:
        from PIL import Image
    except ImportError:
        raise _err("缺少 Pillow,请 pip install Pillow", 500)
    # Slamware(Hermes) explore 图: 0=未知, 127=空闲, 1~126=障碍(墙);
    # 数据第 0 行 = 最低 y(激光贴墙实测),渲染时上下翻转使显示图上方 = +y
    w, h = m["xsize"], m["ysize"]
    cells = m["data"]
    img = Image.new("RGB", (w, h), (0x1b, 0x1f, 0x26))
    px = img.load()
    for y in range(h):
        base = y * w
        for x in range(w):
            v = cells[base + x]
            if v == 127:
                px[x, y] = (0x8a, 0x92, 0x9c)
            elif v != 0:
                px[x, y] = (0xf0, 0xf2, 0xf4)
    from io import BytesIO
    buf = BytesIO()
    img.transpose(Image.FLIP_TOP_BOTTOM).save(buf, "PNG")
    return StreamingResponse(iter([buf.getvalue()]), media_type="image/png")


@app.get("/api/chassis/artifacts")
async def chassis_artifacts():
    """底盘地图工件一次拉全:虚拟轨道(tracks)/禁行带(forbidden_area)/点位。
    RoboStudio 一键导入后 REST 可读(2026-11-30 实测);sensor_disable_area 本机固件 400 不认。"""
    if not STATE.chassis_obj:
        raise _err("底盘未连接", 409)
    out = {"tracks": [], "forbidden": [], "pois": []}
    for key, fn, arg in (("tracks", STATE.chassis_obj.get_lines, "tracks"),
                         ("forbidden", STATE.chassis_obj.get_rect_areas, "forbidden_area")):
        try:
            out[key] = await _call(fn, arg)
        except SlamtecError as e:
            out[key] = {"error": str(e)}
    try:
        out["pois"] = await _call(STATE.chassis_obj.get_pois)
    except SlamtecError as e:
        out["pois"] = {"error": str(e)}
    out["reloc_zone"] = reloc_zone()        # 协作「到站重定位站」的可信区域(叠加层画出来)
    return out


@app.get("/api/chassis/map_info")
async def chassis_map_info():
    """地图元数据,前端做世界坐标↔像素换算用。"""
    if not STATE.chassis_service:
        raise _err("底盘未连接", 409)
    m = await _call(STATE.chassis_service.grid_map)
    if not m:
        raise _err("地图加载失败", 502)
    return {"x0": m["x0"], "y0": m["y0"], "xsize": m["xsize"],
            "ysize": m["ysize"], "resolution": m["resolution"]}


@app.get("/api/chassis/pois")
async def chassis_pois():
    """RoboStudio 存的点位列表。"""
    if not STATE.chassis_obj:
        raise _err("底盘未连接", 409)
    try:
        return {"pois": await _call(STATE.chassis_obj.get_pois)}
    except SlamtecError as e:
        raise _err(str(e), 502)


def _poi_write_verified(ch, poi_id: str, x: float, y: float,
                        yaw: Optional[float]) -> tuple[bool, dict]:
    """写入后读回校验:固件若忽略 POST 里的 pose,点位会落在 (0,0)。"""
    try:
        pose = ch.get_poi(poi_id).get("pose") or {}
        if abs(pose.get("x", 0.0) - x) > 1e-3 or abs(pose.get("y", 0.0) - y) > 1e-3:
            return False, pose
        if yaw is not None and abs(pose.get("yaw", 0.0) - yaw) > 1e-3:
            return False, pose
        return True, pose
    except SlamtecError:
        return False, {}


async def _poi_add_verified(name: str, x: float, y: float,
                            yaw: Optional[float]) -> dict:
    ch = STATE.chassis_obj
    pid = await _call(ch.add_poi, name, x, y, yaw)
    verified, pose = await _call(_poi_write_verified, ch, pid, x, y, yaw)
    return {"name": name, "ok": True, "poi_id": pid,
            "verified": verified, "pose": pose}


@app.post("/api/chassis/pois/add")
async def chassis_poi_add(body: ChassisPoiBody):
    """新建点位,写后读回校验坐标是否生效。"""
    if not STATE.chassis_obj:
        raise _err("底盘未连接", 409)
    if not body.name.strip():
        raise _err("名称不能为空")
    try:
        return await _poi_add_verified(body.name.strip(), body.x, body.y, body.yaw)
    except SlamtecError as e:
        raise _err(str(e), 502)


@app.post("/api/chassis/pois/edit")
async def chassis_poi_edit(body: ChassisPoiEditBody):
    """编辑 = 删旧建新(id 变化,名称/坐标以表单为准)。"""
    if not STATE.chassis_obj:
        raise _err("底盘未连接", 409)
    if not body.name.strip():
        raise _err("名称不能为空")
    try:
        await _call(STATE.chassis_obj.delete_poi, body.id)
        return await _poi_add_verified(body.name.strip(), body.x, body.y, body.yaw)
    except SlamtecError as e:
        raise _err(str(e), 502)


@app.post("/api/chassis/pois/delete")
async def chassis_poi_delete(body: ChassisPoiIdBody):
    if not STATE.chassis_obj:
        raise _err("底盘未连接", 409)
    try:
        await _call(STATE.chassis_obj.delete_poi, body.id)
        return {"ok": True, "id": body.id}
    except SlamtecError as e:
        raise _err(str(e), 502)


@app.post("/api/chassis/pois/import")
async def chassis_poi_import(body: ChassisPoiImportBody):
    """批量导入(网页解析好的 CSV 行)。"""
    if not STATE.chassis_obj:
        raise _err("底盘未连接", 409)
    if not body.pois:
        raise _err("没有可导入的点位")
    results = []
    for row in body.pois:
        name = str(row.get("name", "")).strip()
        try:
            x, y = float(row["x"]), float(row["y"])
        except (KeyError, TypeError, ValueError):
            results.append({"name": name, "ok": False, "error": "x/y 非数字"})
            continue
        yaw = row.get("yaw")
        try:
            yaw = float(yaw) if yaw is not None else None
        except (TypeError, ValueError):
            yaw = None
        if not name:
            results.append({"name": name, "ok": False, "error": "名称为空"})
            continue
        try:
            results.append(await _poi_add_verified(name, x, y, yaw))
        except SlamtecError as e:
            results.append({"name": name, "ok": False, "error": str(e)})
    ok_n = sum(1 for r in results if r.get("ok"))
    bad_n = sum(1 for r in results if r.get("ok") and not r.get("verified"))
    return {"ok": True, "total": len(results), "ok_count": ok_n,
            "unverified_count": bad_n, "results": results}


@app.post("/api/chassis/move_to")
async def chassis_move_to(body: ChassisMoveToBody):
    _tour_guard_chassis()
    _dbg_body_moved("底盘移动")
    if not STATE.chassis_obj:
        raise _err("底盘未连接", 409)
    mode = int(body.mode or 0)
    try:
        # mode 3 = 沿轨(严格) + 忽略激光动态障碍(官方 flag,沿轨直行不刹停)
        ign_dyn = mode == 3
        nav_mode = 1 if ign_dyn else mode
        action_id = await _call(STATE.chassis_obj.move_to, body.x, body.y,
                                body.yaw, body.precise, nav_mode, ign_dyn,
                                body.speed_ratio)
        # 目标落在「到站重定位站」的可信区域里: 这次导航到位后自动做一次静止重定位
        zone = _reloc_zone_hit(body.x, body.y)
        if zone is not None and not RELOC.get("running"):
            nav = asyncio.create_task(_reloc_after_nav(STATE.chassis_obj, action_id, zone))
            _RELOC_NAV_TASKS.add(nav)
            nav.add_done_callback(_RELOC_NAV_TASKS.discard)
        if body.slowdown:
            async with SLOWDOWN_LOCK:
                ok, reason = await nav_with_slowdown(
                    action_id, (body.x, body.y), body.slow_dist, body.slow_speed)
            if not ok:
                raise _err(f"导航{reason}", 502)
        return {"ok": True, "action_id": action_id}
    except SlamtecError as e:
        raise _err(str(e), 502)


@app.post("/api/chassis/joystick")
async def chassis_joystick(body: ChassisJoystickBody):
    _tour_guard_chassis()
    _dbg_body_moved("底盘移动")
    if not STATE.chassis_obj:
        raise _err("底盘未连接", 409)
    try:
        action_id = await _call(STATE.chassis_obj.move_by,
                                body.direction, body.theta, body.duration_ms)
        return {"ok": True, "action_id": action_id}
    except SlamtecError as e:
        raise _err(str(e), 502)


@app.post("/api/chassis/cancel")
async def chassis_cancel():
    if _TOUR.driving:
        # 协作行驶中: 裸取消会被协作判成"行驶被取消"而停在半路,不如整个暂停
        # (可继续)。非行驶步底盘本就空闲,取消是无操作,不必打断协作 ——
        # 遥控摇杆松手时前端也会调本接口,不能一概当成"用户要停协作"。
        return _TOUR.pause("底盘页⏹")
    if not STATE.chassis_obj:
        return {"ok": True}
    try:
        await _call(STATE.chassis_obj.cancel_action)
    except SlamtecError:
        pass
    return {"ok": True}


@app.post("/api/chassis/rotate_to")
async def chassis_rotate_to(body: ChassisRotateBody):
    _tour_guard_chassis()
    _dbg_body_moved("底盘转动")
    if not STATE.chassis_obj:
        raise _err("底盘未连接", 409)
    try:
        action_id = await _call(STATE.chassis_obj.rotate_to, body.angle_rad)
        return {"ok": True, "action_id": action_id}
    except SlamtecError as e:
        raise _err(str(e), 502)


@app.post("/api/chassis/go_home")
async def chassis_go_home(body: ChassisGoHomeBody):
    _tour_guard_chassis()
    _dbg_body_moved("底盘回桩")
    if not STATE.chassis_obj:
        raise _err("底盘未连接", 409)
    try:
        action_id = await _call(STATE.chassis_obj.go_home, body.dock)
        return {"ok": True, "action_id": action_id}
    except SlamtecError as e:
        raise _err(str(e), 502)


@app.post("/api/chassis/set_pose")
async def chassis_set_pose(body: ChassisSetPoseBody):
    """手动重定位:告诉底盘"我现在在地图的 (x, y, yaw)"。"""
    _tour_guard_chassis()
    if not STATE.chassis_obj:
        raise _err("底盘未连接", 409)
    try:
        yaw = body.yaw
        if yaw is None:
            yaw = (await _call(STATE.chassis_service.pose) or {}).get("yaw", 0.0)
        await _call(STATE.chassis_obj.set_pose, body.x, body.y, yaw)
        return {"ok": True, "x": body.x, "y": body.y, "yaw": yaw}
    except SlamtecError as e:
        raise _err(str(e), 502)


# ---------------------------------------------------------------- 自动重定位
# RELOC = 最近一次自动重定位的进展/结果(底盘页每秒轮询 /api/chassis/relocalize/status)。
# 三个入口都写这里: 底盘页 🔄 按钮、协作到站(tour.py 的 relocalize 步)、导航到达重定位站。
# 同一时刻只跑一个(靠 RELOC["running"])。真机事实见 slamtec_client.relocalize_blocking。
RELOC: dict = {"running": False, "action_id": None}
_RELOC_TASKS: set = set()


def _reloc_exec(ch, source: str, on_tick_extra=None, **kw) -> dict:
    """跑一次重定位,把进展写进 RELOC。同步阻塞 —— 手动入口用 asyncio.to_thread 包,
    协作线程直接调。异常原样抛出(协作线程靠它拿到 _Paused/_Stop、SlamtecError),
    抛出前先把 RELOC 标成已结束。kw 见 slamtec_client.relocalize_blocking。"""
    RELOC.clear()
    RELOC.update(running=True, source=source, t0=time.time(),
                 rotate=bool(kw.get("rotate")), timeout_s=kw.get("timeout_s"),
                 area_half_m=kw.get("half_m"),
                 center=(list(kw["center"]) if kw.get("center") is not None else None))

    def tick(info: dict) -> None:
        RELOC.update(action_id=info.get("action_id"), state=info.get("state"),
                     stage=info.get("stage"), pose_before=info.get("pose_before"),
                     quality_before=info.get("quality_before"))
        if on_tick_extra is not None:
            on_tick_extra()

    try:
        out = relocalize_blocking(ch, on_tick=tick, **kw)
    except BaseException as e:                            # noqa: BLE001
        why = ("协作已暂停/终止,重定位已取消"
               if type(e).__name__ in ("_Paused", "_Stop") else f"{type(e).__name__}: {e}")
        RELOC.update(running=False, ok=False, reason=why[:200],
                     seconds=round(time.time() - RELOC["t0"], 1))
        raise
    RELOC.update(out, running=False)
    return out


async def _reloc_bg(ch, **kw) -> None:
    """手动按钮 / 导航到达触发的入口: 丢到线程里跑,异常只记进 RELOC。"""
    try:
        await asyncio.to_thread(_reloc_exec, ch, **kw)
    except asyncio.CancelledError:
        pass
    except Exception as e:                                # noqa: BLE001
        RELOC.update(running=False, ok=False, reason=f"{type(e).__name__}: {e}"[:200])


def _reloc_spawn(ch, **kw) -> None:
    task = asyncio.create_task(_reloc_bg(ch, **kw))
    _RELOC_TASKS.add(task)            # asyncio 只持弱引用,自己留一份免得被回收
    task.add_done_callback(_RELOC_TASKS.discard)


_RELOC_NAV_TASKS: set = set()         # 等导航到位的后台任务(同上,留强引用)


def reloc_zone() -> dict | None:
    """协作配置的「到站重定位站」→ 可信区域:
    {name, x0, y0, half_m, timeout_s, x, y, width, height}(x/y=矩形角点;half_m=0 全图时
    只有 x0/y0)。未配置或站不在路线里 → None。协作运行/暂停中用运行时路线(启动时
    已按星标刷新坐标),否则用配置里的站。"""
    try:
        live = _TOUR.active
        if live and _TOUR.settings is not None and _TOUR.route is not None:
            S, stations = _TOUR.settings, _TOUR.route
        else:
            cfg = tour_store.load_config()
            S, stations = cfg.get("settings") or {}, cfg.get("stations") or []
        name = str(S.get("reloc_station") or "").strip()
        half = float(S.get("reloc_half_m") or 0.0)
        for stn in stations:
            if name and str(stn.get("name") or "").strip() == name:
                area = reloc_area((stn["x"], stn["y"]), half) or {}
                return {"name": name, "x0": float(stn["x"]), "y0": float(stn["y"]),
                        "half_m": half, "timeout_s": float(S.get("reloc_timeout_s") or 20),
                        "x": area.get("x"), "y": area.get("y"),
                        "width": area.get("width"), "height": area.get("height")}
    except Exception:                                     # noqa: BLE001
        pass                     # 配置坏了/读失败 → 当作没配,别挡住地图和导航
    return None


def _reloc_zone_hit(x: float, y: float) -> dict | None:
    """坐标是否落在重定位站的可信区域里(全图模式不算)。"""
    z = reloc_zone()
    if z and z.get("width") and z["x"] <= x <= z["x"] + z["width"] \
            and z["y"] <= y <= z["y"] + z["height"]:
        return z
    return None


async def _reloc_after_nav(ch, action_id: int, zone: dict, cap_s: float = 900.0) -> None:
    """导航目标落在重定位站的可信区域里: 等这次导航成功结束、底盘空闲后,自动做一次
    静止重定位(车不动)。导航失败/被顶掉,或其间协作/巡逻已接管 → 不做。"""
    try:
        t0 = time.time()
        while time.time() - t0 < cap_s:
            await asyncio.sleep(0.5)
            a = await _call(ch.get_action, action_id)
            if action_finished(a):
                break
        else:
            return
        st = a.get("state") if isinstance(a, dict) and isinstance(a.get("state"), dict) else (a or {})
        if action_result(st) != "ok":          # 没成功到位就不做
            return
        await asyncio.sleep(0.3)
        if _TOUR.active or RELOC.get("running"):
            return
        if await _call(ch.get_current_action):
            return                             # 用户已经接着发了别的动作
        await _reloc_bg(ch, source=f"到达 {zone['name']}", half_m=float(zone["half_m"]),
                        timeout_s=float(zone["timeout_s"]),
                        center=(zone["x0"], zone["y0"]), rotate=False)
    except asyncio.CancelledError:
        raise
    except SlamtecError:
        pass


def _tour_relocalize(x, y, half_m, timeout_s, on_tick=None) -> dict:
    """协作线程里的到站重定位(TourDeps.relocalize): 同步;可信区域以站点坐标为中心;
    进度同步显示到底盘页。on_tick = tour._check_pause(人工⏸/■ 时抛出 → 先取消动作)。"""
    if STATE.chassis_obj is None:
        raise RuntimeError("底盘未连接")
    return _reloc_exec(STATE.chassis_obj, "协作到站", on_tick_extra=on_tick,
                       half_m=float(half_m), timeout_s=float(timeout_s),
                       center=(float(x), float(y)), rotate=False)


@app.post("/api/chassis/relocalize")
async def chassis_relocalize(body: ChassisRelocalizeBody):
    """底盘页 🔄 自动重定位: 静止重定位,可信区域以当前估计位置为中心。
    起后台任务就返回;进展/结果由前端轮询 /api/chassis/relocalize/status。"""
    _tour_guard_chassis()
    _dbg_body_moved("底盘重定位")
    if not STATE.chassis_obj:
        raise _err("底盘未连接", 409)
    # 巡逻在跑时不能重定位:新动作会把巡逻当前段顶掉,而巡逻把"动作消失"当成
    # 该段已完成 → 立刻发下一段导航,又把重定位顶掉。
    if PATROL["task"] and not PATROL["task"].done():
        raise _err("巡逻运行中,先停止巡逻再重定位", 409)
    if RELOC.get("running"):
        raise _err("已有一次重定位在进行,等它结束或 ⏹ 取消", 409)
    ch = STATE.chassis_obj
    try:
        cur = await _call(ch.get_current_action)
    except SlamtecError as e:
        raise _err(str(e), 502)
    if cur:
        raise _err(f"底盘有动作在跑({(cur.get('action_name') or '').split('.')[-1]}),"
                   "先 ⏹ 取消再重定位", 409)
    half = max(0.0, min(30.0, float(body.area_half_m)))
    _reloc_spawn(ch, source="手动", half_m=half,
                 timeout_s=max(5.0, min(120.0, float(body.timeout_s))),
                 rotate=bool(body.rotate))
    return {"ok": True, "started": True, "rotate": body.rotate, "area_half_m": half}


@app.get("/api/chassis/relocalize/status")
async def chassis_relocalize_status():
    """最近一次自动重定位的进展/结果(底盘页轮询)。没发起过: {"running": false}。
    seconds: 进行中=已用时间,结束=总耗时。task_alive: 后台任务还在(排查"一直进行中")。"""
    out = dict(RELOC)
    if out.get("running"):
        out["seconds"] = round(time.time() - out["t0"], 1) if out.get("t0") else 0.0
    out["task_alive"] = bool(_RELOC_TASKS)
    return out


@app.get("/api/chassis/loc_status")
async def chassis_loc_status():
    """定位状态快照(直查底盘,不走轮询缓存):{pose, quality}。
    quality=定位质量 0~100,越大越好;固件不支持该接口时为 null。"""
    if not STATE.chassis_obj:
        raise _err("底盘未连接", 409)
    ch = STATE.chassis_obj
    try:
        pose = await _call(ch.get_pose)
    except SlamtecError as e:
        raise _err(str(e), 502)
    try:
        quality = await _call(ch.get_localization_quality)
    except SlamtecError:
        quality = None
    return {"pose": pose, "quality": quality}


@app.post("/api/chassis/map_save")
async def chassis_map_save():
    """当前运行时地图持久化为设备内置 stcm。"""
    _tour_guard()
    if not STATE.chassis_obj:
        raise _err("底盘未连接", 409)
    try:
        await _call(STATE.chassis_obj.save_map)
        return {"ok": True}
    except SlamtecError as e:
        raise _err(str(e), 502)


@app.post("/api/chassis/map_reload")
async def chassis_map_reload():
    """用设备内置 stcm 覆盖当前运行时地图。"""
    _tour_guard()
    if not STATE.chassis_obj:
        raise _err("底盘未连接", 409)
    try:
        await _call(STATE.chassis_obj.reload_map)
        if STATE.chassis_service:
            STATE.chassis_service.grid_map(refresh=True)
        return {"ok": True}
    except SlamtecError as e:
        raise _err(str(e), 502)


@app.get("/api/chassis/power")
async def chassis_power():
    """电量/充电状态。"""
    if not STATE.chassis_obj:
        raise _err("底盘未连接", 409)
    try:
        return await _call(STATE.chassis_obj.get_power_status)
    except SlamtecError as e:
        raise _err(str(e), 502)


@app.get("/api/chassis/health")
async def chassis_health():
    """底盘健康状态。"""
    if not STATE.chassis_obj:
        raise _err("底盘未连接", 409)
    try:
        return await _call(STATE.chassis_obj.get_health)
    except SlamtecError as e:
        raise _err(str(e), 502)


@app.get("/api/chassis/speed")
async def chassis_speed():
    """当前速度 {x, y, omega}。"""
    if not STATE.chassis_obj:
        raise _err("底盘未连接", 409)
    try:
        return await _call(STATE.chassis_obj.get_speed)
    except SlamtecError as e:
        raise _err(str(e), 502)


@app.get("/api/chassis/max_speed")
async def chassis_max_speed_get():
    """导航最大速度(base.max_moving_speed,m/s)。"""
    if not STATE.chassis_obj:
        raise _err("底盘未连接", 409)
    try:
        v = await _call(STATE.chassis_obj.get_system_parameter,
                        "base.max_moving_speed")
        out = {"max_moving_speed": float(v)}
        if SLOWDOWN_ACTIVE:                       # 压速中:真实"平时速度"是待恢复值
            out["max_moving_speed"] = SLOWDOWN_ACTIVE["restore"]
            out["slowing_to"] = SLOWDOWN_ACTIVE["slow"]
        return out
    except (SlamtecError, TypeError, ValueError) as e:
        raise _err(f"读取速度参数失败: {e}", 502)


@app.post("/api/chassis/max_speed")
async def chassis_max_speed_set(body: ChassisMaxSpeedBody):
    """设置导航最大速度(即时生效,影响点导航/沿轨/巡逻;读回校验)。"""
    _tour_guard()
    if not STATE.chassis_obj:
        raise _err("底盘未连接", 409)
    if not 0.05 <= body.max_moving_speed <= 3.0:
        raise _err("速度范围 0.05~3.0 m/s")
    if SLOWDOWN_ACTIVE:
        raise _err("到点减速进行中(压到 %.2f m/s),结束后会自动恢复 %.2f m/s,稍后再设"
                   % (SLOWDOWN_ACTIVE["slow"], SLOWDOWN_ACTIVE["restore"]), 409)
    try:
        await _call(STATE.chassis_obj.set_system_parameter,
                    "base.max_moving_speed", body.max_moving_speed)
        v = await _call(STATE.chassis_obj.get_system_parameter,
                        "base.max_moving_speed")
        out = {"ok": True, "max_moving_speed": float(v)}
        if SLOWDOWN_ACTIVE:                       # 压速中:真实"平时速度"是待恢复值
            out["max_moving_speed"] = SLOWDOWN_ACTIVE["restore"]
            out["slowing_to"] = SLOWDOWN_ACTIVE["slow"]
        return out
    except (SlamtecError, TypeError, ValueError) as e:
        raise _err(f"设置速度失败: {e}", 502)


@app.get("/api/chassis/homedocks")
async def chassis_homedocks():
    """充电桩位置列表。"""
    if not STATE.chassis_obj:
        raise _err("底盘未连接", 409)
    try:
        return {"docks": await _call(STATE.chassis_obj.get_homedocks)}
    except SlamtecError as e:
        raise _err(str(e), 502)


@app.get("/api/chassis/action_current")
async def chassis_action_current():
    """当前运动行为;空闲返回 {"action": null}。"""
    if not STATE.chassis_obj:
        raise _err("底盘未连接", 409)
    try:
        return {"action": await _call(STATE.chassis_obj.get_current_action)}
    except SlamtecError as e:
        raise _err(str(e), 502)


@app.get("/api/chassis/action/{action_id}")
async def chassis_action(action_id: int):
    """按 id 查询运动行为状态(404 → {"action": null})。"""
    if not STATE.chassis_obj:
        raise _err("底盘未连接", 409)
    try:
        return {"action": await _call(STATE.chassis_obj.get_action, action_id)}
    except SlamtecError as e:
        if "HTTP 404" in str(e):
            return {"action": None}
        raise _err(str(e), 502)


@app.post("/api/chassis/mapping")
async def chassis_mapping(body: ChassisMappingBody):
    """开/关建图模式(开启后移动会持续更新运行时地图,建议配合保存 stcm)。"""
    _tour_guard()
    if not STATE.chassis_obj:
        raise _err("底盘未连接", 409)
    try:
        await _call(STATE.chassis_obj.set_mapping_enabled, body.enable)
        if STATE.chassis_service:
            STATE.chassis_service.grid_map(refresh=True)
        return {"ok": True, "enable": body.enable}
    except SlamtecError as e:
        raise _err(str(e), 502)


# ---------------------------------------------------------------------------
# 网页自建轨道(RoboStudio 的轨道不开放 REST,这里存本地 JSON)
TRACKS_PATH = Path(__file__).resolve().parent / "chassis_tracks.json"


@app.get("/api/chassis/tracks")
def chassis_tracks_get():
    if TRACKS_PATH.exists():
        try:
            return json.loads(TRACKS_PATH.read_text("utf-8"))
        except (ValueError, OSError):
            pass
    return {"tracks": []}


@app.post("/api/chassis/tracks")
def chassis_tracks_save(body: ChassisTracksBody):
    """整表保存(前端编辑后回传全部轨道)。"""
    for t in body.tracks:
        if not t.get("name") or not isinstance(t.get("points"), list):
            raise _err("轨道格式: [{name, points: [{x, y, yaw?}]}]", 400)
    try:
        TRACKS_PATH.write_text(
            json.dumps({"tracks": body.tracks}, ensure_ascii=False, indent=2),
            "utf-8")
    except OSError as e:
        raise _err(f"轨道保存失败: {e}", 500)
    return {"ok": True, "count": len(body.tracks)}


# ===========================================================================
# 巡逻队列(循环跑点)—— 后端驱动,浏览器关掉也继续;每段耗时落 CSV
# ===========================================================================
PATROL_LOG_DIR = Path(__file__).resolve().parent / "logs" / "chassis_patrol"
PATROL: dict = {"st": None, "task": None}


class ChassisPatrolBody(BaseModel):
    points: list[dict]           # [{name, x, y, yaw?}] 按顺序循环
    rounds: int = 0              # 0 = 无限循环
    round_pause_s: float = 0.0   # 每轮结束原处等待
    leg_timeout_s: float = 300.0  # 单段(去一个点)超时
    nav_mode: int = 0            # 0 自动规划 / 1 沿轨停等 / 2 沿轨绕行 / 3 沿轨+忽略动态障碍
    speed_ratio: Optional[float] = None  # 0.1~1,每段导航速度比例(None=不限制)
    slowdown: bool = False               # 到点减速:每段离目标 slow_dist 内压速
    slow_dist: float = 0.5
    slow_speed: float = 0.2


_PATROL_COLS = ["时间", "轮次", "序号", "点位", "X", "Y", "Yaw",
                "出发", "到达", "耗时s", "结果", "备注"]


def _patrol_log_write(log_path: Path, row: dict) -> None:
    # BOM 只在新建文件时写一次(utf-8-sig 追加模式会把 BOM 插到文件中间)
    newfile = not log_path.exists()
    with log_path.open("a", encoding="utf-8", newline="") as f:
        if newfile:
            f.write("﻿")
        w = csv.DictWriter(f, fieldnames=_PATROL_COLS)
        if newfile:
            w.writeheader()
        w.writerow({c: row.get(c, "") for c in _PATROL_COLS})


async def _patrol_wait_action(action_id: int, st: dict) -> tuple[bool, str]:
    """轮询 action 到结束。stop 置位/超时 → 取消当前动作并返回 False。"""
    ch = STATE.chassis_obj
    t0 = time.time()
    while not st["stop"]:
        if time.time() - t0 > st["leg_timeout_s"]:
            try:
                await _call(ch.cancel_action)
            except SlamtecError:
                pass
            return False, "超时"
        await asyncio.sleep(0.5)
        try:
            a = await _call(ch.get_action, action_id)
        except SlamtecError:
            return True, ""                      # 查不到 = 已结束被清理
        s = (a.get("state") or {}).get("status", a.get("status"))
        if isinstance(s, (int, float)) and s <= 3:
            continue                              # 0新建/1执行/3暂停
        if isinstance(s, str) and any(k in s.lower()
                                      for k in ("run", "wait", "new",
                                                "start", "pend")):
            continue
        return True, ""
    try:
        await _call(ch.cancel_action)
    except SlamtecError:
        pass
    return False, "停止"


# ---------------------------------------------------------------- 到点减速
# 离目标 < slow_dist 时把 base.max_moving_speed 压到 slow_speed,动作结束(成败/停止/超时
# 一律)恢复原值。改的是全局系统参数 → 全进程一把锁:同一时刻只允许一个导航在压速,
# 期间的"设置最大速度"请求排队,压速期间不接受新导航(避免两个动作抢恢复)。
SLOWDOWN_LOCK = asyncio.Lock()
SLOWDOWN_ACTIVE: dict = {}          # {"target":(x,y), "restore":float, "slow":float} 运行中
SPEED_PARAM = "base.max_moving_speed"


async def _speed_set(v: float) -> None:
    await _call(STATE.chassis_obj.set_system_parameter, SPEED_PARAM, str(v))


async def nav_with_slowdown(action_id: int, target: tuple, slow_dist: float,
                            slow_speed: float, st: dict | None = None) -> tuple[bool, str]:
    """压速等待一段导航。返回 (ok, reason);ok=False 的 reason:超时/停止/失败。
    st=None 用于单次导航(无 stop/超时字段,用默认值)。"""
    slow_dist = max(0.05, float(slow_dist))
    slow_speed = max(0.05, float(slow_speed))
    st = st or {}
    timeout_s = float(st.get("leg_timeout_s") or 300)
    ch = STATE.chassis_obj
    orig = float(await _call(ch.get_system_parameter, SPEED_PARAM))
    SLOWDOWN_ACTIVE.clear()
    SLOWDOWN_ACTIVE.update(target=target, restore=orig, slow=slow_speed)
    slowed = False
    t0 = time.time()
    try:
        while not st.get("stop"):
            pose = await _call(ch.get_pose)
            left = math.hypot(pose["x"] - target[0], pose["y"] - target[1])
            # 先判动作是否已结束:已在点上/秒结束时不必压速(否则白写一次速度)
            a = await _call(ch.get_action, action_id)
            status = (a.get("state") or {}).get("status", a.get("status"))
            done = not (isinstance(status, (int, float)) and status <= 3
                        or isinstance(status, str) and any(k in status.lower()
                                for k in ("run", "wait", "new", "start", "pend")))
            if done:
                # 动作已结束,确认确实到位(防"报 done 但没到")
                if left > 0.15:
                    return False, f"未到点(差{left:.2f}m)"
                return True, ""
            if not slowed and left < slow_dist:
                await _speed_set(slow_speed)     # 写失败直接抛出 → 统一报失败,不静默全速
                slowed = True
            if time.time() - t0 > timeout_s:
                try:
                    await _call(ch.cancel_action)
                except SlamtecError:
                    pass
                return False, "超时"
            await asyncio.sleep(0.1)
        try:
            await _call(ch.cancel_action)
        except SlamtecError:
            pass
        return False, "停止"
    except SlamtecError as e:
        return False, f"失败({e})"
    finally:
        if slowed:
            try:
                await _speed_set(orig)
            except SlamtecError:
                pass
        SLOWDOWN_ACTIVE.clear()


async def _patrol_leg(ch, st: dict, pt: dict) -> tuple[bool, str, str]:
    """走一"腿":带 path(轨道密点)则逐点链走(中间点不精停,终点精停+朝向),
    否则单次 move_to。nav_mode>0 时按底盘虚拟轨道走(单次 move_to 带 mode)。
    返回 (ok, reason, note)。"""
    nav_mode = int(st.get("nav_mode") or 0)
    pt_over = pt.get("nav_mode") is not None
    if pt_over:                        # 点级覆盖:这一腿单独用该模式(如 0=自动导航)
        nav_mode = int(pt["nav_mode"])
    if nav_mode:
        # 3 = 沿轨(严格) + 忽略激光动态障碍(官方 flag,搜路失败时忽略动障重搜)
        ign_dyn = nav_mode == 3
        try:
            aid = await _call(ch.move_to, pt["x"], pt["y"],
                              pt.get("yaw"), True, 1 if ign_dyn else nav_mode,
                              ign_dyn, st.get("speed_ratio"))
        except SlamtecError as e:
            return False, f"失败({e})", "沿轨(底盘)"
        if st.get("slowdown"):
            async with SLOWDOWN_LOCK:
                ok, reason = await nav_with_slowdown(
                    aid, (pt["x"], pt["y"]), st["slow_dist"], st["slow_speed"], st)
            return ok, reason, "沿轨·到点减速"
        ok, reason = await _patrol_wait_action(aid, st)
        return ok, reason, "沿轨(底盘)"
    path = pt.get("path") or []
    note = "自动导航(此点单独)" if pt_over else ""
    if path:
        note = f"沿轨 {len(path)} 步"
        for j, sub in enumerate(path):
            if st["stop"]:
                return False, "停止", note
            last = (j == len(path) - 1)
            yaw = sub.get("yaw") if last else None   # 仅终点带朝向
            try:
                aid = await _call(ch.move_to, float(sub["x"]), float(sub["y"]),
                                  yaw, last)
            except SlamtecError as e:
                return False, f"失败({e})", note
            ok, reason = await _patrol_wait_action(aid, st)
            if not ok:
                return ok, reason, note
        return True, "", note
    try:
        aid = await _call(ch.move_to, pt["x"], pt["y"], pt.get("yaw"),
                          True, 0, False, st.get("speed_ratio"))
    except SlamtecError as e:
        return False, f"失败({e})", note
    ok, reason = await _patrol_wait_action(aid, st)
    return ok, reason, note


async def _patrol_task(st: dict) -> None:
    ch = STATE.chassis_obj
    log_path = st["log_path"]
    rnd = 0
    try:
        while not st["stop"] and (st["rounds"] == 0 or rnd < st["rounds"]):
            rnd += 1
            st["cur_round"] = rnd
            round_t0 = time.time()
            for i, pt in enumerate(st["points"]):
                if st["stop"]:
                    break
                st["cur_idx"] = i + 1
                st["cur_pt"] = pt["name"]
                depart = time.time()
                st["cur_leg_start"] = depart
                ok, reason, note = await _patrol_leg(ch, st, pt)
                arrive = time.time()
                result = "ok" if ok else (reason or "停止")
                row = _patrol_row(rnd, i + 1, pt, depart, arrive, result, note)
                _patrol_log_write(log_path, row)
                st["recent"].append(row)
                if not ok:
                    st["last_error"] = f"第 {rnd} 轮第 {i + 1} 点 {result}"
                    return
            row = _patrol_row(rnd, 0, {"name": "—轮结束—", "x": "", "y": "",
                                       "yaw": None},
                              round_t0, time.time(), "ok", "")
            row["耗时s"] = round(time.time() - round_t0, 1)
            _patrol_log_write(log_path, row)
            st["recent"].append(row)
            st["rounds_done"] = rnd
            if st["rounds"] == 0 or rnd < st["rounds"]:
                t0 = time.time()
                while (not st["stop"] and st["round_pause_s"] > 0
                       and time.time() - t0 < st["round_pause_s"]):
                    await asyncio.sleep(0.2)
    finally:
        st["running"] = False
        st["cur_leg_start"] = None
        try:
            if st["stop"]:
                await _call(ch.cancel_action)
        except SlamtecError:
            pass


def _patrol_row(rnd: int, idx: int, pt: dict, depart: float, arrive: float,
                result: str, note: str) -> dict:
    return {"时间": time.strftime("%H:%M:%S"),
            "轮次": rnd, "序号": idx, "点位": pt.get("name", ""),
            "X": pt.get("x", ""), "Y": pt.get("y", ""),
            "Yaw": pt.get("yaw") if pt.get("yaw") is not None else "",
            "出发": time.strftime("%H:%M:%S", time.localtime(depart)),
            "到达": time.strftime("%H:%M:%S", time.localtime(arrive)),
            "耗时s": round(arrive - depart, 1), "结果": result, "备注": note}


def _patrol_public(st: dict | None) -> dict:
    if not st:
        return {"running": False}
    return {"running": st["running"], "stop": st["stop"],
            "cur_round": st["cur_round"], "cur_idx": st["cur_idx"],
            "cur_pt": st["cur_pt"],
            "cur_leg_elapsed_s": (round(time.time() - st["cur_leg_start"], 1)
                                  if st.get("cur_leg_start") else None),
            "rounds": st["rounds"], "rounds_done": st.get("rounds_done", 0),
            "points_n": len(st["points"]), "log_file": st["log_path"].name,
            "nav_mode": st.get("nav_mode", 0),
            "speed_ratio": st.get("speed_ratio"),
            "slowdown": st.get("slowdown", False),
            "last_error": st.get("last_error", ""),
            "recent": st["recent"][-50:]}


@app.post("/api/chassis/patrol/start")
async def chassis_patrol_start(body: ChassisPatrolBody):
    _tour_guard_active()                  # 协作占着底盘
    _dbg_body_moved("巡逻启动")
    if not STATE.chassis_obj:
        raise _err("底盘未连接", 409)
    if PATROL["task"] and not PATROL["task"].done():
        raise _err("巡逻已在运行,先停止", 409)
    if RELOC.get("running"):
        raise _err("自动重定位进行中,等它结束或先 ⏹ 取消再启动巡逻", 409)
    pts = []
    for i, p in enumerate(body.points):
        try:
            pt = {"name": str(p.get("name") or f"点{i+1}").strip() or f"点{i+1}",
                  "x": float(p["x"]), "y": float(p["y"]),
                  "yaw": float(p["yaw"]) if p.get("yaw") is not None else None}
        except (KeyError, TypeError, ValueError):
            raise _err(f"第 {i+1} 个点位数据不合法(需要 name/x/y)")
        # 可选:参照轨道的密点路径(前端由轨道折线展开)
        raw_path = p.get("path")
        if raw_path:
            if not isinstance(raw_path, list) or len(raw_path) > 500:
                raise _err(f"第 {i+1} 个点的 path 不合法(须为列表且 ≤500 点)")
            path = []
            try:
                for sub in raw_path:
                    path.append({"x": float(sub["x"]), "y": float(sub["y"]),
                                 "yaw": (float(sub["yaw"])
                                         if sub.get("yaw") is not None else None)})
            except (KeyError, TypeError, ValueError):
                raise _err(f"第 {i+1} 个点的 path 点数据不合法")
            pt["path"] = path
        pts.append(pt)
    if not pts:
        raise _err("队列为空")
    if body.rounds < 0:
        raise _err("轮数不能为负(0=无限)")
    PATROL_LOG_DIR.mkdir(parents=True, exist_ok=True)
    st = {"running": True, "stop": False, "points": pts,
          "nav_mode": min(3, max(0, int(body.nav_mode))),
                "speed_ratio": (None if body.speed_ratio is None
                                else max(0.1, min(1.0, float(body.speed_ratio)))),
                "slowdown": bool(body.slowdown),
                "slow_dist": max(0.05, float(body.slow_dist)),
                "slow_speed": max(0.05, min(float(body.slow_speed), 1.0)),
          "rounds": int(body.rounds),
          "round_pause_s": max(0.0, float(body.round_pause_s)),
          "leg_timeout_s": min(3600.0, max(10.0, float(body.leg_timeout_s))),
          "cur_round": 0, "cur_idx": 0, "cur_pt": "", "cur_leg_start": None,
          "log_path": PATROL_LOG_DIR / time.strftime("patrol_%Y%m%d_%H%M%S.csv"),
          "recent": [], "rounds_done": 0, "last_error": ""}
    PATROL["st"] = st
    PATROL["task"] = asyncio.create_task(_patrol_task(st))
    return {"ok": True, "points": len(pts), "rounds": st["rounds"],
            "log_file": st["log_path"].name}


@app.post("/api/chassis/patrol/stop")
async def chassis_patrol_stop():
    st = PATROL.get("st")
    if st and st["running"]:
        st["stop"] = True
        if STATE.chassis_obj:
            try:
                await _call(STATE.chassis_obj.cancel_action)
            except SlamtecError:
                pass
    return {"ok": True}


@app.get("/api/chassis/patrol/status")
def chassis_patrol_status():
    return _patrol_public(PATROL.get("st"))


@app.get("/api/chassis/patrol/logs")
def chassis_patrol_logs():
    files = []
    if PATROL_LOG_DIR.exists():
        for f in sorted(PATROL_LOG_DIR.glob("patrol_*.csv"), reverse=True):
            files.append({"name": f.name,
                          "size": f.stat().st_size,
                          "mtime": time.strftime("%m-%d %H:%M",
                                                 time.localtime(f.stat().st_mtime))})
    return {"files": files}


@app.get("/api/chassis/patrol/logs/download")
def chassis_patrol_log_download(file: str):
    name = Path(file).name
    if (name != file or not name.startswith("patrol_")
            or not name.endswith(".csv")):
        raise _err("文件名不合法", 400)
    p = PATROL_LOG_DIR / name
    if not p.exists():
        raise _err("日志不存在", 404)
    return FileResponse(p, media_type="text/csv; charset=utf-8",
                        filename=name)


@app.get("/api/chassis/patrol/logs/export_all")
def chassis_patrol_logs_export_all():
    """全部巡逻日志合并导出 CSV(首列=来源文件,Excel 直开)。"""
    from io import StringIO
    merged = []
    for f in sorted(PATROL_LOG_DIR.glob("patrol_*.csv")):
        try:
            with f.open("r", encoding="utf-8-sig", newline="") as fh:
                rd = csv.reader(fh)
                header = None
                for row in rd:
                    if header is None:
                        header = row          # 跳过各文件自己的表头
                        continue
                    merged.append([f.name] + row)
        except OSError:
            continue
    buf = StringIO()
    w = csv.writer(buf)
    w.writerow(["文件"] + _PATROL_COLS)
    w.writerows(merged)
    return Response(content="﻿" + buf.getvalue(),
                    media_type="text/csv; charset=utf-8",
                    headers={"Content-Disposition":
                             'attachment; filename="patrol_all.csv"'})


# ===========================================================================
# 点位复现
# ===========================================================================
# ---------------------------------------------------------------------------
# 点位复现:机器人 :8000 的 location 服务(fd_arm_server)间歇性无响应时,
# 直读本机点位 yaml 兜底(fd_arm_server 与本服务同机)。保存/删除仍必须走
# 机器人服务(它内存里有一份快照,直写文件会被下次保存整写覆盖)。
POSE_YAML_PATH = os.environ.get(
    "POSE_YAML_PATH",
    "/home/user/fd_ws/src/standard/fd_arm/fd_arm_api/data/arm_location.yaml",
)


def _pose_yaml_all() -> dict:
    """读点位 yaml → {arm: {name: [关节角deg]}};不可读时返回 {}。"""
    try:
        with open(POSE_YAML_PATH, "r", encoding="utf-8") as f:
            data = yaml.safe_load(f) or {}
        return {a: dict(pts or {}) for a, pts in data.items()}
    except Exception:
        return {}


@app.get("/api/pose/list")
async def pose_list(arm: str = Query(...)):
    if not STATE.robot:
        raise _err("机器人未连接", 409)
    arm_n = _normalize_arm(arm)
    try:
        names = await _call(STATE.robot.arm_locations, arm_n)
        return {"arm": arm_n, "names": names, "source": "robot"}
    except RobotError as e:
        pts = _pose_yaml_all().get(arm_n) or {}
        if not pts:
            raise _err(f"获取点位失败(机器人服务无响应,本机点位文件也没有该臂数据): {e}", 502)
        return {"arm": arm_n, "names": list(pts), "source": "file",
                "warning": "机器人点位服务无响应,列表来自本机点位文件;保存/删除需服务恢复后再用"}


@app.post("/api/pose/save")
async def pose_save(body: PoseSaveBody):
    if not STATE.robot:
        raise _err("机器人未连接", 409)
    if not body.name.strip():
        raise _err("name 不能为空")
    arm_n = _normalize_arm(body.arm)
    try:
        return await _call(STATE.robot.save_arm_location, arm_n, body.name.strip())
    except RobotError as e:
        raise _err(str(e), 502)


@app.post("/api/pose/goto")
async def pose_goto(body: PoseGotoBody):
    _tour_guard_arm()
    if not STATE.robot:
        raise _err("机器人未连接", 409)
    arm_n = _normalize_arm(body.arm)
    name = body.name.strip()
    speed = _speed_of(arm_n, body.speed)
    try:
        return await _call(STATE.robot.move_to_location, arm_n, name,
                           body.timeout, speed)
    except RobotError as e:
        # 厂商 move_to_location 无响应 → 从本机点位文件取角度,改走轨迹接口
        q = (_pose_yaml_all().get(arm_n) or {}).get(name)
        if not q or len(q) < 7:
            raise _err(f"直达失败,且本机点位文件无该点位: {e}", 502)
        r = await _call(STATE.robot.move_robotarm_traj, arm_n, [q],
                        1, body.timeout, speed)
        r.setdefault("message", "")
        r["fallback"] = "move_to_location 服务无响应,已改用本机点位角度 + 轨迹运动"
        return r


@app.post("/api/pose/delete")
async def pose_delete(body: PoseDeleteBody):
    if not STATE.robot:
        raise _err("机器人未连接", 409)
    arm_n = _normalize_arm(body.arm)
    try:
        return await _call(STATE.robot.delete_arm_location, arm_n, body.name)
    except RobotError as e:
        raise _err(str(e), 502)


# ===========================================================================
# 笛卡尔移动
# ===========================================================================
def _q_deg(arm: str, max_age_ms: int = 150) -> list:
    """读取指定臂当前关节角(7 维,度)。

    优先走 camera_bridge 的 /joint_states 订阅缓存(100Hz,DDS 风暴期
    :8000 服务往返劣化到 0.6~5s 而话题不受影响);缓存干涸/过旧回落
    阻塞读 :8000。max_age_ms 提到 1000 可用于纯展示场景。
    """
    if not STATE.robot:
        raise _err("机器人未连接", 409)
    got = _joints_cached(arm, max_age_ms)
    if got:
        return got[0]
    try:
        data = STATE.robot.get_joint_angles()
    except RobotError as e:
        raise _err(str(e), 502)
    if not isinstance(data, dict) or arm not in data:
        raise _err(f"关节数据中找不到 {arm}", 502)
    return list(data[arm])


def _end_pose(arm: str) -> dict:
    """读取指定臂当前末端位姿(position / orientation 四元数 / rpy)。"""
    if not STATE.robot:
        raise _err("机器人未连接", 409)
    try:
        data = STATE.robot.get_end_poses()
    except RobotError as e:
        raise _err(str(e), 502)
    if not isinstance(data, dict) or arm not in data:
        raise _err(f"末端数据中找不到 {arm}", 502)
    return data[arm]


@app.get("/api/cartesian/current")
def cartesian_current(arm: str = Query("armleft")):
    arm_n = _normalize_arm(arm)
    return _end_pose(arm_n)


@app.post("/api/cartesian/jog")
async def cartesian_jog(body: CartJogBody):
    _tour_guard_arm()
    if not STATE.robot:
        raise _err("机器人未连接", 409)
    arm_n = _normalize_arm(body.arm)
    if body.axis not in ("x", "y", "z"):
        raise _err("axis 必须是 x/y/z")
    if body.frame not in ("base", "tool"):
        raise _err("frame 必须是 base/tool")
    _dbg_guard(arm_n)
    deltas = {"x": 0.0, "y": 0.0, "z": 0.0}
    deltas[body.axis] = body.distance
    speed = _speed_of(arm_n, body.speed)
    # 快路径:桥缓存关节角 → 常驻 ik_helper 求解 → /move_robotarm 整段下发。
    # 每拍不过 :8000 的 get_state 服务往返+进程内规划(DDS 风暴下最弱一环)。
    try:
        out = await _call(cartesian_delta_move_ik, STATE.robot, arm_n,
                          deltas["x"], deltas["y"], deltas["z"],
                          speed=speed, frame=body.frame,
                          joints_reader=lambda a: _joints_cached(a, 150))
    except RobotError as e:
        msg = str(e)
        if getattr(e, "planner_unavailable", False):
            # 逆解环境缺失(系统 Python/tl_kinematics 不可用)→ 回落折线路径
            try:
                await _call(cartesian_delta_move, STATE.robot, arm_n,
                            deltas["x"], deltas["y"], deltas["z"],
                            speed=speed, step_m=body.step_m,
                            frame=body.frame)
            except RobotError as e2:
                msg2 = str(e2)
                if _is_preempted(msg2):
                    return {"ok": True, "preempted": True}
                if "near-zero trajectory" in msg2:
                    raise _err("步距过小:厂商接口要求单次平移至少引起 "
                               "0.5° 关节变化(换算成末端位移随机位姿约 "
                               "0.5~1mm);建议步距 ≥1mm,更精细的对准请改用"
                               "目标点移动", 400)
                raise _err(msg2, 502)
            return {"ok": True, "src": "fallback_axis"}
        if _is_preempted(msg):
            return {"ok": True, "preempted": True}
        if "几乎一致" in msg or "near-zero trajectory" in msg:
            raise _err("步距过小:本次位移解算出的关节变化 <0.5°,已按"
                       "无位移忽略(继续按住会随臂移动生效);建议步距 ≥1mm,"
                       "更精细的对准请改用目标点移动", 400)
        raise _err(msg, 502)
    return {"ok": True, **{k: out.get(k) for k in ("moved", "src",
                                                   "max_dq_deg")}}


@app.post("/api/cartesian/rotate")
async def cartesian_rotate(body: CartRotateBody):
    _tour_guard_arm()
    arm_n = _normalize_arm(body.arm)
    if body.axis not in ("rx", "ry", "rz"):
        raise _err("axis 必须是 rx/ry/rz")
    if body.frame not in ("base", "tool"):
        raise _err("frame 必须是 base/tool")
    _dbg_guard(arm_n)
    q = _q_deg(arm_n)
    try:
        out = await _call(plan_cartesian_path, arm_n, q,
                          op="rotate", axis=body.axis,
                          angle_deg=body.angle_deg, frame=body.frame)
    except RobotError as e:
        if getattr(e, "planner_unavailable", False):
            raise _err(str(e), 503)
        raise _err(str(e), 502)
    traj = out.get("waypoints_deg")
    if not traj:
        raise _err("逆解未返回轨迹", 502)
    try:
        await _call(STATE.robot.move_robotarm_traj, arm_n, traj, 1, 60.0,
                    _speed_of(arm_n, body.speed))
    except RobotError as e:
        if _is_preempted(str(e)):
            return {"ok": True, "preempted": True, "n_points": len(traj)}
        raise _err(str(e), 502)
    return {"ok": True, "n_points": len(traj)}


@app.post("/api/cartesian/move_to")
async def cartesian_move_to(body: CartMoveToBody):
    _tour_guard_arm()
    arm_n = _normalize_arm(body.arm)
    if len(body.pos) != 3 or len(body.rpy) != 3:
        raise _err("pos 和 rpy 必须是 3 元数组")
    _dbg_guard(arm_n)
    cur = _end_pose(arm_n)
    cur_pos = cur.get("position") or cur.get("pos")
    cur_quat = cur.get("orientation") or cur.get("quat")
    if not (isinstance(cur_pos, (list, tuple)) and isinstance(cur_quat, (list, tuple))):
        raise _err("当前末端位姿数据不完整", 502)
    q = _q_deg(arm_n)
    try:
        out = await _call(plan_cartesian_path, arm_n, q,
                          op="target", target_pos_m=list(body.pos),
                          target_rpy_deg=list(body.rpy),
                          cur_pos_m=list(cur_pos), cur_quat=list(cur_quat))
    except RobotError as e:
        if getattr(e, "planner_unavailable", False):
            raise _err(str(e), 503)
        raise _err(str(e), 502)
    traj = out.get("waypoints_deg")
    if not traj:
        raise _err("逆解未返回轨迹", 502)
    try:
        await _call(STATE.robot.move_robotarm_traj, arm_n, traj, 1,
                    body.timeout, _speed_of(arm_n, body.speed))
    except RobotError as e:
        if _is_preempted(str(e)):
            return {"ok": True, "preempted": True, "n_points": len(traj)}
        raise _err(str(e), 502)
    return {"ok": True, "n_points": len(traj)}


@app.post("/api/gripper")
async def gripper(body: GripperBody):
    _tour_guard()
    if not STATE.robot:
        raise _err("机器人未连接", 409)
    side = _normalize_arm(body.side)
    try:
        return await _call(STATE.robot.set_gripper, side,
                           body.position, body.speed)
    except RobotError as e:
        raise _err(str(e), 502)


@app.get("/api/effector")
async def effector_status():
    """末端执行器探测:各臂 type(gripper/hand/null=未检测到)。

    末端由底层驱动上报(:8000 只转发),null 说明该臂没挂/没上电/线缆断,
    夹爪按钮会报"未检测到末端执行器"——这个接口让 UI 提前说清楚。"""
    if not STATE.robot:
        raise _err("机器人未连接", 409)
    try:
        states = await _call(STATE.robot.get_manipulator_states)
    except RobotError as e:
        raise _err(str(e), 502)
    out = {}
    for arm_n, side in (("armleft", "left"), ("armright", "right")):
        info = states.get(side) or {}
        item = {"type": info.get("type")}
        if info.get("type") == "gripper":
            item["open"] = (info.get("open") or {}).get("position")
        out[arm_n] = item
    return out


# ===========================================================================
# 示教(joint / cartesian)保存 / 加载 / 列出 / 删除 / 回放
# ===========================================================================
def _teach_path(kind: str, name: str) -> Path:
    safe = "".join(c for c in name if c not in r'\/:*?"<>|')
    return TEACH_DIR / f"{kind}__{safe}.json"


@app.get("/api/teach/{kind}/list")
def teach_list(kind: str):
    if kind not in ("joint_teach", "cartesian_teach"):
        raise _err("kind 必须是 joint_teach/cartesian_teach")
    TEACH_DIR.mkdir(parents=True, exist_ok=True)
    items = []
    for p in sorted(TEACH_DIR.glob(f"{kind}__*.json")):
        try:
            t = TeachFile.load(p)
            items.append({
                "name": t.name,
                "file": p.name,
                "arm": t.arm,
                "speed": t.speed,
                "created": t.created,
                "n_points": len(t.points),
            })
        except Exception:                                       # noqa: BLE001
            continue
    return {"kind": kind, "items": items}


@app.get("/api/teach/{kind}/load")
def teach_load(kind: str, name: str = Query(...)):
    if kind not in ("joint_teach", "cartesian_teach"):
        raise _err("kind 必须是 joint_teach/cartesian_teach")
    p = _teach_path(kind, name)
    if not p.is_file():
        raise _err("工程不存在", 404)
    t = TeachFile.load(p)
    return {
        "kind": t.kind, "name": t.name, "arm": t.arm,
        "speed": t.speed, "created": t.created, "points": t.points,
    }


@app.delete("/api/teach/{kind}/delete")
def teach_delete(kind: str, name: str = Query(...)):
    if kind not in ("joint_teach", "cartesian_teach"):
        raise _err("kind 必须是 joint_teach/cartesian_teach")
    p = _teach_path(kind, name)
    if p.is_file():
        p.unlink()
    return {"ok": True}


@app.post("/api/teach/save")
def teach_save(body: TeachSaveBody):
    if body.kind not in ("joint_teach", "cartesian_teach"):
        raise _err("kind 必须是 joint_teach/cartesian_teach")
    if not body.name.strip():
        raise _err("name 不能为空")
    arm_n = _normalize_arm(body.arm)
    t = TeachFile(body.kind, arm_n)
    t.name = body.name.strip()
    t.speed = _speed_of(arm_n, body.speed)      # 存当前全局速度作记录
    for pt in body.points:
        if body.kind == "joint_teach":
            jd = pt.get("joints_deg")
            if not (isinstance(jd, list) and len(jd) == 7):
                continue
            t.add_joint_point(jd, pt.get("gripper"), pt.get("note", ""))
        else:
            pos = pt.get("position")
            ori = pt.get("orientation")
            if not (isinstance(pos, list) and len(pos) == 3 and
                    isinstance(ori, list) and len(ori) == 4):
                continue
            t.add_cartesian_point(pos, ori, pt.get("gripper"), pt.get("note", ""))
    p = _teach_path(body.kind, t.name)
    t.save(p)
    return {"ok": True, "path": str(p), "n_points": len(t.points)}


@app.post("/api/teach/joint/play")
async def teach_joint_play(body: TeachPlayBody):
    _tour_guard_active()
    if not STATE.robot:
        raise _err("机器人未连接", 409)
    arm_n = _normalize_arm(body.arm)
    p = _teach_path("joint_teach", body.name)
    if not p.is_file():
        raise _err("工程不存在", 404)
    t = TeachFile.load(p)
    traj = t.joints_list()
    if not traj:
        raise _err("工程无路点", 400)
    speed = _speed_of(arm_n, body.speed)      # 全局速度优先于工程存的值
    try:
        await _call(STATE.robot.move_robotarm_traj, arm_n, traj, 1, 120.0, speed)
    except RobotError as e:
        if _is_preempted(str(e)):
            return {"ok": True, "preempted": True, "n_points": len(traj)}
        raise _err(str(e), 502)
    return {"ok": True, "n_points": len(traj)}


@app.post("/api/teach/cart/play")
async def teach_cart_play(body: TeachPlayBody):
    """笛卡尔示教回放:相邻路点位姿差值用 IK 规划为关节轨迹,逐段下发。

    资源允许的话可全段合并为一次 move_robotarm_traj,简化实现。
    """
    _tour_guard_active()
    if not STATE.robot:
        raise _err("机器人未连接", 409)
    arm_n = _normalize_arm(body.arm)
    p = _teach_path("cartesian_teach", body.name)
    if not p.is_file():
        raise _err("工程不存在", 404)
    t = TeachFile.load(p)
    if not t.points:
        raise _err("工程无路点", 400)
    speed = _speed_of(arm_n, body.speed)      # 全局速度优先于工程存的值

    # 起点为当前末端
    cur = _end_pose(arm_n)
    cur_pos = cur.get("position") or cur.get("pos")
    cur_quat = cur.get("orientation") or cur.get("quat")
    if not (isinstance(cur_pos, (list, tuple)) and isinstance(cur_quat, (list, tuple))):
        raise _err("当前末端位姿数据不完整", 502)

    # 逐段 IK
    segs = 0
    for pt in t.points:
        pos = pt.get("position")
        ori = pt.get("orientation")
        if not (isinstance(pos, list) and len(pos) == 3 and
                isinstance(ori, list) and len(ori) == 4):
            continue
        try:
            rpy = _quat_to_rpy(ori)
        except Exception:                                       # noqa: BLE001
            rpy = [0.0, 0.0, 0.0]
        q = _q_deg(arm_n)
        try:
            out = await _call(plan_cartesian_path, arm_n, q,
                              op="target", target_pos_m=pos,
                              target_rpy_deg=rpy,
                              cur_pos_m=list(cur_pos), cur_quat=list(cur_quat))
        except RobotError as e:
            if getattr(e, "planner_unavailable", False):
                raise _err(str(e), 503)
            raise _err(str(e), 502)
        traj = out.get("waypoints_deg")
        if not traj:
            raise _err("逆解未返回轨迹", 502)
        try:
            await _call(STATE.robot.move_robotarm_traj, arm_n, traj, 1,
                        60.0, speed)
        except RobotError as e:
            raise _err(str(e), 502)
        cur_pos, cur_quat = pos, ori
        segs += 1
    return {"ok": True, "segments": segs}


def _quat_to_rpy(quat: list) -> list:
    """四元数 (x, y, z, w) → RPY 度。粗略实现,够用于回放目标姿态。"""
    import math
    x, y, z, w = quat
    # roll
    sinr_cosp = 2 * (w * x + y * z)
    cosr_cosp = 1 - 2 * (x * x + y * y)
    roll = math.atan2(sinr_cosp, cosr_cosp)
    sinp = 2 * (w * y - z * x)
    pitch = math.copysign(math.pi / 2, sinp) if abs(sinp) >= 1 \
            else math.asin(sinp)
    siny_cosp = 2 * (w * z + x * y)
    cosy_cosp = 1 - 2 * (y * y + z * z)
    yaw = math.atan2(siny_cosp, cosy_cosp)
    return [math.degrees(roll), math.degrees(pitch), math.degrees(yaw)]


# ===========================================================================
# 物料检测(pose_service 独立子进程)
# ===========================================================================
def _stop_pose_proc() -> None:
    global _POSE_PROC
    p = _POSE_PROC
    if p and p.poll() is None:
        try:
            p.send_signal(signal.SIGTERM)
            p.wait(timeout=3)
        except Exception:                                       # noqa: BLE001
            try: p.kill()
            except Exception:                                   # noqa: BLE001
                pass
    _POSE_PROC = None


@app.get("/api/pose_service/health")
def pose_service_health():
    import urllib.request
    try:
        with urllib.request.urlopen(f"http://127.0.0.1:{_POSE_PORT}/health",
                                    timeout=1.0) as r:
            # 端口探活优先:webapp 重启后上一代拉起的 pose_service 成了
            # 外部孤儿,只认 _POSE_PROC 会误报"未启动"(与 camera_bridge
            # 的外部复用同款处理,2026-10-21)
            external = not (_POSE_PROC is not None
                            and _POSE_PROC.poll() is None)
            return {"alive": True, "port": _POSE_PORT, "external": external,
                    "http_status": r.status}
    except Exception as e:                                      # noqa: BLE001
        return {"alive": False, "port": _POSE_PORT, "reason": str(e)}


def _pose_http(path, timeout=2.0, body=None):
    """:7100 GET/POST(POST 传 JSON); 失败抛异常由调用方处理。"""
    import urllib.request
    url = f"http://127.0.0.1:{_POSE_PORT}{path}"
    data = json.dumps(body).encode() if body is not None else None
    req = urllib.request.Request(
        url, data=data,
        headers={"Content-Type": "application/json"} if data else {},
        method="POST" if data is not None else "GET")
    with urllib.request.urlopen(req, timeout=timeout) as r:
        return json.loads(r.read())


def _pose_pointer_name():
    """上次网页选择的模型文件名; 没选过/文件丢失 → None。"""
    try:
        name = POSE_POINTER_FILE.read_text(encoding="utf-8").strip()
    except OSError:
        return None
    name = Path(name).name
    return name if name.endswith(".pt") and (POSE_MODELS_DIR / name).is_file() \
        else None


def _pose_align_model():
    """把已在跑的 :7100 实例对齐到上次网页选择的模型。
    场景: 重启/开机后 systemd 单元仍钉着旧权重 → 这里热切换回来(自愈);
    服务未起/没选过则不动。失败静默(下次启动服务还会再试)。"""
    name = _pose_pointer_name()
    if not name:
        return
    try:
        h = _pose_http("/health")
        cur = Path(h.get("model", "")).name
        if cur != name:
            _pose_http("/model", timeout=120.0, body={"name": name})
            print(f"[pose] 检测模型已从 {cur} 对齐回上次选择 {name}", flush=True)
    except Exception:                                            # noqa: BLE001
        pass


@app.get("/api/pose_service/models")
def pose_service_models():
    """models/ 内可选权重列表 + 当前加载的模型(物料检测页下拉框用)。"""
    cur, alive, imgsz = None, False, None
    try:
        h = _pose_http("/health")
        alive, imgsz = True, h.get("imgsz")
        cur = Path(h.get("model", "")).name
    except Exception:                                            # noqa: BLE001
        pass
    ptr = _pose_pointer_name()
    models = []
    if POSE_MODELS_DIR.is_dir():
        for f in sorted(POSE_MODELS_DIR.glob("*.pt")):
            models.append({
                "name": f.name,
                "label": POSE_MODEL_LABELS.get(f.name, f.name),
                "size_mb": round(f.stat().st_size / 1e6, 1),
                "active": f.name == (ptr or cur),
            })
    return {"alive": alive, "current": cur, "imgsz": imgsz, "models": models}


class PoseModelBody(BaseModel):
    name: str                     # models/ 内文件名,如 haidai_best.pt


@app.post("/api/pose_service/model")
def pose_service_set_model(body: PoseModelBody):
    """热切换检测模型(加载+预热 ~10s);选择持久化,双臂流水线吸料同享。"""
    fn = Path(body.name).name
    if not fn.endswith(".pt"):
        raise _err("只允许 models/ 内 .pt 权重文件", 400)
    if not (POSE_MODELS_DIR / fn).is_file():
        raise _err(f"模型不存在: models/{fn}", 404)
    try:                                   # 服务没起先拉起,再热切换
        _pose_http("/health")
    except Exception:                                            # noqa: BLE001
        r = pose_service_start()
        if not r.get("already_running"):
            for _ in range(40):           # 首次加载+warmup ~10s
                time.sleep(1.0)
                try:
                    _pose_http("/health")
                    break
                except Exception:                                # noqa: BLE001
                    pass
    try:
        r = _pose_http("/model", timeout=120.0, body={"name": fn})
    except Exception as e:                                       # noqa: BLE001
        raise _err(f"切换失败: {e}", 502)
    if not r.get("ok"):
        raise _err(r.get("error", "未知错误"), 500)
    return r


@app.post("/api/pose_service/start")
def pose_service_start():
    global _POSE_PROC
    if _POSE_PROC and _POSE_PROC.poll() is None:
        return {"ok": True, "already_running": True, "pid": _POSE_PROC.pid}
    import urllib.request
    try:                                    # 外部实例(孤儿)占用则直接复用
        with urllib.request.urlopen(f"http://127.0.0.1:{_POSE_PORT}/health",
                                    timeout=1.0) as r:
            if r.status == 200:
                _pose_align_model()         # systemd 实例可能钉着旧权重,拉齐
                return {"ok": True, "already_running": True,
                        "external": True, "port": _POSE_PORT}
    except Exception:                                          # noqa: BLE001
        pass
    if not Path(POSE_YOLO_ENV_PY).is_file():
        raise _err(f"找不到 yolo11_env 解释器({POSE_YOLO_ENV_PY})", 500)
    script = Path(__file__).resolve().with_name("pose_service.py")
    if not script.is_file():
        raise _err(f"pose_service.py 不存在: {script}", 500)
    weights = None
    ptr = _pose_pointer_name()              # 上次网页选择的模型优先
    if ptr:
        weights = POSE_MODELS_DIR / ptr
    else:
        weights = POSE_MODELS_DIR / "weilong_pose_best.pt"
    if not weights.is_file():
        # 兜底: 本地没拷权重时用 upper_computer 的源文件(日志会提示)
        alt = Path(os.environ.get(
            "POSE_WEIGHTS", "/home/user/tianlian/upper_computer/models/weilong_pose_best.pt"))
        weights = alt if alt.is_file() else weights
    if not weights.is_file():
        raise _err(f"找不到模型权重(找过 {script.parent / 'models'} 与 "
                   f"upper_computer/models): {weights}", 500)
    env = os.environ.copy()
    env.pop("PYTHONHOME", None)
    env.pop("PYTHONPATH", None)      # 清 ROS2 路径,避免干扰 venv
    # 只补 venv 里 torch 缺的 cusparselt;cuDNN/cuBLAS 等用系统 Jetson CUDA 栈
    # (venv 自带 cudnn 目录会覆盖系统版本 → CUDNN_STATUS_NOT_INITIALIZED, 勿加)
    extra = [f"{POSE_YOLO_ENV_SITE}/nvidia/cusparselt/lib"]
    env["LD_LIBRARY_PATH"] = ":".join(extra + [env.get("LD_LIBRARY_PATH", "")])
    log_f = open(script.parent / "logs" / "pose_service.log", "ab")
    _POSE_PROC = subprocess.Popen(
        [POSE_YOLO_ENV_PY, str(script), "--weights", str(weights)], env=env,
        stdout=log_f, stderr=subprocess.STDOUT,
    )
    return {"ok": True, "pid": _POSE_PROC.pid, "port": _POSE_PORT}


@app.post("/api/pose_service/stop")
def pose_service_stop():
    _stop_pose_proc()
    return {"ok": True}


@app.post("/api/pose_service/detect")
async def pose_service_detect(body: PoseDetectBody):
    """取指定相机最新一帧,送 pose_service 推理,返回 JSON + annotated JPEG。"""
    if not STATE.camera:
        raise _err("机器人未连接 / 相机未启动", 409)
    data = STATE.camera.latest(body.cam)
    if not data:
        # 该相机还没开流(比如直接进本页就点检测):自动拉起,等第一帧
        STATE.camera.start(body.cam, 1000)
        for _ in range(8):
            await asyncio.sleep(0.5)
            data = STATE.camera.latest(body.cam)
            if data:
                break
    if not data:
        err = STATE.camera.last_error(body.cam)
        raise _err(f"相机 {body.cam} 暂无帧" + (f"({err})" if err else ""), 503)
    import urllib.request
    url = f"http://127.0.0.1:{_POSE_PORT}/detect?conf={body.conf}"
    req = urllib.request.Request(url, data=data,
                                 headers={"Content-Type": "application/octet-stream"},
                                 method="POST")
    try:
        with urllib.request.urlopen(req, timeout=30) as r:
            payload = json.loads(r.read())
    except Exception as e:                                      # noqa: BLE001
        raise _err(f"推理失败: {e}", 502)
    return {
        "cam": body.cam,
        "image_b64": payload.get("image_b64"),
        "detections": payload.get("detections", []),
        "image_size": payload.get("image_size"),
    }


# ===========================================================================
# 一步到位: 检测 → 左臂吸取
# ===========================================================================
class PickScanBody(BaseModel):
    replay: bool = True            # 先回放扫描位再扫(会动臂)


class PickStartBody(BaseModel):
    bag_index: Optional[int] = None    # 吸取第几袋(扫描表 #,缺省 1)
    dry_run: bool = True               # 干跑(只规划不动臂)
    use_last_scan: bool = False        # 用上次扫描结果(不再检测)
    press_mm: Optional[float] = None   # 覆盖下压(0..10)
    hold_s: Optional[float] = None     # 覆盖保持时长


class PickAlignBody(BaseModel):
    bag_order: int                     # 校正的袋号(上次扫描表 #)
    per_bag_only: bool = False         # 只写分袋残差,不动全局


def _pick_robot():
    if not STATE.robot:
        raise _err("机器人未连接", 409)
    return STATE.robot


@app.get("/api/pick/config")
def pick_config_get():
    cfg = pick_store.load_config()
    local_w = Path(__file__).resolve().parent / "models" / "weilong_pose_best.pt"
    return {
        "config": cfg,
        "handeye": pick_store.handeye_info(),
        "weights_ok": local_w.is_file() or Path(os.environ.get(
            "POSE_WEIGHTS",
            "/home/user/tianlian/upper_computer/models/weilong_pose_best.pt"
        )).is_file(),
        "last_scan": pick_store.load_last_scan() is not None,
        "role_warning": ("" if cfg.get("cam_role") == pick_store.CALIBRATED_ROLE
                         else f"手眼标定绑定相机 '{pick_store.CALIBRATED_ROLE}',"
                              f"当前选 '{cfg.get('cam_role')}' 定位会错!"),
    }


@app.post("/api/pick/config")
def pick_config_set(body: dict):
    try:
        cfg = pick_store.update_config(body or {})
    except ValueError as e:
        raise _err(str(e), 400)
    return {"ok": True, "config": cfg}


@app.get("/api/pick/depth/health")
def pick_depth_health():
    return _PICK_PROVIDER.health()


@app.post("/api/pick/teach/scan_pose")
def pick_teach_scan_pose():
    """把当前关节角+末端位姿存为扫描位(不动臂)。"""
    robot = _pick_robot()
    cfg = pick_store.load_config()
    arm = cfg.get("arm", "armleft")
    try:
        q = robot.get_joint_angles().get(arm) or []
        ep = robot.get_end_poses().get(arm) or {}
    except RobotError as e:
        raise _err(str(e), 502)
    if not q or not ep.get("position"):
        raise _err("读取当前关节/位姿失败(臂未上电?)", 502)
    cfg["scan_pose"] = {
        "joints_deg": [round(float(v), 3) for v in q],
        "end_pose": ep,
        "created": time.strftime("%Y-%m-%d %H:%M:%S"),
    }
    pick_store.save_config(cfg)
    return {"ok": True, "scan_pose": cfg["scan_pose"],
            "hint": "扫描位已更新;若之前做过对准校正,建议复验一次"}


@app.post("/api/pick/teach/hover_pose")
def pick_teach_hover_pose(clear: bool = False):
    """存/清除吸取悬停位(袋上方·与吸取同解枝;不动臂)。

    吸取流程变为: 扫描位扫描 → 关节回放悬停位 → 小行程笛卡尔下探。
    ?clear=1 清除(回退为扫描位直接吸取)。"""
    robot = _pick_robot()
    cfg = pick_store.load_config()
    if clear:
        cfg["hover_pose"] = None
        pick_store.save_config(cfg)
        return {"ok": True, "hover_pose": None, "hint": "悬停位已清除,"
                "吸取回到扫描位直接下探"}
    arm = cfg.get("arm", "armleft")
    try:
        q = robot.get_joint_angles().get(arm) or []
        ep = robot.get_end_poses().get(arm) or {}
    except RobotError as e:
        raise _err(str(e), 502)
    if not q or not ep.get("position"):
        raise _err("读取当前关节/位姿失败(臂未上电?)", 502)
    cfg["hover_pose"] = {
        "joints_deg": [round(float(v), 3) for v in q],
        "end_pose": ep,
        "created": time.strftime("%Y-%m-%d %H:%M:%S"),
    }
    pick_store.save_config(cfg)
    return {"ok": True, "hover_pose": cfg["hover_pose"],
            "hint": "悬停位已更新;吸取将: 扫描位扫描→关节回放悬停位→小行程下探"}


@app.post("/api/pick/teach/avoid_pose")
def pick_teach_avoid_pose(clear: bool = False):
    """存/清除吸取过渡点(不动臂)。2026-12-11: 识别完先到这个示教点,再从
    它一段直线去袋心 —— A1/扫描位到深袋的斜线会擦筐底/下层袋。走直线,
    规划不出时吸取页发人工干预、流水线挂起(与直达一致);点由人示教,
    开关在『物料检测』页『过渡点』勾选(?clear=1 只清点位,开关另存)。"""
    robot = _pick_robot()
    cfg = pick_store.load_config()
    if clear:
        cfg["avoid_pose"] = None
        pick_store.save_config(cfg)
        return {"ok": True, "avoid_pose": None,
                "hint": "过渡点已清除(开关若仍勾着,吸取会自动走直达)"}
    arm = cfg.get("arm", "armleft")
    try:
        q = robot.get_joint_angles().get(arm) or []
        ep = robot.get_end_poses().get(arm) or {}
    except RobotError as e:
        raise _err(str(e), 502)
    if not q or not ep.get("position"):
        raise _err("读取当前关节/位姿失败(臂未上电?)", 502)
    cfg["avoid_pose"] = {
        "joints_deg": [round(float(v), 3) for v in q],
        "end_pose": ep,
        "created": time.strftime("%Y-%m-%d %H:%M:%S"),
    }
    pick_store.save_config(cfg)
    return {"ok": True, "avoid_pose": cfg["avoid_pose"],
            "hint": "过渡点已保存;勾选『过渡点』后: 识别完 → 过渡点 → 袋心,"
                    "吸完原路先退回过渡点"}


@app.post("/api/pick/teach/align")
def pick_teach_align(body: PickAlignBody):
    """人工微调吸嘴到正确吸附点后存残差 + 对准姿态基准。"""
    robot = _pick_robot()
    cfg = pick_store.load_config()
    arm = cfg.get("arm", "armleft")
    try:
        ep = robot.get_end_poses().get(arm) or {}
    except RobotError as e:
        raise _err(str(e), 502)
    pos, quat = ep.get("position"), ep.get("orientation")
    if not pos or not quat:
        raise _err("末端位姿读取失败", 502)
    try:
        info = compute_align_residual(cfg, body.bag_order, pos)
    except ValueError as e:
        raise _err(str(e), 400)
    if body.per_bag_only:
        # 分袋残差按固定位置标号(L层-位)存: 顺位号会随吸走右边的袋而变
        last = pick_store.load_last_scan() or {}
        tgt = next((r for r in (last.get("rows") or [])
                    if r.get("order") == body.bag_order), {})
        key = str(tgt.get("label") or body.bag_order)
        cfg.setdefault("per_bag_residual_mm", {})[key] = \
            info["residual_mm"]
    else:
        cfg["residual_mm"] = info["residual_mm"]
    cfg["align"] = {
        "rpy_deg": [round(v, 2) for v in quat_to_rpy_deg(quat)],
        "z_ref_m": info["z_ref_m"],
        "bag_order": body.bag_order,
        "per_bag_only": body.per_bag_only,
        "created": time.strftime("%Y-%m-%d %H:%M:%S"),
    }
    pick_store.save_config(cfg)
    return {"ok": True, **info, "align": cfg["align"],
            "stored_as": "per_bag" if body.per_bag_only else "global"}


@app.post("/api/pick/scan")
async def pick_scan(body: PickScanBody):
    """扫描(可先回放扫描位): 检测+深度+手眼 → 袋表。"""
    _tour_guard_active()
    robot = _pick_robot()
    if _FLOW.running:
        raise _err("双臂流水线运行中,请先停流水线", 409)
    _dbg_guard()
    cfg = pick_store.load_config()
    try:
        out = await _call(scan_once, robot, _PICK_PROVIDER, cfg,
                          replay=body.replay)
        if cfg.get("precheck_after_scan", True) and out.get("rows"):
            # 预检只是附加信息(表内标可达): 它出任何问题都不能让扫描失败
            try:
                out["rows"] = await _call(precheck_rows, robot, cfg,
                                          out["rows"], out["end_pose"])
                last = pick_store.load_last_scan()   # 标注写回 last_scan,
                if last and last.get("rows"):        # use_last_scan 也看得到
                    last["rows"] = out["rows"]
                    pick_store.save_last_scan(last)
            except Exception as e:                       # noqa: BLE001
                out["precheck_error"] = f"{type(e).__name__}: {e}"
    except DepthError as e:
        raise _err(str(e), 503)
    except RobotError as e:
        raise _err(str(e), 502)
    except ValueError as e:
        raise _err(str(e), 400)
    return out


@app.post("/api/pick/start")
def pick_start(body: PickStartBody):
    global _PICK_JOB
    _tour_guard_active()
    robot = _pick_robot()
    if _FLOW.running:
        raise _err("双臂流水线运行中,请先停流水线", 409)
    _dbg_guard()
    with _PICK_LOCK:
        if _PICK_JOB is not None and not _PICK_JOB._done:
            raise _err("已有吸取任务在跑(先停止或等完成)", 409)
        cfg = pick_store.load_config()
        try:
            job = PickJob(robot, _PICK_PROVIDER, cfg,
                          bag_index=body.bag_index, dry_run=body.dry_run,
                          use_last_scan=body.use_last_scan,
                          press_mm=body.press_mm, hold_s=body.hold_s)
        except FileNotFoundError as e:              # 手眼文件缺失,构造即验
            raise _err(str(e), 500)
        # 操作者重新发起吸取 = 已对上一条干预信号做过处理;仍不处理的袋
        # 会再次触发新信号,不会丢告警
        intervention.HUB.ack(acked_by="pick_start", note="新一次吸取任务启动")
        _PICK_JOB = job
        threading.Thread(target=job.run, daemon=True,
                         name="pick-job").start()
    return {"ok": True, "job_started": True,
            "dry_run": body.dry_run, "bag_index": body.bag_index}


@app.get("/api/pick/status")
def pick_status():
    if _PICK_JOB is None:
        return {"running": False, "phase": "idle"}
    return _PICK_JOB.status()


@app.post("/api/pick/stop")
def pick_stop():
    if _PICK_JOB is None or _PICK_JOB._done:
        return {"ok": True, "note": "无运行中的任务"}
    _PICK_JOB.abort_event.set()
    return {"ok": True, "note": "已请求软停(在段边界生效);中途硬停用顶部 ⛔"}


@app.post("/api/pick/return")
def pick_return():
    """独立安全返回: 臂停在袋位/任意中间位时,一段笛卡尔直线回扫描位
    (与 direct 下探同一条线族的反向;吸取任务自己的返回是原路退回)。
    复用 _PICK_JOB 槽位 —— status/软停/清扫全部沿用。"""
    global _PICK_JOB
    _tour_guard_active()
    robot = _pick_robot()
    if _FLOW.running:
        raise _err("双臂流水线运行中,请先停流水线", 409)
    _dbg_guard()
    with _PICK_LOCK:
        if _PICK_JOB is not None and not _PICK_JOB._done:
            raise _err("已有吸取任务在跑(先停止或等完成)", 409)
        cfg = pick_store.load_config()
        sp = cfg.get("scan_pose") or {}
        if not ((sp.get("end_pose") or {}).get("position")
                and (sp.get("end_pose") or {}).get("orientation")):
            raise _err("未示教扫描位,无法返回(先『存当前为扫描位』)", 400)
        try:
            job = PickJob(robot, _PICK_PROVIDER, cfg, return_only=True)
        except FileNotFoundError as e:              # 手眼文件缺失,构造即验
            raise _err(str(e), 500)
        _PICK_JOB = job
        threading.Thread(target=job.run, daemon=True,
                         name="pick-return").start()
    return {"ok": True, "job_started": True}


# ===========================================================================
# 双臂上下料流水线
# ===========================================================================
class FlowArmBody(BaseModel):
    arm: str


class FlowArmActionBody(FlowArmBody):
    action: str
    # 双仓投放(流水线3 右臂): L=左仓路点(缺省,原行为)/ R=右仓尾段。
    # 仅 B3/B4/B5 支持 R;其它动作传 R 由 flow_store 拒绝
    bin: str = "L"
    # B4 分层放料(2026-12-10): true=该仓『第 1 次(低位)』那套路点(仅右臂
    # B4_place 支持,别的动作/臂一律 400);缺省 false=原点位(高位,原行为)
    low: bool = False
    # level 是 12-10 上午那版页面(只存在了一小时,当时的语义=『第 2 次(高位)』)
    # 带的旧字段,留着只为拦没刷新的旧页面: 只认缺省/1(=原点位,等价于不带),
    # 其余一律 400 —— 不拦的话,旧页面在那一列加点/删点会落到原点位上
    level: int = 1


class FlowWpDelBody(FlowArmActionBody):
    index: int


class FlowWpMoveBody(FlowWpDelBody):
    offset: int                 # -1 前移 / +1 后移


class FlowCenterMarkBody(FlowWpDelBody):
    center: bool                # True=中点 / False=取消


class FlowWpWaitBody(FlowWpDelBody):
    seconds: float = 0.0        # >0=到点后等待 N 秒 / <=0=取消


class FlowVacBody(FlowArmActionBody):
    event: str = "none"          # grab / release / none
    at: str = "end"              # start / end / 路点序号


class FlowTitleBody(FlowArmActionBody):
    title: str


class FlowBinSplitBody(FlowArmBody):
    action: str
    split: int = 0             # 双仓动作共享前缀点数(0~len(waypoints))


class FlowAlignBody(BaseModel):
    arm: str
    which: str = "align"         # align=中间件 / align2=料仓(仅右臂)


class FlowStartBody(BaseModel):
    step_mode: bool = False
    arms: str | None = None      # None=双臂连续 / "left"|"right"=单臂测试1循环
                                 # / "cutter"=裁剪机构测试(臂不动作,只动机构)
    rounds: int | None = None    # None/0=连续不限轮 / N=每臂跑满 N 循环自动停
    valve_real: bool = False     # 仅 arms="cutter": 吸盘电磁阀同步真动
                                 # (缺省只按实拍耗时占位,不动阀)


def _flow_arm(s: str) -> str:
    try:
        return _normalize_arm(s)
    except HTTPException as e:
        raise _err(f"{e.detail}(armleft/armright)", 400) from None


def _flow_bin(s: str | None) -> str:
    """双仓参数归一: L/R(缺省 L;其它值 400)。"""
    b = (s or "L").upper()
    if b not in ("L", "R"):
        raise _err('bin 只能是 "L"(左仓)/"R"(右仓)', 400)
    return b


def _flow_low(arm: str, action: str, low, level) -> bool:
    """分层放料的"低位"标记归一 → 这次操作的是不是该仓『第 1 次(低位)』那套路点。
    low=true 仅右臂 B4_place 支持,别的动作/臂一律 400。
    level=旧页面带的废弃字段(见 FlowArmActionBody): 缺省/1 放行,其余 400。"""
    try:
        lv = int(level if level is not None else 1)
    except (TypeError, ValueError):
        lv = -1
    if lv != 1:
        raise _err("level=2 已废弃: 分层放料已改成『原点位=高位(默认)、新加的"
                   "=第 1 次(低位)』,操作低位那套请带 low=true —— 页面版本旧了,"
                   "请刷新后再点", 400)
    low = bool(low)
    if low and (arm != "armright" or action != flow_store.TWO_LEVEL_ACTION):
        raise _err(f"分层放料仅右臂 {flow_store.TWO_LEVEL_ACTION} 支持(low=true)",
                   400)
    return low


def _flow_guard_moving():
    if _FLOW.running:
        raise _err("流水线运行中,不能示教/试跑(先停流水线)", 409)
    _tour_guard()      # 协作运行中(含站与站之间): 流水线归协作管,不许手动示教/试跑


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


@app.get("/api/flow/config")
def flow_config_get():
    return _flow_config_payload()


def _flow_config_payload() -> dict:
    """flow 配置页一次性载荷(配置 + 就绪 + 方案列表)。"""
    cfg = flow_store.load_config()
    return {
        "config": cfg,
        "readiness": flow_store.readiness(cfg),
        "handeye": {a: flow_store.handeye_info(a) for a in flow_store.ARM_KEYS},
        "actions_meta": flow_store.ACTIONS_META,
        "post_grip_slots": flow_store.POST_GRIP_SLOTS,
        "pick_scan_pose": bool(pick_store.load_config().get("scan_pose")),
        "flows": {"active": flow_store.active_flow(),
                  "list": flow_store.list_flows()},
        # 点位调试状态(各臂会话/哪些臂启动流水线会做 PBVS);界面据此出路点行的「到这」
        "debug": flow_debug.brief(cfg),
    }


@app.get("/api/flow/flows")
def flow_flows_list():
    return {"active": flow_store.active_flow(),
            "flows": flow_store.list_flows()}


class FlowNameBody(BaseModel):
    name: str
    copy_from: str | None = None      # 新建用:空串=空白骨架,None=克隆当前


@app.post("/api/flow/flows/active")
def flow_flows_switch(body: FlowNameBody):
    _flow_guard_moving()               # 运行中不换方案(引擎按方案缓存)
    _tour_guard_active()               # 协作期间所有站点跑同一套方案,不换
    try:
        flow_store.set_active_flow(body.name)
    except ValueError as e:
        raise _err(str(e), 400)
    return _flow_config_payload()


@app.post("/api/flow/flows/create")
def flow_flows_create(body: FlowNameBody):
    """新建方案:默认克隆当前(改完互不影响);copy_from="" 为空白骨架。
    建好自动切换到新方案。"""
    _flow_guard_moving()
    _tour_guard_active()
    try:
        src = body.copy_from if body.copy_from is not None \
            else flow_store.active_flow()
        name = flow_store.create_flow(body.name, copy_from=src or None)
        flow_store.set_active_flow(name)
    except ValueError as e:
        raise _err(str(e), 400)
    return _flow_config_payload()


@app.post("/api/flow/flows/delete")
def flow_flows_delete(body: FlowNameBody):
    _flow_guard_moving()
    _tour_guard_active()
    try:
        flow_store.delete_flow(body.name)
    except ValueError as e:
        raise _err(str(e), 400)
    return {"ok": True, "active": flow_store.active_flow(),
            "flows": flow_store.list_flows()}


@app.post("/api/flow/config")
def flow_config_set(body: dict):
    _tour_guard()       # 协作运行中不改方案参数(站与站之间改 SIM/开关有风险;要调先 ⏸)
    try:
        cfg = flow_store.update_config(body or {})
    except ValueError as e:
        raise _err(str(e), 400)
    return {"ok": True, "config": cfg,
            "readiness": flow_store.readiness(cfg)}


# ── 裁剪机构(Jetson 推杆+升降台,流水线3)手动面板 ──────────────────
class FlowCutterCmdBody(BaseModel):
    cmd: str              # status/stop/lift_lowest/lift_middle/lift_highest/
                          # lift_up_revs/lift_down_revs/push/push_lift_down/
                          # push_lift_up
    revs: float | None = None   # lift_*_revs 用的圈数(默认 1)


_CUTTER_CMD_HELP = ("cmd 可选: status stop lift_lowest lift_middle "
                    "lift_highest lift_up_revs lift_down_revs push "
                    "push_lift_down push_lift_up valve_on valve_off")


def _cutter_flow_of_active_cfg(log=None) -> cutter_client.CutterFlow:
    cc = (flow_store.load_config().get("cutter") or {})
    if not cc.get("enabled"):
        raise _err("当前方案未启用裁剪机构(流水线3 才启用)", 400)
    return cutter_client.CutterFlow(cc, log=log)


@app.get("/api/flow/cutter/status")
def flow_cutter_status():
    """连通检查(hello+status,不动机构)—— 面板『查状态』。"""
    try:
        flow = _cutter_flow_of_active_cfg()
        return {"ok": True, "sim": flow.sim, "url": flow.url,
                "status": flow.status()}
    except HTTPException:
        raise
    except CutterError as e:
        raise _err(str(e), 502)


@app.post("/api/flow/cutter/cmd")
def flow_cutter_cmd(body: FlowCutterCmdBody):
    """手动驱动裁剪机构(标定中间点/单步联调)。运动类命令流水线运行中拒绝;
    全部阻塞到 Jetson 回 done(ok=false 会 4xx 并带每条腿的停法)。"""
    if body.cmd not in ("status", "stop", "lift_lowest", "lift_middle",
                        "lift_highest", "lift_up_revs", "lift_down_revs",
                        "push", "push_lift_down", "push_lift_up",
                        "valve_on", "valve_off"):
        raise _err(_CUTTER_CMD_HELP, 400)
    if body.cmd not in ("status", "stop") and not _FLOW.cutter_manual_ok():
        # 运行中一律拒绝 —— 例外(2026-12-09): 流水线正因裁剪机构故障**挂起等人工**
        # 时放行(cutter_manual_ok: 那一刻没有任何流水线线程在给机构发指令)。
        # 人工恢复机构全靠这些按钮,不放行就只能停流水线重来
        _flow_guard_moving()
    flow = _cutter_flow_of_active_cfg()
    try:
        if body.cmd == "status":
            out = flow.status()
        elif body.cmd == "stop":
            out = flow.stop()
        elif body.cmd == "lift_lowest":
            out = flow.lift_lowest()
        elif body.cmd == "lift_middle":
            out = flow.lift_middle()
        elif body.cmd == "lift_highest":
            out = flow.lift_highest()
        elif body.cmd in ("lift_up_revs", "lift_down_revs"):
            revs = float(body.revs or 1.0)
            if not 0.1 <= revs <= 50.0:
                raise _err("revs 需在 0.1~50 圈", 400)
            out = flow.lift_revs("up" if body.cmd == "lift_up_revs"
                                 else "down", revs)
        elif body.cmd in ("valve_on", "valve_off"):
            # 吸盘电磁阀(11-13 接硬件): 即时指令不受 busy 门禁,
            # 但流水线运行中阀归编排管,手动只许停线时用
            out = flow.valve(body.cmd == "valve_on")
        elif body.cmd == "push":
            out = flow.push_cycle(None)
        elif body.cmd == "push_lift_down":
            out = flow.push_cycle("down")
        else:                                   # push_lift_up
            out = flow.push_cycle("up")
    except HTTPException:
        raise
    except CutterError as e:
        raise _err(f"裁剪机构: {e}", 502)
    finally:
        flow.close()
    return {"ok": bool(out.get("ok", True)), "cmd": body.cmd, "done": out}


@app.post("/api/flow/teach/waypoint")
def flow_teach_waypoint(body: FlowArmActionBody):
    """把当前关节角+末端位姿追加为该动作的下一个路点(不动臂)。"""
    _flow_guard_moving()
    robot = _pick_robot()
    arm = _flow_arm(body.arm)
    b = _flow_bin(body.bin)
    low = _flow_low(arm, body.action, body.low, body.level)
    try:
        q = robot.get_joint_angles().get(arm) or []
        ep = robot.get_end_poses().get(arm) or {}
    except RobotError as e:
        raise _err(str(e), 502)
    pos, quat = ep.get("position"), ep.get("orientation")
    if not q or not pos or not quat:
        raise _err("读取当前关节/位姿失败(臂未上电?)", 502)
    q, pose, dbg = _flow_record_pose(arm, q, pos, quat)
    try:
        wp = flow_store.record_waypoint(arm, body.action, q, pose,
                                        bin=b, low=low)
    except ValueError as e:
        raise _err(str(e), 400)
    a = flow_store.load_config()["arms"][arm]["actions"][body.action]
    if low:
        count = len(flow_store.low_waypoints(a, b))
    else:      # 与引入分层放料之前同口径: 左仓=waypoints,右仓=右仓尾段
        count = (len((a.get("bins") or {}).get("tail") or []) if b == "R"
                 else len(a["waypoints"]))
    return {"ok": True, "waypoint": wp, "bin": b, "low": low, "count": count,
            "debug": dbg}


@app.post("/api/flow/teach/waypoint/delete")
def flow_teach_waypoint_del(body: FlowWpDelBody):
    arm = _flow_arm(body.arm)
    try:
        flow_store.delete_waypoint(arm, body.action, body.index,
                                   bin=_flow_bin(body.bin),
                                   low=_flow_low(arm, body.action, body.low,
                                                 body.level))
    except ValueError as e:
        raise _err(str(e), 400)
    return {"ok": True}


@app.post("/api/flow/teach/waypoint/overwrite")
def flow_teach_waypoint_overwrite(body: FlowWpDelBody):
    """把当前关节角+末端位姿覆盖到第 index 个路点(不动臂,其余点不动)。"""
    _flow_guard_moving()
    robot = _pick_robot()
    arm = _flow_arm(body.arm)
    b = _flow_bin(body.bin)
    low = _flow_low(arm, body.action, body.low, body.level)
    try:
        q = robot.get_joint_angles().get(arm) or []
        ep = robot.get_end_poses().get(arm) or {}
    except RobotError as e:
        raise _err(str(e), 502)
    pos, quat = ep.get("position"), ep.get("orientation")
    if not q or not pos or not quat:
        raise _err("读取当前关节/位姿失败(臂未上电?)", 502)
    q, pose, dbg = _flow_record_pose(arm, q, pos, quat)
    try:
        wp = flow_store.overwrite_waypoint(
            arm, body.action, body.index, q, pose, bin=b, low=low)
    except ValueError as e:
        raise _err(str(e), 400)
    return {"ok": True, "waypoint": wp, "debug": dbg}


@app.post("/api/flow/teach/waypoint/move")
def flow_teach_waypoint_move(body: FlowWpMoveBody):
    """第 index 个路点与相邻路点交换位置(offset=-1/+1)。"""
    _flow_guard_moving()
    arm = _flow_arm(body.arm)
    try:
        flow_store.move_waypoint(arm, body.action, body.index, body.offset,
                                 bin=_flow_bin(body.bin),
                                 low=_flow_low(arm, body.action, body.low,
                                               body.level))
    except ValueError as e:
        raise _err(str(e), 400)
    return {"ok": True}


@app.post("/api/flow/teach/center_mark")
def flow_teach_center_mark(body: FlowCenterMarkBody):
    """设置/取消路点的"中点"标记(双臂中心互斥按路点细化,不动臂)。"""
    _flow_guard_moving()
    arm = _flow_arm(body.arm)
    try:
        wp = flow_store.mark_center(arm, body.action, body.index, body.center,
                                    bin=_flow_bin(body.bin),
                                    low=_flow_low(arm, body.action, body.low,
                                                  body.level))
    except ValueError as e:
        raise _err(str(e), 400)
    return {"ok": True, "waypoint": wp,
            "center": bool(wp.get("center"))}


@app.post("/api/flow/teach/waypoint/wait")
def flow_teach_waypoint_wait(body: FlowWpWaitBody):
    """设置/取消路点的"到点等待"(回放到该点后停留 N 秒,不动臂)。"""
    _flow_guard_moving()
    arm = _flow_arm(body.arm)
    try:
        wp = flow_store.set_waypoint_wait(arm, body.action, body.index,
                                          body.seconds,
                                          bin=_flow_bin(body.bin),
                                          low=_flow_low(arm, body.action, body.low,
                                                        body.level))
    except ValueError as e:
        raise _err(str(e), 400)
    return {"ok": True, "waypoint": wp, "wait_s": wp.get("wait_s")}


@app.post("/api/flow/teach/bin_split")
def flow_teach_bin_split(body: FlowBinSplitBody):
    """双仓动作设共享前缀点数: waypoints 前 split 点两仓共用,
    其后=左仓尾段(右仓尾段在 bins.tail)。仅右臂 B3/B4/B5。"""
    _flow_guard_moving()
    try:
        b = flow_store.set_bin_split(_flow_arm(body.arm), body.action,
                                     body.split)
    except ValueError as e:
        raise _err(str(e), 400)
    return {"ok": True, "bins": b}


@app.post("/api/flow/teach/clear")
def flow_teach_clear(body: FlowArmActionBody):
    arm = _flow_arm(body.arm)
    try:
        flow_store.clear_action(arm, body.action, bin=_flow_bin(body.bin),
                                low=_flow_low(arm, body.action, body.low,
                                              body.level))
    except ValueError as e:
        raise _err(str(e), 400)
    return {"ok": True}


@app.post("/api/flow/action/vacuum")
def flow_action_vacuum(body: FlowVacBody):
    try:
        a = flow_store.set_action_vacuum(_flow_arm(body.arm), body.action,
                                         body.event, body.at)
    except ValueError as e:
        raise _err(str(e), 400)
    return {"ok": True, "vacuum": a.get("vacuum")}


@app.post("/api/flow/action/title")
def flow_action_title(body: FlowTitleBody):
    """改动作槽位的步骤说明(A几/B几 后面那行提示)。"""
    try:
        t = flow_store.set_action_title(_flow_arm(body.arm), body.action,
                                        body.title)
    except ValueError as e:
        raise _err(str(e), 400)
    return {"ok": True, "title": t}


class FlowLinearBody(FlowArmActionBody):
    linear: bool


@app.post("/api/flow/action/linear")
def flow_action_linear(body: FlowLinearBody):
    """动作『直线到达』开关(2026-12-10): True=各路点按示教位姿走笛卡尔直线
    (与吸取下探同一种走法),False=关节插值回放(原行为)。"""
    arm = _flow_arm(body.arm)
    try:
        flow_store._action(flow_store.load_config(), arm, body.action)   # 槽位校验
        lin = flow_store.set_action_linear(arm, body.action,
                                           bool(body.linear))
    except ValueError as e:
        raise _err(str(e), 400)
    return {"ok": True, "arm": arm, "action": body.action, "linear": lin}


@app.post("/api/flow/action/play")
def flow_action_play(body: FlowArmActionBody):
    """单动作试跑(回放该动作全部路点,含真空触发)。"""
    global _TEST_PLAY
    _tour_guard_active()
    robot = _pick_robot()
    _flow_guard_moving()
    with _TEST_PLAY_LOCK:
        th = _TEST_PLAY.get("thread")
        if th is not None and th.is_alive():
            raise _err("已有试跑在执行(先停止)", 409)
        arm = _flow_arm(body.arm)
        _dbg_guard(arm)
        runner = FlowRunner()               # 一次性上下文:不碰相机/交接
        runner.robot = robot
        runner.cfg = flow_store.load_config()
        runner.runlog = flow_runlog.RunLogger(tag=f"play_{arm}")  # 试跑日志册
        loop = ArmLoop(runner, arm)
        # 点位调试带 Δ 时: 这次试跑走平移后的关节(其余不变)
        dbg_shift = flow_debug.inject_shift(arm, loop)
        try:
            flow_store._action(runner.cfg, arm, body.action)   # 槽位校验
        except ValueError as e:
            raise _err(str(e), 400)
        # 空动作不再拒:run_once 会提示"无路点,跳过"后正常结束
        # (与流水线循环同语义,2026-11-09)
        bin = _flow_bin(body.bin)
        low = _flow_low(arm, body.action, body.low, body.level)   # 分层放料低位
        th = threading.Thread(target=loop.run_once,
                              args=(body.action, bin, low), daemon=True,
                              name=f"flow-test-{arm}")
        _TEST_PLAY = {"runner": runner, "loop": loop, "thread": th}
        th.start()
    return {"ok": True, "arm": arm, "action": body.action, "bin": bin,
            "low": low, "debug_shift": dbg_shift}


@app.post("/api/flow/action/play/stop")
def flow_action_play_stop():
    r = _TEST_PLAY.get("runner")
    if r is None:
        return {"ok": True, "note": "无试跑任务"}
    r.abort_event.set()
    return {"ok": True, "note": "已请求软停(段边界生效)"}


@app.get("/api/flow/action/play/status")
def flow_action_play_status():
    loop = _TEST_PLAY.get("loop")
    th = _TEST_PLAY.get("thread")
    if loop is None:
        return {"running": False}
    out = loop.status()
    out["running"] = bool(th and th.is_alive())
    return out


@app.post("/api/flow/teach/obs_pose")
async def flow_teach_obs_pose(body: FlowAlignBody):
    """把当前臂位记录为该站启动PBVS的独立观察位(不动臂、不需要相机)。
    右臂流水线3 观察位默认=B5点1(初始位);记录后启动PBVS 先回这里
    测一次拿 Δ,参考也应从这个位置录(视差基准才配套)。"""
    _flow_guard_moving()
    robot = _pick_robot()
    arm = _flow_arm(body.arm)
    which = body.which if body.which in ("align", "align2") else "align"
    if which == "align2" and arm != "armright":
        raise _err("align2(料仓)只有右臂有", 400)
    try:
        q = robot.get_joint_angles().get(arm) or []
        if not q:
            raise RobotError("关节读取失败(臂未上电?)")
        ep = (robot.get_end_poses().get(arm)) or {}
        pos, quat = ep.get("position"), ep.get("orientation")
        if not pos or not quat:
            raise RobotError("末端位姿读取失败(臂未上电?)")
        pose = {"joints_deg": [float(v) for v in q],
                "end_pose": {"position": list(pos),
                             "orientation": list(quat)},
                "created": flow_runlog.iso(),
                "note": "手动记录"}
        flow_store.save_obs_pose(arm, which, pose)
    except (RobotError, DepthError) as e:
        raise _err(str(e), 502)
    except ValueError as e:
        raise _err(str(e), 400)
    return {"ok": True, "obs_pose": pose}


@app.post("/api/flow/teach/align_ref")
async def flow_teach_align_ref(body: FlowAlignBody):
    """臂停在对准观察位时,记录码在基座系的位置为该站参考(不动臂)。"""
    _flow_guard_moving()
    robot = _pick_robot()
    arm = _flow_arm(body.arm)
    which = body.which if body.which in ("align", "align2") else "align"
    if which == "align2" and arm != "armright":
        raise _err("align2(料仓)只有右臂有", 400)
    try:
        out = await _call(record_align_ref, robot, _FLOW.cameras,
                          _FLOW.finder, arm, which)
    except FileNotFoundError as e:
        raise _err(f"{e} —— 右臂手眼标定流程见流水线页顶部说明", 500)
    except (RobotError, DepthError) as e:
        raise _err(str(e), 502)
    except ValueError as e:
        raise _err(str(e), 400)
    return out


@app.post("/api/flow/align/test")
async def flow_align_test(body: FlowAlignBody):
    """在当前位姿测一次闸门(不修正、不动臂),验证 Δ/手眼/容差。"""
    _flow_guard_moving()
    robot = _pick_robot()
    arm = _flow_arm(body.arm)
    which = body.which if body.which in ("align", "align2") else "align"
    try:
        return await _call(test_align_gate, robot, _FLOW.cameras,
                           _FLOW.finder, arm, which)
    except FileNotFoundError as e:
        raise _err(str(e), 500)
    except (RobotError, DepthError) as e:
        raise _err(str(e), 502)
    except ValueError as e:
        raise _err(str(e), 400)


@app.post("/api/flow/align/goto")
async def flow_align_goto(body: FlowAlignBody):
    """回到记录参考时的观察位(**动臂**,关节回放),稳定后测 Δ 不修正。"""
    _flow_guard_moving()
    _tour_guard_active()
    th = _TEST_PLAY.get("thread")
    if th is not None and th.is_alive():
        raise _err("试跑执行中,先停止", 409)
    robot = _pick_robot()
    arm = _flow_arm(body.arm)
    which = body.which if body.which in ("align", "align2") else "align"
    if which == "align2" and arm != "armright":
        raise _err("align2(料仓)只有右臂有", 400)
    _dbg_guard(arm)
    try:
        return await _call(goto_align_ref, robot, _FLOW.cameras,
                           _FLOW.finder, arm, which)
    except FileNotFoundError as e:
        raise _err(str(e), 500)
    except (RobotError, DepthError) as e:
        raise _err(str(e), 502)
    except ValueError as e:
        raise _err(str(e), 400)


@app.post("/api/flow/align/fix")
async def flow_align_fix(body: FlowAlignBody):
    """回观察位并**真跑闸门**(测 Δ→超容差实际修正→复测收敛,动臂)。

    单步验证 PBVS 用:与流水线同一条代码路径,修完停在修正后的位置。"""
    _flow_guard_moving()
    _tour_guard_active()
    th = _TEST_PLAY.get("thread")
    if th is not None and th.is_alive():
        raise _err("试跑执行中,先停止", 409)
    robot = _pick_robot()
    arm = _flow_arm(body.arm)
    which = body.which if body.which in ("align", "align2") else "align"
    if which == "align2" and arm != "armright":
        raise _err("align2(料仓)只有右臂有", 400)
    _dbg_guard(arm)
    try:
        return await _call(fix_align_gate, robot, _FLOW, arm, which)
    except FileNotFoundError as e:
        raise _err(str(e), 500)
    except (RobotError, DepthError) as e:
        raise _err(str(e), 502)
    except ValueError as e:
        raise _err(str(e), 400)


def _cutter_preflight() -> dict:
    """裁剪机构启动前预检 + 自动归位(2026-12-09): 控不了就拦在这一步,
    机械臂一步不动;能控但推杆/升降不在原位就先归位再开跑(细节见
    cutter_client.preflight)。裁剪方案未启用或 SIM 时空操作。
    预检不过抛 ValueError(流水线入口转 HTTP 错误,协作线程转"启动失败"
    暂停);返回值的 notes 由调用方在启动后写进运行日志。"""
    try:
        ccfg = flow_store.load_config().get("cutter") or {}
        pf = cutter_client.preflight(ccfg)
    except Exception as e:                                   # noqa: BLE001
        raise ValueError(f"裁剪机构预检出错: {e!r}") from e
    for n in pf.get("notes") or []:
        print(f"[flow] 裁剪预检: {n}", flush=True)           # → webapp.log
    if not pf.get("ok"):
        raise ValueError("裁剪机构预检未通过: "
                         + ";".join(pf.get("missing") or ["未知原因"]))
    return pf


def _flow_start_blocked(reason: str, restart: dict) -> None:
    """流水线启动被裁剪机构预检拦下(flow_start): 除了报 400,发一条带
    「重新启动流水线」入口的警报(横幅 + webhook,告警中心 2026-12-09)——
    处理完在横幅上点一下,按这次的参数把启动流程再走一遍(会重新预检)。"""
    alert_center.ALERTS.raise_start_blocked(
        code="cutter_unreachable", reason=reason,
        message=("裁剪机构不可控,流水线未启动(机械臂未动) —— "
                 f"{reason}。检查 Jetson 上的 ws_control 是否在跑、驱动器供电、"
                 "网线;处理完点「重新启动流水线」(会重新预检)"),
        restart=restart)


def _flow_restart_from_alert(sig: dict, note: str = "") -> dict:
    """告警中心放行 owner=flow_restart 的信号(启动被拦 → 处理完点「重新启动」):
    把 /api/flow/start 那套流程按信号的启动参数原样再走一遍 —— 直接调端点
    函数,前置检查/预检/协作互锁/相机交棒一个不少,不另抄一份。"""
    body = FlowStartBody(**((sig.get("extra") or {}).get("restart") or {}))
    if _MAIN_LOOP is None:
        return {"ok": False, "resumed": False, "note": "主事件循环未就绪,无法重新启动"}
    fut = asyncio.run_coroutine_threadsafe(flow_start(body), _MAIN_LOOP)
    try:
        out = fut.result(timeout=120.0)        # 含预检归位与相机预热
    except HTTPException as e:
        return {"ok": False, "resumed": False, "note": f"仍未启动: {e.detail}"}
    except Exception as e:                                    # noqa: BLE001
        return {"ok": False, "resumed": False,
                "note": f"仍未启动: {type(e).__name__}: {e}"}
    alert_center.ALERTS.clear(signal_id=sig.get("id"), by="restart", force=True,
                              note="已重新启动流水线", why="restarted")
    return {"ok": True, "resumed": True, "note": "流水线已重新启动", "flow": out}


alert_center.ALERTS.register_resumer("flow_restart", _flow_restart_from_alert)


@app.post("/api/flow/start")
async def flow_start(body: FlowStartBody):
    global _PICK_JOB
    # 裁剪机构测试(2026-11-25): 机械臂全程不动作,不需要连机器人、也不碰
    # 相机(不去抢物料检测页的深度租约) —— 只有升降/推杆按流水线真实时序动
    cut_test = body.arms == "cutter"
    _tour_guard_active()         # 协作期间流水线归协作管(运行/暂停都不许手动起)
    _dbg_guard()                 # 点位调试的定标/到点还在走: 不许启动
    flow_debug.exit_all("流水线启动")   # 空闲的调试会话随之结束(流水线会重新定标)
    robot = None if cut_test else _pick_robot()
    if _PICK_JOB is not None and not _PICK_JOB._done:
        raise _err("一步到位任务运行中,先停止再启动流水线", 409)
    try:
        # 裁剪机构预检 + 不在位先归位: 控不了就拦在这, 臂一步都不动
        pf = await _call(_cutter_preflight)
    except ValueError as e:
        # 预检没过(连不上/无应答/归不了位): 除了报错,发一条带「重新启动」入口的
        # 警报(横幅 + webhook)—— 处理完在横幅上点一下,就按这次的参数重新启动
        # (会重做预检)。告警中心,2026-12-09
        _flow_start_blocked(str(e), restart={
            "step_mode": body.step_mode, "arms": body.arms,
            "rounds": body.rounds,
            "valve_real": bool(body.valve_real) and cut_test})
        raise _err(str(e), 400)
    if body.arms not in ("right", "cutter"):
        # 同进程两个深度客户端会抢同一台相机的租约(hub 一相机一租约):
        # 物料检测页若还持着左相机会话,流水线启动预热必失败(503)。
        # 这里先释放交棒。反方向(2026-12-16):流水线停止后左相机深度会话
        # 连同租约保留、下次启动直接复用(相机不重启);物料检测页下次要建
        # 会话时经 _PICK_PROVIDER.before_start 让流水线会话让出租约再重建。
        _PICK_PROVIDER.shutdown()
    # 预检第⑥步复核过"升降在最高点" → 流水线轮首那次"启动回零"免掉重复的 ws
    # 往返(2026-12-15;FlowRunner.start 消费后清零,见 lift_home_confirmed)
    _FLOW.preflight_lift_top = bool(pf.get("lift_at_top"))
    try:
        out = await _call(_FLOW.start, robot, step_mode=body.step_mode,
                          only=body.arms, rounds=body.rounds,
                          valve_real=bool(body.valve_real) and cut_test)
    except FlowError as e:
        raise _err(str(e), 400)
    except DepthError as e:
        raise _err(f"相机会话建立失败: {e}", 503)
    for n in pf.get("notes") or []:         # 归位了什么, 写进这册运行日志
        _FLOW.note(f"裁剪预检: {n}")
    return out


@app.post("/api/flow/stop")
async def flow_stop():
    if _TOUR.running:
        # 协作运行中: 流水线页的 ⏹ = 暂停整个协作(软停流水线由运行线程做,
        # 并等它真正停下);否则手停后协作会停在流水线步等你决定
        return _TOUR.pause("流水线页⏹")
    return await _call(_FLOW.stop)


@app.post("/api/flow/step/confirm")
def flow_step_confirm():
    return _FLOW.confirm_step()


class FlowManualResumeBody(BaseModel):
    signal_id: Optional[int] = None   # 给了且与当前挂起的信号不符 → 不放行
    note: str = ""


@app.post("/api/flow/manual_check/resume")
def flow_manual_check_resume(body: Optional[FlowManualResumeBody] = None):
    """人工确认继续(接口留给人工检测环节/外部调度调用): 流水线因某袋直线
    规划不出而挂起时,放行并跳过这袋 —— 臂线程重扫后按顺序吸下一袋,
    轮次不丢。没在挂起时是空操作。body 可省略或 {}。"""
    body = body or FlowManualResumeBody()
    return _FLOW.resume_manual_check(body.signal_id, note=body.note or "")


# ── 点位调试(2026-12-22): 逐点停到含启动 Δ 的实跑位置 → 微调 → 扣 Δ 记录 ──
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


def _dbg_body_moved(what: str):
    """底盘/升降/腰就要动了: 调试动作正在走就拒(409);空闲的调试会话当场作废并把
    原因留给页面提示 —— 锁存的启动 Δ 只在整机不动时成立。这是确定性的判据,
    不靠底盘地图位姿(那是激光定位的估计量,整机静止时也会自己修正 —— 12-22
    13:09 会话被它误杀过一次)。"""
    _dbg_guard()
    flow_debug.exit_all(
        f"{what},定标时锁存的启动 Δ 已失效 —— 整机停稳后重新「开始调试」",
        quiet=False)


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
    return _FLOW.status()


@app.get("/api/flow/logs")
def flow_logs_list():
    """流水线运行日志册清单(新→旧): 起止时间/循环数/参与臂。"""
    return {"runs": flow_runlog.list_runs()}


@app.get("/api/flow/logs/preview")
def flow_logs_preview(start: str = "", end: str = ""):
    """客户视图运行报告(独立页 /report,按时间段聚合): 按册分组 runs
    (一次启动=整程甘特一行,各臂+机构全部步不裁剪+FILLED 时刻)+ 轮次
    节拍(一轮=左臂吸放两摞+右臂夹完放完回归;第1轮=冷启动·启动→首轮
    完成)+ 汇总(冷启动/稳态轮周期/右臂净夹放回归)。流水线在跑时末轮可
    显示为进行中。start/end 支持 YYYY-MM-DD 或 YYYY-MM-DD HH:MM[:SS]。"""
    try:
        return flow_runlog.aggregate_report(
            start, end, active=_flow_running())
    except ValueError as e:
        raise _err(str(e), 400)


@app.get("/api/flow/logs/export")
def flow_logs_export(start: str = "", end: str = ""):
    """运行报告导出 CSV(与预览同口径: 一行一轮 = 轮周期/左右臂分解
    (等待·净工作)/机构步/速度 + 总计;UTF-8 BOM,Excel 直开)。
    start/end 参数同 preview。"""
    try:
        csv_text, filename = flow_runlog.export_report_csv(
            start, end, active=_flow_running())
    except ValueError as e:
        raise _err(str(e), 400)
    return Response(content=csv_text, media_type="text/csv; charset=utf-8",
                    headers={"Content-Disposition":
                             f'attachment; filename="{filename}"'})


def _flow_running() -> bool:
    """流水线是否在跑(决定最新一册要不要算「进行中」轮次)。"""
    try:
        return bool(_FLOW.status().get("running"))
    except Exception:                                       # noqa: BLE001
        return False


# ===========================================================================
# 底盘流水线协作(2026-12-01)
# 底盘到站 → 双臂到位姿态 → 流水线 → 双臂离开姿态 → 下一站
# 编排器在 tour.py(单守护线程),配置/姿态/路线在 tour_store.py;这里只做
# 路由、前置检查、依赖组装(互锁函数见「工具」段的 _tour_guard*)。
# 文档: doc/底盘流水线协作_使用与排障_2026-12-01.md
# ===========================================================================
class TourStartBody(BaseModel):
    nav_mode: Optional[int] = None          # 本次导航模式覆盖(页面设置存在浏览器)
    speed_ratio: Optional[float] = None     # 本次速度比例覆盖
    slowdown: Optional[bool] = None         # 到点减速开关覆盖(与底盘页同一份记忆)
    slow_dist: Optional[float] = None       # 离站减速距离(m)
    slow_speed: Optional[float] = None      # 末段速度(m/s)


class TourResumeBody(BaseModel):
    action: str                             # tour.ACTIONS 之一


class TourPoseBody(BaseModel):
    which: str                              # arrive 到位姿态 / leave 离开姿态
    arm: str                                # armleft / armright


def _tour_start_flow(rounds: int) -> dict:
    """协作运行线程里启动流水线 —— 与 /api/flow/start 同三步(一步到位任务检查
    → 交棒左相机深度租约 → _FLOW.start 双臂整线)。这里不能抛 HTTPException
    (不在请求上下文),失败抛普通异常,由协作线程转成"流水线启动失败"暂停。"""
    if _PICK_JOB is not None and not _PICK_JOB._done:
        raise RuntimeError("一步到位任务运行中,先停止再启动流水线")
    if STATE.robot is None:
        raise RuntimeError("机器人未连接")
    if int(rounds) <= 0:
        # 硬闸: 流水线自己的语义里 rounds=0/None = 连续不限轮,0 绝不能传下去
        raise RuntimeError("每站流水线轮次为 0(只到位不跑流水线),不应启动流水线")
    # 点位调试: 定标/到点还在走就不启动;空闲的调试会话随之结束(与 flow_start 同款)
    try:
        flow_debug.check_idle()
    except flow_debug.DebugBusy as e:
        raise RuntimeError(str(e)) from None
    flow_debug.exit_all("流水线启动")
    # 裁剪机构预检 + 不在位先归位(与流水线页 ▶ 同一道, 2026-12-09): 不过
    # 抛 ValueError,由协作线程当"流水线启动失败"暂停;底盘已到站、臂还没动
    pf = _cutter_preflight()
    _PICK_PROVIDER.shutdown()
    # 预检复核过"升降在最高点" → 流水线轮首的启动回零免掉重复往返(同 flow_start)
    _FLOW.preflight_lift_top = bool(pf.get("lift_at_top"))
    # auto_restart=False: 协作里启动被裁剪机构拦下时只发警报,横幅上不给「重新启动」
    # (那会绕开协作编排;协作页自己的"重跑本站流水线"才是正路)
    return _FLOW.start(STATE.robot, step_mode=False, only=None,
                       rounds=int(rounds), auto_restart=False)


def _tour_cancel_chassis():
    ch = STATE.chassis_obj
    if ch is not None:
        try:
            ch.cancel_action()
        except SlamtecError:
            pass


def _tour_lift_check():
    """离开前查升降是否在最高点: 仅裁剪方案且非 SIM 时返回检查函数,否则 None。
    每次新建 CutterFlow、查完即关 —— _FLOW.cutter 在流水线结束后已 close,不能用。"""
    cc = flow_store.load_config().get("cutter") or {}
    if not (cc.get("enabled") and not cc.get("sim")):
        return None

    def _check() -> bool:
        cf = cutter_client.CutterFlow(cc)
        try:
            return bool(((cf.status() or {}).get("lift") or {}).get("at_top"))
        finally:
            cf.close()
    return _check


def _tour_deps(just_stop: bool = False) -> TourDeps:
    return TourDeps(robot=STATE.robot, ch=STATE.chassis_obj, flow=_FLOW,
                    start_flow=_tour_start_flow, flow_stop=_FLOW.stop,
                    active_flow=flow_store.active_flow,
                    cancel_chassis=_tour_cancel_chassis,
                    # 只到位模式不跑流水线、机构不会动 → 行驶前不查升降回顶
                    lift_check=None if just_stop else _tour_lift_check(),
                    relocalize=_tour_relocalize)


def _tour_precheck(cfg: dict) -> dict:
    """启动前置检查(会碰机器人/底盘/流水线配置,须在线程里跑)。
    缺任一项 missing 拒绝启动;warnings 只提示。不抛 HTTPException。"""
    missing: list = []
    warnings: list = []
    just_stop = tour_store.stop_only(cfg["settings"])     # 只到位不跑流水线
    rd = tour_store.readiness(cfg)
    missing += rd["missing"]
    warnings += rd["warnings"]
    reloc_name = str((cfg.get("settings") or {}).get("reloc_station") or "").strip()
    if reloc_name and reloc_name not in [str(s.get("name") or "").strip()
                                         for s in cfg.get("stations") or []]:
        warnings.append(f"到站重定位站「{reloc_name}」不在路线里,本次不会自动重定位")
    if STATE.robot is None:
        missing.append("机器人未连接")
    if STATE.chassis_obj is None:
        missing.append("底盘未连接(到 🚗底盘页点连接,或点本页「连接底盘」)")
    fcfg = flow_store.load_config()
    if not missing:
        if not just_stop:
            # 只到位模式不跑流水线 → 不查流水线方案的前置(裁剪方案会实时探测 Jetson)
            frd = flow_store.readiness(fcfg)
            missing += [f"流水线前置: {m}" for m in (frd.get("missing") or [])]
            warnings += [f"流水线: {w}" for w in (frd.get("warnings") or [])]
        if _FLOW.running:
            missing.append("流水线正在运行,先停止")
        if _PICK_JOB is not None and not _PICK_JOB._done:
            missing.append("一步到位任务运行中,先停止")
        th = _TEST_PLAY.get("thread")
        if th is not None and th.is_alive():
            missing.append("单动作试跑正在进行,先停止")
        try:
            flow_debug.check_idle()
        except flow_debug.DebugBusy as e:
            missing.append(str(e))
        if PATROL["task"] and not PATROL["task"].done():
            missing.append("巡逻队列正在运行,先停止")
        cur = None
        try:
            cur = STATE.chassis_obj.get_current_action()
        except SlamtecError as e:
            missing.append(f"底盘无响应: {e}")
        if cur:
            missing.append("底盘有动作正在进行,先取消")
        for arm in tour.ARMS:
            try:
                q = tour.read_joints(STATE.robot, arm)
            except Exception as e:                                # noqa: BLE001
                missing.append(f"{tour.ARM_CN[arm]}关节反馈读取失败: {e}")
                continue
            if max(abs(v) for v in q) < 0.5:
                missing.append(f"{tour.ARM_CN[arm]}关节反馈接近全 0"
                               "(驱动器无电或急停?)")
    cutter = fcfg.get("cutter") or {}
    if not just_stop:                 # 只到位模式下流水线不跑,方案里的开关与本次无关
        if cutter.get("enabled") and cutter.get("sim"):
            warnings.append("激活方案开着裁剪机构 SIM: 升降/推杆只占位不动"
                            "(行驶前不查升降回顶)")
        if ((fcfg.get("arms") or {}).get("armleft") or {}).get("skip_pick"):
            warnings.append("激活方案开着「左臂跳过视觉吸取」")
    for arm in tour.ARMS:
        spd = speed_store.get_speed(arm)
        if spd < 30:
            warnings.append(f"{tour.ARM_CN[arm]}全局速度 {spd}%"
                            "(<30% 时大行程易到位超时)")
    return {"ok": not missing, "missing": missing, "warnings": warnings}


@app.get("/api/tour/status")
def tour_status():
    out = _TOUR.status()
    out["conn"] = {"robot": STATE.robot is not None,
                   "chassis": STATE.chassis_obj is not None}
    return out


@app.get("/api/tour/config")
def tour_config_get():
    cfg = tour_store.load_config()
    return {"config": cfg, "readiness": tour_store.readiness(cfg),
            "flows": {"active": flow_store.active_flow(),
                      "list": flow_store.list_flows()}}


@app.post("/api/tour/config")
def tour_config_set(body: dict):
    _tour_guard_active()        # 运行/暂停中配置锁定(运行线程用的是启动时快照)
    try:
        cfg = tour_store.update_config(body or {})
    except ValueError as e:
        raise _err(str(e), 400)
    return {"ok": True, "config": cfg, "readiness": tour_store.readiness(cfg)}


@app.get("/api/tour/readiness")
async def tour_readiness():
    """启动前体检: 协作静态项 + 在线项(连接/空闲/关节反馈) + 流水线方案前置。"""
    cfg = tour_store.load_config()
    pre = await _call(_tour_precheck, cfg)
    fcfg = flow_store.load_config()
    return {"tour": pre,
            "flow": {"active": flow_store.active_flow(),
                     "list": flow_store.list_flows(),
                     "readiness": flow_store.readiness(fcfg)},
            "conn": {"robot": STATE.robot is not None,
                     "chassis": STATE.chassis_obj is not None}}


@app.post("/api/tour/pose/record")
async def tour_pose_record(body: TourPoseBody):
    """把某臂当前关节位记为到位/离开姿态。"""
    _tour_guard_active()
    if not STATE.robot:
        raise _err("机器人未连接", 409)
    try:
        which, arm = tour_store.which_arm(body.which, body.arm)
    except ValueError as e:
        raise _err(str(e), 400)
    try:
        q = await _call(tour.read_joints, STATE.robot, arm)
        poses_now = await _call(STATE.robot.get_end_poses)
        ep = poses_now.get(arm) if isinstance(poses_now, dict) else None
    except (TourError, RobotError) as e:
        raise _err(str(e), 502)
    if max(abs(v) for v in q) < 0.5:
        raise _err("关节反馈接近全 0(驱动器无电或急停?),不记录")
    poses = tour_store.set_pose(which, arm, tour_store.make_pose(q, ep))
    return {"ok": True, "which": which, "arm": arm,
            "pose": poses[which][arm], "poses": poses}


@app.post("/api/tour/pose/play")
async def tour_pose_play(body: TourPoseBody):
    """单臂试走到某个姿态(调试用,不启动协作;顶栏速度)。"""
    _tour_guard()
    if _FLOW.running:
        raise _err("流水线运行中,先停止", 409)
    if _PICK_JOB is not None and not _PICK_JOB._done:
        raise _err("一步到位任务运行中,先停止", 409)
    th = _TEST_PLAY.get("thread")
    if th is not None and th.is_alive():
        raise _err("单动作试跑正在进行,先停止", 409)
    _dbg_guard()
    if not STATE.robot:
        raise _err("机器人未连接", 409)
    try:
        which, arm = tour_store.which_arm(body.which, body.arm)
    except ValueError as e:
        raise _err(str(e), 400)
    cfg = tour_store.load_config()
    pose = tour_store.get_pose(cfg, which, arm)
    if not tour_store.pose_ok(pose):
        raise _err(f"未记录{tour_store.WHICH_CN[which]}·{tour_store.ARM_CN[arm]}")
    s = cfg["settings"]
    try:
        r = await _call(tour.move_arm_to, STATE.robot, arm, pose["joints_deg"],
                        tol_deg=float(s["pose_tol_deg"]),
                        timeout_s=float(s["pose_timeout_s"]),
                        speed=_speed_of(arm))
    except (TourError, RobotError) as e:
        raise _err(str(e), 502)
    return {"ok": True, "which": which, "arm": arm, **r}


@app.post("/api/tour/pose/clear")
def tour_pose_clear(body: TourPoseBody):
    _tour_guard_active()
    try:
        which, arm = tour_store.which_arm(body.which, body.arm)
        poses = tour_store.set_pose(which, arm, None)
    except ValueError as e:
        raise _err(str(e), 400)
    return {"ok": True, "poses": poses}


@app.post("/api/tour/start")
async def tour_start(body: TourStartBody):
    if _TOUR.active:
        raise _err("协作已在进行(运行/暂停),先 ■终止", 409)
    if RELOC.get("running"):
        raise _err("自动重定位进行中,等它结束或先 ⏹ 取消再启动协作", 409)
    cfg = tour_store.load_config()
    settings = dict(cfg["settings"])
    try:        # 页面上的沿轨模式/速度比例存在浏览器,启动时随请求带上来
        if body.nav_mode is not None:
            settings = tour_store.clean_settings(
                {"nav_mode": body.nav_mode}, base=settings)
        if body.speed_ratio is not None:
            settings = tour_store.clean_settings(
                {"speed_ratio": body.speed_ratio}, base=settings)
        slow_patch = {k: getattr(body, k) for k in
                      ("slowdown", "slow_dist", "slow_speed") if getattr(body, k) is not None}
        if slow_patch:
            settings = tour_store.clean_settings(slow_patch, base=settings)
    except ValueError as e:
        raise _err(str(e), 400)
    if settings.get("slowdown") and SLOWDOWN_ACTIVE:
        # 巡逻/单次导航正在压全局速度:两边恢复值会互相覆盖 → 不带减速启动
        warnings_slow = "到点减速未启用: 另一个导航正在压速, 本次协作按原速走"
        settings = dict(settings, slowdown=False)
    else:
        warnings_slow = ""
    pre = await _call(_tour_precheck, cfg)
    if not pre["ok"]:
        raise _err("前置检查未通过: " + "; ".join(pre["missing"]))
    warnings = list(pre["warnings"])
    if warnings_slow:
        warnings.append(warnings_slow)
    stations = json.loads(json.dumps(cfg["stations"]))        # 深拷贝
    try:        # 星标坐标按底盘最新数据刷新(RoboStudio 里拖动过也不怕)
        stations, notes = tour_store.refresh_poi_coords(
            stations, await _call(STATE.chassis_obj.get_pois))
        warnings += notes
    except SlamtecError as e:
        warnings.append(f"星标列表读取失败({e}),沿用保存的坐标")
    try:
        flow_debug.exit_all("底盘流水线协作启动")   # 要在站间行驶: 调试锁存的 Δ 作废
        return _TOUR.start(stations, settings,
                           _tour_deps(tour_store.stop_only(settings)),
                           cfg["poses"], warnings)
    except ValueError as e:
        raise _err(str(e), 409)


@app.post("/api/tour/pause")
def tour_pause():
    """⏸ 停下(可继续): 行驶中取消导航;流水线中软停并等它真正停下;
    摆姿态中等本段走完。之后在暂停点上选恢复动作。"""
    return _TOUR.pause("人工暂停")


@app.post("/api/tour/terminate")
def tour_terminate():
    """■ 终止协作: 臂停在原位,交人工。"""
    return _TOUR.terminate("人工终止")


@app.post("/api/tour/resume")
def tour_resume(body: TourResumeBody):
    try:
        return _TOUR.resume(body.action)
    except ValueError as e:
        state = _TOUR.status().get("state")
        raise _err(str(e), 400 if state == "paused" else 409)


@app.get("/api/tour/logs")
def tour_logs():
    files = []
    if TOUR_LOG_DIR.exists():
        for f in sorted(TOUR_LOG_DIR.glob("tour_*.csv"), reverse=True):
            files.append({"name": f.name,
                          "size": f.stat().st_size,
                          "mtime": time.strftime(
                              "%m-%d %H:%M",
                              time.localtime(f.stat().st_mtime))})
    return {"files": files}


@app.get("/api/tour/logs/download")
def tour_log_download(file: str):
    name = Path(file).name
    if (name != file or not name.startswith("tour_")
            or not name.endswith(".csv")):
        raise _err("文件名不合法", 400)
    p = TOUR_LOG_DIR / name
    if not p.exists():
        raise _err("日志不存在", 404)
    return FileResponse(p, media_type="text/csv; charset=utf-8",
                        filename=name)


@app.get("/api/tour/logs/export_all")
def tour_logs_export_all():
    """全部协作日志合并导出 CSV(首列=来源文件,Excel 直开)。"""
    from io import StringIO
    merged = []
    for f in sorted(TOUR_LOG_DIR.glob("tour_*.csv")):
        try:
            with f.open("r", encoding="utf-8-sig", newline="") as fh:
                rd = csv.reader(fh)
                header = None
                for row in rd:
                    if header is None:
                        header = row          # 跳过各文件自己的表头
                        continue
                    merged.append([f.name] + row)
        except OSError:
            continue
    buf = StringIO()
    w = csv.writer(buf)
    w.writerow(["文件"] + tour.CSV_COLS)
    w.writerows(merged)
    return Response(content="\ufeff" + buf.getvalue(),
                    media_type="text/csv; charset=utf-8",
                    headers={"Content-Disposition":
                             'attachment; filename="tour_all.csv"'})


# ===========================================================================
# IK 规划可用性探测
# ===========================================================================
@app.get("/api/ik/availability")
def ik_availability():
    """ik_helper 进程是否可用:只看能不能起得来 + 能不能返回合法 JSON,
    不依赖具体规划结果(规划可能因关节限位等失败但系统是好的)。"""
    if not Path(SYS_PYTHON).is_file():
        return {"available": False, "reason": f"系统 Python 不存在: {SYS_PYTHON}"}
    if not IK_HELPER.is_file():
        return {"available": False, "reason": f"ik_helper 不存在: {IK_HELPER}"}
    try:
        cp = subprocess.run(
            [SYS_PYTHON, str(IK_HELPER)],
            input='{"arm":"armleft","q_deg":[0,0,0,0,0,0,0],'
                  '"op":"rotate","axis":"rx","angle_deg":0.001,'
                  '"frame":"base"}',
            capture_output=True, text=True, timeout=20,
        )
    except subprocess.TimeoutExpired:
        return {"available": False, "reason": "ik_helper 响应超时"}
    try:
        out = json.loads(cp.stdout)
    except json.JSONDecodeError:
        return {"available": False, "reason": "ik_helper 返回非 JSON",
                "stderr": cp.stderr[-200:]}
    # 子进程能起、能解析 JSON → 系统可用
    # (业务 ok=False 可能是"无变化"或"超出限位",与系统可用性无关)
    if out.get("unavailable"):
        return {"available": False, "reason": out.get("error", "unavailable")}
    return {"available": True, "probe": out}


# ===========================================================================
# 静态前端
# ===========================================================================
_STATIC = Path(__file__).resolve().parent / "static"


@app.middleware("http")
async def _static_no_cache(request, call_next):
    """静态前端禁长缓存: 每次都向服务器校验(没变仍可 304),杜绝
    浏览器拿旧 app.js 配新 index.html 混跑导致 flRefresh 报
    『读取流水线配置失败』。"""
    resp = await call_next(request)
    p = request.url.path
    if p == "/" or p.startswith("/static"):
        resp.headers["Cache-Control"] = "no-cache"
    return resp


if _STATIC.is_dir():
    app.mount("/static", StaticFiles(directory=str(_STATIC)), name="static")

    @app.get("/")
    def index():
        return FileResponse(str(_STATIC / "index.html"),
                            headers={"Cache-Control": "no-cache"})

    @app.get("/report")
    def report_page():
        """运行报告独立页(第9 Tab『📈 运行报告』按钮 window.open 跳转)。"""
        return FileResponse(str(_STATIC / "report.html"),
                            headers={"Cache-Control": "no-cache"})
