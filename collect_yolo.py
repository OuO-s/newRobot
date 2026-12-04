#!/usr/bin/env python3.10
# -*- coding: utf-8 -*-
"""左臂相机 YOLO 训练图采集(现场背景域)
================================================================
现场背景与旧训练集不一致 → 就地重采微调集。复用 webapp 的
DepthSession 取流(need_depth=False:只订彩色+内参,自己不持租约),
默认以相机上限 1920x1080 采集(D435/D438 彩色最大档)待标注。

高分辨率热切换(不重启 hub、不用 sudo):
    hub 只在「深度硬件流要开/要关」翻转时重启相机管线,并按当时的
    width/height 起流 —— 光改 width/height 不重启。彩深共用档位,深度
    上限 1280x720(1080p+深度会起流失败)。所以换分辨率 = 造一个下降沿:
    改档位 → 申请本角色深度租约(上升沿,只安排在能带深度的档位上)
    → 放租约(下降沿,管线按新档位纯彩重启)。
    深度租约(fd_camera/set_depth_lease)一角色一持有者,hub 只认 client_id:
      · 网页物料检测页扫完料后会话一直挂着占租约(空闲)→ 本脚本替它放掉,
        退出时替它拿回来(心跳是它自己一直在发的,会话无感)。接管记在
        /tmp/collect_yolo_takeover.json,被 kill -9 后跑 --restore 能还原。
      · 网页有任务在跑(一步到位吸取/双臂流水线/底盘协作),或持有者不是
        网页会话 → 不动它,说明原因退出;确认无碍加 --takeover 强制。
    采集期间该角色是目标档纯彩流:1080p 实测约 1fps(拍静物够用),别在
    网页跑物料检测/吸取(拿不到深度会超时);起流后首帧最长约 1 分钟、
    预览闪断均属正常。kill/关终端(SIGTERM/SIGHUP)也走正常退出流程。

用法(带自举:环境不对会自动换到系统 3.10+ROS 重跑,IDE 里直接 Run
或任意解释器 python collect_yolo.py 均可):
    python collect_yolo.py                    # 命令行交互采集(按键即拍)
    python collect_yolo.py --cls back         # 空格默认存 back
    python collect_yolo.py --auto 60 --interval 2   # 无人值守连拍
    python collect_yolo.py --res 1280x720     # 指定采集分辨率
    python collect_yolo.py --res 640x480      # 不切换(hub 默认档)
    python collect_yolo.py --role head        # 左臂标签轮换无帧时换角色
    python collect_yolo.py --restore          # 应急:流恢复原档并归还租约

交互按键(免回车;要看画面可开 webapp 的相机预览页):
    f=正面 b=反面 n=负样本(写空标签) SPACE=默认类
    d=撤销上一张 q/ESC/Ctrl+C=退出

输出(默认 ~/tianlian/collect_field/,与旧 collect_wrist 同构,
labelimg → make_split_wrist.py 一路兼容;标签坐标归一化,混采
640/1080 两档分辨率也不影响训练):
    front/ back/ neg/  +  labels/{front,back,neg}/
    neg 顺手写空 txt(负样本免标注);front/back 留给 labelimg。
    文件名 {cls}_YYYYMMDD_HHMMSSmmm.jpg —— 类别前缀+毫秒时间戳,
    多次续采不撞名。

跑前确认: fd_cameras_hub 与 fd_parameter 服务在跑。注意: 调试器
(debugpy)下自举 re-exec 会断链,断点调试请用 ./collect_yolo.sh 起。
离线回归(假 hub,不连相机): /usr/bin/python3 -I tests/test_collect_yolo_switch.py
"""
import argparse
import json
import os
import re
import select
import shlex
import signal
import sys
import termios
import threading
import time
import tty
import urllib.request
from datetime import datetime
from pathlib import Path

# ---- 自举:让脚本可被任意解释器直接 python 运行 ------------------------
# cv2/rclpy/fd_msgs 只在「系统 3.10 + source ROS」环境里有;base(3.14)/
# upper_computer(3.11)直接跑必炸。检测不合格就带 ROS 环境 re-exec 到
# /usr/bin/python3.10,等效 collect_yolo.sh 但不依赖终端包装。
_BOOT_FLAG = "COLLECT_YOLO_BOOTSTRAPPED"
_SYS_PY = "/usr/bin/python3.10"
_ROS_SETUP = ("/opt/ros/humble/setup.bash",
              "/home/user/fd_ws/install/setup.bash")


def _bootstrap_reexec() -> None:
    if os.environ.get(_BOOT_FLAG):
        return                      # 已 re-exec 过,防死循环
    try:
        import cv2, fd_msgs, rclpy  # noqa: F401
        return                      # 环境已齐(collect_yolo.sh 起的等),直跑
    except ImportError:
        pass
    env = os.environ.copy()
    env[_BOOT_FLAG] = "1"
    env.pop("PYTHONHOME", None)     # conda 残留会顶掉系统 3.10 的库
    env.pop("PYTHONPATH", None)     # 清掉让 setup.bash 重铺 ROS 路径
    script = Path(__file__).resolve()
    inner = f'exec "{_SYS_PY}" "{script}" {shlex.join(sys.argv[1:])}'
    cmd = "; ".join([f"source {f}" for f in _ROS_SETUP if os.path.isfile(f)]
                    + [inner])
    os.execve("/bin/bash", ["/bin/bash", "-c", cmd], env)


_bootstrap_reexec()

# 任意 cwd 启动都能找到 depth_provider(与脚本同目录)
sys.path.insert(0, str(Path(__file__).resolve().parent))

import cv2

from depth_provider import DepthError, DepthSession, ensure_ros_env

CLASSES = ("front", "back", "neg")       # neg=负样本(空背景帧)
DEFAULT_OUT = Path.home() / "tianlian" / "collect_field"
DEFAULT_RES = (1920, 1080)               # D435/D438 彩色上限档

# hub 各角色的参数模块名(fd_cameras_hub_node.cpp kRole* 表;注意 head 角色
# 在 hub 内部叫 center,话题却是 camera_head)
PARAM_MODULE = {"left": "left_camera_param_module",
                "head": "center_camera_param_module",
                "right": "right_camera_param_module"}

# 深度租约(fd_msgs/srv/SetCameraDepthLease.roles,与 depth_provider.LEASE_BIT 同)
LEASE_BIT = {"left": 1, "head": 2, "right": 4}
LEASE_SVC = "/fd_camera/set_depth_lease"
LEASE_TOPIC = "/fd_camera/depth_lease"
WEBAPP_URL = os.environ.get("TIANLIAN_WEBAPP_URL", "http://127.0.0.1:8001")
JOURNAL = Path("/tmp/collect_yolo_takeover.json")     # 接管记录(--restore 靠它还原)

# hub 能同时出彩+深的档位(彩深共用 width/height/fps,D435/D438 深度支持档)
DEPTH_PROFILES = {(640, 480), (848, 480), (1280, 720)}
HUB_RES = (640, 480)        # hub 出厂默认档;两档都带不了深度时的跳板
EDGE_SETTLE_S = 2.5         # 每触发一次管线重启,留给它起流的时间(别连续起停)
STREAM_TIMEOUT_S = 60.0     # 切档后等起流:1080p 首帧实测偏慢


class SwitchError(Exception):
    """热切换失败(流没起来/服务不通)。"""


class SwitchBusy(SwitchError):
    """租约被别人持有,且不许替放。"""

    def __init__(self, holder, reason: str):
        super().__init__(reason)
        self.holder = holder


def depth_capable(w: int, h: int) -> bool:
    """该档能否同时出彩+深:只有这几档深度流起得来。"""
    return (w, h) in DEPTH_PROFILES


def _held_by(msg: str):
    m = re.search(r"held by (\S+)", msg)      # hub: "role N held by <client_id>"
    return m.group(1) if m else None


class HubParams:
    """fd_parameter / set_depth_lease 服务极简客户端:hub 相机流热切换用。

    与 DepthSession 同模式:rclpy.init 兜底 + 私有 executor 线程
    (进程级全局 executor 并发调用会互踩,见 depth_provider 注释)。
    """

    _TYPE_BOOL, _TYPE_INT32 = 1, 3

    def __init__(self, role: str):
        try:
            import rclpy
            import rclpy.executors
            from rclpy.node import Node
            from fd_msgs.srv import GetParam, SetCameraDepthLease, SetParam
        except ImportError as e:
            raise SystemExit(f"rclpy/fd_msgs 不可用,无法切流: {e}")
        if not rclpy.ok():
            rclpy.init()
        self.role = role
        self.module = PARAM_MODULE[role]
        self.client_id = f"collect_yolo_{os.getpid()}"
        self._node = Node(f"collect_yolo_param_{os.getpid() % 100000}")
        self._get = self._node.create_client(GetParam, "/fd_parameter/get_param")
        self._set = self._node.create_client(SetParam, "/fd_parameter/set_param")
        self._lease = self._node.create_client(SetCameraDepthLease, LEASE_SVC)
        ex = rclpy.executors.SingleThreadedExecutor()
        ex.add_node(self._node)
        threading.Thread(target=ex.spin, daemon=True).start()
        for cli, what in ((self._get, "fd_parameter/get_param"),
                          (self._set, "fd_parameter/set_param")):
            if not cli.wait_for_service(5.0):
                raise SystemExit(f"{what} 服务不可用(fd_parameter_server 没跑?)")
        if not self._lease.wait_for_service(5.0):
            raise SystemExit(f"{LEASE_SVC} 服务不可用(fd_cameras_hub 没跑?)")

    def _call(self, cli, req, what: str, timeout_s: float = 8.0):
        fut = cli.call_async(req)
        end = time.time() + timeout_s
        while time.time() < end:
            if fut.done():
                return fut.result()
            time.sleep(0.05)
        raise SwitchError(f"{what} 调用超时({timeout_s}s)")

    # ------------------------------------------------------------ 参数库
    def get_int(self, key: str, default: int) -> int:
        from fd_msgs.srv import GetParam
        req = GetParam.Request(module=self.module, key=key,
                               type=self._TYPE_INT32, mode=1)   # MODE_TRY_GET
        r = self._call(self._get, req, f"get_param {key}")
        return r.int32_value if r.found else default

    def get_bool(self, key: str, default: bool) -> bool:
        from fd_msgs.srv import GetParam
        req = GetParam.Request(module=self.module, key=key,
                               type=self._TYPE_BOOL, mode=1)
        r = self._call(self._get, req, f"get_param {key}")
        return r.bool_value if r.found else default

    def set_int(self, key: str, value: int) -> None:
        from fd_msgs.srv import SetParam
        r = self._call(self._set, SetParam.Request(
            module=self.module, key=key, type=self._TYPE_INT32,
            int32_value=value), f"set_param {key}")
        if not r.success:
            raise SwitchError(f"set_param {key}={value} 失败: {r.message}")

    def set_bool(self, key: str, value: bool) -> None:
        from fd_msgs.srv import SetParam
        r = self._call(self._set, SetParam.Request(
            module=self.module, key=key, type=self._TYPE_BOOL,
            bool_value=value), f"set_param {key}")
        if not r.success:
            raise SwitchError(f"set_param {key}={value} 失败: {r.message}")

    def snapshot(self) -> dict:
        return {"width": self.get_int("width", HUB_RES[0]),
                "height": self.get_int("height", HUB_RES[1]),
                "enable_depth": self.get_bool("enable_depth", False),
                "enable_align_depth": self.get_bool("enable_align_depth", False)}

    def get_res(self) -> tuple:
        return (self.get_int("width", HUB_RES[0]),
                self.get_int("height", HUB_RES[1]))

    def set_res(self, w: int, h: int) -> None:
        self.set_int("width", w)
        self.set_int("height", h)

    # ------------------------------------------------------------ 深度租约
    def lease_set(self, client_id: str, enable: bool):
        """调一次 set_depth_lease,返回 (success, message)。"""
        from fd_msgs.srv import SetCameraDepthLease
        r = self._call(self._lease, SetCameraDepthLease.Request(
            client_id=client_id, enable=enable, roles=LEASE_BIT[self.role]),
            LEASE_SVC)
        return r.success, r.message

    def lease_take(self):
        """本脚本申请本角色深度租约(= 让 hub 带深度重启管线)。

        拿到 → 返回 None(此后由本脚本持有);被占 → 管线不动,返回持有者
        client_id(一角色一持有者)。"""
        ok, msg = self.lease_set(self.client_id, True)
        if ok:
            return None
        holder = _held_by(msg)
        if holder is None:
            raise SwitchError(f"深度租约申请被拒: {msg}")
        return holder

    def lease_drop(self, client_id: str) -> None:
        """放租约(= 下降沿)。hub 只认 client_id:传别人的 id 就是替它放。"""
        ok, msg = self.lease_set(client_id, False)
        if not ok:
            raise SwitchError(f"放租约失败({client_id}): {msg}")

    def lease_clients(self, wait_s: float = 2.5) -> set:
        """收 wait_s 秒租约心跳,返回在发心跳的 client_id 集合。

        持有者的会话只要活着就一直发(心跳线程不随租约被替放而停),
        据此判断「原持有者还在不在、租约该不该还给它」。"""
        from fd_msgs.msg import CameraDepthLease
        seen = set()
        sub = self._node.create_subscription(
            CameraDepthLease, LEASE_TOPIC, lambda m: seen.add(m.client_id), 10)
        try:
            time.sleep(wait_s)
        finally:
            self._node.destroy_subscription(sub)
        return seen

    # ------------------------------------------------------------ 等流
    def _wait_size(self, topic: str, msg_type, want: tuple, timeout_s: float) -> bool:
        """等话题来一帧尺寸 == want=(宽,高) 的消息(宽高都比:hub 在重试退避
        里起流,可能读到只改了一半的 width/height)。

        hub 重启管线后订阅偶发掉匹配不再收帧,每 4s 重建订阅兜底。"""
        from rclpy.qos import qos_profile_sensor_data
        cur = {"wh": None}
        end = time.time() + timeout_s
        while time.time() < end:
            sub = self._node.create_subscription(
                msg_type, topic,
                lambda m: cur.__setitem__("wh", (m.width, m.height)),
                qos_profile_sensor_data)
            try:
                t_end = min(time.time() + 4.0, end)
                while time.time() < t_end and cur["wh"] != want:
                    time.sleep(0.1)
            finally:
                self._node.destroy_subscription(sub)
            if cur["wh"] == want:
                return True
        return False

    def wait_stream(self, wh: tuple, timeout_s: float = STREAM_TIMEOUT_S) -> bool:
        """彩色流(camera_info)到指定档位;也用来判断流在不在某档。"""
        from sensor_msgs.msg import CameraInfo
        return self._wait_size(f"/camera/camera_{self.role}/color/camera_info",
                               CameraInfo, wh, timeout_s)

    def wait_first_frame(self, wh: tuple, timeout_s: float = STREAM_TIMEOUT_S) -> bool:
        """等第一帧目标档位的图像(切档后首帧可能要几十秒,别让
        DepthSession.start 的 10s 窗扑空)。"""
        from sensor_msgs.msg import Image
        return self._wait_size(f"/camera/camera_{self.role}/color/image_raw",
                               Image, wh, timeout_s)


# --------------------------------------------------------------- 热切换
def webapp_busy():
    """网页有没有任务在用相机。空闲 = "" / 忙 = 说明 / 网页不通 = None(只读 GET)。"""
    out = {}
    for name in ("pick/status", "flow/status", "tour/status"):
        try:
            with urllib.request.urlopen(f"{WEBAPP_URL}/api/{name}", timeout=2.5) as r:
                out[name] = json.load(r)
        except Exception:                         # noqa: BLE001
            return None
    busy = []
    if out["pick/status"].get("running"):
        busy.append("一步到位吸取")
    if out["flow/status"].get("running"):
        busy.append("双臂流水线")
    state = out["tour/status"].get("state")
    if state and state != "idle":
        busy.append(f"底盘流水线协作({state})")
    return "、".join(busy)


def takeover_verdict(holder, force: bool):
    """别人的租约能不能替放:None = 可以(要接管时已打印说明),否则 = 不替放的原因。"""
    if holder is None:
        return None
    tag = f";确认无碍可加 --takeover 强制接管"
    if force:
        print(f"⚠ --takeover:强制接管 {holder} 的深度租约,退出时归还")
        return None
    if not holder.startswith("webapp_"):
        return (f"深度租约被 {holder} 持有,不是网页会话,不动它{tag}")
    busy = webapp_busy()
    if busy is None:
        return (f"深度租约被网页会话 {holder} 持有,但网页状态查不到"
                f"({WEBAPP_URL} 不通){tag}")
    if busy:
        return (f"深度租约被网页会话 {holder} 持有,且网页正在用相机({busy}),"
                f"不接管 —— 等任务结束或停止后再采集{tag}")
    print(f"深度租约:网页会话 {holder} 空闲着占着,采集期间由本脚本接管,"
          f"退出时归还(这期间网页的物料检测/吸取暂不可用)")
    return None


def journal_save(role: str, res: tuple, holders) -> None:
    """接管记账:替谁放了租约、原档位是多少(kill -9 之后 --restore 靠它还原)。"""
    JOURNAL.write_text(json.dumps({"role": role, "res": list(res),
                                   "holders": list(holders)}))


def journal_load(role: str):
    """读回 (原档位, 被替放的持有者列表);没记录/角色不符 = None。"""
    try:
        d = json.loads(JOURNAL.read_text())
    except Exception:                             # noqa: BLE001
        return None
    if d.get("role") != role:
        print(f"⚠ 接管记录是 {d.get('role')} 角色的,本次 --role {role} 不处理它")
        return None
    return (int(d["res"][0]), int(d["res"][1])), list(d.get("holders") or [])


def switch_stream(hp: HubParams, target: tuple, on_holder=None, on_takeover=None,
                  state=None):
    """把 hub 彩色流热切到 target=(w,h) 的纯彩档。

    返回 (实际档位, 被替放租约的持有者列表)。失败抛 SwitchError /
    SwitchBusy(不许替放)。传入 state(dict) 时在其中记「动没动过」。

    hub 只在「深度硬件流要开/要关」翻转时重启相机管线并按当前
    width/height 起流 —— 改 width/height 本身不重启,所以换分辨率就是造
    一个下降沿,让管线按新档位以纯彩重启:
      ① 申请本角色深度租约 = 上升沿(没人持有时管线立刻带深度重启);
         被别人持有则管线不动,记下持有者,经 on_holder 裁决能否替放;
      ② 放租约 = 下降沿(放自己的,或替持有者放)。
    彩深共用档位,上升沿因此只安排在能带深度的档位上:目标档出不了深度
    (>720p)就先上升沿再改档位,能出深度就先改档位再上升沿 —— 全程不会
    以 >720p 请求深度流(那会让相机起流失败)。
    参数常开深度的角色(head)不走租约,直接拨 enable_depth /
    enable_align_depth 造沿:深度全程不断,档位钳在深度上限内。"""
    tw, th = target
    cur = hp.snapshot()
    cw, ch = cur["width"], cur["height"]

    if cur["enable_depth"] or cur["enable_align_depth"]:
        if not depth_capable(tw, th):
            print("⚠ 该角色参数常开深度流,档位钳到 1280x720(深度上限)")
            tw, th = 1280, 720
        if (cw, ch) == (tw, th) and hp.wait_stream((tw, th), 8.0):
            return (tw, th), []
        if state is not None:
            state["touched"] = True
        hp.set_res(tw, th)
        hp.set_bool("enable_depth", False)
        hp.set_bool("enable_align_depth", False)              # 下降沿
        time.sleep(EDGE_SETTLE_S)
        hp.set_bool("enable_depth", cur["enable_depth"])      # 升回
        hp.set_bool("enable_align_depth", cur["enable_align_depth"])
        if not hp.wait_stream((tw, th)):
            raise SwitchError(f"切到 {tw}x{th} 后 {STREAM_TIMEOUT_S:.0f}s 内流没起来"
                              "(相机不支持该档?)")
        return (tw, th), []

    if (cw, ch) == (tw, th) and hp.wait_stream((tw, th), 8.0):
        return (tw, th), []                                  # 已在目标档

    if state is not None:
        state["touched"] = True
    holders = []
    if not depth_capable(cw, ch) and not depth_capable(tw, th):
        # 两档都出不了深度(如 D438 的 1080p → 4K):借 640x480 当跳板
        (cw, ch), holders = switch_stream(hp, HUB_RES, on_holder, on_takeover)

    if depth_capable(cw, ch) and not depth_capable(tw, th):
        holder = hp.lease_take()                # 上升沿(原先没人持有时)
        verdict = on_holder(holder) if on_holder is not None else None
        if verdict:
            raise SwitchBusy(holder, verdict)
        time.sleep(EDGE_SETTLE_S)               # 等带深度起流完,再改档
        hp.set_res(tw, th)
    else:
        hp.set_res(tw, th)                      # 先改档,此刻不重启
        holder = hp.lease_take()                # 上升沿(没人持有时按新档带深度重启)
        verdict = on_holder(holder) if on_holder is not None else None
        if verdict:
            hp.set_res(cw, ch)                  # 还没重启过,参数改回去即可
            raise SwitchBusy(holder, verdict)
        if holder is None:
            time.sleep(EDGE_SETTLE_S)
    if holder is not None:
        if on_takeover is not None:
            on_takeover(holder)                 # 先记账再替放,中途被杀也能 --restore
        holders.append(holder)
    hp.lease_drop(hp.client_id if holder is None else holder)   # 下降沿
    if not hp.wait_stream((tw, th)):
        raise SwitchError(f"切到 {tw}x{th} 后 {STREAM_TIMEOUT_S:.0f}s 内流没起来"
                          "(相机不支持该档?)")
    return (tw, th), holders


def restore_stream(hp: HubParams, orig: tuple, give_back=()):
    """流切回 orig 档,并替放掉的租约还回去。返回一句结果;无需动 = None。"""
    cw, ch = hp.get_res()
    alive = [c for c in dict.fromkeys(give_back) if c in hp.lease_clients()]
    if (cw, ch) == orig and not alive and hp.wait_stream(orig, 8.0):
        return None                                   # 已在原档,也没租约要还
    hp.set_res(*orig)                                 # 改档;此刻不会重启
    if alive and depth_capable(*orig):
        ok, msg = hp.lease_set(alive[0], True)        # 替原主拿回 = 上升沿
        if not ok:
            other = _held_by(msg)
            if other and other != alive[0]:
                hp.lease_drop(other)                  # 采集期间插了队的,让位给原主
                ok, msg = hp.lease_set(alive[0], True)
        if ok:
            if hp.wait_stream(orig):
                return (f"hub 流已恢复 {orig[0]}x{orig[1]},"
                        f"深度租约已归还 {alive[0]}")
            return f"✗ 流没回到 {orig[0]}x{orig[1]}(租约已还给 {alive[0]})"
        print(f"⚠ 租约归还失败({msg}),改为回到原档纯彩")
    try:
        _res, revoked = switch_stream(hp, orig)       # 没人可还:回到原档纯彩
    except SwitchError as e:
        return f"✗ {e}"
    note = f"hub 流已恢复 {orig[0]}x{orig[1]}"
    for c in reversed(revoked):                       # 刚替放的还活着 → 还它
        if c in hp.lease_clients():
            ok, msg = hp.lease_set(c, True)
            if not ok:
                return f"⚠ {note};还租约给 {c} 失败: {msg}"
            note += f",深度租约已归还 {c}"
            break
    return note


def manual_restore_hint(role: str) -> str:
    m = PARAM_MODULE[role]
    cmd = ("ros2 service call /fd_parameter/set_param fd_msgs/srv/SetParam "
           '"{module: \'%s\', key: \'%s\', type: 3, int32_value: %d}"')
    return "\n".join([cmd % (m, "width", HUB_RES[0]), cmd % (m, "height", HUB_RES[1]),
                      "  (或直接跑 python collect_yolo.py --restore)"])


def _term_to_interrupt(_signum, _frame):
    """kill / 关终端也走正常退出流程(finally 里恢复相机流),别留残局。"""
    raise KeyboardInterrupt


# --------------------------------------------------------------- 采集动作


class _StdinKeys:
    """终端裸键读取(免回车)。非 TTY(管道/nohup)时恒无键。"""

    def __init__(self):
        self._fd = sys.stdin.fileno()
        self._saved = (termios.tcgetattr(self._fd)
                       if sys.stdin.isatty() else None)
        self._eof = False
        if self._saved is not None:
            tty.setcbreak(self._fd)

    def get(self, timeout_s: float):
        """返回单字符(已 lower)或 None。"""
        if self._saved is None or self._eof:
            return None
        r, _, _ = select.select([sys.stdin], [], [], timeout_s)
        if not r:
            return None
        ch = sys.stdin.read(1)
        if not ch:                    # stdin 关闭(EOF):记下,免 select 空转
            self._eof = True
            return None
        return ch.lower()

    def close(self):
        if self._saved is not None:
            termios.tcsetattr(self._fd, termios.TCSADRAIN, self._saved)


def save_shot(frame, out_root: Path, cls: str, quality: int):
    """存一帧 {cls}_时间戳.jpg;neg 顺手写空标签。返回 (jpg, txt|None)。"""
    stem = datetime.now().strftime(f"{cls}_%Y%m%d_%H%M%S%f")[:-3]  # 毫秒截断
    jpg = out_root / cls / f"{stem}.jpg"
    cv2.imwrite(str(jpg), frame, [cv2.IMWRITE_JPEG_QUALITY, quality])
    txt = None
    if cls == "neg":                     # 负样本无框:空 txt,后续切分直接收
        txt = out_root / "labels" / cls / f"{stem}.txt"
        txt.touch()
    return jpg, txt


def undo_shot(jpg: Path, txt) -> None:
    for p in (jpg, txt):
        if p is not None and p.exists():
            p.unlink()


def interactive(sess: DepthSession, out_root: Path, args) -> None:
    """命令行交互:按 f/b/n 即拍一张(取的是新帧),d 撤销,q 退出。"""
    kb = _StdinKeys()
    keys = {"f": "front", "b": "back", "n": "neg", " ": args.cls}
    print("按 f=正面  b=反面  n=负样本  空格="
          f"{args.cls}(免回车)   d=撤销  q=退出   —— 画面看 webapp 预览页")
    counts = dict.fromkeys(CLASSES, 0)
    last = None                          # (jpg, txt, cls) 供撤销
    try:
        while True:
            ch = kb.get(0.1) or ""
            if ch in ("q", "\x1b"):                # \x1b = ESC
                break
            cls = keys.get(ch)
            if cls:
                try:
                    frame = sess.grab_color(timeout_s=10.0)["color"]
                except DepthError as e:
                    print(f"\n取帧失败: {e}")
                    break
                jpg, txt = save_shot(frame, out_root, cls, args.quality)
                counts[cls] += 1
                last = (jpg, txt, cls)
                print(f"saved {jpg.name} [{frame.shape[1]}x{frame.shape[0]}]  "
                      + " ".join(f"{c}:{counts[c]}" for c in CLASSES))
            elif ch == "d":
                if last is not None:
                    undo_shot(*last[:2])
                    counts[last[2]] -= 1
                    print(f"undo  {last[0].name}")
                    last = None
                else:
                    print("没有可撤销的(一次会话内仅最近一张)")
    finally:
        kb.close()


def auto_capture(sess: DepthSession, out_root: Path, args) -> None:
    for i in range(1, args.auto + 1):
        frame = sess.grab_color(timeout_s=10.0)["color"]   # 超时抛 DepthError
        jpg, _ = save_shot(frame, out_root, args.cls, args.quality)
        print(f"[{i}/{args.auto}] {jpg} [{frame.shape[1]}x{frame.shape[0]}]")
        if i < args.auto:
            time.sleep(args.interval)


def parse_res(s: str) -> tuple:
    try:
        w, h = s.lower().split("x")
        return (int(w), int(h))
    except ValueError:
        raise SystemExit(f"--res 应为 WxH 格式(如 1920x1080),收到: {s}")


def main():
    ap = argparse.ArgumentParser(
        description="左臂相机 YOLO 训练图采集(可直接 python 运行,环境自举,"
                    "默认以相机上限 1920x1080 热切换 hub 流采集)")
    ap.add_argument("--out", default=str(DEFAULT_OUT),
                    help=f"输出根目录(默认 {DEFAULT_OUT})")
    ap.add_argument("--role", default="left", choices=("left", "head", "right"),
                    help="相机角色(默认 left;标签轮换无帧时换)")
    ap.add_argument("--cls", default="front", choices=CLASSES,
                    help="默认类别:--auto 的落点 + 交互模式空格键")
    ap.add_argument("--auto", type=int, default=0, metavar="N",
                    help="无人值守连拍 N 张(无预览)")
    ap.add_argument("--interval", type=float, default=2.0,
                    help="--auto 拍照间隔秒(默认 2)")
    ap.add_argument("--quality", type=int, default=92,
                    help="JPEG 质量(默认 92)")
    ap.add_argument("--res", default=None, metavar="WxH",
                    help=f"采集分辨率(默认 {DEFAULT_RES[0]}x{DEFAULT_RES[1]}="
                         "D435/D438 彩色上限;640x480=hub 默认档不切换;"
                         "配 --restore 时指明要恢复到的档)")
    ap.add_argument("--restore", action="store_true",
                    help="应急:把 hub 流恢复原档(默认 640x480)并归还替放的"
                         "租约后退出(kill -9 残留用)")
    ap.add_argument("--takeover", action="store_true",
                    help="强制接管别人的深度租约(网页有任务在跑/持有者不是"
                         "网页会话时;退出时照样归还)")
    args = ap.parse_args()

    ensure_ros_env()
    try:
        import fd_msgs  # noqa: F401  rclpy 已在 ensure_ros_env 试过
    except ImportError as e:
        raise SystemExit(
            f"fd_msgs 导入失败({e})。自举未生效 —— 请检查:\n"
            "  1) /usr/bin/python3.10 存在且装了 cv2/rclpy\n"
            "  2) ROS humble 与 fd_ws 环境完整")

    hp = HubParams(args.role)
    # 须在 rclpy.init 之后装:rclpy 会给自己装 SIGTERM 处理
    signal.signal(signal.SIGTERM, _term_to_interrupt)
    signal.signal(signal.SIGHUP, _term_to_interrupt)

    prior = journal_load(args.role)             # 上次没退干净(kill -9)留下的接管
    prior_res, prior_holders = prior or (None, [])

    if args.restore:                            # 应急恢复:不管现状,回原档
        res = parse_res(args.res) if args.res else (prior_res or HUB_RES)
        note = restore_stream(hp, res, prior_holders)
        print(note or f"已是 {res[0]}x{res[1]},无需恢复")
        if note and note[0] in "✗⚠":
            print("⚠ 没恢复干净,接管记录保留;排查后可再跑 --restore,或手工:\n"
                  + manual_restore_hint(args.role))
        else:
            JOURNAL.unlink(missing_ok=True)
        return

    target = parse_res(args.res) if args.res else DEFAULT_RES
    orig = hp.snapshot()
    base_res = prior_res or (orig["width"], orig["height"])   # 退出时流要回到的档

    out_root = Path(args.out).expanduser()
    for c in CLASSES:
        (out_root / c).mkdir(parents=True, exist_ok=True)
        (out_root / "labels" / c).mkdir(parents=True, exist_ok=True)

    state = {"touched": False}
    give_back = list(prior_holders)
    sess = None
    try:
        res, takers = switch_stream(
            hp, target,
            on_holder=lambda h: takeover_verdict(h, args.takeover),
            on_takeover=lambda h: journal_save(args.role, base_res,
                                               prior_holders + [h]),
            state=state)
        give_back += takers
        if state["touched"]:
            print(f"hub 流热切换 → {res[0]}x{res[1]}(起流慢,首帧最长约 1 分钟;"
                  "预览闪断属正常)")
            if not hp.wait_first_frame(res):
                raise SwitchError(f"已切到 {res[0]}x{res[1]} 但 "
                                  f"{STREAM_TIMEOUT_S:.0f}s 没等到图像帧,相机起流异常")

        sess = DepthSession(args.role, client_prefix="collect_yolo_")
        info = sess.start(need_depth=False)   # 免租约:自己不碰深度管线
        print(f"相机就绪: role={info['role']} 彩色={info['color_ok']} "
              f"{res[0]}x{res[1]} "
              f"内参={'有' if info['intrinsics'] else '无'} "
              f"耗时{info['waited_s']}s")
        print(f"输出目录: {out_root}")

        if args.auto:
            auto_capture(sess, out_root, args)
        else:
            interactive(sess, out_root, args)
    except KeyboardInterrupt:
        print("\n手动中断")
    finally:
        if sess is not None:
            sess.stop()
        if state["touched"]:
            try:
                note = restore_stream(hp, base_res, give_back)
            except Exception as e:                 # noqa: BLE001
                note = f"✗ 恢复时出错: {type(e).__name__}: {e}"
            if note:
                print(note)
            if note and note[0] in "✗⚠":
                print("⚠ 相机流没恢复干净,接管记录保留 —— 排查后跑 "
                      "python collect_yolo.py --restore,或手工:\n"
                      + manual_restore_hint(args.role))
            else:
                JOURNAL.unlink(missing_ok=True)
        elif prior_holders and JOURNAL.exists():    # 这次没动流,上次的接管还在
            print("⚠ 上次的接管还没还:python collect_yolo.py --restore")

    total = {c: len(list((out_root / c).glob("*.jpg"))) for c in CLASSES}
    print(f"目录累计: " + " ".join(f"{c}={total[c]}" for c in CLASSES)
          + f"  (共 {sum(total.values())} 张)")
    print("后续: labelimg 标 front/back(neg 已空标)→ 参照 "
          "old/tianlian/weilong/make_split_wrist.py 切分 → 现场集微调")


if __name__ == "__main__":
    try:
        main()
    except (SwitchError, DepthError) as e:
        raise SystemExit(f"✗ {e}")
    except KeyboardInterrupt:
        print("\n手动中断")
