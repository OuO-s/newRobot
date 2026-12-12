# -*- coding: utf-8 -*-
"""一步到位: 检测 → 手眼定位 → 走廊运动 → 到位吸取。
================================================================
几何全程用 :8000 上报系:
  T_base_ee = get_end_poses()(position + orientation[x,y,z,w])
  p_base    = T_base_ee @ T_ee_camera @ p_cam        (手眼约定同 3_verify_handeye)
运动段经 plan_cartesian_path(op="target", 带 cur_pos_m/cur_quat)——
ik_helper 此时把 target 解释为上报系,与几何自洽。

分段纪律(移植旧⑭ suction_bag.py,2026-10 实测教训):
  先竖直升走廊 → 原地转姿态 → 水平平移 → 垂直下降;
  水平移动只发生在越顶(最高袋面+clearance)或层内(袋面+hover)高度,
  绝不在中间高度横移;每段先规划(=dry-IK)失败即原地停,段后读真实
  位姿验证(xy ≤8mm / z ≤5mm,超差原地停人工接管)。

对准校正(align)可缺省: 缺省时不做原地转姿态、不做深度基准护栏,
日志给告警 —— 首跑就是这样(悬停在 袋+hover 处 → 人工微调 → 校正),
校正后残差/姿态/基准才生效。

安全返回(return_mode=safe, 2026-11-30): 吸完把实跑走过的笛卡尔段
**逆序原路重走**回到下探前位姿。没有替代路径/几何抄近道 —— 唯一已知
可走的就是刚下来的那条直线(用户 2026-12-04: 直接吸取 + 原路返回是
安全的,回退到别的走法反而可能出问题)。

吸完上抬(lift_mm>0, 2026-12-04): 保持(真空)之后、返回之前,沿**下压的
反方向**(工具 Z− = 吸嘴轴向上)从当前位抬起 lift_mm,姿态不变;流水线同。
抬起后来路里袋面高度的档位换成抬起点(lift_replaces_bag_level),回程从
抬起点直接去下一档 —— 回程线只比来路更远离袋面(靠袋一端最多高
"上抬−下压"),横向位置与来路一致。

坐标轴更正(2026-12-04,URDF y2_p_dt_710vg 核实): 左臂基座系 **y 才是
上下高度轴**(+y 向上),z 是横向(朝机器人左),腕相机在扫描位竖直向下看
—— 整箱是平放分层(5 层×12 袋)。旧注释里"竖直摞、袋面朝手臂、两列
交错、扫描位 z 低于袋堆顶"是把 z 当成了高度轴的误读。由此:
  • 分层排序改按 y(见 order_bags);
  • "分段走廊"(lift/水平/descend 沿 z)在这个布局下其实是**贴着袋面的
    横向平移**,会掠过整排袋/箱壁 —— 不再作为直达规划失败时的自动退路
    (物料检测页: 发人工干预信号并停在当前位;流水线: 挂起等人工确认,
    确认后跳过这袋吸下一袋,见 flow.FlowRunner.hold_for_manual_check),
    只保留给页面里人工显式选择;
  • hover_mm / 残差 z 分量历史上都加在 z(横向)上,校准残差已把它吸收,
    数值语义不动(改了会让已校正的落点偏 6mm)。
"""
from __future__ import annotations

import base64
import json
import math
import threading
import time
import urllib.error
import urllib.request
from collections import deque

import cv2
import numpy as np

import intervention
import pick_store
import speed_store
from cartesian import IkServer, plan_cartesian_path
from depth_provider import DepthError, DepthProvider
from robot_client import RobotError, TianlianRobot, pick_cartesian_kw

POSE_PORT = 7100
SETTLE_MAX_DQ_DEG = 30.0   # 返回终点收拢关节位形的最大允许位形差(超过=换过解枝,不动)


class _Abort(Exception):
    """软停(段边界)。"""


class _PlanFail(RobotError):
    """规划(逆解)失败。"""


class PickUnreachableError(RobotError):
    """目标袋直线规划不可达(禁止退回分段走廊),需人工干预。"""

    def __init__(self, row: dict | None, aim=None, reason: str = "",
                 signal: dict | None = None):
        self.bag = intervention.format_bag_info(row)
        self.aim_m = [float(v) for v in aim] if aim is not None else None
        self.reason = str(reason or "")
        self.signal = signal
        msg = (signal.get("message") if isinstance(signal, dict)
               and signal.get("message")
               else intervention.format_unreachable_message(
                   self.bag, self.reason))
        super().__init__(msg)


def _bag_tag(row: dict) -> str:
    """面向日志/提示的袋标号,如 'L1-9(#1)'(兼容无 slot 的旧扫描行)。"""
    label = row.get("label")
    order = row.get("order")
    if label:
        return f"{label}(#{order})" if order is not None else str(label)
    layer = row.get("layer")
    if layer is not None and order is not None:
        return f"#{order}(L{layer})"
    return f"#{order}" if order is not None else "?"


def per_bag_residual(cfg: dict, row: dict) -> np.ndarray:
    """取分袋残差(优先按固定标号 L层-位,兼容旧顺位号 order),返回米。"""
    tbl = cfg.get("per_bag_residual_mm") or {}
    per = None
    if row.get("label") is not None:
        per = tbl.get(str(row["label"]))
    if per is None and row.get("order") is not None:
        per = tbl.get(str(row["order"]))
    return np.array(per, float) / 1000.0 if per else np.zeros(3)


# ===========================================================================
# 旋转 / 几何(约定与 ik_helper._rpy_to_R / _quat_to_R 完全一致)
# ===========================================================================
def quat_to_R(x, y, z, w) -> np.ndarray:
    q = np.array([x, y, z, w], dtype=float)
    q = q / np.linalg.norm(q)
    x, y, z, w = q
    return np.array([
        [1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
        [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
        [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)],
    ])


def rpy_deg_to_R(roll_deg, pitch_deg, yaw_deg) -> np.ndarray:
    r, p, y = (math.radians(v) for v in (roll_deg, pitch_deg, yaw_deg))
    cr, sr = math.cos(r), math.sin(r)
    cp, sp = math.cos(p), math.sin(p)
    cy, sy = math.cos(y), math.sin(y)
    Rx = np.array([[1, 0, 0], [0, cr, -sr], [0, sr, cr]])
    Ry = np.array([[cp, 0, sp], [0, 1, 0], [-sp, 0, cp]])
    Rz = np.array([[cy, -sy, 0], [sy, cy, 0], [0, 0, 1]])
    return Rz @ Ry @ Rx


def R_to_rpy_deg(R) -> list:
    """ZYX 欧拉角提取(rpy_deg_to_R 的逆),输出度。"""
    sy = max(-1.0, min(1.0, -R[2, 0]))
    pitch = math.asin(sy)
    if abs(sy) > 0.99999:                            # 万向锁:roll 取 0
        roll = 0.0
        yaw = math.atan2(-R[0, 1], R[1, 1] * (1 if sy > 0 else -1))
    else:
        roll = math.atan2(R[2, 1], R[2, 2])
        yaw = math.atan2(R[1, 0], R[0, 0])
    return [math.degrees(a) for a in (roll, pitch, yaw)]


def T_from(pos, quat) -> np.ndarray:
    T = np.eye(4)
    T[:3, :3] = quat_to_R(*quat)
    T[:3, 3] = [float(v) for v in pos]
    return T


def quat_to_rpy_deg(quat) -> list:
    return R_to_rpy_deg(quat_to_R(*quat))


def R_to_quat(R) -> list:
    """旋转矩阵→四元数 [x,y,z,w](解析式,预检把悬停位关节 FK 到
    上报系时用)。⚠ cartesian._R_to_quat 非迹分支 q[k] 误抄为 w 的
    公式,本实现按标准式写对(q[k]=(R[k,i]+R[i,k])/(2t))。"""
    tr = float(R[0, 0] + R[1, 1] + R[2, 2])
    if tr > 0.0:
        w = math.sqrt(tr + 1.0) / 2.0
        return [(R[2, 1] - R[1, 2]) / (4.0 * w), (R[0, 2] - R[2, 0]) / (4.0 * w),
                (R[1, 0] - R[0, 1]) / (4.0 * w), w]
    i = max(range(3), key=lambda k: R[k, k])
    j, k = (i + 1) % 3, (i + 2) % 3
    t = math.sqrt(max(0.0, 1.0 + R[i, i] - R[j, j] - R[k, k]))
    q = [0.0, 0.0, 0.0, 0.0]
    q[i] = t / 2.0
    q[j] = (R[j, i] + R[i, j]) / (2.0 * t)
    q[k] = (R[k, i] + R[i, k]) / (2.0 * t)
    q[3] = (R[k, j] - R[j, k]) / (2.0 * t)
    return q


def rpy_to_quat(rpy) -> list:
    return R_to_quat(rpy_deg_to_R(*[float(v) for v in rpy]))


# ===========================================================================
# 检测 → 基座系点位
# ===========================================================================
# 袋头偏离画面上方 ≥ 此角 = "颠倒"(2026-12-07,流水线左臂 A2 颠倒袋转正用)。
# 扫描位固定、料筐摆正时: 正立袋实测 +0.3~+1.8°、颠倒袋(头尾调了 180°)
# 实测 −178.5~−179.0°(12-07 同一筐 12 袋),90° 两边余量都很大。
# 注意这是"头尾颠倒"(同一面朝上、袋头朝下),不是 :7100 action 里的
# flip(正面/反面) —— 反面朝上靠转 J7 转不回来。
UPRIGHT_MIN_DEV_DEG = 90.0


def bag_upside_down(row: dict, min_dev_deg: float = UPRIGHT_MIN_DEV_DEG):
    """这一袋是否"颠倒"(袋头朝下 = 头尾调了 180°)。

    行里的 head_dev_deg 来自 :7100(袋头→袋尾方向与画面上方的夹角,顺时针
    为正;由 4 个印刷角点算出)。返回 True/False;没有关键点(朝向未知)返回
    None —— 调用方按"不颠倒"处理,但不要声称它是正的。"""
    dev = (row or {}).get("head_dev_deg")
    if dev is None:
        return None
    try:
        return abs(float(dev)) >= float(min_dev_deg)
    except (TypeError, ValueError):
        return None


# 框中心处实测深度的可信带(相对袋顶面的平均深度 face["z_mm"]): 中心处可能
# 略高于整面均值(鼓包顶),更深则可能是斜下去的顶面(最多 ~35mm);再深就是
# 下一层/邻袋(层距实测 ≥45mm),不信
BBOX_Z_ABOVE_MM = 20.0
BBOX_Z_BELOW_MM = 40.0
BBOX_Z_RADIUS = 6           # 框中心取中值深度的小窗口半径(px)


def bag_points(detections, T_base_ee, T_ee_cam, session,
               ghost_min_z_mm=200.0, aim_mode="bbox"):
    """detections(:7100 原始) → 每袋 {p_cam 隐含, p_base, z_mm, ...}。

    取点方式 aim_mode(pick 配置,默认 bbox):
      **bbox**(2026-12-12,用户口径): 平面位置 = **画出来的检测框中心像素**,
      深度只用来定高度 —— 取框中心小窗口的实测中值深度,不在可信带内
      (中心落在反光空洞/邻袋/下层)就退袋顶面(最近深度面)的平均深度。
      理由: 充气袋顶面是鼓的/歪的,"最近深度圈的质心"会跟着鼓包偏 ——
      12-12 实拍 L1-6 只有 62% 像素入带,算出的袋心比正下方那层靠机械臂
      17mm(下面行吸取整体"往下");袋子会有倾斜但一般不大,框中心不受
      鼓包影响,平面位置更准。
      face3d: 框内**袋顶面整面**的 3D 点云质心(box_face_points,选带
      峰上 12mm/峰下 35mm —— 2026-12-12 同日放宽,此前只有峰 ±12mm,
      正是鼓包带偏质心的原因)。2026-10-22 启用深度质心是因为当时像素质心
      两次校正的 X 残差跳了 8.2mm;12-12 按用户口径默认回到"框中心 + 深度",
      整面质心留作可切换的备选。
    两种都拿不到点(深度面覆盖不足等)→ 退关键点质心圆中值
    (pixel_to_3d, r=14)→ 检测框中值(box_depth_3d)→ 深度无效/
    近距鬼影(z<ghost_min_z)拒收。
    行内 aim 记本次用的是哪种: bbox_center / bbox_center_facez / face3d。
    """
    rows, rejected = [], []
    for i, det in enumerate(detections, 1):
        cen = det.get("centroid")
        box = det.get("box") or []
        p_cam = None
        face = session.box_face_points(box)
        row = {"index": i, "cls": det.get("cls"), "conf": det.get("conf"),
               "centroid": cen,
               "action": det.get("action"),
               # 袋头朝向(2026-12-07): head_dev_deg = 袋头方向偏离画面上方的
               # 角度(≈0 正立 / ≈±180 颠倒;None=无关键点),head_up = |dev|≤30°
               # (:7100 的口径)。流水线左臂据此判"颠倒袋"(bag_upside_down)。
               "head_dev_deg": det.get("head_dev_deg"),
               "head_up": det.get("head_up")}
        if face is not None:
            row["face_frac"] = face["frac"]
            fz = float(face["z_mm"])
            if aim_mode == "bbox" and len(box) == 4:
                uc, vc = (box[0] + box[2]) / 2.0, (box[1] + box[3]) / 2.0
                pc = session.pixel_to_3d(uc, vc, radius=BBOX_Z_RADIUS)
                zc = float(pc[2]) * 1000.0 if pc is not None else None
                if zc is not None and (fz - BBOX_Z_ABOVE_MM <= zc
                                       <= fz + BBOX_Z_BELOW_MM):
                    p_cam = np.asarray(pc, dtype=np.float64)
                    row["aim"] = "bbox_center"
                    row["aim_dz_mm"] = round(zc - fz, 1)
                else:
                    pa = session.pixel_at_depth(uc, vc, fz / 1000.0)
                    if pa is not None:
                        p_cam = np.asarray(pa, dtype=np.float64)
                        row["aim"] = "bbox_center_facez"
            if p_cam is None:
                p_cam = face["p_cam"]
                row["aim"] = "face3d"
        elif cen:
            p_cam = session.pixel_to_3d(cen[0], cen[1], radius=14)
            if p_cam is None:
                p_cam = session.box_depth_3d(box)
        if p_cam is None:
            row["reason"] = "深度无效"
            rejected.append(row)
            continue
        z_mm = float(p_cam[2]) * 1000.0
        if z_mm < ghost_min_z_mm:
            row["reason"] = f"鬼影z={z_mm:.0f}mm<{ghost_min_z_mm:.0f}"
            rejected.append(row)
            continue
        p_base = (T_base_ee @ T_ee_cam @
                  np.array([p_cam[0], p_cam[1], p_cam[2], 1.0]))[:3]
        row["z_mm"] = round(z_mm, 1)
        row["p_base"] = [round(float(v), 5) for v in p_base]
        rows.append(row)
    return rows, rejected


def order_bags(rows, flange_xy=None, layer_mm=25.0,
               bags_per_layer=12, arm="armleft"):
    """整箱分层与固定位号排序(2026-12-04 修正)。
    坐标事实(URDF y2_p_dt_710vg): 左臂基座系 **+y 向上**(腕相机在扫描位
    光轴 = 基座 -y,竖直向下看平放分层的袋子)、+z 朝机器人左;右臂 +y 向下、
    +z 朝机器人右。旧版把 p_base[2](横向)当高度分层 —— 整箱 12 袋两两相距
    35~75mm 全大于阈值,每袋各成一层,顺序成了"从左往右、上下排交替"。
    规则:
    - 分层: 高度 = ±p_base[1],相邻高度差 > layer_mm 开新层;层号 1 起
      (L1 = 当前最高层,L2 往下)。同层袋高差可以到十几 mm,层距实测 ≈45mm。
    - 层内吸取顺序: 严格从右到左、不分排 —— 左臂 p_base[2] 升序(右臂降序)
      = 画面右→左;同 z 时靠机身(+x)优先,保证结果确定。
    - 固定位号 slot(1..bags_per_layer,1 = 该层最右端),按"袋子是怎么少掉
      的"定锚,正常吸取过程中位号不变:
        * L1(最高层): 右边的袋先被吸走,空位在右 → 剩 k 袋占
          (N-k+1)..N(N = bags_per_layer)。满层时即 1..N。
        * L2+(下层): 只在顶层被吸走的位置露出来,即从右端露出 k 袋 → 占
          1..k。上层清空后它显示全部 N 袋,升格为新的 L1 仍是 1..N,位号
          连续不变。
      ⚠ 天生不满(来料就缺袋)的下层升格时会重新定锚(露出时 1..k → 升格
          后 (N-k+1)..N): 来料缺口在哪一侧无从得知,以"之后从右往左吸"
      为准。
    - 每行写入: layer(层号)/slot(位号)/label("L1-9")/order(1..N 全局吸取
      顺位: 先高层后低层,层内右→左;rows[0] 恒为下一个该吸的袋)。
    流水线每次吸取都重新扫描,没有"已吸进度"状态: 换工位再回来,扫到什么
    就按同一套位号接着吸。
    """
    if not rows:
        return []
    up_sign = -1.0 if arm == "armright" else 1.0
    lat_sign = -1.0 if arm == "armright" else 1.0
    per_layer = max(1, int(bags_per_layer or 12))
    thr_m = float(layer_mm) / 1000.0

    def _height(r):
        return up_sign * float(r["p_base"][1])

    def _lat_key(r):
        # 右→左(左臂 p_base[2] 升序),同 z 时靠机身(+x)优先防噪声抖动
        return (lat_sign * float(r["p_base"][2]), -float(r["p_base"][0]))

    hs = sorted((_height(r) for r in rows), reverse=True)
    bounds = []
    for a, b in zip(hs, hs[1:]):
        if a - b > thr_m:
            bounds.append((a + b) / 2.0)

    def layer_of(h):
        return sum(1 for m in bounds if h < m) + 1   # 1-based: L1=最高层

    groups: dict[int, list] = {}
    for r in rows:
        lv = layer_of(_height(r))
        r["layer"] = lv
        groups.setdefault(lv, []).append(r)

    out = []
    for lv in sorted(groups):
        grp = sorted(groups[lv], key=_lat_key)
        k = len(grp)
        # 顶层缺口在右(已吸走);下层仅右端露出(左端被上层遮挡)
        offset = max(0, per_layer - k) if lv == 1 else 0
        for j, r in enumerate(grp, 1):
            r["slot"] = offset + j
            r["label"] = f"L{lv}-{r['slot']}"
            out.append(r)

    for idx, r in enumerate(out, 1):
        r["order"] = idx
    return out


def detect_via_pose_service(color_bgr, conf=0.5, timeout=30.0) -> dict:
    """color 帧 → JPEG → POST :7100/detect → {detections, image_b64,...}。
    检测服务没起/连不上/超时/回包坏了 → DepthError(2026-12-09): 扫描阶段的
    "外部问题"统一用它表达 —— 流水线据此**暂停等人工**(修好检测服务后「继续」=
    重扫),而不是当成未料异常直接停线;物料检测页照常报一句失败。"""
    ok, buf = cv2.imencode(".jpg", color_bgr,
                           [cv2.IMWRITE_JPEG_QUALITY, 90])
    if not ok:
        raise DepthError("JPEG 编码失败")
    url = f"http://127.0.0.1:{POSE_PORT}/detect?conf={conf}"
    req = urllib.request.Request(url, data=buf.tobytes(),
                                 headers={"Content-Type":
                                          "application/octet-stream"},
                                 method="POST")
    try:
        with urllib.request.urlopen(req, timeout=timeout) as r:
            payload = json.loads(r.read())
    except urllib.error.HTTPError as e:
        raise DepthError(f"检测服务返回错误 HTTP {e.code}") from e
    except (urllib.error.URLError, OSError, ValueError) as e:
        raise DepthError(
            f"检测服务无响应(127.0.0.1:{POSE_PORT},服务没起或超时): {e}") from e
    if not payload.get("ok"):
        raise DepthError(f"检测失败: {payload.get('error')}")
    return payload


# ===========================================================================
# 扫描(供 /api/pick/scan 同步调用,也被 PickJob 复用)
# ===========================================================================
def scan_once(robot: TianlianRobot, provider: DepthProvider, cfg: dict,
              *, replay: bool = True, say=None) -> dict:
    """回放扫描位(可选)→ 取帧 → 检测 → 深度 → 基座系点位 → 分层排序。

    返回 {rows, rejected, image_b64, synced, end_pose};rows 已写入
    order/layer 并存入 last_scan。say 可选日志回调。
    """
    say = say or (lambda m: None)
    scan_pose = cfg.get("scan_pose")
    if replay:
        if not scan_pose:
            raise ValueError("未示教扫描位 —— 先『存当前为扫描位』")
        robot.move_robotarm_traj(
            self_arm(cfg), [scan_pose["joints_deg"]], 1,
            cfg["move_timeout_s"], speed_store.get_speed(self_arm(cfg)))
        time.sleep(cfg["settle_s"])
    role = cfg.get("cam_role", "left")
    provider.start_session(role)
    session = provider.session
    pair = session.grab_pair(timeout_s=10.0)
    say(f"取帧 {pair['color'].shape[1]}x{pair['color'].shape[0]} "
        f"synced={pair['synced']}")
    poses = robot.get_end_poses().get(self_arm(cfg)) or {}
    pos, quat = poses.get("position"), poses.get("orientation")
    if not pos or not quat:
        raise RobotError("末端位姿数据不完整(get_end_poses)")
    ep = {"position": [float(v) for v in pos],
          "orientation": [float(v) for v in quat]}
    T_base_ee = T_from(ep["position"], ep["orientation"])
    T_ee_cam = pick_store.load_handeye_T()
    payload = detect_via_pose_service(pair["color"], conf=cfg.get("conf", 0.5))
    dets = payload.get("detections") or []
    say(f"检测 {len(dets)} 个目标({payload.get('latency_ms')}ms)")
    rows, rejected = bag_points(dets, T_base_ee, T_ee_cam, session,
                                ghost_min_z_mm=cfg["ghost_min_z_mm"],
                                aim_mode=cfg.get("aim_mode", "bbox"))
    for rj in rejected:
        say(f"拒收 #{rj['index']}({rj['cls']}): {rj['reason']}")
    if not rows:
        raise DepthError("无可吸目标(检测为空或深度全部无效)")
    rows = order_bags(rows, ep["position"][:2], layer_mm=cfg["layer_mm"],
                      bags_per_layer=cfg.get("bags_per_layer", 12),
                      arm=self_arm(cfg))
    # 用固定位置标号(L层-位)重画标注图;下一吸取目标(order==1)黄青色高亮
    img = pair["color"].copy()
    for r in rows:
        box = (dets[r["index"] - 1].get("box") or [0, 0, 0, 0])
        x1, y1 = int(box[0]), int(box[1])
        x2, y2 = int(box[2]), int(box[3])
        is_next = (r.get("order") == 1)
        color = (0, 220, 255) if is_next else (0, 255, 0)
        thick = 3 if is_next else 2
        label = r.get("label") or f"L{r['layer']}-{r.get('slot', r['order'])}"
        cv2.rectangle(img, (x1, y1), (x2, y2), color, thick)
        ty = max(y1 - 6, 12)
        cv2.putText(img, label, (x1, ty), cv2.FONT_HERSHEY_SIMPLEX,
                    0.6, (0, 0, 0), 3)
        cv2.putText(img, label, (x1, ty), cv2.FONT_HERSHEY_SIMPLEX,
                    0.6, color, 1)
    ok, buf = cv2.imencode(".jpg", img, [cv2.IMWRITE_JPEG_QUALITY, 85])
    image_b64 = base64.b64encode(buf).decode() if ok else None
    pick_store.save_last_scan({
        "rows": [{k: v for k, v in r.items() if not k.startswith("_")}
                 for r in rows],
        "rejected": rejected,
        "T_base_ee": ep,
        "cam_role": role,
        "conf": cfg.get("conf", 0.5),
        "image_b64": image_b64,
    })
    return {"rows": [{k: v for k, v in r.items() if not k.startswith("_")}
                     for r in rows],
            "rejected": rejected,
            "image_b64": image_b64,
            "synced": pair["synced"], "end_pose": ep}


def self_arm(cfg) -> str:
    return cfg.get("arm", "armleft")


def precheck_rows(robot: TianlianRobot, cfg: dict, rows: list,
                  end_pose: dict, say=None) -> list:
    """扫描后逐袋 dry-IK 预检(不动臂),行内标 reachable True/False/None。
    目标 = 各袋 aim(含全局/分袋残差 + hover);种子: 配了悬停位用悬停位
    (FK 到上报系,匹配真实小行程下探段,避开已知的扫描位→袋跳解),
    否则用当前关节角 + end_pose。规划器整体不可用 → 全部 None 并告警。
    advisory 性质: 真保护仍是 PickJob 的 plan-first(失败即停在原地)。"""
    say = say or (lambda m: None)
    arm = self_arm(cfg)
    hover = cfg["hover_mm"] / 1000.0
    res = np.array(cfg.get("residual_mm", [0, 0, 0]), float) / 1000.0
    align_rpy = list(cfg["align"]["rpy_deg"]) if cfg.get("align") else None
    try:
        q_scan = [float(v) for v in
                  (robot.get_joint_angles().get(arm) or [])]
        if not q_scan:
            raise RobotError("关节角读取失败")
    except RobotError as e:
        say(f"预检跳过: {e}")
        for r in rows:
            r.setdefault("reachable", None)
        return rows
    seed = None                                   # (q, pos, quat)
    hp = cfg.get("hover_pose")
    if hp and hp.get("joints_deg"):
        try:
            # 偏移标定: T_off = T_报告(当前) @ inv(T_fk(当前关节)),
            # 再用它把悬停位 FK 换算到上报系(同 cartesian.EndPoseFK 思路)。
            fk_cur = IkServer.call({"op": "fk", "arm": arm, "q_deg": q_scan})
            T_rep = T_from(end_pose["position"], end_pose["orientation"])
            T_off = T_rep @ np.linalg.inv(
                T_from(fk_cur["pos_m"], fk_cur["quat"]))
            q_h = [float(v) for v in hp["joints_deg"]]
            fk_h = IkServer.call({"op": "fk", "arm": arm, "q_deg": q_h})
            T_h = T_off @ T_from(fk_h["pos_m"], fk_h["quat"])
            seed = (q_h, [float(v) for v in T_h[:3, 3]],
                    R_to_quat(T_h[:3, :3]))
        except RobotError as e:
            say(f"悬停位 FK 失败({e}),预检改用扫描位种子")
    if seed is None:
        seed = (q_scan, list(end_pose["position"]),
                list(end_pose["orientation"]))
    q_seed, pos_seed, quat_seed = seed
    ok_n = 0
    for r in rows:
        res_all = res + per_bag_residual(cfg, r)
        aim = [float(r["p_base"][0]) + res_all[0],
               float(r["p_base"][1]) + res_all[1],
               float(r["p_base"][2]) + hover + res_all[2]]
        try:
            out = plan_cartesian_path(
                arm, q_seed, op="target", target_pos_m=aim,
                target_rpy_deg=align_rpy or quat_to_rpy_deg(quat_seed),
                cur_pos_m=pos_seed, cur_quat=quat_seed)
            r["reachable"] = bool(out.get("waypoints_deg"))
            if not r["reachable"]:
                r["precheck_note"] = "逆解未返回轨迹"
        except RobotError as e:
            r["reachable"] = False
            r["precheck_note"] = str(e)[:80]
        if r["reachable"]:
            ok_n += 1
    say(f"预检: {ok_n}/{len(rows)} 袋可达"
        + ("" if ok_n == len(rows) else "(不可达为 advisory,真保护=规划即停)"))
    return rows


def same_pose(now, pos, rpy, tol_m=0.0015, rpy_tol_deg=1.0) -> bool:
    """当前位姿是否已在目标容差内。原路返回(吸取页 PickJob 与流水线
    flow.ArmLoop._pick_retreat 共用本函数)靠它判断"这段已走过"。
    默认容差很紧(1.5mm/1°): 若放到段后验证的 8mm,5mm 的下压段会被当成
    已到位而跳过,返回线就偏离了来路。姿态差按 ±180 归一(欧拉角环绕)。"""
    p = now["position"]
    if math.hypot(p[0] - pos[0], p[1] - pos[1]) > tol_m:
        return False
    if abs(p[2] - pos[2]) > tol_m:
        return False
    cur_rpy = quat_to_rpy_deg(now["orientation"])
    for a, b in zip(cur_rpy, rpy):
        d = (a - b + 180.0) % 360.0 - 180.0
        if abs(d) > rpy_tol_deg:
            return False
    return True


LIFT_MAX_MM = 150.0        # 吸完上抬距离上限(配置钳位与使用处都按它截)

ROW_GAP_MM = 40.0          # 前后两排在基座 x 上至少差这么多才算"两排"


def row_is_lower(rows, bag):
    """bag 是否在"画面靠下那排"(过渡点只对下面那行生效,2026-12-11 用户口径)。

    行 = 前后两排(基座系 x 不同),每排的袋在横向 z 上交错,位号是一波上排
    一波下排 —— **位号奇偶会随装箱位置翻转,不能用来判行**。这里用本次扫描
    的数据自校准: 按 x 的最大间隙把袋分成两排,比较两排检测质心的画面
    py 均值,py 大(画面越往下)的那排就是下面行。扫描位重录也不用改符号。

    返回 (是否下面行, 说明)。只有一排袋/质心缺失时无法比较 → 按"是"处理
    (保守: 多走一次过渡点比擦筐底好),说明里注明。"""
    pts = []
    for r in rows:
        c = r.get("centroid")
        p = r.get("p_base")
        if not p or not c:
            continue
        pts.append((float(p[0]) * 1000.0, float(c[1])))
    if len(pts) < 2:
        return True, "只有一排袋(无法分行,保守按下面行)"
    pts.sort()
    gap_i = max(range(len(pts) - 1), key=lambda i: pts[i + 1][0] - pts[i][0])
    gap = pts[gap_i + 1][0] - pts[gap_i][0]
    if gap < ROW_GAP_MM:
        return True, f"x 间隙只有 {gap:.0f}mm,分不出两排(保守按下面行)"
    lo, hi = pts[:gap_i + 1], pts[gap_i + 1:]
    py_lo = sum(c for _x, c in lo) / len(lo)     # x 小的一排
    py_hi = sum(c for _x, c in hi) / len(hi)     # x 大的一排
    split = (pts[gap_i][0] + pts[gap_i + 1][0]) / 2.0
    lower_is_hi_x = py_hi > py_lo
    bx = float(bag["p_base"][0]) * 1000.0
    in_hi = bx > split
    note = (f"两排: x<{split:.0f}mm 那排画面 py≈{py_lo:.0f},"
            f"x>{split:.0f}mm 那排画面 py≈{py_hi:.0f}"
            f" → 下面行={'x 大' if lower_is_hi_x else 'x 小'}侧")
    return in_hi == lower_is_hi_x, note


def lift_target(now, lift_mm):
    """吸完上抬的目标位姿: 从**当前位**沿吸嘴轴反方向(工具 Z−,即下压的
    反方向)竖直抬起 lift_mm,姿态不变。返回 (pos, rpy)。
    与"下压"严格互为相反: 下压 = R @ [0,0,+press],上抬 = R @ [0,0,−lift]。
    流水线 flow.ArmLoop.scan_and_pick 与吸取页共用。"""
    lift_mm = max(0.0, min(float(lift_mm), LIFT_MAX_MM))
    rpy = quat_to_rpy_deg(now["orientation"])
    t = rpy_deg_to_R(*rpy) @ np.array([0.0, 0.0, 1.0])       # 工具 Z+(吸嘴朝向)
    pos = [float(now["position"][i]) - lift_mm / 1000.0 * float(t[i])
           for i in range(3)]
    return pos, rpy


def lift_replaces_bag_level(path, lift_pos, lift_rpy, pressed):
    """上抬后改写来路 path: 末尾"袋面高度"的档位(下探终点;若下压过再加
    下压点)换成抬起点 —— 回程从抬起点直接去更高的下一档/下探前位姿,
    不再回降到袋面(否则等于白抬)。抬起后的回程线 = 来路只在靠袋一端
    被抬高(最多 上抬−下压),横向位置与来路一致。

    来路末尾若已带着上抬段本身(吸取页 PickJob._run_seg 会自动记录走过的
    段;流水线是显式记录、不带),先摘掉 —— 上抬段不算下探来路的档位,
    不摘的话档数对不上、回程会多一段并降回袋面。"""
    n = 2 if pressed else 1
    keep = list(path)
    while keep and all(abs(float(a) - float(b)) < 1e-3
                       for a, b in zip(keep[-1][0], lift_pos)):
        keep.pop()
    path[:] = list(keep[:len(keep) - n] if len(keep) >= n else []) + [
        (list(lift_pos), list(lift_rpy))]


# ===========================================================================
# 吸取任务
# ===========================================================================
class PickJob:
    """一次 一步到位 任务。app.py 单例持有,threading.Thread 跑 run()。"""

    def __init__(self, robot: TianlianRobot, provider: DepthProvider,
                 cfg: dict, *, bag_index=None, dry_run=False,
                 use_last_scan=False, press_mm=None, hold_s=None,
                 return_only=False, on_intervention=None):
        self.robot = robot
        self.provider = provider
        self.cfg = cfg
        self.arm = cfg.get("arm", "armleft")
        self.bag_index = bag_index
        self.dry_run = bool(dry_run)
        self.use_last_scan = bool(use_last_scan)
        self.return_only = bool(return_only)
        self.press_mm = press_mm
        self.hold_s = hold_s
        self.on_intervention = on_intervention
        self.abort_event = threading.Event()
        self.phase = "init"
        self.pct = 0
        self.log: deque = deque(maxlen=300)
        self.error: str | None = None
        self.result: dict | None = None
        self.intervention: dict | None = None
        self.started_at = time.time()
        self._done = False
        self._T_ee_cam = pick_store.load_handeye_T()
        self._path: list = []          # 本次实跑走过的笛卡尔段 [(pos, rpy)]

    # ------------------------------------------------------------- 基础
    def _say(self, msg: str):
        self.log.append(f"[{time.strftime('%H:%M:%S')}] {msg}")

    def _check_abort(self):
        if self.abort_event.is_set():
            raise _Abort()

    def _set_phase(self, phase: str, pct: int):
        self.phase = phase
        self.pct = pct
        self._say(f"—— {phase} ——")

    def _sleep(self, s: float):
        t0 = time.time()
        while time.time() - t0 < s:
            self._check_abort()
            time.sleep(0.1)

    def _end_pose(self) -> dict:
        p = (self.robot.get_end_poses().get(self.arm)) or {}
        pos, quat = p.get("position"), p.get("orientation")
        if not pos or not quat:
            raise RobotError("末端位姿数据不完整(get_end_poses)")
        return {"position": [float(v) for v in pos],
                "orientation": [float(v) for v in quat]}

    def _q_deg(self) -> list:
        q = (self.robot.get_joint_angles().get(self.arm)) or []
        if not q:
            raise RobotError("关节角读取失败")
        return [float(v) for v in q]

    # ------------------------------------------------------- 段执行(原闭包)
    def _plan_seg(self, pos, rpy):
        """规划一段(=dry-IK)。失败抛 RobotError,臂不动。"""
        cur2 = self._end_pose()
        out = plan_cartesian_path(
            self.arm, self._q_deg(), op="target",
            target_pos_m=[float(v) for v in pos],
            target_rpy_deg=[float(v) for v in rpy],
            cur_pos_m=cur2["position"], cur_quat=cur2["orientation"])
        traj = out.get("waypoints_deg") or []
        if not traj:
            raise RobotError("逆解未返回轨迹")
        # ik_helper 自适应分段提示(2026-11-09:大重构整段超 45° 时
        # 链式细分),透出到日志方便排查
        self._ik_note = out.get("note") or ""
        return traj

    def _run_seg(self, name, pos, rpy, pct, retries=1):
        """执行一段。fd_arm_server 大行程会"流发过快→停在半途但报成功"
        (stream_dt 0.004 灌 0.01 时间轴 = 指令速度 ×2.5,到位判据仅 2°/关节),
        故验证失败先等 0.6s 复读(排除收敛中),再重规划补走一次。"""
        cfg = self.cfg
        self._check_abort()
        self._set_phase(name, pct)
        try:
            traj = self._plan_seg(pos, rpy)
        except RobotError as e:
            raise _PlanFail(str(e)) from e
        note = getattr(self, "_ik_note", "")
        self._say(f"{name}: →[{pos[0]:.3f},{pos[1]:.3f},{pos[2]:.3f}]m "
                  f"rpy={np.round(rpy, 1).tolist()}({len(traj)} 路点)"
                  + (f"|{note}" if note else ""))
        if self.dry_run:
            return
        last_dxy = last_dz = 0.0
        for attempt in range(retries + 1):
            self._check_abort()
            if attempt:
                self._say(f"{name}: 未到位,从当前位重规划补走"
                          f"(第 {attempt} 次重试)")
                try:
                    traj = self._plan_seg(pos, rpy)
                except RobotError as e:
                    raise _PlanFail(str(e)) from e
            # 笛卡尔 IK 段: 平滑过点 + 计划限速(限速值 = 本页"吸取限速%",
            # cfg["plan_speed_cap"];见 robot_client.pick_cartesian_kw)。
            # 关节回放(_replay_joints / scan_once)不带,保持厂商默认。
            self.robot.move_robotarm_traj(
                self.arm, traj, 1,
                cfg["move_timeout_s"], speed_store.get_speed(self.arm),
                **pick_cartesian_kw(cfg.get("plan_speed_cap")))
            now = self._end_pose()["position"]
            dxy = math.hypot(now[0] - pos[0], now[1] - pos[1])
            dz = abs(now[2] - pos[2])
            if (dxy * 1000 > cfg["xy_res_tol_mm"] or
                    dz * 1000 > cfg["z_res_tol_mm"]) and \
                    attempt < retries:
                time.sleep(0.6)              # 可能仍在收敛,复读一次
                now = self._end_pose()["position"]
                dxy = math.hypot(now[0] - pos[0], now[1] - pos[1])
                dz = abs(now[2] - pos[2])
            last_dxy, last_dz = dxy, dz
            if dxy * 1000 <= cfg["xy_res_tol_mm"] and \
                    dz * 1000 <= cfg["z_res_tol_mm"]:
                break
        self._say(f"{name}: 到位 Δxy={last_dxy * 1000:.1f}mm "
                  f"Δz={last_dz * 1000:.1f}mm"
                  + ("" if attempt == 0 else f"(重试 {attempt} 次后)"))
        if last_dxy * 1000 > cfg["xy_res_tol_mm"] or \
                last_dz * 1000 > cfg["z_res_tol_mm"]:
            raise RobotError(
                f"{name} 段后验证超差(Δxy={last_dxy * 1000:.1f}mm,"
                f"Δz={last_dz * 1000:.1f}mm,重试后仍不收敛)—— "
                f"原地停,请人工核对")
        # 走过的段记下来: 安全返回按它逆序原路退回(只记真走过的)
        self._path.append(([float(v) for v in pos], [float(v) for v in rpy]))

    def _replay_joints(self, tgt: list, name: str, pct: int):
        """关节回放到 tgt(度): 带到位校验(1.5°),超差从当前位补走一次
        (前置当前关节防厂商服务器吞重复轨迹)。大行程关节腿"停半途仍报
        success"高危段的统一收口。"""
        cfg = self.cfg
        self._check_abort()
        self._set_phase(name, pct)
        self._say(f"{name}: 关节回放({len(tgt)} 关节)")
        tol, done, err = 1.5, False, None
        for attempt in range(2):
            self._check_abort()
            send = [tgt]
            if attempt:
                cur = self._q_deg()
                if len(cur) == len(tgt):
                    err = max(abs(a - b) for a, b in zip(cur, tgt))
                    if err <= tol:
                        done = True
                        break
                self._say(f"{name} 未到位(err={err and round(err, 2)}°),"
                          "从当前位补走")
                send = [cur, tgt]
            self.robot.move_robotarm_traj(
                self.arm, send, 1, cfg["move_timeout_s"],
                speed_store.get_speed(self.arm))
            time.sleep(0.3)
            cur = self._q_deg()
            if len(cur) == len(tgt):
                err = max(abs(a - b) for a, b in zip(cur, tgt))
                if err <= tol:
                    done = True
                    break
        if not done:
            raise RobotError(
                f"{name} 到位验证失败(关节差 {err and round(err, 2)}°"
                f" > {tol}°,补走后仍超差) —— 臂停在当前位,人工检查")

    def _return_safe(self, start_pos, start_rpy):
        """安全返回 = 原路退回: 把本次实跑走过的笛卡尔段逆序再走一遍,
        最后回到下探前位姿 start_pos/start_rpy(= 扫描位)。direct 下探
        即"袋位 → 扫描位"一段直线,corridor 即升降/平移逐段反向。

        不做任何"更优"的替代路径(竖直抬起/等高平移/几何自检抄近道):
        唯一已知可走的路就是刚走下来的那条(用户 2026-12-04 确认: 直接
        吸取 + 原路返回是安全的,换别的走法反而可能出问题)。
        规划失败即停并报错 —— 没有可安全降级的备选路径。
        流水线侧同款走法: flow.ArmLoop._pick_retreat(相位 pick_retreat)。
        吸完上抬过(lift_mm>0)时来路的袋面档位已换成抬起点
        (lift_replaces_bag_level): 回程从抬起点直接去下一档,不回降袋面。"""
        path = list(reversed(self._path))
        n_all = len(path) + 1
        done = 0
        for i, (pos, rpy) in enumerate(path, 1):
            now = self._end_pose()
            if self._same_pose(now, pos, rpy):
                continue               # 已在该目标(通常是刚走完的最后一段)
            done += 1
            self._run_seg(f"return-{done}", pos, rpy,
                          94 + int(3 * i / n_all))
        now = self._end_pose()
        if not self._same_pose(now, start_pos, start_rpy):
            done += 1
            self._run_seg(f"return-{done}", list(start_pos), list(start_rpy),
                          97)
        self._say(f"原路返回完成: {done} 段(下探 {len(path)} 段的逆序)")

    def _same_pose(self, now, pos, rpy, tol_m=0.0015, rpy_tol_deg=1.0) -> bool:
        """见模块级 same_pose(与流水线 _pick_retreat 共用一份实现)。"""
        return same_pose(now, pos, rpy, tol_m, rpy_tol_deg)

    def _settle_to_scan(self, end_pos, end_rpy):
        """返回终点 ≈ 扫描位时,把关节位形收拢到示教位形: 逆解枝一致时
        只是亚度级微动;位形偏离 > SETTLE_MAX_DQ_DEG 说明途中换过解枝,
        不做关节回放(那会是一次大关节扫掠),只告警。终点不在扫描位
        (如 use_last_scan 从别处出发)则不动。"""
        cfg = self.cfg
        sp = cfg.get("scan_pose") or {}
        ep, tgt = sp.get("end_pose") or {}, sp.get("joints_deg")
        if not (ep.get("position") and ep.get("orientation") and tgt):
            return
        sp_pos = [float(v) for v in ep["position"]]
        sp_rpy = quat_to_rpy_deg(ep["orientation"])
        # 终点是否"在扫描位": 扫描位回放到位本身有几毫米/零点几度误差,
        # 这里用宽松容差(真正的收拢与否由下面的关节位形差决定)
        if not self._same_pose({"position": list(end_pos),
                                "orientation": rpy_to_quat(end_rpy)},
                               sp_pos, sp_rpy, tol_m=0.020, rpy_tol_deg=5.0):
            self._say("返回终点不在扫描位,不收拢关节位形")
            return
        cur = self._q_deg()
        if len(cur) != len(tgt):
            return
        err = max(abs(a - b) for a, b in zip(cur, tgt))
        if err <= SETTLE_MAX_DQ_DEG:
            self._replay_joints([float(v) for v in tgt], "return-settle", 98)
        else:
            self._say(f"⚠ 末端已在扫描位,但关节位形偏离 {err:.0f}°"
                      f"(途中换了解枝),不做关节回放;下次扫描回放会是"
                      "大关节运动,留意臂周围")
        self._sleep(cfg["settle_s"])

    # ------------------------------------------------------------- 主流程
    def _emit_intervention(self, row: dict, aim, reason: str) -> dict | None:
        """实跑不可达时发出需要人工干预信号(干跑只预览不触发全局告警)。"""
        if self.dry_run:
            return None
        cb = getattr(self, "on_intervention", None) or intervention.HUB.emit
        sig = cb(code="bag_unreachable", source="pick", arm=self.arm,
                 bag=row, aim_m=aim, reason=reason)
        self.intervention = sig
        self._say(f"🚨 已发出人工干预信号 #{sig.get('id', '?')}: "
                  f"{sig.get('message', reason)}")
        return sig

    def run(self):
        try:
            self._run_inner()
        except _Abort:
            self.phase = "aborted"
            self._say("⛔ 已在段边界停止(软停),臂停在当前位")
        except PickUnreachableError as e:
            self.phase = "failed"
            self.error = str(e)
            if e.signal is not None:
                self.intervention = e.signal
            self._say(f"🚨 {e}")
        except (RobotError, DepthError, ValueError, FileNotFoundError) as e:
            self.phase = "failed"
            self.error = str(e)
            self._say(f"✗ 失败: {e}(臂停在当前位,人工接管)")
        except Exception as e:                        # noqa: BLE001
            self.phase = "failed"
            self.error = f"{type(e).__name__}: {e}"
            self._say(f"✗ 异常: {self.error}")
        finally:
            self._done = True

    def _run_inner(self):
        cfg = self.cfg
        press_mm = cfg["press_mm"] if self.press_mm is None else \
            max(0.0, min(float(self.press_mm), cfg["max_press_mm"]))
        hold_s = cfg["hold_s"] if self.hold_s is None else float(self.hold_s)
        hover = cfg["hover_mm"] / 1000.0
        res = np.array(cfg.get("residual_mm", [0, 0, 0]), float) / 1000.0

        # ---- 独立安全返回(不带吸取: 臂停在袋位/中途时一键撤回) ----
        # 没有本次下探的来路记录 → 走"当前位 → 扫描位"一段笛卡尔直线
        # (与 direct 下探同一条线族的反向)。臂不在袋位时这条路没人验证
        # 过,日志明示,由操作者低速观察。
        if self.return_only:
            sp = cfg.get("scan_pose") or {}
            ep = sp.get("end_pose") or {}
            if not (ep.get("position") and ep.get("orientation")):
                raise ValueError("未示教扫描位(或缺末端位姿),无法返回"
                                 " —— 先『存当前为扫描位』")
            self._set_phase("return", 10)
            self._path = []
            pos = [float(v) for v in ep["position"]]
            rpy = quat_to_rpy_deg(ep["orientation"])
            here = self._end_pose()["position"]
            dist = math.sqrt(sum((a - b) ** 2 for a, b in zip(here, pos)))
            self._say(f"安全返回: 当前位 → 扫描位 一段笛卡尔直线 "
                      f"{dist * 1000:.0f}mm(非原路退回: 本次无下探记录,"
                      "臂若不在袋位请低速观察)")
            self._run_seg("return-1", pos, rpy, 93)
            self._settle_to_scan(pos, rpy)
            self._set_phase("done", 100)
            self.result = {
                "returned": True,
                "final_pos_m": [round(float(v), 4)
                                for v in self._end_pose()["position"]],
                "duration_s": round(time.time() - self.started_at, 1),
            }
            self._say(f"✓ 已回到扫描位(总耗时 {self.result['duration_s']}s)")
            return

        # ---- ① preflight ----
        self._set_phase("preflight", 5)
        scan_pose = cfg.get("scan_pose")
        rows = None
        if self.use_last_scan:
            last = pick_store.load_last_scan()
            if last and last.get("rows"):
                rows = last["rows"]
                self._say(f"使用上次扫描({len(rows)} 袋, "
                          f"{last.get('saved_at')})")
            else:
                self._say("无可用 last_scan,改走现场扫描")
        if rows is None and not scan_pose:
            raise ValueError("未示教扫描位 —— 请先手动移到货架全景视角,"
                             "『存当前为扫描位』后重试")
        align = cfg.get("align")
        if not self.dry_run and not align:
            self._say("⚠ 未做对准校正: 首跑悬停可能偏,到位后请人工微调"
                      "并『校正吸取位』")
        self._check_abort()

        # ---- ② 回放扫描位(干跑不动臂) ----
        if rows is None and not self.dry_run:
            self._set_phase("replay", 15)
            self._say(f"回放扫描位({len(scan_pose['joints_deg'])} 关节)")
            self.robot.move_robotarm_traj(
                self.arm, [scan_pose["joints_deg"]], 1,
                cfg["move_timeout_s"], speed_store.get_speed(self.arm))
            self._sleep(cfg["settle_s"])

        # ---- ③ 扫描 ----
        if rows is None:
            self._set_phase("scan", 30)
            out = scan_once(self.robot, self.provider, cfg,
                            replay=False, say=self._say)
            rows = out["rows"]

        # ---- ③+ 悬停位回放(纯关节,不过 IK) ----
        # 扫描位求视野、悬停位求吸取几何;料仓在工作空间边缘时二者不可
        # 兼得(2026-11-09: 扫描位→袋的笛卡尔 IK 解分支翻转 90°,被 45°
        # 跳解护栏拒)。悬停位示教于袋上方·与吸取同解枝,扫描后先关节
        # 回放到此(示教者手动走过的路,无跳解),再从这里小行程下探。
        hover_pose = cfg.get("hover_pose")
        if hover_pose:
            if self.dry_run:
                self._say("干跑: 跳过悬停位关节回放")
            else:
                self._say(f"悬停位 {hover_pose.get('created', '?')} 示教")
                self._replay_joints(
                    [float(v) for v in hover_pose["joints_deg"]],
                    "hover", 35)
                self._sleep(cfg["settle_s"])
        for r in rows[:12]:
            self._say(f"{_bag_tag(r)} {r['cls']} "
                      f"conf={r['conf']:.2f} z={r['z_mm']:.0f}mm "
                      f"p=[{r['p_base'][0]:.3f},{r['p_base'][1]:.3f},"
                      f"{r['p_base'][2]:.3f}]m")

        # ---- ④ 选袋 + 残差 ----
        self._set_phase("select", 40)
        row = next((r for r in rows if r.get("order") == self.bag_index),
                   None) if self.bag_index else rows[0]
        if row is None:
            raise ValueError(f"找不到 #{self.bag_index}(共 {len(rows)} 袋)")
        if row.get("reachable") is False:
            self._say(f"⚠ {_bag_tag(row)} 扫描后预检不可达: "
                      f"{row.get('precheck_note', '')}(仍会尝试规划,"
                      "失败即原地停并告警)")
        res_all = res + per_bag_residual(cfg, row)
        aim_xy = np.array(row["p_base"][:2]) + res_all[:2]
        aim_z = row["p_base"][2] + hover + res_all[2]
        aim = [float(aim_xy[0]), float(aim_xy[1]), float(aim_z)]
        self._say(f"目标 {_bag_tag(row)} "
                  f"aim=[{aim[0]:.3f},{aim[1]:.3f},{aim[2]:.3f}]m "
                  f"残差={np.round(res_all * 1000, 1).tolist()}mm")

        # ---- ⑤ 护栏 ----
        self._set_phase("guards", 45)
        cur = self._end_pose()
        horiz = float(np.linalg.norm(aim_xy - np.array(cur["position"][:2])))
        if horiz > cfg["max_horiz_m"]:
            why = (f"水平行程 {horiz * 1000:.0f}mm 超上限 "
                   f"{cfg['max_horiz_m'] * 1000:.0f}mm")
            sig = self._emit_intervention(row, aim, why)
            raise PickUnreachableError(row, aim=aim, reason=why, signal=sig)
        if align:
            dz = abs(aim_z - float(align["z_ref_m"]))
            if dz > cfg["max_dz_m"]:
                why = (f"深度基准差 {dz * 1000:.0f}mm 超上限 "
                       f"{cfg['max_dz_m'] * 1000:.0f}mm(台面高度变了?重新校正)")
                sig = self._emit_intervention(row, aim, why)
                raise PickUnreachableError(row, aim=aim, reason=why, signal=sig)
        top_z = max(r["p_base"][2] for r in rows)
        cruise_z = max(top_z + cfg["cruise_clearance_mm"] / 1000.0,
                       cur["position"][2])
        self._say(f"路径模式={cfg.get('motion_mode')}|水平行程 "
                  f"{horiz * 1000:.0f}mm|{'干跑' if self.dry_run else '实跑'}")

        # ---- ⑥ 运动 ----
        align_rpy = list(align["rpy_deg"]) if align else None
        self._path = []          # 从这里起记录实跑走过的段(供原路返回)

        cur_rpy = quat_to_rpy_deg(cur["orientation"])
        tgt_rpy = align_rpy or cur_rpy

        def _corridor():
            """分段走廊:升→转→水平(越顶/层内)→降。"""
            self._run_seg("lift", [cur["position"][0], cur["position"][1],
                                   cruise_z], cur_rpy, 50)
            if align_rpy and max(abs(a - b) for a, b in
                                 zip(align_rpy, cur_rpy)) > 2.0:
                pos_now = self._end_pose()["position"]
                self._run_seg("rotate", pos_now, align_rpy, 58)
            try:
                self._run_seg("horizontal", [aim_xy[0], aim_xy[1], cruise_z],
                              tgt_rpy, 66)
            except _PlanFail as e:
                layer_z = row["p_base"][2] + hover
                self._say(f"越顶平移规划不可达({e});退层内走廊 "
                          f"z={layer_z:.3f}m")
                self._run_seg("horizontal", [aim_xy[0], aim_xy[1], layer_z],
                              tgt_rpy, 70)
            self._run_seg("descend", [aim_xy[0], aim_xy[1], aim_z],
                          tgt_rpy, 80)

        ret_end = None           # 走过渡点时 = 过渡点位姿(返回终点)
        if cfg.get("motion_mode") == "direct":
            # 一段直达: 扫描位→袋心 aim 单段直线,姿态同步转到示教对准姿态。
            # 2026-12-04: 规划不可达时禁止退回分段走廊(整箱布局下走廊横掠
            # 有碰撞风险),发出人工干预信号并原地停。
            # 2026-12-11 过渡点(avoid_gate): 先到示教的过渡点,再从过渡点
            # 一段直线去袋心 —— A1/扫描位到深袋的斜线会擦筐底/下层袋。
            # 只对"画面靠下那排"生效(上面行直接去袋心,不绕);走过渡点的
            # 吸完只退回过渡点就停,不再回吸取位(用户 2026-12-11 要求)。
            av = (self.cfg.get("avoid_pose") or {}) if self.cfg.get("avoid_gate") else {}
            av_ep = av.get("end_pose") or {}
            use_gate = bool(av_ep.get("position") and av_ep.get("orientation"))
            if use_gate:
                use_gate, why = row_is_lower(rows, row)
                self._say(f"过渡点判定: {why} → "
                          f"{'走过渡点' if use_gate else '上面行,直接去袋心'}")
            if use_gate:
                av_pos = [float(v) for v in av_ep["position"]]
                av_rpy = quat_to_rpy_deg(av_ep["orientation"])
                d_av = math.hypot(av_pos[0] - cur["position"][0],
                                  av_pos[1] - cur["position"][1])
                self._say(f"direct: 当前位→过渡点→aim 两段直线"
                          f"(过渡点 {av.get('created', '?')} 示教,"
                          f"当前位→过渡点 {d_av * 1000:.0f}mm)")
                try:
                    self._run_seg("direct", av_pos, av_rpy, 70)   # 记来路由 _run_seg 做
                    dist = math.hypot(math.hypot(aim_xy[0] - av_pos[0],
                                                 aim_xy[1] - av_pos[1]),
                                      aim_z - av_pos[2])
                    self._say(f"direct: 过渡点→aim {dist * 1000:.0f}mm")
                    self._run_seg("direct", aim, tgt_rpy, 80)
                except _PlanFail as e:
                    sig = self._emit_intervention(row, aim, str(e))
                    raise PickUnreachableError(
                        row, aim=aim, reason=str(e), signal=sig) from e
                # 走过渡点的: 返回终点 = 过渡点(不再回吸取位)
                ret_end = (av_pos, av_rpy)
            else:
                dist = math.hypot(math.hypot(aim_xy[0] - cur["position"][0],
                                             aim_xy[1] - cur["position"][1]),
                                  aim_z - cur["position"][2])
                self._say(f"direct: 当前位→aim 一段直线 {dist * 1000:.0f}mm"
                          "(不可达则停并告警,不退回分段走廊)")
                try:
                    self._run_seg("direct", aim, tgt_rpy, 80)
                except _PlanFail as e:
                    sig = self._emit_intervention(row, aim, str(e))
                    raise PickUnreachableError(
                        row, aim=aim, reason=str(e), signal=sig) from e
        else:
            _corridor()

        # ---- ⑦ 下压(可选) ----
        # 下压沿工具系 Z+(吸嘴轴向;2026-10-20 用户实测正确方向。吸嘴沿法兰
        # Z+ 伸出约 92mm——对准残差 y=+92mm 即其长度,示教姿态下 Z+ ≈ 基座
        # -Y 水平指向袋面,descend 末吸口已贴袋面,下压=沿 Z+ 推入袋内)。
        if press_mm > 0:
            prpy = align_rpy or cur_rpy
            dvec = rpy_deg_to_R(*prpy) @ np.array(
                [0.0, 0.0, press_mm / 1000.0])
            if self.dry_run:
                self._say(f"press(干跑): 沿工具Z+ {press_mm:.1f}mm → 基座Δ"
                          f"[{dvec[0]*1000:.1f},{dvec[1]*1000:.1f},"
                          f"{dvec[2]*1000:.1f}]mm")
            else:
                self._run_seg("press", [aim_xy[0] + dvec[0],
                                        aim_xy[1] + dvec[1],
                                        aim_z + dvec[2]], prpy, 90)

        # ---- ⑧ 保持(外部接真空窗口) ----
        if not self.dry_run:
            self._set_phase("hold", 92)
            vac = cfg.get("vacuum") or {}
            if vac.get("mode") == "gripper":
                side = "left" if self.arm == "armleft" else "right"
                try:
                    self.robot.set_gripper(
                        side, float(vac.get("gripper_position", 0)),
                        int(vac.get("gripper_velocity", 500)))
                    self._say("已联动夹爪")
                except RobotError as e:
                    self._say(f"夹爪联动失败(继续): {e}")
            self._say(f"到位保持 {hold_s}s —— 需要真空请现在接")
            self._sleep(hold_s)

        # ---- ⑧+ 吸完上抬(可选, lift_mm>0): 下压的反方向(2026-12-04) ----
        # 沿工具 Z−(吸嘴轴向上)从当前位抬起 lift_mm,姿态不变。抬起后袋面高度
        # 的来路档位作废(lift_replaces_bag_level),回程从抬起点出发、不回降袋面。
        lift_mm = max(0.0, min(float(cfg.get("lift_mm") or 0.0), LIFT_MAX_MM))
        if lift_mm > 0:
            if self.dry_run:
                # 干跑时臂没下探,"从当前位抬"没有意义,只报参数(同下压)
                self._say(f"lift_off(干跑): 吸完沿工具Z−(下压反方向)上抬 "
                          f"{lift_mm:.1f}mm(实跑时从袋位抬)")
            else:
                lp, lr = lift_target(self._end_pose(), lift_mm)
                self._run_seg("lift_off", lp, lr, 93)
                lift_replaces_bag_level(self._path, lp, lr,
                                        pressed=press_mm > 0)

        # ---- ⑧+ 安全返回(吸完沿下探来路原路笛卡尔退回扫描位) ----
        returned = False
        if self.dry_run:
            self._say("干跑: 跳过安全返回(未实走,无来路)")
        elif cfg.get("return_mode") == "safe":
            self._set_phase("return", 94)
            if ret_end is not None:
                # 走过渡点的: 退回过渡点就停,不再回吸取位(用户 2026-12-11)
                self._say("原路退回终点 = 过渡点(不再回吸取位)")
                self._return_safe(ret_end[0], ret_end[1])
            else:
                self._return_safe(cur["position"], cur_rpy)   # 下探前位姿
                self._settle_to_scan(cur["position"], cur_rpy)
            returned = True

        # ---- ⑨ 完成 ----
        self._set_phase("done", 100)
        final = self._end_pose()["position"]
        self.result = {
            "bag": {k: row[k] for k in ("order", "layer", "slot", "label",
                                        "cls", "conf", "z_mm", "p_base")
                    if k in row},
            "aim_m": [round(float(v), 4) for v in
                      (aim_xy[0], aim_xy[1], aim_z)],
            "final_pos_m": [round(float(v), 4) for v in final],
            "dry_run": self.dry_run, "press_mm": press_mm,
            "returned": returned,
            "duration_s": round(time.time() - self.started_at, 1),
        }
        self._say(f"✓ 完成({'干跑' if self.dry_run else '到位'},目标 "
                  f"{_bag_tag(row)},总耗时 {self.result['duration_s']}s)")

    # ------------------------------------------------------------- 状态
    def status(self) -> dict:
        return {
            "running": not self._done,
            "phase": self.phase, "pct": self.pct,
            "log": list(self.log)[-60:],
            "error": self.error, "result": self.result,
            "intervention": getattr(self, "intervention", None),
        }


# ===========================================================================
# 对准校正(app.py 的 teach/align 端点调用)
# ===========================================================================
def compute_align_residual(cfg: dict, bag_order: int,
                           aligned_pos: list) -> dict:
    """人工微调到正确吸附点后,算全局残差与对准姿态基准。

    aligned_pos: 微调后的法兰位姿 position(上报系,米)。
    残差 = 对准点 − (袋 p_base + [0,0,hover]),同时吸收吸嘴-法兰 z 差、
    手眼 t 误差、镜头漂移等一切恒定项(扫描位固定时成立)。
    """
    last = pick_store.load_last_scan()
    if not last or not last.get("rows"):
        raise ValueError("没有最近扫描结果 —— 先扫描一次再校正")
    row = next((r for r in last["rows"]
                if r.get("order") == bag_order), None)
    if row is None:
        raise ValueError(f"上次扫描里没有 #{bag_order}")
    hover = cfg["hover_mm"] / 1000.0
    bag = np.array(row["p_base"], float)
    aligned = np.array(aligned_pos, float)
    res = aligned - (bag + np.array([0.0, 0.0, hover]))
    res_mm = [round(float(v) * 1000, 2) for v in res]
    return {"residual_mm": res_mm,
            "z_ref_m": round(float(aligned[2]), 4),
            "bag_order": bag_order,
            "note": f"袋#{bag_order} 袋心={np.round(bag, 3).tolist()}m "
                    f"对准法兰={np.round(aligned, 3).tolist()}m"}
