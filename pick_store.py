# -*- coding: utf-8 -*-
"""一步到位(吸取)的持久化: 配置 / 手眼矩阵 / 最近一次扫描。
================================================================
目录 pick_data/(与 webapp 同级,整目录可拷):
  pick_config.json            运行参数 + 示教(扫描位/对准校正)
  handeye_result_tianlian_left.yaml   手眼标定拷贝(2026-10-20 出)
  last_scan.json              最近一次扫描结果(干跑免重新检测)

手眼约定(与 hand_in_eye/scripts/3_verify_handeye.py 一致):
  T_base_board = T_base_ee @ X @ T_cam_board
  → p_base = T_base_ee(get_end_poses, 上报系) @ T_ee_camera @ p_cam
"""
from __future__ import annotations

import json
import os
import tempfile
import time
from pathlib import Path

import numpy as np
import yaml

PICK_DIR = Path(__file__).resolve().parent / "pick_data"
CONFIG_PATH = PICK_DIR / "pick_config.json"
LAST_SCAN_PATH = PICK_DIR / "last_scan.json"
HANDEYE_PATH = PICK_DIR / "handeye_result_tianlian_left.yaml"
CALIBRATED_ROLE = "left"        # 手眼标定用的相机角色,换角色要告警

DEFAULTS: dict = {
    "arm": "armleft",
    "cam_role": "left",
    "conf": 0.5,
    "aim_mode": "bbox",          # 袋心取点方式(2026-12-12): bbox=画出来的检测框
                                 # 中心定平面位置 + 深度定高度(充气袋顶面鼓/歪,
                                 # 深度质心会跟着鼓包偏); face3d=框内袋顶面整面
                                 # 的 3D 点云质心(备选)
    "hover_mm": 6.0,             # 终点 = 袋面 + hover
    "motion_mode": "direct",     # direct=扫描位→袋心一段直线 / corridor=分段走廊
    "return_mode": "safe",       # safe=吸完沿下探来路原路返回 / none=吸完不动
    "avoid_gate": False,         # 过渡点(2026-12-11): 识别完先到一个示教点,
                                 # 再从那里直接去袋心吸取 —— A1/扫描位到深袋
                                 # 的斜线会擦筐底/下层袋,过渡点由人示教
                                 # (『📌 存当前为过渡点』),走直线、失败可挂起;
                                 # 吸完原路返回会自动先退回过渡点再回 A1
    "avoid_pose": None,          # {"joints_deg","end_pose","created"} 过渡点示教位姿
    "precheck_after_scan": True, # 扫描后逐袋 dry-IK 预检(表内标可达)
    "cruise_clearance_mm": 40.0, # 越顶走廊 = 最高袋面 + clearance
    "press_mm": 0.0,             # 到位后下压(0..10,首跑默认 0)
    "max_press_mm": 10.0,
    "lift_mm": 0.0,              # 吸完上抬: 下压的反方向(工具Z−),0=不抬
                                  # (2026-12-04;上限见 pick_flow.LIFT_MAX_MM)
    "plan_speed_cap": 35,        # 吸取笛卡尔段的计划限速%(2026-12-09):
                                  # 下探/下压/上抬/回位 连续平滑运动,插值限速取
                                  # min(全局速度, 此值)。压低它是为了不触发
                                  # fd_arm_server 的跟踪误差监控(从高速刹车时
                                  # 掐断轨迹=tracking fault): 关节峰值≈1.8×此值
                                  # (35→63°/s,实测安全带;40→72°/s 偏险)。
                                  # 值大=快但可能卡住,值小=稳但慢。只影响左臂
                                  # 吸取段,网页速度%不变。
    "hold_s": 2.0,               # 到位保持(外部接真空窗口)
    "ghost_min_z_mm": 200.0,     # 近距鬼影(检测到自家夹爪)拒收线
    "layer_mm": 25.0,            # 层高差聚类阈值(左臂基座 Y 轴)
    "bags_per_layer": 12,        # 满层袋数(固定位号 1..N,右→左)
    "max_horiz_m": 0.25,         # 水平行程上限
    "max_dz_m": 0.25,            # |袋z − 对准基准z| 上限
    "xy_res_tol_mm": 8.0,        # 段后 FK 验证容差
    "z_res_tol_mm": 5.0,
    "speed": 15,                 # 吸取全程速度%(首跑建议 8)
    "settle_s": 1.2,             # 回放扫描位后等待机身稳定
    "move_timeout_s": 60.0,
    "vacuum": {"mode": "manual",         # manual=外部触发 / gripper=联动夹爪
               "gripper_position": 0,
               "gripper_velocity": 500}, # 0 会静默不动,必须非零
    "residual_mm": [0.0, 0.0, 0.0],      # 对准校正全局残差
    "per_bag_residual_mm": {},           # {"1": [dx,dy,dz]} 分袋残差(旧 suct_adj)
    "scan_pose": None,          # {"joints_deg":[..], "end_pose":{..}, "created":}
    "hover_pose": None,         # 吸取悬停位(袋上方·与吸取同解枝):
                                # 扫描后先关节回放到此(无 IK 无跳解),再做
                                # 小行程笛卡尔下探。扫描位求视野/悬停位求
                                # 几何,料仓在工作空间边缘时二者不可兼得
                                # (2026-11-09: 扫描位→袋笛卡尔规划解分支
                                # 翻转 90° 被 45° 护栏拒)
    "align": None,              # {"rpy_deg":[..], "z_ref_m":f, "created":}
}

# 数值型参数的取值范围(POST config 时钳位)
_CLAMP = {
    "conf": (0.05, 0.9),
    "hover_mm": (0.0, 50.0),
    "cruise_clearance_mm": (10.0, 150.0),
    "press_mm": (0.0, 10.0),
    "lift_mm": (0.0, 150.0),
    "plan_speed_cap": (5, 100),
    "hold_s": (0.0, 30.0),
    "ghost_min_z_mm": (50.0, 1000.0),
    "layer_mm": (5.0, 100.0),
    "bags_per_layer": (1, 60),
    "max_horiz_m": (0.05, 0.9),  # 11-30 放宽:整箱吸取跨幅大,先测可达性(满伸展~978mm)
    "max_dz_m": (0.05, 0.5),
    "xy_res_tol_mm": (2.0, 50.0),
    "z_res_tol_mm": (2.0, 50.0),
    "speed": (1, 100),
    "settle_s": (0.0, 10.0),
    "move_timeout_s": (10.0, 300.0),
}


def load_config() -> dict:
    cfg = dict(DEFAULTS)
    if CONFIG_PATH.is_file():
        try:
            data = json.loads(CONFIG_PATH.read_text(encoding="utf-8"))
            if isinstance(data, dict):
                cfg.update(data)
        except Exception:                             # noqa: BLE001
            pass                                     # 损坏则回默认
    return cfg


def save_config(cfg: dict) -> None:
    PICK_DIR.mkdir(parents=True, exist_ok=True)
    fd, tmp = tempfile.mkstemp(dir=str(PICK_DIR), suffix=".tmp")
    try:
        with os.fdopen(fd, "w", encoding="utf-8") as f:
            json.dump(cfg, f, ensure_ascii=False, indent=2)
        os.replace(tmp, CONFIG_PATH)
    except Exception:                                 # noqa: BLE001
        try:
            os.unlink(tmp)
        except OSError:
            pass
        raise


def update_config(patch: dict) -> dict:
    """合并补丁并钳位数值;未知键抛 ValueError。返回更新后的完整配置。"""
    cfg = load_config()
    bad = [k for k in patch if k not in DEFAULTS]
    if bad:
        raise ValueError(f"未知配置项: {bad}")
    for k, v in patch.items():
        if k in _CLAMP and isinstance(v, (int, float)):
            lo, hi = _CLAMP[k]
            v = float(min(max(float(v), lo), hi))
            if k in ("speed", "bags_per_layer", "plan_speed_cap"):
                v = int(round(v))
        if k == "cam_role" and v not in ("left", "head", "right"):
            raise ValueError("cam_role 只能是 left/head/right")
        if k == "motion_mode" and v not in ("direct", "corridor"):
            raise ValueError("motion_mode 只能是 direct/corridor")
        if k == "aim_mode" and v not in ("bbox", "face3d"):
            raise ValueError("aim_mode 只能是 bbox/face3d")
        if k == "return_mode" and v not in ("none", "safe"):
            raise ValueError("return_mode 只能是 none/safe")
        if k == "precheck_after_scan":
            v = bool(v)
        if k == "avoid_gate":
            v = bool(v)
        if k == "avoid_pose" and v is not None and not isinstance(v, dict):
            raise ValueError("avoid_pose 必须是点位 dict 或 null")
        if k == "vacuum":
            v = {"mode": str(v.get("mode", "manual")),
                 "gripper_position": float(v.get("gripper_position", 0)),
                 "gripper_velocity": max(
                     500, float(v.get("gripper_velocity", 500)))}
        cfg[k] = v
    save_config(cfg)
    return cfg


def load_handeye_T() -> np.ndarray:
    """读 T_ee_camera(4x4)。缺文件/坏文件抛 FileNotFoundError/ValueError。"""
    if not HANDEYE_PATH.is_file():
        raise FileNotFoundError(f"手眼标定文件不存在: {HANDEYE_PATH}")
    data = yaml.safe_load(HANDEYE_PATH.read_text(encoding="utf-8"))
    T = np.asarray(data.get("T_ee_camera"), dtype=float)
    if T.shape != (4, 4) or not np.isfinite(T).all():
        raise ValueError("T_ee_camera 不是合法 4x4 矩阵")
    return T


def handeye_info() -> dict:
    if not HANDEYE_PATH.is_file():
        return {"ok": False, "path": str(HANDEYE_PATH)}
    try:
        data = yaml.safe_load(HANDEYE_PATH.read_text(encoding="utf-8"))
        rs = data.get("residual_stats") or {}
        return {"ok": True, "path": str(HANDEYE_PATH),
                "time": data.get("time"),
                "method": (rs.get("method_used")
                           or ",".join((data.get("methods") or {}).keys())),
                "pos_std_m": rs.get("pos_std_m"),
                "calibrated_role": CALIBRATED_ROLE}
    except Exception as e:                            # noqa: BLE001
        return {"ok": False, "error": str(e)}


def save_last_scan(payload: dict) -> None:
    PICK_DIR.mkdir(parents=True, exist_ok=True)
    payload = dict(payload)
    payload["saved_at"] = time.strftime("%Y-%m-%d %H:%M:%S")
    LAST_SCAN_PATH.write_text(
        json.dumps(payload, ensure_ascii=False, indent=2), encoding="utf-8")


def load_last_scan() -> dict | None:
    try:
        return json.loads(LAST_SCAN_PATH.read_text(encoding="utf-8"))
    except Exception:                                 # noqa: BLE001
        return None
