#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""底盘流水线协作 —— 配置/路线/姿态持久化(2026-12-01)。

目录 tour_data/(与 webapp 同级,整目录可拷):
  tour_config.json
    stations  路线(按顺序逐站): [{name, x, y, yaw|null, turn, work, source}]
                work   到站后是否跑流水线(0 号点这类"只停靠"的站 = False)
                turn   到点是否转到 yaw 朝向(yaw 为 None 时无效)
                source "poi" = 来自底盘星标(启动时按名字刷新坐标)
                       "pose" = 当前位姿/手填,坐标原样使用
    poses     两套共用姿态(所有站点同一套):
                arrive 到位姿态 = 到站后、流水线开工前
                leave  离开姿态 = 流水线完成后、行驶前(启动时两臂不在位会先摆一次)
                各含 armleft / armright: {joints_deg[7], end_pose, created} | null
    settings  圈数 / 每站流水线轮次 / 双臂顺序 / 导航 / 到位容差 / 姿态容差

写入口两类语义:
  update_config() / set_pose()  严格 —— 接口提交的补丁逐键校验,非法抛 ValueError
  load_config()                 宽容 —— 盘上文件损坏/越界的项丢弃回默认,不抛

纯 stdlib,不 import app.py —— 离线测试 tests/test_tour.py 直接 import。
"""
from __future__ import annotations

import copy
import json
import math
import os
import tempfile
import threading
import time
from pathlib import Path

TOUR_DIR = Path(__file__).resolve().parent / "tour_data"
CONFIG_PATH = TOUR_DIR / "tour_config.json"

ARMS = ("armleft", "armright")
ARM_CN = {"armleft": "左臂", "armright": "右臂"}
WHICHES = ("arrive", "leave")
WHICH_CN = {"arrive": "到位姿态", "leave": "离开姿态"}
ARM_ORDERS = ("both", "left_first", "right_first")
SOURCES = ("poi", "pose")
MAX_STATIONS = 100

DEFAULTS: dict = {
    "stations": [],
    "poses": {"arrive": {"armleft": None, "armright": None},
              "leave": {"armleft": None, "armright": None}},
    "settings": {
        "rounds": 1,              # 圈数(0 = 无限循环)
        "flow_rounds": 1,         # 每站流水线跑几轮(0 = 只到位不跑流水线,所有站只停靠)
        "arm_order": "both",      # both 同时 / left_first 先左后右 / right_first
        "nav_mode": 0,            # 0 自动规划 / 1 沿轨停等 / 2 沿轨绕行 / 3 沿轨+忽略动障
        "speed_ratio": 1.0,       # 导航速度比例 0.1~1
        "slowdown": False,        # 到点减速:离站 slow_dist 内把全局速度压到 slow_speed
        "slow_dist": 0.5,         # 开始减速的离站距离(米)
        "slow_speed": 0.2,        # 末段速度(m/s)
        "leg_timeout_s": 300,     # 单段行驶超时
        "arrive_tol_m": 0.05,     # 到位位置容差(米)
        "arrive_tol_deg": 5.0,    # 到位朝向容差(要求转向的站)
        "arrive_retries": 1,      # 到位偏差时自动重新前往的次数
        "pose_tol_deg": 1.5,      # 姿态到位判据(最大关节差)
        "pose_timeout_s": 60,     # 单臂摆姿态超时
        "reloc_station": "",      # 到站自动重定位的站名(空=不启用);行驶完先纠偏再做到位校验
        "reloc_half_m": 2.0,      # 可信区域半边长(米),以该站坐标为中心;0=全图
        "reloc_timeout_s": 20,    # 重定位超时(秒):底盘做不成时会一直挂着,到时由 webapp 取消
    },
}

# settings 数值项: (下限, 上限, 是否整数)
_SPEC = {
    "rounds": (0, 999, True),
    "flow_rounds": (0, 99, True),
    "nav_mode": (0, 3, True),
    "speed_ratio": (0.1, 1.0, False),
    "slow_dist": (0.05, 3.0, False),
    "slow_speed": (0.05, 1.0, False),
    "leg_timeout_s": (10, 3600, True),
    "arrive_tol_m": (0.01, 0.5, False),
    "arrive_tol_deg": (0.5, 90.0, False),
    "arrive_retries": (0, 3, True),
    "pose_tol_deg": (0.3, 10.0, False),
    "pose_timeout_s": (5, 300, True),
    "reloc_half_m": (0.0, 10.0, False),
    "reloc_timeout_s": (5, 120, True),
}

_LOCK = threading.Lock()


# ---------------------------------------------------------------- 校验(严格)
def _num(v, lo: float, hi: float, name: str, integer: bool = False):
    if isinstance(v, bool) or not isinstance(v, (int, float)):
        raise ValueError(f"{name} 须为数字")
    if not math.isfinite(v):
        raise ValueError(f"{name} 不能为 NaN/Inf")
    if integer:
        if int(v) != v:
            raise ValueError(f"{name} 须为整数")
        v = int(v)
    if not lo <= v <= hi:
        raise ValueError(f"{name} 须在 {lo:g}~{hi:g} 之间")
    return v


def _bool(v, name: str) -> bool:
    if not isinstance(v, bool):
        raise ValueError(f"{name} 须为 true/false")
    return v


def _enum(v, allowed: tuple, name: str) -> str:
    if v not in allowed:
        raise ValueError(f"{name} 只能是 {'/'.join(allowed)}")
    return v


def _station_from(s, i: int) -> dict:
    """单站严格校验;非法抛 ValueError(i = 序号,报错用)。"""
    if not isinstance(s, dict):
        raise ValueError(f"第 {i + 1} 站不是对象")
    name = str(s.get("name") or "").strip()
    if not name:
        raise ValueError(f"第 {i + 1} 站缺 name")
    if len(name) > 32:
        raise ValueError(f"第 {i + 1} 站 name 过长(≤32)")

    def f(k: str, optional: bool = False):
        v = s.get(k)
        if optional and v is None:
            return None
        if (isinstance(v, bool) or not isinstance(v, (int, float))
                or not math.isfinite(v)):
            raise ValueError(f"第 {i + 1} 站「{name}」的 {k} 须为有限数字")
        return float(v)

    return {"name": name, "x": f("x"), "y": f("y"), "yaw": f("yaw", True),
            "turn": _bool(s.get("turn", True), f"第 {i + 1} 站 turn"),
            "work": _bool(s.get("work", True), f"第 {i + 1} 站 work"),
            "source": _enum(s.get("source", "pose"), SOURCES,
                            f"第 {i + 1} 站 source")}


def clean_settings(raw, base: dict | None = None) -> dict:
    """settings 严格校验(未知键报错);base = 只改传入的键、其余沿用 base。"""
    if not isinstance(raw, dict):
        raise ValueError("settings 须为对象")
    out = dict(DEFAULTS["settings"] if base is None else base)
    for k, v in raw.items():
        if k == "arm_order":
            out[k] = _enum(v, ARM_ORDERS, "arm_order")
        elif k == "slowdown":
            out[k] = _bool(v, "slowdown")
        elif k == "reloc_station":                 # 站名:字符串,空=不启用(须是路线里的站)
            if not isinstance(v, str):
                raise ValueError("reloc_station 须为字符串(站名),空=不启用")
            out[k] = v.strip()[:32]
        elif k in _SPEC:
            lo, hi, integer = _SPEC[k]
            out[k] = _num(v, lo, hi, k, integer)
        else:
            raise ValueError(f"未知设置项: {k}")
    return out


def pose_ok(p) -> bool:
    """姿态可用 = joints_deg 是 7 个有限数字。"""
    try:
        q = p["joints_deg"]
        return (isinstance(q, (list, tuple)) and len(q) == 7
                and all(isinstance(v, (int, float)) and not isinstance(v, bool)
                        and math.isfinite(v) for v in q))
    except (TypeError, KeyError, AttributeError):
        return False


def make_pose(joints_deg, end_pose=None, created: str | None = None) -> dict:
    return {"joints_deg": [round(float(v), 4) for v in joints_deg],
            "end_pose": (copy.deepcopy(end_pose)
                         if isinstance(end_pose, dict) else None),
            "created": created or time.strftime("%Y-%m-%d %H:%M:%S")}


def _pose_from(p, name: str):
    if p is None:
        return None
    if not isinstance(p, dict) or not pose_ok(p):
        raise ValueError(f"{name} 的 joints_deg 须为 7 个数字")
    return make_pose(p["joints_deg"], p.get("end_pose"), p.get("created"))


def which_arm(which, arm) -> tuple:
    """归一化 (which, arm);非法抛 ValueError。"""
    w = str(which or "").strip().lower()
    if w in ("到位", "到位姿态"):
        w = "arrive"
    if w in ("离开", "离开姿态", "depart"):
        w = "leave"
    if w not in WHICHES:
        raise ValueError(f"which 只能是 arrive/leave(收到 {which!r})")
    a = str(arm or "").strip().lower()
    a = {"左臂": "armleft", "left": "armleft",
         "右臂": "armright", "right": "armright"}.get(a, a)
    if a not in ARMS:
        raise ValueError(f"arm 只能是 armleft/armright(收到 {arm!r})")
    return w, a


# ---------------------------------------------------------------- 读写
def _load() -> dict:
    """读盘 + 宽容合并(盘上坏项丢弃回默认)。调用方持 _LOCK。"""
    cfg = copy.deepcopy(DEFAULTS)
    if not CONFIG_PATH.is_file():
        return cfg
    try:
        data = json.loads(CONFIG_PATH.read_text(encoding="utf-8"))
    except Exception:                                      # noqa: BLE001
        return cfg                                         # 损坏则回默认
    if not isinstance(data, dict):
        return cfg
    raw = data.get("stations")
    for s in (raw if isinstance(raw, list) else []):
        try:
            cfg["stations"].append(_station_from(s, len(cfg["stations"])))
        except ValueError:
            continue
        if len(cfg["stations"]) >= MAX_STATIONS:
            break
    poses = data.get("poses")
    for w in WHICHES:
        pw = poses.get(w) if isinstance(poses, dict) else None
        for a in ARMS:
            try:
                p = _pose_from(pw.get(a) if isinstance(pw, dict) else None,
                               f"{WHICH_CN[w]}·{ARM_CN[a]}")
            except ValueError:
                p = None
            if p:
                cfg["poses"][w][a] = p
    st = data.get("settings")
    if isinstance(st, dict):
        for k, v in st.items():
            try:
                cfg["settings"].update(clean_settings({k: v},
                                                      base=cfg["settings"]))
            except ValueError:
                continue
    return cfg


def _save(cfg: dict) -> None:
    TOUR_DIR.mkdir(parents=True, exist_ok=True)
    fd, tmp = tempfile.mkstemp(dir=str(TOUR_DIR), suffix=".tmp")
    try:
        with os.fdopen(fd, "w", encoding="utf-8") as f:
            json.dump(cfg, f, ensure_ascii=False, indent=2)
        os.replace(tmp, CONFIG_PATH)
    except Exception:                                      # noqa: BLE001
        try:
            os.unlink(tmp)
        except OSError:
            pass
        raise


def load_config() -> dict:
    with _LOCK:
        return _load()


def update_config(patch) -> dict:
    """合并补丁 {stations?, poses?, settings?} 并持久化,返回完整配置。
    逐键严格校验,非法抛 ValueError(接口转 400);任何一项非法则整包不落盘。"""
    if not isinstance(patch, dict):
        raise ValueError("请求体须为对象")
    unknown = [k for k in patch if k not in ("stations", "poses", "settings")]
    if unknown:
        raise ValueError(f"未知字段: {', '.join(sorted(map(str, unknown)))}")
    with _LOCK:
        cfg = _load()
        if "stations" in patch:
            raw = patch["stations"]
            if not isinstance(raw, list):
                raise ValueError("stations 须为数组")
            if len(raw) > MAX_STATIONS:
                raise ValueError(f"路线最多 {MAX_STATIONS} 站")
            cfg["stations"] = [_station_from(s, i) for i, s in enumerate(raw)]
        if "poses" in patch:
            pp = patch["poses"]
            if not isinstance(pp, dict):
                raise ValueError("poses 须为对象")
            for w, arms in pp.items():
                w = str(w)
                if w not in WHICHES:
                    raise ValueError(f"poses 只含 {'/'.join(WHICHES)}(收到 {w!r})")
                if not isinstance(arms, dict):
                    raise ValueError(f"poses.{w} 须为对象")
                for a, p in arms.items():
                    a = str(a)
                    if a not in ARMS:
                        raise ValueError(f"poses.{w} 只含 {'/'.join(ARMS)}(收到 {a!r})")
                    cfg["poses"][w][a] = _pose_from(
                        p, f"{WHICH_CN[w]}·{ARM_CN[a]}")
        if "settings" in patch:
            cfg["settings"] = clean_settings(patch["settings"],
                                             base=cfg["settings"])
        _save(cfg)
        return copy.deepcopy(cfg)


def set_pose(which, arm, pose) -> dict:
    """记录/清除一个姿态(pose=None 清除),返回更新后的 poses 节。"""
    w, a = which_arm(which, arm)
    p = _pose_from(pose, f"{WHICH_CN[w]}·{ARM_CN[a]}")
    with _LOCK:
        cfg = _load()
        cfg["poses"][w][a] = p
        _save(cfg)
        return copy.deepcopy(cfg["poses"])


def get_pose(cfg: dict, which: str, arm: str):
    return ((cfg.get("poses") or {}).get(which) or {}).get(arm)


def refresh_poi_coords(stations, pois) -> tuple:
    """source=="poi" 的站按星标名刷新坐标(星标在 RoboStudio 里被拖动/改朝向后
    仍按最新数据走)。返回 (新列表, 提示列表);查不到的站保留原坐标并提示。"""
    out = copy.deepcopy(list(stations or []))
    notes: list = []
    by: dict = {}
    for p in pois or []:
        if not isinstance(p, dict) or not isinstance(p.get("pose"), dict):
            continue
        name = str(((p.get("metadata") or {}).get("display_name")) or "").strip()
        if name:
            by.setdefault(name, p["pose"])
    for i, st in enumerate(out):
        if st.get("source") != "poi":
            continue
        pose = by.get(st["name"])
        if not pose:
            notes.append(f"路线第 {i + 1} 站「{st['name']}」在底盘星标里已不存在,"
                         "沿用保存的坐标")
            continue
        try:
            x, y = float(pose["x"]), float(pose["y"])
            yaw = (float(pose["yaw"]) if pose.get("yaw") is not None else None)
        except (KeyError, TypeError, ValueError):
            notes.append(f"路线第 {i + 1} 站「{st['name']}」星标坐标不合法,"
                         "沿用保存的坐标")
            continue
        if abs(x - st["x"]) > 0.005 or abs(y - st["y"]) > 0.005:
            notes.append(f"路线第 {i + 1} 站「{st['name']}」坐标已按星标更新为 "
                         f"({x:.2f}, {y:.2f})")
        st["x"], st["y"], st["yaw"] = x, y, yaw
    return out, notes


def stop_only(settings: dict) -> bool:
    """「每站流水线轮次」= 0: 只到位不跑流水线(所有站都只停靠,双臂保持收好)。"""
    return int((settings or {}).get("flow_rounds", 1) or 0) <= 0


def readiness(cfg: dict | None = None) -> dict:
    """静态前置(不碰硬件): 缺项 missing 阻断启动,warnings 仅提示。"""
    cfg = cfg or load_config()
    missing, warnings = [], []
    just_stop = stop_only(cfg["settings"])
    if not cfg["stations"]:
        missing.append("路线为空(从星标入队,或点「恢复默认路线」)")
    if not just_stop and not any(s["work"] for s in cfg["stations"]):
        missing.append("路线里没有勾选「跑流水线」的站")
    # 离开姿态任何时候都要有(每次行驶前靠它判断臂已收好);
    # 到位姿态只有真跑流水线时才用得上 —— 只到位模式不要求
    for a in ARMS:
        if not pose_ok(cfg["poses"]["leave"][a]):
            missing.append(f"未记录{WHICH_CN['leave']}·{ARM_CN[a]}")
    if not just_stop:
        for a in ARMS:
            if not pose_ok(cfg["poses"]["arrive"][a]):
                missing.append(f"未记录{WHICH_CN['arrive']}·{ARM_CN[a]}")
    if just_stop:
        warnings.append("每站流水线轮次 = 0: 只到位不跑流水线(所有站只停靠,"
                        "双臂保持收好,各站的「跑流水线」勾选暂不起作用)")
    if cfg["settings"]["rounds"] == 0:
        warnings.append("圈数为 0 = 无限循环(需人工 ■终止)")
    return {"ok": not missing, "missing": missing, "warnings": warnings}
