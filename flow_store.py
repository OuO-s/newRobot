# -*- coding: utf-8 -*-
"""双臂流水线的持久化: 配置 / 动作路点 / 对准参考 / 手眼绑定。
================================================================
目录 flow_data/(与 webapp 同级,整目录可拷):
  flow_config.json            流水线参数 + 各臂动作路点 + 对准参考
  handeye_armright.yaml       右臂手眼标定(格式同 pick_data 左臂 yaml,
                              未标定时不存在 → 右臂对准闸门不可用)

设计要点(见 doc/双臂协同上下料工作流方案_2026-10-20.md):
  - 动作 = 关节路点序列(用户在网页上"记录当前位"逐点添加,随时可改,
    改完无需动任何代码);
  - 对准参考 = 示教时码在基座系的位置 p_base(经手眼 X 换算);运行时
    重测 p_base_now,Δ = now − ref 即基座系修正量 —— 差分设计使
    marker_size 的系统比例误差在 Δ 中抵消(示教与运行同距离)。
"""
from __future__ import annotations

import json
import math
import os
import tempfile
import time
from pathlib import Path

import numpy as np
import yaml

FLOW_DIR = Path(__file__).resolve().parent / "flow_data"
# ── 多流水线方案(2026-11-09) ─────────────────────────────────────────
# 每套方案一个文件 flow_data/flows/<名称>.json(参数/路点/对准参考整套
# 独立,互不影响);flow_active.json 记当前激活方案。旧单文件
# flow_config.json 首次访问时原样播种为「流水线1」(此后不再写它,
# 留作快照)。load_config/save_config 一律读写激活方案,引擎/示教/
# 试跑端点全部自动跟随。
LEGACY_CONFIG_PATH = FLOW_DIR / "flow_config.json"
FLOWS_DIR = FLOW_DIR / "flows"
ACTIVE_MARK_PATH = FLOW_DIR / "flow_active.json"
DEFAULT_FLOW_NAME = "流水线1"
# 左臂手眼直接复用一步到位模块的标定文件;右臂是独立文件(待标定)
HANDEYE_PATHS = {
    "armleft": FLOW_DIR.parent / "pick_data" / "handeye_result_tianlian_left.yaml",
    "armright": FLOW_DIR / "handeye_armright.yaml",
}
HANDEYE_ROLE = {"armleft": "left", "armright": "right"}   # 标定绑定的相机角色

# 动作槽位: 固定骨架,用户只往里灌路点。wait 是进动作前的等待条件,
# center=动作期间持有中心共享区(双臂互斥的硬联锁)。
ACTIONS_META = {
    "armleft": {
        "A1_transfer": {"title": "A1 转移: 吸料后 → 中间件上方(末点=对准观察位)",
                        "wait": "center_free", "center": False},
        "A2_place":    {"title": "A2 放中间件: 对准后下降放料 → 放开真空 → 退出中心",
                        "wait": "fixture_empty", "center": True},
    },
    "armright": {
        "B0_pre":      {"title": "B0 预备(可选): 收回位 → 中心外预备位(不进中心)",
                        "wait": None, "center": False},
        "B1_approach": {"title": "B1 到中间件: 预备位 → 中间件上方(末点=对准观察位)",
                        "wait": "fixture_filled", "center": True},
        "B2_pick":     {"title": "B2 取料: 对准后下降取料 → 吸住 → 退出中心",
                        "wait": None, "center": True},
        "B3_transfer": {"title": "B3 转移料仓: → 料仓上方(末点=对准观察位)",
                        "wait": None, "center": False,
                        # 双仓: 前 split 点两仓共享,其后=左仓尾段(waypoints);
                        # 右仓尾段在 bins.tail(点3=料仓上方即在此分支)
                        "bin_split": 2},
        "B4_place":    {"title": "B4 放料仓: 下降放料 → 放开真空 → 收回",
                        "wait": None, "center": False, "bin_split": 0},
        # B5 附加动作(可选): B4 后、循环末前执行,空路点=整段跳过。
        # 用途不限定(退出行程/二次压合/返回预备位…),路点怎么示教就怎么走。
        "B5_extra":    {"title": "B5 附加动作(可选): B4 放料后执行,空=跳过"
                                   "(退出/压合/返回等,按示教路点回放)",
                        "wait": None, "center": False, "bin_split": 0},
    },
}

# 支持双仓尾段示教的动作(仅右臂): waypoints=共享前缀+左仓尾段,
# bins.tail=右仓尾段。B3 在点3(料仓上方)分支,B4/B5 整段分仓。
BIN_ACTIONS = ("B3_transfer", "B4_place", "B5_extra")

# B4 分层放料(2026-12-10): 料仓里第 2 摞要放在第 1 摞上方 —— 同一个仓的 B4
# 下降放料分两层: **原点位 = 高位**(左仓=waypoints,右仓=bins.tail;第 2 次起
# 走它,也是不启用时的默认行为),**bins.low[仓] = 第 1 次(低位)**(启用后该仓
# 每次到仓(每 K 轮一组)的第 1 轮走它,组内其余轮走高位的原点位)。
# 启用开关按仓:
# arms.armright.bins.two_level = {"L": bool, "R": bool}(默认都关)。
# 仅右臂 B4_place 支持;双仓投放(bins.enabled)没启用时不生效。
TWO_LEVEL_ACTION = "B4_place"

ARM_KEYS = ("armleft", "armright")

# 动作间夹爪整形插槽: 键=动作名(该动作完成后执行)/"start"(循环首步前)。
# 用户可自行开关任意插槽,不限 B2→B3。
POST_GRIP_SLOTS = {
    "armleft": {
        "start":       "循环首·吸取前",
        "A1_transfer": "A1 后·对准前",
        "A2_place":    "A2 后·循环末",
    },
    "armright": {
        "start":       "循环首·B0 前",
        "B0_pre":      "B0 后·B1 前",
        "B1_approach": "B1 后·对准前",
        "B2_pick":     "B2 后·B3 前",
        "B3_transfer": "B3 后·对准(料仓)前",
        "B4_place":    "B4 后(放料完)",
        "B5_extra":    "B5 后·循环末",
    },
}

POST_GRIP_DEFAULT = {"enabled": False, "position": 300.0,
                     "velocity": 500.0, "wait_s": 1.0}

DEFAULTS: dict = {
    "arms": {
        "armleft": {
            "cam_role": "left",
            # 跳过视觉吸取(2026-12-01): true=流水线左臂循环里 A1 到位后不检测、
            # 不吸取,直接去 A2 —— 只测 PBVS/放料位用(A2 处的"放料"只是断真空
            # 指令,令牌/机构时序不变)。按方案独立保存,默认关;老方案文件
            # 不带此键=关。
            "skip_pick": False,
            # 颠倒袋转正(2026-12-07): 扫描判出袋头朝下(头尾调了 180°)的袋,
            # A2 点1→点2 这一段里只把 J7 转 j7_deg(默认 −180°=J7 负向;J7 轴就是
            # 法兰/吸嘴轴,吸嘴位置不动),其余关节照示教走;放完回 A1 时 J7 随
            # 关节回放自己转回。按方案独立保存,默认关;老方案文件不带此键=关。
            # 只在裁剪方案生效(经典流程的 A2 是笛卡尔重锚,带不了 180° 自转)。
            "upright_fix": {"enabled": False, "j7_deg": -180.0},
            "align": {
                "enabled": True,
                "marker": {"type": "aruco", "id": 0},   # 中间件码(左臂视角)
                "marker_size_mm": 100.0,                # 实测码边,只影响绝对 Z,不影响 Δ
                "ref": None,            # 示教时记录,见 flow.py record_align_ref
            },
            "vacuum_release": {"mode": "gripper",       # 放料时真空断开方式
                               "gripper_position": 600,
                               "gripper_velocity": 500},
            # 动作间夹爪整形(通用,插槽见 POST_GRIP_SLOTS;原 b23_gripper
            # = post_grippers.B2_pick,load_config 自动迁移)
            "post_grippers": {k: dict(POST_GRIP_DEFAULT)
                              for k in POST_GRIP_SLOTS["armleft"]},
        },
        "armright": {
            "cam_role": "right",
            "align": {
                "enabled": True,
                "marker": {"type": "aruco", "id": 1},   # 中间件码(右臂视角)
                "marker_size_mm": 100.0,
                "ref": None,
            },
            # 右臂在料仓还要对一次: 第二组 marker/ref,B3 末点用
            "align2": {
                "enabled": True,
                "marker": {"type": "aruco", "id": 2},   # 料仓码
                "marker_size_mm": 100.0,
                "ref": None,
            },
            "vacuum_grab": {"mode": "gripper",          # 取料时真空建立方式
                            "gripper_position": 0,
                            "gripper_velocity": 500},
            "vacuum_release": {"mode": "gripper",
                               "gripper_position": 600,
                               "gripper_velocity": 500},
            # 动作间夹爪整形(通用,插槽见 POST_GRIP_SLOTS;原 b23_gripper
            # = post_grippers.B2_pick,load_config 自动迁移)
            "post_grippers": {k: dict(POST_GRIP_DEFAULT)
                              for k in POST_GRIP_SLOTS["armright"]},
            # 双仓投放(2026-11-17 流水线3): 右臂 B3/B4/B5 分左右仓示教,
            # 运行时按轮次交替 —— 每 rounds_per 轮切一次仓:
            # 第 1~K 轮→左仓(waypoints),第 K+1~2K 轮→右仓(bins.tail),
            # 如此往复。K=2 + 轮次填 4 即"前两轮放左仓,后两轮放右仓"。
            # only(11-21): "auto"=按 K 交替 / "L"|"R"=锁定只跑该仓
            # (示教/验证单仓用,忽略 K)。
            # two_level(12-10): B4 分层放料,按仓启用 —— 该仓第 1 次投放走
            # B4_place.bins.low[仓] 的低位点(每次到仓/每 K 轮一组的第 1 轮),
            # 其余轮走高位的原点位(=不启用
            # 时的默认行为)。老方案文件不带此键=关。
            "bins": {
                "enabled": False,
                "rounds_per": 2,    # 每仓连续投放轮数
                "only": "auto",     # auto / L / R
                "two_level": {"L": False, "R": False},
            },
        },
    },
    # 三档闸门: verify=每轮测一次,达标即过(T1,默认);off=纯回放(T0,极限节拍,
    # 靠事件兜底);startup=只在首个启用的闸门测一次,Δ 定标全臂(整机挪动
    # 场景,见 flow.py 启动PBVS);修正量超 max_corr 视为工装被撞,停机报警。
    "gate": {
        "mode": "verify",
        "tol_xy_mm": 2.0,
        "tol_z_mm": 4.0,          # 小码@0.4m 的 PnP z 抖动 ±4mm,3 会压线
        "max_corr_mm": 40.0,
        "tol_yaw_deg": 1.0,       # 画面角容差(旋转修正,2026-11-18)
        "max_corr_deg": 10.0,     # 单次旋转修正上限,超此值=码被转/姿态大变
        "rot_min_deg": 0.5,       # 启动传播旋转死区(小于不重解姿态)
        "rot_propagate": True,    # 启动定标是否连带传播码旋转(见下)
        # rot_axis(2026-12-01): 传播旋转只保留哪个基座轴的分量 —— any=完整
        # 实测 ΔR(原行为);x/y/z=只留绕该轴的转角,其余轴的读数不传播也不致
        # 停线。臂基座系 y 是上下高度轴: 绕 Y=码在水平面内转了多少(整机
        # 停歪的朝向,=画面角,最稳),绕 X/Z 是倾斜噪声。
        "rot_axis": "any",
        # ignore_y(2026-12-01,仅 startup 模式): true=启动定标只认基座系
        # x/z 的位移,y 一律当 0(不判收敛、不修、不进 Δ)。理由: ①整机停靠
        # 误差在水平面内,高度不变(y 是臂基座系的上下轴);②两臂相机从正上方
        # 看平放的码,光轴≈基座 y,y≈码到相机的距离,深度靠码在画面里的
        # 大小反推,小码远距时两次测量间整体跳 ±4mm(x/z 稳定在零点几
        # mm)—— 闸门会追着它修 3~5 步不收敛。
        "ignore_y": False,
        "iterations": 3,          # 最大修正步数(每步=测一次+修一次)
        "frames": 5,              # 每次测量取几帧中值(多帧压 PnP 抖动)
        "settle_s": 0.8,          # 到观察位后等稳定
        "reanchor_max_mm": 25.0,  # 重锚Δ超此值=参考与示教不配套,停线(0=关)
        "hold_open_s": 1.5,       # 真空断开后等物料脱附
        "hold_grab_s": 1.5,       # 真空建立等待
        # ↑ rot_propagate(2026-12-01): true=原行为(startup 模式把实测码姿态
        # 变化 ΔR 当真转角,重解全臂路点姿态;超 max_corr_deg 拒停)。false=
        # 只按实测平移量定标: 不传旋转,也不因码姿态读数拒停。小码远距时
        # 码的倾斜姿态测不准(12-01 同一块没动的码 16 次读数 0~3.7° 随机
        # 跳、离群到 22°),噪声会被当成转角下发给全部路点(跨臂共享时
        # 连对臂一起转)。整机真带角度挪动的场景才需要 true。按方案保存。
        # 启动误差跨臂共享(2026-12-01): startup 模式 + 裁剪方案的双臂整线
        # 下,右臂启动PBVS 定标出的 Δ(含码转)按两臂基座系的固定关系换算
        # (x 同号,y/z 取反,见 flow._R2L_R)后同时应用到左臂全部路点;左臂
        # 首轮 A1 前先等右臂量完,自身闸门跳过。右臂未定标或没在跑时左臂
        # 行为不变。按方案独立保存,默认关 —— 老方案文件不带此键=关。
        "share_startup": False,
        # 校准期间左臂不动(2026-12-03): startup 模式 + 裁剪方案的双臂整线下,
        # 左臂线程首轮先等右臂启动PBVS 收尾(startup_done),连裁剪机构的启动
        # 回零/降中间点一起押后 —— 左臂/机构的大动作经机体传振,会扰了右臂
        # 在观察位的测码(一次性定标,Δ 进全程)。见 flow._wait_right_cal。
        # 只等首轮一次(冷启动多等一次校准,稳态节拍不变);右臂不做启动PBVS
        # 时左臂照常立即开跑。可与 share_startup 同开。按方案独立保存,默认关。
        "left_wait_cal": False,
        # 校准期间左臂限速并行(2026-12-15): left_wait_cal 未勾选时填 1~100 =
        # 右臂启动PBVS 进行期间左臂照常动作(回 A1、扫描、吸取),但每一段下发
        # 的速度钳到 ≤ 该百分比(与顶栏全局速度取小;用户实测 30% 机身不晃);
        # 右臂校准一收尾(startup_done),下一段起自动恢复原速。裁剪升降台等
        # 校准收尾后才降(机构动作不受臂速限制,单独隔振)。吸完第①摞、去 A2
        # 放料之前才等右臂定标并沿用启动误差(share_startup 开着才真沿用,没开
        # 则 A2 照示教位放、不等);校准前吸不到(没检到袋 / 候选袋直线
        # 规划不出且臂还没动)→ 沿用后回校准好的 A1 重吸一次。只在裁剪方案的
        # 双臂整线生效。0 = 关(旧行为: 不限速;沿用仍在 A1 之前)。
        # 按方案独立保存,默认 0 —— 老方案文件不带此键=关。
        "left_cal_speed_pct": 0,
    },
    "move": {
        "speed": 15,              # 动作回放/修正移动速度%
        "move_timeout_s": 60.0,
        "joint_tol_deg": 1.5,     # 路点回放段后关节验证容差
        "xy_res_tol_mm": 8.0,     # 修正段后 FK 验证容差(同一步到位)
        "z_res_tol_mm": 5.0,
        "reanchor_min_mm": 0.5,   # 闸门后重锚平移生效阈值,小于则关节回放
        "place_xy_tol_mm": 2.5,   # 重锚放置段段后 FK 验证容差(比修正段紧)
        "place_z_tol_mm": 3.0,
    },
    "safety": {
        # 中心区串行(首次双臂联调建议开): 左臂吸取后先等中间件 EMPTY
        # 再进中心,并持锁贯穿 A1→闸门→A2 —— 消除"左臂停在中间件上方
        # 观察位等料时,右臂 B1/B2 进中心取料"的双臂同区并行窗口。
        "center_serialize": False,
    },
    # 裁剪机构(2026-11-11 流水线3): Jetson ws_control.py 推杆+升降台,
    # 替代原中间件。enabled=true 时左臂循环切到"两吸两放+两推(联动升降)"
    # 编排,中心互斥整体停用(左臂工作区=左半边,右臂=右半边,物理不重叠)。
    "cutter": {
        "enabled": False,
        "sim": False,             # true=不连真机纯模拟(写代码/演示用)
        "ws_url": "ws://172.28.31.127:8765",
        # 升降中间点圈数: 从最高点(上限位)下降到中间点的圈数,
        # 与手动台 double_control_linux.py 按键4 的 N 同义(默认 11),
        # 现场可用网页裁剪面板步进标定后填入。
        "middle_revs": 11.0,
        # 推杆速度 r/min: 随 push/cycle 指令下发(只写推杆驱动器,站1);
        # 0=不带,用 Jetson 服务端默认 1200。服务端范围 10~3000。
        "push_speed_rpm": 1000.0,
        # 升降速度 r/min(2026-11-26 网页可调): 随 lift 指令和 cycle 的 lift_speed
        # 下发(只写升降驱动器,站2); 0=不带,沿用 Jetson 服务端里的值(服务启动
        # 时写默认 300)。⚠ 实测 >300 会堵转: 调高前先用手动按钮单步试。
        # 允许 0 或 10~LIFT_SPEED_MAX。
        "lift_speed_rpm": 0.0,
        # 推杆去程丢步后的重推速度 = 推速 × 这个百分比(2026-12-09)。驱动器是开环:
        # 负载超过该转速下的力矩就丢步, "走完脉冲自然停"=没推到左限位。Jetson 先按
        # 这个速度降速重推一次(转速低力矩大), 仍不到才报故障。50=推速 2400 时重推 1200。
        "retry_speed_pct": 50,
        "push_timeout_s": 90.0,   # 推杆往返(含联动)完成超时
        "lift_timeout_s": 60.0,   # 升降单程完成超时
    },
    "stats": {"cycles": 0},       # 流水线累计循环数
}

LIFT_SPEED_MAX = 600.0        # 升降速度上限(防手滑; Jetson 端 cycle.lift_speed 同限)
LIFT_SPEED_STALL = 300.0      # 实测超过这个值升降会堵转 —— 只提醒不拦
RETRY_PCT_MIN, RETRY_PCT_MAX = 10.0, 100.0   # 重推速度百分比范围(100=不降速)
JETSON_PUSH_SPEED = 1200.0    # 推速配 0 时 Jetson 服务端用的默认推杆速度


def _deep_merge(base: dict, patch: dict) -> dict:
    out = dict(base)
    for k, v in (patch or {}).items():
        if isinstance(v, dict) and isinstance(out.get(k), dict):
            out[k] = _deep_merge(out[k], v)
        else:
            out[k] = v
    return out


def _fill_actions(cfg: dict) -> dict:
    """保证每个动作槽位存在(带默认空路点),老配置升级用。"""
    for arm, acts in ACTIONS_META.items():
        slot = cfg["arms"].setdefault(arm, {})
        actions = slot.setdefault("actions", {})
        if arm == "armright":
            b = slot.setdefault("bins", {})
            b.setdefault("enabled", False)
            b.setdefault("rounds_per", 2)
            b.setdefault("only", "auto")
            b.setdefault("two_level", {"L": False, "R": False})
        for name, meta in acts.items():
            a = actions.setdefault(name, {})
            a.setdefault("title", meta["title"])
            a.setdefault("waypoints", [])        # [{joints_deg, end_pose, created}]
            a.setdefault("speed", None)          # None=用全局 move.speed
            a.setdefault("vacuum", None)         # {"mode":"on|off","at":"start|end"}
            a.setdefault("linear", False)       # 直线到达(12-10): 各路点走笛卡尔直线
            if arm == "armright" and name in BIN_ACTIONS:
                b = a.setdefault("bins", {})
                b.setdefault("split", int(meta.get("bin_split", 0) or 0))
                b.setdefault("tail", [])
                if name == TWO_LEVEL_ACTION:
                    b.setdefault("low", {"L": [], "R": []})    # 第 1 次(低位)路点
                    # 12-10 上午那版把这套点存在 bins.high(当时的语义=第 2 次高位),
                    # 当天按用户要求对调成"原点位=高位、新加的=第 1 次低位"。旧键
                    # 是空的就清掉(下次保存自然消失);万一有内容则原样留着不动
                    if "high" in b and not any((b["high"] or {}).values()):
                        b.pop("high", None)
    return cfg


# --------------------------------------------------------------- 双仓
def effective_waypoints(act: dict, bin: str = "L") -> list:
    """双仓动作的有效回放路点。

    L = waypoints(共享前缀 + 左仓尾段,即原有语义);
    R = waypoints[:split] + bins.tail(右仓尾段);
        tail 为空 → 整条按左仓路线走(两仓共用,readiness 会提示)。
    """
    if bin != "R":
        return act["waypoints"]
    b = act.get("bins") or {}
    tail = b.get("tail") or []
    if not tail:
        return act["waypoints"]
    split = int(b.get("split", 0) or 0)
    return list(act["waypoints"][:split]) + list(tail)


def low_waypoints(act: dict, bin: str) -> list:
    """B4 分层放料: 该仓『第 1 次(低位)』路点(bins.low[仓]);没配=空表。
    (高位那一套就是原点位 —— effective_waypoints,不另存。)"""
    return list(((((act.get("bins") or {}).get("low") or {}).get(bin))
                 or []))


def _teach_wps(a: dict, action: str, bin: str, low: bool = False) -> list:
    """示教端点选路点列表: L=waypoints / R=右仓尾段 bins.tail;
    low=True(仅 B4_place)=该仓『第 1 次(低位)』 bins.low[bin]。"""
    if bin not in ("L", "R"):
        raise ValueError('bin 只能是 "L"(左仓)/"R"(右仓)')
    if low:
        if action != TWO_LEVEL_ACTION:
            raise ValueError(f"{action} 不支持分层放料(仅 {TWO_LEVEL_ACTION})")
        b = a.setdefault("bins", {})
        lo = b.setdefault("low", {"L": [], "R": []})
        return lo.setdefault(bin, [])
    if bin == "R":
        if action not in BIN_ACTIONS:
            raise ValueError(f"{action} 不支持右仓尾段(仅 "
                             f"{'/'.join(BIN_ACTIONS)})")
        b = a.setdefault("bins", {})
        b.setdefault("split", 0)
        return b.setdefault("tail", [])
    return a["waypoints"]


def set_bin_split(arm: str, action: str, split: int) -> dict:
    """设置双仓动作的共享前缀点数(waypoints 前 split 点两仓共用)。"""
    if arm != "armright" or action not in BIN_ACTIONS:
        raise ValueError(f"{action} 不支持双仓(仅 {'/'.join(BIN_ACTIONS)})")
    cfg = load_config()
    a = _action(cfg, arm, action)
    n = len(a["waypoints"])
    if not (0 <= int(split) <= n):
        raise ValueError(f"共享前缀需在 0~{n} 点之间(当前 {n} 点)")
    b = a.setdefault("bins", {})
    b["split"] = int(split)
    save_config(cfg)
    return b


def _sanitize_flow_name(name: str) -> str:
    """方案名 → 文件名安全的字符串(中文/字母/数字/_-()# 空格,≤24字)。"""
    name = (name or "").strip()
    if not name:
        raise ValueError("方案名不能为空")
    if len(name) > 24:
        raise ValueError("方案名过长(≤24 字)")
    bad = set('\\/:*?"<>|') | set("\t\r\n\x00")
    if set(name) & bad:
        raise ValueError('方案名不能包含 \\ / : * ? " < > | 等字符')
    if name.startswith("."):
        raise ValueError("方案名不能以 . 开头")
    return name


def _ensure_seeded() -> None:
    """首次访问:把旧 flow_config.json(或默认骨架)播种成「流水线1」。"""
    FLOWS_DIR.mkdir(parents=True, exist_ok=True)
    first = FLOWS_DIR / f"{DEFAULT_FLOW_NAME}.json"
    if not any(FLOWS_DIR.glob("*.json")):
        if LEGACY_CONFIG_PATH.is_file():
            first.write_text(LEGACY_CONFIG_PATH.read_text(encoding="utf-8"),
                             encoding="utf-8")
        else:
            first.write_text(json.dumps(DEFAULTS, ensure_ascii=False,
                                        indent=2), encoding="utf-8")


def list_flows() -> list:
    """全部方案 [{name, saved_at, mtime}],按修改时间新→旧。"""
    _ensure_seeded()
    out = []
    for p in sorted(FLOWS_DIR.glob("*.json")):
        try:
            mtime = p.stat().st_mtime
            out.append({"name": p.stem, "mtime": mtime,
                        "saved_at": time.strftime("%m-%d %H:%M",
                                                  time.localtime(mtime))})
        except OSError:
            continue
    out.sort(key=lambda x: -x["mtime"])
    return out


def active_flow() -> str:
    """当前激活方案名(指针缺失/指向不存在的方案时回落「流水线1」)。"""
    _ensure_seeded()
    if ACTIVE_MARK_PATH.is_file():
        try:
            name = json.loads(ACTIVE_MARK_PATH.read_text(
                encoding="utf-8")).get("name", "")
            if name and (FLOWS_DIR / f"{name}.json").is_file():
                return name
        except Exception:                                # noqa: BLE001
            pass
    return DEFAULT_FLOW_NAME


def active_path() -> Path:
    return FLOWS_DIR / f"{active_flow()}.json"


def set_active_flow(name: str) -> None:
    name = _sanitize_flow_name(name)
    _ensure_seeded()
    if not (FLOWS_DIR / f"{name}.json").is_file():
        raise ValueError(f"方案「{name}」不存在")
    ACTIVE_MARK_PATH.write_text(json.dumps({"name": name},
                                           ensure_ascii=False),
                                encoding="utf-8")


def create_flow(name: str, copy_from: str | None = None) -> str:
    """新建方案:copy_from=源方案名(默认=当前激活,整案克隆后可改);
    传空串 = 空白骨架(只有默认参数,路点/参考全空)。返回规范化名。"""
    name = _sanitize_flow_name(name)
    _ensure_seeded()
    dst = FLOWS_DIR / f"{name}.json"
    if dst.is_file():
        raise ValueError(f"方案「{name}」已存在")
    if copy_from:
        src = FLOWS_DIR / f"{_sanitize_flow_name(copy_from)}.json"
        if not src.is_file():
            raise ValueError(f"源方案「{copy_from}」不存在")
        cfg = json.loads(json.dumps(json.loads(src.read_text(
            encoding="utf-8"))))                      # 读到什么克隆什么
    else:
        cfg = json.loads(json.dumps(DEFAULTS))         # 空白骨架
    dst.write_text(json.dumps(cfg, ensure_ascii=False, indent=2),
                   encoding="utf-8")
    return name


def delete_flow(name: str) -> None:
    """删除方案;激活方案与最后一个方案不可删(防误删整库)。"""
    name = _sanitize_flow_name(name)
    _ensure_seeded()
    if name == active_flow():
        raise ValueError("当前激活方案不能删除(先切换到别的方案)")
    flows = list_flows()
    if len(flows) <= 1:
        raise ValueError("至少保留一个方案")
    p = FLOWS_DIR / f"{name}.json"
    if not p.is_file():
        raise ValueError(f"方案「{name}」不存在")
    p.unlink()


def load_config() -> dict:
    cfg = json.loads(json.dumps(DEFAULTS))       # 深拷贝默认
    path = active_path()
    if path.is_file():
        try:
            data = json.loads(path.read_text(encoding="utf-8"))
            if isinstance(data, dict):
                cfg = _deep_merge(cfg, data)
        except Exception:                              # noqa: BLE001
            pass                                       # 损坏则回默认
    return _migrate_b23(_fill_actions(cfg))


def _migrate_b23(cfg: dict) -> dict:
    """旧 b23_gripper(只锁 B2→B3) → 通用 post_grippers。
    读到就丢弃旧键;若旧键启用且 B2 插槽还是默认值,则把参数搬过去。
    仅供 load_config 使用,不单独落盘(下次任意 save 即清除旧键)。"""
    for arm in ARM_KEYS:
        slot = cfg["arms"].get(arm) or {}
        b23 = slot.pop("b23_gripper", None)
        if not (b23 and b23.get("enabled")):
            continue
        pg = slot.setdefault("post_grippers", {})
        cur = pg.get("B2_pick")
        if cur is None or cur == POST_GRIP_DEFAULT:
            pg["B2_pick"] = {
                "enabled": True,
                "position": float(b23.get("gripper_position", 300)),
                "velocity": float(b23.get("gripper_velocity", 500)),
                "wait_s": float(b23.get("wait_s", 1.0)),
            }
    return cfg


def save_config(cfg: dict) -> None:
    FLOW_DIR.mkdir(parents=True, exist_ok=True)
    FLOWS_DIR.mkdir(parents=True, exist_ok=True)
    # 原子写激活方案文件(与方案文件同目录,os.replace 不跨文件系统)
    fd, tmp = tempfile.mkstemp(dir=str(FLOWS_DIR), suffix=".tmp")
    try:
        with os.fdopen(fd, "w", encoding="utf-8") as f:
            json.dump(cfg, f, ensure_ascii=False, indent=2)
        os.replace(tmp, active_path())
    except Exception:                                   # noqa: BLE001
        try:
            os.unlink(tmp)
        except OSError:
            pass
        raise


def update_config(patch: dict) -> dict:
    """浅合并补丁(仅参数区 gate/move 与 marker/marker_size_mm/
    cam_role/真空配置),动作路点与参考必须走示教端点,不接受此处修改。"""
    cfg = load_config()
    if "gate" in patch:
        g = patch["gate"]
        if g.get("mode") not in (None, "verify", "off", "startup"):
            raise ValueError("gate.mode 只能是 verify/off/startup")
        for k in ("tol_xy_mm", "tol_z_mm", "max_corr_mm", "reanchor_max_mm"):
            if k in g:
                g[k] = float(min(max(float(g[k]), 0.0), 100.0))
        for k in ("tol_yaw_deg", "max_corr_deg", "rot_min_deg"):
            if k in g:
                g[k] = float(min(max(float(g[k]), 0.0), 45.0))
        for k in ("iterations", "frames"):
            if k in g:
                g[k] = int(min(max(int(g[k]), 1), 5))
        for k in ("settle_s", "hold_open_s", "hold_grab_s"):
            if k in g:
                g[k] = float(min(max(float(g[k]), 0.0), 10.0))
        if "share_startup" in g:
            # 只收真布尔: "false"/0 这类经 bool() 会变 True,必须拒掉
            if not isinstance(g["share_startup"], bool):
                raise ValueError("gate.share_startup 只能是 true/false")
        if "left_wait_cal" in g:
            if not isinstance(g["left_wait_cal"], bool):
                raise ValueError("gate.left_wait_cal 只能是 true/false")
        if "left_cal_speed_pct" in g:
            # 0~100 的整数(0=关);空值当关,非数字拒掉且不落盘
            v = g["left_cal_speed_pct"]
            if v is None or v == "":
                g["left_cal_speed_pct"] = 0
            else:
                try:
                    g["left_cal_speed_pct"] = int(min(max(int(float(v)), 0), 100))
                except (TypeError, ValueError):
                    raise ValueError(
                        "gate.left_cal_speed_pct 需为 0~100 的整数(0=关)")
        if "rot_propagate" in g:
            if not isinstance(g["rot_propagate"], bool):
                raise ValueError("gate.rot_propagate 只能是 true/false")
        if "ignore_y" in g:
            if not isinstance(g["ignore_y"], bool):
                raise ValueError("gate.ignore_y 只能是 true/false")
        if "rot_axis" in g:
            v = str(g["rot_axis"] or "any").lower()
            if v not in ("any", "x", "y", "z"):
                raise ValueError("gate.rot_axis 只能是 any/x/y/z")
            g["rot_axis"] = v
        cfg["gate"] = _deep_merge(cfg["gate"], g)
    if "move" in patch:
        m = patch["move"]
        if "speed" in m:
            m["speed"] = int(min(max(int(m["speed"]), 1), 100))
        for k in ("move_timeout_s",):
            if k in m:
                m[k] = float(min(max(float(m[k]), 10.0), 300.0))
        for k in ("joint_tol_deg", "xy_res_tol_mm", "z_res_tol_mm",
                  "reanchor_min_mm", "place_xy_tol_mm", "place_z_tol_mm"):
            if k in m:
                m[k] = float(min(max(float(m[k]), 0.5), 50.0))
        cfg["move"] = _deep_merge(cfg["move"], m)
    if "safety" in patch:
        s = patch["safety"] or {}
        if "center_serialize" in s:
            cfg.setdefault("safety", {})["center_serialize"] = bool(
                s["center_serialize"])
    if "cutter" in patch:
        c = patch["cutter"] or {}
        cur = cfg.setdefault("cutter", dict(DEFAULTS["cutter"]))
        if "enabled" in c:
            cur["enabled"] = bool(c["enabled"])
        if "sim" in c:
            cur["sim"] = bool(c["sim"])
        if "ws_url" in c:
            u = str(c["ws_url"]).strip()
            if not (u.startswith("ws://") or u.startswith("wss://")):
                raise ValueError("cutter.ws_url 必须以 ws:// 或 wss:// 开头")
            cur["ws_url"] = u[:120]
        if "middle_revs" in c:
            v = float(c["middle_revs"])
            if not 0.1 <= v <= 50.0:
                raise ValueError("cutter.middle_revs 需在 0.1~50 圈"
                                 "(最高点→中间点的下降圈数)")
            cur["middle_revs"] = v
        if "push_speed_rpm" in c:
            v = float(c["push_speed_rpm"])
            if not (v == 0 or 10.0 <= v <= 3000.0):
                raise ValueError("cutter.push_speed_rpm 需为 0(=默认1200)"
                                 "或 10~3000 r/min")
            cur["push_speed_rpm"] = v
        if "lift_speed_rpm" in c:
            v = float(c["lift_speed_rpm"] or 0)
            if not (v == 0 or 10.0 <= v <= LIFT_SPEED_MAX):
                raise ValueError("cutter.lift_speed_rpm 需为 0(=沿用 Jetson 默认 300)"
                                 f"或 10~{LIFT_SPEED_MAX:g} r/min")
            cur["lift_speed_rpm"] = v
        if "retry_speed_pct" in c:
            v = float(c["retry_speed_pct"])
            if not (RETRY_PCT_MIN <= v <= RETRY_PCT_MAX):
                raise ValueError(f"cutter.retry_speed_pct 需为 {RETRY_PCT_MIN:g}~"
                                 f"{RETRY_PCT_MAX:g}(去程丢步后重推速度占推速的百分比)")
            cur["retry_speed_pct"] = v
        for k in ("push_timeout_s", "lift_timeout_s"):
            if k in c:
                cur[k] = float(min(max(float(c[k]), 5.0), 300.0))
    for arm in ARM_KEYS:
        p = patch.get(arm)
        if not p:
            continue
        slot = cfg["arms"][arm]
        if arm == "armleft" and "skip_pick" in p:
            # 只收真布尔: "false"/0 经 bool() 会变 True,必须拒掉
            if not isinstance(p["skip_pick"], bool):
                raise ValueError("armleft.skip_pick 只能是 true/false")
            slot["skip_pick"] = p["skip_pick"]
        if arm == "armleft" and "upright_fix" in p:
            # 颠倒袋转正(2026-12-07): 只收布尔开关 + 非零 J7 转角(度,负=J7 负向)
            u = p["upright_fix"] or {}
            cur = slot.setdefault(
                "upright_fix",
                dict(DEFAULTS["arms"]["armleft"]["upright_fix"]))
            if "enabled" in u:
                if not isinstance(u["enabled"], bool):
                    raise ValueError("armleft.upright_fix.enabled 只能是 true/false")
                cur["enabled"] = u["enabled"]
            if "j7_deg" in u:
                try:
                    v = float(u["j7_deg"])
                except (TypeError, ValueError):
                    raise ValueError("armleft.upright_fix.j7_deg 需为数字(度)") \
                        from None
                if not (math.isfinite(v) and 1.0 <= abs(v) <= 359.0):
                    raise ValueError("armleft.upright_fix.j7_deg 需为 1~359 或 "
                                     "−359~−1(度;负=J7 负向,转正颠倒袋用 −180)")
                cur["j7_deg"] = v
        if "cam_role" in p:
            if p["cam_role"] not in ("left", "head", "right"):
                raise ValueError("cam_role 只能是 left/head/right")
            slot["cam_role"] = p["cam_role"]
        for ak in ("align", "align2"):
            if ak in p and slot.get(ak):
                a = p[ak]
                if "marker" in a:
                    mk = a["marker"]
                    if mk.get("type") not in ("aruco", "qr"):
                        raise ValueError("marker.type 只能是 aruco/qr")
                    if mk["type"] == "aruco":
                        mk["id"] = int(min(max(int(mk.get("id", 0)), 0), 49))
                    else:                                  # qr: data 留空=任意一张
                        mk["data"] = str(mk.get("data", ""))[:64]
                    slot[ak]["marker"] = mk
                if "marker_size_mm" in a:
                    slot[ak]["marker_size_mm"] = float(
                        min(max(float(a["marker_size_mm"]), 20.0), 500.0))
                if "enabled" in a:
                    slot[ak]["enabled"] = bool(a["enabled"])
        for vk in ("vacuum_grab", "vacuum_release"):
            if vk in p and slot.get(vk):
                v = p[vk]
                # mode 白名单: manual(手控窗口)/gripper(夹爪联动)/
                # valve(电磁阀直控,11-13 已接硬件 —— flow.py::_set_vacuum_valve
                # → CutterFlow.valve → Jetson ws "valve" 指令)
                mode = v.get("mode", "manual")
                slot[vk] = {
                    "mode": mode if mode in ("manual", "gripper", "valve")
                    else "manual",
                    "gripper_position": float(v.get("gripper_position", 0)),
                    "gripper_velocity": max(500, float(v.get("gripper_velocity",
                                                             500))),
                }
                for kk in [k for k in v if k.startswith("valve_")]:
                    slot[vk][kk] = v[kk]      # 电磁阀参数原样透传(接入后用)
        if arm == "armright" and "bins" in p:
            b = p["bins"] or {}
            cur = slot.setdefault("bins",
                                  dict(DEFAULTS["arms"]["armright"]["bins"]))
            if "enabled" in b:
                cur["enabled"] = bool(b["enabled"])
            if "rounds_per" in b:
                cur["rounds_per"] = int(min(max(int(b["rounds_per"]), 1), 99))
            if "only" in b:
                v = str(b["only"] or "auto")
                if v not in ("auto", "L", "R"):
                    raise ValueError('bins.only 只能是 "auto"/"L"/"R"')
                cur["only"] = v
            if "two_level" in b:
                # B4 分层放料(2026-12-10): 按仓的启用开关,只收真布尔
                # ("false"/0 经 bool() 会变 True,必须拒掉);只带一个仓的键时
                # 另一仓保持原值
                tl = b["two_level"]
                if not isinstance(tl, dict):
                    raise ValueError("bins.two_level 需为 {L: true/false, R: true/false}")
                cur_tl = cur.setdefault(
                    "two_level", {"L": False, "R": False})
                for bk in ("L", "R"):
                    if bk in tl:
                        if not isinstance(tl[bk], bool):
                            raise ValueError(f"bins.two_level.{bk} 只能是 true/false")
                        cur_tl[bk] = tl[bk]
        if "post_grippers" in p:
            pg_in = p["post_grippers"] or {}
            pg = slot.setdefault("post_grippers", {})
            for name in (POST_GRIP_SLOTS.get(arm) or {}):
                if name not in pg_in:
                    continue
                g = pg_in[name] or {}
                pg[name] = {
                    "enabled": bool(g.get("enabled", False)),
                    "position": float(min(max(float(g.get(
                        "position", 300)), 0.0), 1000.0)),
                    "velocity": float(min(max(float(g.get(
                        "velocity", 500)), 100.0), 1000.0)),
                    "wait_s": float(min(max(float(g.get("wait_s", 1.0)),
                                            0.0), 10.0)),
                }
    save_config(cfg)
    return cfg


# ---------------------------------------------------------------- 手眼
def load_handeye_T(arm: str):
    """读 T_ee_camera(4x4)。缺文件/坏文件抛 FileNotFoundError/ValueError。"""
    path = HANDEYE_PATHS[arm]
    if not path.is_file():
        raise FileNotFoundError(
            f"{arm} 手眼标定文件不存在: {path}"
            + ("(左臂用 pick_data 的标定;右臂尚未标定 —— 右臂对准前必须先标)"
               if arm == "armright" else ""))
    data = yaml.safe_load(path.read_text(encoding="utf-8"))
    T = np.asarray(data.get("T_ee_camera"), dtype=float)
    if T.shape != (4, 4) or not np.isfinite(T).all():
        raise ValueError("T_ee_camera 不是合法 4x4 矩阵")
    return T


def handeye_info(arm: str) -> dict:
    path = HANDEYE_PATHS[arm]
    if not path.is_file():
        return {"ok": False, "arm": arm, "path": str(path),
                "hint": "右臂未标定:对准闸门需要的像素→基座系变换只有左臂有"
                        "(标定流程见流水线页说明)"}
    try:
        data = yaml.safe_load(path.read_text(encoding="utf-8"))
        rs = data.get("residual_stats") or {}
        return {"ok": True, "arm": arm, "path": str(path),
                "time": data.get("time"),
                "method": (rs.get("method_used")
                           or ",".join((data.get("methods") or {}).keys())),
                "pos_std_m": rs.get("pos_std_m"),
                "calibrated_role": HANDEYE_ROLE[arm]}
    except Exception as e:                                     # noqa: BLE001
        return {"ok": False, "arm": arm, "error": str(e)}


# ---------------------------------------------------------------- 动作
# 各示教端点的 low(分层放料,2026-12-10): False=原点位(缺省,原行为;=高位)/
# True=B4_place 该仓『第 1 次(低位)』;别的动作/别的臂传 True 由 _teach_wps 拒绝。
def record_waypoint(arm: str, action: str, joints_deg: list,
                    end_pose: dict, bin: str = "L", low: bool = False) -> dict:
    cfg = load_config()
    a = _action(cfg, arm, action)
    wps = _teach_wps(a, action, bin, low)
    wp = {"joints_deg": [round(float(v), 3) for v in joints_deg],
          "end_pose": end_pose,
          "created": time.strftime("%Y-%m-%d %H:%M:%S")}
    wps.append(wp)
    save_config(cfg)
    return wp


def delete_waypoint(arm: str, action: str, index: int, bin: str = "L",
                    low: bool = False) -> None:
    cfg = load_config()
    a = _action(cfg, arm, action)
    wps = _teach_wps(a, action, bin, low)
    if not (0 <= index < len(wps)):
        raise ValueError(f"路点序号 {index} 越界(共 {len(wps)} 个)")
    wps.pop(index)
    if bin == "L" and not low and a.get("bins"):
        # 左仓段删点要维护共享前缀: 删的是共享段点 → split 跟着缩 1
        split = int(a["bins"].get("split", 0) or 0)
        if index < split:
            a["bins"]["split"] = max(0, split - 1)
    save_config(cfg)


def overwrite_waypoint(arm: str, action: str, index: int, joints_deg: list,
                       end_pose: dict, bin: str = "L", low: bool = False) -> dict:
    """用当前位姿覆盖第 index 个路点(其余路点与顺序不动)。
    created 保留原示教时间,另记 updated。bin=R 覆盖右仓尾段点;
    low=True 覆盖 B4 该仓『第 1 次(低位)』点。"""
    cfg = load_config()
    wps = _teach_wps(_action(cfg, arm, action), action, bin, low)
    if not (0 <= index < len(wps)):
        raise ValueError(f"路点序号 {index} 越界(共 {len(wps)} 个)")
    old = wps[index]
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


def mark_center(arm: str, action: str, index: int, center: bool,
                bin: str = "L", low: bool = False) -> dict:
    """设置/取消路点的"中点"标记(双臂中心互斥的路点级细化)。

    center=True: 该点在中心区(中间件上方重叠体积)内 —— 回放时走向它
    之前抢中心锁,走到其后第一个非标记点(退出段走完)才交锁。
    取消=移除键,保持旧配置文件干净(缺键=非中点)。"""
    cfg = load_config()
    wps = _teach_wps(_action(cfg, arm, action), action, bin, low)
    if not (0 <= index < len(wps)):
        raise ValueError(f"路点序号 {index} 越界(共 {len(wps)} 个)")
    if center:
        wps[index]["center"] = True
    else:
        wps[index].pop("center", None)
    save_config(cfg)
    return wps[index]


def set_waypoint_wait(arm: str, action: str, index: int, seconds: float,
                      bin: str = "L", low: bool = False) -> dict:
    """设置/取消路点的"到点等待"(回放到该点后停留 N 秒再走剩余段)。

    用途: 吸/放前稳一稳、等真空建立、等抖动衰减等。
    seconds<=0: 取消(移除键,保持旧配置文件干净,缺键=不等)。"""
    cfg = load_config()
    wps = _teach_wps(_action(cfg, arm, action), action, bin, low)
    if not (0 <= index < len(wps)):
        raise ValueError(f"路点序号 {index} 越界(共 {len(wps)} 个)")
    if seconds > 0:
        if seconds > 60:
            raise ValueError("到点等待需在 0~60s(0=取消)")
        wps[index]["wait_s"] = round(float(seconds), 2)
    else:
        wps[index].pop("wait_s", None)
    save_config(cfg)
    return wps[index]


def move_waypoint(arm: str, action: str, index: int, offset: int,
                  bin: str = "L", low: bool = False) -> None:
    """与相邻路点交换位置(offset=-1 前移 / +1 后移)。"""
    if offset not in (-1, 1):
        raise ValueError("offset 只能是 -1/+1")
    cfg = load_config()
    a = _action(cfg, arm, action)
    wps = _teach_wps(a, action, bin, low)
    if not (0 <= index < len(wps)):
        raise ValueError(f"路点序号 {index} 越界(共 {len(wps)} 个)")
    j = index + offset
    if not (0 <= j < len(wps)):
        raise ValueError(f"点 {index + 1} 已在序列{'头' if offset < 0 else '尾'},"
                         f"无法再{'前移' if offset < 0 else '后移'}")
    if bin == "L" and not low and a.get("bins"):
        # 左仓段不允许把点移过共享前缀边界(共享段/左仓尾段各归各)
        split = int(a["bins"].get("split", 0) or 0)
        if min(index, j) < split <= max(index, j):
            raise ValueError(f"点 {index + 1} 不能跨共享前缀边界移动"
                             f"(前 {split} 点两仓共用)")
    wps[index], wps[j] = wps[j], wps[index]
    save_config(cfg)


def clear_action(arm: str, action: str, bin: str = "L", low: bool = False) -> None:
    """清空动作路点。bin=R 只清右仓尾段;L 清 waypoints(右仓尾段保留);
    low=True(B4_place)只清该仓『第 1 次(低位)』点(原点位=高位不动)。"""
    cfg = load_config()
    a = _action(cfg, arm, action)
    _teach_wps(a, action, bin, low)[:] = []
    if bin == "L" and not low and a.get("bins"):
        a["bins"]["split"] = 0   # waypoints 空=无共享段
    save_config(cfg)


def a_bins(cfg: dict, arm: str, action: str) -> dict:
    """动作的双仓配置(共享前缀/右仓尾段),无则空 dict。"""
    return ((cfg.get("arms", {}).get(arm, {})
             .get("actions", {}).get(action, {}) or {}).get("bins")) or {}


def _action(cfg: dict, arm: str, action: str) -> dict:
    if arm not in ARM_KEYS:
        raise ValueError(f"arm 必须是 {'/'.join(ARM_KEYS)}")
    acts = ACTIONS_META.get(arm) or {}
    if action not in acts:
        raise ValueError(f"未知动作槽位: {action}(可选 {list(acts)})")
    return cfg["arms"][arm]["actions"][action]


def set_action_title(arm: str, action: str, title: str) -> str:
    """改动作槽位的步骤说明(网页上 A几/B几 后面那行提示,工艺变了可自行改)。"""
    t = str(title).strip()
    if not t:
        raise ValueError("步骤说明不能为空")
    t = t[:60]                                  # 一行内显示,截断保平安
    cfg = load_config()
    _action(cfg, arm, action)["title"] = t
    save_config(cfg)
    return t


def set_action_vacuum(arm: str, action: str, event: str | None,
                      at: str = "end") -> dict:
    """配置动作中途的真空触发。event: grab/release/None(清除);
    at: "start" | "end" | 路点序号字符串("2"=到第 3 个路点后)。"""
    cfg = load_config()
    a = _action(cfg, arm, action)
    if event in (None, "", "none"):
        a["vacuum"] = None
    else:
        if event not in ("grab", "release"):
            raise ValueError("event 只能是 grab/release/none")
        if at not in ("start", "end") and not str(at).isdigit():
            raise ValueError('at 只能是 "start"/"end"/路点序号')
        a["vacuum"] = {"event": event, "at": at}
    save_config(cfg)
    return a


def set_action_linear(arm: str, action: str, linear: bool) -> bool:
    """动作『直线到达』开关(2026-12-10): True=各路点按示教位姿走笛卡尔直线
    (不走关节插值;与吸取下探同一种走法);按方案独立保存,老方案不带此键=关。"""
    cfg = load_config()
    a = _action(cfg, arm, action)
    a["linear"] = bool(linear)
    save_config(cfg)
    return a["linear"]


def readiness(cfg: dict | None = None, only: str | None = None) -> dict:
    """启动前置检查(网页就绪清单与 FlowRunner.start 共用)。

    only: None=双臂全查 / "armleft"|"armright"=单臂测试只查该臂。
    missing = 阻断项(不齐不给跑);warnings = 提示项(能跑但有风险)。
    """
    cfg = cfg or load_config()
    missing: list[str] = []
    warnings: list[str] = []
    la, ra = cfg["arms"]["armleft"], cfg["arms"]["armright"]
    want_l, want_r = only in (None, "armleft"), only in (None, "armright")
    import pick_store as _ps
    if want_l and not _ps.load_config().get("scan_pose"):
        missing.append("左臂扫描位未示教(物料检测页『存当前为扫描位』)")
    if want_l:
        for name in ("A1_transfer", "A2_place"):
            if not la["actions"][name]["waypoints"]:
                warnings.append(f"左臂 {name} 无路点: 循环将跳过该段"
                                "(段后对准也一并跳过)")
    if want_r:
        for name in ("B1_approach", "B2_pick", "B3_transfer", "B4_place"):
            if not ra["actions"][name]["waypoints"]:
                warnings.append(f"右臂 {name} 无路点: 循环将跳过该段"
                                "(段后对准也一并跳过)")
    gate_on = cfg["gate"]["mode"] != "off"
    # 观察位动作(闸门在其末点测码): 重示教后 ref.p_cam 视差基准过期
    # (闸门专项文档 §11.3 纪律) —— 提前拦住,免得闸门追幻影偏移
    for arm, slot, which, where, obs in (
            ("armleft", la, "align", "中间件", "A1_transfer"),
            ("armright", ra, "align", "中间件", "B1_approach"),
            ("armright", ra, "align2", "料仓", "B3_transfer")):
        if arm == "armleft" and not want_l:
            continue
        if arm == "armright" and not want_r:
            continue
        if not slot.get(which):
            continue
        # 观察位动作为空 → 运行时该站闸门随动作一并跳过(无观察位,
        # 测出的 Δ 是幻影),参考/手眼/码配置自然不再作前置项
        if not slot["actions"][obs]["waypoints"]:
            continue
        if gate_on and slot[which].get("enabled", True):
            if not slot[which].get("ref"):
                missing.append(f"{arm} {where}对准参考未记录")
            else:
                ref = slot[which]["ref"]
                obs_wps = slot["actions"][obs]["waypoints"]
                # 时间串同格式("YYYY-MM-DD HH:MM:SS"),字典序即时间序
                obs_t = ((obs_wps[-1].get("updated")
                          or obs_wps[-1].get("created"))
                         if obs_wps else None)
                if obs_t and ref.get("created") and ref["created"] < obs_t:
                    warnings.append(
                        f"{arm} {where}参考(录于 {ref['created']})早于观察位 "
                        f"{obs} 末点更新({obs_t}): p_cam 视差基准已过期,"
                        "先重录该站参考再启动(⚡回观察位并测应 Δ≈0)")
            if not HANDEYE_PATHS[arm].is_file():
                missing.append(f"{arm} 手眼标定缺失"
                               + ("(右臂待标定,见页内说明)" if arm == "armright"
                                  else ""))
            if slot[which]["marker"].get("type") == "qr" and \
                    not _has_pyzbar():
                warnings.append(f"{arm} {where}用 QR 码但本进程无 pyzbar,"
                                "将检不到码(建议改 ArUco)")
        elif gate_on:
            warnings.append(f"{arm} {where}PBVS 对准已停用:该站按示教关节"
                            "回放,不测码不修正(页内『启用 PBVS 对准』开关)")
    for arm, name, want in (("armleft", "A2_place", "release"),
                            ("armright", "B2_pick", "grab"),
                            ("armright", "B4_place", "release")):
        if (arm == "armleft" and not want_l) or \
                (arm == "armright" and not want_r):
            continue
        if not cfg["arms"][arm]["actions"][name]["waypoints"]:
            continue                     # 动作空=跳过,真空触发随之不生效
        vac = cfg["arms"][arm]["actions"][name].get("vacuum")
        if not vac:
            warnings.append(f"{arm} {name} 未配置真空触发({ '吸取' if want == 'grab' else '释放'}"
                            "会漏 —— 页内『动作真空触发』设置)")
        elif vac.get("event") != want:
            warnings.append(f"{arm} {name} 真空触发是 {vac.get('event')},"
                            f"流程预期 {want}")
    if want_r and not ra["actions"]["B0_pre"]["waypoints"]:
        warnings.append("右臂 B0 预备位为空(可选):配好后取料衔接更快")
    # —— 双仓投放(流水线3): 轮次按仓分配 + 右仓尾段完整性 ——
    rb = ra.get("bins") or {}
    if want_r and rb.get("enabled"):
        K = int(rb.get("rounds_per", 2) or 2)
        # 仓选择另起变量名: 2026-11-25 前这里叫 only,会把同名形参(单臂
        # 测试的 only)覆盖成 "auto"/"L"/"R" —— 于是函数末尾两条 only is None
        # 才出的提示("双臂并行模式…" / "裁剪方案编排…")自双仓启用(11-17)
        # 起在流水线3 里一直静默丢失
        bin_only = str(rb.get("only", "auto") or "auto")
        if bin_only in ("L", "R"):
            nm = "左仓" if bin_only == "L" else "右仓"
            warnings.append(f"双仓投放已锁定: 全部轮次只跑{nm}"
                            "(忽略每仓轮数交替;右臂测试同规则)")
        else:
            warnings.append(f"双仓投放已启用: 每 {K} 轮切一仓交替"
                            f"(第 1~{K} 轮→左仓,第 {K + 1}~{2 * K} 轮→右仓,"
                            "如此往复;右臂测试同规则)")
        for name in ("B3_transfer", "B4_place", "B5_extra"):
            act = ra["actions"][name]
            if not act["waypoints"]:
                continue          # 动作整个为空已有上面的提示
            if bin_only == "L":
                continue          # 锁定左仓: 不走右仓,尾段空不算风险
            if not ((act.get("bins") or {}).get("tail") or []):
                hint = ("锁定右仓但该动作右仓点未示教 —— 将走左仓同一路线"
                        if bin_only == "R" else
                        "右仓轮将走左仓同一路线(两仓共用点位)")
                warnings.append(f"右臂 {name} 右仓路点未示教:{hint}"
                                " —— 在示教区『➡右仓』列补录")
    # —— B4 分层放料(2026-12-10): 勾了的仓要有『第 1 次(低位)』路点 ——
    tl = rb.get("two_level") or {}
    if want_r:
        lock = str(rb.get("only", "auto") or "auto")
        for bk, bname in (("L", "⬅左仓"), ("R", "➡右仓")):
            if not tl.get(bk):
                continue
            if not rb.get("enabled"):
                warnings.append(f"B4 分层放料({bname})已勾选,但双仓投放未启用"
                                " —— 不生效(每次都走原点位)")
            elif lock not in ("auto", bk):
                warnings.append(f"B4 分层放料({bname})已勾选,但仓选择锁定"
                                f"只跑{'➡右仓' if bk == 'L' else '⬅左仓'}"
                                " —— 本次运行不走该仓,不生效")
            elif not low_waypoints(ra["actions"]["B4_place"], bk):
                # 拦住: 不拦的话第 1 次投放无处可走(运行到那一步才停,料在爪里)
                missing.append(
                    f"B4 分层放料({bname})已启用,但『第 1 次(低位)』路点未示教"
                    f" —— 在示教区 B4 的『⬇{bname[1:]}·第 1 次』列补录,"
                    "或取消该仓的分层放料")
            else:
                warnings.append(
                    f"B4 分层放料已启用({bname}): 每次到该仓(每 "
                    f"{int(rb.get('rounds_per', 2) or 2)} 轮一次)的第 1 轮走"
                    "『第 1 次(低位)』点,其余轮走高位的原点位 —— 两次到仓"
                    "之间要把料取走(每次到仓前仓里应是空的)")
    # —— 路点级"中点"标记的完整性提示(有标记才查) ——
    for arm, name, want in (("armleft", "A2_place", want_l),
                            ("armright", "B2_pick", want_r)):
        if not want:
            continue
        wps = cfg["arms"][arm]["actions"][name]["waypoints"]
        if wps and wps[-1].get("center"):
            warnings.append(f"{arm} {name} 末点仍是中点:放完在原位提前交锁"
                            "(建议末段补一个非中点退出路点)")
    # —— 双臂同区/码身份的风险提示(几何/配置类,不阻断启动) ——
    if want_l and len(la["actions"]["A2_place"]["waypoints"]) == 1:
        warnings.append("左臂 A2_place 只有 1 个路点:中心锁在放料位释放,"
                        "右臂 B1 可能随即进中心,而左臂要等下一轮回扫描位"
                        "才离开 —— 建议给 A2 补一个抬升/退出路点,"
                        "或开启 safety.center_serialize")
    if want_r:
        k1 = ((ra.get("align") or {}).get("ref") or {}).get("key")
        k2 = ((ra.get("align2") or {}).get("ref") or {}).get("key")
        if k1 and k2 and k1 == k2:
            warnings.append(f"中间件码与料仓码身份相同({k1}):QR data 留空"
                            "时闸门只认'第一张看到的码',无法区分两张码"
                            "——建议料仓换一张不同 data 的 QR 并重记参考")
    if only is None and not (cfg.get("safety") or {}).get(
            "center_serialize"):
        warnings.append("双臂并行模式:左臂会停在中间件上方观察位等右臂"
                        "B1/B2 取料 —— 首次联调建议开 safety.center_serialize"
                        " 或用单步确认模式慢速验证")
    # —— 裁剪机构方案(流水线3): Jetson ws 可达性/参数 ——
    cc = cfg.get("cutter") or {}
    if cc.get("enabled"):
        m, w = _cutter_readiness(cc)
        missing += m
        warnings += w
        if only is None:
            warnings.append("裁剪方案编排: 左臂每轮 视觉吸两摞→放裁剪放料区"
                            "→两推(联动升降 中间点→最低→最高),右臂在最高点"
                            "一次夹两摞入料仓;中心互斥已停用(左右半区)")
        if cc.get("sim") and want_l:
            # SIM 下升降指令只睡不动: 左臂却按"升降在中间点"的示教高度去
            # A2 放料 —— 台面若还停在最高点(上一轮推②的终态),吸嘴会怼上去
            warnings.append("裁剪机构 SIM + 左臂运行: 升降台不会真的回零/降"
                            "到中间点,左臂仍按『升降在中间点』的示教高度到 "
                            "A2 放料 —— 启动前确认升降台实际高度与示教时"
                            "一致,否则吸嘴/托盘会相撞")
    # —— 直线到达(actions.<动作>.linear,2026-12-10): 把开着的动作列出来 ——
    lin = [f"{arm} {name}"
           for arm, slot in (cfg.get("arms") or {}).items()
           for name, a in (slot.get("actions") or {}).items()
           if a.get("linear")]
    if lin:
        warnings.append("直线到达已开: " + "、".join(lin)
                        + "(各路点按示教位姿走笛卡尔直线,不走关节插值;"
                        "规划/到位失败会停线,可取消该动作的『直线』开关)")
    if gate_on and cfg["gate"].get("mode") == "startup" \
            and cfg["gate"].get("rot_propagate") is False:
        warnings.append("启动定标不传播码旋转(『定标连带码旋转』未勾选): 只按"
                        "实测平移量定标,码姿态读数不参与(整机真带角度挪动"
                        "的场景才需要勾上)")
    if gate_on and cfg["gate"].get("mode") == "startup" \
            and cfg["gate"].get("ignore_y"):
        warnings.append("启动定标忽略 y 位移(『忽略 y』已勾选): 只测只修 x/z,"
                        "y 当 0(y 是上下高度轴,也是相机光轴方向(从正上方看平放"
                        "的码),小码远距时最不准;整机停靠误差在水平的 x/z 上)")
    if gate_on and cfg["gate"].get("mode") == "startup" \
            and cfg["gate"].get("rot_propagate", True) \
            and str(cfg["gate"].get("rot_axis") or "any").lower() in ("x", "y", "z"):
        ax = str(cfg["gate"]["rot_axis"]).upper()
        warnings.append(f"启动定标的码旋转只留绕基座 {ax} 的分量(『传播旋转轴』),"
                        "其余轴的读数不传播、也不致停线(y 是上下高度轴: 绕 y=整机停歪的朝向)")
    if la.get("skip_pick") and want_l:
        warnings.append("左臂视觉吸取已跳过(『跳过视觉吸取』已勾选): A1 到位后"
                        "不检测、不吸取,直接去 A2,A2 处只发断真空指令 —— "
                        "仅用于测 PBVS/放料位,正式跑前取消勾选")
    # —— 颠倒袋转正(arms.armleft.upright_fix,2026-12-07): 生效条件逐项提示 ——
    uf = la.get("upright_fix") or {}
    if want_l and uf.get("enabled"):
        a2n = len(la["actions"]["A2_place"]["waypoints"])
        if la.get("skip_pick"):
            warnings.append("颠倒袋转正已勾选,但『跳过视觉吸取』也勾着 —— 不检测"
                            "就判不出颠倒,不会转(两个开关只能开一个)")
        elif a2n < 2:
            warnings.append(f"颠倒袋转正已勾选,但 A2_place 只有 {a2n} 个路点 —— "
                            "转 J7 发生在 A2 点1→点2 这一段,没有点2 就无处可转,"
                            "颠倒袋会按原方向放下")
        else:
            warnings.append(
                "颠倒袋转正已启用: 扫描到袋头朝下的袋,A2 点1→点2 段里只转 J7 "
                f"{float(uf.get('j7_deg', -180.0)):+.0f}°(其余关节照示教走,"
                "吸嘴位置不变),放完回 A1 时 J7 自动转回 —— 首次实跑请低速,"
                "确认腕部相机甩到吸嘴另一侧后、以及袋两端扫过的范围内没有遮挡")
            if not cc.get("enabled"):
                warnings.append("颠倒袋转正已勾选,但本方案未启用裁剪编排 —— 不生效"
                                "(经典流程的 A2 走笛卡尔重锚,带不了 180° 腕部自转;"
                                "转正只在裁剪方案如流水线3 生效),颠倒袋按原方向放")
            elif gate_on and (la.get("align") or {}).get("enabled", True):
                warnings.append("颠倒袋转正 + 左臂 PBVS 对准同时启用: 转正后腕部"
                                "相机甩到吸嘴另一侧,测不到码 —— 转正的那一摞到 "
                                "A2 不做对准(按示教放),没转正的摞照常对准")
    # —— 右臂启动PBVS 期间的三个左臂开关(跨臂共享 / 校准期间左臂不动 /
    #    校准期间左臂限速并行): 生效条件逐项提示。先算公共判据 ——
    gcfg = cfg.get("gate") or {}
    rr = ra.get("align") or {}
    par = int(gcfg.get("left_cal_speed_pct") or 0)   # 校准期间左臂限速%(0=关)
    r_cal = (rr.get("enabled", True) and bool(rr.get("ref"))
             and bool(ra["actions"]["B2_pick"]["waypoints"]))   # 右臂启动时会测码
    # —— 启动误差跨臂共享(gate.share_startup,2026-12-01) ——
    if gcfg.get("share_startup"):
        if cfg["gate"].get("mode") != "startup":
            warnings.append("启动误差共享已勾选,但闸门模式不是『启动测一次』"
                            " —— 不生效(共享是启动PBVS 的延伸)")
        elif not cc.get("enabled"):
            warnings.append("启动误差共享已勾选,但裁剪编排未启用 —— 不生效"
                            "(右臂独立观察位的启动PBVS 属裁剪编排)")
        elif only == "armleft":
            warnings.append("启动误差共享: 单臂左测时右臂不运行,左臂无 Δ 可"
                            "沿用,按左臂自身 PBVS 配置处理(只在双臂整线生效)")
        else:
            if not rr.get("enabled", True) or not rr.get("ref"):
                warnings.append("启动误差共享已勾选,但右臂 PBVS 未启用或未"
                                "记录参考 —— 右臂启动时不会定标,左臂无 Δ "
                                "可沿用")
            elif only is None:
                warnings.append("启动误差共享已启用: 左臂首轮先等右臂启动"
                                "PBVS 定标,再把同一 Δ 换算到左臂基座系"
                                "(y/z 取反)应用到左臂全部路点(A1 也在内);"
                                "右臂未定标时左臂按自身 PBVS 配置处理"
                                + ("(已填『校准期间左臂限速』: 沿用推迟到吸完"
                                   "第①摞、去 A2 放料之前 —— 第①摞从未校准的"
                                   " A1 吸,吸不到则沿用后回校准好的 A1 重吸一次)"
                                   if (par and r_cal
                                       and not gcfg.get("left_wait_cal")) else ""))
    # —— 校准期间左臂不动(gate.left_wait_cal,2026-12-03) ——
    if gcfg.get("left_wait_cal"):
        if gcfg.get("mode") != "startup":
            warnings.append("校准期间左臂不动已勾选,但闸门模式不是『启动测一次』"
                            " —— 不生效(它等的是右臂的启动PBVS)")
        elif not cc.get("enabled"):
            warnings.append("校准期间左臂不动已勾选,但裁剪编排未启用 —— 不生效"
                            "(右臂独立观察位的启动PBVS 属裁剪编排)")
        elif only == "armleft":
            warnings.append("校准期间左臂不动: 单臂左测时右臂不运行,左臂不等、"
                            "立即开跑(只在双臂整线生效)")
        elif not r_cal:
            warnings.append("校准期间左臂不动已勾选,但右臂 PBVS 未启用/未记录"
                            "参考/B2_pick 无路点 —— 右臂启动时不测码,左臂不等、"
                            "立即开跑")
        else:
            warnings.append("校准期间左臂不动已启用: 左臂(含机构回零/降中间点)"
                            "等右臂启动PBVS 校准完全收尾后才开始动作 —— "
                            "冷启动多等一次校准(≈10s),稳态节拍不变")
            if par:
                warnings.append(
                    f"『校准期间左臂不动』优先: 左臂连机构都等校准收尾才动,"
                    f"已填的『校准期间左臂限速 {par}%』本次不生效(两者只生效一个)")
    # —— 校准期间左臂限速并行(gate.left_cal_speed_pct,2026-12-15;上面那个
    #    开关没勾才轮到它)——
    elif par and want_l and cc.get("enabled"):
        if gcfg.get("mode") != "startup":
            warnings.append(
                f"已填『校准期间左臂限速 {par}%』,但闸门模式不是『启动测一次』"
                " —— 不生效(它限的是右臂启动PBVS 期间左臂的速度)")
        elif only == "armleft":
            warnings.append(
                f"已填『校准期间左臂限速 {par}%』: 单臂左测时右臂不运行、不测码,"
                "不生效(只在双臂整线生效)")
        elif not r_cal:
            warnings.append(
                f"已填『校准期间左臂限速 {par}%』,但右臂 PBVS 未启用/未记录参考/"
                "B2_pick 无路点 —— 右臂启动时不测码,左臂不限速、照常开跑")
        else:
            warnings.append(
                f"校准期间左臂限速并行已启用({par}%): 右臂启动PBVS 校准收尾前,"
                "左臂照常回 A1/扫描/吸取,各段速度不超过该值(与顶栏全局速度取小),"
                "校准一收尾下一段起恢复原速;升降台等校准收尾后才降;吸完第①摞后、"
                "去 A2 放料前才等右臂定标并沿用启动误差 —— 校准前吸不到(没检到袋/"
                "直线规划不出)则沿用后回校准好的 A1 重吸一次")
            if not gcfg.get("share_startup"):
                warnings.append(
                    "已填『校准期间左臂限速』但没勾『左臂沿用右臂启动误差』: 左臂 "
                    "A2 按示教位放、不应用右臂定标的 Δ,去 A2 前也不等校准 —— "
                    "示教位就是当前的放料位时保持这样即可(整机挪动后示教位失效"
                    "才勾它: 勾了 A2 会跟着 Δ 平移)")
    elif (want_l and want_r and cc.get("enabled")
          and gcfg.get("mode") == "startup" and r_cal):
        warnings.append("启动PBVS 期间左臂会同时动作(回零/升降/吸取),振动可能"
                        "经机体传到右臂相机、扰动定标测量 —— 介意可勾参数卡的"
                        "『校准期间左臂不动』,或填『校准期间左臂限速%』让左臂"
                        "低速并行")
    return {"ok": not missing, "missing": missing, "warnings": warnings}


def _cutter_readiness(cc: dict) -> tuple[list[str], list[str]]:
    """裁剪机构自身的启动前置(参数 / SIM / Jetson ws 可达)。正式流水线
    (readiness)与「裁剪机构测试」(readiness_cutter_test)共用同一套判据。
    返回 (missing 阻断项, warnings 提示项)。"""
    missing: list[str] = []
    warnings: list[str] = []
    if not (0.1 <= float(cc.get("middle_revs", 0) or 0) <= 50.0):
        warnings.append("裁剪机构: 升降中间点圈数(middle_revs)未标定"
                        " —— 用网页裁剪面板步进找中间点后填入")
    lv = float(cc.get("lift_speed_rpm") or 0)
    if lv > LIFT_SPEED_STALL:
        warnings.append(f"裁剪机构: 升降速度 {lv:g} r/min 高于实测堵转值 "
                        f"{LIFT_SPEED_STALL:g} —— 联动升/降可能中途堵转停线,"
                        "先用网页手动按钮单步验证")
    if cc.get("sim"):
        warnings.append("裁剪机构 SIM 模式: 不连真机,推/升降只记日志"
                        " —— 仅调试用,正式跑前关掉")
    else:
        import cutter_client as _cc
        try:
            st = _cc.probe(str(cc.get("ws_url", "")), timeout=2.5)
        except Exception as e:                               # noqa: BLE001
            missing.append(f"裁剪机构 {e} —— 检查 Jetson"
                           f"({cc.get('ws_url')}) 上 ws_control.py"
                           " 是否在跑")
        else:
            # 连得上 ≠ 控得了(2026-12-09): USB-485 掉线后旧句柄失效、驱动器
            # 没电时 ws 照样应答,只是状态包里读不到升降位置 —— 旧版只连 ws,
            # 流水线会跑起来、到裁剪那一步才报控不了。这里只读不动机器;
            # 真正的"能不能控 + 不在位先归位"在启动入口的 cutter_client.preflight
            lift = st.get("lift")
            if not isinstance(lift, dict):
                missing.append("裁剪机构驱动器无应答(ws 通,但状态包里没有"
                               "升降位置) —— 485 串口异常或驱动器没应答: "
                               "查机构电箱供电/急停/485 线,或重启 Jetson 的 "
                               "ws-control")
            elif lift.get("pos") is None:
                missing.append("裁剪机构驱动器无应答(ws 通,但读不到升降位置)"
                               " —— 查机构电箱供电/急停/485 线,或重启 Jetson "
                               "的 ws-control")
    return missing, warnings


def readiness_cutter_test(cfg: dict | None = None) -> dict:
    """「✂ 裁剪机构测试」的启动前置(2026-11-25,flow.start(only="cutter"))。

    该测试里机械臂全程不动作(左右臂各步按最近实拍耗时占位),升降台/
    推杆按流水线真实时序真动 —— 所以扫描位/路点/手眼/相机/对准参考一概
    不查(臂停用也能测),只查裁剪机构本身。"""
    cfg = cfg or load_config()
    cc = cfg.get("cutter") or {}
    if not cc.get("enabled"):
        return {"ok": False,
                "missing": ["当前方案未启用裁剪机构 —— 裁剪机构测试只适用于"
                            "裁剪方案(如流水线3):先勾选「启用裁剪编排」保存,"
                            "或把流水线方案切到裁剪方案"],
                "warnings": []}
    missing, warnings = _cutter_readiness(cc)
    warnings.append("裁剪机构测试: 升降台/推杆会按流水线真实时序运动,机械臂"
                    "全程不动作 —— 启动前确认两臂已停在不干涉机构行程的位置")
    return {"ok": not missing, "missing": missing, "warnings": warnings}


def _has_pyzbar() -> bool:
    try:
        import pyzbar  # noqa: F401
        return True
    except ImportError:
        # 与 flow_align 同法: 复用 upper_computer env 的纯 Python pyzbar
        import sys
        sys.path.append(
            "/home/user/miniconda3/envs/upper_computer/lib/python3.11/site-packages")
        try:
            import pyzbar  # noqa: F401
            return True
        except ImportError:
            return False


def action_hash(cfg: dict, arm: str, action: str) -> str:
    """动作路点内容的短 hash —— 对准参考绑定它,改动作可提示复验。
    双仓动作把右仓尾段一并纳入(任一仓重示教都算改动);B4 的『第 2 次
    (低位)』路点(bins.low)同理。"""
    import hashlib
    a = cfg["arms"][arm]["actions"][action]
    b = a.get("bins") or {}
    # 低位路点有示教才纳入: 没用时 blob 与旧版逐字节相同(hash 不变)
    low = [v for v in (b.get("low") or {}).values() if v]
    blob = json.dumps([a["waypoints"], b.get("tail")] + low,
                      sort_keys=True).encode()
    return hashlib.sha1(blob).hexdigest()[:8]


def save_align_ref(arm: str, which: str, ref: dict) -> None:
    """which: align(中间件) / align2(料仓,仅右臂)。"""
    cfg = load_config()
    key = "align" if which == "align" else "align2"
    slot = cfg["arms"].get(arm)
    if slot is None or key not in slot:
        raise ValueError(f"{arm} 没有 {key} 槽位")
    slot[key]["ref"] = ref
    save_config(cfg)


def save_obs_pose(arm: str, which: str, pose: dict) -> None:
    """记录启动PBVS的独立观察位(槽位 obs_pose,2026-11-18)。
    右臂流水线3 默认=B5点1(初始位):启动先回这里测一次拿 Δ,
    不再借道 B2 点1 —— 参考也从这里录,视差基准才配套。"""
    cfg = load_config()
    key = "align" if which == "align" else "align2"
    slot = cfg["arms"].get(arm)
    if slot is None or key not in slot:
        raise ValueError(f"{arm} 没有 {key} 槽位")
    slot[key]["obs_pose"] = pose
    save_config(cfg)
