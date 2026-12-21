# -*- coding: utf-8 -*-
"""双臂上下料流水线(编排层)。
================================================================
流程(doc/双臂协同上下料工作流方案_2026-10-20.md 的 webapp 实现):

  左臂循环: ①物料检测(YOLO+深度,复用 pick 模块) ②越顶到物料上方
            ③下降+下压 ④吸取(真空沿用 pick 设置) ⑤抬升 → A1 转移到
            中间件上方 → 对准闸门 → 等 fixture_empty → A2 放入中间件
            (断真空) → 置 FILLED;①-⑤ 全视觉自动,phase 逐子步上报
  右臂循环: (B0 预备) → 等 FILLED → B1 到中间件上方 → 对准闸门 →
            B2 取料(开真空,退出中心后置 EMPTY) → [可选:B2→B3 夹爪整形] →
            B3 转移料仓上方 →
            对准闸门2 → B4 放入料仓(断真空) → 收回 → (B5 附加动作,可选)

协同机制:
  - 中间件令牌 EMPTY/FILLED: 左放前置条件 EMPTY,右取前置条件 FILLED;
  - 单臂测试(start only="left"/"right"): 只跑 1 个循环自动停,不等令牌;
    前置检查只查该臂 —— 左=吸料→放中间件,右=取中间件→入料仓;
  - 中心共享区互斥: A2 / B1 / B2 执行期间持有 center,另一臂的动作
    可用 wait="center_free" 串行化(默认只给 A1 配了);
    safety.center_serialize=true(首次双臂联调建议): 左臂吸取后先在
    取料区等中间件 EMPTY 再进中心,并持锁贯穿 A1→闸门→A2 —— 消除
    "左臂停在中间件上方观察位时右臂 B1/B2 进中心"的双臂同区窗口;
    路点"中点"标记(网页路点行 ●中点): 标了任一点即切到路点级 ——
    回放走向中点前抢锁,带到其后第一个非标记点(退出段走完)才交,
    闸门/跨动作持锁自然衔接;都不标=上面那套整段互斥。
  - 对准闸门(三档):
      T0  gate.mode="off"   纯示教回放(极限节拍,盲放);
      T1  gate.mode="verify"(默认) 到观察位测一次码位置:
          Δ = p_base_now − p_base_ref ≤ 容差 → 直接过(~0.3-0.5s);
      T2  T1 超差时升级     按基座系 Δ 修正臂位后复测,最多 iterations 步;
          修正量 > max_corr 视为工装被撞 → 停线报警,不盲放。
    参考是"码在基座系的位置"(经手眼 X),与臂站哪里无关 → 用户改
    A1/B1/B3 的路点不影响参考有效性;Δ 差分还让 marker_size 的比例
    误差抵消(示教与运行同距离测量)。
    注意码是静止物:p_base 不随臂移动而变,T2 修正后基座系 Δ 不会
    缩小 —— 收敛判据用"相机系视差"(当前观感 vs 参考录制观感,
    对齐到位应≈0),由 ref 里的末端位姿按同一条链路反解得到。

  - 重锚回放(reanchor,闸门 → A2/B2/B4 的衔接): 闸门收敛后记
    Δ锚 = 当前末端 − 前一动作示教末点(= T2 修正量 + 回放残余),
    放置/取料动作的示教轨迹整体平移 Δ锚 后按笛卡尔逐点走。
    没有这一步,按示教关节角回放会把闸门修正"弹回"示教点,
    视觉校准等于白做。|Δ锚| < move.reanchor_min_mm 时退回关节回放。

  - 启动PBVS(gate.mode="startup",2026-11-09): 只在流程首个启用的
    闸门测一次(左右臂各测各的),收敛 Δ 立即重解成"平移后的关节"
    固化到本次运行(内存,不落盘),此后全部动作·全部轮次按平移关节
    回放,过程中的闸门一律跳过 —— 整机挪动/工装整体平移场景,
    一套示教一次找回。单站独立漂移不适用(用默认 verify 逐站修);
    左臂扫描吸取(scan_and_pick)自带视觉,不参与平移。

  - 启动误差跨臂共享(gate.share_startup,2026-12-01;仅裁剪方案的双臂
    整线): 右臂启动PBVS 定标出的刚体运动(Δ [+ 码转])按两臂基座系的
    固定关系换算到左臂基座系(URDF: 两臂 link0 同挂 waist_link,绕 X 差
    180° → x 同号、y/z 取反,见 _R2L_R),左臂首轮 A1 之前先等右臂量完
    再沿用 —— 左臂全部路点按同一物理位移重解(重解/FK 复核/失败停线与
    自测同一套),自身闸门按"启动PBVS已定标"跳过。右臂未定标(停用/无
    参考/Δ 在死区内)或没在跑(单臂测试)时左臂什么都不动,按自身 PBVS
    配置处理。按方案独立保存,默认关。

  - 校准期间左臂不动(gate.left_wait_cal,2026-12-03;仅裁剪方案的双臂整线):
    左臂线程首轮第一件事 = 等右臂启动PBVS 收尾(startup_done),连裁剪机构的
    启动回零/降中间点一起押后 —— 左臂/机构的大动作经机体传振,会扰了右臂
    在观察位的测码定标(一次性定标,Δ 进全程)。只等首轮一次,代价=冷启动多
    等一次校准,稳态节拍不变。右臂不做启动PBVS(非 startup/停用/无参考/没在
    跑/B2_pick 无路点)时左臂照常立即开跑。见 _wait_right_cal。

  - 校准期间左臂限速并行(gate.left_cal_speed_pct,2026-12-15;仅裁剪方案的双臂
    整线,且 left_wait_cal 未勾): 上一个开关的"折中版" —— 右臂启动PBVS 进行期间
    左臂不再干等,照常回 A1/扫描/吸取,但每一段下发的速度钳到 ≤ 该百分比(与全局
    速度取小;_cal_speed 是唯一入口: 关节回放/直线/重锚/吸取的笛卡尔段都走它)。
    右臂一收尾(startup_done)下一段起自动恢复原速。首轮三个时机跟着调:
      ① 裁剪升降台等校准收尾才降(机构动作不受臂速限制,单独隔振;1.7s,远早于
         臂到 A2,不占节拍);
      ② 沿用右臂启动误差(gate.share_startup)从"A1 之前"推迟到"吸完第①摞、去
         A2 放料之前" —— 视觉吸取自己定位袋,没校准也能吸;A2 是盲放托盘的示教
         点,共享开着就得带上 Δ 才去(见 _pick_pre_cal 之后的那次
         _adopt_shared_startup;共享没开则 A2 照示教位放、不等);
      ③ 校准前吸不到(没检到袋 / 候选袋直线规划不出且臂还没动)不急着挂起报警:
         等校准收尾、沿用 Δ 之后回校准好的 A1 重吸一次(_pick_pre_cal;靠
         _RetryPickAfterCal 从挂起点折回)。右臂没定标/重吸仍不成 → 照常挂起。
    右臂不做启动PBVS / 单臂左测时整套不生效(不限速、沿用时机照旧在 A1 之前)。
    默认 0=关,老方案逐位不变。

  - 左臂跳过视觉吸取(arms.armleft.skip_pick,2026-12-01;按方案保存,默认
    关): 裁剪/经典左臂循环里 A1 到位后不检测、不吸取,直接去 A2 —— 只测
    PBVS/放料位用。A2 处的"放料"只是断真空指令,令牌/机构时序不变。
    吸取的起止位没了,A1→A2 的关节回放改从 A1 位出发(12-01 FK 核算流水线4
    的点位: A1 在 A2 正上方,这是一次 ~24cm 的竖直下降(基座系 y
    +74→−168mm;y 才是上下高度轴),前后/左右偏差 ≤17/9mm)。开关关着=
    原调用不变。

  - 颠倒袋转正(arms.armleft.upright_fix,2026-12-07;按方案保存,默认关;
    **只在裁剪方案生效**): 料筐里个别袋"头尾颠倒"(同一面朝上、袋头朝下)。扫描时按 :7100 的袋头
    偏角判出来(head_dev_deg≈±180°,正立袋≈0°,见 pick_flow.bag_upside_down),
    吸取不变(吸嘴吸袋心,与朝向无关),**A2 点1→点2 这一段里只把 J7 转
    j7_deg(默认 −180°=J7 负向)**:J7 轴就是法兰/吸嘴轴,吸嘴位置一个微米
    不动,其余关节照示教插值 —— 不加点、不单独停顿、不改示教。点2 之后的
    路点带着同一偏置(吸着袋的全程保持转正后的方向),断真空后的下一次
    关节回放(回 A1)把 J7 转回示教值。只动 J7 不走直线规划,所以启动时与
    首次使用前各做一次自检(FK 证明只是绕吸嘴轴自转 + J7 在限位内)。
    腕部相机离吸嘴轴 ~89mm:转正后甩到吸嘴另一侧,A2 处的闸门测不到码 →
    转正的那一袋跳过闸门(见 _gate_or_skip)。经典流程(非裁剪)的 A2 是
    笛卡尔重锚回放,直线规划器带不了 180° 腕部自转 —— 那里不接(开关勾了
    也不转,就绪清单与网页都会说明)。

  - 裁剪机构方案(cfg.cutter.enabled,2026-11-11 流水线3): 中间件换成
    Jetson 裁剪机构(推杆+升降台,ws_control.py,cutter_client.py)。
    左臂每轮两吸两放两推: A1吸取位到位→自动视觉吸①→A2放料正上方
    (下降放料走示教路点)→(等右臂取走上轮两摞=EMPTY)→升降从最高点降
    middle_revs 圈到中间点→推杆联动1[异步,去程剪切①·回程升降到最低;
    同时本臂回去吸②]→等推回→A2放②→推杆联动2(剪切②·回程升降升到
    最高)→置 FILLED。A1=吸取位(到位即自动吸取,scan_and_pick
    from_current,不回放扫描/悬停位);A2=放料正上方(末点=对准观察位,
    闸门在 A2 段后,startup 首轮定标)。右臂循环编排不变: 等 FILLED→
    B1→B2 在最高点一次夹两摞→置 EMPTY→B3→B4入仓。
    左右工作区物理分离 → 中心互斥整体停用(●中点标记失效,⏱等待仍生效);
    启动时升降回零(升上限位钉停)一次,此后每轮第2推联动升限位自动重对齐。
    异常停线时给裁剪机构发全停(stop);软停则让当前动作自然走完。

  - 裁剪机构测试(start(only="cutter"),2026-11-25,网页「✂ 裁剪机构测试」):
    机械臂停用/不参与时单测机构。**编排代码一行不改** —— 仍是
    _loop_left_cutter / _loop_right、令牌、后台升降/推①/推②线程、料仓
    校验、轮次/软停/单步确认,只是两条臂线程换成 SimArmLoop: 凡"碰臂/
    相机"的原语(play_action 的关节段、视觉吸取、夹爪整形、对准闸门、回
    观察位)按"最近几次实拍里同一步的耗时中位数"睡过去占位
    (flow_runlog.build_arm_timing),机器人对象换成一碰就报错的替身
    (_SimRobot)。于是机构在该动的时刻动: 升降到中间点要等右臂"取走"、
    推①要等左臂"放好第1摞"且升降到位、推②完成置 FILLED 放行右臂 ——
    时序与真实流水线逐拍一致。吸盘电磁阀默认也只占位(勾"同步动作"才真动)。
    不需要连机器人/相机;前置检查只查裁剪机构(readiness_cutter_test)。

  - B4 分层放料(2026-12-10;右臂双仓投放的延伸): 料仓里第 2 摞要放在第 1 摞
    上方,同一个仓的 B4 下降放料分两层 —— **原点位=高位**(左仓=B4.waypoints,
    右仓=B4.bins.tail;也是不启用时的默认行为),『第 1 次(低位)』路点
    (B4_place.bins.low[仓],网页 B4 动作块里每仓一列单独示教/试跑)在启用后
    **每次到该仓的第 1 轮**走。左右仓各自启用(arms.armright.bins.two_level.
    L/R,默认关=原行为),双仓投放没启用时不生效。
    "到仓"按每仓轮数 K 分组,与切仓用同一个 K、同一套轮次序号(_drop_level):
    每 K 轮到一次仓,组的第 1 轮走低位、其余轮走高位原点位 —— K=2 时
    第 1、2 轮左仓,第 3、4 轮右仓,第 5、6 轮左仓,第 7、8 轮又到右仓,
    每一组的第 1 轮都是低位(2026-12-11 用户: 每次到仓都要分层 —— 两次到仓
    之间料会被取走;此前按"本次运行里该仓累计次数"算,第 2 次到仓就不再走
    低位,是错的)。仓选择锁定单仓时同样每 K 轮算到一次仓。低位未示教就
    启用 → 就绪清单拦住启动(运行到那一步才停的话料在爪里);启动PBVS 定标
    时勾了的仓低位路点一并重解。

  - 直线到达(actions.<动作>.linear,2026-12-10;默认关): 开了的动作不走关节
    插值,各路点按示教位姿走笛卡尔直线(_traj_linear → move_target,与吸取的
    下探/上抬同一原语)。关节插值在两点间走弧线 —— 右臂在料仓上方 J5≈-3°,
    B3 末点→B4 点几十毫米的下降要靠 J1/J4/J6 联动,末端会先向外拐;开直线后
    直上直下。路点已在当前位姿就跳过(零位移)。有闸门Δ锚时仍走重锚。

用户只需要在网页上"添加动作"(记录路点)和"记录对准参考",
本文件不接触任何具体点位。

运行日志(flow_runlog,logs/flow/run_*.log|.jsonl): 每次启动/试跑一册。
动作含开始·结束时间·耗时·速度%·路点数·起止位姿;运动段含耗时与到位
残差;闸门含每步测量与修正;循环含各 phase 耗时分解 —— 供节拍测算
与问题排查(jsonl 可直接脚本统计)。
"""
from __future__ import annotations

import math
import threading
import time
from collections import deque

import numpy as np

import alert_center
import flow_runlog
import flow_store
import intervention
import pick_store
import speed_store
import cutter_client
from cutter_client import CutterAborted, CutterError, CutterFlow
from cartesian import (cartesian_delta_move, plan_cartesian_path,
                       _R_to_quat as R_to_quat)
from depth_provider import DepthError, DepthSession, ensure_ros_env
from flow_align import MarkerFinder, measure_marker_base
from pick_flow import (PickUnreachableError, bag_upside_down, row_is_lower,
                       lift_replaces_bag_level,
                       lift_target, per_bag_residual,
                       quat_to_R, quat_to_rpy_deg, R_to_rpy_deg,
                       rpy_deg_to_R, same_pose, scan_once, T_from)
from robot_client import RobotError, TianlianRobot, pick_cartesian_kw


def _wrap180(deg: float) -> float:
    """角度差归一到 (-180, 180]。"""
    return (float(deg) + 180.0) % 360.0 - 180.0


def _Rz(deg: float) -> np.ndarray:
    """绕基座 Z 轴旋转矩阵(度)。"""
    return rpy_deg_to_R(0.0, 0.0, deg)


def _rotate_pose_about(pos, quat, center, dyaw_deg):
    """位姿绕 center(基座系 3D 点)转 dyaw_deg°(基座 Z)。

    仅 _Rz 特例保留;启动PBVS传播用 _rigid_pose(实测完整旋转,任意轴)。
    quat 传 [x,y,z,w] 占位(如 [0,0,0,1])可只算位置。
    返回 (新位置, 新姿态四元数)。"""
    R = _Rz(dyaw_deg)
    p = R @ (np.asarray(pos, float) - np.asarray(center, float)) \
        + np.asarray(center, float)
    q = R_to_quat(R @ quat_to_R(*[float(v) for v in quat]))
    return p, q


def _rigid_pose(pos, quat, center, R):
    """位姿按实测旋转矩阵 R(基座系)绕 center 做刚体变换。

    启动PBVS传播专用: 码/工装整体转了,转轴是什么就是什么(竖直面码
    绕自身法向转、台面工装绕竖直转,…),不再假设基座 Z —— 2026-11-18
    用户实测"应用的旋转轴不对"的修正: 旧版只取基座系 yaw 分量绕竖直
    轴转,竖直面码的 yaw 投影病态(假读数可达几十度)且轴假设也错。
    quat 传 [x,y,z,w] 占位可只算位置。返回 (新位置, 新姿态四元数)。"""
    c = np.asarray(center, float)
    p = np.asarray(R, float) @ (np.asarray(pos, float) - c) + c
    q = R_to_quat(np.asarray(R, float)
                  @ quat_to_R(*[float(v) for v in quat]))
    return p, q


def _rot_angle_axis(R):
    """旋转矩阵 → (角度°, 单位轴向量)。角度∈[0,180]。

    轴 = 反对称部分 v=[R32−R23, R13−R31, R21−R12](‖v‖=2sinθ);
    θ≈180° 时 v→0(该量级超上限必拒,仅展示用,取对角最大方向)。"""
    R = np.asarray(R, float)
    cos_h = (np.trace(R) - 1.0) / 2.0
    ang = math.degrees(math.acos(max(-1.0, min(1.0, cos_h))))
    v = np.array([R[2, 1] - R[1, 2], R[0, 2] - R[2, 0], R[1, 0] - R[0, 1]])
    n = float(np.linalg.norm(v))
    if n > 1e-9:
        return ang, v / n
    if ang < 1e-6:
        return 0.0, np.array([0.0, 0.0, 1.0])
    axis = np.zeros(3)
    axis[int(np.argmax(np.diag(R)))] = 1.0
    return ang, axis


def _yaw_base_ok(R) -> bool:
    """θ基座(measure_marker_base 的 yaw_base_deg = atan2(R[1,0],R[0,0]),
    即码 x 轴绕**基座 Z 轴**的方位角)是否有意义。

    ⚠ 臂基座系的轴(URDF y2_p_dt_710vg,12-01 核实): **y 才是上下高度轴**
    (左臂 +y 向上、右臂 +y 向下),z 是横向轴(左臂朝左、右臂朝右),x 是
    前后轴;两臂相机都从正上方看**平放**的码(光轴≈基座 ±y)。本文件更早
    注释里的"竖直面码/工具轴≈基座+Y 水平"叫错了,别被带偏。
    平放的码其 x 轴落在基座 x/z 平面里;当 x 轴≈基座 Z 轴(现场两块码都
    如此: 右臂 [0.02,-0.04,0.999])时 R[1,0]/R[0,0] 都≈0,atan2 的读数
    纯属噪声 —— 12-01 实测同一块没动的码,各次读到 +153.7°/+138.9°/
    +115°/+73°…。这种读数不能显示成"θ基座=…",更不能拿来分型("码真被
    转了")。判据: 码 x 轴在基座 x/y 平面上的投影长度 ≥0.5。R 缺失/形状
    不对按"可用"处理,不影响老流程。"""
    try:
        R = np.asarray(R, float)
        return math.hypot(R[1, 0], R[0, 0]) >= 0.5
    except Exception:                                    # noqa: BLE001
        return True


def _restrict_rot_axis(dR, ax_only: str):
    """把实测码姿态变化 dR 收成"只绕基座某轴"的旋转(gate.rot_axis,
    2026-12-01)。ax_only="x"|"y"|"z": 取旋转向量 ω=角度×单位轴 在该轴上
    的分量,其余轴丢弃;其余取值(含 "any")原样返回。返回 (dR, 角度°, 单位轴)。

    依据(臂基座系 y 是上下高度轴,见 _yaw_base_ok): 绕基座 Y 转 = 码在
    水平面内转了多少 = 整机停歪的朝向(=画面角,画面里看得最稳);绕 X/Z
    的分量是码平面的倾斜,小码远距时全是噪声(好几度)。调用方先收轴再判
    超上限 —— 被丢弃轴上的噪声读数既不传播也不该致停线。"""
    if dR is None:
        return None, None, None
    ang, axis = _rot_angle_axis(dR)
    ax_only = str(ax_only or "any").lower()
    if ax_only not in ("x", "y", "z"):
        return dR, ang, axis
    i = "xyz".index(ax_only)
    w_i = float(ang * axis[i])
    rpy = [0.0, 0.0, 0.0]
    rpy[i] = w_i
    unit = np.zeros(3)
    unit[i] = 1.0 if w_i >= 0 else -1.0
    return rpy_deg_to_R(*rpy), abs(w_i), unit


# ===========================================================================
# 两臂基座系的固定关系(2026-12-01,启动误差跨臂共享用)
# ===========================================================================
# 权威来源 = URDF y2_p_dt_710vg_description: left/right_tl_robot_link0 都以
# fixed 关节挂在同一个 waist_link 上,相对位姿恒定(不随升降/俯仰变):
#   left  xyz=[0.015073, +0.015, 0.315]  rpy=[+90°, 0, 180°]
#   right xyz=[0.015073, -0.015, 0.315]  rpy=[-90°, 0, -180°]
# 两系相差绕 X 轴 180°:
#   向量  v_L = _R2L_R @ v_R              (x 同号,y/z 取反)
#   点    p_L = _R2L_ORG + _R2L_R @ p_R   (右基座原点在左系 = z 低 30mm)
# (URDF 右臂 rpy 只存了 4 位小数,与严格值差 <1e-5 rad,60mm Δ 上 <0.001mm。)
# 可直接用于网页"基座系"里的量(Δ / 参考码位置 / ΔR): 12-01 实测 :8000
# 上报位姿与 DT 模型 FK 逐点一致(两臂路点/参考/观察位 30+ 点,≤0.02mm、
# ≤0.01°),即上报系就是 URDF 的 *_tl_robot_link0 系;两臂参考码法线经本
# 变换换算后同向(点积 0.999)、位置同落左臂 -Y 侧的共同工作区 —— 不取反
# 则两者相反,故右臂 Δ 绝不能原样照搬给左臂。
_R2L_R = np.diag([1.0, -1.0, -1.0])
_R2L_ORG = np.array([0.0, 0.0, -0.03])


def _right_motion_to_left(ap: dict) -> dict:
    """右臂启动定标"实际应用的刚体运动"(右基座系)→ 左基座系。

    ap = ArmLoop._startup_applied: off=平移 Δ;dR/dtheta/daxis=码转
    (dR=None 即无旋转);pivot=参考码位置(旋转中心)。同一物理运动在两系
    间是相似变换: 平移与转轴按向量换算,旋转矩阵共轭 ΔR_L=R·ΔR_R·Rᵀ
    (角度不变),转动中心按点换算。与 _rigid_pose 的"绕 pivot 转 + off
    平移"复合是精确的 —— 对任意右系点 p,左系点 q=ORG+R·p 满足
      ORG + R·(pivot_R + dR_R·(p − pivot_R) + off_R)
        = pivot_L + dR_L·(q − pivot_L) + off_L
    所以左臂路点得到的恰是同一刚体位移。"""
    R = _R2L_R
    dR = ap.get("dR")
    rot = dR is not None
    return {
        "off": R @ np.asarray(ap["off"], float),
        "dR": (R @ np.asarray(dR, float) @ R.T) if rot else None,
        "dtheta": ((float(ap["dtheta"])
                    if ap.get("dtheta") is not None else None)
                   if rot else None),
        "daxis": ((R @ np.asarray(ap["daxis"], float))
                  if rot and ap.get("daxis") is not None else None),
        "pivot": (None if ap.get("pivot") is None else
                  _R2L_ORG + R @ np.asarray(ap["pivot"], float)),
        "src": str(ap.get("src") or ""),
        # 右臂原值(mm),只给日志/提示核对换算用,不参与重解
        "src_off_mm": [round(float(v) * 1000.0, 2) for v in ap["off"]],
    }


def _roll_tool_quat(quat, deg):
    """工具系自转 deg°(绕工具自身 Z 轴,右乘)—— 只动腕部自转角,
    进给方向(工具轴指向)一个分量都不动,法兰中心在工具轴上位置也不动。
    2026-11-18 实机数据: 相机光轴与工具Z夹角仅 1.5°(az=0.9997),
    画面角差 ≈ 工具自转角,绕基座 Z 修会把水平的工具轴甩出去(修正不对
    的根因),改为纯工具自转。返回新姿态四元数 [x,y,z,w]。"""
    return R_to_quat(quat_to_R(*[float(v) for v in quat]) @ _Rz(deg))


# ===========================================================================
# 颠倒袋转正(2026-12-07,arms.armleft.upright_fix): A2 点1→点2 这一段里只转 J7
# ===========================================================================
# fk 响应没带关节限位时的兜底(y2_p_dt_710vg: joint7 ±3.124139rad = ±179°)。
# 正常情况 ik_helper 的 fk 响应直接带 URDF 限位,用不到它。
J7_LIMIT_FALLBACK_DEG = 179.0


def _j7_fixed_wps(wps: list, base: int, fix_deg: float):
    """自第 2 个路点(整动作绝对序号 ≥1,即 base+本段下标 ≥1)起给 J7 加
    fix_deg,返回 (新路点表, 改了几处)。

    点1 不动: J7 的转动全部落在 点1→点2 这一段里(其余关节照示教插值)。
    之后的路点(点3…)带同一偏置 —— 吸着袋的全程腕部保持转正后的方向,直到
    断真空后下一次不带偏置的关节回放(回 A1)把 J7 转回示教值。
    不改入参(配置里的路点字典、启动PBVS 的平移关节表都是共享的): 改过的
    点换成新字典,并记私有键 _j7_fix,重锚段(笛卡尔)据此把目标姿态也绕
    工具Z 转过去 —— 否则 IK 会把 J7 原路转回去,把袋拧回颠倒。"""
    out, n = [], 0
    for i, w in enumerate(wps):
        if base + i < 1:
            out.append(w)
            continue
        q = [float(v) for v in w["joints_deg"]]
        if len(q) != 7:
            raise ValueError(f"颠倒袋转正: 路点关节角是 {len(q)} 个,不是 7 个"
                             " —— 该方案不是 7 轴臂的路点")
        q[6] += float(fix_deg)
        nw = dict(w)
        nw["joints_deg"] = q
        nw["_j7_fix"] = float(fix_deg)
        out.append(nw)
        n += 1
    return out, n


def j7_fix_check(arm: str, wps: list, base: int, fix_deg: float):
    """颠倒袋转正自检(动臂之前做: 启动时对示教路点、首次使用时对本次实际
    下发的路点各一次)。返回 None = 通过,否则返回不通过的原因。

    ① FK 几何: 路点 J7 加 fix_deg 后,法兰位置应与示教一致(<0.5mm),姿态
       变化应恰好是绕工具Z(吸嘴轴)自转 fix_deg(矩阵残差 <0.01 ≈ 0.6°)。
       注意"位置不变"本身证明不了轴 —— 任何转动关节其子坐标系原点都在轴
       上,所以轴也要核。前提来自 URDF(joint7 轴 = 法兰Z;12-07 用
       tl_kinematics 实测 J7 单独变化 180° 时法兰位置变化 0.000µm、姿态
       恰为绕工具Z 转 180.000°),换臂型/换 URDF 后由这里拦住。
    ② 限位: 加转角后的各关节仍在 URDF 限位内(J7 是 ±179°: 示教 J7<+1°
       时再减 180° 就出界 —— 与其让控制器中途卡在限位上,不如出发前说清楚)。
    逆解环境不可用等抛 RobotError,由调用方转成提示。"""
    fix_deg = float(fix_deg)
    for i, w in enumerate(wps):
        if base + i < 1:
            continue                            # 点1 不带偏置,不用查
        q0 = [float(v) for v in w["joints_deg"]]
        q1 = list(q0)
        q1[6] += fix_deg
        f0 = plan_cartesian_path(arm, q0, op="fk")
        f1 = plan_cartesian_path(arm, q1, op="fk")
        tag = f"{arm} 点{base + i + 1}"
        dpos = float(np.linalg.norm(np.array(f1["pos_m"], float)
                                    - np.array(f0["pos_m"], float))) * 1000.0
        if dpos > 0.5:
            return (f"{tag} J7{fix_deg:+.0f}° 后法兰位置偏了 {dpos:.1f}mm —— "
                    "与 J7 轴=吸嘴轴 不符(臂型/URDF 变了?),不能这样转正")
        R0 = quat_to_R(*[float(v) for v in f0["quat"]])
        R1 = quat_to_R(*[float(v) for v in f1["quat"]])
        resid = float(np.linalg.norm(R0.T @ R1 - _Rz(fix_deg)))
        if resid > 0.01:
            return (f"{tag} J7{fix_deg:+.0f}° 后姿态不是绕吸嘴轴自转 "
                    f"{fix_deg:+.0f}°(残差 {resid:.3f}) —— 不能这样转正")
        lower = [float(v) for v in (f1.get("joint_lower_deg") or [])]
        upper = [float(v) for v in (f1.get("joint_upper_deg") or [])]
        if len(lower) >= 7 and len(upper) >= 7:
            for j in range(7):
                if q1[j] < lower[j] - 0.01 or q1[j] > upper[j] + 0.01:
                    return (f"{tag} J7{fix_deg:+.0f}° 后关节 J{j + 1}={q1[j]:.1f}° "
                            f"超出限位 [{lower[j]:.0f}, {upper[j]:.0f}]° —— "
                            "重新示教 A2 该点,或减小转正角度")
        elif abs(q1[6]) > J7_LIMIT_FALLBACK_DEG:
            return (f"{tag} J7{fix_deg:+.0f}° 后 J7={q1[6]:.1f}° 超出 "
                    f"±{J7_LIMIT_FALLBACK_DEG:.0f}° —— 重新示教 A2 该点,"
                    "或减小转正角度")
    return None


def upright_fix_preflight(cfg: dict):
    """启动自检(FlowRunner.start 调): 颠倒袋转正开着、且本次真会用到(左臂
    跑、没跳过吸取、A2≥2 点)时,提前核对 A2 各路点加转角后的几何与限位。
    返回 None = 通过/用不到;否则返回原因(转成"前置检查未通过",开跑前
    就拦住 —— 那时手上没袋,比吸了一袋颠倒袋停在 A1 再报错强得多)。"""
    la = cfg["arms"]["armleft"]
    u = la.get("upright_fix") or {}
    if not u.get("enabled") or la.get("skip_pick"):
        return None
    wps = la["actions"]["A2_place"]["waypoints"]
    if len(wps) < 2:
        return None                # 就绪清单已提示"无处可转",不算阻断
    try:
        why = j7_fix_check("armleft", wps, 0, float(u.get("j7_deg", -180.0)))
    except RobotError as e:
        return (f"颠倒袋转正自检做不了(正运动学不可用): {e} —— 检查逆解环境,"
                "或先取消左臂『颠倒袋自动转正』")
    return f"颠倒袋转正自检未过: {why}" if why else None


class _Abort(Exception):
    """软停(段边界)。"""


class _RetryPickAfterCal(Exception):
    """『校准期间左臂限速并行』专用内部控制流(2026-12-15,不是故障): 校准前
    吸取没成(没检到袋 / 候选袋直线规划不出且臂还没动)时,从挂起点折回
    ArmLoop._pick_pre_cal —— 由它等右臂校准收尾、沿用 Δ 后回校准好的 A1 重吸。
    只在 _pre_cal_retry 置位期间抛,也只由 _pick_pre_cal 接;漏出去会被当
    普通异常停线(看得见,不会悄悄吞掉)。"""


class FlowError(RuntimeError):
    """启动前置检查失败(消息面向用户)。"""


class FlowStartBlocked(FlowError):
    """启动被前置检查拦下、流水线没起来(2026-12-09)。拦下的是"裁剪机构连不上"
    时 FlowRunner.start 已另发一条警报(手动启动的带「重新启动」入口)。"""

    def __init__(self, msg: str, cutter: bool = False):
        super().__init__(msg)
        self.cutter = bool(cutter)      # True = 拦下的是裁剪机构(已另发警报)


def _is_push_stall(err) -> bool:
    """裁剪机构错误是不是"推杆去程没推到底"(cutter_client.CutterStall)。
    按类名兜底: cutter_client 里这个类还没落盘/改了名也不报错。"""
    cls = getattr(cutter_client, "CutterStall", None)
    if isinstance(cls, type) and issubclass(cls, CutterError):
        return isinstance(err, cls)
    return type(err).__name__ == "CutterStall"


def _cutter_stall(err) -> bool:
    """"推杆去程没推到底"里**可以直接重发**的那一种(Jetson 降速重推后仍没到
    左限位)。只认 lift_moved=False(Jetson 新版): 抛出时推杆已自动退回原位、本轮
    联动的升降腿没执行、托盘上的料还在 —— 机构状态确定,「继续」直接重发那一推
    即可,不用人工复位升降台。
    lift_moved=True(Jetson 旧版的兜底识别: 联动已走完、升降已动过)= "这一推做完了
    但没剪到底",不能当没发生过重发 —— 按普通故障走(人工确认后再继续),文案里
    加一句 _stall_hint 提醒这一摞可能没剪透。"""
    return _is_push_stall(err) and getattr(err, "lift_moved", None) is False


def _stall_hint(err) -> str:
    """走普通故障的"推杆没推到底"(升降已动过)的补充提示 —— 别写成"升降没动"。"""
    if not _is_push_stall(err) or _cutter_stall(err):
        return ""
    return ("。⚠ 这是推杆去程没推到底(联动已走完、升降已动过): 这一摞可能没剪透,"
            "请人工确认或补剪")


# ===========================================================================
# 相机会话池: 左臂扫描要深度(持有租约跨循环),对准测量只要彩色(免租约)
# ===========================================================================
class FlowCameras:
    def __init__(self):
        self._sessions: dict[str, DepthSession] = {}
        self._lock = threading.Lock()
        # 按角色分锁(2026-12-14): 左相机后台预热深度(1.5~4.7s)期间,
        # 右臂启动PBVS 调 get("right") 不被左相机堵住; 同角色并发
        # (后台预热 + 首次扫描)仍在同一把锁上串行并复用同一会话。
        self._role_locks: dict[str, threading.Lock] = {}
        # 关闭代数(按角色): shutdown()/yield_lease() 对被关闭的角色递增,防止
        # 停线时正在 start() 的后台预热返回后把会话塞回池里造成深度租约泄漏。
        # 按角色记(2026-12-16): 停线时保留的角色(见 shutdown 的 keep)不递增,
        # 途中正在建的那个会话建完照常入池、一并保留。
        self._gens: dict[str, int] = {}

    def _lock_of(self, role: str) -> threading.Lock:
        with self._lock:
            lk = self._role_locks.get(role)
            if lk is None:
                lk = threading.Lock()
                self._role_locks[role] = lk
            return lk

    def get(self, role: str, need_depth: bool = False) -> DepthSession:
        with self._lock_of(role):
            with self._lock:
                s = self._sessions.get(role)
                gen = self._gens.setdefault(role, 0)
            if s is not None and s.is_running:
                if need_depth and not s._lease_ok:   # 彩色会话升级为深度会话
                    s.stop()
                    with self._lock:
                        if self._sessions.get(role) is s:
                            self._sessions.pop(role, None)
                    s = None
                elif not s.alive or s.color_age_s > 5.0:
                    # hub 重启相机后本进程订阅偶发掉匹配、或 spin 线程死于
                    # wait set 竞态:帧停更/自旋死即重建
                    # (2026-10-20 现场: left 停更 10min,is_running 仍 True;
                    #  2026-10-21: spin 死后 is_running 同样仍 True)
                    try:
                        s.stop()
                    except Exception:                 # noqa: BLE001
                        pass
                    with self._lock:
                        if self._sessions.get(role) is s:
                            self._sessions.pop(role, None)
                    s = None
                else:
                    return s
            ensure_ros_env()
            s = DepthSession(role, client_prefix="webapp_flow_")
            s.start(need_depth=need_depth)       # 失败抛 DepthError
            with self._lock:
                if self._gens.get(role, 0) != gen:
                    stale = True
                else:
                    self._sessions[role] = s
                    stale = False
            if stale:
                try:
                    s.stop()
                except Exception:                     # noqa: BLE001
                    pass
                raise DepthError("相机会话已被关闭")
            return s

    @staticmethod
    def _keepable(s) -> bool:
        """停线后还值不值得留着: 持有租约、自旋线程活着、彩色和对齐深度帧都在
        更新(即 get() 的复用判据,外加租约与深度帧)。停更的会话留着只会占着
        租约让 hub 空转重连,照常放掉 —— hub 会把相机按纯彩色重启。"""
        try:
            return bool(getattr(s, "_lease_ok", False) and s.is_running
                        and s.alive and s.color_age_s <= 5.0
                        and getattr(s, "depth_age_s", 0.0) <= 5.0)
        except Exception:                             # noqa: BLE001
            return False

    def shutdown(self, keep: tuple = ()):
        """停掉池里的会话并释放深度租约。keep 里的角色例外: 会话若仍可用
        (_keepable)就连同租约、心跳原样留在池里,下次 get() 直接复用 ——
        hub 不必再重启相机管线(2026-12-16: 每换一次租约持有者 hub 都把相机
        重启一遍,左相机带深度重启偶发起不来,一卡住只能重插相机)。"""
        keep = tuple(keep or ())
        with self._lock:
            drop = []
            for r, s in list(self._sessions.items()):
                if r in keep and self._keepable(s):
                    continue
                self._sessions.pop(r, None)
                drop.append(s)
            for r in self._gens:
                if r not in keep:
                    self._gens[r] += 1
        for s in drop:
            try:
                s.stop()
            except Exception:                         # noqa: BLE001
                pass

    def yield_lease(self, role: str):
        """让出某个角色的深度租约(物料检测页要建自己的深度会话时由 app.py
        调用): 停掉本池里该角色持有租约的会话;只订彩色的会话不占租约,不动。"""
        with self._lock:
            s = self._sessions.get(role)
            if s is None or not getattr(s, "_lease_ok", False):
                return
            self._sessions.pop(role, None)
            self._gens[role] = self._gens.get(role, 0) + 1
        try:
            s.stop()
        except Exception:                             # noqa: BLE001
            pass

    def peek(self, role: str, need_depth: bool = False):
        """看一眼池里该角色有没有现成可复用的会话(不建、不改)。"""
        with self._lock:
            s = self._sessions.get(role)
        if s is None or not s.is_running:
            return None
        if need_depth and not getattr(s, "_lease_ok", False):
            return None
        if not s.alive or s.color_age_s > 5.0:
            return None
        return s

    # scan_once 需要的 provider 形状(start_session/session)
    def as_pick_provider(self, role: str):
        outer = self

        class _Adapter:
            def start_session(self, r, **kw):
                return outer.get(r, need_depth=True)

            @property
            def session(self):
                with outer._lock:
                    return outer._sessions.get(role)
        return _Adapter()


# ===========================================================================
# 中间件令牌 + 中心共享区
# ===========================================================================
class Handoff:
    def __init__(self, runner):
        self._cond = threading.Condition()
        self.fixture = "EMPTY"            # EMPTY / FILLED
        self.center_owner: str | None = None
        self.center_wp_level = False      # 锁=路点级(中点标记)还是整段级
        self._runner = runner

    @property
    def center_enabled(self) -> bool:
        """中心互斥总开关。裁剪机构方案(cfg.cutter.enabled)左右臂工作区
        物理分离(左半边/右半边,2026-11-11 流水线3),中心锁整体停用 ——
        enter/wait 直接放行,路点"中点"标记随之失效(不抢不交)。"""
        return not bool((self._runner.cfg.get("cutter") or {}).get("enabled"))

    def set_filled(self, by: str):
        with self._cond:
            self.fixture = "FILLED"
            self._cond.notify_all()
        self._runner.note(f"中间件 ← FILLED(由 {by} 放料)")
        self._runner.runlog.event("handoff", by, fixture="FILLED")

    def set_empty(self, by: str):
        with self._cond:
            self.fixture = "EMPTY"
            self._cond.notify_all()
        self._runner.note(f"中间件 → EMPTY(由 {by} 取走)")
        self._runner.runlog.event("handoff", by, fixture="EMPTY")

    def wait_fixture(self, want: str, loop: "ArmLoop"):
        with self._cond:
            while self.fixture != want:
                if self._runner.abort_event.is_set():
                    raise _Abort()
                loop.set_phase(f"wait_{want.lower()}")
                self._cond.wait(timeout=0.5)

    def enter_center(self, loop: "ArmLoop", wp_level: bool = False):
        if not self.center_enabled:            # 裁剪方案: 半区分离,无中心锁
            return
        if self.center_owner == loop.arm:      # 已自持(center_serialize 的
            return                             # A1),防自等死锁
        with self._cond:
            while self.center_owner is not None:
                if self._runner.abort_event.is_set():
                    raise _Abort()
                loop.set_phase("wait_center")
                self._cond.wait(timeout=0.5)
            self.center_owner = loop.arm
            self.center_wp_level = wp_level
        self._runner.runlog.event("handoff", loop.arm, center="acquire")

    def wait_center_free(self, loop: "ArmLoop"):
        if not self.center_enabled:            # 裁剪方案: 直接放行
            return
        with self._cond:
            while self.center_owner is not None:
                if self._runner.abort_event.is_set():
                    raise _Abort()
                loop.set_phase("wait_center")
                self._cond.wait(timeout=0.5)

    def exit_center(self, arm: str):
        with self._cond:
            if self.center_owner == arm:
                self.center_owner = None
                self.center_wp_level = False
                self._cond.notify_all()
                self._runner.runlog.event("handoff", arm, center="release")


# ===========================================================================
# 单臂循环
# ===========================================================================
class ArmLoop:
    # 真跑: 不加标记。裁剪机构测试用子类 SimArmLoop(SIM=True): 动作日志行
    # 带〔臂占位〕前缀、action 事件 mode="sim" —— 事后翻日志分得清哪些
    # "臂动作"其实只是按时长睡了一觉
    SIM = False
    SIM_TAG = ""

    def __init__(self, runner: "FlowRunner", arm: str):
        self.runner = runner
        self.robot: TianlianRobot = runner.robot
        self.arm = arm
        self.side = "left" if arm == "armleft" else "right"
        self.log: deque = deque(maxlen=300)
        self.phase = "idle"
        self.error: str | None = None
        self.cycles = 0
        self.cycle_ts: list[float] = []             # 最近 20 次循环耗时
        self.phase_times: dict[str, float] = {}     # 各步最近一次耗时
        self._phase_t0 = time.time()
        self._cycle_t0 = None
        self.last_cycle_rec: dict | None = None   # 最近一次 cycle 事件(轮次汇总)
        # 重锚回放状态(见模块头): _taught_end_pos = 刚回放动作的示教
        # 末点(基座系),_gate_offset = 闸门收敛后的平移量(reanchor 动作消费)
        self._taught_end_pos: list | None = None
        self._gate_offset: np.ndarray | None = None
        # 启动PBVS(gate.mode=startup): 首个启用的闸门收敛后 Δ 定标,
        # 全臂动作路点平移重解成关节存 _shifted_wps(仅本次运行);
        # _startup_delta 非 None(含 Δ≈0)即后续闸门全跳过。
        # 双仓动作左右两套路点各重解一份,键=(动作名, 仓)
        self._startup_delta: np.ndarray | None = None
        self._shifted_wps: dict[tuple, list] | None = None
        # 启动模式实测的基座系码位移 d=p_now−p_ref(比 Δ锚干净,见
        # _latch_startup_delta 的说明);每次闸门测量都会刷新
        self._startup_meas_d: np.ndarray | None = None
        # 同一次测量的基座系码角差(工件真实转角,与臂到位无关)与
        # 参考码位置(旋转传播的转动中心);旋转修正 2026-11-18
        self._startup_meas_dtheta: float | None = None
        self._startup_meas_dR: np.ndarray | None = None
        self._startup_meas_daxis: np.ndarray | None = None
        self._startup_rot_warned = False
        self._startup_meas_marker: np.ndarray | None = None
        # 定标成功后"实际应用的刚体运动"(off/dR/dtheta/daxis/pivot/src,均
        # 本臂基座系);None=本次没定标。跨臂共享时给对臂沿用
        # (_adopt_shared_startup / _right_motion_to_left,2026-12-01)
        self._startup_applied: dict | None = None
        # 本臂启动PBVS 尝试收尾(定标成功/停用/无参考/失败都算)即置位 ——
        # 裁剪方案里另一臂等它决定沿不沿用(gate.share_startup)
        self.startup_done = threading.Event()
        # 本轮循环的日志累积(循环起点重置,_mark_cycle 汇总落盘)
        self._cycle_phases: list[list] = []        # [[phase, 耗时s], ...]
        self._cycle_actions: list[dict] = []
        self._cycle_gates: list[dict] = []
        # 颠倒袋转正(arms.armleft.upright_fix,2026-12-07):
        #   _bag_j7_deg  当前吸着的这袋要补的 J7 转角(吸取时按袋头朝向定,
        #                0=不转),由紧接着的 A2 回放消费、用完清零;
        #   _j7_checked  本次运行的自检已过(只做一次,见 _j7_fix_selftest)。
        self._bag_j7_deg = 0.0
        self._j7_checked = False
        # 单臂测试(start(only=...)): 只跑 1 个循环自动停,不等另一臂令牌
        self.single_shot = False
        # 轮次(start(rounds=N)): 该臂跑满 N 个循环后自动停;None=连续
        self.max_cycles = None
        # 校准期间左臂限速并行(gate.left_cal_speed_pct,2026-12-15):
        #   _cal_note  0=还没限过速 1=已提示"校准期间限速" 2=已提示"恢复原速"
        #              (两条提示各只出一次,看日志知道哪几段被钳了)
        #   _pre_cal_retry  True=正在做"校准前吸取": 这期间没检到袋/规划不出
        #              不挂起,抛 _RetryPickAfterCal 折回 _pick_pre_cal(见那里)
        self._cal_note = 0
        self._pre_cal_retry = False

    # ------------------------------------------------------------ 基础
    def _cal_speed(self, speed) -> int:
        """下发给臂的速度经『校准期间左臂限速』钳位: 右臂启动PBVS 进行中,左臂
        每一段取 min(原速, 上限);不在窗口内(或本功能没开/本臂不适用)原样返回。
        左臂所有会动的东西都从这里取速度 —— 关节回放(play_action)、笛卡尔
        直线(move_target: 吸取下探/上抬/回位、过渡点、『直线到达』、重锚)。
        测试替身 runner 没有.cal_speed_cap 时视为不限速。"""
        try:
            spd = int(speed)
        except (TypeError, ValueError):
            spd = 15
        fn = getattr(self.runner, "cal_speed_cap", None)
        cap = fn(self.arm) if callable(fn) else None
        if not cap:
            if self._cal_note == 1:
                self._cal_note = 2
                self.say("右臂启动PBVS 已收尾 —— 左臂从下一段起恢复原速")
            return spd
        if self._cal_note == 0:
            self._cal_note = 1
            self.say(f"🐢 校准期间左臂限速: 右臂启动PBVS 收尾前,左臂各段速度"
                     f" ≤{int(cap)}%(『校准期间左臂不动』未勾选,左臂并行动作)")
        return min(spd, int(cap))

    def _cal_source(self):
        """『校准期间左臂限速并行』的作用对象: 本次会做启动PBVS 的右臂循环
        (FlowRunner.cal_source);本功能没开/右臂不做定标 → None。"""
        fn = getattr(self.runner, "cal_source", None)
        return fn() if callable(fn) else None
    def say(self, msg: str):
        self.log.append(f"[{time.strftime('%H:%M:%S')}] {msg}")
        self.runner.runlog.line(f"[{self.arm}] {msg}")

    def set_phase(self, phase: str):
        now = time.time()
        if self.phase == phase:
            return            # 同相位重入(wait_fixture 0.5s 轮询)不改
        if self.phase:        # 起点 —— 否则长等待只记末次 0.5s,等待时长
            dur = round(now - self._phase_t0, 2)   # 被漏记(11-12 实跑踩过)
            self.phase_times[self.phase] = dur
            if self._cycle_t0 is not None:
                self._cycle_phases.append([self.phase, dur])
        self._phase_t0 = now
        self.phase = phase
        self.runner.runlog.event("phase", self.arm, phase=phase)

    def check_abort(self):
        if self.runner.abort_event.is_set():
            raise _Abort()
        self.runner._step_gate(self)

    def run(self):
        try:
            self._loop()
        except _Abort:
            self.set_phase("aborted")
            self.say("⛔ 软停(段边界),臂停在当前位")
            self.runner.note(f"{self.arm} 软停")
            self.runner.runlog.event("arm_end", self.arm, status="aborted",
                                     pose=self._pose_snap())
        except (RobotError, DepthError, ValueError, FileNotFoundError) as e:
            self.set_phase("failed")
            self.error = str(e)
            self.say(f"✗ 失败: {e}")
            self.runner.runlog.event("arm_end", self.arm, status="failed",
                                     error=str(e), pose=self._pose_snap())
            # 单臂失败 → 全线停。停线本身也发一条警报(横幅+webhook,2026-12-09):
            # 人不在屏幕前也知道线停了;失败前已经为同一件事发过信号的(袋不可达·
            # 深度基准护栏 PickUnreachableError.signal)不重复发
            self.runner.abort(str(e), alarm=not getattr(e, "signal", None))
        except Exception as e:                      # noqa: BLE001
            self.set_phase("failed")
            self.error = f"{type(e).__name__}: {e}"
            self.say(f"✗ 异常: {self.error}")
            self.runner.runlog.event("arm_end", self.arm, status="failed",
                                     error=self.error, pose=self._pose_snap())
            self.runner.abort(self.error, alarm=True)
        finally:
            self.runner.handoff.exit_center(self.arm)

    def run_once(self, action: str, bin: str = "L", low: bool = False):
        """单动作试跑(网页『▶试跑』):异常处理与循环同款。
        bin=L/R=双仓动作试跑哪一仓的路线(非双仓动作忽略)。
        low(2026-12-10,仅 B4_place 分层放料): True=试跑该仓『第 1 次(低位)』
        那套路点;False=原点位(高位)。试跑是一次性的临时 ArmLoop,不看投放
        计数 —— 走哪套由按钮所在列决定。其它动作忽略。"""
        try:
            self.play_action(action, bin=bin, level=1 if low else 2)
        except _Abort:
            self.set_phase("aborted")
            self.say("⛔ 试跑软停,臂停在当前位")
        except (RobotError, DepthError, ValueError, FileNotFoundError) as e:
            self.set_phase("failed")
            self.error = str(e)
            self.say(f"✗ 试跑失败: {e}(臂停在当前位)")
        except Exception as e:                      # noqa: BLE001
            self.set_phase("failed")
            self.error = f"{type(e).__name__}: {e}"
            self.say(f"✗ 异常: {self.error}")
        finally:
            self.say("—— 试跑结束 ——")
            if isinstance(self.runner.runlog, flow_runlog.RunLogger):
                self.runner.runlog.close(f"试跑 {action} 结束")

    def _pose_snap(self) -> dict | None:
        """动作/异常边界的位姿快照(本臂基座系)—— 排查与日后双臂
        基座系标定用;读失败返回 None,绝不上抛。"""
        try:
            p = self.end_pose()
            return {"pos_mm": [round(v * 1000.0, 1) for v in p["position"]],
                    "quat": [round(v, 4) for v in p["orientation"]],
                    "joints_deg": [round(v, 2) for v in self.q_deg()]}
        except Exception:                               # noqa: BLE001
            return None

    # ------------------------------------------------------------ 读臂
    def end_pose(self) -> dict:
        p = self.robot.get_end_poses().get(self.arm) or {}
        pos, quat = p.get("position"), p.get("orientation")
        if not pos or not quat:
            raise RobotError("末端位姿读取失败(臂未上电?)")
        return {"position": [float(v) for v in pos],
                "orientation": [float(v) for v in quat]}

    def q_deg(self) -> list:
        # 桥缓存优先(100Hz,毫秒级);DDS 风暴期 :8000 读角一半概率 ~3s,
        # 每动作 2~4 次读角全是死等(2026-11-05 A2_place 42.5s 的次要来源)
        q = self.robot.get_joint_angles_fast(self.arm)
        if not q:
            raise RobotError("关节角读取失败")
        return [float(v) for v in q]

    # ------------------------------------------------------------ 双仓
    def _bins_on(self) -> bool:
        """右臂双仓投放启用(arms.armright.bins.enabled)。"""
        return (self.arm == "armright"
                and bool((self.runner.cfg["arms"].get("armright")
                          .get("bins") or {}).get("enabled")))

    def _cur_bin(self, name: str | None = None) -> str:
        """本轮循环投放仓: bins.only="L"/"R"=锁定只跑该仓(示教/验证
        单仓用);否则每 rounds_per 轮切一仓交替(L→R→L→…)。
        cycles=已完成循环数(本轮开始时),第 1 轮 cycles=0 → 前进左仓。
        双仓停用/动作不支持 → 恒 "L"(原单仓行为)。"""
        if not self._bins_on():
            return "L"
        if name is not None and name not in flow_store.BIN_ACTIONS:
            return "L"
        bcfg = self.runner.cfg["arms"]["armright"].get("bins") or {}
        only = str(bcfg.get("only", "auto") or "auto")
        if only in ("L", "R"):
            return only
        k = int(bcfg.get("rounds_per", 2) or 2)
        return "L" if (self.cycles // k) % 2 == 0 else "R"

    def _effective_wps(self, act: dict, bin: str) -> list:
        """双仓动作的有效回放路点(共享前缀+对应仓尾段,见 flow_store)。"""
        return flow_store.effective_waypoints(act, bin)

    # ---------------------------------------------------------- 分层放料
    def _two_level_on(self, bin: str) -> bool:
        """B4 分层放料开关(arms.armright.bins.two_level[bin])。双仓投放没
        启用 → 恒关(B4 不分仓,也就没有"某仓的第 2 次"这回事)。"""
        if not self._bins_on():
            return False
        tl = ((self.runner.cfg["arms"]["armright"].get("bins") or {})
              .get("two_level") or {})
        return bool(tl.get(bin))

    def _group_k(self) -> int:
        """每仓轮数 K(arms.armright.bins.rounds_per,至少 1): 切仓(_cur_bin)与
        "每次到仓"(_drop_level)共用同一个 K、同一套轮次序号。"""
        bcfg = self.runner.cfg["arms"].get("armright", {}).get("bins") or {}
        try:
            return max(1, int(bcfg.get("rounds_per", 2) or 2))
        except (TypeError, ValueError):
            return 2

    def _drop_level(self, bin: str) -> int:
        """本仓这一轮投放该走哪一层(高度层号): 1=『第 1 次(低位)』路点 /
        2=高位=原点位。开关没开 → 恒 2(原行为)。
        开着: **每次到仓**的第 1 轮走 1,同一组里其余轮走 2 —— 到仓按每仓
        轮数 K 分组(与切仓同一个 K、同一个轮次序号 self.cycles,本轮开始时
        已完成的循环数): cycles % K == 0 即这一组的第一轮。K=2 + 轮次 8 就是
        第 1、2 轮左仓 低/高,第 3、4 轮右仓 低/高,第 5、6 轮左仓 低/高,
        第 7、8 轮右仓 低/高(2026-12-11 用户: 每次到仓都要分层,两次到仓之间
        料会被取走 —— 不再按本次运行累计次数算)。仓选择锁定单仓时同样
        每 K 轮算到一次仓。"""
        if not self._two_level_on(bin):
            return 2
        return 1 if self.cycles % self._group_k() == 0 else 2

    def _play_level(self, name: str, bin: str, level) -> int:
        """play_action 的层号(高度层号): 只有 B4_place 分层,其它动作恒 2(=原
        点位);level 缺省(None)时按轮次序号现算(每次到仓的第 1 轮低位,见
        _drop_level;流水线循环),试跑显式
        指定 1(低位)/2(高位)。"""
        if name != flow_store.TWO_LEVEL_ACTION:
            return 2
        try:
            lv = int(self._drop_level(bin) if level is None else level)
        except (TypeError, ValueError):
            raise ValueError("level 只能是 1(第 1 次·低位)/2(高位·原点位)") \
                from None
        if lv not in (1, 2):
            raise ValueError("level 只能是 1(第 1 次·低位)/2(高位·原点位)")
        return lv

    # ------------------------------------------------------------ 运动
    def _mv_cfg(self) -> dict:
        return self.runner.cfg["move"]

    def play_action(self, name: str, reanchor: bool = False,
                    wp_range=None, bin: str | None = None,
                    j7_fix: float = 0.0, level: int | None = None):
        """示教动作回放: 关节路点序列 + 段后验证补走 + 中途真空触发。

        动作配置 vacuum = {"event": "grab"|"release", "at": "start"|k|"end"},
        k=路点序号: 到第 k 个路点后触发(下降到位再断/开真空,然后走完剩余)。
        路点 wait_s=到点等待: 到该点(段后验证补走之后)先等 N 秒再走剩余段;
        真空触发点同点配了等待时,顺序=到点→等待→触发真空。

        wp_range=(a, b)=只回放第 a+1..b 个路点(b=None=到末点),用于动作
        中途分段(2026-11-12 裁剪流水线: 第2摞吸完先走到 A2 点2 等推杆
        回位,再走剩余下降放料段)。真空触发号按整动作绝对路点号解读,
        不落在本段的自动不触发;"end"只在末段、"start"只在首段生效;
        该段路点为空时静默跳过(不动挂起的闸门Δ,后续段还要用)。

        bin="L"/"R"(双仓动作): 回放哪一仓的路线。缺省=按轮次自动
        (_cur_bin: 每 rounds_per 轮切一仓);试跑(run_once)显式指定。
        右仓无尾段时 effective=整条左仓路线(flow_store.effective_waypoints)。

        reanchor=True(闸门后的 A2/B2/B4 用): 若紧前的对准闸门留有平移
        Δ锚,各路点示教位姿 +Δ锚 后按笛卡尔逐点走,让视觉修正传导进
        下降/退出轨迹;Δ 缺失或 < reanchor_min_mm 时退回纯关节回放。

        j7_fix(颠倒袋转正,2026-12-07;非 0 才生效): 自第 2 个路点(整动作
        绝对序号≥1)起 J7 加 j7_fix —— 点1→点2 这一段里腕部绕吸嘴轴自转,
        吸嘴位置不动、其余关节照示教插值。之后带同一偏置的路点(点3…)
        在重锚段里目标姿态也绕工具Z 转过去。不带 j7_fix 的下一次回放自然
        把 J7 转回示教值。见模块头"颠倒袋转正"。

        linear(直线到达,2026-12-10;动作级 actions.<名>.linear,默认关): 开了
        就不走关节插值,各路点按示教位姿走笛卡尔直线(_traj_linear,与吸取
        下探同一个原语 move_target);与重锚(闸门Δ>0)同时存在时重锚优先
        (轨迹本来就得整体平移)。长距离转移段不建议开: 关节回放更快更稳。

        返回: 本段实际带上的 J7 偏置(度;0.0=没带/动作被跳过)。调用方据此
        决定紧随其后的闸门跳不跳(转正后腕部相机不在原视野)。

        level(分层放料,2026-12-10;高度层号,仅 B4_place 分层,其它动作忽略): 该
        仓这次投放走哪一层 —— 1=『第 1 次(低位)』路点(B4_place.bins.low[仓])/
        2=高位=原点位(即上面的 bin 路线)。缺省 None=按轮次序号
        现算(_drop_level): 该仓启用时每次到仓(每 K 轮一组)的第 1 轮 1、组内
        其余轮 2;没启用恒 2(=原
        行为)。低位路点为空不按"空动作跳过"处理而是报错 —— 这次本该走低位,
        跳过等于料带着进了下一动作(正常启动已被就绪清单拦住,这里兜底)。
        """
        meta = flow_store.ACTIONS_META[self.arm][name]
        act = self.runner.cfg["arms"][self.arm]["actions"][name]
        bin = bin or self._cur_bin(name)
        # 分层放料: 层号缺省按轮次序号现算(每次到仓的第 1 轮低位,
        # _play_level→_drop_level),
        # 试跑可显式指定;其它动作恒 2(=原点位)
        level = self._play_level(name, bin, level)
        low = level == 1
        dual = bin == "R" or (self._bins_on()
                              and name in flow_store.BIN_ACTIONS)
        bin_txt = ("[➡右仓] " if bin == "R" else
                   ("[⬅左仓] " if dual else ""))
        if low:
            bin_txt = ("[➡右仓·第1次低位] " if bin == "R"
                       else "[⬅左仓·第1次低位] ")
        wps = (flow_store.low_waypoints(act, bin) if low
               else self._effective_wps(act, bin))
        if not wps:
            if low:
                # 不按"空动作=跳过"处理: 这次本该走低位,跳过等于料带着进了
                # 下一动作(正常启动已被就绪清单拦住,这里兜底)
                msg = (f"{name}{bin_txt}分层放料已启用,但该仓『第 1 次(低位)』"
                       "路点未示教 —— 在示教区 B4 的『⬇…·第 1 次』列补录"
                       "(臂未动)")
                self.say(f"✗ {msg}")
                raise ValueError(msg)
            # 空动作=跳过(2026-11-09:部分示教也要能跑测试;真空触发/
            # 段后对准都挂在本段路点上,一并自然失效)。臂不动。
            self.say(f"{name}: 无路点,跳过(真空/对准随段失效)")
            self._gate_offset = None            # 本段消费不了挂起的闸门Δ,作废
            self.runner.runlog.event("action_skip", self.arm, action=name,
                                     reason="no_waypoints")
            return 0.0
        # 启动PBVS 的平移关节: 低位那套路点另存一份(键=(动作,仓,1))
        shifted = (self._shifted_wps or {}).get(
            (name, bin, 1) if low else (name, bin))
        if shifted is None and bin == "R" and not low:
            # 右仓尾段为空 → effective=左仓路线,平移键也落左仓那份
            shifted = (self._shifted_wps or {}).get((name, "L"))
        if shifted is not None:
            # 启动PBVS: 换成平移后的关节路点;回放/补走/等待/中点锁/
            # 真空时序机制全部不变 —— 仍是关节轨迹,只是刚体平移过
            wps = shifted
        base, tail = 0, True
        if wp_range is not None:
            a, b = wp_range
            base = int(a)
            wps = wps[base:] if b is None else wps[base:int(b)]
            tail = b is None
            if not wps:
                # 分段为空: 静默跳过 —— 不作废挂起的闸门Δ(它属整个
                # 动作,后续段仍要用;区别于"整动作无路点"的作废)
                self.say(f"{name}: 路点区间[{a}:{b if b is not None else '末'}]"
                         "为空,跳过分段")
                return 0.0
        n_fix = 0
        if j7_fix:
            # 颠倒袋转正: 自第 2 个路点起 J7 加偏置(见模块头)。本段没有第 2 个
            # 路点就无处可转 —— 提示后按原方向走(就绪清单里也提示过)
            taught_wps = wps                 # 自检要拿"未加偏置"的路点自己加
            wps, n_fix = _j7_fixed_wps(wps, base, float(j7_fix))
            if not n_fix:
                self.say(f"{name}: ⚠ 本段没有第 2 个路点,颠倒袋转正无处可转"
                         " —— 本袋按原方向走")
            else:
                self._j7_fix_selftest(taught_wps, base, float(j7_fix), name)
        if (meta.get("wait") == "center_free"
                and self.runner.handoff.center_owner != self.arm):
            # 自己已持锁(center_serialize 的 A1)时不再等 —— 防自等死锁
            self.runner.handoff.wait_center_free(self)
        if not reanchor and self._shifted_wps is None:
            self._gate_offset = None            # 绝对回放: 挂起的修正作废
        # 动作级覆盖极少用;缺省=顶栏全局速度(每动作取一次,改了即时生效)。
        # 再过一道『校准期间左臂限速』(右臂启动PBVS 进行中才钳,否则原样)
        speed = self._cal_speed(act.get("speed")
                                or speed_store.get_speed(self.arm))
        vac = act.get("vacuum") or None
        # 直线到达(动作级,2026-12-10;默认关): 各路点走笛卡尔直线,不走关节插值
        linear = bool(act.get("linear"))
        if linear and n_fix:
            # 颠倒袋转正的那一段按关节回放: 直线规划带不了 180° 的腕部自转
            # (J7 轴就是吸嘴轴,关节回放里吸嘴位置一个微米不动)
            linear = False
            self.say(f"{name}: 本段带颠倒袋转正 —— 按关节回放(『直线到达』"
                     "这一段不生效)")
        off = None
        if reanchor and self._gate_offset is not None:
            mm = float(np.linalg.norm(self._gate_offset) * 1000.0)
            if mm < float(self._mv_cfg()["reanchor_min_mm"]):
                self.say(f"{name}: 闸门Δ {mm:.2f}mm < "
                         f"{self._mv_cfg()['reanchor_min_mm']}mm,"
                         "按示教关节回放")
            else:
                off = np.asarray(self._gate_offset, float)
        tag = self.SIM_TAG          # 真跑=空串;裁剪机构测试=〔臂占位〕
        # 颠倒袋转正的提示: 转动落在"点1→点2"这一段,之后各点带着偏置
        fix_txt = (f"〔颠倒袋转正: 点1→点2 这一段里 J7{float(j7_fix):+.0f}°,"
                   "吸嘴位置不动〕" if n_fix else "")
        self.set_phase(name)
        self.say((f"{tag}{name}{bin_txt}: 重锚回放 {len(wps)} 点"
                  f"(闸门Δ={np.round(off * 1000.0, 1).tolist()}mm){fix_txt}")
                 if off is not None else
                 (f"{tag}{name}{bin_txt}: {'直线' if linear else ''}回放 {len(wps)} 个路点"
                  + (f"(真空{ '吸' if vac['event'] == 'grab' else '断'}"
                     f" @ {vac.get('at', 'end')})" if vac else "")
                  + fix_txt))

        # —— 动作计时: 起止时间/耗时/速度%随动作记录进运行日志与循环汇总
        m0 = time.monotonic()
        rec = {"action": name, "cycle": self.cycles + 1,
               "t_start": flow_runlog.iso(), "speed_pct": speed,
               "waypoints": len(wps),
               "bin": (bin if dual else None),
               # 分层放料: 这一段走的高度层(B4 恒记 1=低位/2=高位;其余 None)
               "level": (level if name == flow_store.TWO_LEVEL_ACTION else None),
               "wp_range": (list(wp_range) if wp_range is not None else None),
               "mode": ("sim" if self.SIM else
                        "reanchor" if off is not None
                        else "linear" if linear else "joint"),
               # 颠倒袋转正: 本段实际带上的 J7 偏置(度;None=没转)
               "j7_fix_deg": (float(j7_fix) if n_fix else None),
               "startup_shift_mm": ([round(float(v) * 1000.0, 2)
                                     for v in self._startup_delta]
                                    if shifted is not None else None),
               "vacuum": vac, "pose_start": self._pose_snap()}
        try:
            cut = len(wps) - 1                   # 真空触发前走到的路点
            if vac:
                at = vac.get("at", "end")
                # 分段回放(wp_range)时 at 按整动作绝对路点号解读:
                # 不落在本段的(含 end 遇非末段/start 遇非首段)不在此触发
                if at == "start":
                    cut = -1 if base == 0 else len(wps)
                elif at == "end":
                    cut = (len(wps) - 1) if tail else len(wps)
                else:
                    k = int(at)
                    cut = k - base if base <= k < base + len(wps) \
                        else len(wps)
            fire = vac is not None and cut <= len(wps) - 1

            def _seg(wlist):
                """按路点"中点"标记分段走并管中心锁: 走向中点前抢锁,
                带到其后第一个非标记点(退出段走完)才交锁;末段仍是
                中点则持锁离开(由循环收尾交还)。无标记=一整段,锁不动
                (整段级锁由循环的 enter/exit 包裹管理)。"""
                hand = self.runner.handoff
                marks = [bool(w.get("center")) for w in wlist]

                def run(a, b):
                    part = wlist[a:b]
                    # ⏱到点等待(waypoint.wait_s): 到该点后停留 N 秒再走
                    # 剩余段。_traj 是整段一次下发,中途要停只能在等待点
                    # 断开续走 —— 段后验证补走已含在 _traj 内,等在到位后
                    k = 0
                    while k < len(part):
                        m = k
                        while m < len(part) - 1 and not part[m].get("wait_s"):
                            m += 1
                        seg = part[k:m + 1]
                        if off is not None:
                            self._traj_reanchor(seg, speed, name, off)
                        elif linear:
                            self._traj_linear(seg, speed, name)
                        else:
                            self._traj(seg, speed, name)
                        ws = part[m].get("wait_s")
                        if ws:
                            self.say(f"{name}: 点{a + m + 1} 到点,等 {float(ws):g}s")
                            self.runner._sleep_abort(float(ws))
                        k = m + 1

                if not hand.center_enabled:
                    run(0, len(wlist))     # 裁剪方案: 中心锁停用,整段直走
                    return                 # (●中点标记失效,⏱等待仍生效)
                i, n = 0, len(wlist)
                while i < n:
                    if hand.center_owner == self.arm and \
                            hand.center_wp_level:
                        j = i
                        while j < n and marks[j]:
                            j += 1
                        exit_here = j < n     # 标记段止于 j(非标记=退出点)
                        j = min(j + 1, n)     # 退出段在锁内走完
                        run(i, j)
                        if exit_here:
                            hand.exit_center(self.arm)
                            self.say(f"{name}: 已出中心(点{j}/{n}),交锁")
                    else:
                        j = i
                        while j < n and not marks[j]:
                            j += 1
                        if i < j:             # 中点前的自由段
                            run(i, j)
                        if j < n:             # j=首个中点: 该段进前抢锁
                            hand.enter_center(self, wp_level=True)
                            self.say(f"{name}: 进中心(点{j + 1}/{n})")
                    i = j

            if cut >= 0:
                _seg(wps[:cut + 1])
            if fire:
                self.runner.vacuum(self, vac["event"])
            if cut < len(wps) - 1:
                _seg(wps[cut + 1:] if cut >= 0 else wps)
            last = (wps[-1].get("end_pose") or {}).get("position")
            self._taught_end_pos = [float(v) for v in last] if last else None
            self._gate_offset = None             # 消费掉,不串到下一周期
            rec.update(status="ok", duration_s=round(time.monotonic() - m0, 3),
                       t_end=flow_runlog.iso(), pose_end=self._pose_snap())
            self.say(f"{name}: {tag}完成 {rec['duration_s']}s"
                     f"(speed {speed}%)")
            # 回报本段实际带上的 J7 偏置(颠倒袋转正): 调用方据此决定紧随其后
            # 的 A2 闸门跳不跳(转正后腕部相机甩到吸嘴另一侧,测不到码)。
            # 没转 = 0.0 —— 腕部此刻就是示教姿态
            return float(j7_fix) if n_fix else 0.0
        except BaseException as e:               # 记下失败动作再原样上抛
            if off is not None and isinstance(e, RobotError):
                # 重锚段失败别只留一句"未到位":带上 Δ锚 与分型提示
                # (10-28 14:05/14:26 两次 B2·重锚p1 不可达,根因是中间件
                #  参考过期把假 Δz 灌进 B2,报错里根本看不出该重录参考)
                e.args = (f"{e} —— 重锚Δ="
                          f"{np.round(off * 1000.0, 1).tolist()}mm:"
                          "实物没挪而闸门Δ大=该站参考过期,重录参考"
                          "(⚡回观察位并测复核)再试;实物挪过或被挡="
                          "查工装位置与另一臂占位",)
                if n_fix:
                    # 带 J7 偏置的重锚段(笛卡尔)另有一层原因: 直线规划器的
                    # 跳解护栏不接受 180° 的腕部自转(真·逆解实测),臂停在
                    # 出发点、袋仍吸附 —— 说清楚是哪两种功能撞在一起了
                    e.args = (e.args[0] + f";本段还带着颠倒袋转正(J7"
                              f"{float(j7_fix):+.0f}°): 闸门重锚的直线规划"
                              "带不了这么大的腕部自转 —— 转正的那一袋本应"
                              "跳过其后的闸门(见 _gate_or_skip),请核对"
                              "调用点",)
            elif linear and off is None and isinstance(e, RobotError):
                # 直线段规划/到位失败: 说清是哪个开关、怎么退回去
                e.args = (f"{e} —— 本动作开着『直线到达』(各路点走笛卡尔直线,"
                          "与吸取下探同一种走法),这一段规划或到位失败,臂停在"
                          f"当前位;可取消 {name} 的『直线到达』改回关节回放",)
            rec.update(status=("abort" if isinstance(e, _Abort) else "error"),
                       error=f"{type(e).__name__}: {e}",
                       duration_s=round(time.monotonic() - m0, 3),
                       t_end=flow_runlog.iso(), pose_end=self._pose_snap())
            raise
        finally:
            self.runner.runlog.event("action", self.arm, **rec)
            self._cycle_actions.append(rec)

    def _j7_fix_selftest(self, wps: list, base: int, fix: float, name: str):
        """颠倒袋转正的出发前自检(本次运行只做一次;臂占位测试不做)。

        启动时 FlowRunner.start 已对示教路点查过(upright_fix_preflight),这里
        查的是本次实际要下发的路点(启动PBVS 平移重解后 J7 可能略有不同)。
        不通过 = 出发前停线: 此时臂还在 A1 吸取位、袋吸附着 —— 不会带着错
        的理解(比如 J7 不是吸嘴轴、或 J7 出限位)进放料区转腕。"""
        if self.SIM or self._j7_checked:
            return
        try:
            why = j7_fix_check(self.arm, wps, base, fix)
        except RobotError as e:
            why = f"正运动学不可用({e})"
        if why:
            raise ValueError(
                f"颠倒袋转正自检未过({name}): {why} —— 臂未动,停在吸取位"
                "(袋仍吸附着,人工取袋);修正 A2 示教或取消左臂"
                "『颠倒袋自动转正』后再启动")
        self._j7_checked = True

    def _traj(self, wps: list, speed: int, name: str):
        """执行一段关节轨迹 + 段后到位验证,超差补走一次。

        fd_arm_server 大行程会"停在半途仍报 success"(到位判据仅 2°/关节),
        故必读关节复核(容差 move.joint_tol_deg),超差从当前位重发剩余段。"""
        tol = self._mv_cfg()["joint_tol_deg"]
        timeout = self._mv_cfg()["move_timeout_s"]
        target = [float(v) for v in wps[-1]["joints_deg"]]
        traj = [[float(v) for v in w["joints_deg"]] for w in wps]
        m0 = time.monotonic()
        err = None
        done = False
        for attempt in range(2):
            self.check_abort()
            send = traj
            if attempt:
                self.say(f"{name}: 未到位,从当前位补走(第 {attempt} 次)")
                cur = self.q_deg()
                if len(cur) == len(target):
                    err = max(abs(a - b) for a, b in zip(cur, target))
                    if err <= tol:
                        done = True
                        break
                    # 从当前位重发剩余段:前置当前关节、跳过已到达的前导点
                    # —— 既兑现上面 docstring,也避免厂商服务器把"与上一
                    # 目标完全相同的轨迹"当重复吞掉(2026-10-28 实测:低速
                    # 大行程补走原样重发,60s 零进展直到到位超时)
                    rest = [w[:] for w in traj]
                    while rest and max(abs(a - b)
                                       for a, b in zip(cur, rest[0])) <= tol:
                        rest.pop(0)
                    if rest:
                        send = [cur] + rest
            self.robot.move_robotarm_traj(self.arm, send, 1, timeout, speed)
            time.sleep(0.3)                          # 收敛中,稍等复读
            cur = self.q_deg()
            if len(cur) == len(target):
                err = max(abs(a - b) for a, b in zip(cur, target))
                if err <= tol:
                    done = True
                    break
        self.runner.runlog.event(
            "move", self.arm, name=name, move_kind="traj", speed_pct=speed,
            seg_points=len(wps),
            duration_s=round(time.monotonic() - m0, 3), attempts=attempt + 1,
            max_err_deg=round(err, 2) if err is not None else None, ok=done)
        if not done:
            raise RobotError(f"{name} 到位验证失败(关节差 > {tol}°,补走后仍超差)"
                             " —— 臂停在当前位,请人工检查")

    def _traj_reanchor(self, wps: list, speed: int, name: str,
                       off: np.ndarray):
        """重锚回放: 各路点示教位姿 + Δ锚 平移(姿态不变),逐点 IK 直线走。

        Δ锚 是闸门收敛后的纯平移(move_delta 不改姿态),平移后的首点
        ≈ 当前末端 → 臂从视觉校准过的位置沿示教轨迹的"形状"下降/退出,
        每点段后按放置容差做 FK 残差验证(内含补走一次)。

        颠倒袋转正(2026-12-07): 带 _j7_fix 的路点,目标姿态同样绕工具Z 转
        过去 —— 吸着袋的腕部保持转正后的方向。不转的话 IK 会按示教姿态把
        J7 原路拧回去(位置不变、袋被转回颠倒)。"""
        mv = self._mv_cfg()
        for i, w in enumerate(wps):
            ep = w.get("end_pose") or {}
            if not ep.get("position") or not ep.get("orientation"):
                raise ValueError(f"{name} 路点{i} 缺 end_pose —— 重新"
                                 "示教一遍该动作即可补全")
            tgt = [float(ep["position"][k]) + float(off[k]) for k in range(3)]
            quat = [float(v) for v in ep["orientation"]]
            fix = float(w.get("_j7_fix") or 0.0)
            if fix:
                quat = _roll_tool_quat(quat, fix)
            rpy = quat_to_rpy_deg(quat)
            self.move_target(tgt, rpy, f"{name}·重锚p{i}",
                             tol_xy_mm=mv["place_xy_tol_mm"],
                             tol_z_mm=mv["place_z_tol_mm"], speed=speed)

    def _traj_linear(self, wps: list, speed: int, name: str):
        """直线回放(动作『直线到达』,2026-12-10): 逐个路点按示教位姿走笛卡尔
        直线 —— 与吸取的下探/上抬/回位是同一个原语(move_target: IK 直线规划
        + 段后 FK 验证 + 补走一次)。关节插值回放在两个路点间走的是弧线(料仓
        上方 J5≈-3°,几十毫米的下降要靠 J1/J4/J6 联动,末端会先向外拐),这里
        改走直线。启动PBVS 平移过的路点(end_pose 已更新)照常适用。

        路点已经在当前位姿(试跑时臂正停在该点) → 跳过: 规划器对零位移报
        "几乎一致,无需运动",对回放来说那就是已到位。"""
        mv = self._mv_cfg()
        xy_t, z_t = float(mv["place_xy_tol_mm"]), float(mv["place_z_tol_mm"])
        for i, w in enumerate(wps):
            ep = w.get("end_pose") or {}
            if not ep.get("position") or not ep.get("orientation"):
                raise ValueError(f"{name} 路点{i} 缺 end_pose —— 重新"
                                 "示教一遍该动作即可补全")
            tgt = [float(v) for v in ep["position"]]
            rpy = quat_to_rpy_deg([float(v) for v in ep["orientation"]])
            if same_pose(self.end_pose(), tgt, rpy):
                self.say(f"{name}: 点{i + 1} 已在示教位,直线段跳过")
                continue
            try:
                self.move_target(tgt, rpy, f"{name}·直线p{i}",
                                 tol_xy_mm=xy_t, tol_z_mm=z_t, speed=speed)
            except RobotError as e:
                # 位姿差落在规划器的"几乎一致"门限内(比 same_pose 的 1.5mm
                # 略宽)时它会拒规划: 按放置容差复核,在容差内即算到位
                if "几乎一致" not in str(e) and "无需运动" not in str(e):
                    raise
                now = self.end_pose()["position"]
                dxy = float(np.hypot(now[0] - tgt[0], now[1] - tgt[1])) * 1000
                dz = abs(now[2] - tgt[2]) * 1000
                if dxy > xy_t or dz > z_t:
                    raise
                self.say(f"{name}: 点{i + 1} 位姿差在规划门限内,已算到位"
                         f"(Δxy={dxy:.1f}mm Δz={dz:.1f}mm)")

    def move_target(self, pos_m, rpy_deg, name="move", *,
                    tol_xy_mm: float | None = None,
                    tol_z_mm: float | None = None,
                    speed: int | None = None,
                    axis_fallback: bool = False):
        """基座系直线到目标位姿(IK 规划 + 段后 FK 验证 + 补走一次)。

        tol/speed 缺省取 move 配置与全局速度;重锚放置段由
        _traj_reanchor 传入更紧的 place_* 容差与动作速度。
        axis_fallback=True(闸门修正等纯平移段): IK 规划失败(跳解
        护栏/求解失败/不可达)时降级 HTTP 轴平移,见 _axis_fallback_move。"""
        mv = self._mv_cfg()
        # 笛卡尔 IK 段一律平滑过点;计划限速只给左臂(吸取页"吸取限速%",
        # pick_store 配置 plan_speed_cap)—— fd_arm_server 的跟踪误差监控
        # 在左臂下探的高速刹车处掐断过轨迹(tracking fault),右臂没这个问题,
        # 不额外压速(否则右臂闸门修正/重锚放置会被一并拖慢)。
        cart_kw = pick_cartesian_kw(
            pick_store.load_config().get("plan_speed_cap")
            if self.arm == "armleft" else None)
        xy_t = (float(tol_xy_mm) if tol_xy_mm
                else float(mv["xy_res_tol_mm"]))
        z_t = float(tol_z_mm) if tol_z_mm else float(mv["z_res_tol_mm"])
        spd = self._cal_speed(
            int(speed) if speed is not None
            else speed_store.get_speed(self.arm))
        m0 = time.monotonic()
        for attempt in range(2):
            self.check_abort()
            if attempt:
                self.say(f"{name}: 未到位,重规划补走")
            cur = self.end_pose()
            q_cur = self.q_deg()
            try:
                out = plan_cartesian_path(
                    self.arm, q_cur, op="target",
                    target_pos_m=[float(v) for v in pos_m],
                    target_rpy_deg=[float(v) for v in rpy_deg],
                    cur_pos_m=cur["position"], cur_quat=cur["orientation"])
            except RobotError as exc:
                # IK 失败且调用方允许兜底(纯平移段): 改走 HTTP 轴平移
                # —— 不经 IK,无跳解风险(2026-10-23 料仓观察位腕部
                # 奇异,T2 修正 2.5mm 跳解翻转 108°+ 走不完超时)。
                # 逆解环境缺失(_PlannerUnavailable)是系统性故障,
                # 轴平移也不该继续,原样上抛。
                if axis_fallback and not getattr(
                        exc, "planner_unavailable", False):
                    self.say(f"{name}: IK 规划失败({exc})—— 降级轴平移")
                    self._axis_fallback_move(pos_m, name, xy_t, z_t, spd, m0)
                    return
                exc.plan_failed = True
                raise
            traj = out.get("waypoints_deg") or []
            if not traj:
                err = RobotError(f"{name}: 逆解未返回轨迹")
                err.plan_failed = True
                raise err
            # 笛卡尔 IK 段(下探/下压/上抬/回位/闸门修正): 平滑过点;左臂再带
            # 计划限速(见上方 cart_kw)。示教动作回放 _traj 不带。
            self.robot.move_robotarm_traj(self.arm, traj, 1,
                                          mv["move_timeout_s"], spd,
                                          **cart_kw)
            now = self.end_pose()["position"]
            dxy = float(np.hypot(now[0] - pos_m[0], now[1] - pos_m[1])) * 1000
            dz = abs(now[2] - pos_m[2]) * 1000
            if dxy <= xy_t and dz <= z_t:
                self.say(f"{name}: 到位 Δxy={dxy:.1f}mm Δz={dz:.1f}mm")
                self.runner.runlog.event(
                    "move", self.arm, name=name, move_kind="cartesian",
                    speed_pct=spd,
                    duration_s=round(time.monotonic() - m0, 3),
                    attempts=attempt + 1, dxy_mm=round(dxy, 1),
                    dz_mm=round(dz, 1), ok=True)
                return
        self.runner.runlog.event(
            "move", self.arm, name=name, move_kind="cartesian", speed_pct=spd,
            duration_s=round(time.monotonic() - m0, 3), attempts=2,
            dxy_mm=round(dxy, 1), dz_mm=round(dz, 1),
            tol_xy_mm=xy_t, tol_z_mm=z_t, ok=False)
        raise RobotError(f"{name} 段后验证超差(Δxy={dxy:.1f}mm "
                         f"Δz={dz:.1f}mm > {xy_t:.1f}/{z_t:.1f})—— 原地停")

    def _axis_fallback_move(self, pos_m, name, xy_t, z_t, spd, m0):
        """IK 规划失败的兜底: HTTP 轴平移折线走到目标(纯平移、不经
        IK,结构上不可能跳解),走完按同容差段后验证,超差原地停。"""
        cur = self.end_pose()
        rest = [float(pos_m[i]) - cur["position"][i] for i in range(3)]
        cartesian_delta_move(self.robot, self.arm, *rest, speed=spd,
                             should_stop=lambda:
                                 self.runner.abort_event.is_set(),
                             frame="base")
        self.check_abort()          # 软停中断在这里以 _Abort 结束
        now = self.end_pose()["position"]
        dxy = float(np.hypot(now[0] - pos_m[0], now[1] - pos_m[1])) * 1000
        dz = abs(now[2] - pos_m[2]) * 1000
        if dxy > xy_t or dz > z_t:
            raise RobotError(f"{name}: 轴平移降级后仍超差(Δxy={dxy:.1f}mm "
                             f"Δz={dz:.1f}mm > {xy_t:.1f}/{z_t:.1f})—— 原地停")
        self.say(f"{name}: 轴平移到位(轴平移降级)Δxy={dxy:.1f}mm "
                 f"Δz={dz:.1f}mm")
        self.runner.runlog.event(
            "move", self.arm, name=name, move_kind="axis", speed_pct=spd,
            duration_s=round(time.monotonic() - m0, 3), attempts=1,
            dxy_mm=round(dxy, 1), dz_mm=round(dz, 1), ok=True)

    def move_delta(self, delta_m, name="correct"):
        """基座系当前位置 + Δ 直线移动(对准修正用,Δ 通常 ≤40mm)。

        IK 规划失败时降级轴平移 —— 修正是纯平移,轴平移等价且无跳解
        风险(腕部奇异位形下 IK 对 2mm 级目标也会跳解)。"""
        cur = self.end_pose()
        tgt = [cur["position"][i] + float(delta_m[i]) for i in range(3)]
        self.move_target(tgt, quat_to_rpy_deg(cur["orientation"]), name,
                         axis_fallback=True)

    # ------------------------------------------------------------ 对准闸门
    def align_gate(self, which: str = "align",
                   where: str | None = None) -> dict:
        """三档对准闸门。which: align(中间件) / align2(料仓,仅右臂)。
        where: 日志里的站名,调用方可传(裁剪方案传"裁剪取料位"等),
        默认按 which 推经典站名。"""
        gate = self.runner.cfg["gate"]
        if gate.get("mode") == "startup":
            # 启动模式一次定标,PnP 的 z 噪声会原样进 Δ 影响全程:
            # 帧数至少 9(verify 逐站修可以容忍抖,一次性定标不行)
            gate = {**gate, "frames": max(int(gate["frames"]), 9)}
        # 旋转修正(2026-11-18): 画面角(相机系)判"看起来正不正",
        # 基座系码角专测"码/工件本身转没转"(与臂怎么到位无关)。
        # 老参考没存角度 → 只修平移,不炸
        tol_yaw = float(gate.get("tol_yaw_deg", 1.0))
        max_dyaw = float(gate.get("max_corr_deg", 10.0))
        # gate.ignore_y(2026-12-01,仅 startup 模式): 启动定标只认基座系 x/z
        # 的位移,y 一律当 0 —— 两个理由: ①臂基座系里 y 是上下高度轴(左臂
        # +y 向上、右臂 +y 向下),x/z 是水平面内的前后/左右;整机停靠误差
        # 在水平面内,高度不变(用户现场判断);②两臂相机都从正上方看平放
        # 的码,光轴≈基座 y —— y 就是"码到相机的距离",而深度是拿码在画面
        # 里的**大小**反推的: 37mm 的码在 0.4m 外只有 ~45px,大小差 1px
        # 深度就差 ~8mm。12-01 实测: 水平面内 x/z 稳定在零点几 mm,y 却在
        # 两次测量之间整体跳 ±4mm(同一批 9 帧内很稳) —— 闸门追着它修
        # 3~5 步不收敛(8~13s,水平面内其实一步就到了),定标 Δy 也带着这个
        # 噪声。关着=原行为(三轴都判都修)。
        ign_y = gate["mode"] == "startup" and bool(gate.get("ignore_y"))
        self._gate_offset = None                 # 每次闸门重置,成功才留 Δ锚
        slot = self.runner.cfg["arms"][self.arm].get(which) or {}
        where = where or ("中间件" if which == "align" else "料仓")
        if not slot.get("enabled", True):
            self.say(f"闸门[{where}]: 配置停用,直接放行")
            return {"tier": "off"}
        if gate["mode"] == "off":
            self.say(f"闸门[{where}]: T0 纯回放模式(不测量)")
            return {"tier": "T0"}
        ref = slot.get("ref")
        if not ref:
            raise ValueError(f"{where} 对准参考未记录 —— 请先在流水线页"
                             "『记录对准参考』")
        self.set_phase(f"gate_{which}")
        m0 = time.monotonic()
        self.runner.runlog.event(
            "gate_start", self.arm, which=which, mode=gate["mode"],
            tol_xy_mm=gate["tol_xy_mm"], tol_z_mm=gate["tol_z_mm"],
            ref_key=ref.get("key"), ref_created=ref.get("created"))
        # 带录制时间:参考和当前工装/示教不配套时,一眼看出参考多旧
        # (2026-10-28 右臂中间件参考录于 10-22,中间闸门一直关着没验证,
        # 重新启用后测出 Δz12.9mm 把 B2 吸取点带偏 12.8mm)
        self.say(f"闸门[{where}]: 参考 Δ0 = "
                 f"{np.round(ref['p_base'], 3).tolist()}m"
                 + (f"(录于 {ref['created']})" if ref.get("created") else ""))
        if gate["mode"] == "startup" and not gate.get("rot_propagate", True):
            self.say(f"闸门[{where}]: 启动定标只按实测平移量,不传播码旋转"
                     "(『定标连带码旋转』未勾选;码姿态读数照测照记,不下发)")
        elif gate["mode"] == "startup" and \
                str(gate.get("rot_axis") or "any").lower() in ("x", "y", "z"):
            self.say(f"闸门[{where}]: 启动定标的码旋转只保留绕基座 "
                     f"{str(gate['rot_axis']).upper()} 的分量"
                     "(『传播旋转轴』;其余轴的读数不传播、也不致停线)")
        if ign_y:
            self.say(f"闸门[{where}]: 启动定标忽略 y 位移(『忽略 y』已勾选): "
                     "只测只修 x/z —— y 是上下高度轴,也是相机光轴方向"
                     "(从正上方看平放的码),小码远距时最不准")
        T_x = flow_store.load_handeye_T(self.arm)    # 缺文件抛 FileNotFoundError
        sess = self.runner.cameras.get(
            self.runner.cfg["arms"][self.arm]["cam_role"])
        finder = self.runner.finder
        marker, size = slot["marker"], slot["marker_size_mm"] / 1000.0

        # 视差基准 = 参考录制时相机系的码位置。优先用录制时存的原始观感
        # p_cam —— 纯相机输出,不经 FK/手眼反解:链路(手眼/FK)后来变了
        # 也不污染旧参考,视差才真正只反映"码相对臂动了多少"(PBVS)。
        # 老参考没存 p_cam 才退回由 end_pose 反解(带链路漂移风险)。
        # 码是静止物:p_base 不随臂移动而变,基座系 Δ 修完不会缩小,
        # 拿它判收敛会把同一修正反复叠加 —— 修正后的判据改用相机系视差
        # (当前观感 vs 参考录制观感,对齐到位后应≈0)。
        ep_ref = ref.get("end_pose") or {}
        ref_pc = np.array(ref["p_cam"], float) if ref.get("p_cam") else None
        if ref_pc is None and ep_ref.get("position") \
                and ep_ref.get("orientation"):
            T_ref = T_from(ep_ref["position"], ep_ref["orientation"])
            ref_pc = (np.linalg.inv(T_ref @ T_x)
                      @ np.array([*ref["p_base"], 1.0]))[:3]
        ref_yaw_cam = ref.get("yaw_cam_deg")
        ref_yaw_base = ref.get("yaw_base_deg")
        # az = 工具Z 与相机光轴的夹角余弦(手眼装好后是常数):
        # 画面角差 → 工具自转角的换算系数 φ=Δθ/az(推导: 末端绕工具Z
        # 转 φ,相机绕自身光轴转 φ·az,静态码的实测 yaw_cam 变 −φ·az)。
        # az≈±1 = 光轴沿工具轴(armright 实测 0.9997),单轴自转模型精确;
        # |az|<0.5 = 相机侧装,画面角掺了别的轴分量,旋转修正不适用。
        az = float((T_x[:3, :3].T @ np.array([0.0, 0.0, 1.0]))[2])
        rot_ok = (ref_yaw_cam is not None and ref_yaw_base is not None
                  and abs(az) >= 0.5)
        if not rot_ok:
            if ref_yaw_cam is None or ref_yaw_base is None:
                self.say(f"闸门[{where}]: 参考未存码角度(旧版参考),"
                         "本次只修平移不修角度 —— 重录参考后启用旋转修正")
            else:
                self.say(f"闸门[{where}]: 相机光轴与工具Z夹角 "
                         f"{np.degrees(np.arccos(min(1.0, abs(az)))):.0f}°"
                         "(侧装),旋转修正不适用 —— 本次只修平移不修角度")

        def _pass(tier, head, **extra):
            """收敛放行公共出口: 重锚Δ记账(含过大拒走保护)+日志+grec。
            dxy/dz/cxy/cz 取调用时刻的最新测量值。"""
            ren = None
            if self._taught_end_pos:
                # Δ锚 = 当前末端 − 前一动作示教末点(T2 修正 + 回放残余),
                # 传给紧随的 reanchor 动作平移其示教轨迹
                off = (np.array(self.end_pose()["position"])
                       - np.array(self._taught_end_pos, float))
                ren = [round(float(v) * 1000.0, 2) for v in off]
                # 保险: 重锚Δ过大 = 参考录制与当前示教/工装不配套
                # (典型: 先录参考后改示教,或工装被挪)。此时把整个
                # 下降轨迹平移几十毫米,极易怼进工装/桌面卡死 ——
                # 宁可停线要求重录参考,也不盲走(2026-10-22 16:40
                # B2 重锚-31mm 卡死即此)。0=关闭该保护。
                rmax = float(gate.get("reanchor_max_mm", 25.0))
                rlen = float(np.linalg.norm(off)) * 1000.0
                if rmax > 0 and rlen > rmax:
                    self.runner.runlog.event(
                        "gate_fail", self.arm, which=which,
                        reason="reanchor_over_limit",
                        reanchor_mm=ren, limit_mm=rmax,
                        duration_s=round(time.monotonic() - m0, 3))
                    raise ValueError(
                        f"闸门[{where}] 收敛但重锚Δ={ren}mm "
                        f"超上限 {rmax:.0f}mm —— 对准参考与当前示教/"
                        "工装不配套(先录参考后改示教?工装被挪?),"
                        "请在观察位重录参考后再跑")
                self._gate_offset = off
            # verify 模式的重锚只平移不跟转: 码真转了要喊出来,别让
            # B2 拿示教姿态怼转过的工件(startup 模式有旋转传播,不受限)。
            # 判据用完整 ΔR 角度(任意轴)—— 基座 yaw 投影对竖直面码
            # 病态(假读数可达几十度,11-18 15:52 的 -63° 即此),勿再用
            if gate["mode"] != "startup" and dR_pass is not None:
                ang_p, ax_p = _rot_angle_axis(dR_pass)
                if ang_p > tol_yaw:
                    head += (f" ⚠码转了{ang_p:.1f}°绕"
                             f"{np.round(ax_p, 1).tolist()},"
                             "verify 重锚只平移不跟转 —— 建议切 startup"
                             "或重示教")
            self.say(head + (f",重锚Δ={ren}mm" if ren else ""))
            grec = {"tier": tier, "which": which,
                    "dxy_mm": round(dxy, 1), "dz_mm": round(dz, 1),
                    "dyaw_cam_deg": (round(dyaw_cam, 1)
                                     if dyaw_cam is not None else None),
                    "dyaw_base_deg": (round(dyaw_base, 1)
                                      if dyaw_base is not None else None),
                    "drot_deg": (round(_rot_angle_axis(dR_pass)[0], 1)
                                 if dR_pass is not None else None),
                    "drot_axis": (np.round(_rot_angle_axis(dR_pass)[1], 2)
                                  .tolist() if dR_pass is not None else None),
                    # 实际锁存、会传播的旋转(rot_axis 限定/rot_propagate 关
                    # 时与上面的原始读数不同;None=本次不传播旋转)
                    "drot_used_deg": (round(_rot_angle_axis(
                        self._startup_meas_dR)[0], 2)
                        if gate["mode"] == "startup"
                        and self._startup_meas_dR is not None else None),
                    "ignored_y_mm": (round(d_y_raw, 1) if ign_y else None),
                    "resid_xy_mm": round(cxy, 1), "resid_z_mm": round(cz, 1),
                    "reanchor_mm": ren,
                    "duration_s": round(time.monotonic() - m0, 3)}
            grec.update(extra)
            self._cycle_gates.append(grec)
            self.runner.runlog.event("gate_result", self.arm, **grec)
            return grec

        d0 = None
        crit = "基座Δ"
        yb_ok = True                             # 最近一次测量的 θ基座 是否可判读
        for step in range(int(gate["iterations"]) + 1):
            self.check_abort()
            # 与『回观察位并测』一致: 运动收敛后先等稳定再测(闸门原本漏了
            # 这步,到位即测会吃到残余振动/对焦呼吸)
            self.runner._sleep_abort(float(gate["settle_s"]))
            ep = self.end_pose()
            m = measure_marker_base(sess, finder, marker, size,
                                    T_from(ep["position"], ep["orientation"]),
                                    T_x, frames=int(gate["frames"]))
            d = np.array(m["p_base"]) - np.array(ref["p_base"])
            d_y_raw = float(d[1]) * 1000.0        # 实测 y(mm);忽略时只留作记录
            if ign_y:
                d = np.array([d[0], 0.0, d[2]])    # Δx/Δz 原样,y 当 0
            # 画面角差 = 到位姿态差 + 工件真实转角的合成(相机系);
            # 基座系码角差 = 只有工件真实转角(与臂怎么到位无关)
            dyaw_cam = (_wrap180(float(m["yaw_cam_deg"]) - float(ref_yaw_cam))
                        if rot_ok and m.get("yaw_cam_deg") is not None
                        else None)
            # θ基座: 码 x 轴≈基座 Z 轴时 yaw 投影病态(两个分量都≈0),读数是噪声 →
            # 置 None: 不显示、不进事件、不参与失败分型(见 _yaw_base_ok)
            yb_ok = _yaw_base_ok(m.get("R_marker_base"))
            dyaw_base = (_wrap180(float(m["yaw_base_deg"])
                                  - float(ref_yaw_base))
                         if rot_ok and yb_ok
                         and m.get("yaw_base_deg") is not None
                         else None)
            # 码/工装真实姿态变化(完整旋转,任意轴;与臂怎么到位无关)。
            # 基座 yaw 投影对竖直面码病态(假读数可达几十度,11-18 15:52
            # 的 -63° 即此),一切下游消费(传播锁存/verify 提示)都用
            # 这个 ΔR,勿再用 yaw
            dR_pass = (np.array(m["R_marker_base"], float)
                       @ np.array(ref["R_marker_base"], float).T
                       if (m.get("R_marker_base") is not None
                           and ref.get("R_marker_base")) else None)
            if gate["mode"] == "startup":
                # 启动PBVS钉住"实测码位移"(基座系):比 Δ锚(当前末端−
                # 示教末点,含回放残余+T2 修正)更干净 —— 新鲜回放的
                # 残余在平移后的回放里同样会出现,算进 Δ 等于重复计入
                # (11-13 流水线2实测: 应用端 0.0~0.01° 精确,残差全在
                # Δ 估计本身)
                self._startup_meas_d = np.asarray(d, float).copy()
                # 旋转传播同理,只钉"码/工装本身的真实姿态变化"。到位
                # 姿态差不进传播 —— 下游路点回放示教关节,姿态本来就对。
                # 用完整旋转矩阵 ΔR = R_now @ R_ref⁻¹,不假设旋转轴
                # (2026-11-18 用户实测: 竖直面码绕自身法向转,旧版只取
                # 基座 yaw 绕竖直轴转 → 轴错+yaw 投影病态假读数几十度)。
                # 旋转中心 = 参考码位置(不是当前实测位!): 绕参考点转
                # 再叠加实测位移 d,对一般刚体运动是精确分解
                if not gate.get("rot_propagate", True):
                    # gate.rot_propagate=false(2026-12-01): 不传播码旋转,也
                    # 不因码姿态读数拒停。小码远距时码的倾斜姿态根本测不准
                    # (同一块没动的码 16 次读数在 0~3.7° 随机跳、转轴乱换、
                    # 离群到 22°): 噪声被当成真转角会(a)把全臂路点姿态转
                    # 掉几度 (b)远点被甩出可达范围致重解失败 (c)超上限时
                    # 误报"码被撞歪"停线。整机真带角度挪动的场景再打开。
                    self._startup_meas_dR = None
                    self._startup_meas_dtheta = None
                    self._startup_meas_daxis = None
                elif (m.get("R_marker_base") is not None
                        and ref.get("R_marker_base")):
                    dR = dR_pass
                    dR_ang, dR_axis = _rot_angle_axis(dR)
                    # gate.rot_axis: 只留绕指定基座轴的分量(x/y/z),其余轴
                    # 丢弃 —— 不传播、也不进下面的超上限判停(见函数说明)
                    dR, dR_ang, dR_axis = _restrict_rot_axis(
                        dR_pass, str(gate.get("rot_axis") or "any"))
                    if dR_ang > max_dyaw:
                        # 巨大假读数/码真被撞歪,一律拒绝传播(分型提示),
                        # 绝不带几十度的"修正"去重解全臂路点
                        self.runner.runlog.event(
                            "gate_fail", self.arm, which=which, step=step,
                            reason="prop_rot_over_limit",
                            dR_deg=round(dR_ang, 2),
                            dR_axis=[round(float(v), 3) for v in dR_axis],
                            limit_deg=max_dyaw,
                            duration_s=round(time.monotonic() - m0, 3))
                        raise ValueError(
                            f"闸门[{where}] 拒绝传播旋转: 码姿态变化 "
                            f"{dR_ang:.1f}° > 上限 {max_dyaw:.0f}°"
                            f"(轴 {np.round(dR_axis, 2).tolist()})"
                            " —— 码被撞歪/测量翻转/参考与现场不配套,"
                            "人工确认后重记参考")
                    self._startup_meas_dR = dR
                    self._startup_meas_dtheta = dR_ang
                    self._startup_meas_daxis = dR_axis
                elif not self._startup_rot_warned:
                    self._startup_rot_warned = True
                    self.say(f"闸门[{where}]: 参考未存码姿态矩阵"
                             "(旧版参考),旋转不传播(仅平移)"
                             " —— 重录参考后启用")
                self._startup_meas_marker = np.asarray(
                    ref["p_base"], float).copy()
            dxy = float(np.hypot(d[0], d[1])) * 1000
            dz = float(abs(d[2])) * 1000
            key_ok = m["key"] == ref.get("key")
            fu = int(m.get("frames_used") or 0)
            self.say(f"测量{step}: "
                     + (f"Δx={dxy:.1f}mm Δz={dz:.1f}mm"
                        f"(实测 y {d_y_raw:+.1f}mm 已忽略) "
                        if ign_y else f"Δxy={dxy:.1f}mm Δz={dz:.1f}mm ")
                     + f"z_cam={m['z_cam_mm']:.0f}mm 帧{fu}/{gate['frames']}"
                     f" key={m['key']}"
                     + (f" Δθ画面={dyaw_cam:+.1f}°"
                        + (f"/θ基座={dyaw_base:+.1f}°"
                           if dyaw_base is not None
                           else "/θ基座不适用(码x轴≈基座Z轴,读数无意义)")
                        if dyaw_cam is not None else "")
                     + (" ⚠角度超容差" if dyaw_cam is not None
                        and abs(dyaw_cam) > tol_yaw else "")
                     + (" ⚠解码帧少,读数可能抖" if fu < 3 else "")
                     + ("" if key_ok else " ⚠码身份与参考不一致!"))
            self.runner.runlog.event(
                "gate_measure", self.arm, which=which, step=step,
                dxy_mm=round(dxy, 1), dz_mm=round(dz, 1),
                dyaw_cam_deg=(round(dyaw_cam, 2) if dyaw_cam is not None
                              else None),
                dyaw_base_deg=(round(dyaw_base, 2) if dyaw_base is not None
                               else None),
                yaw_base_ok=bool(yb_ok),
                dy_ignored_mm=(round(d_y_raw, 1) if ign_y else None),
                z_cam_mm=m["z_cam_mm"], key=m["key"],
                frames_used=m.get("frames_used"),
                spread_mm=m.get("spread_mm"))
            if not key_ok:
                self.runner.runlog.event(
                    "gate_fail", self.arm, which=which, step=step,
                    reason="key_mismatch", key=m["key"],
                    ref_key=ref.get("key"))
                raise ValueError(f"对准失败: 码身份变了(测到 {m['key']}, "
                                 f"参考 {ref.get('key')})—— 换码/挪码要重记参考")
            if step == 0:
                d0 = d
                cxy, cz, crit = dxy, dz, "基座Δ"
                ok = cxy <= gate["tol_xy_mm"] and cz <= gate["tol_z_mm"]
                if not ok and fu < int(gate["frames"]):
                    # 步0 复测: 解码帧不足时中值可能整批带偏(小码@0.4m
                    # 边际解码),单次读数超差不足以进修正循环 ——
                    # 2026-10-23 14:37 中间件 3/5 帧读出 Δxy 5.9mm 假
                    # 阳性,按它修正把臂真的挪走 5.8mm,视差循环从此追
                    # 噪声打转。静止复测一次: 达标即 T1 放行;仍超差取
                    # 两次中点降噪再修。臂静止,复测安全。
                    self.say(f"闸门[{where}]: 步0 超差但解码帧少({fu}/"
                             f"{gate['frames']})—— 静止复测一次再判")
                    m2 = measure_marker_base(
                        sess, finder, marker, size,
                        T_from(ep["position"], ep["orientation"]),
                        T_x, frames=int(gate["frames"]))
                    d2 = np.array(m2["p_base"]) - np.array(ref["p_base"])
                    if ign_y:
                        d2 = np.array([d2[0], 0.0, d2[2]])
                    dxy2 = float(np.hypot(d2[0], d2[1])) * 1000
                    dz2 = float(abs(d2[2])) * 1000
                    self.say(f"复测0: {'Δx' if ign_y else 'Δxy'}={dxy2:.1f}mm "
                             f"Δz={dz2:.1f}mm "
                             f"帧{int(m2.get('frames_used') or 0)}/"
                             f"{gate['frames']}")
                    self.runner.runlog.event(
                        "gate_measure", self.arm, which=which, step=0,
                        dxy_mm=round(dxy2, 1), dz_mm=round(dz2, 1),
                        z_cam_mm=m2["z_cam_mm"], key=m2["key"],
                        frames_used=m2.get("frames_used"),
                        spread_mm=m2.get("spread_mm"), recheck=True)
                    if dxy2 <= gate["tol_xy_mm"] and dz2 <= gate["tol_z_mm"]:
                        d, dxy, dz, ok = d2, dxy2, dz2, True
                    else:
                        d = (d + d2) / 2.0
                        dxy = float(np.hypot(d[0], d[1])) * 1000
                        dz = float(abs(d[2])) * 1000
                    d0, cxy, cz = d, dxy, dz
                corr = d                            # 首步: 基座系全量修正
            elif ref_pc is not None:
                # 修正后: 相机系相对参考录制的视差(对齐到位→≈0)
                r = np.array(m["p_cam"]) - ref_pc
                # 剩余视差(向量,非点)换回基座系: 只乘旋转,平移不参与
                rb = (T_from(ep["position"], ep["orientation"])[:3, :3]
                      @ T_x[:3, :3] @ r)
                if ign_y:
                    # 基座系 y(≈沿光轴的深度,小码远距时 ±4mm 跳)不判不修:
                    # 横向残差 = 基座 x/z,按 XY 容差判。否则闸门会追着深度
                    # 噪声一步步修(12-01 实测 3~5 步不收敛,8~13s)
                    d_y_raw = float(rb[1]) * 1000.0
                    corr = np.array([rb[0], 0.0, rb[2]])
                    cxy = float(np.hypot(rb[0], rb[2])) * 1000
                    cz = 0.0
                    crit = "视差(不含y)"
                    ok = cxy <= gate["tol_xy_mm"]
                else:
                    cxy = float(np.hypot(r[0], r[1])) * 1000
                    cz = float(abs(r[2])) * 1000
                    crit = "视差"
                    ok = cxy <= gate["tol_xy_mm"] and cz <= gate["tol_z_mm"]
                    corr = rb
            else:
                # 旧参考缺 end_pose: 退化为测量稳定性(码静止→Δ 应不变)
                dd = d - d0
                cxy = float(np.hypot(dd[0], dd[1])) * 1000
                cz = float(abs(dd[2])) * 1000
                crit = "稳定性"
                ok = cxy <= gate["tol_xy_mm"] and cz <= gate["tol_z_mm"]
                corr = dd
            # 收敛判据 = 平移 + 画面角(老参考没角度时只看平移)
            ok = ok and (dyaw_cam is None or abs(dyaw_cam) <= tol_yaw)
            if ok:
                head = (f"闸门[{where}]: ✓ "
                        f"{'T1 免修' if step == 0 else f'T2 第{step}步收敛'}"
                        f"({crit} {cxy:.1f}/{cz:.1f}mm"
                        + (f",Δθ画面 {dyaw_cam:+.1f}°"
                           if dyaw_cam is not None else "")
                        + ("" if step == 0 else
                           f",基座Δ {dxy:.1f}/{dz:.1f}mm 属预期(码静止)")
                        + ")")
                return _pass("T1" if step == 0 else "T2", head)
            if (float(np.hypot(corr[0], corr[1])) * 1000 > gate["max_corr_mm"]
                    or float(abs(corr[2])) * 1000 > gate["max_corr_mm"]):
                self.runner.runlog.event(
                    "gate_fail", self.arm, which=which, step=step,
                    reason="corr_over_limit", crit=crit,
                    cxy_mm=round(cxy, 1), cz_mm=round(cz, 1),
                    corr_mm=[round(float(v) * 1000, 2) for v in corr],
                    duration_s=round(time.monotonic() - m0, 3))
                # 分型: 视差巨大但基座Δ很小 = 码没动,是观察位姿与录参考
                # 时不一致(该路点录参考后重示教过)—— 17:04 料仓 65mm
                # 视差 vs 基座Δ 4.5mm 即此,别再吓人说是码被挪
                hint = (f"基座Δ仅 {dxy:.1f}/{dz:.1f}mm(码没动)但视差巨大"
                        f" → 观察位姿与录参考时不一致(该路点重示教过?),"
                        f"在观察位重录参考即可"
                        if max(cxy, cz) >= max(20.0, 3.0 * max(dxy, dz))
                        else "疑似工装被撞/码被挪/手眼可疑,"
                             "请人工确认后重记参考")
                raise ValueError(
                    f"闸门[{where}] 拒绝修正: {crit}待修"
                    f"({cxy:.1f}/{cz:.1f}mm) > 上限 {gate['max_corr_mm']}mm"
                    f" —— {hint}")
            if step >= int(gate["iterations"]):
                break
            # 旋转上限: 画面角超 max_corr_deg。分型与平移同思路 ——
            # 基座系码角没动 = 码没转,是到位姿态与录参考时不一致
            # (观察位重示教过/到位残差大),重录参考即愈;基座系也转了
            # = 码/工装真被转了,人工确认
            if dyaw_cam is not None and abs(dyaw_cam) > max_dyaw:
                self.runner.runlog.event(
                    "gate_fail", self.arm, which=which, step=step,
                    reason="yaw_over_limit",
                    dyaw_cam_deg=round(dyaw_cam, 2),
                    dyaw_base_deg=(round(dyaw_base, 2)
                                   if dyaw_base is not None else None),
                    limit_deg=max_dyaw,
                    duration_s=round(time.monotonic() - m0, 3))
                hint = (f"码没转(θ基座 {dyaw_base:+.1f}°)但画面角"
                        f"{dyaw_cam:+.1f}° → 到位姿态与录参考时不一致,"
                        "在观察位重录参考即可"
                        if dyaw_base is not None
                        and abs(dyaw_base) <= tol_yaw
                        else "码/工装真被转了或到位姿态大变,"
                             "人工确认后重记参考")
                raise ValueError(
                    f"闸门[{where}] 拒绝旋转修正: 画面角 {dyaw_cam:+.1f}°"
                    f" > 上限 {max_dyaw:.0f}° —— {hint}")
            need_tr = not (cxy <= gate["tol_xy_mm"]
                           and cz <= gate["tol_z_mm"])
            need_rot = dyaw_cam is not None and abs(dyaw_cam) > tol_yaw
            # 修正顺序: 先旋转后平移。相机装在离工具轴 ~83mm 的偏置位
            # (armright 实测),自转 6° 相机横向摆 ~8.7mm —— 若先修平移,
            # 视差里混着这个轨道位移,平移会追着它走偏再被旋转翻回来;
            # 先自转把相机转回参考位姿,复测的视差才是纯平移误差。
            lowres_rot = False
            if need_rot:
                # 纯工具自转修正: 画面角差 = 码绕相机光轴的转角,光轴≈
                # 工具Z(实机 1.5°,az=0.9997),末端绕工具Z 自转
                # φ=Δθ/az 恰好抵消。只动这一个自由度 —— 不绕基座 Z
                # (工具轴水平,绕基座 Z 会把进给方向甩出去,11-18 实测
                # "修正不对"的根因),不动位置(法兰中心在工具轴上)。
                # 旋转不走轴平移兜底(那是纯平移通道),IK 拒绝原样上抛
                roll = dyaw_cam / az
                cur = self.end_pose()
                q_new = _roll_tool_quat(cur["orientation"], roll)
                self.say(f"闸门[{where}]: T2 旋转修正 工具自转"
                         f" {roll:+.1f}°(画面角 {dyaw_cam:+.1f}°,"
                         f"位置不动)")
                self.runner.runlog.event(
                    "gate_fix_rot", self.arm, which=which, step=step,
                    dyaw_deg=round(dyaw_cam, 2),
                    roll_deg=round(roll, 2),
                    axis="tool_z", pos_moved=False,
                    az=round(az, 4))
                try:
                    self.move_target([float(v) for v in cur["position"]],
                                     quat_to_rpy_deg(q_new),
                                     f"align_fixrot{step}")
                except RobotError as e:
                    msg = str(e)
                    if ("几乎一致" not in msg and "无需运动" not in msg
                            and "near-zero trajectory" not in msg):
                        raise
                    lowres_rot = True     # 角差换算关节 < 分辨率,同 low_res
                if not lowres_rot:
                    continue        # 自转完成 → 复测后再修平移
            lowres_tr: str | None = None
            if need_tr:
                self.say(f"闸门[{where}]: T2 修正 "
                         f"{np.round(corr, 4).tolist()}m")
                self.runner.runlog.event(
                    "gate_fix", self.arm, which=which, step=step,
                    corr_mm=[round(float(v) * 1000, 2) for v in corr])
                try:
                    self.move_delta(corr, f"align_fix{step}")
                except RobotError as e:
                    msg = str(e)
                    if ("几乎一致" not in msg and "无需运动" not in msg
                            and "near-zero trajectory" not in msg):
                        raise
                    # 修正量低于运动学分辨率 —— IK 判定目标与当前位姿
                    # 等价拒绝出轨迹;降级轴平移后厂商接口同样拒(单次
                    # 平移须引起 ≥0.5° 关节变化,2026-10-23 13:39
                    # 观察位姿下 2.3mm 修正仅 0.385° 被拒即此)。
                    # 还有旋转待修时不能就此放行 —— 记下来,旋转修完
                    # 再一起判。
                    lowres_tr = (msg.split("near-zero trajectory:")[-1]
                                 .strip() if "near-zero trajectory" in msg
                                 else msg.split("(")[-1].split(")")[0])
            if (lowres_tr is not None or lowres_rot) \
                    and (not need_tr or lowres_tr is not None) \
                    and (not need_rot or lowres_rot):
                # 所有待修项都撞运动分辨率 floor 才放行;有一项正常
                # 执行了就继续循环复测(老逻辑:重测也一样,放行)
                parts = []
                if lowres_tr is not None:
                    parts.append(f"平移({lowres_tr})")
                if lowres_rot:
                    parts.append(f"旋转{dyaw_cam:+.1f}°")
                return _pass(
                    "T2",
                    f"闸门[{where}]: ✓ 修正量低于运动分辨率("
                    f"+".join(parts) + ")"
                    f" —— 按收敛放行(Δ {dxy:.1f}/{dz:.1f}mm ≈ 容差边缘)",
                    low_res=True)
        if (dxy <= gate["tol_xy_mm"] and dz <= gate["tol_z_mm"]
                and cxy <= 1.5 * gate["tol_xy_mm"]
                and cz <= 1.5 * gate["tol_z_mm"]
                and (dyaw_cam is None or abs(dyaw_cam) <= 1.5 * tol_yaw)):
            # 迭代用尽但基座Δ达标(码静止时与臂位姿无关的判据,抓取
            # 真正用的坐标)且视差未失控(<1.5×容差,只容噪声压线)→
            # 按噪声边缘放行,不停线。2026-10-23 14:37 中间件: 步0
            # 3/5 帧假阳性 5.9mm → 修正把臂挪走 → 视差追噪声反号震荡,
            # 3 步耗尽,视差 z 4.0x 恰压容差 4.0 停线,而基座Δ 1.0/1.0
            # 明明达标。视差 >1.5× 仍走停线,⑲"参考过期(65mm 视差)"
            # 分型不受影响。
            return _pass("T2", f"闸门[{where}]: ✓ T2 噪声边缘放行(基座Δ "
                         f"{dxy:.1f}/{dz:.1f}mm 达标,{crit} {cxy:.1f}/"
                         f"{cz:.1f}mm 压线,迭代用尽)", noise_edge=True)
        self.runner.runlog.event(
            "gate_fail", self.arm, which=which, reason="not_converged",
            crit=crit, cxy_mm=round(cxy, 1), cz_mm=round(cz, 1),
            dyaw_cam_deg=(round(dyaw_cam, 2) if dyaw_cam is not None
                          else None),
            dyaw_base_deg=(round(dyaw_base, 2) if dyaw_base is not None
                           else None),
            dxy_mm=round(dxy, 1), dz_mm=round(dz, 1),
            duration_s=round(time.monotonic() - m0, 3))
        # 保险: 失败时把两个判据都摆出来,并区分"参考观感过期"与
        # "码/工装真被挪了" —— 前者重录参考即愈,后者要人工确认
        hint = ("基座Δ已达标但视差超差 → 参考录制时的相机观感与当前不"
                "一致(链路变动/老参考),重录参考即可"
                if dxy <= gate["tol_xy_mm"] and dz <= gate["tol_z_mm"]
                else "基座Δ也超差 → 疑似码/工装被挪,人工确认后重录参考")
        if dyaw_cam is not None and abs(dyaw_cam) > tol_yaw:
            if dyaw_base is not None and abs(dyaw_base) > tol_yaw:
                why = f"(基座系 {dyaw_base:+.1f}° = 码真被转了,重录参考)"
            elif dyaw_base is not None:
                why = "(基座系码角正常 = 到位姿态差,重录参考/查回放残差)"
            elif not yb_ok:
                # 码 x 轴≈基座 Z 轴: θ基座是噪声,分不清"码转了"还是"到位姿态差"
                # —— 旧版在这里拿噪声读数硬判"码真被转了"(12-01 13:16 的
                # "基座系 -3.3° = 码真被转了"即误判),只说事实
                why = "(码x轴≈基座Z轴,基座系码角无法判读: 分不清码转还是到位差,人工确认)"
            else:
                why = "(基座系码角不可用,人工确认)"
            hint += f";画面角 {dyaw_cam:+.1f}° 未收敛" + why
        raise ValueError(f"闸门[{where}] {gate['iterations']} 步修正后仍超差"
                         f"({crit} {cxy:.1f}/{cz:.1f}mm"
                         + (f",画面角 {dyaw_cam:+.1f}°"
                            if dyaw_cam is not None else "")
                         + f",基座Δ {dxy:.1f}/{dz:.1f}mm) —— 停线。{hint}")

    # ------------------------------------------------------------ 左臂: 视觉吸取
    def _pick_or_skip(self, tag: str, from_current: bool = True):
        """左臂视觉吸取,或按 arms.armleft.skip_pick 跳过(2026-12-01)。

        skip_pick(按方案保存,默认关): 只测 PBVS/放料位用 —— A1 到位后不
        检测、不动臂、不吸真空,直接去 A2。A2 处的"放料"只是断真空指令,
        令牌/推杆/升降时序不变(裁剪方案靠断真空次数做料仓校验,不受影响)。
        关着时就是原来的 scan_and_pick 调用,行为逐位不变。
        tag 只进日志(pick1/pick2/…),区分循环里的第几次吸取 —— 同时记在
        _pick_tag 供料量预警算"本轮第几次吸取"(pick_material_need)。"""
        self._pick_tag = tag
        if self.runner.cfg["arms"][self.arm].get("skip_pick"):
            self.say(f"视觉吸取已跳过({tag};左臂『跳过视觉吸取』已勾选)"
                     " —— 不检测不吸取,A1 到位后直接去 A2")
            self.runner.runlog.event("action_skip", self.arm, action=tag,
                                     reason="skip_pick")
            return
        self.scan_and_pick(from_current=from_current)

    def _pick_pre_cal(self, tag: str) -> bool:
        """『校准期间左臂限速并行』下首轮、沿用右臂 Δ 之前的吸取(2026-12-15)。
        视觉吸取自己定位袋、不靠示教平移,没校准也能吸 —— 能吸就吸。吸不到
        (没检到袋 / 候选袋直线规划不出且臂还没动: _hold_no_target 与
        _manual_check_skip 抛出的 _RetryPickAfterCal)则不急着挂起报警: 等右臂
        启动PBVS 收尾、把 Δ 沿用给左臂(A1/A2 一起重解)后,回到校准好的 A1 重扫
        重吸一次 —— 整机停靠有偏差时,带上 Δ 的 A1 才是示教时那个吸取位。
        右臂没定标(无 Δ 可沿用)或重吸仍不成 → 照常走挂起路径(人工处理)。
        返回 True=沿用这一步在这里已经做过(含"右臂没定标";调用方据此不再去
        A2 前重复一次);False=这次吸取顺利,沿用留到去 A2 之前。"""
        self._pre_cal_retry = True
        try:
            self._pick_or_skip(tag)
            return False                      # 吸到了: 沿用留到去 A2 之前
        except _RetryPickAfterCal as e:
            why = str(e)
        finally:
            self._pre_cal_retry = False
        self.say(f"⏳ 校准前吸取未成({why}) —— 等右臂校准收尾、沿用 Δ 后回"
                 "校准好的 A1 重吸一次")
        if not self._adopt_shared_startup(head="A1"):
            self.say("启动误差共享: 本次无 Δ 可沿用 —— 回到原流程重试一次"
                     "(仍吸不到就照常挂起等人工)")
            self._pick_or_skip(tag)
            return True
        self.say("▶ 已沿用右臂启动误差: 回到校准好的 A1 重扫重吸")
        self.play_action("A1_transfer")
        self._pick_or_skip(tag)
        return True

    def _upright_cfg(self):
        """本臂的『颠倒袋自动转正』配置(arms.<arm>.upright_fix);没有就 None。
        配置里没有这一项(老方案/测试用的最小配置)一律当关。"""
        try:
            slot = (self.runner.cfg.get("arms") or {}).get(self.arm) or {}
        except AttributeError:                 # cfg 不是字典的极简桩
            return None
        return slot.get("upright_fix") or None

    def _upright_on(self) -> bool:
        """左臂『颠倒袋自动转正』开关(arms.armleft.upright_fix,按方案保存)。"""
        return bool((self._upright_cfg() or {}).get("enabled"))

    def _note_upright(self, row: dict):
        """吸住一袋后决定它要不要转正(arms.armleft.upright_fix,2026-12-07):
        袋头朝下 = 颠倒 → 记下 J7 转角,紧随其后的 A2 回放用 j7_fix 消费。
        开关关着 / 不颠倒 / 朝向未知 / 非裁剪方案 → 0(不转),行为与原先逐位
        一致。只在裁剪方案生效: 那里的 A2 是关节回放;经典流程 A2 走笛卡尔
        重锚,直线规划器带不了 180° 腕部自转(见 _loop_left 处的说明)。"""
        self._bag_j7_deg = 0.0
        up = bag_upside_down(row)
        u = (self._upright_cfg() or {})
        if up is None:
            if u.get("enabled"):
                self.say("袋头朝向未知(检测无关键点) —— 不转正,按原方向放")
            return
        if not up:
            return
        if not u.get("enabled"):
            self.say("这袋颠倒(袋头朝下),但左臂『颠倒袋自动转正』没勾 —— "
                     "按原方向放")
            return
        try:
            cutter = bool((self.runner.cfg.get("cutter") or {}).get("enabled"))
        except AttributeError:                 # cfg 不是字典的极简桩
            cutter = False
        if not cutter:
            self.say("这袋颠倒(袋头朝下),但本方案没启用裁剪编排 —— "
                     "『颠倒袋自动转正』只在裁剪方案(流水线3)生效,按原方向放")
            return
        fix = float(u.get("j7_deg", -180.0))
        self._bag_j7_deg = fix
        self.say(f"⚠ 这袋颠倒: A2 点1→点2 这一段里只转 J7 {fix:+.0f}° 转正"
                 "(吸嘴位置不动,其余关节照示教走);放完回 A1 时 J7 自动转回")

    def _scan_for_pick(self, pcfg: dict, from_current: bool,
                       rescan: bool = False) -> list:
        """① 物料检测: (回扫描位 →) 取帧 → YOLO+深度 → 基座系点位 → 分层排序。
        rescan=True: 人工确认继续后的重扫 —— 臂没动过,但现场可能被动过
        (袋被拿走/挪位),所以不沿用挂起前那份扫描结果。"""
        self.set_phase("rescan" if rescan else "scan")
        if rescan:
            self.say("① 重扫: 人工确认后现场可能被动过,重新取帧检测")
        elif from_current:
            self.say("① 物料检测: 从当前位(A1 吸取位)取帧 → YOLO+深度"
                     " → 基座系定位")
            time.sleep(pcfg.get("settle_s", 0.5))   # A1 到位后稳一稳再取帧
        else:
            self.say("① 物料检测: 回扫描位 → 取帧 → YOLO+深度 → 基座系定位")
        # DepthError(没检到目标 / 取帧·深度会话 / 检测服务出错)原样上抛,由
        # _scan_or_hold 接住转成"挂起等人工"(2026-12-09;此前重扫时这里转成
        # ValueError 直接停线)。取帧在回放扫描位之后,抛出来时臂一定没在动。
        out = scan_once(self.robot, self.runner.pick_adapter, pcfg,
                        replay=not from_current, say=self.say)
        return out["rows"]

    def _scan_or_hold(self, pcfg: dict, from_current: bool, rescan: bool) -> list:
        """扫描,直到拿到可吸目标: 没检到 / 取帧·深度·检测服务出错 → **不停线**,
        臂停在当前位(手上无料)挂起等人工,人工补料或修好相机后点「继续」→ 重扫。
        还是没有就再挂起(每次都是新警报)。"""
        while True:
            try:
                rows = self._scan_for_pick(pcfg, from_current, rescan=rescan)
                why = "" if rows else "检测为空(或深度全部无效)"
            except DepthError as e:
                rows, why = [], str(e)
            if rows:
                return rows
            self._hold_no_target(reason=why)
            rescan = True

    def _hold_no_target(self, *, reason: str = "",
                        skipped: list | None = None, n_rows: int = 0) -> None:
        """没有可吸的目标 —— 没检到袋,或检到的都是本次运行里人工确认跳过的袋:
        臂不动、手上无料,流水线挂起 + 警报(不是报错终止,2026-12-09)。
        skipped 给了(能吸的都跳过了): 人工处理后「继续」= 已跳过的袋全部重新尝试
        再重扫(不这样的话重扫还是全跳过,等于死循环);没给(一袋都没有): 继续 = 重扫。"""
        if skipped:
            labels = "、".join(str(d.get("label") or "?") for d in skipped)
            what = f"扫描到 {n_rows} 袋,本次运行能吸的都已跳过({labels})"
            fix = ("请人工处理这些袋(摆到可吸的位置,或拿出料筐)后点继续 —— "
                   "继续后已跳过的袋全部重新尝试,并重新扫描")
        else:
            what = "物料检测没有可吸的目标"
            fix = ("请补料(或到『物料检测』页检查检测配置/光照/相机)后点继续 —— "
                   "继续后将重新扫描,按顺序吸取")
        if getattr(self, "_pre_cal_retry", False):
            # 校准期间左臂限速并行 · 校准前吸取(2026-12-15): 这会儿右臂可能还在
            # 定标、左臂 A1 还没带上 Δ —— 先不挂起报警,折回 _pick_pre_cal: 等校准
            # 收尾、沿用 Δ 后回校准好的 A1 重吸一次。此刻臂停在扫描位、手上无料
            raise _RetryPickAfterCal(f"{what}({reason})" if reason else what)
        self.say(f"⏸ {what}: 臂停在当前位、手上无料,流水线暂停等人工 —— {fix}")
        # 箱空了/全跳过了: 之前那条"料量不足"的预警已被这条警报覆盖
        self.runner.clear_warning("pick_low_material")
        self.runner.hold(
            self, key="pick_no_target", code="pick_no_target",
            phase="wait_no_target", title="无可吸目标",
            message=f"{what}: 流水线已暂停(臂停在当前位,手上无料) —— {fix}",
            reason=reason, resume_label="▶ 继续(重新扫描)", fix=fix,
            extra={"action": "rescan", "group": "pick_material"})
        if skipped:
            self.runner.pick_deferred.clear()
            self.say("▶ 人工确认继续: 已跳过的袋全部重新尝试,重扫后按顺序吸")
        else:
            self.say("▶ 人工确认继续: 重新扫描料筐")

    def _warn_low_material(self, n_avail: int):
        """料量预警(2026-12-09,**不暂停**): 箱内可吸的袋数不够需求就提前知会,
        好让人去备料。需求口径见 pick_material_need —— 有轮次 = 本次运行剩余全部,
        连续 = 本轮剩余 + 下一轮。够了(或人工已补上)自动撤掉;同一时刻只有一条
        (同 key 刷新,不刷屏)。只数"检到且没被跳过"的袋,不预判可达性。"""
        d = self.pick_material_need()
        if n_avail >= d["need"]:
            self.runner.clear_warning("pick_low_material")
            return None
        short = d["need"] - n_avail
        scope = (f"本次运行还需 {d['need']} 袋" if d["rounds_left"]
                 else f"本轮剩余+下一轮需 {d['need']} 袋")
        msg = (f"料量预警: 箱内可吸 {n_avail} 袋,{scope}(还差 {short} 袋)"
               " —— 请准备补料(不暂停;吸完没料会暂停在那里等补料)")
        self.say(f"⚠ {msg}")
        return self.runner.warn(
            key="pick_low_material", code="pick_low_material", arm=self.arm,
            title="料量不足", message=msg,
            reason=f"可吸 {n_avail} 袋 < 需求 {d['need']} 袋",
            extra={"available": n_avail, "short": short, **d})

    def pick_material_need(self) -> dict:
        """本轮/本次运行的吸取需求(料量预警的口径):
        per=每轮吸几次(裁剪方案 2:第①摞+第②摞;经典流程 1);idx=本次是本轮第几次;
        need_this=含本次本轮还要吸几次;rounds_left=含本轮还剩几轮(None=连续不限轮);
        need=要比较的需求数(有轮次=本次运行剩余全部所需;连续=本轮剩余+下一轮)。"""
        per = 2 if self.runner.cutter_on() else 1
        tag = str(getattr(self, "_pick_tag", "pick") or "pick")
        idx = int(tag[4:]) if tag.startswith("pick") and tag[4:].isdigit() else 1
        idx = max(1, min(idx, per))
        left = (max(0, int(self.max_cycles) - int(self.cycles))
                if self.max_cycles else None)
        need = per - (idx - 1) + ((left - 1) * per if left else per)
        return {"per": per, "idx": idx, "need_this": per - (idx - 1),
                "rounds_left": left, "need": need}

    def _manual_check_skip(self, row: dict, aim, why: str,
                           moved: bool = False) -> None:
        """这一袋直线规划不出(或超水平行程护栏): 臂不动 → 发人工干预信号
        并把流水线**挂起**(不算失败、轮次不丢),等人工在横幅点「继续」
        (软停/急停/终止则在挂起里抛 _Abort)→ 把它记入本次运行已跳过。
        绝不自动退回分段走廊: 整箱俯视布局下走廊的"降"段其实是贴着袋面的
        横向平移,会掠过整排袋/箱壁。
        moved=True(2026-12-15): 调用方说明规划失败前臂已经动过(过渡点模式下
        已先走到过渡点)—— 这时『校准前吸取』的自动折返不接(臂不在 A1,回 A1
        的路径没有保证),照常走人工挂起。"""
        if not moved and getattr(self, "_pre_cal_retry", False):
            # 校准期间左臂限速并行 · 校准前吸取: 臂还在 A1、没动过 —— 不挂起,
            # 折回 _pick_pre_cal(等校准收尾、沿用 Δ 后回校准好的 A1 重吸一次)
            raise _RetryPickAfterCal(f"袋 {row.get('label', '?')} 直线规划不出: {why}")
        self.runner.hold_for_manual_check(self, row, aim, why)
        d = self.runner.defer_pick(row, why)
        self.say(f"▶ 人工确认继续: {d.get('label')} 本次运行不再吸,"
                 "重扫后按顺序吸下一袋")
        # (manual_resume 事件由 FlowRunner.hold 放行时统一落,这里不再重复记)

    def _pick_candidate(self, pcfg: dict, row: dict, rows: list):
        """对一个候选袋: 算 aim → 护栏 → 直线到位。臂只在规划成功后才动。
        成功返回 {aim_xy, aim_z, tgt_rpy}(下压段用);规划不出 → 走
        _manual_check_skip 后返回 None(调用方重扫再选下一袋)。"""
        bag_label = row.get("label") or f"L{row.get('layer')}-#{row.get('slot', row.get('order'))}"
        # 袋头朝向(颠倒袋转正的依据,2026-12-07): 偏角≈0 正立 / ≈±180 颠倒
        upside = bag_upside_down(row)
        dev = row.get("head_dev_deg")
        dev_txt = ("袋头偏角未知(检测无关键点)" if dev is None else
                   f"袋头偏角 {float(dev):+.1f}°")
        self.say(f"吸取目标 {bag_label}(顺位#{row['order']}) "
                 f"{row['cls']} z={row['z_mm']:.0f}mm"
                 + (f";⚠ 颠倒({dev_txt},袋头朝下)" if upside
                    else (f";{dev_txt}" if self._upright_on() else "")))
        self.runner.runlog.event(
            "scan", self.arm, rows=len(rows), target_order=row["order"],
            layer=row["layer"], slot=row.get("slot"), label=bag_label,
            cls=row["cls"],
            z_mm=round(float(row["z_mm"]), 1),
            p_base_mm=[round(float(v) * 1000.0, 1) for v in row["p_base"]],
            head_dev_deg=(round(float(dev), 2) if dev is not None else None),
            upside_down=upside)
        res = (np.array(pcfg.get("residual_mm", [0, 0, 0]), float) / 1000.0
               + per_bag_residual(pcfg, row))
        aim_xy = np.array(row["p_base"][:2]) + res[:2]
        aim_z = row["p_base"][2] + pcfg["hover_mm"] / 1000.0 + res[2]
        aim = [float(aim_xy[0]), float(aim_xy[1]), float(aim_z)]
        cur = self.end_pose()
        horiz = float(np.linalg.norm(aim_xy - np.array(cur["position"][:2])))
        if horiz > pcfg["max_horiz_m"]:
            # 这一袋超出允许行程: 同"不可达"处理(挂起 → 人工确认 → 跳过)
            self._manual_check_skip(
                row, aim, f"水平行程 {horiz * 1000:.0f}mm 超上限"
                          f" {pcfg['max_horiz_m'] * 1000:.0f}mm")
            return None
        align = pcfg.get("align")
        if align:                                    # 深度护栏(台面高度)
            dz = abs(aim_z - float(align["z_ref_m"]))
            if dz > pcfg["max_dz_m"]:
                # 基准整体不对(台面/标定变了): 不是某一袋的问题,停线
                why = (f"深度基准差 {dz * 1000:.0f}mm 超上限 "
                       f"{pcfg['max_dz_m'] * 1000:.0f}mm"
                       "(台面高度变了?重新校正)")
                sig = self.runner.raise_intervention(
                    code="bag_unreachable", arm=self.arm, bag=row,
                    aim_m=aim, reason=why)
                raise PickUnreachableError(
                    row, aim=aim, reason=why, signal=sig)
        top_z = max(r["p_base"][2] for r in rows)
        cruise_z = max(top_z + pcfg["cruise_clearance_mm"] / 1000.0,
                       cur["position"][2])
        # ②③ 移到物料上方并下降: 沿用『物料检测』页 motion_mode 设置
        # (direct=一键直达一段直线;corridor=升越顶→转姿态→水平→降)
        cur_rpy = quat_to_rpy_deg(cur["orientation"])
        tgt_rpy = list(align["rpy_deg"]) if align else cur_rpy   # 对准姿态
        ret_pos, ret_rpy = list(cur["position"]), cur_rpy   # 返回终点(默认=下探前)
        # 实走的笛卡尔段 [(pos, rpy)]: 吸完由 _pick_retreat 逆序原路退回
        path = []

        def go(pos, rpy, name):
            self.move_target(pos, rpy, name)
            path.append(([float(v) for v in pos], [float(v) for v in rpy]))

        def _corridor():
            """分段走廊: 升越顶→(差>2°)转姿态→水平平移→降(不可达退层内)。
            只在页面显式选 corridor 时走(不是兜底)。"""
            self.set_phase("pick_hover")
            now = self.end_pose()
            rpy_now = quat_to_rpy_deg(now["orientation"])
            self.say(f"② 分段走廊: 越顶 z={cruise_z:.3f}m"
                     f"(最高面 {top_z:.3f}m+{pcfg['cruise_clearance_mm']:.0f}mm)"
                     f"|水平行程 {horiz * 1000:.0f}mm")
            go([now["position"][0], now["position"][1], cruise_z],
               rpy_now, "lift")
            if align and max(abs(a - b) for a, b in
                             zip(tgt_rpy, rpy_now)) > 2.0:
                go(self.end_pose()["position"], tgt_rpy, "rotate")
            try:
                go([aim_xy[0], aim_xy[1], cruise_z], tgt_rpy, "horizontal")
            except RobotError as e:
                layer_z = row["p_base"][2] + pcfg["hover_mm"] / 1000.0
                self.say(f"越顶平移不可达({e});退层内走廊 z={layer_z:.3f}m")
                go([aim_xy[0], aim_xy[1], layer_z], tgt_rpy, "horizontal")
            self.set_phase("pick_descend")
            go([aim_xy[0], aim_xy[1], aim_z], tgt_rpy, "descend")

        self.set_phase("pick_hover")
        if pcfg.get("motion_mode") == "direct":
            # 一键直达: 当前位→袋心 aim 单段直线,姿态同步转到示教对准姿态。
            # 规划不出(不可达/跳解护栏拒)时禁止退回分段走廊,也不停线:
            # 挂起等人工确认,确认后跳过这袋吸下一袋(_manual_check_skip)。
            # 2026-12-11 过渡点(avoid_gate): 先到示教的过渡点,再从过渡点
            # 一段直线去袋心 —— A1/扫描位到深袋的斜线会擦筐底/下层袋。
            # 只对"画面靠下那排"生效(上面行直接去袋心);走过渡点的吸完
            # 只退回过渡点就停(返回终点=过渡点,不再回 A1 末点)。
            av = (pcfg.get("avoid_pose") or {}) if pcfg.get("avoid_gate") else {}
            av_ep = av.get("end_pose") or {}
            use_gate = bool(av_ep.get("position") and av_ep.get("orientation"))
            if use_gate:
                use_gate, why = row_is_lower(rows, row)
                self.say(f"过渡点判定: {why} → "
                         f"{'走过渡点' if use_gate else '上面行,直接去袋心'}")
            if use_gate:
                av_pos = [float(v) for v in av_ep["position"]]
                av_rpy = quat_to_rpy_deg(av_ep["orientation"])
                self.say(f"② 过渡点→袋心 两段直线(过渡点 "
                         f"{av.get('created', '?')} 示教;规划不出则挂起"
                         "等人工确认)")
                # 两段分开接: 第一段(→过渡点)规划失败时臂还在 A1;第二段
                # (过渡点→袋心)规划失败时臂已离开 A1 —— 『校准前吸取』的自动
                # 折返只接前者(2026-12-15,见 _manual_check_skip 的 moved)
                try:
                    go(av_pos, av_rpy, "direct_gate")
                except RobotError as e:
                    if getattr(e, "plan_failed", False):
                        self._manual_check_skip(row, aim, str(e))
                        return None
                    raise        # 运动后验证失败等: 臂已动,按原逻辑停线
                try:
                    go(aim, tgt_rpy, "direct")
                except RobotError as e:
                    if getattr(e, "plan_failed", False):
                        self._manual_check_skip(row, aim, str(e), moved=True)
                        return None
                    raise        # 运动后验证失败等: 臂已动,按原逻辑停线
                ret_pos, ret_rpy = av_pos, av_rpy   # 返回终点 = 过渡点
            else:
                dist = float(np.linalg.norm(
                    np.array(aim) - np.array(cur["position"])))
                self.say(f"② 一键直达: 当前位→aim 一段直线 {dist * 1000:.0f}mm"
                         "(规划不出则挂起等人工确认,不退回分段走廊)")
                try:
                    go(aim, tgt_rpy, "direct")
                except RobotError as e:
                    if getattr(e, "plan_failed", False):
                        self._manual_check_skip(row, aim, str(e))
                        return None
                    raise        # 运动后验证失败等: 臂已动,按原逻辑停线
        else:
            _corridor()
        return {"aim_xy": aim_xy, "aim_z": aim_z, "tgt_rpy": tgt_rpy,
                # 原路退回用: 来路 + 退回终点(走过渡点的=过渡点,否则=下探前位姿)
                "path": path,
                "start_pos": [float(v) for v in ret_pos],
                "start_rpy": ret_rpy}

    def scan_and_pick(self, from_current: bool = False):
        """物料检测 + 吸取 —— 与『物料检测』页一步到位同款行为:
        ①回放扫描位→YOLO+深度定位 ②③按 pick 配置 motion_mode 二选一:
        direct=一键直达(当前位→aim 一段直线)/
        corridor=升越顶→(差>2°)转对准姿态→水平平移→下降(仅页面显式选择)
        ④下压(沿工具系 Z+/吸嘴轴向) ⑤真空/保持沿用 pick 配置。吸完后按
        pick 配置 return_mode(与『物料检测』页同一个开关): safe(默认)=
        沿下探来路原路退回下探前位姿再交给示教动作(_pick_retreat,
        2026-12-04);none = 吸完即止,示教动作从筐内袋位直接接管(旧行为)。
        每个子步独立 phase(scan/pick_hover/…/pick_grab):
        运行徽章、单步确认与 phase_times 都按子步呈现,不再笼统一个"pick"。
        from_current=True(流水线3 裁剪方案): A1 吸取位到位后调用 ——
        不回放扫描位/悬停位,稳一稳直接从当前位姿(A1 末点)取帧检测,
        A1 末点本身就是吸取悬停几何,后续对准/下压照常。

        整箱顺序(2026-12-04): scan_once 已按 层(上→下)·右→左·固定位号
        排好,队首 = 当前最高层最右一袋。队首直线规划不出 → 不停线: 臂
        不动,发人工干预信号并挂起,人工点「继续」后跳过这袋(本次运行内
        按位置记住)、重扫、按顺序吸下一袋。

        没有可吸目标(2026-12-09): 没检到袋 / 检到的都已被跳过 / 取帧·检测出错
        —— 同样不停线: 挂起 + 警报,人工补料(或处理那些袋)后点「继续」重扫接着
        吸(此前是 ValueError 直接停线)。料量不够本轮/本次运行所需 → 先出黄色
        预警,不暂停(_warn_low_material)。"""
        pcfg = pick_store.load_config()
        if not from_current and not pcfg.get("scan_pose"):
            raise ValueError("左臂扫描位未示教 —— 请在『物料检测』页"
                             "『存当前为扫描位』")
        rows = self._scan_or_hold(pcfg, from_current, rescan=False)
        # ①+ 悬停位关节回放(不过 IK): 扫描位求视野、悬停位求吸取几何,
        # 料仓在工作空间边缘时二者不可兼得(2026-11-09 扫描位→袋的笛卡尔
        # IK 解分支翻转被 45° 护栏拒)。悬停位示教于袋上方·同解枝,
        # 关节回放无跳解,后续小行程笛卡尔下探从这里出发。
        # (from_current 时跳过: A1 末点就是示教的吸取位,不再另回悬停位)
        hover_pose = pcfg.get("hover_pose")
        if hover_pose and not from_current:
            self.set_phase("pick_hovermove")
            self.say(f"①+ 关节回放悬停位"
                     f"({hover_pose.get('created', '?')} 示教)")
            self._traj([{"joints_deg": hover_pose["joints_deg"]}],
                       self._cal_speed(speed_store.get_speed(self.arm)),
                       "hover_replay")
        while True:
            # 整箱顺序(2026-12-04): rows 已按 层(上→下)·右→左·固定位号排好;
            # 本次运行里人工确认跳过的袋(按位置记)不再吸
            cand = [r for r in rows if not self.runner.is_pick_deferred(r)]
            if not cand:
                # 检到的袋全是本次运行里人工确认跳过的: 挂起等人工处理(不再是停线)
                self._hold_no_target(reason="能吸的都已跳过",
                                     skipped=list(self.runner.pick_deferred),
                                     n_rows=len(rows))
                rows = self._scan_or_hold(pcfg, from_current, rescan=True)
                continue
            self._warn_low_material(len(cand))
            ctx = self._pick_candidate(pcfg, cand[0], rows)
            if ctx is not None:
                self._note_upright(cand[0])      # 颠倒袋? 记下 J7 转角给 A2
                break
            # 有一袋挂起后人工确认了继续: 现场可能被动过,重扫再选下一袋
            rows = self._scan_or_hold(pcfg, from_current, rescan=True)
        aim_xy, aim_z, tgt_rpy = ctx["aim_xy"], ctx["aim_z"], ctx["tgt_rpy"]
        # ④ 下压(沿工具系 Z+/吸嘴轴向,与页面一致)
        press = float(pcfg.get("press_mm") or 0.0)
        if press > 0:
            self.set_phase("pick_press")
            self.say(f"④ 下压: 沿吸嘴轴向(工具Z+) {press:.1f}mm")
            dvec = rpy_deg_to_R(*tgt_rpy) @ np.array(
                [0.0, 0.0, press / 1000.0])
            xy = [aim_xy[0] + float(dvec[0]), aim_xy[1] + float(dvec[1])]
            pz = aim_z + float(dvec[2])
            self.move_target([xy[0], xy[1], pz], tgt_rpy, "press")
            ctx["path"].append(([xy[0], xy[1], pz],
                                [float(v) for v in tgt_rpy]))
        # ⑤ 吸取: 真空方式沿用『物料检测』页设置(manual=保持窗口内人工
        #    接真空;gripper=夹爪联动自动)。吸完后按同一页的『返回』设置:
        #    safe(默认)= 沿下探来路原路退回下探前位姿(_pick_retreat),再由
        #    示教动作接管;none = 吸完即止,示教动作从筐内袋位直接接管
        #    (2026-10-22 的旧行为 —— 单点吸取时代定的,那时袋位就在吸取位)
        self.set_phase("pick_grab")
        self.runner.vacuum(self, "grab", vac=pcfg.get("vacuum"),
                           hold_s=float(pcfg.get("hold_s", 2.0)))
        # ⑤+ 吸完上抬(可选, lift_mm>0;2026-12-04): 下压的反方向(工具 Z− =
        #    吸嘴轴向上),与『物料检测』页同一个"上抬mm"。抬起后来路里袋面
        #    高度的档位换成抬起点,原路退回从抬起点出发、不回降袋面。
        lift = float(pcfg.get("lift_mm") or 0.0)
        if lift > 0:
            self.set_phase("pick_lift")
            self.say(f"⑤ 吸完上抬: 沿吸嘴轴反方向(工具Z−)抬起 {lift:.1f}mm")
            lp, lr = lift_target(self.end_pose(), lift)
            self.move_target(lp, lr, "pick_lift")
            lift_replaces_bag_level(ctx["path"], lp, lr, pressed=press > 0)
        if pcfg.get("return_mode", "safe") == "safe":
            self._pick_retreat(ctx)

    def _pick_retreat(self, ctx: dict):
        """⑥ 原路退回: 吸完沿下探来路把实走的笛卡尔段逆序重走,回到下探
        前位姿(裁剪流水线 = A1 末点;回扫描位的方案 = 扫描位/悬停位)。
        之后的示教动作(A2_place / A1_transfer)从这个料筐外的固定姿态
        出发,而不是从筐内袋位做一次不受控的大关节插补(2026-11-30 用户:
        回位路径与下探不同、先动大关节后动末端会打到)。
        与『物料检测』页同一个 return_mode 开关、同一套走法
        (pick_flow.PickJob._return_safe)。

        吸完上抬过(lift_mm>0)时来路的袋面档位已换成抬起点
        (lift_replaces_bag_level): 从抬起点直接去下一档,不回降袋面。
        没有替代路径: 退回段规划不出/段后超差即停线 —— 此时臂吸着袋停在
        筐内,真空不会自己断,须人工处理。"""
        path = ctx.get("path") or []
        if not path:
            self.say("⑥ 原路退回: 本次没有已走的下探段,跳过")
            return
        self.set_phase("pick_retreat")
        self.say(f"⑥ 原路退回: 沿下探来路逆序重走 {len(path)} 段,"
                 "回下探前位姿(示教动作从这里接管)")
        # 最后一档就是当前位(段后验证容差内),不必再走。其余各档用很紧的
        # 容差判"已在该目标"(same_pose: 1.5mm/1° —— 放宽到段后验证的几毫米,
        # 5mm 的下压段会被当成已到位跳过,退回线就偏了一个下压量)
        n = 0
        for pos, rpy in reversed(path[:-1]):
            if same_pose(self.end_pose(), pos, rpy):
                continue
            n += 1
            self.move_target(pos, rpy, f"pick_retreat{n}")
        sp, sr = ctx["start_pos"], ctx["start_rpy"]
        if not same_pose(self.end_pose(), sp, sr):
            n += 1
            self.move_target(sp, sr, f"pick_retreat{n}")
        self.say(f"⑥ 原路退回完成: {n} 段,已回下探前位姿")

    # ------------------------------------------------------------ 循环体
    def _loop(self):
        if self.arm == "armleft":
            if self.runner.cutter_on():
                self._loop_left_cutter()
            else:
                self._loop_left()
        else:
            self._loop_right()          # 裁剪方案下仅中心锁自动失效,
                                        # 编排不变: 等 FILLED→B1→B2夹→
                                        # EMPTY→B3→B4(±B0/B5)

    def _end_of_cycle(self, note: str) -> bool:
        """循环收尾共法: 轮次/单臂测试判定,True=应停止循环。"""
        if self.single_shot:
            if self.cycles >= (self.max_cycles or 1):
                self.say(f"◎ 单臂测试: {self.cycles} 个循环完成,自动停止"
                         f"({note})")
                return True
            return False
        if self.max_cycles and self.cycles >= self.max_cycles:
            self.say(f"◎ 已跑满 {self.max_cycles} 轮,自动停止({note})")
            return True
        return False

    def _cutter_aborted(self, fn, *a, **kw):
        """裁剪动作包装: 软停期间的等待中断转 _Abort(不算失败),
        其余 CutterError 原样上抛 → 停线。"""
        try:
            return fn(*a, **kw)
        except CutterAborted:
            raise _Abort() from None

    def _spawn(self, fn, name):
        """起后台线程(裁剪编排的并行机构步,守护线程随进程退出)。
        本地测试把它替换成同步执行,时序断言才是确定的。"""
        threading.Thread(target=fn, daemon=True, name=name).start()

    def _wait_evt(self, evt, err_box=None):
        """等 threading.Event(0.2s 步进,软停可断);err_box 带错则上抛。
        主线程与后台机构线程共用同一等待语义。"""
        while not evt.is_set():
            self.check_abort()
            evt.wait(0.2)
        if err_box is not None and "err" in err_box:
            raise err_box["err"]

    def _cut_step(self, step: str, t0: float, *, cycle: int | None = None,
                  ok: bool = True, err: str | None = None):
        """裁剪机构步落 jsonl(kind=cutter,独立并行车道) + runner 环形账本
        (轮次汇总取数用)。机构步与臂动作并行,不挂臂名(arm=None)。"""
        t1 = time.time()
        rec = {"step": step, "cycle": self.cycles + 1 if cycle is None
               else cycle, "t0": t0, "t1": t1,
               "dur": round(t1 - t0, 3), "ok": ok, "err": err}
        try:
            self.runner._cut_steps.append(rec)
        except Exception:                                      # noqa: BLE001
            pass
        self.runner.runlog.event(
            "cutter", None, step=step, cycle=rec["cycle"],
            t_start=flow_runlog.iso(t0), t_end=flow_runlog.iso(t1),
            duration_s=rec["dur"], ok=ok, error=err)

    def _has_center_marks(self, names) -> bool:
        """相关动作任一路点带"中点"标记 → 中心互斥走路点级(标记段
        进前抢锁/走到非标记点交锁,由 play_action 管理);都不标=维持
        整段互斥(A1→A2 / B1→B2 一把锁,循环包裹)。"""
        acts = self.runner.cfg["arms"][self.arm]["actions"]
        return any(bool(w.get("center"))
                   for nm in names for w in acts[nm]["waypoints"])

    def _latch_startup_delta(self, adopt: dict | None = None):
        """启动PBVS定标(gate.mode=startup): 流程首个启用的闸门收敛后,
        把 Δ锚 固化为本轮全程修正 —— 本臂所有非空动作的各路点
        end_pose+Δ 后以"该点示教关节"为起点重解 IK(同分支,45°跳解
        护栏照常),得到平移后的关节角;此后所有轮次按平移关节回放
        (回放/补走/等待/中点锁/真空时序全不变),过程中的闸门全跳过。

        适用前提: 偏差来源是整机挪动/工装整体平移(所有站同一 Δ)。
        单站独立漂移(只挪了一个工装)不适用 —— 用默认 verify 逐站修。
        Δ 来源优先用闸门实测的码位移 d(基座系,见 align_gate 里的
        _startup_meas_d),没有才退回 Δ锚;每个重解结果再用 FK 复核
        (平移后末端位移 vs Δ,残差>0.5mm=IK 解走了别的分支,停线)。
        重解失败(不可达/跳解)= 该点位偏移后到不了,立即停线: 此时臂
        还在观察位,安全;提示减小挪动量或重示教该动作。

        旋转传播(2026-11-18,当日二修=实测旋转矩阵): 闸门同次测量锁存
        码姿态的完整变化 ΔR = R_now @ R_ref⁻¹(任意轴,不假设基座 Z ——
        本机观察位工具Z≈基座+Y,码面绕自身法向转=绕基座Y/Ry 转,旧版
        绕基座 Rz 跟转,轴差 90°,实测"应用的旋转轴不对";且竖直面码的
        基座 yaw 投影病态,旧读数可假到几十度)。ΔR 角度 > rot_min_deg
        才传播,路点更新为"绕参考码位置按 ΔR 刚体转 + Δ 平移"(对一般
        刚体运动是精确分解),姿态跟着转(夹爪对齐转过的工件),日志带
        转轴便于核对。到位姿态差不进传播(下游回放示教关节,姿态本来
        就对)。FK 复核同步刚体化。老参考没存 R_marker_base → 仅平移,
        行为与纯平移版逐位一致。

        adopt(2026-12-01 启动误差跨臂共享,见 _adopt_shared_startup): 不用
        本臂测量,直接沿用对臂"实际应用的刚体运动" —— 已换算到本臂基座系
        (_right_motion_to_left): off=平移, dR/dtheta/daxis=码转(None=无),
        pivot=参考码位置。重解/FK 复核/失败停线与自测是同一段代码。
        定标成功后把实际应用的运动留在 _startup_applied 供对臂沿用。"""
        if adopt is None:
            off = (self._startup_meas_d if self._startup_meas_d is not None
                   else self._gate_offset)
            dR = self._startup_meas_dR
            dtheta = self._startup_meas_dtheta  # 仅消息/日志用(ΔR 的角度)
            daxis = self._startup_meas_daxis
            marker_pos = self._startup_meas_marker
            head = "启动PBVS"
        else:
            off = np.asarray(adopt["off"], float)
            dR = adopt.get("dR")
            dtheta = adopt.get("dtheta")
            daxis = adopt.get("daxis")
            marker_pos = adopt.get("pivot")
            head = "启动PBVS·左臂沿用右臂Δ"
        self._gate_offset = None
        self._startup_delta = np.zeros(3)
        self._shifted_wps = {}
        rot_min = float(self.runner.cfg["gate"].get("rot_min_deg", 0.5))
        if dR is not None and abs(dtheta) < rot_min:
            dR = dtheta = None                  # 角度死区,不值得重解姿态
        if dR is not None and marker_pos is None:
            self.say(f"{head}: ⚠ 测到码转 {dtheta:+.1f}° 但缺码位置,"
                     "旋转不传播(仅平移)—— 重录参考可修")
            dR = dtheta = None
        if off is None:
            self.say(f"{head}: 闸门通过但无 Δ(未取到测量值),"
                     "后续按原示教回放")
            return
        mm = float(np.linalg.norm(off)) * 1000.0
        if mm < float(self._mv_cfg()["reanchor_min_mm"]) \
                and dR is None:
            self.say(f"{head}: Δ {mm:.2f}mm < "
                     f"{self._mv_cfg()['reanchor_min_mm']}mm 死区,"
                     "后续按原示教回放")
            return
        if mm < float(self._mv_cfg()["reanchor_min_mm"]):
            off = np.zeros(3)                   # 平移死区但码转了:只传旋转
        acts = self.runner.cfg["arms"][self.arm]["actions"]
        shifted, report, max_fk = {}, [], 0.0

        def _shift_list(name: str, bin: str, wps: list, lvl: int = 2) -> list:
            """一套路点(某动作某仓)整体 刚体变换(Δ平移[+绕码按ΔR转]) 重解 IK。
            lvl=1(分层放料)= 该仓『第 1 次(低位)』那套路点,提示语里点明。"""
            who = (name + ("右仓" if bin == "R" else ("左仓" if lvl == 1 else ""))
                   + ("·第1次低位" if lvl == 1 else ""))
            new = []
            for i, w in enumerate(wps):
                ep = w.get("end_pose") or {}
                if not ep.get("position") or not ep.get("orientation"):
                    raise ValueError(
                        f"{head}: {who}"
                        f" 点{i + 1} 缺 end_pose ——"
                        " 重新示教一遍该动作即可补全")
                p_t = np.asarray(ep["position"], float)
                q_t = [float(v) for v in ep["orientation"]]
                if dR is None:
                    tgt = p_t + np.asarray(off, float)
                    rpy_t = quat_to_rpy_deg(q_t)
                else:
                    # 绕参考码位置按实测 ΔR(任意轴)刚体转再叠加平移。
                    # 注意与闸门 T2 的工具自转是两回事 —— 这里是码/工装
                    # 整体真转了,夹爪必须整姿态随刚体转;T2 修的是臂
                    # 到位姿态差,那只该动工具自转一个自由度。
                    p2, q2 = _rigid_pose(p_t, q_t, marker_pos, dR)
                    tgt = p2 + np.asarray(off, float)
                    rpy_t = quat_to_rpy_deg(q2)
                try:
                    out = plan_cartesian_path(
                        self.arm, [float(v) for v in w["joints_deg"]],
                        op="target", target_pos_m=[float(v) for v in tgt],
                        target_rpy_deg=rpy_t,
                        cur_pos_m=[float(v) for v in ep["position"]],
                        cur_quat=q_t)
                    sol = (out.get("waypoints_deg") or [None])[-1]
                    if sol is None:
                        raise RobotError("逆解未返回轨迹")
                    # FK 复核: 重解后关节的末端应恰落在"刚体变换后的
                    # 示教位姿"(URDF 系。上报系与 URDF 系只差固定纯
                    # 平移安装偏移,平移/旋转量在两系相等)。残差大 =
                    # IK 落到了别的分支,照走会偏 —— 直接停线
                    fk0 = plan_cartesian_path(
                        self.arm, [float(v) for v in w["joints_deg"]],
                        op="fk")
                    fk1 = plan_cartesian_path(
                        self.arm, [float(v) for v in sol], op="fk")
                    if dR is None:
                        expected = np.array(fk0["pos_m"], float) \
                            + np.asarray(off, float)
                    else:
                        expected = _rigid_pose(
                            fk0["pos_m"], [0.0, 0.0, 0.0, 1.0],
                            marker_pos, dR)[0] + np.asarray(off, float)
                    rd = np.array(fk1["pos_m"], float)
                    resid_mm = float(np.linalg.norm(rd - expected)) * 1000.0
                    if resid_mm > 0.5:
                        dmm = np.round(np.asarray(off, float) * 1000.0, 1)
                        raise ValueError(
                            f"{head}: {who}"
                            f" 点{i + 1} 重解后 FK 复核残差 "
                            f"{resid_mm:.2f}mm(≠Δ {dmm.tolist()}mm"
                            + (f"+转{dtheta:.1f}°" if dR is not None
                               else "") + ") —— "
                            "IK 走了不同分支,减小挪动量或重示教该动作")
                    nonlocal max_fk
                    max_fk = max(max_fk, resid_mm)
                except RobotError as e:
                    msg = str(e)
                    if ("几乎一致" in msg or "无需运动" in msg
                            or "near-zero trajectory" in msg):
                        new.append(dict(w))   # 低于运动分辨率: 关节不变
                        continue
                    raise ValueError(
                        f"{head}: {who}"
                        f" 点{i + 1} 平移 "
                        f"{np.round(off * 1000.0, 1).tolist()}mm"
                        + (f"+转{dtheta:.1f}°" if dR is not None
                           else "") + " 后重解失败"
                        f"({msg}) —— 该点位偏移后不可达或跳解,"
                        "减小挪动量或重示教该动作") from e
                nw = dict(w)
                nw["joints_deg"] = [float(v) for v in sol]
                nw["end_pose"] = {"position": [float(v) for v in tgt],
                                  "orientation": (q2 if dR is not None
                                                  else list(ep["orientation"]))}
                new.append(nw)
            return new

        for name in flow_store.ACTIONS_META[self.arm]:
            # 双仓动作左右两套路线各自平移重解(键=(动作,仓));
            # 右仓尾段为空 → effective 即左仓路线本身,不再重复一份
            variants: list[tuple] = []      # (仓, 路点, 高度层号: 2=原点位(高位)/1=低位)
            if acts[name]["waypoints"]:
                variants.append(("L", acts[name]["waypoints"], 2))
            if (self._bins_on() and name in flow_store.BIN_ACTIONS):
                rwps = flow_store.effective_waypoints(acts[name], "R")
                if rwps and rwps is not acts[name]["waypoints"]:
                    variants.append(("R", rwps, 2))
            if (self._bins_on() and name == flow_store.TWO_LEVEL_ACTION):
                # 分层放料: 勾了的仓『第 1 次(低位)』路点各重解一份(键=(动作,仓,1))
                for hb in ("L", "R"):
                    if self._two_level_on(hb):
                        lw = flow_store.low_waypoints(acts[name], hb)
                        if lw:
                            variants.append((hb, lw, 1))
            for bin, wps, lvl in variants:
                new = _shift_list(name, bin, wps, lvl)
                shifted[(name, bin) if lvl != 1 else (name, bin, 1)] = new
                dj = max(max(abs(a - b) for a, b in zip(n["joints_deg"],
                                                        o["joints_deg"]))
                         for n, o in zip(new, wps))
                report.append((f"{name}{'[右仓]' if bin == 'R' else ''}"
                               + ("·第1次低位" if lvl == 1 else ""), dj))
        self._startup_delta = np.asarray(off, float)
        self._shifted_wps = shifted
        if adopt is None:
            src = "实测码位移" if self._startup_meas_d is not None else "Δ锚"
        else:
            src = f"沿用右臂({adopt.get('src') or '实测码位移'})"
        # 实际应用的刚体运动(本臂基座系)留给对臂沿用;rot_min 死区过滤后
        # 的 dR 才算数,所以放在这里记而不是在闸门里
        self._startup_applied = {
            "off": np.asarray(off, float).copy(), "dR": dR,
            "dtheta": dtheta, "daxis": daxis, "pivot": marker_pos, "src": src}
        # 转轴明示: 本机几何 ≈基座Y(工具Z/码法向沿+Y),一眼核对应用的轴
        rot_txt = (f"+转{dtheta:.1f}°绕轴{np.round(daxis, 2).tolist()}"
                   f"(过参考码 {np.round(marker_pos, 3).tolist()}m)"
                   if dR is not None else "")
        from_txt = ("" if adopt is None else
                    f",右臂系 Δ={adopt.get('src_off_mm')}mm 已换算到左臂基座系")
        self.say(f"{head}: ✓ 定标 Δ={np.round(off * 1000.0, 1).tolist()}mm"
                 f"{rot_txt}({src}{from_txt}),{len(shifted)} 个动作路点已重解"
                 f"(FK 复核最大残差 {max_fk:.2f}mm;各动作关节最大变化 "
                 + ", ".join(f"{n} {d:.1f}°" for n, d in report)
                 + "),本轮及后续轮次不再闸门")
        self.runner.runlog.event(
            "startup_fix", self.arm,
            delta_mm=[round(float(v) * 1000.0, 2) for v in off],
            delta_rot_deg=(round(dtheta, 2) if dR is not None else None),
            delta_rot_axis=(np.round(daxis, 3).tolist()
                            if dR is not None else None),
            delta_src=src, fk_resid_mm=round(max_fk, 3),
            actions={n: round(float(d), 2) for n, d in report},
            **({} if adopt is None else
               {"shared_from": "armright",
                "source_delta_mm": adopt.get("src_off_mm")}))

    def _gate_or_skip(self, obs_action: str, which: str, where: str,
                      skip_reason: str | None = None):
        """段后对准闸门: 观察位动作有路点才测(Δ 锚在观察位末点上,
        动作空=无观察位,测出的 Δ 是幻影,绝不能修);空则跳过并提示,
        后续 reanchor 回放自然退纯关节。
        gate.mode=startup: 流程首个真测了的闸门=启动PBVS,通过即把 Δ
        定标到全臂(见 _latch_startup_delta),此后所有闸门全跳过。
        skip_reason(2026-12-07 颠倒袋转正): 调用方说明这次为什么不能测 ——
        转正后腕部相机甩到了吸嘴另一侧(离吸嘴轴 ~89mm),码不在原视野、
        视差基准(参考录制时的相机观感)也不成立,本袋按示教位放、不测不修。"""
        if skip_reason:
            self.say(f"闸门[{where}]: 跳过 —— {skip_reason}")
            self.runner.runlog.event("gate_skip", self.arm, which=which,
                                     reason="upright_fix")
            return
        if (self.runner.cfg["gate"].get("mode") == "startup"
                and self._shifted_wps is not None):
            if self._shifted_wps:
                self.say(f"闸门[{where}]: 跳过 —— 启动PBVS已定标"
                         f"(Δ={np.round(self._startup_delta * 1000.0, 1).tolist()}"
                         "mm 已应用于全部动作与轮次)")
            else:
                self.say(f"闸门[{where}]: 跳过 —— 启动PBVS未定标"
                         "(该臂 PBVS 停用或无参考),按原示教回放")
            self.runner.runlog.event("gate_skip", self.arm, which=which,
                                     reason="startup_done" if self._shifted_wps
                                     else "startup_nocal")
            return
        if self.runner.cfg["arms"][self.arm]["actions"][obs_action]["waypoints"]:
            res = self.align_gate(which, where=where)
            if (self.runner.cfg["gate"].get("mode") == "startup"
                    and res.get("tier") in ("T1", "T2")):
                self._latch_startup_delta()
        else:
            self.say(f"{obs_action} 空: 跳过{where}对准(无观察位)")
            self.runner.runlog.event("gate_skip", self.arm, which=which,
                                     reason=f"{obs_action}_empty")

    def _has_obs_pose(self, which: str = "align") -> bool:
        """该站是否记录了独立观察位(槽位 obs_pose)。"""
        slot = self.runner.cfg["arms"][self.arm].get(which) or {}
        return bool((slot.get("obs_pose") or {}).get("joints_deg"))

    def _goto_obs_pose(self, which: str, where: str,
                       obs: dict | None = None) -> None:
        """启动PBVS 独立观察位(2026-11-18,右臂流水线3 默认=B5点1
        初始位): 关节回放到记录的观察位,给闸门测量用。移动与
        goto_align_ref 同款: 段后验证 + 补走一次(从当前位重发)。"""
        if obs is None:
            obs = (self.runner.cfg["arms"][self.arm].get(which)
                   or {}).get("obs_pose") or {}
        target = [float(v) for v in obs.get("joints_deg") or []]
        if not target:
            raise ValueError(f"启动PBVS[{where}]: 观察位未记录关节")
        mv = self._mv_cfg()
        speed = speed_store.get_speed(self.arm)
        tol = float(mv["joint_tol_deg"])
        self.set_phase("pbvs_goto_obs")
        self.say(f"启动PBVS[{where}]: 回观察位"
                 f"({obs.get('note') or '记录位'},速度 {speed}%)"
                 " —— 到位即测,请勿按停止")
        t0 = time.time()
        for attempt in range(2):
            send = [target]
            if attempt:      # 补走从当前位重发,避免相同目标被当重复吞掉
                cur0 = self.robot.get_joint_angles().get(self.arm) or []
                if len(cur0) == len(target):
                    send = [cur0, target]
            self.robot.move_robotarm_traj(self.arm, send, 1,
                                          mv["move_timeout_s"], speed)
            time.sleep(0.3)                       # 收敛中,稍等复读
            cur = self.robot.get_joint_angles().get(self.arm) or []
            if len(cur) == len(target) and \
                    max(abs(a - b) for a, b in zip(cur, target)) <= tol:
                break
            if attempt:
                raise RobotError(f"启动PBVS[{where}]: 回观察位到位验证失败"
                                 f"(关节差 > {tol}°,补走后仍超差)"
                                 " —— 臂停在当前位,请人工检查")
        self.runner.runlog.event(
            "move", self.arm, name="pbvs_obs", move_kind="obs",
            speed_pct=speed, ok=True,
            dur_s=round(time.time() - t0, 2))

    def _startup_pbvs(self, obs_action: str, which: str, where: str):
        """启动PBVS(流水线3 右臂专用入口)的收尾保证: 无论定标成功/停用/
        无参考/中途抛错,退出前都置 startup_done —— 跨臂共享时左臂等的
        就是它(_adopt_shared_startup;2026-12-01)。本体见 _startup_pbvs_run。"""
        try:
            self._startup_pbvs_run(obs_action, which, where)
        finally:
            done = getattr(self, "startup_done", None)
            if done is not None:
                done.set()

    def _adopt_shared_startup(self, head: str | None = None) -> bool:
        """左臂沿用右臂本次的启动误差(gate.share_startup,2026-12-01)。
        裁剪方案左臂循环首轮、第一个吃 Δ 的动作(A1)之前调一次。

        右臂的启动PBVS 在它自己的线程里做(回观察位→测→重解),这里等它
        收尾(startup_done)再决定:
          - 定标成功 → 把它"实际应用的刚体运动"(_startup_applied,右基座系)
            经 _right_motion_to_left 换算到左臂基座系,走
            _latch_startup_delta(adopt=…) 重解左臂全部路点(与右臂自测同
            一段代码: 45°跳解护栏/FK 复核/失败即停线)。此后左臂自己的
            A2 闸门按"启动PBVS已定标"跳过,全程按平移关节回放。
          - 没定标(PBVS 停用/无参考/Δ 在死区内/裁剪机构测试的臂占位)
            → 左臂什么都不动: 自身闸门配置照常(启用则自测,否则按示教回放)。
          - 右臂没在跑(单臂左测),或按 _loop_right 的判据它本次不会做
            启动PBVS(B2_pick 无路点)→ 不等,同上。
        等待可软停(_wait_evt);右臂启动中途失败会置全线 abort,这里随之
        抛 _Abort —— 不会带着半个 Δ 往下走。返回 True=已沿用并重解。

        head(2026-12-15,『校准期间左臂限速并行』把沿用推迟之后用): "A2"=吸完
        第①摞、去 A2 放料之前;"A1"=校准前吸不到、回 A1 重吸之前。给了 head 且
        右臂早已收尾 = 不进等待相位、不出"请勿按停止",直接沿用(通常零等待);
        None=原样(A1 之前等右臂量完)。"""
        if not self._share_startup_on():
            return False
        arms = getattr(self.runner, "arms", None) or {}
        src = arms.get("armright")
        if src is None or not self.runner.cfg["arms"]["armright"][
                "actions"]["B2_pick"]["waypoints"]:
            why = ("右臂未运行(单臂测试)" if src is None
                   else "右臂 B2_pick 无路点,本次不做启动PBVS")
            self.say(f"启动误差共享: {why} —— 左臂无 Δ 可沿用,"
                     "按左臂自身 PBVS 配置处理")
            self.runner.runlog.event("startup_share", self.arm,
                                     result="no_source", why=why)
            return False
        evt = getattr(src, "startup_done", None)
        if evt is None:                         # 非 __init__ 建的壳: 不等
            self.say("启动误差共享: 右臂线程不支持启动定标回执 —— 左臂无 Δ"
                     "可沿用,按左臂自身 PBVS 配置处理")
            self.runner.runlog.event("startup_share", self.arm,
                                     result="no_source", why="no_event")
            return False
        where = {"A2": "吸完第①摞、去 A2 放料之前",
                 "A1": "校准前吸不到、回 A1 重吸之前"}.get(head or "")
        waiting = not evt.is_set()
        if head is None or waiting:
            self.set_phase("wait_pbvs_share")
            self.say("启动误差共享"
                     + (f"(校准期间左臂限速并行 · {where})" if where else "")
                     + ": 等右臂启动PBVS 定标(回观察位+测码+重解),拿到 Δ 后"
                       "换算到左臂基座系沿用给左臂全部路点"
                     + ("" if where else " —— 请勿按停止"))
        t0 = time.monotonic()
        self._wait_evt(evt)
        waited = round(time.monotonic() - t0, 2)
        ap = getattr(src, "_startup_applied", None)
        if not ap or ap.get("off") is None:
            self.say("启动误差共享: 右臂本次未定标(PBVS 停用/无参考/未测到/"
                     "Δ 在死区内)—— 左臂无 Δ 可沿用,按左臂自身 PBVS 配置处理")
            self.runner.runlog.event("startup_share", self.arm,
                                     result="none", waited_s=waited)
            return False
        self._latch_startup_delta(adopt=_right_motion_to_left(ap))
        self.runner.runlog.event(
            "startup_share", self.arm, result="adopted", waited_s=waited,
            right_delta_mm=[round(float(v) * 1000.0, 2) for v in ap["off"]],
            left_delta_mm=[round(float(v) * 1000.0, 2)
                           for v in self._startup_delta])
        return True

    def _share_startup_on(self) -> bool:
        """启动误差跨臂共享开关(gate.share_startup;仅 startup 模式有意义)。"""
        g = self.runner.cfg.get("gate") or {}
        return bool(g.get("share_startup")) and g.get("mode") == "startup"

    def _wait_right_cal(self) -> bool:
        """校准期间左臂不动(gate.left_wait_cal,2026-12-03;仅裁剪方案的双臂
        整线)。左臂线程(_loop_left_cutter)首轮第一件事调用;返回 True=本次
        生效(真的等了右臂)。

        左臂连裁剪机构的启动回零/降中间点一起,等右臂启动PBVS 收尾
        (startup_done: 回观察位+测码修正+重解全部做完;停用/无参考/抛错
        也算收尾)才开始动作 —— 左臂/机构的大动作经机体传振,右臂正在观察位
        测码时读数会抖,而这次定标的 Δ 要进全程(12-03 用户现场: 右臂
        测量/修正 期间左臂一直在并行吸第①摞)。只等首轮一次;右臂收尾后
        自己那段"观察位→B2 点1"不在测量期,不必等。代价=冷启动多等一次
        校准(≈右臂回观察位+测量修正的时长),稳态节拍不变。
        不等的情形(等了就是死等/白等): 开关关/模式非 startup;右臂没在跑
        (单臂左测);右臂 B2_pick 无路点(按 _loop_right 的判据它本次不做
        启动PBVS,回执永不来);回执已置位(右臂已量完,或停用/无参考/非
        startup 模式秒回)。等待可软停;右臂启动中途失败=全线 abort,这里
        随之抛 _Abort。可与 gate.share_startup 同开: 这里先等,稍后
        _adopt_shared_startup 沿用 Δ 时回执已置位,不会再等第二遍。"""
        gate = self.runner.cfg.get("gate") or {}
        if not (bool(gate.get("left_wait_cal"))
                and gate.get("mode") == "startup"):
            return False
        arms = getattr(self.runner, "arms", None) or {}
        src = arms.get("armright")
        if src is None or not self.runner.cfg["arms"]["armright"][
                "actions"]["B2_pick"]["waypoints"]:
            return False
        evt = getattr(src, "startup_done", None)
        if evt is None or evt.is_set():
            return False
        self.set_phase("wait_pbvs_cal")
        self.say("左臂: 等右臂启动PBVS校准完再动(『校准期间左臂不动』已勾选)"
                 " —— 回零/升降/吸取都排在校准之后,请勿按停止")
        t0 = time.monotonic()
        self._wait_evt(evt)
        waited = round(time.monotonic() - t0, 2)
        self.say(f"左臂: 右臂启动PBVS已收尾(等了 {waited}s),开始动作")
        self.runner.runlog.event("startup_wait", self.arm, waited_s=waited)
        return True

    def _startup_pbvs_run(self, obs_action: str, which: str, where: str):
        """启动PBVS(流水线3 右臂专用入口)。
        槽位记了独立观察位(obs_pose,右臂默认=B5点1 初始位): 自己回
        观察位再测,调用方无需先就位;没记则调用方须已把臂停在观察位
        (右臂=就位 B2 点1 后、等 FILLED 之前 —— 裁剪还在切,测量零等待)。
        仅 gate.mode=startup 且尚未定标时测一次并定标到全臂;verify/off
        模式静默不测(裁剪方案原本就没有过程右臂闸门,维持原行为)。
        PBVS 停用/无参考: 置空定标标记,后续闸门按 startup_nocal 跳过,
        本轮按原示教回放 —— 不拦线,靠就绪检查与 UI 提示兜底。"""
        if (self.runner.cfg["gate"].get("mode") != "startup"
                or self._shifted_wps is not None):
            return
        slot = self.runner.cfg["arms"][self.arm].get(which) or {}
        if not slot.get("enabled", True):
            self.say(f"启动PBVS[{where}]: 该臂 PBVS 已停用 —— "
                     "本轮按原示教回放(要修正在『PBVS 参考』卡勾选启用)")
            self._shifted_wps = {}          # 空=已处理不惦记(见 _gate_or_skip)
            self.runner.runlog.event("gate_skip", self.arm, which=which,
                                     reason="startup_disabled")
            return
        if not slot.get("ref"):
            self.say(f"启动PBVS[{where}]: 未记录参考 —— 本轮按原示教回放"
                     "(要修正请先在『PBVS 参考』卡记录)")
            self._shifted_wps = {}
            self.runner.runlog.event("gate_skip", self.arm, which=which,
                                     reason="startup_noref")
            return
        obs = slot.get("obs_pose") or {}
        if obs.get("joints_deg"):
            # 独立观察位: 回观察位 → 测 → 收敛即定标;不依赖任何动作路点
            self._goto_obs_pose(which, where, obs)
            res = self.align_gate(which, where=where)
            if res.get("tier") in ("T1", "T2"):
                self._latch_startup_delta()
            return
        self._gate_or_skip(obs_action, which, where)

    def _release_center_or_warn(self, name: str):
        """中心段收尾: 仍持锁(示教末点还是中点,没教退出点)则提前
        交锁保活并提示补示教 —— 否则右臂会被堵到本臂下轮回扫描。"""
        hand = self.runner.handoff
        if hand.center_owner == self.arm:
            self.say(f"⚠ {name} 末点仍是中点: 原位提前交锁"
                     f"(建议给 {name} 末段补一个非中点退出路点,"
                     f"或给下一动作首点标 ●中点 让锁带到出口)")
            hand.exit_center(self.arm)

    def _loop_left(self):
        # safety.center_serialize(首跑建议): 左臂吸取后先在取料区等
        # 中间件 EMPTY 再进中心,持锁贯穿 A1→闸门→A2 —— 消除"左臂停在
        # 中间件上方观察位等料时,右臂 B1/B2 进中心取料"的双臂同区窗口
        ser = bool((self.runner.cfg.get("safety") or {})
                   .get("center_serialize"))
        while True:
            self.check_abort()
            self._cycle_t0 = time.time()
            self._cycle_phases, self._cycle_actions, self._cycle_gates = \
                [], [], []
            self.post_grip("start")
            self._pick_or_skip("pick", from_current=False)
            if ser and not self.single_shot:
                self.runner.handoff.wait_fixture("EMPTY", self)
            wp_center = self._has_center_marks(
                ("A1_transfer", "A2_place"))
            if not wp_center:
                self.runner.handoff.enter_center(self)
            try:
                self.play_action("A1_transfer")
                self.post_grip("A1_transfer")
                self._gate_or_skip("A1_transfer", "align", "中间件")
                if not ser and not self.single_shot:
                    self.runner.handoff.wait_fixture("EMPTY", self)
                # 注意: 经典流程不接『颠倒袋转正』(2026-12-07)—— 这里 A2 在闸门
                # 修正之后是笛卡尔重锚回放,直线规划器的跳解护栏不接受 180° 的
                # 腕部自转(真·逆解实测: 跳解护栏 203°>45°,自适应分段后仍不可行),
                # 带着袋停在点1。转正只在裁剪方案的关节回放里做(_loop_left_cutter)。
                self.play_action("A2_place", reanchor=True)   # 闸门Δ传导
                if wp_center:
                    self._release_center_or_warn("A2_place")
            finally:
                self.runner.handoff.exit_center(self.arm)
            self.runner.handoff.set_filled(self.arm)
            self.post_grip("A2_place")
            self.cycles += 1
            self._mark_cycle()
            if self.single_shot:
                if self.cycles >= (self.max_cycles or 1):
                    self.say(f"◎ 单臂测试: {self.cycles} 个循环完成,自动停止"
                             "(中间件已置 FILLED,实物留在中间件)")
                    return                       # 未到轮次 → 接着下一循环
            elif self.max_cycles and self.cycles >= self.max_cycles:
                self.say(f"◎ 已跑满 {self.max_cycles} 轮,自动停止")
                return

    # ------------------------------------------------ 裁剪机构故障: 暂停等人工
    # 2026-12-09: 机构指令连不上/被拒/超时/未安全完成(CutterError)不再直接停线,
    # 而是发警报并**挂起**等人工;处理完点「继续」,按各步的安排往下走(重发这一步 /
    # 确认机构到位后继续)。原先这些地方一律抛错 → 全线停,手上吸着料、做到一半的
    # 一轮全作废,处理完还得重新启动流水线。臂运动本身的失败不在此列(臂可能在
    # 半路,恢复动作没法一概而论),仍是停线 —— 只是多发一条警报(flow_stopped)。
    # 把升降台恢复到中间点的操作提示(按网页裁剪面板的按钮名),几处故障文案共用
    LIFT_FIX = ("请用裁剪面板把升降台恢复到中间点: 先『⬆ 升到最高』再"
                "『↡ 到中间点』,确认托盘上方无异物")
    def _hold_cutter(self, *, what: str, err, fix: str, manual: bool = True,
                     resume_label: str = "▶ 继续(重发这一步)",
                     action: str = "retry", message: str | None = None) -> dict:
        """裁剪机构出问题 → 挂起等人工(本线程阻塞,见 FlowRunner.hold)。
        manual=True: 挂起期间放行网页裁剪手动面板(人工复位机构全靠它)—— 调用点
        须保证此刻没有别的流水线线程在给机构发指令: 本编排里机构指令只来自左臂
        主线程和三个后台线程(升降/推①/推②完成),各挂起点上它们都已收尾,或卡在
        挂起期间不会触发的等待上(见各调用点注释)。"""
        cut = self.runner.cutter
        if message is None:
            message = (f"裁剪机构 [{what}] 失败: {err} —— 流水线已暂停(臂停在当前位)。"
                       f"{fix or '请到流水线页裁剪面板检查机构'}。"
                       + ("处理完点「继续」: 将重发这一步" if action == "retry"
                          else "处理完点「继续」"))
        return self.runner.hold(
            self, key="cutter_fault", code="cutter_fault", phase="wait_alert",
            title=f"裁剪机构: {what}", message=message, reason=str(err),
            resume_label=resume_label, fix=fix or "处理后点继续。",
            extra={"action": action, "cutter_manual": manual},
            check=(None if getattr(cut, "sim", False)
                   else self._cutter_not_busy))

    def _cutter_not_busy(self):
        """放行前复核: 机构还在执行动作(多半是人工刚用面板发的)就不放行 ——
        否则重发的那一步会被 Jetson 以 busy 拒掉,又挂起一次。状态查不到(还没
        连上)不拦: 放行后那一步自己会失败、再挂起。"""
        try:
            if ((self.runner.cutter.status() or {}).get("busy")):
                return "裁剪机构还有动作在执行: 等它停住(或先发全停)再点继续"
        except Exception:                                   # noqa: BLE001
            pass
        return None

    def _cutter_step(self, step: str, what: str, fn, *a, fix: str = "",
                     cycle: int | None = None, **kw):
        """本线程同步做的机构步(发指令并等完成),带故障挂起: fn 抛 CutterError
        → 记账后挂起等人工,「继续」后**重发同一步**;又失败再挂起,直到成功或
        人工停止(软停 → _Abort)。重发按新一次计时。
        调用保持原形 self._cutter_aborted(fn, …, abort_cb=ab) —— 离线测试把
        _cutter_aborted 换成不吃关键字的桩、机构替身也不带参数,别改形状。"""
        while True:
            t0 = time.time()
            try:
                out = self._cutter_aborted(fn, *a, **kw)
            except CutterError as e:
                self._cut_step(step, t0, cycle=cycle, ok=False, err=str(e))
                self._hold_cutter(what=what, err=e, fix=fix)
                continue
            self._cut_step(step, t0, cycle=cycle)
            return out

    def _resolve_cutter_fault(self, box: dict) -> None:
        """后台机构线程报上来的故障(box["err"] + box["fault"] 恢复办法)在这里
        (主线程)挂起等人工;「继续」后按 fault 恢复:
          fault["resume"]()  = 重做该步(推①受理等;又失败就再挂起)
          没给 resume        = 人工已把机构恢复到位,流水线直接往下走(升降到位
                              这类不重发 —— 升降指令是"从最高点降 N 圈",重发反而
                              可能从错的位置往下走)"""
        f = box.get("fault") or {}
        act = f.get("resume")
        while True:
            self._hold_cutter(
                what=f.get("what", "机构步"), err=box.get("err"),
                fix=f.get("fix", ""), manual=f.get("manual", True),
                action="retry" if act else "continue",
                resume_label=("▶ 继续(重发这一步)" if act
                              else "▶ 继续(机构已复位)"))
            box.pop("err", None)
            if act is None:
                return
            try:
                act()
                return
            except CutterError as e:            # 重发又失败: 再挂起
                box["err"] = e

    def _wait_faultable(self, evt, box: dict) -> None:
        """等后台机构线程交棒(_wait_evt);带回机构故障(CutterError 且带恢复
        办法)时不直接停线 —— 挂起等人工,「继续」后恢复该步,再接着等。"""
        while True:
            try:
                self._wait_evt(evt, box)
                return
            except CutterError:
                if not box.get("fault"):
                    raise                     # 不是机构步的故障(不该到这): 原样上抛
                self._resolve_cutter_fault(box)

    def _last_round_done(self, cyc: int | None = None) -> bool:
        """左臂循环到这一轮之后就没有下一轮了(单臂测试/跑满轮次): 后台机构线程
        之后再报错,不会再有主线程来接。"""
        n = self.cycles if cyc is None else cyc
        return bool(self.single_shot
                    or (self.max_cycles and n >= self.max_cycles))

    def _loop_left_cutter(self):
        """裁剪机构版左臂循环(流水线3;2026-11-12 二次重排=左右臂完全
        独立,机构步全部并行化,左臂只在 A2 点2 等推杆):

        每轮 = 【轮首后台线程: (等上轮推②完成→)等右臂清空(EMPTY)→
        升降到中间点】‖ A1 吸取位 → 自动视觉吸取第1摞 → A2 到点2 →(等
        上一轮推②把托盘让出来)→ 断真空放第1摞 →【后台线程: 等升降到
        中间(通常早已到)→ 推①】‖ 同时 A1 吸第2摞 → A2 回点2 等推①回位
        (到点时已回=直接放)→ 断真空放第2摞 → 推②(联动升)异步发出
        【完成线程自动置 FILLED】→ 左臂不等,立刻进下一轮吸取。

        - 左臂全程不等右臂/令牌(单臂测试也不等): 唯一的等待=在 A2 点2
          等推杆回位 —— 现场已确认推杆扫过点2 不会碰到吸嘴,到位等是安全的。
        - 升降降中间点在轮首就发(与吸第1摞并行): 首轮也不晚拍 —— 此前
          排在"放完第1摞"后,首次启动时臂都到 A2 点2 了升降才开始降
          (11-12 复盘问题②;稳态因 EMPTY 等待叠在吸料下而看不出来)。
        - 推①的完整门禁 = 第1摞已放好 + 升降已在中间 + 右臂已清空,
          由 _push1 线程等 lift_done 事件保证,Jetson 不会被 busy 拒。
        - 右臂只看 FILLED(=推②完成+升降到最高),等令牌期间预先就位
          B2 点1(见 _loop_right)。
        A1=吸取位(到位即自动视觉吸取);A2 点2=等待位=释放位(现 2 点
        示教: 接近/放料位;≥3 点示教时 [2:] 段=下降/释放/抬起,真空按
        绝对路点号在段内触发,2 点示教由循环显式断真空)。闸门观察位=
        点2,startup 首轮定标。中心互斥整体停用。"""
        cut = self.runner.cutter                # CutterFlow(真机/SIM)
        ab = self.runner.abort_event.is_set     # 软停感知(裁剪等待可中断)
        hand = self.runner.handoff
        note = self.runner.note
        a2act = self.runner.cfg["arms"][self.arm]["actions"]["A2_place"]
        # ── 机构故障的处理办法(2026-12-09,配合 _hold_cutter/_resolve_cutter_fault):
        # 各点遇到 CutterError 不停线,挂起等人工;「继续」后 resume()=重做该步,
        # 没给 resume=人工已把机构恢复到位、直接往下走。文案 = 横幅确认框里
        # "放行前请做什么"。各挂起点放行网页裁剪手动面板(manual=True)都是安全的:
        # 此刻机构指令只可能来自三个后台线程,它们在对应挂起点上都已收尾,或卡在
        # 挂起期间不会触发的等待上(逐点见注释)。──
        lift_fix = self.LIFT_FIX
        LIFT_EARLY_FAULT = {"what": "升降→中间点",
                            "fix": lift_fix + "。继续后不再重发升降,直接去放第1摞"}
        PUSH2_FAULT = {"what": "上一轮推②(联动升)"}      # fix 在 _recover_push2 里

        def _upright_skip(applied):
            """A2 等待点之后的闸门要不要跳: 这一摞做了颠倒袋转正(applied≠0)
            就跳 —— 腕部相机甩到了吸嘴另一侧,测不到码(见 _gate_or_skip)。"""
            return (f"这袋做了颠倒袋转正(J7 {applied:+.0f}°),腕部相机已甩到吸嘴"
                    "另一侧、测不到码 —— 本袋按示教位放,不测不修"
                    if applied else None)

        class _Quiet:
            """后台线程的 wait_fixture 替身: 不抢左臂相位显示。"""
            def set_phase(self, phase):
                pass

        home_done = False
        shared_done = False    # 启动误差跨臂共享只做一次(首轮,见下)
        cal_waited = False     # 校准期间左臂不动也只做一次(首轮,见下)
        # 校准期间左臂限速并行(gate.left_cal_speed_pct,2026-12-15): 右臂本次会做
        # 启动PBVS 才生效 —— 左臂不再干等校准,限速并行回 A1/扫描/吸取;升降台
        # 与"沿用右臂启动误差"推迟到吸完第①摞之后(各见下)。限速本身在
        # _cal_speed 里按右臂 startup_done 现查,收尾即解除
        cal_src = self._cal_source()
        cal_par = cal_src is not None
        # 上一轮推②的完成状态(fin2 线程置位): 放下1摞前等托盘让位。
        # 注意不能用句柄直接 wait —— fin2 已把句柄收走,再 wait 会报
        # "不存在或已收尾"(15:07 实跑踩过)
        p2_done, p2_box = None, None
        while True:
            self.check_abort()
            self._cycle_t0 = time.time()
            self._cycle_phases, self._cycle_actions, self._cycle_gates = \
                [], [], []
            if not cal_waited:
                # 校准期间左臂不动(gate.left_wait_cal,2026-12-03): 首轮一次,
                # 排在所有动作之前(夹爪整形/启动回零/降中间点/吸取都算)——
                # 右臂在观察位测码时,左臂与机构一动手,振动经机体传过去,
                # 一次性定标的 Δ 就带着噪声进了全程。开关关着=空操作,
                # 行为与原先逐位一致(右臂测量期间左臂并行吸第①摞)。
                cal_waited = True
                self._wait_right_cal()
            self.post_grip("start")
            if not home_done:
                # 启动回零(每次运行仅一次): 保证"从最高点降 N 圈=中间点"
                # 的基准成立 —— 之后每轮推②联动升到上限位自动重对齐
                self.set_phase("cutter_home")
                if getattr(self.runner, "lift_home_confirmed", False):
                    # 启动前预检第⑥步已复核 DI 上限位=升降在最高点(2026-12-15):
                    # 免掉这次重复的 ws 往返(实测 0.1~0.8s),基准同样成立。
                    # 没经过预检/SIM/预检没复核到这一步 → 标记为 False,照常回零
                    self.say("裁剪: 启动回零 —— 启动前预检已确认升降在最高点,"
                             "免动")
                    self._cut_step("lift_home", time.time())
                else:
                    self.say("裁剪: 启动回零 —— 升降升到最高(撞上限位钉停)")
                    # 机构步: 失败不停线 —— 挂起等人工,「继续」后重发(此时只有
                    # 本线程在跑,手动面板放行是安全的)。回零是"升到上限位",
                    # 重发无副作用
                    self._cutter_step(
                        "lift_home", "升降回零(升到最高)",
                        cut.lift_home_top, abort_cb=ab,
                        fix="请到流水线页裁剪面板查状态,或手动『⬆ 升到最高』;"
                            "确认升降台上方无异物、驱动器供电正常")
                home_done = True
            a2_simple = len(a2act["waypoints"]) <= 2   # 点2=释放位(现场确认)
            # 本轮已断真空放料计数(推②前须=2): 2 点示教数显式断真空,
            # ≥3 点示教数 [2:] 段的真空释放 —— 无真空配置则恒为 0,
            # 推②前必拦(顺带保护示教配错: 该放没放就停线,不推空料仓)
            a2_vac_rel = (a2act.get("vacuum") or {}).get("event") == "release"
            released = 0
            # ── 轮首就发升降线程: [等上轮推②完成→]右臂清空(EMPTY)→降到
            # 中间点 —— 与吸第1摞完全并行。11-12 复盘: 首轮曾把这一步排在
            # "放完第1摞"之后,臂都到 A2 点2 了升降还在最高点才开始降;
            # 提前到轮首后,臂到点时升降已在中间点(稳态本来就有此并行)。
            prev_done, prev_box = p2_done, p2_box
            lift_done, lift_box = threading.Event(), {}
            # 校准期间左臂限速并行(仅首轮): 升降台等右臂测码收尾再降 ——
            # 机构动作不受臂速限制,是另一个振源;降中间点只要 1.7s,而臂带着
            # 第①摞到 A2 至少十来秒,不占节拍
            cal_evt = (getattr(cal_src, "startup_done", None)
                       if (cal_par and self.cycles == 0) else None)

            def _lift_mid():
                try:
                    if prev_done is not None:
                        self._wait_evt(prev_done, prev_box)
                    if cal_evt is not None and not cal_evt.is_set():
                        note("裁剪: 升降台等右臂启动PBVS 校准收尾再降到中间点"
                             "(校准期间左臂限速并行)")
                        self._wait_evt(cal_evt)
                    if not self.single_shot:
                        hand.wait_fixture("EMPTY", _Quiet())
                    note("裁剪: 升降到中间点(第1摞接料高度)"
                         "—— 与吸取并行,放好第1摞即推①")
                    t0 = time.time()
                    try:
                        self._cutter_aborted(cut.lift_middle, abort_cb=ab)
                    except BaseException as e:
                        self._cut_step("lift_mid", t0, ok=False, err=str(e))
                        if isinstance(e, CutterError):
                            # 机构故障: 记下恢复办法,主线程吸完第①摞时看到就挂起
                            # 等人工(见下面"机构故障早发现");本线程不挂起 ——
                            # 挂起要由臂线程做(它管相位显示和放行)
                            lift_box["fault"] = LIFT_EARLY_FAULT
                        raise
                    self._cut_step("lift_mid", t0)
                except BaseException as e:
                    lift_box["err"] = e
                finally:
                    lift_done.set()
            self._spawn(_lift_mid, f"cutter-liftmid-{self.cycles + 1}")
            if not shared_done and not cal_par:
                # 启动误差跨臂共享(gate.share_startup,2026-12-01): 首轮一次。
                # A1 是左臂第一个吃 Δ 的动作,必须在它之前沿用完;放在这里
                # 是让上面的启动回零/升降线程先并行走掉,等待不白占节拍。
                # 开关关着时是空操作(直接 return),行为与原先逐位一致。
                # (校准期间左臂限速并行时这里不沿用: 推迟到吸完第①摞、去 A2
                #  之前 —— 第①摞从不带 Δ 的 A1 吸,见下)
                shared_done = True
                self._adopt_shared_startup()
            # ── 第 1 摞: 吸取 → A2 点2 →(等上轮推②让位)→ 放 ──
            self.play_action("A1_transfer")            # A1=吸取位
            if cal_par and not shared_done:
                # 校准期间左臂限速并行: 这一摞从(还没带 Δ 的)A1 吸,吸不到就等
                # 校准收尾、沿用后回校准好的 A1 重吸一次(沿用在这里做过 →
                # 返回 True,下面去 A2 之前不再重复)
                shared_done = self._pick_pre_cal("pick1")
            else:
                self._pick_or_skip("pick1")                # 到位后自动视觉吸取
            self.post_grip("A1_transfer")
            # ── 机构故障早发现(2026-12-09): 吸完第①摞时看一眼两个后台结果 ──
            # 上一轮推②没完成(FILLED 没置、托盘没带着两摞回到最高点;本轮轮首的
            # 升降线程因同一个错已经退出): 趁臂还在吸取位、离放料区远就挂起等
            # 人工 —— 原先要等臂带着第①摞到了 A2 点2 才报错停线。
            if prev_box is not None and prev_box.get("fault"):   # 首轮没有上一轮
                self._recover_push2(prev_box, lift_box, err=prev_box.get("err"))
            # 升降降中间点已经失败: 同理趁现在挂起,不带着第①摞去放(托盘不在接料
            # 高度)。升降还在降(右臂慢)不算故障,照常往下走 —— 这里不新增等待。
            if lift_box.get("fault"):
                self.say("⚠ 升降未到中间点 —— 臂留在吸取位,挂起等人工处理")
                self._resolve_cutter_fault(lift_box)
            if not shared_done:
                # 校准期间左臂限速并行: 第①摞已吸好 —— A2 是盲放托盘的示教点,
                # 去之前先等右臂定标、把 Δ 沿用给左臂全部路点(share_startup
                # 开着才真沿用;右臂通常早已收尾,这里零等待)
                shared_done = True
                self._adopt_shared_startup(head="A2")
            fix = self._bag_j7_deg                # 颠倒袋转正(0=不转)
            applied = self.play_action("A2_place", wp_range=(0, 2),   # 到点2等/放
                                       j7_fix=fix) or 0.0
            if prev_done is not None:
                self.set_phase("cutter_wait_push2")
                self.say("裁剪: 等上一轮推②回位(托盘让位)再放第1摞"
                         "(通常吸料途中已完成,到点即过)")
                try:
                    self._wait_evt(prev_done, prev_box)   # 推②失败=托盘没让位
                except CutterError as e:
                    # 推②是在臂来 A2 点2 的路上才报失败的: 臂已在点2 —— 同样
                    # 挂起等人工(不带着第①摞往一个位置不明的托盘上放)
                    self._recover_push2(prev_box, lift_box, err=e)
            self._gate_or_skip("A2_place", "align", "裁剪放料区",
                               skip_reason=_upright_skip(applied))
            if a2_simple:
                self.say("A2 点2 到位,断真空放第1摞")
                self.runner.vacuum(self, "release")
                released += 1
            # ── 放好①摞 → 发推①线程: 等升降到中间(通常早已到)即推 ──
            pbox, armed = {}, threading.Event()

            def _push1_begin():
                pbox["t0"] = time.time()             # 受理即计时(排队等待不算)
                pbox["tok"] = self._cutter_aborted(
                    cut.begin_push_cycle, "down", abort_cb=ab)

            # 升降线程报的错在这里转交时的恢复办法: 此时第1摞已经放了(升降失败
            # 是在吸取途中才发生的)—— 人工把升降恢复到中间点后重发推①
            LIFT_LATE_FAULT = {"what": "升降→中间点",
                               "fix": lift_fix + ",第1摞在托盘上(刚才若放空/"
                                      "掉落请放回)、推杆在原位。继续后将重发推①",
                               "resume": _push1_begin}
            PUSH1_FAULT = {"what": "推①(联动降)",
                           "fix": "请确认升降在中间点、第1摞在托盘上、推杆在原位"
                                  "(面板『↔ 推杆往返』可让推杆回位)。继续后将重发推①",
                           "resume": _push1_begin}

            def _push1():
                try:
                    self._wait_evt(lift_done, lift_box)  # 升降失败在这里抛
                    note("裁剪: 第1摞已放、升降在中间点 —— 推①")
                    self._cutter_aborted(_push1_begin)
                except BaseException as e:        # 软停/机构故障: 交给主线程
                    pbox["err"] = e
                    if isinstance(e, CutterError):
                        # 机构故障: 带上恢复办法,主线程挂起等人工(_wait_faultable)。
                        # 那时本线程已收尾,手动面板放行是安全的
                        pbox["fault"] = (LIFT_LATE_FAULT
                                         if lift_box.get("fault") else PUSH1_FAULT)
                finally:
                    armed.set()
            self._spawn(_push1, f"cutter-push1-{self.cycles + 1}")
            self.play_action("A2_place", reanchor=True, wp_range=(2, None),
                             j7_fix=fix)     # 点3 起带着转正后的腕部姿态
            self._bag_j7_deg = 0.0
            if not a2_simple and a2_vac_rel:
                released += 1            # [2:] 段内真空已释放(下降点)
            # ── 第 2 摞: 吸取(与升降/推①并行)→ A2 点2 等推杆回位 → 放 ──
            self.play_action("A1_transfer")            # 回 A1 的关节回放把 J7 转回
            self._pick_or_skip("pick2")
            self.post_grip("A1_transfer")
            fix = self._bag_j7_deg                # 第②摞自己的颠倒袋转正(0=不转)
            applied = self.play_action("A2_place", wp_range=(0, 2),   # 回点2等推杆
                                       j7_fix=fix) or 0.0
            self.set_phase("cutter_wait_push1")
            self._wait_faultable(armed, pbox)     # 推①可能尚未发出(右臂未清);
            #                                   带回机构故障 → 挂起等人工
            self.say("裁剪: 等推①回位(回位=升降已在最低)再放第2摞"
                     "(到点时已回=直接放)")
            recovered = False
            while True:                           # 回位=推①机构段收口,落时
                try:
                    self._cutter_aborted(cut.wait, pbox["tok"], abort_cb=ab)
                    break
                except CutterError as e:
                    self._cut_step("push1", pbox.get("t0") or time.time(),
                                   ok=False, err=str(e))
                    if _cutter_stall(e):
                        # 推杆没推到底: 机构状态是确定的(推杆已自动回原位、升降
                        # 没动、第1摞还在托盘)—— 人工清完卡料就重发推①,再等一遍
                        self._hold_cutter(
                            what="推杆没推到底(推①)", err=e,
                            fix="推杆去程没推到底 —— Jetson 已自动把推杆退回原位、"
                                "升降没动。请检查推剪处是否卡料、托盘上的料是否"
                                "端正,清除后点继续 —— 继续后将重发推①(联动降)")
                        pbox["t0"] = time.time()
                        pbox["tok"] = self._cutter_aborted(
                            cut.begin_push_cycle, "down", abort_cb=ab)
                        continue
                    # 其它(超时/未安全完成): 机构状态未知 —— 不停线: 挂起等人工
                    # 确认机构到位(推①线程已收尾,此刻没有别的线程在给机构发指令,
                    # 手动面板放行是安全的);「继续」后不再等这个句柄(它已失效),
                    # 直接接着放第2摞
                    self._hold_cutter(
                        what="推①(联动降)未完成", err=e, action="continue",
                        resume_label="▶ 继续(已确认机构到位)",
                        fix="请确认推杆已回原位、升降已在最低点(面板『↔ 推杆往返』"
                            "『⬇ 降到最低』可补走),剪落的料不在托盘上。"
                            "继续后将直接放第2摞" + _stall_hint(e))
                    recovered = True
                    break
                except BaseException as e:
                    if pbox.get("t0") is not None:
                        self._cut_step("push1", pbox["t0"], ok=False, err=str(e))
                    raise
            # 人工恢复后补记一条(时长≈0: 人工处理的时间不算进机构步耗时)
            self._cut_step("push1", time.time() if recovered
                           else pbox.get("t0", time.time()))
            self._gate_or_skip("A2_place", "align", "裁剪放料区",
                               skip_reason=_upright_skip(applied))
            if a2_simple:
                self.say("A2 点2 到位,断真空放第2摞")
                self.runner.vacuum(self, "release")
                released += 1
            self.play_action("A2_place", reanchor=True, wp_range=(2, None),
                             j7_fix=fix)
            self._bag_j7_deg = 0.0
            if not a2_simple and a2_vac_rel:
                released += 1            # [2:] 段内真空已释放(下降点)
            # ── 推②(联动升)异步: 完成线程置 FILLED,左臂不等立刻下一轮 ──
            if released < 2:     # 料仓校验: 两摞没放齐就推=推空仓再升起
                self.say(f"料仓校验失败: 本轮仅释放 {released}/2 摞,停线")
                raise ValueError(
                    f"料仓未满2摞(已释放{released}),禁止推② —— "
                    "检查真空释放配置/吸盘")
            cyc = self.cycles + 1            # 轮号在受理时定格(fin2 异步收口)
            t2 = time.time()
            while True:
                try:
                    tok = self._cutter_aborted(cut.begin_push_cycle, "up",
                                               abort_cb=ab)
                    break
                except CutterError as e:       # 受理即失败: 不停线 —— 挂起等人工,
                    self._cut_step("push2", t2, cycle=cyc, ok=False, err=str(e))
                    # 「继续」后重发推②(推①线程已收尾、fin2 还没起,此刻只有本线程)
                    self._hold_cutter(
                        what="推②(联动升)", err=e,
                        fix="请确认两摞都在托盘上、推杆在原位、升降在最低点"
                            "(面板『↔ 推杆往返』『⬇ 降到最低』可补走)。"
                            "继续后将重发推②")
                    t2 = time.time()
                except BaseException as e:
                    self._cut_step("push2", t2, cycle=cyc, ok=False, err=str(e))
                    raise
            p2_done, p2_box = threading.Event(), {}

            def _push2_retry():
                """推②没推到底之后重发(人工清完卡料,主线程在 _recover_push2 里调):
                受理 → 等完成 → 置 FILLED;失败抛 CutterError 给调用方再挂起。"""
                t = self._cutter_aborted(cut.begin_push_cycle, "up", abort_cb=ab)
                self._cutter_aborted(cut.wait, t, abort_cb=ab)
                self._cut_step("push2", time.time(), cycle=cyc)
                hand.set_filled("armleft")

            def _fin2():
                try:
                    self._cutter_aborted(cut.wait, tok, abort_cb=ab)
                    self._cut_step("push2", t2, cycle=cyc)
                    hand.set_filled("armleft")
                except BaseException as e:   # 软停/故障: 下一轮托盘让位
                    self._cut_step("push2", t2, cycle=cyc, ok=False,
                                   err=str(e))
                    p2_box["err"] = e        # 等待处会 raise,不会带病叠放
                    if isinstance(e, CutterError):
                        p2_box["fault"] = PUSH2_FAULT   # 下一轮主线程挂起等人工
                        if _cutter_stall(e):
                            # 推杆没推到底: 机构状态确定(推杆已回原位、升降没动、
                            # 两摞还在托盘)—— 「继续」直接重发推②,不用人工升升降台
                            p2_box["retry"] = _push2_retry
                        if self._last_round_done(cyc):
                            # 已经是最后一轮: 不会有主线程再来接这个错 —— 直接发
                            # 一条警报。FILLED 没置,右臂(在跑的话)会一直等
                            self.runner.raise_alert(
                                code="cutter_fault", arm=self.arm,
                                title="裁剪机构: 推②(联动升)",
                                message=(f"裁剪机构 [推②(联动升)] 失败: {e} —— "
                                         "第{0}轮两摞已放好但没推完、没置 FILLED"
                                         "(右臂不会来取)。请到裁剪面板检查机构,"
                                         "处理后停止流水线".format(cyc)),
                                reason=str(e))
                finally:
                    p2_done.set()
            self._spawn(_fin2, f"cutter-fin2-{self.cycles + 1}")
            self.say(f"裁剪: 第{self.cycles + 1}轮推②已发(去程剪切·"
                     "回程升降到最高,完成自动置 FILLED)"
                     " —— 左臂不等,继续吸下一摞")
            self.post_grip("A2_place")
            self.cycles += 1
            self._mark_cycle()
            if self._end_of_cycle(
                    f"第{self.cycles}轮两摞已放好、推②升降中,"
                    "单臂模式完成后请人工取走" if self.single_shot else
                    f"第{self.cycles}轮两摞已放好,推②完成后右臂自动取"):
                return

    def _recover_push2(self, prev_box: dict, lift_box: dict, err) -> None:
        """上一轮推②(联动升)没完成 —— 两摞没被托盘带回最高点、FILLED 没置: 挂起
        等人工处理,之后回到正常编排。两种情形(按 fin2 留下的恢复办法分流):
          推杆没推到底(CutterStall): 机构状态确定 —— 「继续」直接重发推②(联动升),
            完成自动置 FILLED,不用人工动升降台;
          其它(超时/未安全完成): 状态未知 —— 人工确认两摞在托盘、推杆回原位并把
            升降台升到最高;「继续」= 置 FILLED 让右臂来取上一轮两摞。
        两种情形之后都一样: 等右臂取走(EMPTY)→ 升降到中间点(本轮第①摞的接料
        高度;失败再挂起)→ 回到正常编排。调用点: 臂正吸着本轮第①摞(吸取位,或
        A2 点2)。本轮轮首的升降线程因同一个错已经退出,所以这里的升降由本线程
        补做 —— 正常编排里"右臂取走后升降才降"的次序不变。
        挂起期间手动面板放行是安全的: 升降/推①线程都已收尾或还没起,fin2 已退出;
        放行后机构步是本线程同步做的。"""
        cut = self.runner.cutter
        hand = self.runner.handoff
        ab = self.runner.abort_event.is_set
        retry = prev_box.get("retry")
        if retry is not None:
            while True:
                self._hold_cutter(
                    what="推杆没推到底(推②)", err=err,
                    resume_label="▶ 继续(重发推②)",
                    fix="推杆去程没推到底 —— Jetson 已自动把推杆退回原位、升降"
                        "没动。请检查推剪处是否卡料、托盘上的两摞是否端正,清除后"
                        "点继续 —— 继续后将重发推②(联动升),右臂随后自动来取")
                try:
                    retry()                  # 完成即置 FILLED
                    break
                except CutterError as e:     # 重发又失败: 再挂起
                    err = e
        else:
            self._hold_cutter(
                what="上一轮推②(联动升)", err=err, action="continue",
                resume_label="▶ 继续(右臂来取)",
                fix="请确认上一轮两摞都在托盘上、推杆已回原位,并用裁剪面板把升降台"
                    "升到最高(『⬆ 升到最高』)。继续后: 置 FILLED 让右臂来取,取走后"
                    "升降降到中间点,再放本轮第1摞" + _stall_hint(err))
            self.say("▶ 人工恢复: 置 FILLED —— 右臂来取上一轮两摞")
            hand.set_filled(self.arm)
        # 本轮里还有两处会读这两个结果(到 A2 点2 等上一轮推② / 推①线程等升降):
        # 已处理,清掉旧错
        prev_box.pop("err", None)
        lift_box.pop("err", None)
        if not self.single_shot:
            hand.wait_fixture("EMPTY", self)
        self._cutter_step(
            "lift_mid", "升降→中间点", cut.lift_middle, abort_cb=ab,
            fix=self.LIFT_FIX + ";确认托盘上没有遗留的料")

    def post_grip(self, slot: str):
        """动作间夹爪整形(通用): 槽位=某动作名或 "start"(循环首步前),
        该动作完成后把夹爪调到配置的开合目标值并等待 wait_s
        (二次夹紧/稳料/换夹姿态)。插槽任意开关,不限 B2→B3。"""
        g = ((self.runner.cfg["arms"][self.arm].get("post_grippers")
              or {}).get(slot)) or {}
        if not g.get("enabled"):
            return
        pos = float(g.get("position", 300))
        wait = float(g.get("wait_s", 1.0))
        self.say(f"夹爪整形[{slot}]: 开口→{pos:g},等 {wait:g}s")
        self.robot.set_gripper(self.side, pos,               # 失败抛错 → 停线
                               int(g.get("velocity", 500)))
        self.runner._sleep_abort(wait)

    def _loop_right(self):
        while True:
            self.check_abort()
            self._cycle_t0 = time.time()
            self._cycle_phases, self._cycle_actions, self._cycle_gates = \
                [], [], []
            self.post_grip("start")
            if len(self.runner.cfg["arms"]["armright"]["actions"]
                   ["B0_pre"]["waypoints"]) > 0:
                self.play_action("B0_pre")
            self.post_grip("B0_pre")
            if not self.single_shot:
                if self.cycles == 0:
                    self.say("待命: 等中间件首件(左臂放完置 FILLED)后"
                             "B1 进中心取料 —— 启动时中间件为空,"
                             "右臂首轮无活属正常(流水线灌入)")
                # 裁剪方案(流水线3): 等令牌期间先把整段接近行程走掉,
                # 就位 B2 点1(夹取接近位)—— 令牌一到直接进夹取段,
                # 不再"待命中→FILLED→从远端整段走来"(2026-11-12 视频
                # 复盘③: 视频里右臂全程远端待命,白串整段接近时间)。
                # 就位即启动PBVS定标(startup 模式首轮一次): 人就位/
                # 裁剪在切的这段空闲正好用来测码+重解全程路点,零节拍代价
                if self.runner.cutter is not None and self.runner.cfg[
                        "arms"][self.arm]["actions"]["B2_pick"]["waypoints"]:
                    if self._has_obs_pose():
                        # 观察位=独立记录点(如 B5点1 初始位): 先回去测
                        # PBVS(与裁剪并行,提示语见 _goto_obs_pose),
                        # 测完再就位 B2 点1 等 FILLED
                        self._startup_pbvs("B2_pick", "align", "裁剪取料位")
                        self.play_action("B2_pick", wp_range=(0, 1))
                        self.say("右臂: 已就位 B2 点1,等裁剪完成(FILLED)")
                    else:
                        self.say("右臂: 先去 B2 点1(PBVS 观察位)—— "
                                 "到位先测 PBVS 定标,再等裁剪完成(FILLED)"
                                 "(慢速就位约十秒,请勿按停止)")
                        self.play_action("B2_pick", wp_range=(0, 1))
                        self._startup_pbvs("B2_pick", "align", "裁剪取料位")
                self.runner.handoff.wait_fixture("FILLED", self)
            elif self.runner.cutter is not None and self.runner.cfg[
                    "arms"][self.arm]["actions"]["B2_pick"]["waypoints"]:
                # 单臂右测(裁剪): 有独立观察位(如 B5点1)先回去做启动
                # PBVS 定标拿 Δ(移动/提示见 _goto_obs_pose),之后的
                # 夹取/转移/放仓全部带修正;没记观察位则就位 B2 点1 兼作
                if not self._has_obs_pose():
                    self.say("右臂测试: 先去 B2 点1(PBVS 观察位)—— "
                             "到位先测 PBVS 定标拿到 Δ,之后的夹取/转移/"
                             "放仓全部带修正(慢速就位约十秒,请勿按停止)")
                    self.play_action("B2_pick", wp_range=(0, 1))
                self._startup_pbvs("B2_pick", "align", "裁剪取料位")
            wp_center = self._has_center_marks(
                ("B1_approach", "B2_pick"))
            # B3 首点也标了 ●中点 → 锁不在 B2 末原位交,带着走过夹爪整形
            # 和段间隙直达 B3 的退出点(B3 内部"已出中心,交锁"):消灭
            # "B2 原位交锁 → 整形 1s → B3 再抢锁"的缝 —— 17:12 左臂正是
            # 从这 1s 缝里先进中心,右臂被堵在取料位原地等锁十几秒。
            # b3_holds=False(B3 首点未标)维持原样:B2 末原位交锁+⚠。
            b3wps = self.runner.cfg["arms"][self.arm]["actions"][
                "B3_transfer"]["waypoints"]
            b3_holds = bool(b3wps) and bool(b3wps[0].get("center"))
            if not wp_center:
                self.runner.handoff.enter_center(self)
            try:
                self.play_action("B1_approach")
                self.post_grip("B1_approach")
                if self.runner.cutter_on():
                    # 裁剪方案: 右臂 PBVS 只有取料位一处(启动时已定标),
                    # B1/料仓两处过程闸门不在本流程中
                    self.runner.runlog.event(
                        "gate_skip", self.arm, which="align",
                        reason="cutter_single_pbvs")
                else:
                    self._gate_or_skip("B1_approach", "align", "中间件")
                self.play_action("B2_pick", reanchor=True)    # 闸门Δ传导
                if wp_center and not b3_holds:
                    self._release_center_or_warn("B2_pick")
            finally:
                if not b3_holds:   # 持锁进入 B3;异常时锁随本次运行一起销毁
                    self.runner.handoff.exit_center(self.arm)
            # 先闭爪再置 EMPTY(2026-11-27 对调,原顺序=EMPTY 先于夹爪):
            # B2_pick 本身没配真空事件,本流程真正的闭爪=夹爪整形(B2_pick)
            # ——而左臂轮首线程一见 EMPTY 就降升降,夹爪还没闭合平台先掉,
            # 会把两摞拖离/坠落。等整形做完(set_gripper+wait_s 闭合窗,
            # 面板可调)再交令牌;整形未配置时行为与原来相同。
            self.post_grip("B2_pick")
            self.runner.handoff.set_empty(self.arm)
            self.play_action("B3_transfer")
            self.post_grip("B3_transfer")
            if self.runner.cutter_on():
                self.runner.runlog.event(
                    "gate_skip", self.arm, which="align2",
                    reason="cutter_single_pbvs")
            else:
                self._gate_or_skip("B3_transfer", "align2", "料仓")
            # 分层放料(2026-12-10): 同一仓启用了分层的,第 1 次改走『第 1 次(低位)』
            # 路点(B4_place.bins.low[仓],按仓开关 arms.armright.bins.two_level;
            #  没开的仓每次都走原点位=高位=原行为)。层号在 play_action 里按本仓本次
            #  轮次序号现算(每次到仓的第 1 轮低位,_drop_level),这里不用传;
            #  之后 B4 后的松爪、
            #  B5 退出、轮次/切仓都不变。
            self.play_action("B4_place", reanchor=True)       # 闸门Δ传导
            self.post_grip("B4_place")
            # B5 附加动作(可选): B4 后·循环末前,空路点=整段跳过(同 B0)。
            # 纯示教回放,不接闸门Δ(B4 已消费);其夹爪整形插槽也只在
            # B5 实际执行时才生效。
            if self.runner.cfg["arms"][self.arm]["actions"]["B5_extra"]["waypoints"]:
                self.play_action("B5_extra")
                self.post_grip("B5_extra")
            cyc_bin = self._cur_bin()          # 本轮投放仓(cycles++ 前取)
            self.cycles += 1
            self._mark_cycle(bin=cyc_bin)
            if self.single_shot:
                if self.cycles >= (self.max_cycles or 1):
                    self.say(f"◎ 单臂测试: {self.cycles} 个循环完成,自动停止"
                             "(中间件已置 EMPTY,请确认料已入仓)")
                    return                       # 未到轮次 → 接着下一循环
            elif self.max_cycles and self.cycles >= self.max_cycles:
                self.say(f"◎ 已跑满 {self.max_cycles} 轮,自动停止"
                         f"(第 {self.cycles} 件已送完料仓)")
                return

    def _mark_cycle(self, bin: str | None = None):
        if self.phase and self.phase != "cycle_gap":
            self.set_phase("cycle_gap")    # 收口末个动作,间隙计入下一轮
        dt = time.time() - self._cycle_t0
        self.cycle_ts.append(dt)
        del self.cycle_ts[:-20]
        # 令牌等待/净工作分解(轮次节拍口径,右臂最常用):
        #   wait_s = 全部 wait_*(令牌/中心锁)相位合计;
        #   work_s = 末个 wait_* 之后的相位合计 —— 右臂即"FILLED 到手
        #   → 夹完放完回归"的净时长(就位段在等待前,不算);
        #   picks = 本循环视觉吸取次数(流水线3 左臂=2)。
        wait_s = sum(d for p, d in self._cycle_phases
                     if str(p).startswith("wait_"))
        work_s = 0.0
        for p, d in reversed(self._cycle_phases):
            if str(p).startswith("wait_"):
                break
            work_s += d
        # 本轮实际下发过的速度(每动作取一次全局值):顶栏中途改速/动作级
        # 覆盖都会体现为多值,如 [30, 50] → "30→50%"
        used = sorted({a.get("speed_pct") for a in self._cycle_actions
                       if isinstance(a.get("speed_pct"), (int, float))})
        spd_txt = "→".join(f"{v:g}%" for v in used) \
            or f"{speed_store.get_speed(self.arm)}%"
        rec = {"cycle": self.cycles,
               "t_start": flow_runlog.iso(self._cycle_t0),
               "t_end": flow_runlog.iso(),
               "duration_s": round(dt, 3),
               "wait_s": round(wait_s, 1),
               "work_s": round(work_s, 1),
               "picks": sum(1 for p, _ in self._cycle_phases if p == "scan"),
               "bin": (bin if self._bins_on() else None),   # 本轮投放仓
               "avg_recent_s": round(float(np.mean(self.cycle_ts)), 3),
               "speed_pct": speed_store.get_speed(self.arm),
               "speeds_used": used,
               "phases": self._cycle_phases,
               "actions": self._cycle_actions,
               "gates": self._cycle_gates}
        self.say(f"◎ 循环 #{self.cycles} 完成 {dt:.1f}s"
                 f"{('→➡右仓' if bin == 'R' else '→⬅左仓') if self._bins_on() else ''}"
                 f"(近均值 {np.mean(self.cycle_ts):.1f}s,"
                 f"speed {spd_txt})")
        self.runner.runlog.event("cycle", self.arm, **rec)
        self.last_cycle_rec = rec
        self.runner._on_cycle_done(self)   # 双臂都到 N → 轮次事件(见下)

    def status(self) -> dict:
        return {
            "phase": self.phase,
            "error": self.error,
            "cycles": self.cycles,
            "last_cycle_s": round(self.cycle_ts[-1], 1) if self.cycle_ts
            else None,
            "avg_cycle_s": round(float(np.mean(self.cycle_ts)), 1)
            if self.cycle_ts else None,
            "phase_times": self.phase_times,
            "log": list(self.log)[-40:],
        }


# ===========================================================================
# 裁剪机构测试的臂替身(2026-11-25): 编排不变,只换"碰硬件"的原语
# ===========================================================================
# 无实拍样本的动作/回观察位按这些默认值占位(实拍示教动作大致 1.4~2s/点)
SIM_DEFAULT_S_PER_WP = 1.5
SIM_DEFAULT_OBS_S = 3.0
SIM_DEFAULT_VALVE_S = 0.4
_SIM_PICK_TXT = {
    "scan": "① 物料检测(取帧→YOLO+深度)",
    "pick_hovermove": "①+ 回放悬停位",
    "pick_hover": "② 移到物料上方",
    "pick_descend": "③ 下降",
    "pick_press": "③ 下压",
    "pick_lift": "⑤ 吸完上抬(下压反方向)",
    "pick_retreat": "⑥ 原路退回下探前位姿",
}


class _SimRobot:
    """裁剪机构测试里的"机械臂替身": 任何属性访问都报错。测试中编排代码
    只应走 SimArmLoop 的占位原语;哪条(日后新加的)代码路径漏了占位而直接
    碰 self.robot,到这里立刻炸出来停测 —— 而不是对停用的臂下发指令。"""

    def __init__(self, arm: str):
        self._arm = arm

    def __getattr__(self, name):
        raise RuntimeError(
            f"裁剪机构测试: 机械臂不参与,却触发了未做占位的臂调用 "
            f"{self._arm}.{name} —— 该步骤需要先在 SimArmLoop 里补占位")


class _SimPlan:
    """一个 play_action 的占位预算: budget 秒按路点数分摊给各关节段
    (真运动可能因路点等待被切成多段,每段分到对应路点份数)。"""
    __slots__ = ("budget", "n")

    def __init__(self, budget: float, n: int):
        self.budget, self.n = float(budget), int(n)

    def take(self, k: int) -> float:
        return self.budget * k / self.n if self.n else 0.0


def _vac_fires(at, base: int, tail: bool, n: int) -> bool:
    """动作真空触发在本段是否生效 —— 与 ArmLoop.play_action 里 cut/fire
    的算法逐条对应(at=start/end/绝对路点号;base=段起点,n=段内路点数,
    tail=是否末段)。占位预算靠它判断要不要扣掉段内真空那段时长。"""
    if at == "start":
        cut = -1 if base == 0 else n
    elif at == "end":
        cut = (n - 1) if tail else n
    else:
        k = int(at)
        cut = k - base if base <= k < base + n else n
    return cut <= n - 1


class SimArmLoop(ArmLoop):
    """裁剪机构测试用的臂线程: 继承真实 ArmLoop,循环体/令牌/真等待/真空
    计数/轮次/日志全部原样跑,**只覆盖碰臂与相机的原语**:

      _traj / _traj_reanchor   关节段 → 按本动作的占位预算睡(按路点数分摊)
      scan_and_pick            视觉吸取 → 按实拍 phase 序列逐段睡,吸取窗口
                               走真实 runner.vacuum(占位或真动阀)
      post_grip                夹爪整形 → 只等配置的 wait_s(不发夹爪指令)
      align_gate               对准闸门 → 不测码不修正,放行且不留 Δ锚
      _goto_obs_pose           启动PBVS 回观察位 → 占位
      _pose_snap               位姿快照 → None(臂没动,没有可信位姿)
      robot = _SimRobot        漏网的原语一旦碰它立刻报错停测

    占位时长取自 runner.timing(最近几次实拍各步耗时中位数,见
    flow_runlog.build_arm_timing)。等令牌/等推杆回位这些**真等待不占位**
    —— 它们由机构的真动作和令牌当场决定,所以机构的时序是真的: 升降降
    中间点要等右臂"取走",推①要等左臂"放好第1摞",推②完成才置 FILLED。"""

    SIM = True
    SIM_TAG = "〔臂占位〕"

    def __init__(self, runner: "FlowRunner", arm: str):
        super().__init__(runner, arm)
        self.robot = _SimRobot(arm)
        self._plan: _SimPlan | None = None     # 当前 play_action 的占位预算
        self._defaulted: set = set()           # 已提示过"无实拍样本"的键
        self._pending_level = None             # 本次 play_action 的分层放料层号

    # ------------------------------------------------------------ 占位睡眠
    def _sim_sleep(self, seconds: float) -> float:
        """占位睡眠(可软停)。不在这里查单步确认 —— 确认门在每段占位的
        开头查一次(与真运动每个 _traj/move_target 开头查一次同义)。"""
        total = max(0.0, float(seconds))
        t0 = time.monotonic()
        while True:
            left = total - (time.monotonic() - t0)
            if left <= 0:
                break
            if self.runner.abort_event.is_set():
                raise _Abort()
            time.sleep(min(0.1, left))
        return time.monotonic() - t0

    def _sim_move(self, seconds: float, speed: int, name: str, n_pts: int):
        d = self._sim_sleep(seconds)
        self.runner.runlog.event(
            "move", self.arm, name=name, move_kind="sim", speed_pct=speed,
            seg_points=n_pts, duration_s=round(d, 3), attempts=1, ok=True,
            sim=True)

    # ------------------------------------------------------------ 动作回放
    def play_action(self, name: str, reanchor: bool = False,
                    wp_range=None, bin: str | None = None,
                    j7_fix: float = 0.0, level: int | None = None):
        # 真实 play_action 原样执行(空动作/空分段的跳过语义、路点等待、
        # 真空触发、事件记录都在里面);这里只在进门时备好占位预算。
        # j7_fix(颠倒袋转正)在臂占位里恒为 0: 吸取是占位的,不检测袋朝向。
        # 层号经 _pending_level 递给 _sim_plan: _sim_plan 的调用保持
        # (name, wp_range, bin) 三参原形(老回归把它换成不吃第 4 个参数的桩)
        self._pending_level = level
        self._plan = self._sim_plan(name, wp_range, bin)
        try:
            return super().play_action(name, reanchor=reanchor,
                                       wp_range=wp_range, bin=bin,
                                       j7_fix=j7_fix, level=level)
        finally:
            self._plan = None
            self._pending_level = None

    def _sim_plan(self, name, wp_range, bin) -> _SimPlan | None:
        """占位预算 = 实拍中位耗时 − 路点等待 − 段内真空。后两样在真实
        play_action 里本来就会真睡/走 runner.vacuum,而实拍耗时里已经
        含了它们 —— 不扣就重复计。动作空/分段空 → None(真实代码自己跳过)。
        层号算法与真实 play_action 同一个 _play_level(分层放料的低位那套
        路点数可能不同,预算按它算;节拍样本仍按仓借原点位那套的)。"""
        act = self.runner.cfg["arms"][self.arm]["actions"][name]
        bin = bin or self._cur_bin(name)
        level = self._play_level(name, bin, getattr(self, "_pending_level", None))
        wps = (flow_store.low_waypoints(act, bin) if level == 1
               else self._effective_wps(act, bin))
        base, tail = 0, True
        if wp_range is not None:
            a, b = wp_range
            base = int(a)
            wps = wps[base:] if b is None else wps[base:int(b)]
            tail = b is None
        if not wps:
            return None
        dual = bin == "R" or (self._bins_on()
                              and name in flow_store.BIN_ACTIONS)
        budget = self.runner.timing_action(self, name, wp_range,
                                           bin if dual else None, len(wps))
        budget -= sum(float(w.get("wait_s") or 0) for w in wps)
        vac = act.get("vacuum") or None
        if vac and _vac_fires(vac.get("at", "end"), base, tail, len(wps)):
            budget -= self.runner.timing_vacuum(self, vac["event"])
        return _SimPlan(budget, len(wps))

    def _traj(self, wps: list, speed: int, name: str):
        self.check_abort()                  # 与真运动同位置: 软停/单步确认
        plan = self._plan
        if plan is None:
            raise RuntimeError("裁剪机构测试: 关节段出现在 play_action 之外,"
                               "没有占位预算 —— 该步骤需要先补占位")
        self._sim_move(plan.take(len(wps)), speed, name, len(wps))

    def _traj_reanchor(self, wps: list, speed: int, name: str, off):
        self._traj(wps, speed, name)        # 闸门不放行修正 → 实际不会带 Δ锚

    def _traj_linear(self, wps: list, speed: int, name: str):
        self._traj(wps, speed, name)        # 直线回放同样只占位(不读位姿、不规划)

    def move_target(self, pos_m, rpy_deg, name="move", **kw):
        raise RuntimeError(f"裁剪机构测试: 出现预算外的笛卡尔运动 {name} "
                           "—— 该步骤需要先补占位")

    def _pose_snap(self):
        return None                         # 臂没动,没有可信位姿可记

    # ------------------------------------------------------------ 视觉吸取
    def scan_and_pick(self, from_current: bool = False):
        """视觉吸取占位: 按实拍出现最多的 phase 序列逐段睡(①检测→②物料
        上方→③下压),末尾的吸取窗口走真实 runner.vacuum(模式/保持时长
        沿用『物料检测』页配置;阀是否真动看测试的"吸盘阀同步动作")。"""
        pcfg = pick_store.load_config()
        for phase, med in self.runner.timing_pick(self):
            self.set_phase(phase)
            if phase != "scan":             # 真运动段才有段边界确认
                self.check_abort()
            self.say(f"{_SIM_PICK_TXT.get(phase, phase)}: {self.SIM_TAG}"
                     f"{med:.2f}s")
            self._sim_sleep(med)
        self.runner.runlog.event("scan", self.arm, sim=True, rows=0,
                                 note="裁剪机构测试: 未取帧,按实拍耗时占位")
        self.set_phase("pick_grab")
        self.runner.vacuum(self, "grab", vac=pcfg.get("vacuum"),
                           hold_s=float(pcfg.get("hold_s", 2.0)))

    # ------------------------------------------------------------ 其它原语
    def post_grip(self, slot: str):
        g = ((self.runner.cfg["arms"][self.arm].get("post_grippers")
              or {}).get(slot)) or {}
        if not g.get("enabled"):
            return
        wait = float(g.get("wait_s", 1.0))
        self.say(f"夹爪整形[{slot}]: {self.SIM_TAG}开口→"
                 f"{float(g.get('position', 300)):g},等 {wait:g}s(不发指令)")
        self.runner._sleep_abort(wait)

    def align_gate(self, which: str = "align",
                   where: str | None = None) -> dict:
        """测试不测码: 臂没有"站到观察位"这回事,自然无从测起。放行且
        不留 Δ锚;返回档位 "sim",_gate_or_skip 不会据此做启动PBVS定标。"""
        self._gate_offset = None
        slot = self.runner.cfg["arms"][self.arm].get(which) or {}
        where = where or ("中间件" if which == "align" else "料仓")
        if slot.get("enabled", True) and \
                self.runner.cfg["gate"].get("mode") != "off":
            self.say(f"闸门[{where}]: {self.SIM_TAG}测试不测码不修正,直接放行")
        self.runner.runlog.event("gate_skip", self.arm, which=which,
                                 reason="arm_sim")
        return {"tier": "sim", "sim": True}

    def _goto_obs_pose(self, which: str, where: str,
                       obs: dict | None = None) -> None:
        if obs is None:
            obs = (self.runner.cfg["arms"][self.arm].get(which)
                   or {}).get("obs_pose") or {}
        self.set_phase("pbvs_goto_obs")
        self.check_abort()
        d = self.runner.timing_obs(self)
        self.say(f"启动PBVS[{where}]: {self.SIM_TAG}回观察位"
                 f"({obs.get('note') or '记录位'}) {d:.2f}s"
                 " —— 到位即测,请勿按停止")
        self._sim_move(d, speed_store.get_speed(self.arm), "pbvs_obs", 1)


def _set_vacuum_valve(runner, on: bool, vac: dict):
    """左臂吸盘电磁阀 —— **2026-11-13 硬件已接,实装**。

    链路: Jetson ws:8765 "valve" 指令 → /ssd/control/dist/valve_min.py
    (USB-485 @9600 BESTEP 双路继电器)→ AirTAC 4V210-08 单电控阀。
    通电=吸,断电=放(物料自由落体)。经 CutterFlow.valve() 走裁剪
    机构现成 ws 通道,即时执行不受 busy 门禁(推杆动作期间也要能放料)。
    参数: valve_port(C/U,默认C)、valve_timeout_s 随 vacuum_grab/
    vacuum_release 配置透传(update_config 已放行 valve_*)。
    失败抛错停线: 该吸没吸=带不动料,该放没放=物料挂在吸嘴上撞机构。"""
    cutter = getattr(runner, "cutter", None)
    if cutter is None:
        raise ValueError(
            "电磁阀需要裁剪机构通道(cutter 未启用) —— 勾选"
            "「启用裁剪编排」或把真空模式改回 manual")
    cutter.valve(on, str(vac.get("valve_port", "C")))


# ===========================================================================
# 编排器
# ===========================================================================
# "本次运行已跳过的袋"按位置匹配的容差(米)。整箱里袋与袋最近也隔着
# 一个层距(实测 ≈40mm)/半个位(≈35mm),重扫同一袋的点位噪声只有几 mm;
# 30mm 落在两者之间。挪位超过它 = 当成新位置重新尝试。
PICK_DEFER_TOL_M = 0.030
# 某袋直线规划不出、流水线挂起等人工确认时的相位(计入循环等待时长)
PICK_WAIT_PHASE = "wait_manual_check"


class FlowRunner:
    """app.py 单例。start() 起两条臂线程;stop() 段边界软停。"""

    def __init__(self):
        self.robot: TianlianRobot | None = None
        self.cameras = FlowCameras()
        # 停线后保留深度会话(含租约)的角色 = 吸取相机(2026-12-16,见 _finish)
        self.cam_keep_role: str | None = None
        self.finder = MarkerFinder()
        self.handoff = Handoff(self)
        self.runlog = flow_runlog.NullLogger()
        self._run_t0: float | None = None
        self.log: deque = deque(maxlen=120)
        self.abort_event = threading.Event()
        self._threads: list[threading.Thread] = []
        self._running = False
        self._failed: str | None = None
        self.step_mode = False
        self._step_label: dict[str, str] = {}       # arm -> 等待确认的步骤名
        self._step_confirmed = threading.Event()
        self.arms: dict[str, ArmLoop] = {}
        self.pick_adapter = None
        self._warmup_thread: threading.Thread | None = None
        # 预检对升降位置的确认(2026-12-15): app.py 每次启动前按裁剪预检结果
        # 置 preflight_lift_top(预检第⑥步复核 DI 上限位=在最高点 才是 True),
        # start() 把它消费成本次运行的 lift_home_confirmed 后清零 —— 左臂轮首
        # 那次"启动回零"据此免掉重复的 ws 往返。没经过预检的启动一律 False
        self.preflight_lift_top = False
        self.lift_home_confirmed = False
        self.cfg: dict = {}
        self.cutter: CutterFlow | None = None   # 裁剪方案启用时构建
        # 轮次口径(2026-11-12,流水线3): 一整轮 = 左臂吸放两摞 + 右臂夹完
        # 放完回归位置;轮完成 = 两臂 cycle#N 都收口(右臂是节拍尾部)。
        # 轮 N 起点 = 上一轮完成时刻(第 1 轮 = 启动)→ duration 即
        # "启动→首轮完成"(冷启动)与之后的稳态轮周期。
        self.round_stats: list[dict] = []       # 每轮一条(网页/日志共用)
        self._rounds_done = 0
        self._round_prev_end: float | None = None
        self._cut_steps: deque = deque(maxlen=80)   # 机构步账本(轮次取数)
        self._round_lock = threading.Lock()
        # 裁剪机构测试(start(only="cutter"),2026-11-25): 机械臂不动作,臂步
        # 按最近实拍节拍占位,只有升降/推杆真动。
        #   arm_sim    本次运行是否为测试(跑完在 _finish 复位)
        #   valve_real 测试中吸盘电磁阀是否真动(默认只占位)
        #   timing     占位节拍(flow_runlog.build_arm_timing,仅测试时有)
        self.arm_sim = False
        self.valve_real = False
        self.timing: dict = {}
        self._sim_warnings: list = []         # 测试的就绪提示(启动日志里复述)
        self.intervention: dict | None = None
        self._on_intervention = None          # 可注入回调(测试用),缺省走告警中心
        self.alert_center = alert_center.ALERTS   # 告警中心(测试可换成独立实例)
        # 挂起(暂停)等人工 —— 通用的"发警报 → 臂线程阻塞 → 放行/软停"
        # (2026-12-09;12-04 的"袋不可达挂起"是它的第一个用户)。按臂登记:
        # 两臂可同时各挂各的,放行互不串扰。袋不可达 / 无可吸目标 / 裁剪机构·
        # 电磁阀故障 都走 hold();不算失败、轮次不丢;软停/急停/异常停线时挂起
        # 线程抛 _Abort(与段边界软停同款,臂停在当前位),挂起信号随之作废。
        self._holds: dict[str, dict] = {}
        self._hold_lock = threading.Lock()
        self._last_start: dict | None = None    # 最近一次启动参数(启动被拦时供一键重启)
        # ⚠ 别在这里往告警中心登记"flow 的恢复入口 = 我": 登记表是全进程一张,
        #   谁最后构造谁接管。单动作试跑(app.flow_action_play)每次都新建一个一次性的
        #   FlowRunner —— 12-10 就这样把常驻 _FLOW 的入口顶掉了,横幅「继续」全发给
        #   那个空对象、回"没有在等人工处理"。入口由 app.py 在建好常驻 _FLOW 后登记一次。
        self.pick_deferred: list[dict] = []   # 本次运行已跳过的袋(按位置记)

    def raise_alert(self, *, level: str = "alarm", code: str = "alert",
                    arm: str | None = None, bag: dict | None = None,
                    aim_m=None, reason: str = "", source: str = "flow",
                    message: str | None = None, extra: dict | None = None,
                    key: str | None = None,
                    title: str | None = None) -> dict:
        """发一条警报到告警中心(落运行日志 + status 透出)。alarm 级同时记进
        status 的 intervention;warn 级(预警)只进告警中心与运行日志。
        message/extra/level/key 仅在给了/非缺省时才传给回调(老的注入回调可能
        不认这些键)。"""
        cb = self._on_intervention or self.alert_center.raise_alert
        kw = dict(code=code, source=source, arm=arm, bag=bag,
                  aim_m=aim_m, reason=reason)
        if message:
            kw["message"] = message
        if extra:
            kw["extra"] = extra
        if title:
            kw["title"] = title
        if key:
            kw["key"] = key
        if level != "alarm":
            kw["level"] = level
        sig = cb(**kw)
        if level == "alarm":
            self.intervention = sig
            self.note(f"🚨 警报 #{sig.get('id', '?')}: "
                      f"{sig.get('message', reason)}")
            self.runlog.event(
                "intervention", arm, signal_id=sig.get("id"), code=code,
                key=key, bag=sig.get("bag"), aim_mm=sig.get("aim_mm"),
                reason=reason, message=sig.get("message"),
                hold=bool(extra and extra.get("hold")))
        else:
            self.runlog.event("alert_warn", arm, signal_id=sig.get("id"),
                              code=code, key=key, reason=reason,
                              message=sig.get("message"))
        return sig

    def raise_intervention(self, *, code: str = "bag_unreachable",
                           arm: str = "armleft", bag: dict | None = None,
                           aim_m=None, reason: str = "",
                           source: str = "flow",
                           message: str | None = None,
                           extra: dict | None = None) -> dict:
        """发出需要人工干预的警报(旧名保留: 12-04 起的调用方/测试在用)。"""
        return self.raise_alert(code=code, arm=arm, bag=bag, aim_m=aim_m,
                                reason=reason, source=source, message=message,
                                extra=extra)

    def warn(self, *, key: str, code: str, message: str,
             reason: str = "", arm: str | None = None,
             extra: dict | None = None, title: str | None = None) -> dict:
        """发一条**预警**(黄色,不停机、不用确认)。同 key 同时只有一条,
        再发 = 刷新它的文案。"""
        return self.raise_alert(level="warn", key=key, code=code, arm=arm,
                                message=message, reason=reason, extra=extra,
                                title=title)

    def clear_warning(self, key: str) -> None:
        """预警的条件解除了(料够了等): 自动收掉,不劳烦人确认。"""
        self.alert_center.clear(key=str(key), by="flow", note="条件已解除",
                                why="gone")

    # ------------------------------------------------ 挂起(暂停)等人工: 通用机制
    RESUME_API = alert_center.RESUME_API          # "/api/alerts/resume"
    MANUAL_RESUME_API = "/api/flow/manual_check/resume"   # 旧接口名(仍在)

    def hold(self, arm: "ArmLoop", *, key: str, code: str, message: str,
             reason: str = "", phase: str = "wait_alert",
             title: str | None = None, label: str | None = None,
             bag: dict | None = None, aim_m=None,
             resume_label: str = "▶ 继续", fix: str = "",
             extra: dict | None = None, check=None) -> dict:
        """臂线程调用 —— "外部问题不终止流水线"的统一出口(2026-12-09):
        发 alarm 级警报并登记暂停,然后**阻塞**在这里,直到 resume_hold() 放行
        (返回该信号)接着往下走;软停/急停/异常停线 → 抛 _Abort(与段边界软停
        同款,臂停在当前位),那条挂起信号随之作废。
          key    挂起类别(bag_unreachable / pick_no_target / cutter_fault /
                 valve_fault),按臂各一条
          phase  挂起期间的相位(计入循环等待时长;报告甘特里是灰块)
          fix    放行前人工要做的事(横幅确认框原文);resume_label「继续」按钮文字
          extra  信号附加字段: action=放行后做什么(rescan/retry/skip/continue),
                 cutter_manual=暂停期间是否允许网页裁剪面板手动动机构
          check  放行前的现场复核: 返回 None=可以放行,返回文字=还不行的原因"""
        if self.abort_event.is_set() or not self._running:
            raise _Abort()                      # 没在运行(试跑/已停): 无从挂起
        # 挂起警报**不带 key**(不同于料量预警): 每次挂起都是一条新信号 —— 放行/作废
        # 时它会被收掉;重发又失败再挂起,就该重新提醒一遍(同 key 会折进上一条)
        sig = self.raise_alert(code=code, arm=arm.arm, bag=bag, aim_m=aim_m,
                               message=message, reason=reason, title=title,
                               extra={"hold": True, "resume_api": self.RESUME_API,
                                      **(extra or {})})
        ev = threading.Event()
        h = {"arm": arm.arm, "signal_id": sig.get("id"), "key": key,
             "code": code, "title": title, "label": label,
             "reason": str(reason or ""), "bag": sig.get("bag"),
             "resume_label": resume_label, "fix": fix,
             "action": (extra or {}).get("action", "continue"),
             "cutter_manual": bool((extra or {}).get("cutter_manual")),
             "check": check, "note": "", "since": time.time(), "_ev": ev}
        with self._hold_lock:
            self._holds[arm.arm] = h
        try:
            self.alert_center.set_hold(sig.get("id"), {
                "owner": "flow", "arm": arm.arm, "action": h["action"],
                "label": resume_label, "fix": fix, "title": title,
                "resume_api": self.RESUME_API, "since": h["since"],
                "cutter_manual": h["cutter_manual"]})
            arm.set_phase(phase)
            self.runlog.event("manual_wait", arm.arm, signal_id=sig.get("id"),
                              code=code, key=key, label=label, title=title,
                              reason=str(reason or ""))
            while True:
                if self.abort_event.is_set() or not self._running:
                    raise _Abort()
                if ev.wait(timeout=0.4):
                    break
        except BaseException:
            # 没等到放行就结束了(软停/急停/异常停线): 挂起作废 —— 别在横幅上
            # 留一个点不动的「继续」
            self.alert_center.clear(signal_id=sig.get("id"), by="stop",
                                    note="流水线已停止,挂起作废", force=True,
                                    why="stopped")
            raise
        finally:
            with self._hold_lock:
                if self._holds.get(arm.arm) is h:
                    del self._holds[arm.arm]
        self.runlog.event("manual_resume", arm.arm, signal_id=sig.get("id"),
                          code=code, key=key, label=label, title=title,
                          action=h["action"], reason=str(reason or ""),
                          note=h.get("note", ""))
        return sig

    def hold_status(self) -> list[dict]:
        """当前所有挂起(供 status / 横幅 / 外部系统轮询);每条带 waited_s。"""
        with self._hold_lock:
            hs = list(self._holds.values())
        now = time.time()
        return [{k: v for k, v in h.items()
                 if k not in ("_ev", "check", "since")}
                | {"waited_s": round(now - h["since"], 1)} for h in hs]

    def manual_check_hold(self) -> dict | None:
        """最早的一条挂起;None=没在等(旧接口名,status / 旧横幅在用)。"""
        hs = self.hold_status()
        return hs[0] if hs else None

    def resume_hold(self, signal_id=None, arm: str | None = None,
                    note: str = "") -> dict:
        """人工处理完继续(网页横幅「继续」/ 告警中心 resume / 旧接口): 放行挂起中
        的臂线程 —— 它从 hold() 返回,按该处的 action 往下走(重扫 / 重发这一步 /
        跳过这袋 …)。
        signal_id 给了且与当前挂起的信号不符 → 不放行(防误放行别的事);挂起带
        现场复核(check)且复核不过 → 不放行并说明原因。"""
        with self._hold_lock:
            hs = list(self._holds.values())
        if arm:
            hs = [h for h in hs if h["arm"] == arm]
        if signal_id is not None:
            if hs and all(int(h["signal_id"]) != int(signal_id) for h in hs):
                ids = ", ".join(f"#{h['signal_id']}" for h in hs)
                return {"ok": True, "resumed": False,
                        "note": f"信号 #{signal_id} 不是当前挂起的那一条"
                                f"({ids}),未放行"}
            hs = [h for h in hs if int(h["signal_id"]) == int(signal_id)]
        if not hs:
            return {"ok": True, "resumed": False,
                    "note": "流水线当前没有在等人工处理"}
        h = hs[0]
        chk = h.get("check")
        why = chk() if chk is not None else None
        if why:
            return {"ok": True, "resumed": False, "signal_id": h["signal_id"],
                    "note": why}
        h["note"] = note
        h["_ev"].set()
        ack = self.alert_center.clear(
            signal_id=h["signal_id"], by="resume", force=True,
            note=note or f"继续: {h.get('title') or h.get('label') or h['key']}",
            why="resumed")
        return {"ok": True, "resumed": True, "label": h.get("label"),
                "key": h["key"], "code": h["code"], "action": h["action"],
                "arm": h["arm"], "signal_id": h["signal_id"], "ack": ack}

    def resume_manual_check(self, signal_id=None, note: str = "") -> dict:
        """旧接口名(网页旧横幅 / POST /api/flow/manual_check/resume /
        12-04 的测试桩在用)= resume_hold。"""
        return self.resume_hold(signal_id=signal_id, note=note)

    def _resume_from_alert(self, sig: dict, note: str = "") -> dict:
        """告警中心放行"flow"环节的挂起时调这里(信号 → 对应的那条挂起)。"""
        return self.resume_hold(signal_id=sig.get("id"), note=note)

    def cutter_manual_ok(self) -> bool:
        """流水线虽在运行,但正因裁剪机构故障挂起等人工: 此刻没有任何流水线线程
        在给机构发指令(各挂起点逐一核过,见 _loop_left_cutter 处的说明)——
        网页裁剪面板放行,人工恢复机构全靠它(app.flow_cutter_cmd 用)。"""
        return self._running and any(h["cutter_manual"]
                                     for h in self.hold_status())

    def _alert_start_blocked(self, cut_missing: list[str],
                             restartable: bool) -> None:
        """启动被前置检查里的"裁剪机构连不上"拦下(cut_missing = 那几条):
        流水线不启动(机械臂不动),但发一条 alarm(横幅 + webhook)。
        restartable(手动启动): 带「重新启动」入口 —— 处理完点一下,按同样的
        参数把启动流程再走一遍;协作线程里启动的不带(协作页有自己的重试)。"""
        if not cut_missing:
            return
        why = ";".join(cut_missing)
        head = "裁剪机构不可达,流水线未启动(机械臂未动)"
        hint = "检查 Jetson 上的 ws_control 是否在跑、网线/供电是否正常"
        if restartable:
            self.alert_center.raise_start_blocked(
                code="cutter_unreachable",
                message=f"{head} —— {hint};处理完点「重新启动流水线」",
                reason=why, restart=self._last_start)
        else:
            self.alert_center.raise_alert(
                code="cutter_unreachable", source="flow", title="启动被拦",
                message=f"{head} —— {hint}", reason=why,
                extra={"start_blocked": True})

    # ------------------------------------------------ 袋不可达: 挂起等人工确认
    def hold_for_manual_check(self, arm: "ArmLoop", bag: dict | None,
                              aim=None, reason: str = "") -> dict:
        """臂线程调用: 目标袋直线规划不出 —— 臂不动,发人工干预信号,流水线
        挂起并**阻塞**在这里,直到 resume_manual_check() 放行(返回信号);
        软停/急停/终止 → 抛 _Abort(与段边界软停同款,臂停在当前位)。
        相位 wait_manual_check: 计入循环的等待时长,报告甘特里是一段灰块。"""
        info = intervention.format_bag_info(bag)
        label = (info or {}).get("label", "?")
        base = intervention.format_unreachable_message(info, str(reason or ""))
        arm.say(f"⏸ 袋 {label} 直线规划不出,臂停在当前位;流水线暂停等"
                "人工检查 —— 处理完点页面顶部横幅的「继续」"
                "(跳过这袋,重扫后吸下一袋)")
        return self.hold(
            arm, key="bag_unreachable", code="bag_unreachable",
            phase=PICK_WAIT_PHASE, title=f"袋 {label} 直线规划不出",
            message=(f"{base} —— 流水线已暂停(臂停在当前位),"
                     "处理完点「继续」: 跳过这袋,重扫后吸下一袋"),
            reason=reason, label=label, bag=bag, aim_m=aim,
            resume_label="▶ 继续(跳过这袋)",
            fix="继续后将跳过这一袋(本次运行不再吸它),重新扫描后按顺序吸下一袋。",
            extra={"action": "skip"})

    def defer_pick(self, row: dict, reason: str = "") -> dict:
        """把一袋记入"本次运行已跳过"。按**位置**记,不按标号: 标号随右边的
        袋被吸走会变(剩 k 袋占 N-k+1..N),位置不变;人工把袋挪了位则不再
        匹配,新位置会被重新尝试。"""
        info = intervention.format_bag_info(row) or {}
        d = {"label": info.get("label"),
             "p_base": [float(v) for v in row["p_base"]],
             "reason": str(reason or ""), "ts": time.time()}
        self.pick_deferred.append(d)
        return d

    def is_pick_deferred(self, row: dict) -> bool:
        try:
            p = np.asarray(row["p_base"], float)
        except (KeyError, TypeError, ValueError):
            return False
        return any(np.linalg.norm(p - np.asarray(d["p_base"], float))
                   <= PICK_DEFER_TOL_M for d in self.pick_deferred)

    # ------------------------------------------------------------ 生命周期
    def start(self, robot: TianlianRobot | None, *, step_mode: bool = False,
              only: str | None = None, rounds: int | None = None,
              valve_real: bool = False, auto_restart: bool = True) -> dict:
        """only: None=双臂连续 / "left"|"right"=单臂测试(只跑 1 个循环
        自动停,不等另一臂的令牌 —— 检查也只查该臂的前置项)。
        rounds: None/0=连续不限轮 / N=每臂跑满 N 个循环后整线自动停
        (左臂放完第 N 件即停;右臂把第 N 件送完料仓才停)。
        only="cutter"(2026-11-25): 裁剪机构测试 —— 双臂都不动作(各步按
        最近实拍节拍占位),只有升降/推杆按流水线真实时序运动;编排/令牌/
        轮次/软停/单步确认与正式运行完全同一段代码(臂线程=SimArmLoop)。
        robot 可为 None(不需要连机器人,也不碰相机);前置只查裁剪机构。
        valve_real: 测试中吸盘电磁阀是否同步真动(默认只占位)。
        auto_restart(2026-12-09): 启动被"裁剪机构连不上"拦下时发的警报带不带
        「重新启动」入口。手动启动(网页 ▶)=True;协作线程传 False —— 协作页有
        自己的"重跑本站流水线",横幅上再给一个入口会绕开协作的编排。"""
        if self._running:
            raise FlowError("流水线已在运行")
        # 启动前预检对升降位置的确认(app.py 在调本函数之前按预检结果置位
        # preflight_lift_top): 一进来就消费进本次运行 —— 预检复核过"升降在
        # 最高点"时,左臂轮首的启动回零免掉重复往返(见 _loop_left_cutter)。
        # 消费即清: 下次启动没经过预检(测试/脚本直接 start)就不带旧结论
        self.lift_home_confirmed = bool(self.preflight_lift_top)
        self.preflight_lift_top = False
        # 人工触发的新一次启动(含协作暂停后的恢复、横幅上的「重新启动」)= 上一条
        # 运行留下的警报都已过时: 全部收掉(含暂停登记 —— 流水线没在跑,不会有
        # 活着的挂起);没处理的袋/故障会再次触发新信号,不会丢告警
        self.alert_center.clear(source="flow", by="flow_start", force=True,
                                note="新一次流水线启动", why="restart")
        if rounds is None or rounds == 0:
            rounds = None
        elif (not isinstance(rounds, int) or isinstance(rounds, bool)
                or not 1 <= rounds <= 999):
            raise FlowError("rounds 需为 1~999 的整数(0/None=连续不限轮)")
        # 启动参数留一份: 启动被裁剪机构拦下时,警报横幅的「重新启动」按它原样再起
        self._last_start = {"step_mode": bool(step_mode), "arms": only,
                            "rounds": rounds, "valve_real": bool(valve_real)}
        arm_sim = only == flow_runlog.SIM_RUN_ONLY      # 裁剪机构测试
        only_arm = (None if arm_sim else
                    {"left": "armleft", "right": "armright", None: None}.get(only))
        if only is not None and only_arm is None and not arm_sim:
            raise FlowError(f'only 只能是 "left"/"right"/"cutter",收到 {only!r}')
        cfg = flow_store.load_config()
        rd = (flow_store.readiness_cutter_test(cfg) if arm_sim
              else flow_store.readiness(cfg, only=only_arm))
        if rd["missing"]:
            # 其中"裁剪机构连不上"属于外部问题: 同样拦住不启动(机械臂不动),但
            # 发一条警报(横幅 + webhook),不只弹一个报错就没了
            cut = [m for m in rd["missing"] if m.startswith("裁剪机构")]
            self._alert_start_blocked(cut, auto_restart)
            raise FlowStartBlocked("前置检查未通过: " + ";".join(rd["missing"]),
                                   cutter=bool(cut))
        # 颠倒袋转正(2026-12-07)启动自检: 左臂真跑且开关开着时,提前核对 A2
        # 各路点加 J7 转角后的几何(只是绕吸嘴轴自转)与限位 —— 开跑前拦住,
        # 那时手上没袋。臂占位测试不碰正运动学
        if not arm_sim and only_arm in (None, "armleft"):
            why = upright_fix_preflight(cfg)
            if why:
                raise FlowError("前置检查未通过: " + why)

        self.robot = robot
        self.cfg = cfg
        self.arm_sim = arm_sim
        self.valve_real = bool(valve_real) and arm_sim
        self.timing = (flow_runlog.build_arm_timing(
            pipeline=flow_store.active_flow()) if arm_sim else {})
        self._sim_warnings = list(rd.get("warnings") or [])
        # 裁剪机构方案: 构建客户端(懒连接,SIM=sim 不连真机);
        # 左臂循环切 _loop_left_cutter,中心互斥整体停用
        self.cutter = None
        if bool((cfg.get("cutter") or {}).get("enabled")):
            self.cutter = CutterFlow(cfg.get("cutter") or {}, log=self.note)
            self.note(f"裁剪机构已接入: {self.cutter.url}"
                      + (" [SIM]" if self.cutter.sim else ""))
        self.step_mode = bool(step_mode)
        self.rounds = rounds
        self.abort_event.clear()
        self._failed = None
        self.intervention = None
        # 每次启动都是新的一次: 上次运行跳过的袋、挂起状态都不带过来
        with self._hold_lock:
            self._holds.clear()
        self.pick_deferred = []
        self.round_stats, self._rounds_done = [], 0
        self._round_prev_end = None
        self._cut_steps.clear()
        self.runlog = flow_runlog.RunLogger(
            tag=(flow_runlog.SIM_RUN_ONLY if arm_sim else
                 {"armleft": "left", "armright": "right"}.get(only_arm, "dual")))
        # 多方案:运行日志落方案名(多方案并存后,翻日志先看是哪套)
        try:
            self.runlog.line(f"流水线方案: {flow_store.active_flow()}")
            self.runlog.event("pipeline", name=flow_store.active_flow())
        except Exception:                               # noqa: BLE001
            pass
        self._run_t0 = time.time()
        try:
            # 返回 _start_arms 的摘要(gate_mode/only/rounds…;裁剪机构测试另带
            # arm_sim 与占位节拍来源)。此前这里没有 return,接口恒回 null ——
            # 前端不读它,补上不影响既有调用
            return self._start_arms(cfg, robot, only_arm, step_mode)
        except BaseException:
            try:
                self.runlog.close("启动失败,未起线程")
            except Exception:                       # noqa: BLE001
                pass
            self.runlog = flow_runlog.NullLogger()
            self.arm_sim = self.valve_real = False   # 没起来就不算测试在跑
            self.timing = {}
            self.lift_home_confirmed = False
            raise

    def cutter_on(self) -> bool:
        """裁剪机构方案(本臂循环编排分支/中心锁旁路都看它)。"""
        return bool((self.cfg.get("cutter") or {}).get("enabled"))

    def _cal_par_pct(self) -> int:
        """『校准期间左臂限速并行』(gate.left_cal_speed_pct)的速度上限%;
        本次运行没开 = 0。生效前提: 『启动测一次』模式 + 『校准期间左臂不动』
        未勾(那个开关优先,整段等校准)。"""
        try:
            g = self.cfg.get("gate") or {}
            if g.get("mode") != "startup" or g.get("left_wait_cal"):
                return 0
            return max(0, min(int(g.get("left_cal_speed_pct") or 0), 100))
        except (AttributeError, TypeError, ValueError):   # cfg 不是字典的极简桩
            return 0

    def cal_source(self):
        """『校准期间左臂限速并行』的作用对象: 本次会做启动PBVS 的右臂循环;
        条件不满足 → None(本功能没开 / 右臂没在跑 / 右臂 PBVS 停用·无参考·
        B2_pick 无路点 —— 它启动时根本不测码,左臂没什么可并行,行为照旧)。
        判据与右臂 _startup_pbvs_run 一致(那里多一个"已定标"的幂等标记,
        只在跑起来之后才会置,这里不管)。"""
        if not self._cal_par_pct():
            return None
        src = (getattr(self, "arms", None) or {}).get("armright")
        if src is None or getattr(src, "startup_done", None) is None:
            return None
        try:
            ra = self.cfg["arms"]["armright"]
            slot = ra.get("align") or {}
            if (not ra["actions"]["B2_pick"]["waypoints"]
                    or not slot.get("enabled", True) or not slot.get("ref")):
                return None
        except (KeyError, TypeError, AttributeError):
            return None
        return src

    def cal_speed_cap(self, arm: str) -> int | None:
        """当前对 arm 生效的『校准期间左臂限速』上限(%),None=不限速。
        只在 左臂 + 本功能已开 + 右臂本次会做启动PBVS 且尚未收尾(startup_done
        未置位)时有值;右臂一收尾(定标成功/停用/无参考/抛错)即解除 ——
        ArmLoop._cal_speed 在每一段下发时现查,所以"下一段起恢复原速"。"""
        if arm != "armleft":
            return None
        src = self.cal_source()
        if src is None or src.startup_done.is_set():
            return None
        return self._cal_par_pct()

    def _start_arms(self, cfg: dict, robot, only_arm, step_mode: bool):
        self.handoff = Handoff(self)
        self.handoff.fixture = "EMPTY"
        wanted = [only_arm] if only_arm else ["armleft", "armright"]
        # 裁剪机构测试: 臂线程换 SimArmLoop(碰臂/相机的原语=占位),其余不变
        cls = SimArmLoop if self.arm_sim else ArmLoop
        self.arms = {a: cls(self, a) for a in wanted}
        for loop in self.arms.values():
            loop.single_shot = only_arm is not None
            # 单臂测试也吃轮次:填 N=跑 N 循环,留空/0=保持 1 循环旧语义
            loop.max_cycles = (self.rounds or 1) if only_arm else self.rounds
        # 预热相机:
        #   - 裁剪机构测试: 不碰相机(视觉吸取占位,不抢深度租约)
        #   - 右臂单测: 只热右相机彩色(免深度租约)
        #   - 左臂单测: 无右臂可并行,同步预热左深度(相机故障立即 503 拦下)
        #   - 双臂运行(2026-12-14): 左相机深度预热(1.5~4.7s)放到后台线程,
        #     与右臂启动PBVS 并行; FlowCameras 按角色分锁不堵右相机,左臂
        #     若比预热更早扫描会在同一角色锁上等待并复用同一会话。
        cam_warmup_role: str | None = None
        if self.arm_sim:
            self.pick_adapter = None
        else:
            role = pick_store.load_config().get("cam_role", "left")
            self.pick_adapter = self.cameras.as_pick_provider(role)
            self.cam_keep_role = role
            if only_arm == "armright":
                self.cameras.get(cfg["arms"]["armright"]["cam_role"])
            elif only_arm == "armleft":
                self.cameras.get(role, need_depth=True)
            else:
                cam_warmup_role = role
        self._running = True
        self.note(f"流水线启动(mode={cfg['gate']['mode']}"
                  f"{', 单步确认' if step_mode else ''}"
                  + (f", 单臂测试:{only_arm} 仅"
                     f"{(self.rounds or 1)}循环" if only_arm else
                     (f", {self.rounds}轮后自动停" if self.rounds else
                      ", 连续")) + ")")
        if self.arm_sim:
            self.note("裁剪机构测试: 机械臂全程不动作 —— 左右臂各步按占位"
                      f"节拍睡过去(节拍来源: "
                      f"{flow_runlog.timing_brief(self.timing)});升降/推杆"
                      "按流水线真实时序运动;吸盘电磁阀"
                      + ("同步真动" if self.valve_real else "只占位不动"))
            for w in self._sim_warnings:
                self.note("⚠ " + w)
        self._log_start(cfg, only_arm, step_mode)
        if cam_warmup_role is not None:
            self._start_cam_warmup(cam_warmup_role)
        for arm in wanted:
            t = threading.Thread(target=self.arms[arm].run, daemon=True,
                                 name=f"flow-{arm}")
            t.start()
            self._threads.append(t)
        threading.Thread(target=self._watch_threads, daemon=True,
                         name="flow-watch").start()
        return {"ok": True, "gate_mode": cfg["gate"]["mode"],
                "step_mode": step_mode,
                "only": (flow_runlog.SIM_RUN_ONLY if self.arm_sim else only_arm),
                "rounds": self.rounds,
                "arm_sim": self.arm_sim, "valve_real": self.valve_real,
                "timing": flow_runlog.timing_brief(self.timing)}

    def _start_cam_warmup(self, role: str):
        """后台预热左相机深度会话(与右臂启动PBVS 并行, 省 1.5~4.7s 同步阻塞)。"""
        def _run():
            if self.abort_event.is_set() or not self._running:
                return
            t0 = time.monotonic()
            try:
                peek = getattr(self.cameras, "peek", None)
                kept = peek(role, need_depth=True) if peek else None
                sess = self.cameras.get(role, need_depth=True)
            except Exception as e:                     # noqa: BLE001
                if self.abort_event.is_set() or not self._running:
                    return
                self.note(f"⚠ 左相机({role})后台预热失败({e}) —— "
                          "首次扫描时再重试")
                self.runlog.event("cam_warmup", "armleft", role=role,
                                  ok=False, err=str(e),
                                  duration_s=round(time.monotonic() - t0, 3))
                return
            dt = round(time.monotonic() - t0, 3)
            if self.abort_event.is_set() or not self._running:
                return
            if kept is not None and sess is kept:
                self.note(f"左相机({role})沿用停线时保留的深度会话"
                          f"(相机未重启,{dt:.2f}s)")
            else:
                self.note(f"左相机({role})后台预热完成({dt:.2f}s,与右臂校准并行)")
            self.runlog.event("cam_warmup", "armleft", role=role,
                              ok=True, duration_s=dt)
        t = threading.Thread(target=_run, daemon=True, name="flow-cam-warmup")
        t.start()
        self._warmup_thread = t

    def _log_start(self, cfg: dict, only_arm, step_mode: bool):
        """启动配置快照进运行日志(节拍测算要知道当时跑的是什么)。"""
        sp = speed_store.get_speeds()
        # 裁剪机构测试册: only="cutter" + sim=True(报告页/节拍统计据此
        # 把它和实跑区分开,见 flow_runlog.is_arm_sim_run)
        self.runlog.event(
            "start", None,
            only=(flow_runlog.SIM_RUN_ONLY if self.arm_sim else only_arm),
            step_mode=step_mode, rounds=self.rounds,
            gate=dict(cfg["gate"]), move=dict(cfg["move"]),
            safety=dict(cfg.get("safety") or {}), speeds=sp,
            **({"sim": True, "valve_real": self.valve_real,
                "timing": self._timing_summary()}
               if self.arm_sim else {}))
        for a in self.arms:
            slot = cfg["arms"][a]
            refs = {}
            for w in ("align", "align2"):
                s = slot.get(w) or {}
                r = s.get("ref")
                refs[w] = {"enabled": s.get("enabled", True),
                           **({"key": r.get("key"),
                               "created": r.get("created")} if r else {})}
            self.runlog.event(
                "arm_config", a, cam_role=slot.get("cam_role"),
                waypoints={k: len(v["waypoints"])
                           for k, v in slot["actions"].items()},
                vacuums={k: v.get("vacuum")
                         for k, v in slot["actions"].items()},
                refs=refs,
                # 颠倒袋转正(仅左臂有此项): 当次跑的是开还是关、转角多少
                upright_fix=(slot.get("upright_fix")
                             if a == "armleft" else None))

    def _watch_threads(self):
        """双臂线程都退出后收尾(异常停线时释放相机租约/复位状态)。"""
        for t in self._threads:
            t.join()
        self._finish()

    # ------------------------------------------------------------ 轮次口径
    def _on_cycle_done(self, loop: "ArmLoop"):
        """某臂收口一个循环后调: 双臂都到第 N 个 → 第 N 轮完成,落轮次
        事件。统计失败绝不影响流水线(全吞)。"""
        try:
            if len(self.arms) < 2 or loop.single_shot:
                return                 # 单臂测试/未双臂: 无"轮"概念
            with self._round_lock:
                n = min(a.cycles for a in self.arms.values())
                while self._rounds_done < n:
                    self._rounds_done += 1
                    self._emit_round()
        except Exception:                                          # noqa: BLE001
            pass

    def _emit_round(self):
        """第 self._rounds_done 轮完成: 起止/分解落 jsonl(kind=round)+网页。
        分解 = 左臂(吸N次)/右臂(等FILLED·净夹放回归)/机构步(推①②·升降),
        全部取自两臂 last_cycle_rec 与 _cut_steps(按轮号对账)。"""
        n = self._rounds_done
        t_end = time.time()
        t_start = self._round_prev_end or (self._run_t0 or t_end)
        dur = t_end - t_start
        arms = {}
        for a, lp in self.arms.items():
            c = lp.last_cycle_rec or {}
            if c.get("cycle") == n:
                arms[a] = {k: c.get(k) for k in
                           ("duration_s", "wait_s", "work_s", "picks",
                            "speeds_used")}
        cut: dict[str, float] = {}
        for s in self._cut_steps:    # 同轮同名步只留首现(每轮各一次)
            if s.get("cycle") == n and s["step"] not in cut:
                cut[s["step"]] = s.get("dur")
        rec = {"round": n, "cold": n == 1,
               "t_start": flow_runlog.iso(t_start),
               "t_end": flow_runlog.iso(t_end),
               "duration_s": round(dur, 1),
               "arms": arms, "cutter": cut}
        self._round_prev_end = t_end
        self.round_stats.append(rec)
        self.runlog.event("round", None, **rec)
        f = lambda v: f"{v:.1f}s" if isinstance(v, (int, float)) else "?"  # noqa: E731
        l, r = arms.get("armleft") or {}, arms.get("armright") or {}
        msg = (f"◎ 第{n}轮完成: "
               + (f"冷启动(启动→首轮完成) {dur:.1f}s" if n == 1
                  else f"轮周期 {dur:.1f}s"))
        if r:
            msg += f" | 右臂净夹放回归 {f(r.get('work_s'))}"
            if r.get("wait_s") is not None:
                msg += f"(等FILLED {f(r['wait_s'])})"
        if l:
            msg += (f" | 左臂 {f(l.get('duration_s'))}"
                    f"(吸{l.get('picks')}次"
                    + (f",等待{f(l['wait_s'])}" if l.get("wait_s") else "")
                    + ")")
        for step in ("push2", "push1", "lift_mid"):
            if cut.get(step) is not None:
                msg += f" | { {'push2': '推②', 'push1': '推①', 'lift_mid': '升降'}[step] } {f(cut[step])}"
        self.note(msg)

    def _rounds_brief(self) -> dict | None:
        """status() 用的轮次摘要: 完成/冷启动/稳态均值/最近一轮。"""
        if not self.round_stats:
            return None
        steady = [r["duration_s"] for r in self.round_stats[1:]]
        return {"done": self._rounds_done,
                "first_s": self.round_stats[0].get("duration_s"),
                "last_s": self.round_stats[-1].get("duration_s"),
                "avg_steady_s": round(sum(steady) / len(steady), 1)
                if steady else None,
                "last": self.round_stats[-1]}

    def stop(self) -> dict:
        if not self._running:
            return {"ok": True, "note": "流水线未在运行"}
        self.runlog.event("stop", None)
        self.abort_event.set()
        self._step_confirmed.set()                  # 放行单步等待
        for t in self._threads:
            t.join(timeout=10.0)
        self._finish()
        return {"ok": True, "note": "已请求软停(段边界生效)"}

    def _finish(self):
        if not self._running:
            return
        self._running = False
        self._threads = []
        self.arm_sim = False            # 测试标记只属于刚结束的这一次运行
        self.valve_real = False
        self.lift_home_confirmed = False    # 预检对升降位置的确认只属于本次运行
        if self.cutter is not None:
            try:
                self.cutter.close()         # 断开 ws(不动机构,动作已收尾)
            except Exception:                       # noqa: BLE001
                pass
        # 软停/跑完不急着放吸取相机的深度会话: 连同租约留在池里,下次启动
        # 直接复用,hub 不必再重启相机(2026-12-16)。物料检测页要扫描时经
        # _PICK_PROVIDER.before_start → FlowCameras.yield_lease 让出。
        keep_role = getattr(self, "cam_keep_role", None)
        try:
            self.cameras.shutdown(keep=((keep_role,) if keep_role else ()))
        except Exception:                           # noqa: BLE001
            pass
        # 自然跑完(轮次到/单臂测试)=完成;软停/异常=停止
        self.note("流水线完成" if (not self.abort_event.is_set()
                                 and not self._failed) else "流水线停止")
        try:
            dur = (time.strftime("%H:%M:%S",
                                 time.gmtime(time.time() - self._run_t0))
                   if self._run_t0 else "")
            self.runlog.close(f"总时长 {dur}" if dur else "")
        except Exception:                           # noqa: BLE001
            pass
        self.runlog = flow_runlog.NullLogger()

    def abort(self, why: str, alarm: bool = False):
        """异常停线。alarm=True(臂线程失败路径传)= 同时发一条警报(横幅 +
        webhook,2026-12-09): 人不在屏幕前也知道线停了;急停等人工触发的停线
        不传 —— 人就在按按钮,不用再响一次。"""
        if not self._running:
            return
        self._failed = why
        self.abort_event.set()
        self._step_confirmed.set()
        self.note(f"‼ 异常停线: {why}")
        self.runlog.event("abort", None, why=why)
        if alarm:
            try:
                self.raise_alert(
                    code="flow_stopped", title="流水线异常停止",
                    message=(f"流水线异常停止: {why} —— 臂停在当前位;"
                             "排除原因后到流水线页重新启动"),
                    reason=str(why), extra={"action": "restart"})
            except Exception:                               # noqa: BLE001
                pass            # 发警报只是知会,绝不能拖垮停线本身
        # 裁剪机构: 异常停线时后台全停(推杆/升降随时可停,下次动作前
        # 服务端自动清急停);失败不让它拖着走完
        if self.cutter is not None:
            threading.Thread(target=self._cutter_safe_stop, daemon=True,
                             name="cutter-estop").start()

    def _cutter_safe_stop(self):
        try:
            self.cutter.stop()
        except Exception:                               # noqa: BLE001
            pass

    # ------------------------------------------------------------ 单步确认
    def _step_gate(self, arm: ArmLoop):
        if not self.step_mode or not self._running:
            return
        label = f"{arm.arm}:{arm.phase}"
        self._step_label[arm.arm] = label
        arm.say(f"⏸ [单步] {arm.phase} 待确认")
        while self._running and not self._step_confirmed.wait(timeout=0.4):
            if self.abort_event.is_set():
                self._step_label.pop(arm.arm, None)
                raise _Abort()
        self._step_confirmed.clear()
        self._step_label.pop(arm.arm, None)

    def confirm_step(self):
        self._step_confirmed.set()
        return {"ok": True}

    # ------------------------------------------------------------ 真空联动
    def vacuum(self, arm: ArmLoop, event: str, vac: dict | None = None,
               hold_s: float | None = None):
        """event: grab/release。vac 缺省时取该臂配置(左臂吸取传 pick 配置)。
        gripper 模式=联动夹爪通道;valve=电磁阀直控(11-13 已接硬件,经
    Jetson ws 即时指令,不受推杆 busy 门禁);
        manual=人工窗口(等 hold 秒) —— 左臂吸盘现为人手控,grab/release
        都走 manual,到点留出人工开关真空的时间窗(2026-11-12 现场确认)。
        hold_s 显式传入时覆盖闸门默认(吸取步沿用 pick 配置的 hold_s)。"""
        gate = self.cfg["gate"]
        hold = (float(hold_s) if hold_s is not None else
                (gate["hold_grab_s"] if event == "grab"
                 else gate["hold_open_s"]))
        if vac is None:
            slot = self.cfg["arms"][arm.arm]
            vac = (slot.get("vacuum_grab") if event == "grab"
                   else slot.get("vacuum_release")) or {"mode": "manual"}
        if self.arm_sim and not (self.valve_real
                                 and vac.get("mode") == "valve"):
            return self._vacuum_sim(arm, event, vac, hold)
        m0 = time.monotonic()
        if vac.get("mode") == "valve":
            self._valve_cmd(arm, event == "grab", vac)
            arm.say(f"真空{event}(电磁阀 {'通' if event == 'grab' else '断'})")
            self._sleep_abort(hold)
        elif vac.get("mode") == "gripper":
            try:
                self.robot.set_gripper(
                    arm.side, float(vac.get("gripper_position", 0)),
                    int(vac.get("gripper_velocity", 500)))
                arm.say(f"真空{event}(夹爪联动 pos="
                        f"{vac.get('gripper_position')})")
            except RobotError as e:
                arm.say(f"夹爪联动失败(继续,注意物料!): {e}")
            self._sleep_abort(hold)
        else:
            arm.say(f"真空{event}: 手动模式 —— 现在"
                    f"{'接' if event == 'grab' else '断'}真空,等 {hold}s")
            self._sleep_abort(hold)
        self.runlog.event(
            "vacuum", arm.arm, event=event, mode=vac.get("mode"),
            gripper_position=vac.get("gripper_position"),
            hold_s=hold, duration_s=round(time.monotonic() - m0, 3))

    def _valve_cmd(self, arm: ArmLoop, on: bool, vac: dict) -> None:
        """吸盘电磁阀指令(经裁剪机构 Jetson 的继电器)。CutterError 不再直接停线
        (2026-12-09): 发警报并挂起等人工,「继续」后**重发同一条指令** —— 通/断
        是置位,重复发没有副作用(现场若已手动接过气路,重发只会把它校回这一步
        该有的状态)。试跑/没在运行时无从挂起,照旧上抛(试跑失败)。"""
        what = "电磁阀通电(吸)" if on else "电磁阀断电(放)"
        while True:
            try:
                _set_vacuum_valve(self, on, vac)
                return
            except CutterError as e:
                if not self._running:
                    raise
                arm.say(f"⏸ {what}指令失败: {e} —— 流水线暂停等人工处理")
                # 断电(放)发生在 A2 点2: 升降/推①线程此刻都已收尾或还没起,
                # 手动面板放行是安全的;通电(吸)发生在吸取位,可能正与轮首的
                # 升降线程或推①并行 —— 不放行
                self.hold(
                    arm, key="valve_fault", code="valve_fault",
                    phase="wait_alert", title=f"裁剪机构: {what}",
                    message=(f"裁剪机构 [{what}] 指令失败: {e} —— "
                             "流水线已暂停(臂停在当前位)。"
                             + ("处理完点「继续」: 将重发通电指令"
                                if on else
                                "处理完点「继续」: 将重发断电指令"
                                "(物料会落下,请确认下方是托盘、没有异物)")),
                    reason=str(e), resume_label="▶ 继续(重发电磁阀指令)",
                    fix=("气路/继电器/Jetson 未恢复请先处理;若现场已手动接通气路,"
                         "可直接继续(重发通电指令无副作用)" if on else
                         "请确认物料可以落下(下方是托盘、无异物、手已离开);"
                         "气路/继电器/Jetson 未恢复请先处理"),
                    extra={"action": "retry", "cutter_manual": not on})

    def _vacuum_sim(self, arm: ArmLoop, event: str, vac: dict, hold: float):
        """裁剪机构测试的真空占位(阀没勾"同步动作",或夹爪联动/手动模式):
        不发指令,按 配置保持时长 + 实拍指令往返中位 睡过去。真动阀的
        分支(测试勾了同步动作)走上面的正式路径,与流水线完全同一段代码。"""
        mode = vac.get("mode")
        m0 = time.monotonic()
        lat = (self.timing_vacuum(arm, event)
               if mode in ("valve", "gripper") else 0.0)
        how = {"valve": f"电磁阀 {'通' if event == 'grab' else '断'}",
               "gripper": f"夹爪联动 pos={vac.get('gripper_position')}"
               }.get(mode, "手动模式")
        arm.say(f"真空{event}({how}): {arm.SIM_TAG}占位 "
                f"{hold + lat:.2f}s(不发指令)")
        self._sleep_abort(hold + lat)
        self.runlog.event(
            "vacuum", arm.arm, event=event, mode=mode,
            gripper_position=vac.get("gripper_position"), hold_s=hold,
            duration_s=round(time.monotonic() - m0, 3), sim=True)

    # ------------------------------------------------------------ 占位节拍
    # 裁剪机构测试专用: SimArmLoop 查"这一步实拍花了多久"(self.timing 由
    # flow_runlog.build_arm_timing 在 start 时建好;非测试运行为空 dict)
    def timing_action(self, arm: ArmLoop, name: str, wp_range, bin: str | None,
                      n_wp: int) -> float:
        """示教动作占位耗时: 实拍中位。逐级回退 —— 同区间同仓 → 同区间
        (不分仓) → 整动作同仓 → 整动作;双仓动作本仓一步都没实拍过时,
        先借**另一仓**同一步的节拍(两条路线长短相近,比默认值靠谱);都没有
        才每路点默认时长。(借用/默认每个键只提示一次)"""
        acts = ((self.timing.get("arms") or {}).get(arm.arm)
                or {}).get("actions") or {}
        seen = getattr(arm, "_defaulted", None)

        def _say_once(tag: str, msg: str):
            if seen is not None and tag not in seen:
                seen.add(tag)
                arm.say(msg)

        wr = None if wp_range is None else (
            int(wp_range[0]),
            None if wp_range[1] is None else int(wp_range[1]))
        for key in (flow_runlog.action_key(name, wr, bin),
                    flow_runlog.action_key(name, wr, None),
                    flow_runlog.action_key(name, None, bin),
                    flow_runlog.action_key(name, None, None)):
            if key in acts:
                return float(acts[key]["med"])
        if bin in ("L", "R"):
            other = "R" if bin == "L" else "L"
            for key in (flow_runlog.action_key(name, wr, other),
                        flow_runlog.action_key(name, None, other)):
                if key in acts:
                    _say_once(
                        "borrow:" + key,
                        f"{name}: {arm.SIM_TAG}{'左' if bin == 'L' else '右'}仓"
                        "这一步无实拍样本,借用"
                        f"{'右' if other == 'R' else '左'}仓节拍 "
                        f"{acts[key]['med']:.2f}s")
                    return float(acts[key]["med"])
        d = SIM_DEFAULT_S_PER_WP * max(1, int(n_wp or 1))
        _say_once(flow_runlog.action_key(name, wr, bin),
                  f"{name}: {arm.SIM_TAG}无实拍样本,按默认 "
                  f"{SIM_DEFAULT_S_PER_WP:g}s/点 占位 {d:.1f}s")
        return d

    def timing_vacuum(self, arm: ArmLoop, event: str) -> float:
        """阀/夹爪指令往返耗时(不含保持窗),实拍中位。"""
        e = ((((self.timing.get("arms") or {}).get(arm.arm)
               or {}).get("vacuum") or {}).get(event))
        return float(e["med"]) if e else SIM_DEFAULT_VALVE_S

    def timing_pick(self, arm: ArmLoop) -> list:
        """视觉吸取运动段的 [(phase, 实拍中位秒)]: 实拍出现最多的序列;
        没样本 → 默认 检测/上方/下压 三段。"""
        p = ((self.timing.get("arms") or {}).get(arm.arm) or {}).get("pick")
        if p:
            return list(zip(p["phases"], p["med"]))
        return [(ph, d) for ph, d in flow_runlog.SIM_DEFAULT_PICK]

    def timing_obs(self, arm: ArmLoop) -> float:
        """启动PBVS 回观察位的占位耗时。"""
        o = ((self.timing.get("arms") or {}).get(arm.arm) or {}).get("obs")
        return float(o["med"]) if o else SIM_DEFAULT_OBS_S

    def _timing_summary(self) -> dict:
        """start 事件里的节拍来源摘要(翻日志时知道占位时长从哪来)。"""
        t = self.timing or {}
        return {"brief": flow_runlog.timing_brief(t), "ok": t.get("ok"),
                "fallback": t.get("fallback"), "names": t.get("names"),
                "speeds": t.get("speeds")}

    def _sleep_abort(self, s: float):
        t0 = time.time()
        while time.time() - t0 < s:
            if self.abort_event.is_set():
                raise _Abort()
            time.sleep(0.1)

    # ------------------------------------------------------------ 状态
    def note(self, msg: str):
        self.log.append(f"[{time.strftime('%H:%M:%S')}] {msg}")
        self.runlog.line(f"[flow] {msg}")

    @property
    def running(self) -> bool:
        return self._running and any(t.is_alive() for t in self._threads)

    def status(self) -> dict:
        if not self.arms:
            return {"running": False, "gate_mode": None}
        return {
            "running": self.running,
            "failed": self._failed,
            "intervention": self.intervention,
            # 正在等人工处理(某袋直线规划不出/没有可吸目标/裁剪机构故障…,
            # 流水线挂起): holds=全部(每臂至多一条);manual_check=最早的一条
            # (旧字段,旧页面在读);None/[]=没在等
            "holds": self.hold_status(),
            "manual_check": self.manual_check_hold(),
            # 因裁剪机构故障挂起时为 True: 网页裁剪手动面板此时放行(人工复位用)
            "cutter_manual": self.cutter_manual_ok(),
            # 本次运行已跳过的袋(人工确认过不可达),启动时清空
            "pick_deferred": [{"label": d.get("label"), "reason": d.get("reason"),
                               "p_base_mm": [round(v * 1000.0, 1)
                                             for v in d["p_base"]]}
                              for d in self.pick_deferred],
            "gate_mode": self.cfg.get("gate", {}).get("mode"),
            "step_mode": self.step_mode,
            "waiting_step": dict(self._step_label) or None,
            "fixture": self.handoff.fixture,
            "center_owner": self.handoff.center_owner,
            "cutter": ({"url": self.cutter.url, "sim": self.cutter.sim}
                       if self.cutter is not None else None),
            # 裁剪机构测试在跑: 网页徽章给臂相位加"(臂占位)"后缀
            "arm_sim": self.arm_sim,
            "valve_real": self.valve_real,
            "rounds": self._rounds_brief(),
            "arms": {a: self.arms[a].status() for a in self.arms},
            "log": list(self.log)[-30:],
        }


# ===========================================================================
# 示教端点用的独立操作(app.py 调用,不依赖流水线在跑)
# ===========================================================================
def record_align_ref(robot: TianlianRobot, cameras: FlowCameras,
                     finder: MarkerFinder, arm: str, which: str) -> dict:
    """把当前臂位姿下看到的码位置记为该站对准参考(臂必须已在对准观察位)。"""
    import cv2
    cfg = flow_store.load_config()
    slot = cfg["arms"].get(arm, {}).get(which)
    if slot is None:
        raise ValueError(f"{arm} 没有 {which} 对准槽位")
    T_x = flow_store.load_handeye_T(arm)            # 右臂未标定在这里抛
    ep = (robot.get_end_poses().get(arm)) or {}
    pos, quat = ep.get("position"), ep.get("orientation")
    if not pos or not quat:
        raise RobotError("末端位姿读取失败(臂未上电?)")
    role = cfg["arms"][arm].get("cam_role",
                                "left" if arm == "armleft" else "right")
    sess = cameras.get(role)
    m = measure_marker_base(sess, finder, slot["marker"],
                            slot["marker_size_mm"] / 1000.0,
                            T_from(pos, quat), T_x,
                            frames=int(cfg["gate"]["frames"]))
    # 参考截图(带角点)供 UI 核对码是否拍全/拍正
    try:
        import base64
        frame = sess.grab_color(timeout_s=4.0)
        found = finder.find(frame["color"], slot["marker"])
        if found:
            pts = np.array(found["corners"], np.int32)
            cv2.polylines(frame["color"], [pts], True, (0, 255, 0), 2)
            cv2.circle(frame["color"],
                       (int(found["center"][0]), int(found["center"][1])),
                       4, (0, 0, 255), -1)
        ok, buf = cv2.imencode(".jpg", frame["color"],
                               [cv2.IMWRITE_JPEG_QUALITY, 70])
        snap = ("data:image/jpeg;base64,"
                + base64.b64encode(buf).decode()) if ok else None
    except Exception:                                # noqa: BLE001
        snap = None
    q = robot.get_joint_angles().get(arm) or []
    ref = {"p_base": m["p_base"], "key": m["key"], "z_cam_mm": m["z_cam_mm"],
           "p_cam": m["p_cam"],           # 相机系原始观感(PBVS 基准)
           "yaw_cam_deg": m.get("yaw_cam_deg"),    # 画面角基准(旋转修正)
           "yaw_base_deg": m.get("yaw_base_deg"),  # 基座系码角(信息展示)
           "R_marker_base": m.get("R_marker_base"),  # 码姿态矩阵(刚体传播)
           "spread_mm": m.get("spread_mm"),
           "marker": slot["marker"], "marker_size_mm": slot["marker_size_mm"],
           "cam_role": role, "joints_deg": [round(float(v), 3) for v in q],
           "end_pose": {"position": [float(v) for v in pos],
                        "orientation": [float(v) for v in quat]},
           "snapshot": snap,
           "created": time.strftime("%Y-%m-%d %H:%M:%S")}
    flow_store.save_align_ref(arm, which, ref)
    return {"ok": True, "arm": arm, "which": which, "ref":
            {k: v for k, v in ref.items() if k != "snapshot"},
            "snapshot": snap,
            "hint": "参考已记录。改 A1/B1/B3 路点不影响参考(参考是码在"
                    "基座系的位置,与臂姿无关);挪码/换码必须重记。"}


def test_align_gate(robot: TianlianRobot, cameras: FlowCameras,
                    finder: MarkerFinder, arm: str, which: str) -> dict:
    """在当前位姿跑一遍闸门测量(不修正、不动臂),验证手眼/码/容差配置。"""
    cfg = flow_store.load_config()
    slot = cfg["arms"][arm].get(which) or {}
    ref = slot.get("ref")
    if not ref:
        raise ValueError("先记录对准参考")
    T_x = flow_store.load_handeye_T(arm)
    ep = (robot.get_end_poses().get(arm)) or {}
    pos, quat = ep.get("position"), ep.get("orientation")
    if not pos or not quat:
        raise RobotError("末端位姿读取失败")
    sess = cameras.get(cfg["arms"][arm].get(
        "cam_role", "left" if arm == "armleft" else "right"))
    m = measure_marker_base(sess, finder, slot["marker"],
                            slot["marker_size_mm"] / 1000.0,
                            T_from(pos, quat), T_x,
                            frames=int(cfg["gate"]["frames"]))
    d = (np.array(m["p_base"]) - np.array(ref["p_base"])) * 1000.0
    g = cfg["gate"]
    dyaw_cam = dyaw_base = None
    if ref.get("yaw_cam_deg") is not None \
            and m.get("yaw_cam_deg") is not None:
        dyaw_cam = round(_wrap180(m["yaw_cam_deg"] - ref["yaw_cam_deg"]), 2)
        # 码 x 轴≈基座 Z 轴时 θ基座 是噪声(_yaw_base_ok) → 不报
        dyaw_base = (round(_wrap180(m["yaw_base_deg"]
                                    - ref["yaw_base_deg"]), 2)
                     if _yaw_base_ok(m.get("R_marker_base"))
                     and ref.get("yaw_base_deg") is not None
                     and m.get("yaw_base_deg") is not None else None)
    tol_yaw = float(g.get("tol_yaw_deg", 1.0))
    yaw_ok = dyaw_cam is None or abs(dyaw_cam) <= tol_yaw
    # ΔR 预览: 传播会跟转多少/绕什么轴(参考未存 R 矩阵时 None)
    drot_deg = drot_axis = None
    if m.get("R_marker_base") is not None and ref.get("R_marker_base"):
        dR = np.array(m["R_marker_base"], float) \
            @ np.array(ref["R_marker_base"], float).T
        drot_deg, drot_axis = _rot_angle_axis(dR)
        drot_deg = round(drot_deg, 2)
        drot_axis = np.round(drot_axis, 2).tolist()
    max_rot = float(g.get("max_corr_deg", 10.0))
    rot_prop = bool(g.get("rot_propagate", True))   # 关着=码姿态不参与判定/传播
    # 与 align_gate 同口径: 忽略 y 只认 x/z;旋转只留 rot_axis 指定轴的分量
    ign_y = g.get("mode") == "startup" and bool(g.get("ignore_y"))
    d_eff = np.array([d[0], 0.0, d[2]]) if ign_y else d
    ax_only = str(g.get("rot_axis") or "any").lower()
    ang_u = None                                  # 实际会传播的转角(°)
    if drot_deg is not None and rot_prop:
        _, ang_u, ax_u = _restrict_rot_axis(
            np.array(m["R_marker_base"], float)
            @ np.array(ref["R_marker_base"], float).T, ax_only)
        ang_u = round(float(ang_u), 2)
        ax_u = [round(float(v), 2) for v in ax_u]
    else:
        ax_u = None
    verdict = ("PASS(T1 免修)" if np.hypot(d_eff[0], d_eff[1]) <= g["tol_xy_mm"]
               and abs(d_eff[2]) <= g["tol_z_mm"] and yaw_ok else
               "NEED-FIX(会触发 T2 修正)" if max(abs(d_eff[0]), abs(d_eff[1]),
                                                  abs(d_eff[2])) <=
               g["max_corr_mm"] and (dyaw_cam is None
                                     or abs(dyaw_cam) <= max_rot)
               and (ang_u is None or ang_u <= max_rot)
               else "REFUSE(超修正上限,停线)")
    if ign_y:
        verdict += f";实测 y {d[1]:+.1f}mm 已忽略(只校 x/z)"
    if drot_deg is not None and drot_deg > float(g.get("rot_min_deg", 0.5)):
        if ang_u is None:
            verdict += (f";码姿态读数 {drot_deg:.1f}°绕{drot_axis}"
                        "(只作参考: 『定标连带码旋转』未勾选,不传播)")
        elif ax_only in ("x", "y", "z"):
            verdict += (f";只留绕基座 {ax_only.upper()} 的分量: {ang_u:+.1f}°"
                        f"(原始读数 {drot_deg:.1f}°绕{drot_axis};≥ 旋转死区 "
                        f"{float(g.get('rot_min_deg', 0.5)):g}° 才传播)")
        else:
            verdict += (f";码转{drot_deg:.1f}°绕{drot_axis}"
                        "(startup 传播将按此轴跟转)")
    return {"ok": True, "arm": arm, "which": which,
            "measured_p_base": m["p_base"], "ref_p_base": ref["p_base"],
            "delta_mm": [round(float(v), 2) for v in d],
            "dyaw_cam_deg": dyaw_cam, "dyaw_base_deg": dyaw_base,
            "drot_deg": drot_deg, "drot_axis": drot_axis,
            "drot_used_deg": ang_u, "rot_axis": ax_only,
            "ignore_y": ign_y,
            "key": m["key"], "ref_key": ref.get("key"),
            "z_cam_mm": m["z_cam_mm"], "verdict": verdict,
            "spread_mm": m.get("spread_mm"),
            "parallax_mm": ([round(float(v), 2) for v in
                             (np.array(m["p_cam"]) -
                              np.array(ref["p_cam"])) * 1000.0]
                            if ref.get("p_cam") else None)}


def goto_align_ref(robot: TianlianRobot, cameras: FlowCameras,
                   finder: MarkerFinder, arm: str, which: str) -> dict:
    """先回到记录参考时的观察位(ref.joints_deg 关节回放),稳定后再测 Δ。

    『测试』是在**当前位姿**测,臂被移开观察位后码不在视野属正常;
    这个入口把臂送回去再测 —— 网页『回观察位并测』按钮,动臂。
    移动与 ArmLoop._traj 同款:关节轨迹 + 段后验证 + 超差补走一次。"""
    cfg = flow_store.load_config()
    slot = cfg["arms"].get(arm, {}).get(which) or {}
    ref = slot.get("ref")
    if not ref:
        raise ValueError("先记录对准参考")
    joints = ref.get("joints_deg") or []
    if not joints:
        raise ValueError("参考里没存观察位关节(旧版参考?)重新记录一次")
    mv = cfg["move"]
    speed = speed_store.get_speed(arm)
    tol = float(mv["joint_tol_deg"])
    target = [float(v) for v in joints]
    for attempt in range(2):
        send = [target]
        if attempt:          # 补走从当前位重发,避免相同目标被服务器当重复吞掉
            cur0 = robot.get_joint_angles().get(arm) or []
            if len(cur0) == len(target):
                send = [cur0, target]
        robot.move_robotarm_traj(arm, send, 1, mv["move_timeout_s"], speed)
        time.sleep(0.3)                       # 收敛中,稍等复读
        cur = robot.get_joint_angles().get(arm) or []
        if len(cur) == len(target) and \
                max(abs(a - b) for a, b in zip(cur, target)) <= tol:
            break
        if attempt:
            raise RobotError(f"回观察位到位验证失败(关节差 > {tol}°,补走后"
                             "仍超差) —— 臂停在当前位,请人工检查")
    time.sleep(float(cfg["gate"]["settle_s"]))          # 稳定后再测
    out = test_align_gate(robot, cameras, finder, arm, which)
    out.update({"moved_to_ref": True, "speed_pct": speed})
    return out


class _GateProbeRunner:
    """一次性闸门壳的 runner 适配器(⚡回观察位并修正用)。

    复用 FlowRunner 的资源(cfg/相机/识别器/日志),但 abort_event 用
    自己的全新事件 —— 非运行期的单步验证没有"停线"语义,更不能吃上一轮
    流水线失败/⛔软停残留下来的 abort 标志(那玩意只在下次 start 才清,
    共享 runner 会让壳一进 check_abort 就抛 _Abort,API 还接不住 → 500)。"""

    def __init__(self, runner: "FlowRunner"):
        # cfg 走现盘重读(POST 改开关/码参数立即生效),不吃流水线启动时
        # 缓存的旧配置 —— 单步验证就该反映当前文件状态
        self.cfg = flow_store.load_config()
        self.cameras = runner.cameras
        self.finder = runner.finder
        self.runlog = runner.runlog
        self.abort_event = threading.Event()

    def _sleep_abort(self, s: float):
        t0 = time.time()
        while time.time() - t0 < s:
            time.sleep(0.1)

    def _step_gate(self, arm):
        pass


def fix_align_gate(robot: TianlianRobot, runner: "FlowRunner",
                   arm: str, which: str) -> dict:
    """单步验证 PBVS(网页『⚡回观察位并修正』): 回观察位 → **真跑闸门**。

    与流水线里的闸门同一条代码路径:一次性 ArmLoop 壳复用 align_gate
    (T1 免修 / T2 修正 / 视差复判 / 低分辨率放行全一致),修完臂停在
    **修正后的位置**不回示教点 —— 停在哪、残余多少,就是 PBVS 单步答卷。
    安全边界不变:修正仍受 max_corr 上限,超限照样拒绝(动码请重记参考);
    Δ锚留在这只壳里,不传导进任何后续动作。"""
    if which == "align2" and arm != "armright":
        raise ValueError("align2(料仓)只有右臂有")
    cfg = flow_store.load_config()
    if not (cfg["arms"].get(arm, {}).get(which) or {}).get("enabled", True):
        raise ValueError("该站 PBVS 对准已停用(流水线页『启用 PBVS 对准』"
                         "开关)—— 启用后再单步验证")
    out = goto_align_ref(robot, runner.cameras, runner.finder, arm, which)
    loop = ArmLoop.__new__(ArmLoop)          # 一次性壳,只为复用 align_gate
    loop.runner = _GateProbeRunner(runner)   # 独立 abort,不吃残留软停
    loop.robot = robot
    loop.arm, loop.side = arm, "left" if arm == "armleft" else "right"
    loop.log, loop.phase, loop.phase_times = [], None, {}
    loop._phase_t0 = time.monotonic()
    loop.cycles, loop._cycle_gates = 0, []
    loop._cycle_t0, loop._cycle_phases = None, []
    loop._gate_offset = loop._taught_end_pos = None
    loop._startup_meas_d = None
    loop._startup_meas_dtheta = None
    loop._startup_meas_dR = None
    loop._startup_meas_daxis = None
    loop._startup_rot_warned = False
    loop._startup_meas_marker = None
    loop.say = lambda m: loop.log.append(m)
    g = loop.align_gate(which)
    return {**out, "gate": g, "log": loop.log}
