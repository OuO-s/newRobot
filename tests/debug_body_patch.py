#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""后端增量补丁(点位调试 第 2 版,2026-12-22 下午): 底盘/升降/腰的运动入口接上点位调试。

起因(12-22 13:09 真机): 调试会话被"底盘位置变了"误杀 —— 底盘地图位姿是激光定位的
估计量,整机静止时它也会自己修正(事后比对: 12:56 调试定标与 13:10 流水线定标测到的
Δ 只差 0.5mm, 整机根本没动)。原判据(位姿变化 >1cm 即失效)不能用。改成:
  - 经本网页动底盘/升降/腰 -> 调试动作正在走就拒(409); 空闲的调试会话当场作废,
    并把原因留给页面提示(确定性判据, 不靠位姿估计);
  - 地图位姿只留 5cm / 3° 的粗兜底(改在 flow_debug.py 的 BODY_TOL)。
用法: /usr/bin/python3 tests/debug_body_patch.py [web 根目录](缺省=本文件所在仓库)
要求 app.py 已打过 tests/debug_backend_patch.py;每处锚点断言命中次数,
打过一次再打会拒绝;全部在内存里改完才写盘。"""
import sys
from pathlib import Path

ROOT = Path(sys.argv[1]) if len(sys.argv) > 1 else Path(__file__).resolve().parent.parent
P = ROOT / "app.py"
s = P.read_text(encoding="utf-8")
assert "_dbg_body_moved" not in s, "app.py 已经打过这个补丁"


def rep(old: str, new: str) -> None:
    global s
    assert s.count(old) == 1, f"锚点命中 {s.count(old)} 次(应 1): {old[:60]!r}"
    s = s.replace(old, new)


# 帮手: 紧跟在 _dbg_chassis_idle 后面
rep('''    if cur:
        raise _err("底盘有动作正在进行,先取消(点位调试要求整机静止)", 409)
''', '''    if cur:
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
''')

# 升降 / 腰
rep('''async def lift_move(body: LiftMoveBody):
    _tour_guard()
''', '''async def lift_move(body: LiftMoveBody):
    _tour_guard()
    _dbg_body_moved("升降移动")
''')
rep('''async def lift_velocity(body: LiftVelocityBody):
    _tour_guard()
''', '''async def lift_velocity(body: LiftVelocityBody):
    _tour_guard()
    _dbg_body_moved("升降移动")
''')
rep('''async def lift_homing():
    _tour_guard()
''', '''async def lift_homing():
    _tour_guard()
    _dbg_body_moved("升降回零")
''')
rep('''async def waist_move(body: WaistBody):
    _tour_guard()
''', '''async def waist_move(body: WaistBody):
    _tour_guard()
    _dbg_body_moved("腰关节转动")
''')

# 底盘
for head, what in (
        ("async def chassis_move_to(body: ChassisMoveToBody):\n"
         "    _tour_guard_chassis()\n", "底盘移动"),
        ("async def chassis_joystick(body: ChassisJoystickBody):\n"
         "    _tour_guard_chassis()\n", "底盘移动"),
        ("async def chassis_rotate_to(body: ChassisRotateBody):\n"
         "    _tour_guard_chassis()\n", "底盘转动"),
        ("async def chassis_go_home(body: ChassisGoHomeBody):\n"
         "    _tour_guard_chassis()\n", "底盘回桩")):
    rep(head, head + f'    _dbg_body_moved("{what}")\n')
rep('''    _tour_guard_chassis()
    if not STATE.chassis_obj:
        raise _err("底盘未连接", 409)
    # 巡逻在跑时不能重定位''', '''    _tour_guard_chassis()
    _dbg_body_moved("底盘重定位")
    if not STATE.chassis_obj:
        raise _err("底盘未连接", 409)
    # 巡逻在跑时不能重定位''')
rep('''    _tour_guard_active()                  # 协作占着底盘
''', '''    _tour_guard_active()                  # 协作占着底盘
    _dbg_body_moved("巡逻启动")
''')
rep('''        return _TOUR.start(stations, settings,
''', '''        flow_debug.exit_all("底盘流水线协作启动")   # 要在站间行驶: 调试锁存的 Δ 作废
        return _TOUR.start(stations, settings,
''')

P.write_text(s, encoding="utf-8")
print(f"written: {P}(+{s.count('_dbg_body_moved(') - 1} 处运动入口 + 1 个帮手)")
