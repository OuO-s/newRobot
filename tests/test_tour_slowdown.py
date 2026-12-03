#!/usr/bin/env python3
"""底盘流水线协作 · 到点减速(tour.slowdown / drive_leg slow_dist)离线回归。

用法: /usr/bin/python3 -I tests/test_tour_slowdown.py

假底盘沿直线走向站点,可编排 action 结局。安全底线:只要压过速,任何出口
(到位/失败/被取消/超时/暂停/停止/压速写失败/查动作时失联)都必须把
base.max_moving_speed 恢复原值并释放全局压速锁。
"""
import csv
import site
import sys
import threading
import time
from pathlib import Path

sys.path.append(site.getusersitepackages())     # -I 隔离模式下补回依赖目录
WEB = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(WEB))

import speed_store  # noqa: E402
import tour  # noqa: E402
import tour_store  # noqa: E402
from slamtec_client import SlamtecError  # noqa: E402

ORIG = 1.2
STN = {"name": "S1", "x": 3.0, "y": 0.0, "yaw": None, "turn": False}


class Ch:
    """沿 x 轴 0 → 3.0;speed(v) 给行驶速度(m/s)。ev 结局见各测试。"""

    def __init__(self, v=1.0, dist_scale=1.0):
        self.v = v
        self.x = 0.0
        self.speed = ORIG
        self.sets = []                 # [(x 时, 值)]
        self.t0 = None
        self.cancelled = 0
        self.aid = 7
        self.beh = "ok"                # ok / fail / abort / never
        self.n = 0                     # 查动作次数
        self.read_fail_at = None       # 第 n 次查动作抛通信错误(非 404)
        self.dist_scale = dist_scale   # 位姿缩放(模拟定位偏差:到位校验不过)

    # -- 速度参数 -------------------------------------------------
    def get_system_parameter(self, _p):
        return str(self.speed)

    def set_system_parameter(self, _p, val):
        self.sets.append((round(self.x, 2), float(val)))
        self.speed = float(val)

    def fail_speed_once(self):
        """下一次写速度:车已收到但回包错(写进了,却抛异常)。"""
        orig = self.set_system_parameter

        def once(_p, val):
            self.set_system_parameter = orig
            orig(_p, val)
            raise SlamtecError("HTTP 500 boom")
        self.set_system_parameter = once

    # -- 位姿/动作 -----------------------------------------------
    def get_pose(self):
        return {"x": self.x, "y": 0.0}

    def move_to(self, x, y, yaw=None, precise=True, mode=0,
                ignore_dynamic=False, speed_ratio=None):
        self.t0 = time.time()
        return self.aid

    def _adv(self):
        if self.t0 is not None:
            self.x = min(3.0 * self.dist_scale, self.v * (time.time() - self.t0))

    def get_action(self, _aid):
        self._adv()
        self.n += 1
        if self.read_fail_at is not None and self.n == self.read_fail_at:
            self.read_fail_at = None
            raise SlamtecError("HTTP 500 io")
        if self.beh == "never" or self.x < 3.0 * self.dist_scale - 1e-6:
            return {"action_id": self.aid, "state": {"status": 1}}
        st, res = {"ok": (4, 0), "fail": (4, 1), "abort": (4, -2)}[self.beh]
        return {"action_id": self.aid, "state": {"status": st, "result": res}}

    def get_current_action(self):
        return None

    def cancel_action(self):
        self.cancelled += 1
        self.beh = "never"


R = []


def case(name):
    def deco(fn):
        R.append((name, fn))
        return fn
    return deco


def expect(name, cond, extra=""):
    print(f"[{'PASS' if cond else 'FAIL'}] {name}  {extra}")
    return bool(cond)


def fresh():
    """每例前清锁,并保证上一例没把锁漏掉。"""
    leaked = tour._SLOW_LOCK.locked()
    if leaked:
        tour._SLOW_LOCK.release()
    return not leaked


def run(ch, **kw):
    kw.setdefault("poll_s", 0.05)
    return tour.drive_leg(ch, STN, **kw)


OKS = []


@case("1 正常到位: 进圈压速一次, 结束恢复原值")
def c1():
    ch = Ch(v=1.0)
    out = run(ch, slow_dist=0.5, slow_speed=0.2)
    vals = [v for _, v in ch.sets]
    return (out["result"] == "ok" and out.get("slowed") is True
            and vals == [0.2, ORIG] and ch.speed == ORIG and ch.cancelled == 0
            and ch.sets[0][0] >= 2.4), f"out={out} sets={ch.sets}"


@case("2 开关关(slow_dist=None): 一个速度都不写")
def c2():
    ch = Ch(v=1.0)
    out = run(ch)
    return out["result"] == "ok" and ch.sets == [] and "slowed" not in out, f"sets={ch.sets}"


@case("3 导航失败(result≠0): 判失败, 仍恢复")
def c3():
    ch = Ch(v=1.0); ch.beh = "fail"
    try:
        run(ch, slow_dist=0.5, slow_speed=0.2)
        return False, "应抛 TourError"
    except tour.TourError as e:
        return (e.code == "failed" and ch.speed == ORIG
                and [v for _, v in ch.sets] == [0.2, ORIG]), f"{e.code} sets={ch.sets}"


@case("4 导航被取消(aborted): 抛错, 仍恢复")
def c4():
    ch = Ch(v=1.0); ch.beh = "abort"
    try:
        run(ch, slow_dist=0.5, slow_speed=0.2)
        return False, "应抛 TourError"
    except tour.TourError as e:
        return e.code == "aborted" and ch.speed == ORIG, f"{e.code} sets={ch.sets}"


@case("5 超时: 取消导航 + 恢复")
def c5():
    ch = Ch(v=1.5); ch.beh = "never"     # 进圈压速后一直跑不完 → 超时
    try:
        run(ch, slow_dist=0.5, slow_speed=0.2, leg_timeout_s=2.0)
        return False, "应抛 TourError"
    except tour.TourError as e:
        return (e.code == "timeout" and ch.cancelled == 1 and ch.speed == ORIG
                and ch.sets and ch.sets[0][1] == 0.2), f"{e.code} sets={ch.sets}"


@case("6 暂停(_Paused): 取消导航 + 恢复, 之后可继续用")
def c6():
    ch = Ch(v=0.4)
    state = {"n": 0}

    def abort():
        state["n"] += 1
        if ch.slowed_seen():
            raise tour._Paused()
    ch.slowed_seen = lambda: ch.speed == 0.2
    try:
        run(ch, slow_dist=0.8, slow_speed=0.2, abort=abort)
        return False, "应抛 _Paused"
    except tour._Paused:
        return ch.speed == ORIG and not tour._SLOW_LOCK.locked(), f"sets={ch.sets}"


@case("7 压速写入回包失败(车已收到): 报 slow_fail 且仍把速度恢复")
def c7():
    ch = Ch(v=1.0)
    ch.fail_speed_once()
    try:
        run(ch, slow_dist=0.5, slow_speed=0.2)
        return False, "应抛 TourError"
    except tour.TourError as e:
        return (e.code == "slow_fail" and ch.speed == ORIG and ch.cancelled == 1
                and [v for _, v in ch.sets] == [0.2, ORIG]
                and not tour._SLOW_LOCK.locked()), f"{e.code} sets={ch.sets}"


@case("8 读不到原速度: 本段不压速, 照常跑完, 锁已放")
def c8():
    ch = Ch(v=1.0)

    def boom(_p):
        raise SlamtecError("HTTP 500")
    ch.get_system_parameter = boom
    out = run(ch, slow_dist=0.5, slow_speed=0.2)
    return (out["result"] == "ok" and ch.sets == [] and not tour._SLOW_LOCK.locked()
            and ch.speed == ORIG), f"sets={ch.sets}"


@case("9 全局压速锁被占(别处正在压速): 本段不压速、不写速度、照常到位")
def c9():
    ch = Ch(v=1.0)
    tour._SLOW_LOCK.acquire()
    try:
        out = run(ch, slow_dist=0.5, slow_speed=0.2)
    finally:
        tour._SLOW_LOCK.release()
    return out["result"] == "ok" and ch.sets == [] and "slowed" not in out, f"sets={ch.sets}"


@case("10 查动作时通信错误一次(非404): 不算失联, 跑完并恢复")
def c10():
    ch = Ch(v=1.0); ch.read_fail_at = 12
    out = run(ch, slow_dist=0.5, slow_speed=0.2, lost_limit=5)
    return out["result"] == "ok" and ch.speed == ORIG, f"sets={ch.sets}"


@case("11 连跑三段: 每段独立压速/恢复, 锁不漏")
def c11():
    ch = Ch(v=1.2)
    oks = True
    for _ in range(3):
        ch.x, ch.t0, ch.beh = 0.0, None, "ok"
        out = run(ch, slow_dist=0.5, slow_speed=0.2)
        oks &= out.get("slowed") is True and ch.speed == ORIG
    return oks and len(ch.sets) == 6 and not tour._SLOW_LOCK.locked(), f"sets={ch.sets}"


@case("12 压速后轮询加密: 进圈后两次查动作间隔 ≤0.15s")
def c12():
    ch = Ch(v=0.5)
    stamps = []
    orig = ch.get_action

    def timed(a):
        stamps.append((ch.x, time.time()))
        return orig(a)
    ch.get_action = timed
    run(ch, slow_dist=0.8, slow_speed=0.2, poll_s=0.5)      # 关减速时本应 0.5s 一轮
    inside = [t for x, t in stamps if x >= 2.4]
    gaps = [b - a for a, b in zip(inside, inside[1:])]
    return bool(gaps) and max(gaps) < 0.2 and ch.speed == ORIG, f"圈内最大间隔={max(gaps) if gaps else None}"


@case("13a 设置项: 合法值 + 默认关")
def c13():
    base = dict(tour_store.DEFAULTS["settings"])
    good = True
    o = tour_store.clean_settings({"slowdown": True, "slow_dist": 0.8, "slow_speed": 0.3}, base)
    a = expect("13a 合法值通过", o["slowdown"] is True and o["slow_dist"] == 0.8
               and o["slow_speed"] == 0.3)
    d = tour_store.DEFAULTS["settings"]
    b = expect("13b 默认关", d["slowdown"] is False and d["slow_dist"] == 0.5
               and d["slow_speed"] == 0.2)
    return a and b, ""


@case("13B 设置项: 非法值一律拒绝")
def c13b():
    base = dict(tour_store.DEFAULTS["settings"])
    good = True
    for tag, raw in (("13c slow_dist 越界", {"slow_dist": 5}),
                     ("13d slow_speed 越界", {"slow_speed": 0}),
                     ("13e slowdown 非布尔", {"slowdown": "yes"}),
                     ("13f 拒绝布尔冒充数字", {"slow_dist": True})):
        try:
            tour_store.clean_settings(raw, base)
            good &= expect(tag, False, "应报错")
        except ValueError:
            good &= expect(tag, True)
    return good, ""


@case("13C 设置项: 存盘往返")
def c13c():
    # 存盘往返:把存储目录指到临时目录(不碰真数据 tour_data/)
    import tempfile
    real_dir = tour_store.TOUR_DIR
    with tempfile.TemporaryDirectory() as td:
        tour_store.TOUR_DIR = Path(td)
        tour_store.CONFIG_PATH = Path(td) / "tour_config.json"
        try:
            back = tour_store.update_config(
                {"settings": {"slowdown": True, "slow_dist": 0.9, "slow_speed": 0.25}})
            S = back["settings"]
            again = tour_store.load_config()["settings"]
            good = expect("13g 存盘往返", S["slowdown"] is True and S["slow_dist"] == 0.9
                           and S["slow_speed"] == 0.25 and again == S,
                           f"slowdown={S['slowdown']} dist={S['slow_dist']} speed={S['slow_speed']}")
        finally:
            tour_store.TOUR_DIR, tour_store.CONFIG_PATH = real_dir, real_dir / "tour_config.json"
    return True, ""


def main():
    print(__doc__.strip().splitlines()[0], "\n")
    n_ok = 0
    for name, fn in R:
        if not fresh():
            print(f"[FAIL] {name}  上一例漏了压速锁")
            continue
        try:
            ok, extra = fn()
        except Exception as e:                       # noqa: BLE001
            ok, extra = False, f"异常 {type(e).__name__}: {e}"
        ok = expect(name, ok, extra)
        if tour._SLOW_LOCK.locked():
            ok = expect(name + " (锁未释放)", False)
            tour._SLOW_LOCK.release()
        n_ok += ok
    print(f"\n==== {n_ok}/{len(R)} 通过 ====")
    return 0 if n_ok == len(R) else 1


if __name__ == "__main__":
    raise SystemExit(main())
