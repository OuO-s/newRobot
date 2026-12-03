"""到点减速(nav_with_slowdown)离线回归:假底盘对象,不起 webapp/不连真机。

安全底线:只要压过速,任何出口(到位/未到点/超时/停止/底盘报错)都必须把
base.max_moving_speed 恢复成原值;没进入减速距离则不应写过速度。
"""
import asyncio
import math
import sys
import time
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

import app  # noqa: E402


class Err(Exception):
    pass


app.SlamtecError = Err            # app 内 except SlamtecError 走假异常


class FakeChassis:
    """沿 x 轴从 0 走向 target_x;path_t 给出"距开始多久到达"。"""

    def __init__(self, target_x, path_t, status_after_done=5, fail_on_set=None):
        self.x, self.target = 0.0, target_x
        self.t0 = time.time()
        self.path_t = path_t
        self.speed = 1.2
        self.sets = []                     # [(t, value)]
        self.cancelled = 0
        self.status_after_done = status_after_done
        self.fail_on_set = fail_on_set
        self.end_x = target_x

    def _t(self):
        return time.time() - self.t0

    def get_system_parameter(self, _p):
        return str(self.speed)

    def set_system_parameter(self, _p, v):
        self.sets.append((round(self._t(), 2), float(v)))
        if self.fail_on_set is not None and float(v) == self.fail_on_set:
            raise Err("boom")
        self.speed = float(v)

    def get_pose(self):
        if self._t() >= self.path_t:
            return {"x": self.end_x, "y": 0.0}
        return {"x": min(self.target * self._t() / self.path_t, self.target), "y": 0.0}

    def get_action(self, _aid):
        return {"state": {"status": self.status_after_done if self._t() >= self.path_t else 1}}

    def cancel_action(self):
        self.cancelled += 1


async def run(ch, target_x, slow_dist=0.5, slow_speed=0.2, st=None):
    app.STATE.chassis_obj = ch
    async with app.SLOWDOWN_LOCK:
        return await app.nav_with_slowdown(1, (target_x, 0.0), slow_dist, slow_speed, st)


def check(name, ok, cond, extra=""):
    print(f"[{'PASS' if cond else 'FAIL'}] {name} {extra}")
    return cond


async def main():
    good = True

    # 1) 正常到位:进入减速距离后压速一次,结束恢复原值
    ch = FakeChassis(3.0, path_t=0.6)
    ok, reason = await run(ch, 3.0)
    good &= check("到位→压速并恢复", ok, ok and ch.speed == 1.2 and len(ch.sets) == 2
                  and ch.sets[0][1] == 0.2 and ch.sets[1][1] == 1.2 and ch.cancelled == 0,
                  f"ok={ok} reason={reason!r} sets={ch.sets} speed={ch.speed}")

    # 2) 报 done 但没到点(差 >0.15m):判失败,仍恢复
    ch = FakeChassis(3.0, path_t=0.4); ch.end_x = 2.6
    ok, reason = await run(ch, 3.0)
    good &= check("报done未到点→失败+恢复", True, (not ok) and "未到点" in reason and ch.speed == 1.2,
                  f"ok={ok} reason={reason!r} speed={ch.speed}")

    # 3) 超时:取消动作 + 恢复
    ch = FakeChassis(3.0, path_t=99)
    ok, reason = await run(ch, 3.0, st={"leg_timeout_s": 0.3})
    good &= check("超时→取消+恢复", True, (not ok) and reason == "超时" and ch.cancelled == 1
                  and ch.speed == 1.2, f"ok={ok} reason={reason!r} speed={ch.speed}")

    # 4) 巡逻停止(stop 置位):取消动作 + 恢复
    ch = FakeChassis(3.0, path_t=99)
    ok, reason = await run(ch, 3.0, st={"stop": True})
    good &= check("停止→取消+恢复", True, (not ok) and reason == "停止" and ch.cancelled == 1,
                  f"ok={ok} reason={reason!r}")

    # 5) 没进减速距离就结束:不写速度
    ch = FakeChassis(3.0, path_t=0.0); ch.end_x = 3.0
    ok, _ = await run(ch, 3.0)
    good &= check("已在点上→不写速度", ok, ok and ch.sets == [], f"sets={ch.sets}")

    # 6) 压速写入本身报错:立即报失败(不静默全速冲过去),状态清空
    #    目标设在 0.4m 外 → 首轮即进入减速圈,写入 0.2 抛错
    ch = FakeChassis(0.4, path_t=99, fail_on_set=0.2)
    t = time.time()
    ok, reason = await run(ch, 0.4, st={"leg_timeout_s": 5})
    fast = time.time() - t < 1.0          # 必须立刻失败,而不是拖到超时
    good &= check("压速写入报错→立即失败+状态清空", True, (not ok) and "失败" in reason
                  and not app.SLOWDOWN_ACTIVE and fast,
                  f"ok={ok} reason={reason!r} 用时{time.time()-t:.2f}s")

    # 7) 结束后 SLOWDOWN_ACTIVE 已清空(后续"设置速度"不再被拒)
    good &= check("结束清空压速状态", True, not app.SLOWDOWN_ACTIVE)

    # 8) 上一次失败后再调用互不串扰(锁已释放、压速标志从零开始)
    ch = FakeChassis(3.0, path_t=1.5)      # 2 m/s 行驶,末段 0.5m 有足够时间压速
    ok, reason = await run(ch, 3.0)
    good &= check("失败后再调用独立", ok, ok and ch.speed == 1.2 and len(ch.sets) == 2,
                  f"ok={ok} reason={reason!r} sets={ch.sets} speed={ch.speed}")

    print("\n全部通过" if good else "\n有失败")
    return 0 if good else 1


if __name__ == "__main__":
    raise SystemExit(asyncio.run(main()))
