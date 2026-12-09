#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""Jetson ws_control.py「推杆去程丢步 → 降速重推 → 仍不到报故障」离线回归(2026-12-09)。
假串口 + 假驱动器(按 Modbus-RTU 帧应答), 不碰真机。

假驱动器按真机(深圳新力川 OL57-R, 开环步进, 无编码器)的行为建模:
  - 位置寄存器(0x08/09) = **给定指令位置**(真机开环时就是这个, 不是实际位移);
    物理位置另算 phys;
  - stall 规则成立时(例如"高速且进了负载区"): 物理位置不走、指令位置照走到目标
    → 走完脉冲"自然停"但没到限位 = 真机上的丢步;
  - 物理位置到限位 → 强制停并锁住(限位停车=强制急停); 顶着自己这侧限位时触发 → 不启动;
    定位运动执行中收到新指令 → 回显但不动(手册: 忽略新指令);
  - 触发后 start_delay 秒才置"运行中"(真机触发后头几毫秒状态字 bit2 还没置位)。

用法(系统 3.10, 隔离模式):
  /usr/bin/python3 -I tests/test_ws_stall_retry.py <待测 ws_control.py> [旧版 ws_control.py]
带第二个参数时, 同一场景在旧版上再跑一遍, 只记录(INFO)旧行为作对照, 不判定。"""
import importlib.util
import site
import sys
import time

sys.path.append(site.getusersitepackages())     # -I 隔离模式下补回 pyserial/websockets 所在目录
import serial                                   # noqa: E402

PATH = sys.argv[1]
OLD = sys.argv[2] if len(sys.argv) > 2 else None
RESULTS = []


def report(name, ok, info=""):
    RESULTS.append((name, bool(ok)))
    print(f"[{'PASS' if ok else 'FAIL'}] {name}  {info}")


def load(path, name):
    spec = importlib.util.spec_from_file_location(name, path)
    m = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(m)
    return m


M = load(PATH, "ws_new")
OLD_M = load(OLD, "ws_old") if OLD else None

# ---------------------------------------------------------------- 假总线/假驱动器
PUSH_LO, PUSH_HI = 0, 48883          # 推杆: 0=左限位(剪切端), 48883=右限位(原位)
LIFT_LO, LIFT_HI = 0, 19500          # 升降: 0=最低, 19500=最高


def crc16(d):
    c = 0xFFFF
    for b in d:
        c ^= b
        for _ in range(8):
            c = (c >> 1) ^ 0xA001 if c & 1 else c >> 1
    return c


def mk(addr, body):
    c = crc16(bytes([addr]) + body)
    return bytes([addr]) + body + bytes([c & 0xFF, c >> 8])


class Sim:
    def __init__(self):
        self.drives, self.q, self.marks = {}, [], {}
        self.last = self.now = time.time()
        self.cancel = __import__("threading").Event()
        self.drop = None               # callable(frame)->bool 定向丢包(不应答)

    def mark(self, k, t):
        self.marks.setdefault(k, []).append(t)

    def pump(self):
        now = time.time()
        self.now = now
        dt, self.last = now - self.last, now
        for d in self.drives.values():
            d.step(dt, now)
        due = [x for x in self.q if x[0] <= now]
        self.q = [x for x in self.q if x[0] > now]
        for _, ser, data in due:
            ser.buf.extend(data)

    def on_frame(self, f, ser):
        self.pump()
        d = self.drives.get(f[0])
        if d is None or (self.drop and self.drop(f)):
            return
        r = d.handle(f)
        if r is not None:
            self.q.append((time.time() + 0.004, ser, r))


class Drive:
    """开环步进驱动器一站: cmd=指令位置(寄存器), phys=物理位置。"""

    def __init__(self, sim, addr, lo, hi):
        self.sim, self.addr, self.lo, self.hi = sim, addr, lo, hi
        self.cmd = self.phys = hi
        self.target = None
        self.moving = self.locked = False
        self.speed = 0
        self.start_delay = 0.0
        self.pending_start = None
        self.stall = None            # callable(phys, speed_rpm, sgn) -> True=丢步(物理不走)
        self.estops = 0
        self.triggers = []           # 每次(尝试)启动时记录 (速度寄存器, 触发时刻)
        self.starts = []             # 真正转起来的时刻

    @property
    def rate(self):                  # r/min → 脉冲/s(1000 脉冲/圈)
        return max(self.speed, 1) * 1000.0 / 60.0

    def di(self):
        return ((0x02 if self.phys >= self.hi - 1 else 0)
                | (0x04 if self.phys <= self.lo + 1 else 0))

    def status(self):
        return 0x01 | (0x04 if self.moving else 0)

    def reg(self, r):
        p = int(round(self.cmd))
        return {4: self.status(), 6: self.di(), 0x08: (p >> 16) & 0xFFFF,
                0x09: p & 0xFFFF, 0x36: self.speed}.get(r, 0)

    def _go(self):
        self.moving = True
        self.starts.append((self.sim.now, self.speed))

    def _start(self):
        self.triggers.append((self.speed, self.sim.now))
        if self.locked:
            return 0x04                                  # 异常应答: 拒绝执行
        toward = (self.target > self.cmd) - (self.target < self.cmd)
        if (toward == 0 or self.moving
                or (toward < 0 and self.phys <= self.lo)
                or (toward > 0 and self.phys >= self.hi)):
            return None                                  # 运动中/顶着自己这侧限位: 不启动
        if self.start_delay > 0:
            self.pending_start = self.sim.now + self.start_delay
        else:
            self._go()
        return None

    def write(self, r, v):
        if r == 0x4E:
            if v == 0x01:
                return self._start()
            if v in (0x20, 0x40):
                self.moving = False
                self.pending_start = None
                if v == 0x40:
                    self.locked = True
                    self.estops += 1
        elif r == 0x4F:
            if (v >> 8) == 0x03:                         # 清除当前告警(解除限位锁)
                self.locked = False
        elif r == 0x36:
            self.speed = v
        return None

    def handle(self, f):
        func = f[1]
        if func == 0x03:
            reg, qty = int.from_bytes(f[2:4], "big"), int.from_bytes(f[4:6], "big")
            data = b"".join((self.reg(reg + i) & 0xFFFF).to_bytes(2, "big")
                            for i in range(qty))
            return mk(f[0], bytes([0x03, 2 * qty]) + data)
        if func == 0x06:
            exc = self.write(int.from_bytes(f[2:4], "big"), int.from_bytes(f[4:6], "big"))
            return mk(f[0], bytes([func | 0x80, exc])) if exc is not None else f
        if func == 0x10 and int.from_bytes(f[2:4], "big") == 0x37:
            self.target = int(round(self.cmd)) + int.from_bytes(f[7:11], "big", signed=True)
            return mk(f[0], f[1:6])
        return None

    def step(self, dt, now):
        if self.pending_start is not None and now >= self.pending_start:
            self.pending_start = None
            if not self.moving:
                self._go()
        if not self.moving:
            return
        sgn = (self.target > self.cmd) - (self.target < self.cmd)
        m = self.rate * min(dt, abs(self.target - self.cmd) / self.rate)
        m_phys = 0 if (self.stall and self.stall(self.phys, self.speed, sgn)) else m
        dist = (self.phys - self.lo) if sgn < 0 else (self.hi - self.phys)
        if m_phys >= dist and dist > 0:                 # 物理到限位: 强制急停
            self.cmd += sgn * dist
            self.phys = self.lo if sgn < 0 else self.hi
            self.moving, self.locked = False, True
            self.sim.mark(f"{self.addr}:limit_{'lo' if sgn < 0 else 'hi'}", now)
            return
        self.cmd += sgn * m
        self.phys += sgn * m_phys
        if self.cmd == self.target:                     # 指令脉冲发完: 自然停
            self.moving = False
            self.sim.mark(f"{self.addr}:target", now)


class FakeSerial:
    def __init__(self, sim, timeout):
        self.sim, self.timeout, self.buf = sim, timeout, bytearray()

    def reset_input_buffer(self):
        self.sim.pump()
        self.buf.clear()

    def write(self, f):
        self.sim.on_frame(f, self)
        return len(f)

    def read(self, n):
        end = time.time() + self.timeout
        while len(self.buf) < n:
            self.sim.pump()
            left = end - time.time()
            if left <= 0:
                break
            time.sleep(min(0.001, left))
        self.sim.pump()
        out = bytes(self.buf[:n])
        del self.buf[:n]
        return out


def make(mod, cfg=None):
    sim = Sim()
    sim.drives[1] = Drive(sim, 1, PUSH_LO, PUSH_HI)      # 推杆
    sim.drives[2] = Drive(sim, 2, LIFT_LO, LIFT_HI)      # 升降
    if cfg:
        cfg(sim)
    serial.Serial = lambda port, baud, timeout=None: FakeSerial(sim, timeout)
    return sim, mod.Bus("fake")


def legs_of(out):
    return {l["leg"]: l["result"] for l in out["legs"]}


def leg_of(out, name):
    return next((l for l in out["legs"] if l["leg"] == name), {})


def ok_of(mod, out):
    return ("error" not in out) and all(l["result"] in mod.SAFE_END for l in out["legs"])


def zone_stall(above_rpm, hi=PUSH_HI - 15000, lo=15000):
    """负载区(离左限位 lo~hi 脉冲): 负向进入且转速高于 above_rpm 就丢步(物理不走)。"""
    return lambda phys, speed, sgn: sgn < 0 and speed > above_rpm and lo < phys <= hi


def cycle(mod, bus, sim, ld="down", speed=2400, **extra):
    return mod.job_cycle(bus, sim.cancel,
                         dict({"lift_dir": ld, "speed": speed, "lift_speed": 600}, **extra))


# ================================================================ 用例
def t_normal():
    """不改行为: 正常联动与改前完全一样(不重推、不写多余速度、升降只触发一次)。"""
    sim, bus = make(M)
    out = cycle(M, bus, sim)
    d1, d2 = sim.drives[1], sim.drives[2]
    report("T1 正常 cycle: 三腿照旧, 不重推",
           legs_of(out) == {"push_left": "limit_neg", "lift_down": "limit_neg",
                            "push_right": "limit_pos"} and ok_of(M, out)
           and "retried" not in out and leg_of(out, "push_left").get("pulses", 0) <= -48883,
           f"{legs_of(out)} pulses={leg_of(out, 'push_left').get('pulses')}")
    report("T1b 正常 cycle: 推杆只触发 2 次(去/回), 升降 1 次, 速度始终 2400",
           [s for s, _ in d1.triggers] == [2400, 2400] and len(d2.starts) == 1
           and d2.speed == 600 and d1.phys == PUSH_HI, str(d1.triggers))


def t_race():
    """触发后驱动器 80ms 才置"运行中"(真机头几毫秒的状态字竞态), 起点不在限位上。"""
    def cfg(sim):
        sim.drives[1].start_delay = sim.drives[2].start_delay = 0.08
        sim.drives[1].cmd = sim.drives[1].phys = 20000      # 推杆停在半路(上一轮被中止)
        sim.drives[2].cmd = sim.drives[2].phys = 10000      # 升降在中间点
    sim, bus = make(M, cfg)
    out = cycle(M, bus, sim)
    lv = leg_of(out, "lift_down")
    report("T2 竞态: 推杆/升降启动慢 80ms, 从非原位出发 → 都走到底, 不被误判成走完",
           legs_of(out) == {"push_left": "limit_neg", "lift_down": "limit_neg",
                            "push_right": "limit_pos"} and ok_of(M, out)
           and "retried" not in out, f"{legs_of(out)} retried={out.get('retried')}")
    report("T2b 竞态: 升降腿是真走完的(耗时远大于触发后的头 10ms)",
           lv.get("ms", 0) > 300 and sim.drives[2].phys == LIFT_LO,
           f"lift_down ms={lv.get('ms')} phys={int(sim.drives[2].phys)}")
    # 顶着自己那侧限位的结论照旧立刻下(不被 150ms 宽限拖慢): 升降已在最低, 联动降
    sim, bus = make(M, lambda s: (setattr(s.drives[2], "cmd", LIFT_LO),
                                  setattr(s.drives[2], "phys", LIFT_LO),
                                  setattr(s.drives[2], "start_delay", 0.08)))
    out = cycle(M, bus, sim)
    report("T2c 升降已在最低点(顶着自己这侧限位): 立刻判 limit_neg, 不等宽限",
           leg_of(out, "lift_down").get("result") == "limit_neg"
           and leg_of(out, "lift_down").get("ms", 99) < 60 and ok_of(M, out),
           f"{leg_of(out, 'lift_down')}")
    # 预检用的"回右限位": 已在原位时被限位挡住不动
    sim, bus = make(M, lambda s: setattr(s.drives[1], "start_delay", 0.08))
    out = M.job_push(bus, sim.cancel, {"mode": "right", "speed": 2400, "retry_speed": None})
    report("T2d push right(已在原位): 被右限位挡住不动, 立刻 limit_pos",
           legs_of(out) == {"right": "limit_pos"} and not sim.drives[1].starts,
           f"{legs_of(out)} starts={len(sim.drives[1].starts)}")


def t_retry_ok():
    """高速进负载区丢步 → 默认降到 50% 重推到位 → 联动照常走完。"""
    sim, bus = make(M, lambda s: setattr(s.drives[1], "stall", zone_stall(1800)))
    out = cycle(M, bus, sim)
    d1, d2 = sim.drives[1], sim.drives[2]
    rt = out.get("retried") or {}
    report("T3 丢步→降速重推到位: 联动照常完成, 去程腿记 limit_neg+retry=1",
           legs_of(out) == {"push_left": "limit_neg", "lift_down": "limit_neg",
                            "push_right": "limit_pos"} and ok_of(M, out)
           and leg_of(out, "push_left").get("retry") == 1 and rt.get("ok") is True,
           f"{legs_of(out)} retried={rt}")
    report("T3b 重推速度=原速×50%(1200), 回程前恢复 2400; 升降只动这一次的一次",
           rt.get("speed") == 1200
           and [s for s, _ in d1.triggers] == [2400, 1200, 2400]
           and len(d2.starts) == 1 and d1.speed == 2400, str(d1.triggers))
    report("T3c 物理结果: 推杆回了原位, 升降到了最低点",
           d1.phys == PUSH_HI and d2.phys == LIFT_LO, f"push={int(d1.phys)} lift={int(d2.phys)}")
    # 指定重推速度
    sim, bus = make(M, lambda s: setattr(s.drives[1], "stall", zone_stall(2000)))
    out = cycle(M, bus, sim, retry_speed=1800)
    report("T4 指令带 retry_speed=1800: 按指定的重推",
           (out.get("retried") or {}).get("speed") == 1800 and ok_of(M, out)
           and [s for s, _ in sim.drives[1].triggers] == [2400, 1800, 2400], str(out.get("retried")))


def t_retry_fail():
    """降速重推仍到不了左限位 → 报故障: 推杆回原位, 升降不动, ok=False。"""
    sim, bus = make(M, lambda s: setattr(s.drives[1], "stall", zone_stall(600)))
    out = cycle(M, bus, sim)
    d1, d2 = sim.drives[1], sim.drives[2]
    pl, rt = leg_of(out, "push_left"), out.get("retried") or {}
    report("T5 重推仍不到: 去程腿 error(带原因), 回原位腿 limit_pos, ok=False",
           pl.get("result") == "error" and pl.get("why") == M.STALL_WHY
           and leg_of(out, "push_home").get("result") == "limit_pos"
           and out["ok" if False else "cmd"] == "cycle" and not ok_of(M, out)
           and rt.get("ok") is False and rt.get("speed") == 1200,
           f"{legs_of(out)} why={pl.get('why')} retried={rt}")
    report("T5b 故障时升降一步没动, 速度寄存器恢复 2400, 推杆物理上在原位",
           not d2.triggers and d1.speed == 2400 and d1.phys == PUSH_HI,
           f"lift triggers={d2.triggers} speed={d1.speed} push_phys={int(d1.phys)}")
    # 手动往返同样处理
    sim, bus = make(M, lambda s: setattr(s.drives[1], "stall", zone_stall(600)))
    out = M.job_push(bus, sim.cancel, {"mode": "cycle", "speed": 2400, "retry_speed": None})
    report("T5c 手动推杆往返: 重推仍不到 → 回原位, left:error + right:limit_pos",
           legs_of(out) == {"left": "error", "right": "limit_pos"}
           and leg_of(out, "left").get("why") == M.STALL_WHY and sim.drives[1].phys == PUSH_HI,
           str(legs_of(out)))
    sim, bus = make(M, lambda s: setattr(s.drives[1], "stall", zone_stall(1800)))
    out = M.job_push(bus, sim.cancel, {"mode": "cycle", "speed": 2400, "retry_speed": None})
    report("T5d 手动推杆往返: 重推到位 → 正常回原位, ok=True",
           legs_of(out) == {"left": "limit_neg", "right": "limit_pos"} and ok_of(M, out)
           and leg_of(out, "left").get("retry") == 1, str(legs_of(out)))


def t_edge():
    # 重推途中被 stop: 记 aborted, 不回原位(stop 就是让人接手), 升降不动
    sim, bus = make(M, lambda s: setattr(s.drives[1], "stall", zone_stall(1800)))
    orig, calls = M.wait_axis, []

    def wa(bus_, addr, timeout, cancel, t0=None, guard=0):
        calls.append(1)
        if len(calls) == 2:
            cancel.set()
        return orig(bus_, addr, timeout, cancel, t0, guard)
    M.wait_axis = wa
    try:
        out = cycle(M, bus, sim)
    finally:
        M.wait_axis = orig
    report("T6 重推途中按 stop → push_left:aborted, 不再回原位, 升降不动",
           legs_of(out) == {"push_left": "aborted"} and not sim.drives[2].triggers
           and sim.drives[1].speed == 2400, f"{legs_of(out)}")
    sim.cancel.clear()
    # 重推那一腿超时(走得比等待上限慢): 先急停, 再按故障回原位
    sim, bus = make(M, lambda s: setattr(s.drives[1], "stall", zone_stall(1800)))

    def wa2(bus_, addr, timeout, cancel, t0=None, guard=0):
        calls2.append(1)
        return orig(bus_, addr, 0.4 if len(calls2) == 2 else timeout, cancel, t0, guard)
    calls2 = []
    M.wait_axis = wa2
    try:
        out = cycle(M, bus, sim)
    finally:
        M.wait_axis = orig
    report("T7 重推超时 → 急停后回原位, 报故障(ok=False, 升降不动)",
           leg_of(out, "push_left").get("result") == "error"
           and leg_of(out, "push_home").get("result") == "limit_pos"
           and sim.drives[1].estops >= 1 and not sim.drives[2].triggers
           and not ok_of(M, out), f"{legs_of(out)} estops={sim.drives[1].estops}")
    # 到限位那一下 DI 读没应答(被记成 position): 重推被左限位挡住不动, 很快确认, 不算故障
    sim, bus = make(M)
    st = {"armed": False}

    def drop(f):
        if f[1] == 0x03 and int.from_bytes(f[2:4], "big") == 6 and f[0] == 1 \
                and "1:limit_lo" in sim.marks and not st["armed"]:
            st["armed"] = True
            return True
        return False
    sim.drop = drop
    out = cycle(M, bus, sim)
    report("T8 撞限位瞬间 DI 读超时(误记 position) → 重推被限位挡住, 立刻确认到位, 联动照常",
           ok_of(M, out) and (out.get("retried") or {}).get("ok") is True
           and legs_of(out).get("push_left") == "limit_neg" and len(sim.drives[2].starts) == 1,
           f"{legs_of(out)} retried={out.get('retried')}")


def t_norm():
    errs = []
    for bad in (5, 4000, "abc", 0):
        try:
            M.norm_cycle({"lift_dir": "down", "retry_speed": bad})
            errs.append(None)
        except ValueError as e:
            errs.append(str(e))
    n = M.norm_cycle({"lift_dir": "up", "speed": 2400, "retry_speed": 1200})
    p = M.norm_push({"mode": "cycle", "retry_speed": 900})
    d = M.norm_push({"mode": "cycle"})
    report("T9 参数校验: retry_speed 10~3000, 非法拒(0/5/4000/'abc'), 缺省 None",
           all(errs) and n["retry_speed"] == 1200 and n["lift_speed"] is None
           and p["retry_speed"] == 900 and d["retry_speed"] is None, str(errs))


def t_old_baseline():
    """同场景在旧版(线上部署的那版)上的行为 —— 只记录, 不判定。"""
    if OLD_M is None:
        print("(INFO) 未给旧版路径, 跳过对照")
        return
    sim, bus = make(OLD_M, lambda s: setattr(s.drives[1], "stall", zone_stall(1800)))
    out = cycle(OLD_M, bus, sim)
    print(f"[INFO] 旧版·高速丢步: ok={ok_of(OLD_M, out)} legs={legs_of(out)} "
          f"推杆物理位置={int(sim.drives[1].phys)}(原位={PUSH_HI}) —— 静默当成功")

    def cfg(sim):
        sim.drives[1].start_delay = sim.drives[2].start_delay = 0.08
        sim.drives[1].cmd = sim.drives[1].phys = 20000
        sim.drives[2].cmd = sim.drives[2].phys = 10000
    sim, bus = make(OLD_M, cfg)
    out = cycle(OLD_M, bus, sim)
    print(f"[INFO] 旧版·启动慢 80ms 从非原位出发: ok={ok_of(OLD_M, out)} legs={legs_of(out)} "
          f" —— 128ms 就被记成走完(position), 电机其实在走")


def main():
    for t in (t_normal, t_race, t_retry_ok, t_retry_fail, t_edge, t_norm, t_old_baseline):
        t()
    bad = [n for n, ok in RESULTS if not ok]
    print(f"\n{len(RESULTS) - len(bad)}/{len(RESULTS)} 通过" + (f"; 失败: {bad}" if bad else ""))
    return 1 if bad else 0


if __name__ == "__main__":
    sys.exit(main())
