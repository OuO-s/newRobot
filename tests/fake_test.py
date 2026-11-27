#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""Jetson ws_control.py 离线回归(假串口 + 假驱动器, 按 Modbus-RTU 帧应答), 不碰真机。
2026-11-25 为"推杆去回之间停 2s"提速而写; 2026-11-26 重建(原在 /tmp, 重启即清)后存到这里。

用法(系统 3.10, 隔离模式):
  新版:  /usr/bin/python3 -I tests/fake_test.py tests/jetson/ws_control.py new
  旧版基线(对照用, 可选):
         scp root@10.245.169.248:/ssd/control/ws_control.py.bak-1125 /tmp/ws_old.py
         /usr/bin/python3 -I tests/fake_test.py /tmp/ws_old.py old
同一套场景跑两版, 按 MODE 断言: old 模式只记录旧行为(应全 PASS, 19 项);
new 模式断言新行为(24 项)。改 Jetson 端 ws_control.py 的动作逻辑前先跑它。

假驱动器可配: 启动延迟 / 清急停不生效(sticky_lock) / 锁住时静默忽略启动 /
异常应答 / 定向丢包 / 整站不应答。"""
import asyncio
import importlib.util
import json
import os
import select
import site
import sys
import threading
import time

sys.path.append(site.getusersitepackages())     # -I 隔离模式下补回 pyserial/websockets 所在目录

import serial

RealSerial = serial.Serial          # 真串口类(pty 用例用), 其余用例把它换成假串口

PATH, MODE = sys.argv[1], sys.argv[2]
NEW = MODE == "new"
spec = importlib.util.spec_from_file_location("ws_ctl", PATH)
M = importlib.util.module_from_spec(spec)
spec.loader.exec_module(M)

RESULTS = []          # (name, ok, info); ok=None 表示只记录不判定


def report(name, ok, info=""):
    RESULTS.append((name, ok, info))        # ok=None 表示只记录不判定
    print(f"[{'PASS' if ok else 'FAIL' if ok is not None else 'INFO'}] {name}  {info}")


# ---------------------------------------------------------------- 假驱动器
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
        self.tx = 0
        self.no_reply = set()          # 这些站号不应答
        self.drop = None               # callable(frame)->bool 定向丢包
        self.latency = 0.004           # 驱动器应答延迟
        self.cancel = threading.Event()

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
        self.tx += 1
        self.pump()
        d = self.drives.get(f[0])
        if d is None or f[0] in self.no_reply or (self.drop and self.drop(f)):
            return
        r = d.handle(f)
        if r is not None:
            self.q.append((time.time() + self.latency, ser, r))


class Drive:
    """站号 addr 的闭环驱动器: 位置/限位/强制急停锁/启动延迟/静默忽略启动 都可配。
    约定与真机一致: 0x37 写的是相对行程脉冲; 限位停车=强制急停并锁住;
    0x4F 清急停帧的数据是 03 00(按大端读出来有效字节在高位的那个字节)。"""

    def __init__(self, sim, addr, lo, hi, rate):
        self.sim, self.addr, self.lo, self.hi, self.rate = sim, addr, lo, hi, rate
        self.pos, self.target = hi, None
        self.moving = self.locked = False
        self.speed = 0
        self.start_delay = 0.0
        self.pending_start = None
        self.silent_when_locked = False     # 锁住时收到启动: 回显但不动
        self.sticky_lock = False            # 清急停指令不生效
        self.estops = 0
        self.starts = []
        self.exc_starts = 0

    def di(self):
        return (0x02 if self.pos >= self.hi else 0) | (0x04 if self.pos <= self.lo else 0)

    def status(self):
        return 0x01 | (0x04 if self.moving else 0)

    def reg(self, r):
        p = int(round(self.pos))                       # 驱动器位置寄存器是整数脉冲
        return {4: self.status(), 6: self.di(), 0x08: (p >> 16) & 0xFFFF,
                0x09: p & 0xFFFF, 0x36: self.speed}.get(r, 0)

    def _go(self):
        self.moving = True
        self.starts.append(self.sim.now)

    def _start(self):
        if self.locked:
            if self.silent_when_locked:
                return None
            self.exc_starts += 1
            return 0x04                                  # 异常应答: 条件不满足
        end = self.target
        toward = 1 if end > self.pos else (-1 if end < self.pos else 0)
        if toward == 0 or (toward < 0 and self.pos <= self.lo) \
                or (toward > 0 and self.pos >= self.hi):
            return None                                  # 顶着自己这侧限位: 不启动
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
            if (v >> 8) == 0x03 and not self.sticky_lock:       # 0x4F 清急停帧数据是 03 00(有效字节在前)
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
        if func == 0x10:
            if int.from_bytes(f[2:4], "big") == 0x37:
                self.target = int(round(self.pos)) + int.from_bytes(f[7:11], "big", signed=True)
            return mk(f[0], f[1:6])            # 应答 8 字节: 站号+功能码+起始寄存器+数量+CRC
        return None

    def step(self, dt, now):
        if self.pending_start is not None and now >= self.pending_start:
            self.pending_start = None
            self._go()
        if not self.moving:
            return
        sgn = 1 if self.target > self.pos else -1
        end = max(self.target, self.lo) if sgn < 0 else min(self.target, self.hi)
        need = abs(end - self.pos) / self.rate
        if need <= dt:
            self.pos, self.moving = end, False
            at = now - (dt - need)
            if (sgn < 0 and end == self.lo) or (sgn > 0 and end == self.hi):
                self.locked = True                       # 限位停车=强制急停 → 锁住
                self.sim.mark(f"{self.addr}:limit_{'lo' if sgn < 0 else 'hi'}", at)
            else:
                self.sim.mark(f"{self.addr}:target", at)
        else:
            self.pos += sgn * self.rate * dt


class FakeSerial:
    """read(n) 语义同 pyserial: 收齐 n 字节立即返回, 否则等满超时返回已有的。"""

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

    def close(self):
        pass


def make(cfg=None):
    sim = Sim()
    sim.drives[1] = Drive(sim, 1, lo=0, hi=46000, rate=400000.0)     # 推杆
    sim.drives[2] = Drive(sim, 2, lo=0, hi=20000, rate=400000.0)    # 升降
    if cfg:
        cfg(sim)
    serial.Serial = lambda port, baud, timeout=None: FakeSerial(sim, timeout)
    bus = M.Bus("fake")
    bus.sim = sim
    return sim, bus


def legs_of(out):
    return {l["leg"]: l["result"] for l in out["legs"]}


def ok_of(out):
    return ("error" not in out) and all(l["result"] in M.SAFE_END for l in out["legs"])


def dwell(sim):
    """推杆撞左限位的时刻 → 开始回程的时刻"""
    s, st = sim.marks.get("1:limit_lo"), sim.drives[1].starts
    return (st[1] - s[-1]) if (s and len(st) >= 2) else None


def cycle(bus, sim, ld="down", **extra):
    t = time.time()
    out = M.job_cycle(bus, sim.cancel, dict({"lift_dir": ld, "speed": None}, **extra))
    return out, time.time() - t


def stuck(d):
    d.sticky_lock = d.silent_when_locked = True


def locked(d):
    d.sticky_lock = d.silent_when_locked = d.locked = True


# ================================================================ 场景
# --- 正常 cycle(联动降) ---
sim, bus = make()
out, el = cycle(bus, sim, "down")
d = dwell(sim)
rep = (legs_of(out) == {"push_left": "limit_neg", "push_right": "limit_pos",
                        "lift_down": "limit_neg"} and ok_of(out)
       and sim.drives[1].pos == 46000 and sim.drives[2].pos == 0)
report("S1 cycle(联动降) 正常", rep, f"耗时 {el:.2f}s 停顿 {d:.2f}s 串口事务 {sim.tx} 次 {legs_of(out)}")
report("S1b cycle 去回之间的停顿" + (" <0.35s" if NEW else " 旧版基线(应≈2.2s)"),
       (d < 0.35) if NEW else (d > 1.8), f"{d:.3f}s")

# --- 正常 cycle(联动升, 升降从最低点起) ---
sim, bus = make(lambda s: setattr(s.drives[2], "pos", 0))
out, el = cycle(bus, sim, "up")
d = dwell(sim)
rep = (legs_of(out) == {"push_left": "limit_neg", "push_right": "limit_pos",
                        "lift_up": "limit_pos"} and ok_of(out)
       and sim.drives[2].pos == 20000 and M.LIFT_REF["top"] == 20000)
report("S2 cycle(联动升) 正常", rep, f"耗时 {el:.2f}s 停顿 {d:.2f}s {legs_of(out)}")

# --- push mode=cycle(手动按钮"推杆往返") ---
sim, bus = make()
t = time.time()
out = M.job_push(bus, sim.cancel, {"mode": "cycle", "speed": None})
el = time.time() - t
d = dwell(sim)
report("S3 push cycle 正常", legs_of(out) == {"left": "limit_neg", "right": "limit_pos"}
       and ok_of(out), f"耗时 {el:.2f}s 停顿 {d:.2f}s")

# --- 回程静默没启动(清急停不生效且启动被静默忽略) ---
sim, bus = make(lambda s: stuck(s.drives[1]))
out, el = cycle(bus, sim, "down")
if NEW:
    report("S4 回程没启动 → 报错停线", legs_of(out).get("push_right") == "error"
           and not ok_of(out), f"{legs_of(out)} 推杆停在 {sim.drives[1].pos}")
else:
    report("S4 回程没启动(旧版: 被误记成撞限位+ok)", ok_of(out) is True,
           f"旧版回 ok={ok_of(out)} {legs_of(out)}")

# --- 回程启动被驱动器拒绝(异常应答; 清急停没生效时就是这样) ---
sim, bus = make(lambda s: setattr(s.drives[1], "sticky_lock", True))
out, el = cycle(bus, sim, "down")
if NEW:
    report("S5 回程被拒(异常应答) → 记 error 停线", legs_of(out).get("push_right") == "error"
           and not ok_of(out), f"{legs_of(out)} 推杆停在 {sim.drives[1].pos}")
else:
    report("S5 回程被拒(旧版: 回程腿消失, 仍回 ok)", ok_of(out) is True,
           f"旧版回 ok={ok_of(out)} {legs_of(out)} 推杆停在 {sim.drives[1].pos}")

# --- 升降指令被拒(回程正常) ---
sim, bus = make(lambda s: (setattr(s.drives[2], "sticky_lock", True),
                           setattr(s.drives[2], "locked", True)))
out, el = cycle(bus, sim, "down")
if NEW:
    report("S5b 升降被拒(异常应答) → 记 error 停线", legs_of(out).get("lift_down") == "error"
           and not ok_of(out), f"{legs_of(out)}")
else:
    report("S5b 升降被拒(旧版: 升降腿消失, 仍回 ok)", ok_of(out) is True,
           f"旧版回 ok={ok_of(out)} {legs_of(out)}")

# --- 驱动器启动有 150ms 延迟(刚下发时状态还没变成运行): 不能误判 ---
sim, bus = make(lambda s: setattr(s.drives[1], "start_delay", 0.15))
out, el = cycle(bus, sim, "down")
d = dwell(sim)
report("S6 启动延迟150ms 不误判", ok_of(out) and sim.drives[1].pos == 46000,
       f"ok={ok_of(out)} 停顿 {d:.2f}s {legs_of(out)}")

# --- 启动延迟 350ms(超出"0.2s 宽限+一个轮询间隔"): 新版应判没启动 ---
sim, bus = make(lambda s: setattr(s.drives[1], "start_delay", 0.35))
out, el = cycle(bus, sim, "down")
if NEW:
    report("S6b 启动延迟350ms(超宽限) → 判没启动", legs_of(out).get("push_left") == "error"
           and not ok_of(out), f"{legs_of(out)}")
else:
    report("S6b 启动延迟350ms(旧版: 状态轮询慢, 看不出延迟)", ok_of(out) is True, f"{legs_of(out)}")
if NEW:
    sim, bus = make()
    out, el = cycle(bus, sim, "down")
    d = dwell(sim)
    report("S6c 清急停前的余量生效(停顿>=REVERSE_SETTLE_S)", d >= M.REVERSE_SETTLE_S, f"停顿 {d:.2f}s")

# --- 去程没启动(推杆还锁着): 新版报错; 旧版会回 ok 且推杆全程没动 ---
sim, bus = make(lambda s: locked(s.drives[1]))
out, el = cycle(bus, sim, "down")
if NEW:
    report("S7 去程没启动 → 报错停线", legs_of(out).get("push_left") == "error"
           and not ok_of(out), f"{legs_of(out)}")
else:
    report("S7 去程没启动(旧版: 零位移却回 ok)", ok_of(out) is True,
           f"旧版回 ok={ok_of(out)} {legs_of(out)}")

# --- 联动升时升降从最低点没启动 ---
sim, bus = make(lambda s: (setattr(s.drives[2], "pos", 0), stuck(s.drives[2]),
                           setattr(s.drives[2], "locked", True)))
out, el = cycle(bus, sim, "up")
if NEW:
    report("S8 联动升没启动 → 报错停线", legs_of(out).get("lift_up") == "error"
           and not ok_of(out), f"{legs_of(out)}")
else:
    report("S8 联动升没启动(旧版: 被误记成撞下限位+ok)", ok_of(out) is True,
           f"旧版回 ok={ok_of(out)} {legs_of(out)}")

# --- job_lift 各合法场景不能被保险误伤 ---
sim, bus = make()
o = M.job_lift(bus, sim.cancel, {"dir": "down", "revs": 10.0, "speed": None, "skip_if_at": None})
okA = legs_of(o) == {"down": "position"} and o["legs"][0]["pulses"] == -10000 and sim.drives[2].pos == 10000
o = M.job_lift(bus, sim.cancel, {"dir": "down", "revs": None, "speed": None, "skip_if_at": None})
okB = legs_of(o) == {"down": "limit_neg"} and sim.drives[2].pos == 0
o = M.job_lift(bus, sim.cancel, {"dir": "down", "revs": None, "speed": None, "skip_if_at": None})
okC = legs_of(o) == {"down": "limit_neg"} and ok_of(o)        # 已在最低点再降: 合法空走
o = M.job_lift(bus, sim.cancel, {"dir": "up", "revs": None, "speed": None, "skip_if_at": None})
okD = legs_of(o) == {"up": "limit_pos"} and sim.drives[2].pos == 20000
o = M.job_lift(bus, sim.cancel, {"dir": "up", "revs": None, "speed": None, "skip_if_at": None})
okE = legs_of(o) == {"up": "limit_pos"} and ok_of(o)          # 已在最高点再升: 合法空走
report("S9 job_lift 合法场景(圈数走/到限位/已在限位空走×2/升到顶)", okA and okB and okC and okD and okE)

# --- 从顶点下 10 圈没启动(lift_middle 没生效: 升降锁住且清不掉): 新版报错; 旧版记"撞上限位" ok ---
sim, bus = make(lambda s: (stuck(s.drives[2]), setattr(s.drives[2], "locked", True)))
o = M.job_lift(bus, sim.cancel, {"dir": "down", "revs": 10.0, "speed": None, "skip_if_at": None})
if NEW:
    report("S9f 中间点下降没启动 → 报错", legs_of(o) == {"down": "error"} and not ok_of(o))
else:
    report("S9f 中间点下降没启动(旧版: 记成撞上限位+ok)", ok_of(o) is True, f"旧版 {legs_of(o)} ok={ok_of(o)}")

# --- 无应答: 语义与旧版一致(约 0.3s 后判失败) ---
sim, bus = make(lambda s: setattr(s, "no_reply", {1}))
t = time.time(); v = bus.read_reg(1, 4); e1 = time.time() - t
t = time.time(); s_ok = bus.send(1, bytes([0x06, 0x00, 0x36, 0x04, 0xB0])); e2 = time.time() - t
report("S10 无应答 → None/False, 等待≈0.3s", v is None and s_ok is False
       and 0.29 <= e1 <= 0.6 and 0.29 <= e2 <= 0.6, f"read {e1:.2f}s send {e2:.2f}s")

# --- 软停: 去程途中 cancel → aborted 且发了急停 ---
sim, bus = make()
threading.Thread(target=lambda: (time.sleep(0.08), sim.cancel.set()), daemon=True).start()
out, el = cycle(bus, sim, "down")
report("S11 去程中被 stop → aborted+急停", legs_of(out).get("push_left") == "aborted"
       and sim.drives[1].estops == 1 and len(out["legs"]) == 1, f"{legs_of(out)}")

# --- init_drives: 写入结果 + 速度寄存器 ---
sim, bus = make()
r = bus.init_drives(1200, 300)
spd = (bus.read_reg(1, 0x36), bus.read_reg(2, 0x36))
rep = spd == (1200, 300) and (r == [] if NEW else True)
report("S12 init_drives 速度写入(回读)", rep, f"回读 {spd} fails={r!r}")
if NEW:
    sim, bus = make()
    sim.drop = lambda f: f[0] == 2 and f[1] == 0x06 and f[2:4] == b"\x00\x36"
    r = bus.init_drives(1200, 300)
    report("S12b init 速度写入无应答被记下", r == ["站2 速度300"], f"{r}")

# --- 单元: 应答长度 / 起点侧限位位 ---
if NEW:
    rl = M._reply_len
    a = (rl(b"\x01\x03\x00\x04\x00\x01\x00\x00") == 7 and rl(b"\x01\x03\x00\x08\x00\x02\x00\x00") == 9
         and rl(b"\x01\x06\x00\x36\x04\xB0\x00\x00") == 8
         and rl(b"\x01\x10\x00\x37\x00\x02\x04\x00\x00\x00\x00\x00\x00") == 8
         and rl(b"\x01\x55\x00") == 64)
    sg = M._start_guard
    b = (sg(-50000) == 0x02 and sg(50000) == 0x04 and sg(-1000) == 0 and sg(1500) == 0
         and sg(2000) == 0x04 and sg(-2000) == 0x02)
    report("S13 _reply_len/_start_guard 单元", a and b)

# --- Server 全链路: start_job → done 回包 ---
sim, bus = make()
loop = asyncio.new_event_loop()
threading.Thread(target=loop.run_forever, daemon=True).start()


class WS:
    def __init__(self):
        self.msgs = []

    async def send(self, s):
        self.msgs.append(json.loads(s))


ws = WS()
srv = M.Server(bus, loop)
assert srv.start_job({"id": 7, "cmd": "cycle", "lift_dir": "down", "speed": None}, ws)
t0 = time.time()
while srv.current is not None and time.time() - t0 < 30:
    time.sleep(0.02)
loop.call_soon_threadsafe(loop.stop)
dn = ws.msgs[-1]
report("S14 Server.start_job→done", srv.current is None and dn.get("type") == "done"
       and dn.get("id") == 7 and dn.get("ok") is True and srv.status()["last_done"]["id"] == 7
       and {l["leg"] for l in dn["legs"]} == {"push_left", "push_right", "lift_down"},
       f"done ok={dn.get('ok')} ms={dn.get('ms')} 用时 {time.time()-t0:.2f}s")

# --- 真 pyserial + pty: 收齐即返回 ---
serial.Serial = RealSerial
m_fd, s_fd = os.openpty()
name = os.ttyname(s_fd)
rbus = M.Bus(name)                       # 真 pyserial(先开从口, 主口才有对端)
os.close(s_fd)
stop = threading.Event()


def responder():
    while not stop.is_set():
        r, _, _ = select.select([m_fd], [], [], 0.05)
        if not r:
            continue
        f = os.read(m_fd, 64)
        if len(f) < 8:
            continue
        time.sleep(0.004)
        os.write(m_fd, f if f[1] == 0x06 else mk(f[0], f[1:6]) if f[1] == 0x10
                 else mk(f[0], bytes([0x03, 2]) + (0x05).to_bytes(2, "big")))


threading.Thread(target=responder, daemon=True).start()
time.sleep(0.05)
t = time.time(); v = rbus.read_reg(1, 4); e1 = time.time() - t
t = time.time(); s_ok = rbus.send(1, bytes([0x06, 0x00, 0x36, 0x04, 0xB0])); e2 = time.time() - t
report("S15 真串口 读/写应答" + (" 收齐即返回(<0.05s)" if NEW else " 旧版基线(≈0.3s)"),
       v == 0x05 and s_ok is True and ((e1 < 0.05 and e2 < 0.05) if NEW else (e1 > 0.29 and e2 > 0.29)),
       f"read_reg {e1*1000:.1f}ms send {e2*1000:.1f}ms")
stop.set(); time.sleep(0.1)
t = time.time(); v = rbus.read_reg(1, 4); e3 = time.time() - t
report("S15b 真串口 无应答等满超时", v is None and 0.29 <= e3 <= 0.6, f"{e3:.2f}s")
rbus.s.close(); os.close(m_fd)

# --- cycle 的 lift_speed(新版能力) ---
if NEW:
    sim, bus = make()
    n = M.norm_cycle({"lift_dir": "up", "speed": 2000, "lift_speed": 450})
    out, el = cycle(bus, sim, "up", **n)
    o1 = (n["lift_speed"] == 450 and sim.drives[2].speed == 450 and sim.drives[1].speed == 2000
          and ok_of(out))
    sim, bus = make()
    bus.set_speed(2, 300)
    n = M.norm_cycle({"lift_dir": "down"})
    out, el = cycle(bus, sim, "down", **n)
    o2 = (n["lift_speed"] is None and sim.drives[2].speed == 300 and ok_of(out))
    errs = []
    for bad in (3000, 0, "abc"):
        try:
            M.norm_cycle({"lift_dir": "down", "lift_speed": bad}); errs.append(None)
        except ValueError as e:
            errs.append(str(e))
    o3 = all(e is not None for e in errs)
    report("S16 cycle.lift_speed 生效/缺省沿用/非法值拒绝", o1 and o2 and o3,
           f"生效={o1} 缺省={o2} 拒绝={errs}")
    sim, bus = make()
    o = M.job_lift(bus, sim.cancel, M.norm_lift({"dir": "down", "revs": 10.0, "speed": 260}))
    report("S16b lift.speed 生效(网页升降按钮将用)", sim.drives[2].speed == 260
           and legs_of(o) == {"down": "position"})

# ---------------------------------------------------------------- 汇总
fails = [r for r in RESULTS if r[1] is False]
print(f"\n== {MODE}: {len(RESULTS)} 项, 失败 {len(fails)} ==")
for n, _, i in fails:
    print("   FAIL:", n, i)
sys.exit(1 if fails else 0)
