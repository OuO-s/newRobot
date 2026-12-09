#!/ssd/miniconda3/bin/python
# -*- coding: utf-8 -*-
# WebSocket 运动控制接口: 推杆(推拉)/升降 网络触发, 动作结束回发结果
#   底层串口逻辑与 double_control_linux.py 相同(同一条485总线, 站号1=推拉, 2=升降)
#
# ── 协议(JSON over WebSocket, 默认端口8765, 无鉴权仅限内网) ──
# 请求(客户端→服务端):
#   {"id":1, "cmd":"push", "mode":"cycle"}        推拉: cycle=往返(去左限位→回右限位, 默认)
#                                                 "left"/"right"=单程到限位   可选 "speed":r/min
#                                                 可选 "retry_speed":r/min(见下"丢步处理")
#   {"id":2, "cmd":"lift", "dir":"down"}          升降: 到限位撞停(默认下降)   可选 "dir":"up"
#                                   "revs":11.3   或按圈数走(走完自然停, 不撞限位)   可选 "speed"
#                                   "skip_if_at":"top"|"middle"
#                                                 已在目标位则免动秒过(done.ok=true,
#                                                 腿 result=already_at_top/already_at_middle):
#                                                 top=DI上限位(物理可信); middle=按撞顶时记录的
#                                                 top_ref 基准推算(服务重启或手动台动过升降会失效,
#                                                 再撞一次顶即恢复)
#   {"id":3, "cmd":"cycle"}                       联动: 推拉去左限位 → 推拉回右限位 与 升降下降 同时
#                                                 可选 "lift_dir":"up"=升降改上升
#                                                 可选 "speed":推杆 r/min   "lift_speed":升降 r/min
#                                                 (2026-11-25 加, 10~600; 不带=沿用服务端默认 300)
#                                                 可选 "retry_speed":去程丢步后重推的速度 r/min
#                                                 (2026-12-09; 不带=原速的 50%)
#   {"id":4, "cmd":"stop"}                        全停/中止当前动作(随时可发)
#   {"id":5, "cmd":"status"}                      查询状态(带 "lift": 升降位置快照
#                                                 at_top/pos/top_ref/at_middle)
#   {"id":6, "cmd":"valve", "on":true}            电磁阀(吸盘): true=通电(吸)/false=断电(放)
#                                                 可选 "port":"C"/"U"(继电器通道, 默认C)
#                                                 走 dist/valve_min.py 独立USB-485继电器串口,
#                                                 即时执行不排队, 不受 busy 门禁 —— 推杆动作
#                                                 期间也必须能放料; done.ok=false=继电器无应答
# 响应(服务端→客户端):
#   {"type":"hello", ...}                         连上就发, 带当前状态
#   {"id":1, "type":"ack", "cmd":"push"}          已受理开始执行
#   {"id":1, "type":"done", "ok":true, "ms":8123, "legs":[{"leg":"left","result":"limit_neg","ms":4000},...]}
#       ok=true 仅表示所有腿都安全停了(限位钉停或走完脉冲), 具体怎么停的看每腿 result:
#       limit_neg=撞负向限位(左/下)  limit_pos=撞正向限位(右/上)  position=走完脉冲自然停
#       aborted=被stop中止  timeout=等待超时  comms=通讯丢失  error=指令失败/没启动
#       (2026-11-25 起: 行程>=2圈的动作, 停下时若还压在"起点侧"限位上=根本没离开
#        (清急停/启动没生效), 也记 error —— 老版会误记成"撞限位停"并回 ok=true)
#       (2026-12-09 起 推杆去程丢步处理: 驱动器是开环, 去程"走完脉冲自然停"=没到左限位
#        =丢步/被卡。先降速重推一次: 到了 → 腿照旧记 limit_neg 并带 "retry":1, done 多一个
#        "retried":{"ok":true,"speed":..}; 仍不到 → 腿记 error + why, done.ok=false;
#        联动里此时推杆已回原位(push_home 腿)、**升降没动**)
#   {"id":.., "type":"error", "code":"busy"}      上一动作还没结束(每次只执行一个动作, 不排队)
#       code 还可能是 bad_cmd / bad_args / bad_json
#
# ── 测试客户端 ──
#   import asyncio, json, websockets
#   async def main():
#       async with websockets.connect("ws://<板子IP>:8765") as ws:
#           await ws.send(json.dumps({"id":1, "cmd":"push"}))
#           while True:
#               msg = json.loads(await ws.recv())
#               print(msg)
#               if msg.get("type") == "done": break
#   asyncio.run(main())
import asyncio
import json
import os
import sys
import threading
import time

import websockets

# 电磁阀库(独立 USB-485 继电器 @9600, 与电机总线不同串口): dist/valve_min.py
sys.path.insert(0, os.path.join(
    os.path.dirname(os.path.abspath(__file__)), "dist"))
try:
    from valve_min import valve_on as _VALVE_ON, valve_off as _VALVE_OFF
except Exception as _ve:            # 缺 pyserial/文件 → valve 指令层报 bad 而不是崩
    _VALVE_ON = _VALVE_OFF = None
    print(f"警告: 电磁阀库 dist/valve_min.py 不可用({_ve!r}) —— valve 指令将被拒绝")

# ================= 参数 =================
BAUD = 115200
WS_HOST = "0.0.0.0"
WS_PORT = 8765
PUSH_SPEED = 1200     # 推拉默认速度 r/min
LIFT_SPEED = 300      # 升降默认速度 r/min (实测 >300 会堵转)
LEG = 50000           # 推拉单腿行程脉冲(须>=实际全行程, 靠限位截停)
LIFT_FIXED = 20000    # 升降到限位用的最大行程(20圈, 靠限位截停)
T_LEG, T_LINK, T_LIFT = 30, 25, 40    # 各动作等待超时 秒
SPEED_MIN, SPEED_MAX = 10, 3000

CUR_PUSH = [(0x0102, 3000), (0x0104, 100), (0x0106, 50)]   # 推拉(3A电机)
CUR_LIFT = [(0x0102, 1500), (0x0104, 100), (0x0106, 50)]   # 升降(1.5A电机)
LIFT_MID_REVS = 11.0    # status/hello 展示 at_middle 用的中间点圈数(仅显示;
                        # 实际 skip_if_at 判断用 lift 指令自带的 revs)
CTRL_STOP  = bytes([0x06, 0x00, 0x4E, 0x00, 0x20])
CTRL_REL   = bytes([0x06, 0x00, 0x4E, 0x00, 0x01])
CTRL_ESTOP = bytes([0x06, 0x00, 0x4E, 0x00, 0x40])

# ================= 串口/Modbus =================
def usb_vidpid(tty_name):
    """从 sysfs 查 tty 背后的 USB 设备 VID:PID, 定制 ch341 驱动(ttyCH341USB*)不在 pyserial 列表里"""
    d = os.path.realpath(f'/sys/class/tty/{tty_name}/device')
    for _ in range(3):
        v, p = os.path.join(d, 'idVendor'), os.path.join(d, 'idProduct')
        if os.path.exists(v):
            try:
                return f'{open(v).read().strip()}:{open(p).read().strip()}'.upper()
            except OSError:
                return None
        d = os.path.dirname(d)
    return None

def find_serial_port():
    import glob
    import serial.tools.list_ports as _lp
    ports = _lp.comports()
    ch = [p.device for p in ports
          if 'CH34' in (p.description or '') or 'VID:PID=1A86:' in (p.hwid or '').upper()]
    if sys.platform != 'win32' and not ch:
        for dev in sorted(glob.glob('/dev/ttyUSB*') + glob.glob('/dev/ttyCH341USB*')):
            if (usb_vidpid(os.path.basename(dev)) or '').startswith('1A86:'):
                ch.append(dev)
    if ch:
        return ch[0]
    if sys.platform == 'win32':
        others = [p.device for p in ports if 'BTHENUM' not in (p.hwid or '')]
    else:
        others = sorted(glob.glob('/dev/ttyUSB*') + glob.glob('/dev/ttyCH341USB*') + glob.glob('/dev/ttyACM*'))
    return others[0] if others else None

def crc16(d):
    c = 0xFFFF
    for b in d:
        c ^= b
        for _ in range(8):
            c = (c >> 1) ^ 0xA001 if c & 1 else c >> 1
    return c

def build(addr, body):
    c = crc16(bytes([addr]) + body)
    return bytes([addr]) + body + bytes([c & 0xFF, c >> 8])

def _reply_len(frame):
    """按请求帧推算应答字节数(驱动器走 Modbus-RTU 帧):
    读寄存器 0x03 = 5 + 2×寄存器数; 写单寄存器 0x06 / 写多寄存器 0x10 = 原样回显 8 字节。
    认不出的功能码退回老上限 64(=等满超时)。"""
    if len(frame) >= 6 and frame[1] == 0x03:
        return 5 + 2 * int.from_bytes(frame[4:6], "big")
    if len(frame) >= 2 and frame[1] in (0x06, 0x10):
        return 8
    return 64


class Bus:
    """485 总线: 所有读写都加锁, 供工作线程和stop指令并发使用"""
    def __init__(self, port):
        import serial
        # 超时只在驱动器没应答时才等满; 正常时 read(n) 收齐 n 字节立即返回
        self.s = serial.Serial(port, BAUD, timeout=0.3)
        self.lock = threading.Lock()

    def _txn(self, frame):
        """一次完整的 写→等→读 事务(原子), 返回应答原始字节。
        2026-11-25 提速: 旧版固定 sleep(0.1) 再 read(64) —— 应答只有 7~9 字节,
        永远凑不满 64, 每次事务都白等满读超时(合计恒 0.3s), 一次 cycle 里这样的
        空等累计 5s 多, 推杆撞左限位后要呆 2s 多才开始回程。现在按请求类型算出
        应答长度, 收齐即返回; 没应答时的总等待仍是 0.3s(失败语义不变)。"""
        with self.lock:
            self.s.reset_input_buffer()
            self.s.write(frame)
            return self.s.read(_reply_len(frame))

    def send(self, addr, body):
        return self._txn(build(addr, body))[:2] == bytes([addr, body[0]])

    def read_reg(self, addr, reg):
        r = self._txn(build(addr, bytes([0x03]) + reg.to_bytes(2, 'big') + (1).to_bytes(2, 'big')))
        if len(r) >= 7 and r[0] == addr and r[1] == 0x03:
            return int.from_bytes(r[3:5], 'big', signed=True)
        return None

    def read_pos(self, addr):
        """当前位置(脉冲, 1000=1圈), 用于算实际走了多少; 读不到返回 None"""
        r = self._txn(build(addr, bytes([0x03, 0x00, 0x08, 0x00, 0x02])))
        if len(r) >= 9 and r[0] == addr and r[1] == 0x03:
            return int.from_bytes(r[3:7], 'big', signed=True)
        return None

    def run_move(self, addr, pulses):
        body = bytes([0x10, 0x00, 0x37, 0x00, 0x02, 0x04]) + pulses.to_bytes(4, 'big', signed=True)
        if not self.send(addr, body):
            return False
        time.sleep(0.1)                 # 写目标→触发 之间留 0.1s(与手动台脚本 run_move 一致)
        return self.send(addr, CTRL_REL)

    def set_speed(self, addr, rpm):
        return self.send(addr, bytes([0x06, 0x00, 0x36]) + rpm.to_bytes(2, 'big'))

    def stop(self, addr):
        return self.send(addr, CTRL_STOP)

    def estop(self, addr):
        return self.send(addr, CTRL_ESTOP)

    def clear_estop(self, addr):
        """撞限位后驱动器锁急停, 再动作前必须清掉"""
        return self.send(addr, bytes([0x06, 0x00, 0x4F, 0x03, 0x00]))

    def init_drives(self, push_speed, lift_speed):
        """写入站立参数(与手动脚本一致): 电流档/限位强制急停/速度, 保存。
        返回 没收到应答的写入描述列表(空=全部应答正常) —— main() 只拿来打日志。"""
        fails = []
        for addr, cur, spd in [(1, CUR_PUSH, push_speed), (2, CUR_LIFT, lift_speed)]:
            for a, v in cur:
                if not self.send(addr, bytes([0x06]) + a.to_bytes(2, 'big') + v.to_bytes(2, 'big')):
                    fails.append(f"站{addr} 寄存器0x{a:04X}")
            if not self.send(addr, bytes([0x06, 0x00, 0x24, 0x00, 0x01])):   # 限位停车=强制急停
                fails.append(f"站{addr} 限位强制急停")
            if not self.send(addr, bytes([0x06, 0x00, 0x4F, 0x02, 0x00])):   # 保存参数
                fails.append(f"站{addr} 保存参数")
            time.sleep(0.1)                 # 保存(写 EEPROM)后让驱动器缓一下再发速度
            if not self.set_speed(addr, spd):
                fails.append(f"站{addr} 速度{spd}")
        return fails

# ================= 动作执行(阻塞, 跑在工作线程) =================
# "没离开起点限位"保险(2026-11-25 串口提速后加): 动作停下时若还压在起点侧限位上,
# 说明根本没离开(清急停/启动没生效)。老逻辑照 DI 记成"撞限位停"(ok=true), 流水线
# 会把"推杆没回"当成"已回位"接着走。提速后清急停离撞限位只剩几十毫秒, 故加此保险。
GUARD_MIN_PULSES = 2000     # 行程≥2圈才判(小步点动可能在两次轮询间跑完, 停下时还压在起点限位)
GUARD_GRACE_S = 0.2         # 第一次看到"没转且压着起点限位"后, 再给驱动器这么久转起来
# 撞限位是强制急停, 驱动器会锁住, 清掉锁才能反向。串口提速后"清急停"离停下只剩几十毫秒
# (提速前≥0.6s); 真机要多久才接受清除没有数据, 故清急停前留这点余量。实跑稳定后可调 0。
REVERSE_SETTLE_S = 0.1
# 触发后头几毫秒读状态字, 驱动器可能还没置 bit2"电机运行"(OL57-R 实测: 触发后
# ~1-3ms 读到"没在转")。2026-11-26 提速前每条串口事务自带 100ms 等待, 所以没事;
# 提速后起点不在"起点侧限位"上的腿(没有上面的"未启动"保险遮着)会被立刻误判成
# "走完脉冲自然停", 而电机其实在走(2026-12-09 日志实证: 128ms 就回 position)。
# 现在: 没见过"运行中"、且两个限位都没压着时, 触发后这么久之内不下"已停"的结论。
START_GRACE_S = 0.15
# 推杆去程丢步处理(2026-12-09)。驱动器是开环(OL57-R 无编码器): 负载超过该转速
# 下的力矩就丢步, 驱动器不知道, 把剩下的脉冲发完"自然停" —— 即 result=position
# 且没到左限位。处理 = 降速再推一次(步进电机转速越低力矩越大); 仍不到 → 回原位、
# 报故障。指令没带 retry_speed 时, 重推速度 = 原速 × 这个百分比。
RETRY_DEFAULT_PCT = 50
STALL_WHY = "去程没到左限位(丢步或被卡): 降速重推仍未到"

def _start_guard(pulses):
    """本次行程的"起点侧限位"DI 位: 往负向走 → 起点侧是正限位(0x02), 反之负限位(0x04)。
    行程太小返回 0=不判。"""
    if abs(pulses) < GUARD_MIN_PULSES:
        return 0
    return 0x02 if pulses < 0 else 0x04

def _how_stopped(di):
    if di is not None and (di & 0x02):
        return "limit_pos"
    if di is not None and (di & 0x04):
        return "limit_neg"
    return "position"

def wait_axis(bus, addr, timeout, cancel, t0=None, guard=0):
    """等单轴停止, 返回 {'result':..., 'ms':...}; cancel 置位则急停并返回 aborted。
    guard=起点侧限位 DI 位(见 _start_guard, 0=不判): 停下时还压在起点侧限位且一直
    没转起来 → result=error(先给 GUARD_GRACE_S 的宽限, 防刚下发还没转的误判)。
    2026-12-09: 还没见过"运行中"时, 不在 START_GRACE_S 内把"没转且没压限位"当成
    走完(见 START_GRACE_S 注释); 压着限位的结论(撞限位/顶着自己这侧限位)照旧立刻下。"""
    t0 = t0 or time.time()
    stuck_since = None
    saw_running = False
    while True:
        if cancel.is_set():
            bus.estop(addr)
            return {"result": "aborted", "ms": round((time.time() - t0) * 1000)}
        st = bus.read_reg(addr, 4)
        if st is None:
            bus.estop(addr)
            return {"result": "comms", "ms": round((time.time() - t0) * 1000)}
        if st & 0x04:
            saw_running = True
        else:
            di = bus.read_reg(addr, 6)
            on_start = bool(guard) and di is not None and bool(di & guard)
            if on_start:
                now = time.time()
                if stuck_since is None:
                    stuck_since = now            # 可能只是刚下发还没转: 记下时刻, 下一轮再看
                elif now - stuck_since >= GUARD_GRACE_S:
                    return {"result": "error", "ms": round((now - t0) * 1000),
                            "why": "未启动: 仍停在起点侧限位"}
            elif (not saw_running and time.time() - t0 < START_GRACE_S
                  and not (di is not None and di & 0x06)):
                pass                             # 刚触发, 驱动器可能还没置"运行中": 再等等
            else:
                return {"result": _how_stopped(di),
                        "ms": round((time.time() - t0) * 1000)}
        if time.time() - t0 > timeout:
            return {"result": "timeout", "ms": round((time.time() - t0) * 1000)}
        time.sleep(0.05)

SAFE_END = ("limit_neg", "limit_pos", "position")   # 算"安全结束"的停法

# 升降最高点脉冲基准: 任一升降腿撞上限位钉停时记录(read_pos)。
# 之后 "skip_if_at":"middle" 用 |pos - (top - revs*1000)| <= 300 判"已在中间点"。
# 内存态, 服务重启丢失 → 退回传统行为(照常动, 只是没免动优化);
# 手动控制台动过升降也会使其失效 —— 跑一次升到最高(撞顶)即重建。
LIFT_REF = {"top": None}
LIFT_MID_TOL = 300        # 判"已在中间点"的脉冲容差(0.3圈)

def lift_at(bus, mid_revs=None):
    """升降位置快照(串口读, 调用方须在 executor/线程里):
      at_top    = DI 上限位(物理信号, 永可信)
      pos       = 当前脉冲(1000=1圈)
      top_ref   = 已记录的最高点基准(None=还没撞过顶)
      at_middle = 按 top_ref 和 mid_revs 推算(None revs/无基准时 False)"""
    di = bus.read_reg(2, 6)
    pos = bus.read_pos(2)
    top = LIFT_REF["top"]
    at_top = di is not None and bool(di & 0x02)
    at_middle = False
    if (mid_revs is not None and top is not None and pos is not None
            and not at_top):
        tgt = top - int(round(float(mid_revs) * 1000))
        at_middle = abs(pos - tgt) <= LIFT_MID_TOL
    return {"at_top": at_top, "pos": pos, "top_ref": top, "at_middle": at_middle}

def _chk_speed(v):
    if v is None:
        return None
    try:
        v = int(v)
    except (TypeError, ValueError):
        raise ValueError("speed 必须是数字")
    if not (SPEED_MIN <= v <= SPEED_MAX):
        raise ValueError(f"speed 范围 {SPEED_MIN}~{SPEED_MAX}")
    return v

# ---- 请求参数校验(受理前同步做, 不合法直接回 bad_args, 不进执行) ----
LIFT_SPEED_MAX = 600     # 升降速度上限(防手滑: 实测 >300 r/min 会堵转, 上限只挡离谱值)

def _chk_lift_speed(v):
    """cycle 的 lift_speed 校验; 不带/None=沿用驱动器当前值(服务启动写默认 300)"""
    if v is None:
        return None
    try:
        v = int(v)
    except (TypeError, ValueError):
        raise ValueError("lift_speed 必须是数字")
    if not (SPEED_MIN <= v <= LIFT_SPEED_MAX):
        raise ValueError(f"lift_speed 范围 {SPEED_MIN}~{LIFT_SPEED_MAX}")
    return v

def norm_push(a):
    mode = a.get("mode", "cycle")
    if mode not in ("cycle", "left", "right"):
        raise ValueError("mode 只能是 cycle/left/right")
    return {"mode": mode, "speed": _chk_speed(a.get("speed")),
            "retry_speed": _chk_speed(a.get("retry_speed"))}

def norm_lift(a):
    d = a.get("dir", "down")
    if d not in ("down", "up"):
        raise ValueError("dir 只能是 down/up")
    revs = a.get("revs")
    if revs is not None:
        try:
            revs = abs(float(revs))
        except (TypeError, ValueError):
            raise ValueError("revs 必须是数字")
        if not (0.1 <= revs <= 50):
            raise ValueError("revs 范围 0.1~50 圈")
    sk = a.get("skip_if_at")
    if sk is not None and sk not in ("top", "middle"):
        raise ValueError("skip_if_at 只能是 top/middle")
    return {"dir": d, "revs": revs, "speed": _chk_speed(a.get("speed")),
            "skip_if_at": sk}

def norm_cycle(a):
    ld = a.get("lift_dir", "down")
    if ld not in ("down", "up"):
        raise ValueError("lift_dir 只能是 down/up")
    return {"lift_dir": ld, "speed": _chk_speed(a.get("speed")),
            "lift_speed": _chk_lift_speed(a.get("lift_speed")),
            "retry_speed": _chk_speed(a.get("retry_speed"))}

def push_left_leg(bus, cancel, name, speed, retry_speed):
    """推杆去程(负向, 应撞左限位钉停), 带丢步处理(2026-12-09, 见 STALL_WHY 注释)。
      正常到左限位 → legs=[{name: limit_neg}], ok=True
      没到左限位(position) → 降速再推一段; 重推到 → ok=True + retried={'ok': True,...}
      重推仍不到 → legs=[{name: error, why=STALL_WHY, retry=...}], ok=False
        (不自己回原位: 由调用方决定 —— 联动里回原位且不带动升降, 手动往返走正常回程)
    speed/retry_speed 为 None 时: 原速取速度寄存器回读值, 重推速度=原速×RETRY_DEFAULT_PCT%。
    重推后速度寄存器恢复成原速(回程/后续动作不受影响)。"""
    bus.clear_estop(1)
    p0 = bus.read_pos(1)
    if not bus.run_move(1, -LEG):
        return {"legs": [{"leg": name, "result": "error"}], "ok": False, "retried": None}
    r = wait_axis(bus, 1, T_LEG, cancel, guard=_start_guard(-LEG))
    p1 = bus.read_pos(1)
    if p0 is not None and p1 is not None:
        r["pulses"] = p1 - p0            # 走过的指令脉冲(开环: 是"发了多少", 不是实际位移)
    if r["result"] != "position":
        return {"legs": [{"leg": name, **r}], "ok": r["result"] in SAFE_END,
                "retried": None}

    # ---- 没到左限位 = 丢步或被卡: 降速再推一次 ----
    base = speed if speed is not None else (bus.read_reg(1, 0x36) or PUSH_SPEED)
    rs = (retry_speed if retry_speed is not None
          else max(SPEED_MIN, int(base * RETRY_DEFAULT_PCT / 100)))
    retried = {"first": {"ms": r["ms"], "pulses": r.get("pulses")}, "speed": rs}
    bus.set_speed(1, rs)
    bus.clear_estop(1)
    q0 = bus.read_pos(1)
    r2 = None
    if bus.run_move(1, -LEG):
        r2 = wait_axis(bus, 1, T_LEG, cancel, guard=_start_guard(-LEG))
        q1 = bus.read_pos(1)
        if q0 is not None and q1 is not None:
            r2["pulses"] = q1 - q0
    bus.set_speed(1, base)              # 恢复原速
    res2 = r2["result"] if r2 else "error"
    if r2 is not None and res2 == "limit_neg":
        retried.update(ok=True, ms=r2["ms"], pulses=r2.get("pulses"))
        leg = {"leg": name, "result": "limit_neg", "ms": r["ms"] + r2["ms"],
               "retry": 1}
        if r.get("pulses") is not None and r2.get("pulses") is not None:
            leg["pulses"] = r["pulses"] + r2["pulses"]
        return {"legs": [leg], "ok": True, "retried": retried}
    if r2 is not None and res2 == "timeout":
        bus.estop(1)                    # 还在走: 先停下, 别让它继续跑
    retried.update(ok=False, ms=(r2["ms"] if r2 else 0), result=res2)
    bad = {"leg": name, "result": "error", "why": STALL_WHY, "retry": retried,
           "ms": r["ms"] + (r2["ms"] if r2 else 0)}
    if cancel.is_set() and r2 is not None:
        bad["result"] = res2            # 被中止: 如实记 aborted
    return {"legs": [bad], "ok": False, "retried": retried}

def job_push(bus, cancel, args):
    """推拉: cycle=往返(去左限位→回右限位) / left / right 单程"""
    mode = args["mode"]
    if args["speed"] is not None:
        bus.set_speed(1, args["speed"])
    out = {"cmd": "push", "mode": mode, "legs": []}

    def leg(name, pulses):
        bus.clear_estop(1)
        p0 = bus.read_pos(1)
        if not bus.run_move(1, pulses):
            out["legs"].append({"leg": name, "result": "error"})
            return False
        r = wait_axis(bus, 1, T_LEG, cancel, guard=_start_guard(pulses))
        p1 = bus.read_pos(1)
        if p0 is not None and p1 is not None:
            r["pulses"] = p1 - p0            # 实际走的脉冲(撞限位钉停时远小于目标值)
        out["legs"].append({"leg": name, **r})
        return r["result"] in SAFE_END

    if mode in ("cycle", "left"):
        first = push_left_leg(bus, cancel, "left", args["speed"], args.get("retry_speed"))
        out["legs"] += first["legs"]
        if first["retried"]:
            out["retried"] = first["retried"]
        if mode == "left" or (not first["ok"] and first["retried"] is None):
            return out                     # 单程: 到哪算哪; 指令没发成/超时/被中止: 原样返回
        if not first["ok"]:
            time.sleep(REVERSE_SETTLE_S)   # 重推仍没到: 照常回原位, 结果照旧记 error
            leg("right", LEG)
            return out
        time.sleep(REVERSE_SETTLE_S)
    leg("right", LEG)
    return out

def job_lift(bus, cancel, args):
    """升降: 默认下降到限位撞停; 给 revs 则按圈数走完自然停"""
    d, revs = args["dir"], args["revs"]
    if args["speed"] is not None:
        bus.set_speed(2, args["speed"])
    if revs is None:
        pulses, tmo, note = (-LIFT_FIXED if d == "down" else LIFT_FIXED), T_LIFT, "到限位"
    else:
        pulses, tmo, note = (-1 if d == "down" else 1) * int(round(revs * 1000)), T_LIFT, f"{revs:g}圈"
    bus.clear_estop(2)
    p0 = bus.read_pos(2)
    if not bus.run_move(2, pulses):
        return {"cmd": "lift", "dir": d, "note": note, "legs": [{"leg": d, "result": "error"}]}
    r = wait_axis(bus, 2, tmo, cancel, guard=_start_guard(pulses))
    p1 = bus.read_pos(2)
    if r["result"] == "limit_pos" and p1 is not None:
        LIFT_REF["top"] = p1          # 撞上限位钉停 = 最高点基准(免动判断用)
    if p0 is not None and p1 is not None:
        r["pulses"] = p1 - p0
    return {"cmd": "lift", "dir": d, "note": note, "legs": [{"leg": d, **r}]}

def job_cycle(bus, cancel, args):
    """联动: 推拉去左限位 → 推拉回右限位 与 升降(默认下降)同时进行, 各自撞限位钉停"""
    ld = args["lift_dir"]
    if args["speed"] is not None:
        bus.set_speed(1, args["speed"])
    if args.get("lift_speed") is not None:      # 不带=沿用驱动器当前值(默认 300)
        bus.set_speed(2, args["lift_speed"])
    out = {"cmd": "cycle", "legs": []}

    first = push_left_leg(bus, cancel, "push_left", args["speed"], args.get("retry_speed"))
    out["legs"] += first["legs"]
    if first["retried"]:
        out["retried"] = first["retried"]
    if not first["ok"]:
        if first["retried"] is not None and not cancel.is_set():
            # 重推仍没到左限位 = 故障: 推杆回原位, **不带动升降**(升降停在原处,
            # 人工清掉卡料/扶正物料后重发这一步即可); 结果记 error, 上层停线报警
            time.sleep(REVERSE_SETTLE_S)
            bus.clear_estop(1)
            if not bus.run_move(1, LEG):
                out["legs"].append({"leg": "push_home", "result": "error"})
            else:
                rh = wait_axis(bus, 1, T_LEG, cancel, guard=_start_guard(LEG))
                if rh["result"] == "timeout":
                    bus.estop(1)                # 回原位超时: 别让它接着跑
                out["legs"].append({"leg": "push_home", **rh})
        return out

    # 第二阶段: 推拉回右限位 与 升降 同时
    p0s = {}
    time.sleep(REVERSE_SETTLE_S)
    bus.clear_estop(1)
    p0s["push_right"] = bus.read_pos(1)
    ok1 = bus.run_move(1, LEG)
    bus.clear_estop(2)
    p0s[f"lift_{ld}"] = bus.read_pos(2)
    ok2 = bus.run_move(2, -LIFT_FIXED if ld == "down" else LIFT_FIXED)
    # 指令没发成的那条腿必须留痕: 老版只在两条都失败时才记, 只失败一条时这条腿
    # 直接从结果里消失, done 仍回 ok=true(推杆没回位也算成功)。2026-11-25 修。
    if not ok1:
        out["legs"].append({"leg": "push_right", "result": "error",
                            "why": "回程指令被拒或无应答"})
    if not ok2:
        out["legs"].append({"leg": f"lift_{ld}", "result": "error",
                            "why": "升降指令被拒或无应答"})
    if not ok1 and not ok2:
        return out
    t0 = time.time()
    pending = {}
    guards, stuck_since, ran = {}, {}, {}
    if ok1:
        pending["push_right"] = 1
        guards["push_right"] = _start_guard(LEG)
    if ok2:
        pending[f"lift_{ld}"] = 2
        guards[f"lift_{ld}"] = _start_guard(-LIFT_FIXED if ld == "down" else LIFT_FIXED)
    while pending and time.time() - t0 < T_LINK:
        if cancel.is_set():
            for a in set(pending.values()):
                bus.estop(a)
            for name in list(pending):
                out["legs"].append({"leg": name, "result": "aborted"})
            return out
        for name, a in list(pending.items()):
            st = bus.read_reg(a, 4)
            if st is None:
                bus.estop(a)
                out["legs"].append({"leg": name, "result": "comms"})
                del pending[name]
            elif st & 0x04:
                ran[name] = True
            else:
                di = bus.read_reg(a, 6)
                g = guards.get(name, 0)
                if g and di is not None and (di & g):
                    # 还压在起点侧限位上: 先给宽限(可能刚下发还没转), 超了=没启动
                    now = time.time()
                    if stuck_since.get(name) is None:
                        stuck_since[name] = now
                    elif now - stuck_since[name] >= GUARD_GRACE_S:
                        out["legs"].append({"leg": name, "result": "error",
                                            "why": "未启动: 仍停在起点侧限位"})
                        del pending[name]
                    continue
                if (not ran.get(name) and time.time() - t0 < START_GRACE_S
                        and not (di is not None and di & 0x06)):
                    continue     # 刚触发, 驱动器可能还没置"运行中"(见 START_GRACE_S): 再等等
                if di is not None and (di & 0x02):
                    r = "limit_pos"
                elif di is not None and (di & 0x04):
                    r = "limit_neg"
                else:
                    r = "position"
                leg = {"leg": name, "result": r, "ms": round((time.time() - t0) * 1000)}
                p1 = bus.read_pos(a)
                if name.startswith("lift_") and r == "limit_pos" and p1 is not None:
                    LIFT_REF["top"] = p1     # 联动升到顶 = 每轮自动重对齐基准
                if p0s.get(name) is not None and p1 is not None:
                    leg["pulses"] = p1 - p0s[name]
                out["legs"].append(leg)
                del pending[name]
        time.sleep(0.05)
    for name in list(pending):        # 超时还没停的
        out["legs"].append({"leg": name, "result": "timeout"})
    return out

JOBS = {"push": job_push, "lift": job_lift, "cycle": job_cycle}
NORM = {"push": norm_push, "lift": norm_lift, "cycle": norm_cycle}

# ================= WebSocket 服务 =================
class Server:
    def __init__(self, bus, loop):
        self.bus = bus
        self.loop = loop
        self.lock = threading.Lock()
        self.cancel = threading.Event()
        self.current = None      # {"id":..,"cmd":..,"t":..} 当前执行中的动作
        self.last_done = None    # 最近一次完成的结果
        self.valve_lock = threading.Lock()
        self.valve_state = None  # 电磁阀: True=通电(吸) False=断电(放) None=未动过

    def status(self):
        with self.lock:
            return {"busy": self.current is not None,
                    "job": dict(self.current) if self.current else None,
                    "last_done": self.last_done,
                    "valve": self.valve_state}

    # ---- 电磁阀: 独立串口即时执行, 不进动作队列(busy 门禁会挡住放料) ----
    def do_valve(self, on, port):
        with self.valve_lock:
            if _VALVE_ON is None:
                raise IOError("dist/valve_min.py 未装载(pyserial/文件缺失)")
            (_VALVE_ON if on else _VALVE_OFF)(port)
            self.valve_state = bool(on)

    # ---- 工作线程: 阻塞执行动作, 结束后把结果推回客户端 ----
    def _run_job(self, req, ws):
        cmd, rid = req["cmd"], req.get("id")
        t0 = time.time()
        try:
            detail = JOBS[cmd](self.bus, self.cancel, req)
        except Exception as e:                        # 兜底: 执行中意外异常也要回结束信号
            detail = {"legs": [{"leg": "?", "result": "error"}], "error": repr(e)}
        done = {"type": "done", "id": rid, "cmd": cmd,
                "ok": "error" not in detail and all(l["result"] in SAFE_END for l in detail.get("legs", [])),
                "ms": round((time.time() - t0) * 1000), **detail}
        with self.lock:
            self.current = None
            self.last_done = done
        try:
            asyncio.run_coroutine_threadsafe(ws.send(json.dumps(done, ensure_ascii=False)), self.loop).result(2)
        except Exception:
            print(f"[{time.strftime('%H:%M:%S')}] 客户端已断开, 动作结果: {done['cmd']} ok={done['ok']}")
        print(f"[{time.strftime('%H:%M:%S')}] 完成 {cmd}#{rid} ok={done['ok']} {done['ms']}ms "
              + " ".join(f"{l['leg']}:{l['result']}"
                         + (f"({l['why']})" if l.get('why') else "")      # 2026-12-09: 带上原因
                         + ("(重推到位)" if l.get('retry') and l['result'] in SAFE_END else "")
                         for l in done.get("legs", [])))

    def start_job(self, req, ws):
        with self.lock:
            if self.current is not None:
                return False
            self.current = {"id": req.get("id"), "cmd": req["cmd"], "t": time.time()}
        self.cancel.clear()
        threading.Thread(target=self._run_job, args=(req, ws), daemon=True).start()
        return True

    # ---- ws 消息处理(事件循环里, 串口操作丢线程池避免卡住收消息) ----
    async def handle(self, ws):
        try:                                    # 串口读丢线程池, 不卡收消息
            snap = await self.loop.run_in_executor(
                None, lift_at, self.bus, LIFT_MID_REVS)
        except Exception:
            snap = None
        await ws.send(json.dumps(
            {"type": "hello", **({"lift": snap} if snap else {}), **self.status()},
            ensure_ascii=False))
        try:
            async for raw in ws:
                try:
                    req = json.loads(raw)
                    if not isinstance(req, dict) or "cmd" not in req:
                        raise ValueError
                except ValueError:
                    await ws.send(json.dumps({"type": "error", "code": "bad_json"}))
                    continue
                cmd, rid = req["cmd"], req.get("id")
                if cmd == "status":
                    try:
                        snap = await self.loop.run_in_executor(
                            None, lift_at, self.bus, LIFT_MID_REVS)
                    except Exception:
                        snap = None
                    await ws.send(json.dumps(
                        {"type": "status", "id": rid,
                         **({"lift": snap} if snap else {}), **self.status()},
                        ensure_ascii=False))
                elif cmd == "stop":
                    self.cancel.set()
                    await self.loop.run_in_executor(None, lambda: (self.bus.stop(1), self.bus.stop(2)))
                    await ws.send(json.dumps({"type": "ack", "id": rid, "cmd": "stop"}, ensure_ascii=False))
                elif cmd == "valve":
                    on = req.get("on")
                    port = str(req.get("port", "C")).upper()
                    if not isinstance(on, bool):
                        await ws.send(json.dumps({"type": "error", "id": rid, "code": "bad_args",
                                                  "msg": "on 必须是 true/false"}, ensure_ascii=False))
                        continue
                    if port not in ("C", "U"):
                        await ws.send(json.dumps({"type": "error", "id": rid, "code": "bad_args",
                                                  "msg": "port 只能是 C/U"}, ensure_ascii=False))
                        continue
                    await ws.send(json.dumps({"type": "ack", "id": rid, "cmd": "valve"},
                                              ensure_ascii=False))
                    t0 = time.time()
                    try:
                        await self.loop.run_in_executor(None, self.do_valve, on, port)
                        done = {"type": "done", "id": rid, "cmd": "valve", "ok": True,
                                "ms": round((time.time() - t0) * 1000),
                                "on": on, "port": port}
                    except Exception as e:            # 继电器无应答/串口异常 → ok=false
                        done = {"type": "done", "id": rid, "cmd": "valve", "ok": False,
                                "ms": round((time.time() - t0) * 1000),
                                "on": on, "port": port, "error": repr(e)}
                    print(f"[{time.strftime('%H:%M:%S')}] 电磁阀{'通电(吸)' if on else '断电(放)'}"
                          f"#{rid} {port}通道 ok={done['ok']} {done['ms']}ms")
                    await ws.send(json.dumps(done, ensure_ascii=False))
                elif cmd in JOBS:
                    try:
                        args = NORM[cmd](req)         # 参数校验, 不合法直接回 bad_args
                    except ValueError as e:
                        await ws.send(json.dumps({"type": "error", "id": rid, "code": "bad_args", "msg": str(e)},
                                                  ensure_ascii=False))
                        continue
                    job_req = {"id": rid, "cmd": cmd, **args}
                    # ── 免动秒过(skip_if_at): 只在空闲时判, 不占 busy 不起线程 ──
                    sk = args.get("skip_if_at") if cmd == "lift" else None
                    if sk:
                        with self.lock:
                            idle = self.current is None
                        if idle:
                            mid = (args["revs"] if sk == "middle"
                                   and args["revs"] is not None else None)
                            snap = await self.loop.run_in_executor(
                                None, lift_at, self.bus, mid)
                            hit = snap["at_top"] if sk == "top" else snap["at_middle"]
                            if hit:            # 已在目标位: 直接回 done, 不动机构
                                done = {"type": "done", "id": rid, "cmd": "lift",
                                        "ok": True, "ms": 0,
                                        "dir": args["dir"], "note": "skip",
                                        "legs": [{"leg": "skip",
                                                  "result": f"already_at_{sk}", "ms": 0}],
                                        "lift": snap}
                                with self.lock:
                                    self.last_done = done
                                await ws.send(json.dumps({"type": "ack", "id": rid,
                                                          "cmd": "lift"}, ensure_ascii=False))
                                await ws.send(json.dumps(done, ensure_ascii=False))
                                print(f"[{time.strftime('%H:%M:%S')}] 免动 lift#{rid} "
                                      f"skip_if_at={sk} → already_at_{sk} "
                                      f"(pos={snap['pos']} top_ref={snap['top_ref']})")
                                continue
                    if self.start_job(job_req, ws):
                        await ws.send(json.dumps({"type": "ack", "id": rid, "cmd": cmd}, ensure_ascii=False))
                        print(f"[{time.strftime('%H:%M:%S')}] 受理 {cmd}#{rid} {args}")
                    else:
                        await ws.send(json.dumps({"type": "error", "id": rid, "code": "busy",
                                                  "hint": "上一动作未结束, 不排队, 稍后重试"}, ensure_ascii=False))
                else:
                    await ws.send(json.dumps({"type": "error", "id": rid, "code": "bad_cmd"}, ensure_ascii=False))
        except websockets.exceptions.ConnectionClosed:
            pass                                       # 客户端异常断开属正常, 不刷堆栈

async def main():
    port = int(sys.argv[1]) if len(sys.argv) > 1 else WS_PORT
    dev = find_serial_port()
    if not dev:
        print("没找到 USB转485 串口"); sys.exit(1)
    bus = Bus(dev)
    print(f"串口: {dev} @ {BAUD}")
    if bus.read_reg(1, 4) is None or bus.read_reg(2, 4) is None:
        print("!! 有驱动器无应答, 检查: 两台通电 / 拨码站号(推拉SW1=ON, 升降SW2=ON) / A-B线序")
        bus.s.close(); sys.exit(1)
    fails = bus.init_drives(PUSH_SPEED, LIFT_SPEED)
    print(f"两台驱动器在线, 已初始化 (推拉 {PUSH_SPEED} / 升降 {LIFT_SPEED} r/min)")
    # 只打日志不拦截: 回读速度寄存器(0x36), 确认速度真的写进去了
    rd = {a: bus.read_reg(a, 0x36) for a in (1, 2)}
    want = {1: PUSH_SPEED, 2: LIFT_SPEED}
    bad = [f"站{a} 回读 {rd[a]}(设定 {want[a]})" for a in (1, 2)
           if rd[a] is not None and rd[a] != want[a]]
    print(f"参数写入: {'全部有应答' if not fails else '!! 无应答 ' + ', '.join(fails)}"
          f" · 速度回读 推拉={'不可读' if rd[1] is None else rd[1]}"
          f" 升降={'不可读' if rd[2] is None else rd[2]} r/min"
          + (f"  !! 与设定不符: {', '.join(bad)}, 建议重启本服务" if bad else ""))

    loop = asyncio.get_running_loop()
    srv = Server(bus, loop)
    async with websockets.serve(srv.handle, WS_HOST, port, max_size=4096):
        print(f"WebSocket 接口已启动: ws://<本机IP>:{port}  (Ctrl-C 退出)")
        await asyncio.Future()

if __name__ == "__main__":
    try:
        asyncio.run(main())
    except KeyboardInterrupt:
        print("\n退出")
