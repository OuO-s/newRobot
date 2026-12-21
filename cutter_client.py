# -*- coding: utf-8 -*-
"""
cutter_client.py — 裁剪机构(推杆+升降台)websocket 客户端
================================================================
对接 Jetson 172.28.31.127 /ssd/control/ws_control.py
(ws://<jetson>:8765, JSON over WebSocket, 无鉴权仅限内网)。

协议摘要(完整见 Jetson 端源码头注释):
  请求: {"id":N, "cmd":"push","mode":"cycle|left|right"[,"speed"]}
        {"id":N, "cmd":"lift","dir":"down|up"[,"revs":圈数][,"speed"]
                 [,"skip_if_at":"top"|"middle"]}
        {"id":N, "cmd":"cycle"[,"lift_dir":"down|up"]}   ← 联动
        {"id":N, "cmd":"stop"} / {"id":N, "cmd":"status"} / {"id":N,"cmd":"valve"}
  响应: hello(连上即发,带状态) → ack(受理) → done(动作完成,带 ok+legs)
        / error(busy|bad_cmd|bad_args|bad_json)
  服务器每次只执行一个动作,不排队;动作独立于连接执行到底并把结果
  留底在 last_done —— 断线后可 reconnect + status 对账恢复。

线程模型: websockets 是异步库,这里起一条后台事件循环线程,对外全部
同步阻塞接口(流水线臂线程直接调);所有发送经锁串行化。

CutterFlow = 面向流水线的高层封装(升降回中/推切联动/异步推切),
支持 sim=True 纯本地模拟(不连真机,写代码调试用)。
"""
from __future__ import annotations

import asyncio
import json
import threading
import time

try:                                   # websockets>=13 新客户端实现
    from websockets.asyncio.client import connect as _ws_connect
except ImportError:                    # 旧版
    from websockets import connect as _ws_connect  # type: ignore

import websockets


class CutterError(RuntimeError):
    """裁剪机构通讯/执行失败(面向用户的消息)。"""


class CutterAborted(CutterError):
    """等待动作完成期间流水线被软停/停线 —— 转成 _Abort,不算失败。"""


class CutterStall(CutterError):
    """推杆去程没推到左限位(丢步/被卡),且没救回来(2026-12-09)。
    驱动器是开环步进(OL57-R 无编码器): 负载超过该转速下的力矩就丢步, 把脉冲发完
    "自然停", 自己不知道。Jetson 收到去程"没到左限位"会先降速重推一次。
    属性(挂起/恢复机制用):
      lift_moved   False = Jetson 新版: 重推仍不到 → 抛出时**推杆已自动回原位、
                   本轮升降腿没执行**(推①后托盘仍在中间点 / 推②后托盘仍在最低点),
                   「继续」重发这一推即可;
                   True  = Jetson 旧版(网页侧兜底识别): 联动已走完, 升降已动过
      retry_speed  重推用的速度 r/min(旧版 None)
      raw          Jetson 的 done 回包"""

    def __init__(self, msg: str, *, lift_moved: bool,
                 retry_speed=None, raw: dict | None = None):
        super().__init__(msg)
        self.lift_moved = bool(lift_moved)
        self.retry_speed = retry_speed
        self.raw = raw


# Jetson 新版去程腿 error 时 why 里必含这几个字(见 ws_control.py STALL_WHY)
STALL_WHY_MARK = "没到左限位"
# 重推速度百分比的允许范围、推速配 0 时 Jetson 的默认推速(与 flow_store 同值)
RETRY_PCT_MIN, RETRY_PCT_MAX = 10.0, 100.0
JETSON_PUSH_SPEED = 1200.0


# 每条腿怎么停的中文分型(排障用,与 Jetson 端 ws_test_client 一致)
LEG_CN = {
    "limit_neg": "撞负向限位钉停(左/下)",
    "limit_pos": "撞正向限位钉停(右/上)",
    "position": "走完脉冲自然停",
    "already_at_top": "已在最高点·免动",
    "already_at_middle": "已在中间点·免动",
    "aborted": "被stop中止",
    "timeout": "等待超时!!",
    "comms": "通讯丢失!!",
    "error": "指令失败!!",
}


def _legs_cn(done: dict) -> str:
    out = []
    for l in done.get("legs", []):
        s = f"{l.get('leg')}:{LEG_CN.get(l.get('result'), l.get('result'))}"
        if l.get("why"):
            s += f"({l['why']})"                       # Jetson 给的原因(未启动/丢步…)
        elif l.get("retry") and l.get("result") in ("limit_neg", "limit_pos"):
            s += "(降速重推到位)"
        out.append(s)
    return " ".join(out) or "?"


class CutterWS:
    """单连接 websocket 客户端(线程安全,懒连接,断线由调用方恢复)。
    并发模型: _lock 只保护连接管理/收发记账(毫秒级),等待 ack/done
    一律在锁外 —— 多线程(推杆等待线程/升降线程/左臂阀指令)可同时
    在一条连接上并发收发,互不阻塞(2026-11-20 修,此前 wait/_request
    跨整个动作等待持锁,阀指令被拖到机构动作结束才发出去)。"""

    # wait() 里 done 迟迟未到时,每隔这么久在同连接上主动问一次
    # last_done 对账(2026-11-17 实测: 网络黑洞把 done 帧吞掉,TCP 重传
    # 67s 后才送到,期间臂在 A2 点2 干等 —— 主动对账 ≤10s 就能收回)
    POLL_DONE_S = 10.0

    def __init__(self):
        self._lock = threading.RLock()
        self._loop: asyncio.AbstractEventLoop | None = None
        self._ws = None
        self._send_lock: asyncio.Lock | None = None   # loop 内串行化发送
        self._url: str | None = None
        self._seq = 0
        self._pending: dict[int, dict] = {}           # id → {ev,msg,acked}
        self.hello: dict | None = None                # 最近一次连接的 hello

    # ------------------------------------------------------------ 连接管理
    def _ensure_loop(self):
        if self._loop is not None and not self._loop.is_closed():
            return
        started = threading.Event()

        def _run():
            loop = asyncio.new_event_loop()
            asyncio.set_event_loop(loop)
            self._loop = loop
            started.set()
            try:
                loop.run_forever()
            finally:
                loop.close()

        threading.Thread(target=_run, daemon=True,
                         name="cutter-ws-loop").start()
        if not started.wait(3.0):
            raise CutterError("裁剪 websocket 后台线程起不来")

    @property
    def connected(self) -> bool:
        return self._ws is not None

    def connect(self, url: str, timeout: float = 5.0) -> dict:
        """连接(同 URL 已连=幂等返回 hello),返回服务端 hello 状态。"""
        with self._lock:
            if self._ws is not None and url == self._url:
                return self.hello or {}
            self._ensure_loop()
            if self._ws is not None:                  # 换 URL:先弃旧连接
                self._close_ws_quiet()
            fut = asyncio.run_coroutine_threadsafe(
                self._connect(url, timeout), self._loop)
            try:
                ws, hello = fut.result(timeout + 2.0)
            except CutterError:
                raise
            except Exception as e:                    # noqa: BLE001
                raise CutterError(f"裁剪机构连接失败 {url} ({e})") from e
            self._ws, self._url, self.hello = ws, url, hello
            self._send_lock = asyncio.Lock()
            asyncio.run_coroutine_threadsafe(self._reader(ws), self._loop)
            return hello

    async def _connect(self, url: str, timeout: float):
        try:
            ws = await _ws_connect(url, open_timeout=timeout,
                                   ping_interval=20, ping_timeout=20,
                                   close_timeout=1, max_size=65536)
            hello = json.loads(await asyncio.wait_for(ws.recv(), timeout))
            if hello.get("type") != "hello":
                raise CutterError(f"首包不是 hello: {hello}")
            return ws, hello
        except CutterError:
            raise
        except Exception as e:                        # noqa: BLE001
            raise CutterError(f"裁剪机构不可达 {url} ({type(e).__name__})") from e

    async def _reader(self, ws):
        """收消息线程任务: 按 id 分发;连接断开时清掉 self._ws。"""
        try:
            async for raw in ws:
                try:
                    msg = json.loads(raw)
                except ValueError:
                    continue
                p = self._pending.get(msg.get("id"))
                if p is None:
                    continue
                t = msg.get("type")
                if t == "ack":
                    p["acked"] = True
                elif t in ("done", "error", "status"):
                    p["msg"] = msg
                    p["ev"].set()
        except Exception:                             # noqa: BLE001
            pass                                      # 断线:wait() 会走恢复
        finally:
            if self._ws is ws:
                self._ws = None

    def _close_ws_quiet(self):
        ws = self._ws
        self._ws = None
        if ws is not None and self._loop is not None:
            try:
                asyncio.run_coroutine_threadsafe(ws.close(), self._loop) \
                    .result(1.0)
            except Exception:                         # noqa: BLE001
                pass

    def close(self):
        with self._lock:
            self._close_ws_quiet()
            self._url = None

    # ------------------------------------------------------------ 收发
    def _register(self) -> dict:
        with self._lock:                              # _seq/_pending 记账
            self._seq += 1
            rid = self._seq
            p = {"ev": threading.Event(), "msg": None, "acked": False}
            self._pending[rid] = p
        return rid, p

    def _send(self, payload: dict):
        with self._lock:                              # 快照连接,防中途换线
            ws, loop, slock = self._ws, self._loop, self._send_lock
        if ws is None:
            raise CutterError("裁剪机构未连接")

        async def _do():
            if slock is None:
                raise CutterError("连接正在重建,稍后重试")
            async with slock:
                await ws.send(json.dumps(payload, ensure_ascii=False))

        try:
            asyncio.run_coroutine_threadsafe(_do(), loop).result(3.0)
        except CutterError:
            raise
        except Exception as e:                        # noqa: BLE001
            raise CutterError(f"裁剪指令发送失败(连接断开?) {e}") from e

    def _request(self, cmd: str, args: dict, timeout: float,
                 ack_only: bool = False, abort_cb=None) -> dict:
        """发一条指令并等回复。ack_only=True: 收到 ack 即返回(stop 用)。
        否则等 done/error/status 之一,返回该消息。
        锁只盖注册+发送(毫秒级),等回复在锁外 —— 否则一个线程等长
        动作 done 期间会把整条连接锁住,别的线程(如左臂阀指令)发不出
        去(2026-11-20 实测: 阀回包被推②/降Mid拖到动作结束+0.9s 即此)。"""
        rid = None
        try:
            with self._lock:
                rid, p = self._register()
                self._send({"id": rid, "cmd": cmd, **args})
            deadline = time.time() + timeout
            while True:
                if abort_cb and abort_cb():
                    raise CutterAborted("软停:等待裁剪机构期间中断")
                if p["ev"].wait(0.1):
                    return p["msg"]
                if p["acked"] and ack_only:
                    return {"type": "ack", "id": rid, "cmd": cmd}
                if time.time() > deadline:
                    raise CutterError(
                        f"裁剪指令 {cmd} 等待响应超时 {timeout:g}s"
                        "(连接断开或服务器无应答)")
        finally:
            if rid is not None:
                self._pending.pop(rid, None)

    # ------------------------------------------------------------ 公开接口
    def status(self, url: str, timeout: float = 3.0) -> dict:
        with self._lock:
            self.connect(url, timeout=min(timeout, 5.0))
        out = self._request("status", {}, timeout)
        if out.get("type") == "error":
            raise CutterError(f"status 失败: {out}")
        return out

    def stop(self, url: str, timeout: float = 3.0) -> dict:
        with self._lock:
            self.connect(url, timeout=min(timeout, 5.0))
        return self._request("stop", {}, timeout, ack_only=True)

    def run(self, url: str, cmd: str, timeout: float, args: dict | None = None,
            abort_cb=None) -> dict:
        """发运动指令并阻塞到 done。返回 done 消息(ok 由调用方检查)。"""
        args = args or {}
        with self._lock:
            self.connect(url, timeout=5.0)
        out = self._request(cmd, args, timeout, abort_cb=abort_cb)
        if out.get("type") == "error":
            raise CutterError(f"裁剪指令 {cmd} 被拒: {out.get('code')}"
                              f"({out.get('hint') or out.get('msg') or ''})")
        return out

    def begin(self, url: str, cmd: str, args: dict | None = None,
              ack_timeout: float = 4.0, abort_cb=None) -> int:
        """发运动指令,等到 ack(受理)即返回 —— 完成消息由 wait() 收。
        (等 ack 也在锁外: 网络黑洞吞帧时不能把连接锁住几秒)"""
        args = args or {}
        rid = None
        try:
            with self._lock:
                self.connect(url, timeout=5.0)
                rid, p = self._register()
                self._send({"id": rid, "cmd": cmd, **args})
            deadline = time.time() + ack_timeout
            while True:
                if abort_cb and abort_cb():
                    raise CutterAborted("软停:等待裁剪机构受理期间中断")
                if p["ev"].wait(0.05):
                    msg = p["msg"]
                    if msg.get("type") == "error":
                        raise CutterError(
                            f"裁剪指令 {cmd} 被拒: {msg.get('code')}")
                    return rid                     # 受理前就完成了(少见)
                if p["acked"]:
                    return rid
                if time.time() > deadline:
                    raise CutterError(f"裁剪指令 {cmd} 无受理响应"
                                      "(连接断开?)")
        except BaseException:
            if rid is not None:
                self._pending.pop(rid, None)
            raise

    def wait(self, url: str, handle: int, timeout: float,
             abort_cb=None) -> dict:
        """等 begin() 那条指令的 done。断线时重连对账恢复;
        done 迟迟不到(连接还活着=网络黑洞吞帧,TCP 重传分钟级)时,
        每 POLL_DONE_S 秒主动问一次 last_done 提前收回结果。
        **等待全程不持锁**(2026-11-20 修): 旧版把整个轮询循环关在
        _lock 里,等推②/降Mid的线程会锁住连接 5~12s,左臂阀指令在
        run() 拿锁处被堵到动作结束 —— 每轮白等 ~11s 的元凶。"""
        with self._lock:
            p = self._pending.get(handle)
        if p is None:
            raise CutterError(f"裁剪动作#{handle} 不存在或已收尾")
        deadline = time.time() + timeout
        next_poll = time.time() + self.POLL_DONE_S
        while True:
            if abort_cb and abort_cb():
                raise CutterAborted("软停:等待裁剪动作完成期间中断")
            if p["ev"].wait(0.25):
                msg = p["msg"]
                if msg.get("type") == "error":
                    raise CutterError(f"裁剪动作#{handle} 失败: "
                                      f"{msg.get('code')}")
                self._pending.pop(handle, None)
                return msg
            if self._ws is None:                  # 连接断了 → 恢复
                return self._recover(url, handle,
                                     max(10.0, deadline - time.time()),
                                     abort_cb)
            if time.time() >= next_poll:          # done 晚点 → 主动对账
                next_poll = time.time() + self.POLL_DONE_S
                ld = self._poll_last_done(handle)
                if ld is not None:
                    self._pending.pop(handle, None)
                    return ld
            if time.time() > deadline:
                raise CutterError(f"裁剪动作#{handle} 超时 {timeout:g}s"
                                  " —— 机构状态未知,停线人工确认")

    def _poll_last_done(self, handle: int) -> dict | None:
        """同一连接发一条 status,用服务端留底的 last_done 对账未到的
        done。3s 无回复=黑洞还没过去,返回 None 继续等;对得上就当
        done 收到(服务端动作独立于连接执行完并留底,结果等价)。"""
        try:
            rid, sp = self._register()
            try:
                self._send({"id": rid, "cmd": "status"})
                if not sp["ev"].wait(3.0):
                    return None
                st = sp["msg"]
                if st.get("type") != "status":
                    return None
                ld = st.get("last_done") or {}
                if ld.get("id") == handle and ld.get("type") == "done":
                    return ld
            finally:
                self._pending.pop(rid, None)
        except Exception:                             # noqa: BLE001
            return None
        return None

    def _recover(self, url: str, handle: int, timeout: float,
                 abort_cb=None) -> dict:
        """断线恢复: 重连 → 轮询 busy → 用 last_done 对账本条动作结果。
        (服务器动作独立于连接执行完并留底,所以断线≠结果丢失)"""
        self._pending.pop(handle, None)
        t0 = time.time()
        said = False
        while time.time() - t0 < timeout:
            if abort_cb and abort_cb():
                raise CutterAborted("软停:裁剪机构断线恢复期间中断")
            try:
                st = self.status(url, timeout=3.0)
            except CutterError:
                if not said:
                    said = True
                time.sleep(1.0)                       # 服务端还没起来,再试
                continue
            if not st.get("busy"):
                ld = st.get("last_done") or {}
                if ld.get("id") == handle:
                    return ld
                raise CutterError(
                    f"裁剪动作#{handle} 结果丢失(last_done.id="
                    f"{ld.get('id')}) —— 人工确认机构状态后再启动")
            time.sleep(0.5)
        raise CutterError("裁剪机构断线恢复超时(动作可能仍在执行)"
                          " —— 人工确认后再启动")


# ============================================================
# 流水线语义高层封装
# ============================================================
class CutterFlow:
    """cfg = flow_config 顶层 "cutter" 节; log = callable(str) 记流水线日志。

    高层动作(全部阻塞到 Jetson 回 done,ok=False 抛错停线):
      lift_home_top()     流程回零=升到最高;已在顶(DI上限位)免动秒过
      lift_lowest()       升降降到最低(撞下限位钉停)
      lift_middle()       升降从最高点下降 middle_revs 圈 = 中间点
                          (与手动台 double_control_linux.py 按键4同义:
                          LIFT_DEF_REVS=11 默认;每轮第2推联动升到上限位
                          重新对齐基准,圈数走脉冲自然停,无累积误差);
                          已在中间点(基准跟踪判中)免动秒过
      lift_highest()      升到最高但**不带免动判断**(手动按钮/标定用:
                          手动台动过升降后,靠这一次撞顶重建 top_ref 基准)
      lift_revs(dir,n)    按圈数步进(标定中间点用)
      push_cycle(lift_dir) 推杆往返(去左限位=剪切,回右限位);
                          lift_dir="down"/"up" = 回程同时升降降/升到限位
                          (手动台按键7/8 = 联动1/联动2)
      begin_push_cycle(lift_dir) + wait(tok)
                          异步版: 受理即返回,期间臂可去吸下一摞
      valve(on, port)    吸盘电磁阀通/断(独立继电器串口,不受 busy 门禁)
      速度:  cfg.push_speed_rpm → 推杆; cfg.lift_speed_rpm(0=沿用 Jetson 的值,
             服务启动写默认 300)→ 升降,随每条 lift 指令和 cycle 的 lift_speed 下发
             (2026-11-26;旧版 Jetson 不认 cycle.lift_speed,靠每轮轮首 lift_middle
             先把升降速度寄存器写好,联动腿沿用寄存器值)
    时序对应(2026-11-11 流水线3 编排):
      [启动回零: 升到最高] →
      第1摞放下 → (等右臂取走上轮) → 升降↓middle_revs→中间点 →
      begin_push_cycle("down")(剪切第1摞,回程升降降到最低)
      [左臂同时吸第2摞回放料区上方] → wait(推回+升降已到最低)
      → 放第2摞 → push_cycle("up")(剪切第2摞,回程升降升到最高)
      → 置 FILLED,右臂从最高点夹取两摞
    """

    def __init__(self, cfg: dict, log=None):
        self.cfg = cfg or {}
        self.log = log or (lambda s: None)
        self.sim = bool(self.cfg.get("sim"))
        self.url = self.cfg.get("ws_url") or "ws://172.28.31.127:8765"
        self._sim_t0 = None
        if not self.sim:
            self.ws = CutterWS()
        else:
            self.ws = None

    # ------------------------------------------------------------ 基础
    @property
    def _t_push(self) -> float:
        return float(self.cfg.get("push_timeout_s", 90.0))

    @property
    def _t_lift(self) -> float:
        return float(self.cfg.get("lift_timeout_s", 60.0))

    @property
    def _t_valve(self) -> float:
        return float(self.cfg.get("valve_timeout_s", 8.0))

    def _check(self, done: dict, what: str) -> dict:
        self._stall_guard(done)            # 去程丢步(没到左限位)→ CutterStall, 先于通用判定
        if not done.get("ok", False):
            raise CutterError(f"裁剪[{what}] 未安全完成: {_legs_cn(done)}"
                              f"(raw={done})")
        self.log(f"裁剪[{what}] 完成 {done.get('ms')}ms · {_legs_cn(done)}")
        return done

    def _stall_guard(self, done: dict) -> None:
        """推杆去程腿没到左限位 → 抛 CutterStall(2026-12-09)。开环驱动器把脉冲发完
        "自然停"= 丢步/被卡/左限位没触发, 流水线原先当成功接着走(12-08 有 9 次没推到底)。
          Jetson 新版: 已降速重推仍不到 → 腿是 error + why → CutterStall(lift_moved=False);
                       重推到位(done.retried.ok) → 不抛, 记一行 ⚠
          Jetson 旧版: ok=True 但去程腿是 position → CutterStall(lift_moved=True)
        只看去程腿(push_left / left): 升降腿的 position 是触发后读早了的误标, 不算。"""
        legs = done.get("legs") or []
        fix = ("请检查推剪处是否卡料、托盘上的料是否端正, 清除后点「继续」重发这一推")
        for leg in legs:
            if not isinstance(leg, dict) or leg.get("leg") not in ("push_left", "left"):
                continue
            res = leg.get("result")
            rt = leg.get("retry") if isinstance(leg.get("retry"), dict) else None
            if res == "error" and STALL_WHY_MARK in str(leg.get("why") or ""):
                rs = (rt or {}).get("speed")
                raise CutterStall(
                    f"推杆去程没到左限位(丢步或被卡), 降速 {rs if rs is not None else '?'} r/min "
                    f"重推仍未到 —— 推杆已回原位、本轮升降没动。{fix}",
                    lift_moved=False, retry_speed=rs, raw=done)
            if res == "position" and done.get("ok", False):
                raise CutterStall(
                    "推杆去程没到左限位(丢步、被卡或左限位没触发), 脉冲走完仍没推到底"
                    f" —— 本轮联动已走完(推杆已回原位, 升降已动)。{fix}",
                    lift_moved=True, retry_speed=None, raw=done)
        rt = done.get("retried")
        if isinstance(rt, dict) and rt.get("ok"):
            self.log(f"⚠ 推杆去程第一次没到左限位, 已降速 {rt.get('speed')} r/min "
                     "重推到位 —— 剪切阻力偏大或推速偏高, 建议把推速降到 1200 左右")

    def _retry_speed(self):
        """去程丢步后的重推速度 r/min = 推速 × cfg.retry_speed_pct(推速配 0 时按 Jetson
        默认 1200)。百分比没配/不合法, 或算出来不在 10~3000 → None(不带, Jetson 用
        自己的默认 = 原速的 50%)。"""
        raw = self.cfg.get("retry_speed_pct")
        if raw is None:
            return None
        try:
            pct = float(raw)
        except (TypeError, ValueError):
            return None
        if not (RETRY_PCT_MIN <= pct <= RETRY_PCT_MAX):
            return None
        v = int(round((self._push_speed() or JETSON_PUSH_SPEED) * pct / 100.0))
        return v if 10 <= v <= 3000 else None

    def _sim_sleep(self, what: str, s: float):
        self.log(f"裁剪[SIM][{what}] 模拟执行 {s:g}s")
        time.sleep(s)

    # ------------------------------------------------------------ 状态/急停
    def status(self) -> dict:
        if self.sim:
            return {"type": "status", "busy": False, "sim": True}
        return self.ws.status(self.url)

    def stop(self) -> dict:
        """全停/中止当前动作(随时可发)。失败不抛(急停路径)。"""
        if self.sim:
            self.log("裁剪[SIM] stop")
            return {"type": "ack", "cmd": "stop", "sim": True}
        try:
            out = self.ws.stop(self.url)
            self.log("裁剪: 已发全停(stop)")
            return out
        except CutterError as e:
            self.log(f"裁剪: stop 发送失败({e})")
            return {"type": "error", "error": str(e)}

    def close(self):
        if self.ws is not None:
            self.ws.close()

    # ------------------------------------------------------------ 电磁阀(吸盘)
    def valve(self, on: bool, port: str = "C", abort_cb=None) -> dict:
        """吸盘电磁阀通/断电(2026-11-13 硬件已接)。

        走 Jetson ws "valve" 指令 → dist/valve_min.py → USB-485 继电器
        (BESTEP 双路,port C=通道1/U=通道2)→ AirTAC 4V210-08 单电控阀。
        通电=阀换向(吸),断电=弹簧复位(放,物料自由落体)。
        即时执行不受 busy 门禁(推杆动作期间也要能放料);继电器无应答
        → done.ok=false → 这里抛 CutterError → 流水线停线(该吸没吸/
        该放没放都不能静默继续)。"""
        if self.sim:
            self.log(f"裁剪[SIM] 电磁阀{'通电(吸)' if on else '断电(放)'}"
                     f" {port}通道")
            return {"ok": True, "sim": True, "on": bool(on)}
        return self._check(
            self.ws.run(self.url, "valve", self._t_valve,
                        {"on": bool(on), "port": str(port).upper()},
                        abort_cb=abort_cb),
            f"电磁阀{'通电(吸)' if on else '断电(放)'}")

    # ------------------------------------------------------------ 运动
    def lift_lowest(self, abort_cb=None) -> dict:
        if self.sim:
            self._sim_sleep("升降→最低", 2.0)
            return {"ok": True, "sim": True}
        return self._check(
            self.ws.run(self.url, "lift", self._t_lift, self._lift_args("down"),
                        abort_cb=abort_cb), "升降→最低")

    def lift_highest(self, abort_cb=None) -> dict:
        """升降升到最高(撞上限位钉停)—— 手动按钮用。不带 skip_if_at:
        手动台动过升降后,靠这一次撞顶重建 Jetson 端 top_ref 基准。"""
        if self.sim:
            self._sim_sleep("升降→最高", 2.5)
            return {"ok": True, "sim": True}
        return self._check(
            self.ws.run(self.url, "lift", self._t_lift, self._lift_args("up"),
                        abort_cb=abort_cb), "升降→最高")

    def lift_home_top(self, abort_cb=None) -> dict:
        """流程启动回零=升到最高;已在顶(DI 上限位,物理可信)则秒过不动。
        手动标定/重建基准请用 lift_highest(必撞顶)。"""
        if self.sim:
            self._sim_sleep("升降→最高", 2.5)
            return {"ok": True, "sim": True}
        return self._check(
            self.ws.run(self.url, "lift", self._t_lift,
                        self._lift_args("up", {"skip_if_at": "top"}),
                        abort_cb=abort_cb), "升降→最高")

    def lift_revs(self, direction: str, revs: float, abort_cb=None) -> dict:
        """按圈数走(自然停,不撞限位)—— 标定中间点用手动步进。"""
        if self.sim:
            self._sim_sleep(f"升降{direction} {revs:g}圈", 1.0)
            return {"ok": True, "sim": True}
        return self._check(
            self.ws.run(self.url, "lift", self._t_lift,
                        self._lift_args(direction, {"revs": abs(float(revs))}),
                        abort_cb=abort_cb), f"升降{direction}{revs:g}圈")

    def lift_middle(self, abort_cb=None) -> dict:
        """升降 → 中间点 = 从最高点下降 middle_revs 圈(脉冲自然停)。
        基准保证: 每轮第2推 push_cycle("up") 回程把升降撞上限位钉停,
        之后右臂才来取料(EMPTY),所以本动作出发时必在最高点 —— 与手动台
        「按键6 升到上限位 → 按键4 下降 N 圈」同一套用法。
        skip_if_at=middle: 已在中间点(基准跟踪判中)则秒过不动 —— 免掉
        流程重启后的回零+下降空跑(信任边界见 INTEGRATION §4)。"""
        revs = float(self.cfg.get("middle_revs", 11.0))
        if self.sim:
            self._sim_sleep(f"升降↓{revs:g}圈→中间点", 1.5)
            return {"ok": True, "sim": True}
        done = self.ws.run(self.url, "lift", self._t_lift,
                           self._lift_args("down", {"revs": revs,
                                                    "skip_if_at": "middle"}),
                           abort_cb=abort_cb)
        out = self._check(done, f"升降↓{revs:g}圈→中间点")
        for leg in done.get("legs", []):        # 圈数走完应是"自然停"
            if leg.get("result") == "limit_neg":
                self.log(f"⚠ 升降到中间点时撞了下限位钉停:"
                         f"middle_revs={revs:g} 圈过大或基准不在最高点"
                         " —— 核对圈数后重跑")
        return out

    def _push_speed(self):
        """推杆速度 r/min(cfg.push_speed_rpm; 0/缺省=不带,服务端默认1200)。
        只作用于推杆(cycle 的 speed 也只写站1);升降速度另见 _lift_speed。"""
        try:
            v = float(self.cfg.get("push_speed_rpm") or 0)
        except (TypeError, ValueError):
            return None
        return v if v >= 10 else None

    @property
    def _lift_speed(self):
        """升降速度 r/min(cfg.lift_speed_rpm; 0/缺省=不带 → 沿用 Jetson 服务端
        里的值,服务启动时写默认 300)。只写升降驱动器(站2)。
        ⚠ 实测 >300 会堵转 —— 配置校验处已限 10~600,网页超 300 有提醒。
        (2026-11-26 网页可调;此前升降恒 300 不可调)"""
        try:
            v = float(self.cfg.get("lift_speed_rpm") or 0)
        except (TypeError, ValueError):
            return None
        return v if 10.0 <= v <= 600.0 else None      # 超 600(配置被手改)不下发

    def _lift_args(self, direction: str, extra: dict | None = None) -> dict:
        """lift 指令参数: 方向 [+ 圈数/免动判断] + (配了才带)升降速度。"""
        a = {"dir": direction, **(extra or {})}
        v = self._lift_speed
        if v is not None:
            a["speed"] = v
        return a

    def push_cycle(self, lift_dir: str | None = None,
                   abort_cb=None) -> dict:
        """推杆往返一次(去=剪切,回=复位)。lift_dir 给 down/up 时,
        回程同时升降降/升到限位(Jetson 端 cycle 联动)。"""
        args = {} if lift_dir is None else {"lift_dir": lift_dir}
        spd = self._push_speed()
        if spd is not None:
            args["speed"] = spd
        rspd = self._retry_speed()            # 去程丢步后的重推速度(2026-12-09; 旧版 Jetson 忽略)
        if rspd is not None:
            args["retry_speed"] = rspd
        if lift_dir is not None:              # 带升降腿才带升降速度(2026-11-26)
            lv = self._lift_speed
            if lv is not None:
                args["lift_speed"] = lv
        name = "推杆往返" if lift_dir is None else f"推杆往返·联动升降{lift_dir}"
        if self.sim:
            self._sim_sleep(f"{name}@{spd:g}rpm" if spd else name, 3.0)
            return {"ok": True, "sim": True}
        return self._check(
            self.ws.run(self.url, "cycle" if lift_dir else "push",
                        self._t_push, args, abort_cb=abort_cb), name)

    def begin_push_cycle(self, lift_dir: str | None = None,
                         abort_cb=None) -> int:
        """异步版推杆往返: 受理(ack)即返回句柄,完成用 wait() 收。
        流水线用它实现『推杆剪切的同时左臂回去吸第 2 摞』。"""
        args = {} if lift_dir is None else {"lift_dir": lift_dir}
        spd = self._push_speed()
        if spd is not None:
            args["speed"] = spd
        rspd = self._retry_speed()            # 去程丢步后的重推速度(2026-12-09; 旧版 Jetson 忽略)
        if rspd is not None:
            args["retry_speed"] = rspd
        if lift_dir is not None:              # 带升降腿才带升降速度(2026-11-26)
            lv = self._lift_speed
            if lv is not None:
                args["lift_speed"] = lv
        if self.sim:
            self.log(f"裁剪[SIM] 推杆往返(异步) 受理"
                     + (f" @{spd:g}rpm" if spd else ""))
            return -1
        return self.ws.begin(self.url, "cycle" if lift_dir else "push",
                             args, abort_cb=abort_cb)

    def wait(self, handle: int, abort_cb=None) -> dict:
        if self.sim:
            self._sim_sleep("推杆往返完成", 3.0)
            return {"ok": True, "sim": True}
        return self._check(
            self.ws.wait(self.url, handle, self._t_push, abort_cb=abort_cb),
            "推杆往返(异步)")


def probe(url: str, timeout: float = 2.0) -> dict:
    """一次性连通性检查(readiness 用): 连上+收 hello+查一次状态。"""
    ws = CutterWS()
    try:
        return ws.status(url, timeout=timeout)
    finally:
        ws.close()


# ============================================================
# 启动前预检 + 自动归位(2026-12-09)
# ============================================================
PF_TRIES = 3        # 一条归位指令最多发几次(原因见 _home_to_limit)


def _leg_of(done: dict, name: str) -> dict:
    for leg in done.get("legs") or []:
        if isinstance(leg, dict) and leg.get("leg") == name:
            return leg
    return {}


def _home_to_limit(flow: CutterFlow, cmd: str, args: dict, leg: str,
                   what: str, want: str = "limit_pos") -> dict:
    """发一条「走到限位钉停」的指令,直到那条腿真以限位停为止,返回 done。
    指令失败/超时/通讯丢失,或几次后仍不是限位停 → 抛 CutterError。

    为什么要重发: Jetson 握手后 ~1-3ms 就读状态字(2026-11-26 串口提速后
    没了旧版每条事务自带的 100ms 等待),驱动器还没置「运行中」时会把刚
    触发的这条腿记成 position(走完脉冲自然停),而电机其实在走 —— 12-09
    日志实证: 起点不在限位开关上的腿,头一下 128ms 就被记成走完。
    此时再发同一条指令: 驱动器按手册「定位运动执行时忽略新指令」,Jetson
    端会一路等到前一段运动在限位上钉停,腿结果就是真的限位停。"""
    last: dict = {}
    for _ in range(PF_TRIES):
        tmo = flow._t_lift if cmd == "lift" else flow._t_push
        last = flow.ws.run(flow.url, cmd, tmo, args)
        res = _leg_of(last, leg).get("result")
        if res == want:
            return last
        if res != "position":        # error / comms / timeout / aborted / 没这条腿
            break
    raise CutterError(f"裁剪[{what}] 没能到位: {_legs_cn(last)}"
                      f"(raw={last})")


def preflight(cfg: dict | None, log=None) -> dict:
    """流水线启动前的裁剪机构预检 —— 连得上 ≠ 控得了,所以每一步都拿真机
    的回包作数;任何一步不过都不再发后续运动。

      ① 连 ws 查 status      连不上/无应答 → 阻断
      ② 机构正忙             → 阻断(等上一条手动指令结束)
      ③ 驱动器在不在总线上    状态包里升降位置读得到才算通: USB-485 掉线后
                              句柄失效、驱动器没电时 ws 照样应答,只是读不到
                              位置 —— 旧前置只连 ws,所以流水线会跑起来、到
                              裁剪那一步才报控不了
      ④ 推杆回原位           发 push mode=right(回右限位): 同时是推杆驱动器
                              「能不能控」的实测。已在原位时被限位挡住不动,
                              ~0.1s 回 limit_pos
      ⑤ 升降回原位           status 说不在最高点才发 lift up(撞上限位钉停)
      ⑥ 复核一次 status
    返回 {"ok", "missing": [阻断原因...], "notes": [做了什么...], "ms",
    "lift_at_top"}。lift_at_top=第 ⑥ 步复核时 DI 上限位读到"升降在最高点"
    (物理可信)——流水线轮首那次"启动回零"据此免掉重复往返(见
    flow.FlowRunner.lift_home_confirmed);没走到复核/未启用/SIM 一律 False。
    裁剪方案未启用 / SIM → ok 且 notes 说明跳过(不连真机)。"""
    cfg = cfg or {}
    out = {"ok": True, "missing": [], "notes": [], "lift_at_top": False}
    if not cfg.get("enabled"):
        return out
    url = cfg.get("ws_url") or "ws://172.28.31.127:8765"
    if cfg.get("sim"):
        out["notes"].append("裁剪机构 SIM 模式: 预检跳过(不连真机)")
        return out
    flow = CutterFlow(cfg, log=log)
    t0 = time.time()

    def _fin() -> dict:
        out["ms"] = round((time.time() - t0) * 1000)
        out["ok"] = not out["missing"]        # 有阻断原因就不算通过
        return out

    try:
        # ①②
        try:
            st = flow.status()
        except CutterError as e:
            out["missing"].append(
                f"裁剪机构连不上或无应答: {e} —— 检查 Jetson({url}) 上 "
                "ws_control.py 是否在跑")
            return _fin()
        if st.get("busy"):
            out["missing"].append("裁剪机构有动作正在进行(上一条手动指令没结束?)"
                                  " —— 等它结束再启动")
            return _fin()
        # ③
        lift = st.get("lift")
        if not isinstance(lift, dict):
            out["missing"].append(
                "裁剪机构驱动器无应答(ws 通,但状态包里没有升降位置) —— "
                "485 串口异常或驱动器没应答: 查机构电箱供电/急停/485 线,"
                "或重启 Jetson 的 ws-control")
            return _fin()
        if lift.get("pos") is None:
            out["missing"].append(
                "裁剪机构驱动器无应答(ws 通,但读不到升降位置) —— 查机构"
                "电箱供电/急停/485 线,或重启 Jetson 的 ws-control")
            return _fin()
        # ④ 推杆回原位(= 推杆驱动器可控性实测)
        args = {"mode": "right"}
        spd = flow._push_speed()
        if spd is not None:
            args["speed"] = spd
        try:
            d = _home_to_limit(flow, "push", args, "right", "推杆回原位")
        except CutterError as e:
            out["missing"].append(f"推杆不可控: {e}")
            return _fin()
        moved = _leg_of(d, "right").get("pulses")
        if moved is None or abs(int(moved)) < 200:
            out["notes"].append("推杆在原位(右限位),未动")
        else:
            out["notes"].append("推杆不在原位,已自动回到右限位"
                                f"(走了 {abs(int(moved))} 脉冲)")
        # ⑤ 升降回原位
        if lift.get("at_top"):
            out["notes"].append("升降在最高点,未动")
        else:
            try:
                _home_to_limit(flow, "lift", flow._lift_args("up"), "up",
                               "升降回最高点")
            except CutterError as e:
                out["missing"].append(f"升降不可控: {e}")
                return _fin()
            out["notes"].append("升降不在最高点,已自动升到最高(撞上限位钉停)")
        # ⑥
        try:
            st2 = flow.status()
        except CutterError as e:
            out["missing"].append(f"归位后复核状态失败: {e}")
            return _fin()
        l2 = st2.get("lift")
        if not isinstance(l2, dict) or l2.get("pos") is None:
            out["missing"].append("归位后复核: 驱动器又读不到了(通讯不稳) —— "
                                  "稍候再启动;反复出现查 485 线/USB 转换器")
            return _fin()
        if not l2.get("at_top"):
            out["notes"].append("复核时升降上限位读数为未到位(与归位结果矛盾)"
                                " —— 流程轮首还会再回零一次,留意升降台高度")
            return _fin()
        out["lift_at_top"] = True         # 复核确认在顶: 流程轮首的回零免掉
        return _fin()
    finally:
        flow.close()
