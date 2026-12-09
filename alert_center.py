# -*- coding: utf-8 -*-
"""告警中心(2026-12-09):全系统警报的 登记 / 查询 / 推送,外加「暂停等人工」的恢复入口。
================================================================
任何模块遇到需要人知道的事,只调一次 raise_alert,不再各写一套横幅/接口/webhook:
  流水线(FlowRunner):  某袋不可达、无可吸目标、料量不足、裁剪机构/电磁阀故障、异常停线
  物料检测页(PickJob): 直线规划不可达
  手动:                /api/alerts/test 测试信号

两个级别:
  warn   预警(黄): 只是提前知会,不停机、不用确认(条件解除了自动消失),如"料量不够下一轮"
  alarm  警报(红): 要人处理。带 hold = 有环节正**暂停**等人工(流水线挂起,臂停在当前位),
         处理完调 resume 放行;不带 hold = 已经停了/只是知会,处理完 ack 消警。

"暂停等人工"的通用契约(各处不用重写):
  1. 业务线程调 hold: raise 一条 alarm 并**阻塞**在这里(软停/急停照常能打断)
  2. 人工/外部系统处理完 → resume(signal_id) → 告警中心找到这条信号的 owner,调它登记的
     恢复函数(如 FlowRunner.resume_hold)→ 业务线程从 hold 返回,接着往下走
  挂起中的信号不能只 ack 消警(那会留下一个没人放行的暂停)。

对外接口(app.py 里 /api/alerts*;旧的 /api/intervention* 仍在,字段兼容):
  GET  /api/alerts            {active:[…按严重程度排], paused:[…暂停中的], history, webhook_url}
  POST /api/alerts/resume     {signal_id?, owner?, arm?, note}   放行暂停(继续/重发该步/重新启动)
  POST /api/alerts/ack        {signal_id?, key?, note}           消一条警报(不带 id = 最严重的那条)
  POST /api/alerts/test       {level: warn|alarm, code}          测试信号
  POST /api/alerts/webhook    {webhook_url}                      留空=关闭
  进程内:  ALERTS.raise_alert(...) / .add_listener(fn) / .register_resumer(owner, fn)
  webhook: 每条信号 raised / cleared 时 POST {"event": …, …信号字段} 到配置的地址

信号字段(signal):
  id level code source arm message reason title key extra
  created_at ts updated_at count            count = 同 key 再次 raise 的次数(预警随扫描刷新)
  hold  {owner, arm, action, label, fix, title, waited_s, …}   仅暂停中的信号有
        owner  哪个环节在等(flow=流水线 / flow_restart=启动被拦后的重新启动)
        action 放行后做什么(rescan 重扫 / retry 重发该步 / skip 跳过这袋 / continue / restart)
        label  横幅「继续」按钮的文字      fix  放行前人工要做的事
  acked acked_at acked_by note active     清除后留痕(历史里看)
"""
from __future__ import annotations

import copy
import json
import os
import queue
import tempfile
import threading
import time
import urllib.request
from collections import deque
from pathlib import Path
from typing import Callable

CONFIG_PATH = (Path(__file__).resolve().parent / "pick_data"
               / "intervention_config.json")     # 沿用原文件:已配好的 webhook 不丢
RESUME_API = "/api/alerts/resume"

LEVELS = ("warn", "alarm")
_LEVEL_RANK = {"warn": 1, "alarm": 2}


def _now_str(t: float) -> str:
    return time.strftime("%Y-%m-%d %H:%M:%S", time.localtime(t))


# ------------------------------------------------ 吸取目标的描述(信号 payload 用)
def format_bag_info(row: dict | None) -> dict | None:
    """把扫描行整理为面向人工/外部接口的袋位置描述。"""
    if not isinstance(row, dict):
        return None
    layer = row.get("layer")
    slot = row.get("slot")
    order = row.get("order")
    label = row.get("label")
    if not label:
        if layer is not None and slot is not None:
            label = f"L{layer}-{slot}"
        elif layer is not None and order is not None:
            label = f"L{layer}-#{order}"
        elif order is not None:
            label = f"#{order}"
        else:
            label = "?"
    p_base = row.get("p_base")
    p_base_mm = ([round(float(v) * 1000.0, 1) for v in p_base]
                 if isinstance(p_base, (list, tuple)) and len(p_base) >= 3
                 else None)
    return {
        "label": str(label),
        "order": int(order) if order is not None else None,
        "layer": int(layer) if layer is not None else None,
        "slot": int(slot) if slot is not None else None,
        "cls": row.get("cls"),
        "z_mm": round(float(row["z_mm"]), 1) if row.get("z_mm") is not None
        else None,
        "p_base_mm": p_base_mm,
    }


def format_unreachable_message(bag: dict | None, reason: str = "") -> str:
    """生成清晰的中文人工干预提示(明确指出哪一袋不可达、未退回走廊)。"""
    info = format_bag_info(bag) if isinstance(bag, dict) and "p_base" in bag \
        else (bag if isinstance(bag, dict) else None)
    if info:
        parts = [f"物料 {info.get('label', '?')}"]
        layer, slot, order = (info.get("layer"), info.get("slot"),
                              info.get("order"))
        sub = []
        if layer is not None and slot is not None:
            sub.append(f"第{layer}层第{slot}位")
        elif layer is not None:
            sub.append(f"第{layer}层")
        if order is not None:
            sub.append(f"顺位#{order}")
        if sub:
            parts.append(f"({', '.join(sub)})")
        head = "".join(parts)
    else:
        head = "目标物料"
    tail = f": {reason}" if reason else ""
    return f"{head} 直线规划不可达,已停止(禁止退回分段走廊),需要人工干预{tail}"


class AlertCenter:
    """线程安全的警报状态机与分发器(全进程一个: ALERTS)。"""

    def __init__(self, config_path: Path | None = None,
                 max_history: int = 200):
        self._lock = threading.RLock()
        self._config_path = Path(config_path) if config_path else CONFIG_PATH
        self._seq = 0
        self._active: dict[int, dict] = {}        # id → 信号(插入序=新旧)
        self._by_key: dict[str, int] = {}         # key → 活跃信号 id(同 key 至多一条)
        self._history: deque = deque(maxlen=max_history)
        self._listeners: list[Callable[[dict], None]] = []
        self._resumers: dict[str, Callable] = {}  # owner → fn(signal, note) -> dict
        self._wh_q: "queue.Queue" = queue.Queue()        # webhook 发送队列(保序)
        self._wh_thread: threading.Thread | None = None
        self._webhook_url: str = self._load_webhook()

    # ------------------------------------------------------------ webhook 配置
    def _load_webhook(self) -> str:
        try:
            if self._config_path.is_file():
                data = json.loads(
                    self._config_path.read_text(encoding="utf-8"))
                url = str((data or {}).get("webhook_url") or "").strip()
                if url.startswith(("http://", "https://")):
                    return url
        except Exception:                                  # noqa: BLE001
            pass
        return ""

    def _save_webhook(self, url: str) -> None:
        self._config_path.parent.mkdir(parents=True, exist_ok=True)
        fd, tmp = tempfile.mkstemp(dir=str(self._config_path.parent),
                                   suffix=".tmp")
        try:
            with os.fdopen(fd, "w", encoding="utf-8") as f:
                json.dump({"webhook_url": url}, f, ensure_ascii=False,
                          indent=2)
            os.replace(tmp, self._config_path)
        except Exception:                                  # noqa: BLE001
            try:
                os.unlink(tmp)
            except OSError:
                pass
            raise

    def set_webhook(self, url: str) -> str:
        url = str(url or "").strip()
        if url and not url.startswith(("http://", "https://")):
            raise ValueError("webhook_url 必须以 http:// 或 https:// 开头(或留空关闭)")
        with self._lock:
            self._save_webhook(url)
            self._webhook_url = url
        return url

    # ------------------------------------------------------------ 监听器 / 恢复入口
    def add_listener(self, fn: Callable[[dict], None]) -> None:
        """进程内订阅: 每条信号 raised / cleared 时回调 fn(信号副本,带 event 字段)。"""
        with self._lock:
            if fn not in self._listeners:
                self._listeners.append(fn)

    def remove_listener(self, fn: Callable[[dict], None]) -> None:
        # 用 == 比较: 每次 `obj.method` 都是新对象,`is not` 永远删不掉
        with self._lock:
            self._listeners = [x for x in self._listeners if x != fn]

    def register_resumer(self, owner: str, fn: Callable) -> None:
        """登记某个环节的恢复函数: fn(signal, note) -> dict,至少带 resumed(bool)
        与 note(没放行的原因/放行后做了什么)。放行成功由 fn 自己清掉这条信号。"""
        with self._lock:
            self._resumers[str(owner)] = fn

    # ------------------------------------------------------------ 内部: 排序与拷贝
    def _sorted_locked(self) -> list[dict]:
        """活跃信号: alarm 在前,同级新的在前(横幅只显示第一条)。"""
        return sorted(self._active.values(),
                      key=lambda s: (-_LEVEL_RANK.get(s["level"], 0),
                                     -s["id"]))

    @staticmethod
    def _copy(sig: dict) -> dict:
        c = copy.deepcopy(sig)
        h = c.get("hold")
        if h:
            h["waited_s"] = round(max(0.0, time.time() - h.pop("since",
                                                               time.time())), 1)
        return c

    def _notify(self, event: str, snaps: list[dict]) -> None:
        with self._lock:
            listeners = list(self._listeners)
            webhook = self._webhook_url
            if webhook:
                # 单发送线程 + 先进先出: 每个事件各起一个线程发送的话,"raised" 和
                # 紧随其后的 "cleared" 可能颠倒到达 —— 外部系统(声光/看板)靠
                # 事件先后判断状态,顺序必须对
                for snap in snaps:
                    self._wh_q.put((webhook, {**copy.deepcopy(snap),
                                              "event": event}))
                if self._wh_thread is None or not self._wh_thread.is_alive():
                    self._wh_thread = threading.Thread(
                        target=self._wh_worker, daemon=True,
                        name="alert-webhook")
                    self._wh_thread.start()
        for snap in snaps:
            live = copy.deepcopy(snap)
            live["event"] = event
            for fn in listeners:
                try:
                    fn(copy.deepcopy(live))
                except Exception:                          # noqa: BLE001
                    pass

    def _wh_worker(self):
        """webhook 发送线程: 按入队顺序逐条 POST(单条失败/超时不影响后面的)。"""
        while True:
            url, payload = self._wh_q.get()
            try:
                self._post_webhook(url, payload)
            except Exception:                              # noqa: BLE001
                pass

    @staticmethod
    def _post_webhook(url: str, payload: dict) -> None:
        try:
            body = json.dumps(payload, ensure_ascii=False).encode("utf-8")
            req = urllib.request.Request(
                url, data=body,
                headers={"Content-Type": "application/json"},
                method="POST")
            with urllib.request.urlopen(req, timeout=3.0) as r:
                r.read(256)
        except Exception:                                  # noqa: BLE001
            pass

    def _replace_history(self, sigs: list[dict]) -> None:
        """历史里对应条目换成信号的最终状态(清除后带 acked 留痕)。"""
        want = {s["id"]: s for s in sigs}
        for i, h in enumerate(self._history):
            if h.get("id") in want:
                self._history[i] = copy.deepcopy(want[h["id"]])

    # ------------------------------------------------------------ 发
    def raise_alert(self, *, level: str = "alarm", code: str = "alert",
                    key: str | None = None, source: str = "system",
                    arm: str | None = None, message: str = "",
                    reason: str = "", bag: dict | None = None,
                    aim_m=None, extra: dict | None = None,
                    title: str | None = None) -> dict:
        """发一条警报,返回信号快照(带 event=raised|updated)。
        key: 条件型信号的身份(如 pick_low_material)。同一个 key 再次 raise = 刷新
        那条已有信号(计数+1、文案/原因更新、级别只升不降),不新开一条 —— 所以
        每轮扫描都报"料不足"也只占横幅一格;条件消失用 clear(key) 收掉。"""
        level = level if level in _LEVEL_RANK else "alarm"
        key = str(key) if key else None
        bag_info = (format_bag_info(bag) if isinstance(bag, dict)
                    and ("p_base" in bag or "order" in bag or "label" in bag)
                    else None)
        aim_mm = ([round(float(v) * 1000.0, 1) for v in aim_m]
                  if isinstance(aim_m, (list, tuple)) and len(aim_m) >= 3
                  else None)
        msg = (str(message).strip() if message
               else format_unreachable_message(bag_info, str(reason or "")))
        now = time.time()
        with self._lock:
            cur = None
            if key:
                cid = self._by_key.get(key)
                cur = self._active.get(cid) if cid is not None else None
            if cur is not None:
                event = "updated"
                cur["count"] = int(cur.get("count", 1)) + 1
                if _LEVEL_RANK[level] > _LEVEL_RANK.get(cur["level"], 0):
                    cur["level"] = level            # 级别只升不降
                cur["message"] = msg
                cur["reason"] = str(reason or "")
                cur["updated_at"] = _now_str(now)
                if title:
                    cur["title"] = str(title)
                if extra:
                    cur.setdefault("extra", {}).update(copy.deepcopy(extra))
                sig = cur
            else:
                event = "raised"
                self._seq += 1
                sig = {
                    "id": self._seq,
                    "active": True,
                    "level": level,
                    "code": str(code or "alert"),
                    "source": str(source or "system"),
                    "arm": arm,
                    "title": (str(title) if title else None),
                    "key": key,
                    "bag": bag_info,
                    "aim_mm": aim_mm,
                    "message": msg,
                    "reason": str(reason or ""),
                    "created_at": _now_str(now),
                    "ts": round(now, 3),
                    "updated_at": None,
                    "count": 1,
                    "hold": None,
                    "acked": False,
                    "acked_at": None,
                    "acked_by": None,
                    "note": "",
                }
                if extra and isinstance(extra, dict):
                    sig["extra"] = copy.deepcopy(extra)
                self._active[sig["id"]] = sig
                if key:
                    self._by_key[key] = sig["id"]
                self._history.appendleft(copy.deepcopy(sig))
            snap = self._copy(sig)
        self._notify(event, [snap])
        snap["event"] = event
        return snap

    def set_hold(self, signal_id, hold: dict | None) -> dict | None:
        """登记/解除"我因这条信号暂停着"。hold 见模块头;hold=None 只解除登记
        (信号本身留着)。信号已不在(被清掉了)返回 None —— 调用方照样暂停,
        只是横幅上没有「继续」可点,所以带暂停的信号不允许单独消警。"""
        with self._lock:
            s = self._active.get(int(signal_id)) if signal_id is not None \
                else None
            if s is None:
                return None
            s["hold"] = copy.deepcopy(hold) if hold else None
            return self._copy(s)

    def set_detail(self, signal_id, **fields) -> dict | None:
        """往信号的 extra 里补字段(不改 id、不动挂起登记)。"""
        with self._lock:
            s = self._active.get(int(signal_id)) if signal_id is not None \
                else None
            if s is None:
                return None
            s.setdefault("extra", {}).update(copy.deepcopy(fields))
            return self._copy(s)

    def raise_start_blocked(self, *, message: str, reason: str = "",
                            restart: dict | None = None,
                            code: str = "start_blocked",
                            source: str = "flow",
                            key: str = "start_blocked") -> dict:
        """"想启动但被拦住、机械臂没动"的专用入口: 发 alarm。给了 restart(启动
        参数)就带「重新启动」入口 —— 恢复函数由 app.py 登记(owner=flow_restart),
        按这组参数把启动流程原样再走一遍(前置检查照做)。
        固定 key: 反复重启仍被拦时刷新同一条(计数递增),不堆一排旧警报。"""
        extra = {"start_blocked": True}
        if restart:
            extra["restart"] = copy.deepcopy(restart)
        sig = self.raise_alert(level="alarm", code=code, source=source,
                               key=key, message=message, reason=reason,
                               extra=extra, title="启动被拦")
        if restart:
            out = self.set_hold(sig["id"], {
                "owner": "flow_restart", "action": "restart",
                "label": "▶ 重新启动流水线",
                "title": "启动被拦",
                "fix": "继续 = 按上次的启动参数重新启动流水线(前置检查会重做一遍)。",
                "since": time.time()})
            return out or sig
        return sig

    # ------------------------------------------------------------ 清
    def _clear_locked(self, targets: list[dict], *, by: str, note: str,
                      why: str) -> list[dict]:
        now = _now_str(time.time())
        out = []
        for s in targets:
            self._active.pop(s["id"], None)
            if s.get("key"):
                self._by_key.pop(s["key"], None)
            s.update(active=False, acked=True, acked_at=now, acked_by=by,
                     note=str(note or ""), cleared_by=by, cleared_why=why)
            out.append(self._copy(s))
        self._replace_history(targets)
        return out

    def clear(self, *, key: str | None = None, signal_id=None,
              source: str | None = None, level: str | None = None,
              by: str = "system", note: str = "", force: bool = False,
              why: str = "cleared") -> dict:
        """清警报(预警条件解除 / 已处理 / 放行时收掉)。筛选条件取交集,都不给=全部。
        暂停中的信号默认跳过(它得走 resume 放行);force=True 才收(放行成功、
        流水线停掉作废时由恢复函数自己传)。"""
        with self._lock:
            tg = list(self._active.values())
            if key is not None:
                tg = [s for s in tg if s.get("key") == str(key)]
            if signal_id is not None:
                tg = [s for s in tg if int(s["id"]) == int(signal_id)]
            if source is not None:
                tg = [s for s in tg if s.get("source") == source]
            if level is not None:
                tg = [s for s in tg if s.get("level") == level]
            held = [s["id"] for s in tg if s.get("hold")]
            if not force:
                tg = [s for s in tg if not s.get("hold")]
            snaps = self._clear_locked(tg, by=by, note=note, why=why)
        self._notify("cleared", snaps)
        return {"ok": True, "cleared": [s["id"] for s in snaps],
                "skipped_held": held if not force else []}

    def ack(self, *, acked_by: str = "operator", note: str = "",
            signal_id: int | None = None) -> dict:
        """兼容旧接口(intervention.HUB.ack / POST /api/intervention/ack):
        消掉**最严重的那条**活跃警报。signal_id 给了且与它不符 → 不清(防误清
        更新的信号);它正暂停着 → 也不清,提示改用 resume。"""
        with self._lock:
            top = self._sorted_locked()[0] if self._active else None
            if top is None:
                return {"ok": True, "cleared": False, "signal": None,
                        "note": "当前无待处理的警报"}
            cur = self._copy(top)
            if signal_id is not None and int(signal_id) != int(top["id"]):
                return {"ok": True, "cleared": False, "signal": cur,
                        "note": f"当前最严重的活跃信号为 #{top['id']},未清除"}
            if top.get("hold"):
                return {"ok": True, "cleared": False, "signal": cur,
                        "note": f"信号 #{top['id']} 关联的环节正暂停等人工,"
                                "不能只消警 —— 处理后请点「继续」(resume)"}
            self._clear_locked([top], by=acked_by, note=note, why="acked")
            out = self._copy(top)
        self._notify("cleared", [out])
        return {"ok": True, "cleared": True, "signal": out}

    # ------------------------------------------------------------ 放行
    def resume(self, *, signal_id=None, owner: str | None = None,
               arm: str | None = None, note: str = "") -> dict:
        """放行暂停中的环节: 找到带 hold 的信号 → 调 owner 登记的恢复函数。
        筛选条件取交集(都不给 = 所有暂停中的环节)。没放行时 note 说明原因。"""
        with self._lock:
            tg = [s for s in self._sorted_locked() if s.get("hold")]
        before = tg
        if signal_id is not None:
            tg = [s for s in tg if int(s["id"]) == int(signal_id)]
        if owner:
            tg = [s for s in tg if s["hold"].get("owner") == owner]
        if arm:
            tg = [s for s in tg if s.get("arm") == arm]
        if not tg:
            if before:
                # 有暂停中的环节,只是筛选条件没对上 —— 说清楚是谁在暂停
                ids = ", ".join(f"#{s['id']}" for s in before)
                return {"ok": True, "resumed": False,
                        "note": f"不是当前暂停中的那一条(暂停中的是 {ids}),未放行"}
            return {"ok": True, "resumed": False,
                    "note": "当前没有在暂停等人工的环节"}
        results = []
        for s in tg:
            s = self._copy(s)
            fn = self._resumers.get(s["hold"].get("owner"))
            if fn is None:
                results.append({"ok": False, "resumed": False,
                                "signal_id": s["id"],
                                "note": f"环节 {s['hold'].get('owner')} 没有登记"
                                        "恢复入口,无法放行"})
                continue
            try:
                r = dict(fn(copy.deepcopy(s), note) or {})
            except Exception as e:                           # noqa: BLE001
                r = {"ok": False, "resumed": False,
                     "note": f"{type(e).__name__}: {e}"}
            r.setdefault("ok", True)
            r.setdefault("signal_id", s["id"])
            results.append(r)
        resumed = any(r.get("resumed") for r in results)
        first = next((r["note"] for r in results if r.get("note")), "")
        return {"ok": True, "resumed": resumed, "results": results,
                "note": first}

    # ------------------------------------------------------------ 查
    def active(self, level: str | None = None) -> list[dict]:
        with self._lock:
            out = self._sorted_locked()
            if level:
                out = [s for s in out if s["level"] == level]
            return [self._copy(s) for s in out]

    def holds(self) -> list[dict]:
        """暂停中的环节一览(给横幅/外部系统): 每条带 signal_id,放行用。"""
        out = []
        for s in self.active():
            h = s.get("hold")
            if not h:
                continue
            out.append({"signal_id": s["id"], "level": s["level"],
                        "code": s["code"], "source": s["source"],
                        "arm": s.get("arm"), "message": s["message"],
                        "reason": s.get("reason") or "", **h})
        return out

    def snapshot(self) -> dict:
        """GET /api/alerts 的载荷。"""
        with self._lock:
            hist = [copy.deepcopy(h) for h in self._history]
            url = self._webhook_url
        return {"ok": True, "active": self.active(), "paused": self.holds(),
                "history": hist, "webhook_url": url,
                "resume_api": RESUME_API}

    def active_signal(self) -> dict | None:
        """兼容旧接口: 最严重的那条活跃警报(alarm 优先,同级新的优先),没有 None。"""
        act = self.active()
        return act[0] if act else None

    def status(self, *, include_history: bool = True) -> dict:
        """兼容旧接口(GET /api/intervention 的字段形状)。新代码用 snapshot()。"""
        with self._lock:
            act = self._sorted_locked()
            out = {"ok": True, "active": bool(act),
                   "signal": self._copy(act[0]) if act else None,
                   "webhook_url": self._webhook_url}
            if include_history:
                out["history"] = [copy.deepcopy(h) for h in self._history]
            return out

    # ------------------------------------------------------------ 兼容旧入口
    def emit(self, *, code: str = "bag_unreachable", source: str = "pick",
             arm: str = "armleft", bag: dict | None = None,
             aim_m=None, reason: str = "", message: str | None = None,
             extra: dict | None = None, level: str = "alarm",
             key: str | None = None, title: str | None = None) -> dict:
        """旧 InterventionHub.emit 的签名原样保留(12-04 起的调用方/测试不改):
        = 发一条 alarm 级、不带 key 的信号。level/key/title 也认 —— FlowRunner
        的可注入回调(测试桩)会把 raise_alert 的参数原样转发到这里。"""
        return self.raise_alert(level=level, code=code, source=source,
                                key=key, title=title, arm=arm, bag=bag,
                                aim_m=aim_m, reason=reason,
                                message=message or "", extra=extra)

    def reset(self) -> None:
        """测试用: 清空活跃信号与历史(不改磁盘上的 webhook 配置)。"""
        with self._lock:
            self._seq = 0
            self._active.clear()
            self._by_key.clear()
            self._history.clear()


HUB = AlertCenter()
ALERTS = HUB                                   # 新名字;HUB 留给老代码
