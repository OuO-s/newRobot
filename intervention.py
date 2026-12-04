# -*- coding: utf-8 -*-
"""人工干预信号中心(2026-12-04)。
================================================================
用于吸取/流水线遇到无法自动处理的情况(如整箱某袋直线规划不可达,
禁止自动退回分段走廊)时,向外发出结构化的"需要人工干预"信号:
  1. HTTP 轮询: GET /api/intervention (及 /api/health, /api/pick/status,
     /api/flow/status 中的 intervention 字段)
  2. Webhook 推送(可选): POST /api/intervention/webhook 配置回调地址后,
     触发信号时异步 POST JSON 通知外部调度/告警系统
  3. 进程内回调: HUB.add_listener(fn) 供其他模块直接订阅
  4. 人工确认消警: POST /api/intervention/ack (携带 signal_id 防误清更新信号)
"""
from __future__ import annotations

import copy
import json
import os
import tempfile
import threading
import time
import urllib.request
from collections import deque
from pathlib import Path
from typing import Callable

CONFIG_PATH = (Path(__file__).resolve().parent / "pick_data"
               / "intervention_config.json")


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


class InterventionHub:
    """线程安全的人工干预信号状态机与分发器。"""

    def __init__(self, config_path: Path | None = None,
                 max_history: int = 50):
        self._lock = threading.Lock()
        self._config_path = config_path or CONFIG_PATH
        self._seq = 0
        self._active: dict | None = None
        self._history: deque = deque(maxlen=max_history)
        self._listeners: list[Callable[[dict], None]] = []
        self._webhook_url: str = self._load_webhook()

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

    def add_listener(self, fn: Callable[[dict], None]) -> None:
        with self._lock:
            if fn not in self._listeners:
                self._listeners.append(fn)

    def remove_listener(self, fn: Callable[[dict], None]) -> None:
        # 用 == 比较: 每次 `obj.method` 都是新对象,`is not` 永远删不掉
        with self._lock:
            self._listeners = [x for x in self._listeners if x != fn]

    def emit(self, *, code: str = "bag_unreachable", source: str = "pick",
             arm: str = "armleft", bag: dict | None = None,
             aim_m: list | tuple | None = None, reason: str = "",
             message: str | None = None,
             extra: dict | None = None) -> dict:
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
            self._seq += 1
            sig = {
                "id": self._seq,
                "active": True,
                "code": str(code or "bag_unreachable"),
                "source": str(source or "pick"),
                "arm": str(arm or "armleft"),
                "bag": bag_info,
                "aim_mm": aim_mm,
                "message": msg,
                "reason": str(reason or ""),
                "created_at": time.strftime("%Y-%m-%d %H:%M:%S",
                                            time.localtime(now)),
                "ts": round(now, 3),
                "acked": False,
                "acked_at": None,
                "acked_by": None,
                "note": "",
            }
            if extra and isinstance(extra, dict):
                sig["extra"] = copy.deepcopy(extra)
            self._active = sig
            self._history.appendleft(sig)
            listeners = list(self._listeners)
            webhook = self._webhook_url
            snap = copy.deepcopy(sig)
        for fn in listeners:
            try:
                fn(copy.deepcopy(snap))
            except Exception:                              # noqa: BLE001
                pass
        if webhook:
            threading.Thread(target=self._post_webhook,
                             args=(webhook, copy.deepcopy(snap)),
                             daemon=True, name="intervention-hook").start()
        return snap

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

    def ack(self, *, acked_by: str = "operator", note: str = "",
            signal_id: int | None = None) -> dict:
        with self._lock:
            cur = self._active
            if cur is None:
                return {"ok": True, "cleared": False, "signal": None,
                        "note": "当前无待处理的人工干预信号"}
            if signal_id is not None and cur["id"] != int(signal_id):
                return {"ok": True, "cleared": False,
                        "signal": copy.deepcopy(cur),
                        "note": f"当前活跃信号为 #{cur['id']},未清除"}
            cur["active"] = False
            cur["acked"] = True
            cur["acked_at"] = time.strftime("%Y-%m-%d %H:%M:%S")
            cur["acked_by"] = str(acked_by or "operator")
            cur["note"] = str(note or "")
            self._active = None
            return {"ok": True, "cleared": True,
                    "signal": copy.deepcopy(cur)}

    def active_signal(self) -> dict | None:
        with self._lock:
            return copy.deepcopy(self._active) if self._active else None

    def status(self, *, include_history: bool = True) -> dict:
        with self._lock:
            out = {
                "ok": True,
                "active": self._active is not None,
                "signal": (copy.deepcopy(self._active)
                           if self._active else None),
                "webhook_url": self._webhook_url,
            }
            if include_history:
                out["history"] = [copy.deepcopy(x) for x in self._history]
            return out

    def reset(self) -> None:
        """测试用: 清空活跃信号与历史(不改磁盘上的 webhook 配置)。"""
        with self._lock:
            self._seq = 0
            self._active = None
            self._history.clear()


HUB = InterventionHub()
