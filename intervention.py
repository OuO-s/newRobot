# -*- coding: utf-8 -*-
"""人工干预信号 —— 兼容层(2026-12-04 建,2026-12-09 并入告警中心)。
================================================================
真正的实现在 alert_center.py(AlertCenter: 多信号并存、warn/alarm 两级、
暂停/放行、对外接口)。这里只保留老名字,12-04 起的调用方与测试不用改:
  intervention.HUB                      == alert_center.ALERTS(同一个实例)
  intervention.InterventionHub          == alert_center.AlertCenter
  HUB.emit / ack / active_signal / status / add_listener / set_webhook
  format_bag_info / format_unreachable_message(实现已搬到 alert_center)

新代码请直接用 alert_center.ALERTS.raise_alert(…)。
================================================================
原说明(12-04):用于吸取/流水线遇到无法自动处理的情况(如整箱某袋直线规划
不可达,禁止自动退回分段走廊)时,向外发出结构化的"需要人工干预"信号:
  1. HTTP 轮询: GET /api/intervention(及 /api/health, /api/pick/status,
     /api/flow/status 中的 intervention 字段) —— 12-09 起统一为 /api/alerts
  2. Webhook 推送(可选): POST /api/intervention/webhook 配置回调地址后,
     触发信号时异步 POST JSON 通知外部调度/告警系统
  3. 进程内回调: HUB.add_listener(fn) 供其他模块直接订阅
  4. 人工确认消警: POST /api/intervention/ack (携带 signal_id 防误清更新信号)
"""
from __future__ import annotations

from pathlib import Path

import alert_center
from alert_center import (CONFIG_PATH, format_bag_info,       # noqa: F401
                          format_unreachable_message)

InterventionHub = alert_center.AlertCenter      # 旧类名(测试在用)
HUB = alert_center.ALERTS                       # 同一个告警中心实例

__all__ = ["CONFIG_PATH", "InterventionHub", "HUB", "alert_center",
           "format_bag_info", "format_unreachable_message"]
