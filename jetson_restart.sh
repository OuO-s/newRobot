#!/bin/bash
# 快速重启 Jetson(10.245.169.248)上的裁剪机构控制服务 ws-control
# 什么时候用: 网页裁剪指令报 "指令失败!!" 且 raw 腿 result=error、没有 why、ms≈1200
#             (= 485 总线零应答, 重启即愈; 2026-11-26 16:04 实例)
# 注意: 机构正在动作时先等它跑完; 服务启动只写驱动参数、不动机构。
#       重启会清掉内存态 top_ref(免动判断), 下次流水线启动回零撞顶自动重建。
# 密码不入库: 存在 ~/.jetson_pw (单行, 仅本机可读)
JETSON=root@10.245.169.248
PW=$(cat ~/.jetson_pw 2>/dev/null)
if [[ -z "$PW" ]]; then
  echo "✗ 缺少 ~/.jetson_pw (Jetson root 密码, 单行文件, chmod 600)"; exit 1
fi

LAST=$(sshpass -p "$PW" ssh -o ConnectTimeout=5 -o StrictHostKeyChecking=accept-new \
        "$JETSON" "tail -1 /ssd/control/ws_control.log" 2>/dev/null)
if [[ "$LAST" == *"受理"* ]]; then
  echo "✗ 机构正在执行动作(日志末行: $LAST)——等它跑完再重启"; exit 1
fi
echo "→ 重启 ws-control ..."
sshpass -p "$PW" ssh "$JETSON" \
  "systemctl restart ws-control; sleep 3; systemctl is-active ws-control; echo ---; tail -3 /ssd/control/ws_control.log"
