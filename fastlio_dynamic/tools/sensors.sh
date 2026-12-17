#!/usr/bin/env bash
set -eo pipefail
cd "$FASTLIO_ROOT"
if [[ ! -x install/rslidar_sdk/lib/rslidar_sdk/rslidar_sdk_node ]]; then
  echo '未编译实车驱动，请执行 bash build.sh' >&2
  exit 1
fi
iface="${1:-$(ip -4 route get 192.168.1.10 2>/dev/null | awk '/dev/{for(i=1;i<=NF;i++) if($i=="dev"){print $(i+1);exit}}' || true)}"
if [[ -z "$iface" || ! -e "/sys/class/net/$iface/carrier" || "$(cat "/sys/class/net/$iface/carrier" 2>/dev/null)" != 1 ]]; then
  echo '未检测到指定网卡的物理连接。检查供电、网线及 ip -br addr 后执行 bash run.sh sensors 实际网卡名' >&2; exit 1
fi
ip -br -4 addr show "$iface"
if ! ip -o -4 addr show "$iface" | grep -q 'inet 192\.168\.1\.'; then
  echo '当前车辆设备使用 192.168.1.x，请核对有线网卡地址与设备 UDP 目标地址。' >&2; exit 1
fi
if ss -H -lun | grep -E ':(8001|6699|7788)[[:space:]]'; then
  echo '传感器端口已被占用，请检查是否重复启动了驱动。' >&2; exit 1
fi
echo 'RS-Fairy UDP 6699/7788，DETA100 UDP 8001。另开终端执行 bash run.sh check'
exec ros2 launch "$PWD/tools/sensors.launch.py"
