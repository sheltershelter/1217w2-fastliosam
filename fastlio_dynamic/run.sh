#!/usr/bin/env bash
set -eo pipefail
ROOT="$(cd "$(dirname "$0")" && pwd -P)"
case "${1:-help}" in
  help|-h|--help)
    cat <<'HELP'
bash run.sh map [录包目录]                     快速建图，结束时滤除动态点
bash run.sh prior [录包目录] [地图目录]        快速定位，保存 map 坐标轨迹
bash run.sh view-map [录包目录]                RViz 回放建图
bash run.sh view-prior [录包目录] [地图目录]   RViz 回放定位
bash run.sh show [PCD路径]                      RViz 查看最终地图或动态候选
bash run.sh sensors [有线网卡名]               启动 RS-Fairy 和 DETA100
bash run.sh check                              检查实车数据
bash run.sh record                             录制雷达/IMU/GNSS及惯导原始话题（7路）
bash run.sh live-map                           实车建图，Ctrl+C 导出
bash run.sh live-prior [地图目录]              实车定位
bash run.sh calibrate 地图目录 建图录包目录 [秒数]    为新地图拟合 GNSS 参数
bash run.sh low 地图目录 同坐标系地面.pcd       试验性 6–15 cm 低矮残影复核
省略录包时读取 example/demo，省略地图时读取 example/global.pcd 和配套标定。
仅源码版需要另备数据。参数传目录，不要传 .zip 或单个 .db3 文件。
HELP
    exit 0 ;;
  show) export FASTLIO_DOMAIN="${FASTLIO_DOMAIN:-116}" ;;
  map|prior|view-map|view-prior|low|calibrate) export FASTLIO_DOMAIN="${FASTLIO_DOMAIN:-115}" ;;
esac
source "$ROOT/env.bash"
if [[ ! -x "$ROOT/install/fast_lio_sam/lib/fast_lio_sam/fastlio_mapping" ]]; then
  echo '请先运行 bash build.sh' >&2; exit 1
fi
case "$1" in
  show) shift; exec /usr/bin/python3 "$ROOT/tools/show.py" "$@" ;;
  sensors) shift; exec bash "$ROOT/tools/sensors.sh" "$@" ;;
  check) exec /usr/bin/python3 "$ROOT/tools/check_live.py" ;;
  record)
    mkdir -p "$ROOT/bags"
    out="$ROOT/bags/field_$(date +%Y%m%d_%H%M%S)"
    echo "本次录包 $out，结束时按一次 Ctrl+C"
    exec ros2 bag record -s sqlite3 -b 1073741824 -o "$out" /rslidar_points_fairy /imu/raw_data /gnss /ins/raw /odom_by_imu_gnss /gnss_origin /ins/imu ;;
  calibrate) shift; exec /usr/bin/python3 "$ROOT/tools/calibrate.py" "$@" ;;
  low) shift; exec /usr/bin/python3 "$ROOT/tools/low.py" "$@" ;;
  *) exec /usr/bin/python3 -u "$ROOT/tools/run.py" "$@" ;;
esac
