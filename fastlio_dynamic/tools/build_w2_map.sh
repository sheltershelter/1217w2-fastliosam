#!/usr/bin/env bash
set -eo pipefail

usage() {
  cat <<'EOF'
用法:
  bash ~/fastlio_dynamic/tools/build_w2_map.sh <录包目录> <输出地图目录> [--force]

功能:
  1. 检查录包完整性（/rslidar_points_fairy, /imu/raw_data, /gnss）
  2. 运行 FAST-LIO-SAM 离线建图并自动动态障碍物滤除
  3. 打印建图耗时、原始/剔除/保留点数与比例
  4. 调用 export_w2_map.py 完成 GNSS 标定与质量检查
  5. 输出可直接给 ros2_ws / W2 使用的 global.pcd + config.yaml + calibration_summary.txt
EOF
}

if [[ $# -lt 2 || "${1:-}" == "-h" || "${1:-}" == "--help" ]]; then
  usage
  exit 2
fi

BAG_DIR="$(readlink -f "$1")"
OUT_DIR="$2"
EXTRA_ARGS=("${@:3}")
ROOT="$(cd "$(dirname "$0")/.." && pwd -P)"

if [[ ! -f "$BAG_DIR/metadata.yaml" ]]; then
  echo "错误：录包目录缺少 metadata.yaml：$BAG_DIR" >&2
  exit 1
fi

echo "=== [1/3] 开始 FAST-LIO-SAM 离线建图 ==="
echo "录包：$BAG_DIR"
t0=$(date +%s)
MAP_LOG="$(mktemp)"
trap 'rm -f "$MAP_LOG"' EXIT

bash "$ROOT/run.sh" map "$BAG_DIR" | tee "$MAP_LOG"
t1=$(date +%s)
ELAPSED=$((t1 - t0))

RUN_DIR="$(awk '/^本次输出 / {print $2}' "$MAP_LOG" | tail -n 1)"
if [[ -z "$RUN_DIR" || ! -f "$RUN_DIR/RESULTS/KEY_FRAMES/global.pcd" ]]; then
  echo "错误：未找到建图输出 global.pcd（RUN_DIR=$RUN_DIR）" >&2
  exit 1
fi

echo ""
echo "=== [2/3] 建图与动态滤除统计 ==="
echo "建图目录：$RUN_DIR"
echo "建图耗时：${ELAPSED} s"
DYN_LINE="$(grep 'Dynamic filter:' "$RUN_DIR/run.log" | tail -n 1 || true)"
if [[ -n "$DYN_LINE" ]]; then
  echo "$DYN_LINE"
  python3 - "$DYN_LINE" <<'PY'
import re, sys
m = re.search(r"(\d+)\s+input,\s+(\d+)\s+removed,\s+(\d+)\s+retained", sys.argv[1])
if m:
    inp, rem, ret = map(int, m.groups())
    pct = (rem / inp * 100.0) if inp else 0.0
    print(f"原始点数：{inp:,} | 动态剔除：{rem:,} ({pct:.2f}%) | 最终保留：{ret:,}")
PY
fi

echo ""
echo "=== [3/3] 执行 W2 GNSS 标定与地图导出 ==="
source /opt/ros/humble/setup.bash
python3 "$ROOT/tools/export_w2_map.py" \
  --map-dir "$RUN_DIR/RESULTS/KEY_FRAMES" \
  --bag "$BAG_DIR" \
  --output "$OUT_DIR" \
  "${EXTRA_ARGS[@]}"

echo ""
echo "全部完成！输出文件："
ls -lh "$OUT_DIR"
