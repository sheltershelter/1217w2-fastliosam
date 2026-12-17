#!/usr/bin/env bash
set -eu
: "${ROS_DOMAIN_ID:?use 197}" "${ROS_LOCALHOST_ONLY:?use 1}"
script=$(realpath "$(dirname "$0")/../w2_1608_20261212/replay_node.py")
prefix=$(realpath "$1")
for variant in baseline soft corridor both; do
    options=()
    case "$variant" in baseline|soft) options+=(--single-corridor);; esac
    case "$variant" in soft|both) options+=(--soft);; esac
    mkdir -p "$prefix/$variant"
    (cd "$prefix/$variant" && python3 "$script" "$prefix/install/global_planning/lib/global_planning/global_planning" "${options[@]}")
done
