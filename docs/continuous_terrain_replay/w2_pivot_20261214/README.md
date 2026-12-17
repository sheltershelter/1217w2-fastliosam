# W2 起步对准转轴偏移调整与验证

2026 年 12 月 14 日。已更新 W2 试验安装，未启动底盘或发送实车控制指令。此前版本及 [14:14:41 录包复盘](../w2_141441_20261214/README.md) 中的 5 cm 总偏移限制对应改动前的行为。

- [W2 试验配置](../../../src/common/config/scout_mini_continuous_trial.yaml) 中局部规划器和跟踪器的 `alignment_max_drift_m` 均为 0.50 m。此前分别为 0.05 m 和 0.10 m。以本次起转点为固定基准，累计位置变化用相对起点的平面直线距离衡量。启动时读取。普通安装未改。
- [规划器](../../../src/planning/local_planning/src/start_turn.cpp)同时检查地图采集时和当前的转轴偏移。[四圆检查](../../../src/planning/local_planning/include/lattice_planner/alignment_probe.hpp)沿起点、栅格时刻车身中心、当前车身中心之间的折线补采样，间隔至多 0.10 m，保留每个采样点 0.05 m 的覆盖余量。每处均复核地图边界、0.50 m 高代价范围和四个半径 0.30 m 的圆在剩余角度内的扫掠。新增中止原因及偏移数值日志。
- [跟踪器](../../../src/control/tracking/src/core_path_follow.cpp#L143)在 W2 下仅在相对起点未超过总限值，且位于起点或已检查栅格时刻的车身中心 5 cm 范围内时接受当前旋转许可。超出本轮覆盖时先停车等新许可。轮速、数据时效、惯导、定位连续性和障碍保护保留，规划器中止后同一目标保持锁定。
- **限制**　0.50 m 为转轴偏移上限。它无法消除 NDT 波动，也不能证明实车偏移 0.50 m 时周边环境一定可通行。5 cm 的局部覆盖余量仍存在，突发姿态跳变、扫掠受阻等仍会触发停车。实车尚未闭环验证。

## 结果

| 验证 | 结果 |
|---|---|
| 局部规划、跟踪 CTest | 3/3、2/2 通过 |
| [原录包 95 个时刻](sweeps.csv) | 原 89 个通过时刻均保留，原 6 个中止时刻也通过新的偏移和扫掠检查。仅复核当时的几何与偏移，不推断后续行驶 |
| [W2 安装版双节点隔离联测](installed_smoke.json) | 空地图模拟逐步偏移到 0.500 m 可转，0.501 m 撤销许可并制动。车角硬障、偏移后相交未知格均阻断。各阶段保存最后三条模式、速度和制动信号 |

在工作区运行下列离线检查。ROS 节点仅在本机隔离域中运行，目标、速度、制动等话题已重映射，不启动底盘。

```bash
source bags/w2_140126_env.bash
export ROS_LOCALHOST_ONLY=1 ROS_DOMAIN_ID=193 PYTHONDONTWRITEBYTECODE=1
D=docs/continuous_terrain_replay/w2_pivot_20261214
python3 "$D/compare.py"
python3 "$D/smoke.py" "$(ros2 pkg prefix local_planning)/lib/local_planning/local_planning" \
  "$(ros2 pkg prefix tracking)/lib/tracking/main_path_follow" "$W2_PARAMS" "$(mktemp)"
```

[切换前备份和日志](/home/shelter/.cache/scout-continuous-w2-backup-pre-pivot-20261214)。仅替换 W2 的配置、局部规划与跟踪程序、跟踪头文件，切换前后均校验 532 个文件。需要回退安装时，先停止 W2 节点，再执行以下命令。不会回退工作区源码。

```bash
python3 ~/.cache/scout-continuous-w2-backup-pre-pivot-20261214/install_w2.py restore
```
