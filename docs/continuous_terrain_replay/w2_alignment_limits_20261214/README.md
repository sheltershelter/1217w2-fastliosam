# W2 起步对准期间的跟踪器容差

2026 年 12 月 14 日。仅更新 W2 试验安装中的跟踪器、跟踪头文件和[试验配置](../../../src/common/config/scout_mini_continuous_trial.yaml#L279)。下一次按 W2 配置启动生效。未启动底盘，未改普通安装。

| 跟踪器执行旋转许可时检查的量 | 原值 | W2 新值 | 14:14:41 录包观测 |
|---|---:|---:|---:|
| 里程计线速度绝对值 `alignment_max_odom_speed_mps` | 0.05 m/s | 0.08 m/s | 5 次，峰值 0.06867 m/s |
| 许可引用的地图年龄 `alignment_max_map_age_sec` | 350 ms | 400 ms | 4 次，峰值 364.88 ms |

两个上限只作用于[跟踪器执行许可的检查](../../../src/control/tracking/src/core_path_follow.cpp#L143)。地图增加的 50 ms 等于一个控制周期。跟踪器允许更高的里程计读数，旋转时下发的线速度仍为零。[规划器](../../../src/planning/local_planning/src/start_turn.cpp#L267)签发许可时仍检查 0.03 m/s 底盘实测速度和 350 ms 地图时效。许可有效期 200 ms、定位与 TF 时效 350 ms、四圆、偏移和障碍物保护不变。普通配置缺少新参数时沿用原值。

## 验证

- 用[复核脚本](replay.py)分别向切换前、构建版和安装版跟踪器输入相同的 9 个录包快照。按跟踪诊断时刻固定 ROS 时钟，匹配本轮里程计、许可、TF、NDT、目标和路径。独立域、仅本机、控制话题重映射。每个快照重复输入，检查末三条速度和制动信号。[旧版](baseline.json) 9/9 制动，[构建版](updated.json)和[安装版](installed.json)均为 0/9 制动，线速度指令全部为零。快照复核无法证明连续运行时不会再发生其他停车，也无法确认车辆已经完成转向。
- 跟踪 CTest 2/2 通过，覆盖正负速度、400 ms 边界、过期、定位和 TF 校验。[安装版双节点联测](chain.json) 17 个阶段通过，覆盖 0.500 m 偏移、0.501 m 超限、车角硬障碍和未知格拦截。
- [安装前备份与校验记录](/home/shelter/.cache/scout-continuous-w2-backup-pre-alignment-limits-20261214)。需恢复旧安装时，先停用 W2 节点，再运行下列命令。上一次 0.50 m 转轴偏移改动仍会保留。

```bash
python3 ~/.cache/scout-continuous-w2-backup-pre-alignment-limits-20261214/install_w2.py restore
```
