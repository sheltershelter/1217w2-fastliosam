# 2026-11-17 14:41 新地图定位启动失败

## 结论

`ndt_localizer_core` 读取新地图的 GNSS/map 标定点时抛出
`Saved GNSS/map waypoints do not define a reliable transform` 并退出（-6）。
因此 NDT 没有发布动态 `odom → veh`，已有的 `map → odom` 与车体 TF 树断开。
规划和跟踪节点的 disconnected trees 报错是下游结果。

失败地图：`/home/shelter/ros2_ws/src/map/2026-11-17_14-32-40/2026-11-17_14-35-35.pcd`。
启动日志：`/home/shelter/.ros/log/2026-11-17-14-41-56-720713-shelter-Legion-Y7000P-IAH7-24186/launch.log`。

## 标定证据

根据该地图同目录的 config.yaml，按定位节点的地球半径和 ENU 计算方式复算：

| 标记的累计里程 (m) | GNSS 相对起点直线位移 (m) | 地图相对起点直线位移 (m) |
| --- | --- | --- |
| 0 | 0 | 0 |
| 0.5 | 0.0154 | 0.0480 |
| 1.0 | 0.0198 | 0.0139 |
| 1.5 | 0.0220 | 0.0078 |
| 2.0 | 0.4672 | 0.2849 |

累计里程与直线位移本来就是不同量；但这里前三个采样点的地图位置与 GNSS
位置均几乎没有离开起点，不能提供所需的有效标定基线。
定位节点使用的 `hypot(dot_sum, cross_sum)` 为 **0.133573 m²**，低于门限 **1.0 m²**。
数值复算保存在 calibration_analysis.json。

原始 map_saver 日志表明 14:35:39、42、46、48 就已经采满 0.5/1/1.5/2 米点，
14:38:44 才保存地图。后续正常移动不会替换这些已收满的点。

采样代码 `src/slam/map_saver/src/map_saver.cpp` 的 `on_gnss` 将相邻 GNSS 修正量的
距离逐次累加，超过 0.5/1/1.5/2 米即采样，没有核对对应 SLAM 位移。
静止时 GNSS 抖动也会累积里程，与这次数据的表现一致。
另外最新 TF 回退没有时间差校验；本次五点没有保存各自时间戳，不能据此排除
时间配对误差。现有五点不足以可靠重建 GNSS 到地图的变换。

PCD 是 HEIGHT=1、POINTS=27119 的累计地图格式。本次启动失败来自 GNSS 标定检查，
不能据此判断 PCD 几何质量已经通过实车验证。

## 先使用手动初始位姿

现有安装的组合 launch 可以把 `use_gnss:=false` 传到 NDT，无须修改源码或重新编译。
结束旧导航后启动：

```bash
cd /home/shelter/ros2_ws
source install/setup.bash
ros2 launch running auto_drive.launch.py \
  map_file:=/home/shelter/ros2_ws/src/map/2026-11-17_14-32-40/2026-11-17_14-35-35.pcd \
  use_gnss:=false \
  navigation_params_file:=/home/shelter/ros2_ws/src/common/config/scout_mini_navigation_trial.yaml \
  start_chassis:=true
```

此方式要删除原来的 `initial_heading_target_file:=...` 参数。它与 use_gnss=false
不能同时使用。关闭的是 NDT 的 GNSS 初始化/恢复，传感器驱动与 IMU 预处理仍启动。

RViz Fixed Frame 选 map，点 **2D Pose Estimate**，在车辆实际位置按住并拖出实际朝向。
等待 NDT 配准收敛且实时点云与地图对齐，再用 **2D Goal Pose** 设置终点。
每次启动该手动模式都需要重新设置初始位姿。恢复 GNSS 自动初始化则需要重新采集
有充分有效位移、时间配对可靠的标定点，不能只修改坐标或降低门限。

原日志还显示底盘 `REMOTE_OR_UNKNOWN_MODE`；它是另一项独立阻塞，恢复定位后
需要确认底盘处于线控模式。

## 已执行的验证与范围

- `check_manual_launch.py` 展开整个已安装的 auto_drive launch，拦截所有 Node 和
  ExecuteProcess，不启动硬件。确认 GNSS=false、heading target 为空，新地图和 trial
  参数正确，底盘节点条件为开启。结果在 manual_launch_parameters.json。
- `probe_manual_localization.py` 只在 localhost、ROS_DOMAIN_ID=98 中启动已安装的
  map_loader/NDT。读取全部 27119 点，确认节点存活、手动初始化之前不发布车辆 TF
  或定位姿态。发送初始位姿及已知位姿的合成扫描后，NDT 收敛，得分 5.27997（门限
  3.0），发布定位和 odom→veh。退出后测试进程已停止。
- 合成扫描来自该 PCD，验证的是手动初始化流程，不代表实车定位精度、地图几何或
  整体导航已验证。没有启动驱动、规划、控制，也没有发布速度或制动命令。
- 新日志中预处理 `parallel=1`，回调间隔约 100 ms，计算约 37～57 ms；之前的并行
  预处理优化已生效。此短日志在 NDT 退出条件下采集，不能据此断言实车卡顿已解决。

本次没有修改生产源码、超时、速度、碰撞参数或原始地图标定文件；仅新增诊断和
隔离验证文件。原始 config.yaml、heading_target.txt、map_saver 日志已复制保留。
