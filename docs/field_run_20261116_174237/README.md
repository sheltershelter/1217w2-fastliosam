# 2026-11-16 实车运行日志归档

时间均为北京时间（Asia/Shanghai）。用户反馈最后小车已正常行驶；以下内容是本机日志可以直接核实的记录。

## 找到的运行记录

- 对应启动：2026-11-16 17:39:50，launch PID 19233；底盘驱动 PID 19262，控制器 PID 19260。
- 17:40:05.775：控制器收到地图坐标系目标 `(25.806, -0.050)`，见 [controller.log](/home/shelter/ros2_ws/docs/field_run_20261116_174237/raw_logs/controller.log:58)。
- 17:42:37.268：底盘驱动进入 `ACTIVE`，见 [chassis.log](/home/shelter/ros2_ws/docs/field_run_20261116_174237/raw_logs/chassis.log:301)。
- 17:42:37.325：控制器非零速度 `v=0.020 m/s, w=0.036 rad/s`，见 [controller.log](/home/shelter/ros2_ws/docs/field_run_20261116_174237/raw_logs/controller.log:602)。
- 17:42:45.175：控制器输出 `v=0.200 m/s, w=0.020 rad/s`，见 [controller.log](/home/shelter/ros2_ws/docs/field_run_20261116_174237/raw_logs/controller.log:630)。
- 17:42:57.275、17:42:57.525：记录到零速度，随后恢复非零速度。
- 17:43:01.775：这轮最后一条非零指令 `v=0.200 m/s, w=0.059 rad/s`，见 [controller.log](/home/shelter/ros2_ws/docs/field_run_20261116_174237/raw_logs/controller.log:689)。
- 17:43:02.075 起：控制器输出零速度，见 [controller.log](/home/shelter/ros2_ws/docs/field_run_20261116_174237/raw_logs/controller.log:690)。

主要非零指令记录位于 17:42:37～17:43:01，首末样本间隔约 24.45 秒，包含零速间断。该窗口共 84 条非零指令日志；最大线速度指令 0.20 m/s。控制器只按约 250 ms 节流打印，CSV 并非完整的控制话题采样。

这轮还在 17:41:00.925～17:41:01.525 有过短暂非零指令，早于最后的主要运行窗口。

## 原始日志与导出文件

- [控制器原始日志](/home/shelter/ros2_ws/docs/field_run_20261116_174237/raw_logs/controller.log)
- [底盘原始日志](/home/shelter/ros2_ws/docs/field_run_20261116_174237/raw_logs/chassis.log)
- [局部规划原始日志](/home/shelter/ros2_ws/docs/field_run_20261116_174237/raw_logs/local_planning.log)
- [NDT 定位原始日志](/home/shelter/ros2_ws/docs/field_run_20261116_174237/raw_logs/ndt_localizer.log)
- [启动日志](/home/shelter/ros2_ws/docs/field_run_20261116_174237/raw_logs/launch.log)
- [控制指令日志导出](/home/shelter/ros2_ws/docs/field_run_20261116_174237/controller_commands.csv)：771 条打印记录。
- [底盘状态变化导出](/home/shelter/ros2_ws/docs/field_run_20261116_174237/chassis_state_changes.csv)：438 条状态变化。
- [配置快照](/home/shelter/ros2_ws/docs/field_run_20261116_174237/navigation_trial_snapshot.yaml)：归档时复制的当前试车配置，保留三圆半径 0.30 m、TF 有效期 1.0 s、线速度上限 0.20 m/s。
- [原始路径与 SHA-256](/home/shelter/ros2_ws/docs/field_run_20261116_174237/sources.json)：用于检查归档副本与原文件一致。

## 记录范围

日志支持“控制器生成了非零速度、底盘驱动多次进入 ACTIVE”这一结论。底盘驱动在同一窗口也多次记录 WAITING_INPUTS / PARKED，不能据此宣称全程连续、稳定行驶。

在两个 ROS 工作空间及 Documents、Downloads 中，仅找到 11 月 13 日 17:46 和 11 月 16 日 11:00 的 bag，未找到 17:42 这段实车测试的 bag。当前节点已退出，也未发现对应的实测轮速或轨迹 CSV。没有完整的 `/chassis/measured_twist`、定位轨迹和到达状态记录，因此无法从现有日志核实实际里程、实测最高速度或是否到达终点；也不能直接回放这次完整测试。
