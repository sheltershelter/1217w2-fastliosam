# 当前 SCOUT MINI 链路说明

当前车辆使用 Fairy + DETA100 导航和 `scout_mini_base` 执行节点，速度接口为 `/cmd_vel`，停车请求为 `/brake`。启动命令和参数以 `docs/planning_control_test_guide_2026-11-11.md` 为准。

旧 UWB 跟随 launch 不属于当前车辆链路。`FOLLOW_START`、`FOLLOW_OPERATION`、`FOLLOW_END` 保留协议枚举值，明确返回不支持，不启动旧车型程序，也不把系统状态误置为 FOLLOW。

remote 的旧自动启动命令尚未传入当前入口必需的 `map_file`，也有旧机器工作区路径，因此本轮不作为实车启动入口。请按测试手册使用显式地图和 YAML 的命令行启动。后续若迁移远程启动，需要另外接入并校验这些配置；本轮未启动 TCP 服务或发送任何远程消息。

现有命令已经显式使用 bash；无需为运行本包修改系统 `/bin/sh` 指向。
