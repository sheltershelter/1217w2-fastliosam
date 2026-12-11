# 底盘 ACTIVE / WAITING_INPUTS 反复切换修复

日期：2026-11-16。工作区 `/home/shelter/ros2_ws`。

已修复可在软件中确定复现的状态反馈边界问题，并构建安装。本次没有连接真实底盘，也没有向实车发布控制指令。最后一轮实车的每次切换没有原始 CAN 时序可核对，因此本次通过的是软件与本机模拟验证，实车连续性仍需确认；定位 TF / 局部地图更新超时也是独立的停车来源。

## 原因与修改

原 `status_timeout_sec=0.20` 与可能为 200 ms 的正常底盘状态周期相同。当正常反馈间隔稍晚至 0.202 秒时，`receive_status()` 判断上一帧已超时，清空控制输入；即使当前收到的是正常、CAN 模式、无故障状态，也会暂时进入 WAITING_INPUTS 并发零速度，直到下一轮控制输入到来。

修改内容：

- 状态反馈有效期从 **0.20 秒改为 0.30 秒**，在 200 ms 周期外增加 100 ms 余量。同步低速试车 YAML、常规 YAML、Watchdog 和 ROS 节点默认值。
- 保留控制指令与刹车释放 **0.25 秒**的独立超时；保留车辆故障、遥控接管、断线、工作线程停顿时的停车行为，以及真实超时恢复后必须重新收到控制输入的要求。
- 为输入清空保留具体原因，包括 STATUS_TIMEOUT、WAITING_STATUS、VEHICLE_FAULT、REMOTE_OR_UNKNOWN_MODE、WORKER_DELAY 等；不改变既有 ACTIVE、PARKED、WAITING_INPUTS 等状态名称。
- `/chassis/state` 增加反馈有效期、相邻状态帧间隔、本次连接的最大状态帧间隔、控制指令年龄、刹车信号年龄、最近输入清空原因；状态变化日志也带上反馈年龄、间隔及清空原因。

修改位置：

- [状态机与默认门槛](/home/shelter/ros2_ws/src/veh_io/scout_mini_base/scout_mini_base/protocol.py)。
- [驱动诊断快照与工作线程原因](/home/shelter/ros2_ws/src/veh_io/scout_mini_base/scout_mini_base/driver.py)。
- [ROS 参数与状态日志](/home/shelter/ros2_ws/src/veh_io/scout_mini_base/scout_mini_base/node.py)。
- [试车参数](/home/shelter/ros2_ws/src/common/config/scout_mini_navigation_trial.yaml:234)、[常规参数](/home/shelter/ros2_ws/src/common/config/scout_mini_navigation.yaml:232)。

## 验证

新增的 200 ms 抖动回归在修改前失败：0.202 秒的正常反馈间隔导致 ACTIVE 变为 WAITING_INPUTS。修改后，0.202 / 0.218 / 0.200 / 0.240 秒间隔均维持 ACTIVE。

底盘协议、故障与看门狗、GCAN TCP 测试共 **26 项通过**。新增检查还覆盖真实状态超时后停车、恢复后新输入要求，以及诊断原因/间隔的保留和重置。`common`、`scout_mini_base` 构建安装成功。

对安装后的真实 ROS 节点进一步验证：ROS 域 94、仅 localhost DDS，TCP 网关只绑定 `127.0.0.1` 随机端口，控制与诊断话题使用 `/status_probe/...`。读取的是安装目录的试车 YAML。

| 阶段 | 状态 | 实际发送的模拟 CAN 运动帧 |
|---|---|---|
| 正常状态帧约 0.21 秒一次，控制输入持续新鲜 | ACTIVE | 检查窗口 95 帧全部维持 0.15 m/s，无意外零帧 |
| 只停止状态反馈，持续发送新控制输入 | STATUS_TIMEOUT | 13 帧全部为零速度 |
| 恢复状态反馈，但不发新控制输入 | WAITING_INPUTS | 22 帧全部为零速度 |
| 重新发送刹车释放和速度指令 | ACTIVE | 50 帧全部恢复为 0.15 m/s |

产物：[验证脚本](/home/shelter/ros2_ws/docs/chassis_status_fix_20261116/runtime_probe.py)、[验证结果](/home/shelter/ros2_ws/docs/chassis_status_fix_20261116/runtime_results.json)、[逐帧观察](/home/shelter/ros2_ws/docs/chassis_status_fix_20261116/runtime_observations.json)、[安装节点日志](/home/shelter/ros2_ws/docs/chassis_status_fix_20261116/installed_node.log)。这些是本机模拟数据，不是实车记录。

## 下次实车核对

参数仅在启动时读取，重新启动当前导航才能生效：

```bash
source /home/shelter/ros2_ws/install/setup.bash
ros2 param get /scout_mini_base status_timeout_sec
ros2 topic echo /chassis/state --once --full-length
```

参数应为 0.3。新增字段含义：

- `status_age_sec`：当前最新状态帧年龄。
- `status_interval_sec`：最近两条有效状态帧的接收间隔。
- `max_status_interval_sec`：本次连接的最大接收间隔，重连后重置。
- `command_age_sec`、`brake_age_sec`：当前保存的两路输入年龄；输入已清空时为 null。
- `last_input_reset_reason`：最近一次输入清空的历史原因。它可以在恢复 ACTIVE 后继续保留，当前是否停车以 `state` 为准。

需在真实行驶中检查是否仍反复切换，并记录上述字段以及定位、局部地图和控制状态；本次软件修复不等同于已确认所有实车停顿消失。
