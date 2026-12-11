# 0.5 m/s 规划控制试验与数据记录

更新：2026-11-17；工作区 `/home/shelter/ros2_ws`。

## 速度配置

修改的配置是 `src/common/config/scout_mini_navigation_trial.yaml`：

| 节点 | 参数 | 修改前 | 修改后 |
|---|---|---:|---:|
| `/path_follow` | `desired_speed` | 0.2 | 0.5 m/s |
| `/path_follow` | `Linear_max` | 0.2 | 0.5 m/s |
| `/scout_mini_base` | `linear_limit` | 0.2 | 0.5 m/s |

保留线加速度 0.1 m/s²、角速度上限 0.3 rad/s、转弯降速、到点减速和现有超时/障碍检查。
因此 0.5 m/s 是直行目标和速度上限，并非任意时刻都强制行驶 0.5 m/s。
从静止按该加速度升至 0.5 m/s 至少需要约 5 s。

局部规划 `U_MIN=0.2` 是预测速度下限，不是实际速度上限；其预测会使用当前惯导测得速度。
全局规划输出几何路径，没有单独的巡航速度参数。
通用配置 `scout_mini_navigation.yaml` 保留原值；本轮必须明确使用试车配置。

当前定位 TF 容忍 1.5 s；在 0.5 m/s 下，1.5 s 对应约 0.75 m 行程。
提高速度没有修复之前定位链路的延迟，应结合录包检查定位与车体的实际一致性。

`common`、`running` 已构建安装；源配置与安装配置一致。
底盘限速为启动时只读参数，重启导航后才应用新值。

```bash
source /opt/ros/humble/setup.bash
source /home/shelter/ros2_ws/install/setup.bash

ros2 launch running auto_drive.launch.py \
  map_file:=/home/shelter/ros2_ws/src/map/2026-11-17_11-22-07/2026-11-17_11-22-08.pcd \
  initial_heading_target_file:=/home/shelter/ros2_ws/src/map/2026-11-17_11-22-07/heading_target.txt \
  navigation_params_file:=/home/shelter/ros2_ws/src/common/config/scout_mini_navigation_trial.yaml \
  start_chassis:=true
```

上例地图是此前本机实际使用的文件；若本轮换地图，导航与录包的 `map_file` 一起更换。
结束旧导航后再启动上例。先启动录包，再发本次目标。

可另开终端确认参数（每个终端先加载 ROS 和工作区环境）：

```bash
ros2 param get /path_follow desired_speed
ros2 param get /path_follow Linear_max
ros2 param get /scout_mini_base linear_limit
```

三项均应为 0.5。

## 录制本次试验

新增 `running/record_navigation.launch.py`，只启动 rosbag2 recorder，不启动传感器、
定位、控制器或底盘。已经运行导航时，使用此入口；原来的 `record.launch.py` 是传感器录制入口。

另开终端，在下发本次目标前执行：

```bash
source /opt/ros/humble/setup.bash
source /home/shelter/ros2_ws/install/setup.bash

bag_dir="/home/shelter/ros2_ws/bags/navigation_$(date +%Y%m%d_%H%M%S)"
echo "$bag_dir"
ros2 launch running record_navigation.launch.py \
  bag_dir:="$bag_dir" \
  navigation_params_file:=/home/shelter/ros2_ws/src/common/config/scout_mini_navigation_trial.yaml \
  map_file:=/home/shelter/ros2_ws/src/map/2026-11-17_11-22-07/2026-11-17_11-22-08.pcd
```

看到 recorder 开始 recording 后，回到 RViz 发目标并进行本轮试验。
录包后才发布的目标可以被录下；若先发目标再开 recorder，普通 volatile 目标话题不会补发旧目标。
输出目录由 recorder 创建，不要提前 `mkdir "$bag_dir"`；每轮使用新目录。

默认 `record_sensors:=true`，包含原始雷达、INS 原始报文及预处理点云，可分析 TF 延迟来源，
也保留离线重新定位所需输入。若只需记录规划控制、希望减少持续点云写盘，在命令末尾加
`record_sensors:=false`；此模式不录原始扫描和 `/ins/raw`，不适合从原始传感器重算。

录包按 **1 GiB 或 300 s，先达到者**分卷；分卷后继续录制，直到手动停止。

| 数据 | 主要话题 | 可以检查什么 |
|---|---|---|
| 任务与规划 | `/move_base_simple/goal`、`/global_planning/path`、`/local_planning/pdt_path_in_map` | 目标、规划路线、局部轨迹变化 |
| 定位 | `/tf`、`/tf_static`、`/ndt_out/ndt_pose`、`/odom_by_imu_gnss`、`/gnss`、`/imu/raw_data` | 估计行驶轨迹、定位更新间隔和时间戳年龄 |
| 控制与反馈 | `/cmd_vel`、`/brake`、`/chassis/measured_twist` | 指令与底盘实际反馈速度是否一致、制动状态 |
| 状态与日志 | `/tracking/state`、`/chassis/state`、`/rosout`、`/parameter_events` | 阻断、底盘状态切换、运行中的调参 |
| 地图与候选路径 | 全局/局部栅格、全局 PCD、局部候选路径等 | 障碍判断、地图更新及路径选择 |
| 原始传感器（默认开启） | `/rslidar_points_fairy`、`/ins/raw`、`/all_lidars_preprocessed_ros` | 区分雷达输入、预处理与定位输出的延迟 |

完整话题列表写入本轮 `_context/manifest.json`。静态 TF、全局地图、全局路径等使用对应
transient-local QoS，允许 recorder 晚于导航启动时接收保留数据。

## 停止与保存

试验完成并停车后，在**录包终端**按 Ctrl+C，等待 recorder 正常退出，然后执行：

```bash
ros2 bag info "$bag_dir"
```

无需调用 `/map_saver/save`：这是已有地图上的导航试验录包，由 Ctrl+C 正常结束保存。
目录结构：

```text
bags/
├── navigation_时间戳/
│   ├── metadata.yaml
│   ├── navigation_时间戳_0.db3
│   └── ...                       # 可能有多个分卷
└── navigation_时间戳_context/
    ├── navigation_params.yaml
    ├── recorder_qos.yaml
    ├── manifest.json             # 来源路径、SHA-256、录制话题、命令和准备时间
    └── map/                      # 指定 map_file 时生成
        ├── 地图.pcd
        ├── config.yaml           # 源目录存在时保存
        └── heading_target.txt    # 源目录存在时保存
```

保留整个 bag 目录及 `_context`，包含全部分卷。检查 `/cmd_vel`、`/chassis/measured_twist`、
`/tracking/state`、TF、定位和局部轨迹消息数非零；地图/静态 TF 可能只发布一条。
录制终端若提示丢消息/缓存不足，也应保留该提示，不能把 bag 视为完整无损记录。

自动复制的 `navigation_params.yaml` 是传入 YAML 的配置快照，不代表所有运行中参数。
如果在运行中用 `ros2 param set` 等方式临时调参，可在另一终端另存实际参数：

```bash
# 将下面路径替换为本轮实际输出路径；与录包终端打印的路径对应。
FIELD_CONTEXT=/home/shelter/ros2_ws/bags/navigation_本轮时间戳_context
mkdir -p "$FIELD_CONTEXT/runtime_params"
for node in /path_follow /scout_mini_base /global_planning /local_planning /ndt_localizer_core /grid_cost_map; do
  ros2 param dump "$node" --output-dir "$FIELD_CONTEXT/runtime_params"
done
```

NDT/TF 给出的轨迹是定位估计，轨迹误差分析不等于外部真值精度评估。
离线回放包含 `/cmd_vel`、`/brake` 的 bag 时应与实车执行节点隔离，避免记录的指令被实车执行。

## 验证记录

`colcon build --packages-select common running` 成功；检查速度三项均为 0.5，
角速度/加速度仍为 0.3 rad/s、0.1 m/s²，TF/NDT 位姿限制仍为 1.5 s；配置与安装副本一致。

`runtime_probe.py` 使用 ROS domain 95、localhost 和合成数据运行安装后的录包入口。
只有测试发布节点及 recorder，不启动或连接车辆：

```bash
source /opt/ros/humble/setup.bash
source /home/shelter/ros2_ws/install/setup.bash
ROS_DOMAIN_ID=95 ROS_LOCALHOST_ONLY=1 \
  python3 /home/shelter/ros2_ws/docs/navigation_record_20261117/runtime_probe.py
```

测试通过：记录 20 条合成速度指令；接收到 recorder 启动前仅发布一次的静态 TF 与状态；
Ctrl+C 后生成可读取的 SQLite 和 metadata；配置、QoS、地图及 GNSS/航向文件共 5 份快照
的哈希一致；`record_sensors=false` 不请求原始点云。详见
[测试结果](runtime_result.json) 和 [测试日志](runtime_probe.log)。

没有进行 0.5 m/s 的实车性能验证，没有自动启动本轮正式录包。
