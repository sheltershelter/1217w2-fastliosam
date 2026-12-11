# 局部地图超时：机制、预处理优化与验证

日期：2026-11-17。基于 `navigation_20261117_134701` 的
[录包分析](/home/shelter/ros2_ws/docs/field_analysis_20261117_134701/README.md)。

## 超时是怎么触发的

本程序的数据流为：

```text
Fairy 原始扫描
  → lidar_preprocess（变换、裁剪、地面分离、两次邻域滤波、地面降采样）
  → /all_lidars_preprocessed_ros
  → grid_cost_map 收到新点云后生成局部地图
  → /grid_cost_map/local_occupancy_grid_map
  → local_planning 检查地图时间戳年龄与接收间隔
```

局部地图由点云回调触发，不会定时制造新地图；其时间戳保留输入扫描的时间。
`local_planning.map_timeout_sec=1.0`，地图消息的扫描年龄超过 1 s，或接收间隔超过 1 s，
都会使前置条件失效并立即发布空轨迹。控制器收到空轨迹后立即停车。

本轮局部地图每次到达时，扫描年龄中位约 0.306 s，因此之后只需再约 0.7 s 没有新扫描地图，
即可能触发超时。TF 放宽到 1.5 s 不会改变地图的 1.0 s 检查。

## 当前证据定位到了哪里

录包中，451 对相同扫描的“预处理点云→局部地图”接收时间差中位 **20.6 ms**，
95 分位约 **35.7 ms**、最大约 **71.6 ms**。秒级间隔主要需要从它们的上游输入供给继续检查。
这些差值不是直接 CPU 耗时。

预处理点云的最大录包间隔约 **1.936 s**，局部地图约 **1.938 s**；节点日志也独立确认过期。
但原始点云使用 best-effort 录制，录包本身缺少部分扫描，因此不能单凭该 bag 把根因归为
雷达硬件丢帧、网线问题或 CPU 满载。

源码检查发现预处理串行做两次独立的 RadiusOutlierRemoval。
为验证其开销，从本轮 bag 沿时间范围均匀抽取 12 帧完整真实扫描，每帧约 69120 个原始点，
在不启动传感器、底盘或导航的情况下重复 3 次测量：

| 优化前步骤 | 中位耗时 |
|---|---:|
| 栅格统计、裁剪与地面分离 | 3.47 ms |
| 非地面点邻域滤波 | 40.48 ms |
| 地面点邻域滤波 | 30.37 ms |
| 地面体素降采样 | 0.71 ms |
| 合计 | 74.90 ms |

这是离线单进程计算测量，不等于实车并发负载下的总延迟，也不能解释全部近 2 s 的空洞。
它确认了两次滤波是值得优化的计算热点，栅格精度无须为了这一项测量而降低。

## 本次已实施的改动

1. 在 `ClipCloud()` 中并行处理两个独立点云：主线程处理非地面点，另一线程处理地面点及其降采样。
   两路各有独立滤波对象和输出容器，合并结果前等待完成。
2. 增加启动参数 `parallel_filters`，默认 `true`；启动时设为 `false` 可恢复串行滤波。
   它在启动时读取，运行中修改参数不会重建处理流程。
3. 单雷达回调增加约每秒一条 `Preprocess timing` 日志，包括扫描时间戳、输入年龄、
   相邻回调间隔、总耗时、分离/滤波/降采样耗时、发布耗时和点数。
4. 保持地图 1.0 s、TF 1.5 s、点云队列深度 1，以及现有空间裁剪、邻域阈值和降采样尺度。
   输出继续使用原始扫描时间戳，没有用当前时间替换旧数据时间。

修改文件：

- `/home/shelter/ros2_ws/src/slam/lidar_preprocess/src/preprocess_core.cpp`
- `/home/shelter/ros2_ws/src/slam/lidar_preprocess/include/lidar_preprocess/preprocess.h`
- `/home/shelter/ros2_ws/src/slam/lidar_preprocess/launch/single_lidar_preprocess.launch.py`
- `/home/shelter/ros2_ws/src/slam/lidar_preprocess/CMakeLists.txt`

已执行 `colcon build --packages-select lidar_preprocess`，构建安装成功。

## 验证结果

在相同 12 帧上，分别用新代码的串行模式及并行模式，各重复 3 次：

| 模式 | 单帧中位耗时 | 95 分位 | 最大耗时 |
|---|---:|---:|---:|
| 串行 | **73.66 ms** | 75.63 ms | 77.00 ms |
| 并行 | **48.76 ms** | 51.75 ms | 54.75 ms |

单帧中位耗时减少约 **33.8%**。并行任务会受内存带宽和 CPU 竞争影响，因此不是简单将两路
耗时完全重叠后的理论值。

每帧分别比较合并点云、非地面点云、地面点云，**36 份输出的 XYZ/intensity 按原始顺序逐字节一致**。
这验证了所测试扫描上输出数据没有变化，不等于所有实车场景已经验证。

安装后二进制另在 ROS domain 96、localhost 中接收 6 条带新时间戳的真实点云：

- 6 条输入均收到输出。
- 输出与串行/并行离线参考逐字节一致。
- `frame_id=veh`，原始输入时间戳保留到现有 PCL 微秒精度。
- `Preprocess timing` 日志正常产生，标记 `parallel=1`。
- 没有启动硬件驱动或车辆控制节点。测试脚本最后强制结束隔离的预处理进程。

产物：

- [baseline_summary.json](baseline_summary.json)：优化前分段测量。
- [benchmark_summary.json](benchmark_summary.json)：串行/并行对照。
- [output_hashes.json](output_hashes.json)：36 份输出的 SHA-256。
- [runtime_result.json](runtime_result.json)、[runtime_probe.log](runtime_probe.log)。
- [build.log](build.log)、[source_hashes.json](source_hashes.json)。
- `baseline_preprocess_core.cpp`：测量前源码留档。

## 下一轮如何应用和判断

重新 source 并重启原来的导航命令，新的预处理二进制会自动使用并行滤波。
本次没有自动启动导航或修改底盘状态。

```bash
source /home/shelter/ros2_ws/install/setup.bash
# 重新运行原来的 auto_drive 启动命令，仍使用本轮试车 YAML。
```

运行后可确认：

```bash
ros2 param get /lidar_preprocess parallel_filters
# Boolean value is: True
```

继续用 `record_navigation.launch.py` 记录同一类测试。它已经录制 `/rosout`，因此新耗时日志
会随 bag 保存。日志判读：

| 现象 | 下一步检查 |
|---|---|
| `callback_gap` 很大，而 `total` 正常较短 | 扫描供应、DDS 接收或调度；需结合驱动发布时间、UDP 包计数和系统观测区分 |
| `total` 很大，`obstacle/ground` 主导 | 滤波计算与 CPU 竞争；可评估专用处理线程或局部地图专用轻量分支 |
| `publish` 很大 | 大点云序列化、可靠传输回压和订阅端负载 |
| `input_age` 入回调时已经很大 | 排查到达前的排队/传输及上游时间戳，不宜只优化地图生成 |

诊断日志每秒节流，单条只反映该次回调，不会完整记录全部帧；如仍有空洞，可结合 bag 中
扫描时间戳、地图/定位与节点日志继续对齐，必要时短时加密诊断。

更深入的方案是把实时避障地图与较重的定位/建图处理解耦，给局部地图保留独立的新帧处理通道；
实施前仍需验证车身去除、低障碍保留和噪声过滤效果。
若物理雷达数据或传输本身停止，这种架构也不能凭空生成新观测。

将局部地图阈值也改成 1.5 s 只能放宽容忍，不能消除数据空洞。在 0.5 m/s 下，
更长的数据年龄意味着车辆可能多走数十厘米再触发失效，需联合新鲜度与制动余量评估。
重复发布旧地图并改成当前时间会掩盖旧数据，不作为修复方案。

**尚未完成新的实车复测；不能据离线 34% 提速宣称 42 次地图超时已经消除。**

## 复现离线验证

```bash
source /opt/ros/humble/setup.bash
source /home/shelter/ros2_ws/install/setup.bash
python3 /home/shelter/ros2_ws/docs/local_map_timeout_20261117/benchmark.py
ROS_DOMAIN_ID=96 ROS_LOCALHOST_ONLY=1 \
  python3 /home/shelter/ros2_ws/docs/local_map_timeout_20261117/runtime_probe.py
```

第一条脚本从原始 bag 重取 12 帧，在 `/tmp/local_map_timeout_bench` 编译独立测试程序并运行；
不安装程序或修改生产源码。第二条只启动安装后的预处理节点和合成发布测试节点。
