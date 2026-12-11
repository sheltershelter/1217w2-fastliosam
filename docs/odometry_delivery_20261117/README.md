# 里程计消费者滞后的进一步排查与诊断

日期：2026-11-17。基于 navigation_20261117_142552，不修改原始数据包。

## 当前能进一步确定的范围

实车原始数据已经证明：局部规划持有的里程计比录包同时收到的更新旧。
进一步对齐输出节奏，发现同一包中：

| 输出 | 消息数 | 最大录包接收间隔 |
| --- | --- | --- |
| 局部轨迹（包含失效时的空轨迹） | 2938 | **0.108672 s** |
| cmd_vel | 5871 | **0.071427 s** |
| tracking/state | 5872 | **0.071491 s** |

这些输出持续按约 10/20 Hz 更新，而里程计年龄反复跨过 0.5 s。
因此，**规划或控制整个主循环连续卡住半秒**不是与本包表现相符的主要解释。
应重点排查该里程计订阅的数据交付、DDS/ROS 接收与就绪通知、回调更新，而不是
直接认定路径计算或 LQR 一次计算耗时超过 0.5 s。

这是依据输出节奏缩小排查范围，不是现场线程调度追踪；DDS 接收线程或特定回调的
调度仍可能异常，不能据此宣布所有调度因素均已排除。

第一段的 0x53 航向位清零、源头暂停输出是另一项已确认的问题，仍需独立处理。

## 隔离对照结果

没有启动传感器、底盘驱动；测试使用 ROS_DOMAIN_ID=89，控制输出重映射到
`/delivery_probe/...`。没有向实车控制话题发布消息。

本机测试版本：rclcpp 16.0.21、rmw_fastrtps_cpp 6.2.10。测试显式选择 Fast DDS。
旧包没有保存当时的 RMW 环境，不能用本次测试环境倒推当时的全部配置。

### 订阅最小对照

一个 rclpy reliable/depth=10 发布器以 100 Hz 发布 Odometry，持续 8 s、800 条。

| 消费方式 | 回调数 | 回调入口消息年龄中位 | 最大年龄 |
| --- | --- | --- | --- |
| reliable/depth=1，重建 executor，10 Hz spin_some | 81 | 4.77 ms | 74.86 ms |
| reliable/depth=1，复用 executor，20 Hz spin_some | 161 | 4.33 ms | 24.39 ms |
| best-effort/depth=1，10 Hz spin_some | 81 | 8.51 ms | 78.59 ms |
| reliable/depth=10，持续 spin 的记录者 | 800 | 0.28 ms | 0.68 ms |

没有出现入口年龄超过 0.5 s。因此不能把现象直接归为“10 Hz 轮询必然读半秒旧消息”，
也不能认为单改 best-effort 就已找到并验证实车修复。
API 对 spin_some 的定义可核对本机 `/opt/ros/humble/include/rclcpp/rclcpp/executor.hpp`。

### 实际规划、控制二进制

在隔离域启动安装后的 local_planning、tracking，使用当前 trial 参数、合成的自由地图、
直线路径、TF、NDT 姿态和持续 100 Hz 里程计。暖机后观察约 9.8 s：

- 正常测试持续 TRACKING，速度指令达到 0.5 m/s，没有空轨迹和过期警告。
- 加入一个真实原始点云负载及三路预处理点云负载（各 10 Hz），同时临时录包约
  226 MB，仍没有复现半秒滞后。
- 这两组测试在增加诊断前后均验证过正常状态；不等于复现了真实雷达、PCL/NDT、
  地图计算、网络及全部并发负载，也不能排除实车长时间录制的负载影响。

### 故障注入：验证诊断确实区分不同情况

| 注入 | 观察结果 |
| --- | --- |
| 暂停源头里程计约 0.8 s | 回调计数停滞、距上次回调时间增长到约 0.8 s，触发过期制动，恢复后继续 TRACKING |
| 连续发送落后约 0.7 s 的时间戳 | 回调持续更新，入口消息年龄约 0.707 s，触发过期；与源头静默可区分 |
| 用 SIGSTOP/SIGCONT 暂停隔离的局部规划进程约 0.8 s | loop_gap 捕获 **884.2 ms**；正常循环工作耗时仍约亚毫秒，能够识别循环停顿 |

以上注入只作用于测试进程。全部进程已结束。

## 已加入并编译安装的诊断

新增两个 best-effort 的 String/JSON 话题：

- `/local_planning/input_timing`：每轮局部规划，通常 10 Hz。
- `/tracking/input_timing`：每轮控制，通常 20 Hz。

采样在原有单线程处理循环内完成，未引入后台线程或改变回调组。没有订阅者时不构造、
发布 JSON；有订阅时使用 best-effort/depth=5，降低诊断订阅方造成可靠传输等待的风险。
计时数据不参与控制决策。

| 字段 | 含义 |
| --- | --- |
| `stamp_ns` | 本轮发布诊断的 ROS 时间，整数纳秒 |
| `loop_count` | 累计循环次数 |
| `loop_gap_ms` | 两次循环开始之间的墙钟间隔，含上一轮工作、休眠和调度等待 |
| `spin_ms` | 本轮执行 spin_some 的墙钟耗时 |
| `compute_ms` | spin_some 返回后至控制输出完成的墙钟耗时 |
| `work_ms` | 本轮开始至诊断构造前的墙钟工作时间，不包含正常 loop_rate.sleep |
| `work_cpu_ms` | 同一主线程在工作阶段实际获得的 CPU 时间；不包含 TF 专用线程 |
| `odom_callback_count` | 进入里程计回调的累计次数，包括随后被拒绝的消息 |
| `odom_accepted_count` | 完成原有里程计/TF 有效更新的累计次数 |
| `odom_last_stamp_ns` | 最近进入回调的消息时间戳 |
| `odom_stamp_regressions` | 接收时间戳相对上一次接收倒退的累计次数 |
| `odom_entry_age_sec` | 最近一次进入里程计回调时，消息已经有多旧 |
| `odom_callback_gap_sec` | 最近两次进入里程计回调的间隔 |
| `odom_since_callback_sec` | 本轮距最近一次进入里程计回调的时间 |
| `odom_accepted_age_sec` | 本轮持有的最近有效里程计消息年龄 |
| `odom_since_accepted_sec` | 距最近一次有效更新的时间 |
| `odom_callback_duration_ms` | 最近一次成功更新的里程计回调耗时；若最新回调失败，该值仍是此前成功回调的数据 |

无有效样本或时间戳无效的浮点数据输出 null。CPU 与墙钟计时读取点相邻但不完全相同，
亚微秒级差异不应被解释为 CPU 时间超过真实墙钟时间。

## 下一轮怎样判读

| 同时观察到的现象 | 排查方向 |
| --- | --- |
| 源头/录包也没有新里程计；回调计数停滞 | 源头门控、传感器或上游断供 |
| 录包持续收到新消息，节点循环正常，但该节点回调计数停滞 | 该订阅的数据交付、接收就绪通知或回调选择 |
| 回调计数增长，入口消息年龄已经很大，而录包有同话题更新 | 该订阅接收到旧样本/排队延迟；按 stamp 匹配继续追踪 |
| loop_gap 大，work_ms 正常 | 循环工作以外的等待、调度或休眠异常 |
| spin_ms 或 compute_ms 大，work_cpu_ms 也大 | 对应阶段存在本线程计算负载 |
| work_ms 大，work_cpu_ms 明显小 | 对应阶段等待、锁、系统调用或被抢占；仍需线程跟踪进一步区分 |
| 回调计数增长但 accepted_count 不增长 | 检查速度有效性、TF 获取与其他原有接受条件 |

这些现象可以同时存在；一次源头暂停后也可能短暂收到延迟样本，需要联合原始输入及
完整时间线判断，不以一个最大值单独归因。

## 如何生效、如何录制

已成功构建安装 common、local_planning、tracking、running。重启原导航后生效。
速度、加速度、TF/里程计/地图超时、碰撞配置和现有控制输入 QoS 均保持原值。
trial YAML 与本轮 bag 配置快照 SHA-256 相同：
`65182000bcc800c00defa833a2bb61f397074a53b33eaaa2fbc888dac77d73de`。

原 `record_navigation.launch.py` 已自动加入这两个话题及对应 best-effort 录制 QoS，
无需新增录制参数。新的 manifest 同时记录 ROS_DOMAIN_ID、RMW_IMPLEMENTATION 等选定环境项，
未设置的项保存为 null，避免下一轮再次缺少环境依据。

直接查看：

```bash
source /home/shelter/ros2_ws/install/setup.bash
ros2 topic echo /local_planning/input_timing --once --full-length --qos-reliability best_effort
ros2 topic echo /tracking/input_timing --once --full-length --qos-reliability best_effort
```

每次录制仍须使用新的 bag_dir。实车复测前应先确认正常定位、规划与底盘状态；新增诊断
本身不修复已经发生的交付滞后。

## 验证产物

- `baseline_result.json`：四种订阅最小对照。
- `light_before_instrumentation/`、`loaded_before_instrumentation/`：增加诊断前的实际节点测试。
- `light/`、`loaded/`：加入诊断后的正常测试；含 JSON 回调与周期数据。
- `light_pause/`、`light_old_stamp/`、`light_consumer_pause/`：三种隔离故障注入。
- `diagnostic_recording_counts.json`：真实临时 rosbag 录到了 127 条局部规划诊断、256 条控制诊断。
- `recorder_manifest_probe.json`：未执行外部进程的安装版录包配置展开验证。
- `field_loop_output_cadence.json`：实车输出节奏统计。
- `production_build.log`、`cpu_timing_build.log`、`recorder_build.log`：构建结果。

源码变更：公共 input_timing.hpp；两个节点的回调和主循环中加入观察点；录包话题、QoS、
选定环境记录；相应依赖声明。没有修改规划/控制判断、执行器模式或里程计传输 QoS。

复现隔离测试时使用本目录 run_probe.py、probe_navigation.py。C++ 最小订阅测量程序
通过本目录 CMakeLists.txt 构建到 `/tmp/odometry_delivery_probe`；不会安装替代生产节点。
