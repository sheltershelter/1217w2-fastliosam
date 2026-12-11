# DETA100 建图后处理数据约定

输入为 `/ins/raw` JSON 中的 `MSG_STATUS`（0x53）、`MSG_EULER_ORIEN_STD_DEV`（0x56）
和 `MSG_SYS_STATE`（0x50）。系统无告警、姿态和导航已初始化且有近期航向状态时，才处理 0x50。
建立原点时要求 0x53 航向位为 1，并等待可信 GNSS 定位。

运行中航向位清零时，允许用清零之后且不超过 0.20 秒的 0x56 航向标准差继续输出，默认上限 1.0°。
清零后最多等 0.05 秒配对 0x56。标准差超限、无效或缺失时暂停惯导后处理输出，并向规划发布航向失效事件。
将启动参数 `max_heading_std_deg` 设为 `0.0` 可恢复直接按 0x53 航向位判定的行为。

## GNSS 跳变拦截

默认要求 RTK 固定解。每帧坐标还要通过范围、水平位置标准差（原报文提供时）和位移一致性检查。
根据上一可信坐标与 0x50 速度估计位移，拦截和车辆运动不一致的位置。报文断档时适当放宽容差，放宽量有上限。
启动和中断恢复默认均要求连续 3 帧满足条件。运行后始终沿用已建立的原点。

如果惯导运动数据断过且原参考点无法通过检查，可在停车后用 `/ndt_out/ndt_pose` 与
`/chassis/measured_twist` 核对从最后可信定位开始的相对运动。需要最近 8 秒内的可信参考点、
连续的 NDT 和轮速记录，以及至少连续 3 帧通过位移、航向和高度检查的 RTK 固定解。

位置被拒时暂停 `/gnss`、`/odom_by_imu_gnss` 和 `/odom_by_imu_gnss_init`。
惯导状态及数据持续有效时，`/imu/raw_data` 继续输出，历史兼容字段中的高度暂用最近一次平滑高度。
持续失锁或运动数据断档导致位置长期无法通过检查时，定位话题会持续暂停，依赖里程计新鲜度的控制仍按原超时策略处理。

| 启动参数 | 默认值 | 含义 |
|---|---:|---|
| `gnss_horizontal_tolerance_m` | 0.35 | 水平位移残差的基础容差（m） |
| `gnss_vertical_tolerance_m` | 0.5 | 高度变化残差的基础容差（m） |
| `max_gnss_horizontal_std_m` | 0.5 | 纬度和经度方向合成标准差上限（m） |
| `gnss_confirmation_samples` | 3 | 建立原点或恢复定位所需的连续可信帧数 |
| `enable_gnss_gap_recovery` | `true` | 启用停车后的 NDT 与轮速交叉核对 |

## 坐标与加速度

当前设备报文采用 NED 世界系、FRD 机体系（前、右、下）。发布的
`/imu/raw_data` 采用 ENU 世界系、FLU 机体系（前、左、上），frame 为 `imu_link`。

| 项目 | 原始报文到后处理输出 |
|---|---|
| roll / pitch / yaw | `roll`、`-pitch`、`wrap(pi/2-heading)` |
| 加速度 | `(ax, -ay, -az)`，m/s²，含重力的比力 |
| 角速度 | `(wx, -wy, -wz)`，rad/s |
| IMU 安装静态 TF | `veh → imu_link`，平移 `(-0.1273, 0, 0.2511666667)`，旋转为零 |

公共静态 TF 中保留原有绕 X 旋转 π 的 `imu_gnss` 设备 FRD frame，新增同位置的
`imu_link` FLU frame。LeGO-LOAM 的当前 IMU 回调不会自行查询 TF 转换，必须直接收到上述 FLU 数据。
`/odom_by_imu_gnss` 及其 init 输出的角速度也采用 FLU。

本适配器只使用 0x50 **同一报文**的姿态及加速度，不读取或合并 0x62
`MSG_BODY_ACCELERATION` 的同名字段。当前已有 11 月 13 日录包的 0x50 Z 加速度约为
−9.8 m/s²；转换后，水平静止应为 Z≈+9.8 m/s²。更换固件或报文源后，需要重新核实其比力语义。
已经去重力的加速度不能再次交给 LeGO 的重力补偿公式。

`pitch_offset` 为转换后 FLU 俯仰角的校准量（rad），节点与 launch 默认均为 `0.0`。
只在独立测得姿态偏差时设置；它不是修复符号错误的参数，非零值会改变重力补偿结果。

## 滑动窗口与后端兼容

姿态角使用 `atan2(mean(sin θ), mean(cos θ))` 的圆周均值。
角度方差使用围绕均值的最短角差，单位 rad²；例如 179° 和 −179° 输出约 ±180°，不会输出 0°。
合成方向长度小于 `1e-6` 时（如两个相反方向），均值不确定，暂停派生输出并报告准备状态，直到窗口恢复一致。

保留 LeGO 后端对 `angular_velocity_covariance` 的历史自定义协议：
索引 0 为相对高度，1/2/3 为 roll/pitch/yaw 的角度值（度），4/5/6 为其弧度值。
其中 pitch 已包括 `pitch_offset`，与四元数一致。这个数组不是标准角速度协方差；
需要标准 IMU 消息的通用消费者应使用驱动的 `/ins/imu` 并核对其有效性。

## 离线回归

不启动 ROS 节点、驱动或执行器：

```bash
cd /home/shelter/ros2_ws
source /opt/ros/humble/setup.bash
source install/setup.bash
PYTHONDONTWRITEBYTECODE=1 python3 -m unittest discover \
  -s src/veh_io/deta100_process/test -p 'test_*.py' -v
```

测试覆盖四个朝向、独立旋转矩阵基变换、水平/倾斜重力残差、角速度符号、跨界均值与方差、
后端自定义字段、状态/非有限值拦截、方向不确定时暂停输出，以及固定解跳变、失锁恢复和报文断档。

在线/离线建图 `use_imu=true` 保持不变。合成输入回归不能证明时间同步、外参、动态滤波或地图质量；
实车静止及手动缓慢转向后仍需逐项检查方向、重力残差和姿态连续性。
