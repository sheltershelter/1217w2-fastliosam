# deta100_ins

DETA100 惯导（经 GCAN-212 网关）接入 ROS2。

## 节点

`deta100_ins` 节点从 GCAN-212 的 TCP 端口读 CAN 帧，还原成 FDILink 帧并解码，
发布成标准 ROS2 话题。

| 话题 | 类型 | 内容 |
|------|------|------|
| `<prefix>/bytes` | `std_msgs/msg/UInt8MultiArray` | 原始 FDILink 帧（逐字节，含 CRC）|
| `<prefix>/raw` | `std_msgs/msg/String` | 全部字段 JSON |
| `<prefix>/imu` | `sensor_msgs/msg/Imu` | 姿态 + 角速度 + 比力 |
| `<prefix>/odometry` | `nav_msgs/msg/Odometry` | 位置 + 速度 |
| `<prefix>/pose` | `geometry_msgs/msg/PoseStamped` | 位置 + 姿态 |

## 命令

```bash
ros2 run deta100_ins deta100_ins_node     # 起节点
ros2 run deta100_ins deta100_ins_record   # 录包 + 对拍
ros2 run deta100_ins deta100_ins_raw      # 终端看数据
ros2 run deta100_ins deta100_ins_check <bag_dir>
ros2 run deta100_ins deta100_ins_survey <bag_dir>
ros2 run deta100_ins deta100_ins_dump <bag_dir> <out.bin>
ros2 run deta100_ins deta100_ins_selftest
```

## 参数

见 `config/params.yaml`。

## 坐标系与航向

原始姿态按「设备机体系到 NED（北、东、下）」解释。`MSG_AHRS` 的
`Q1,Q2,Q3,Q4` 为 `w,x,y,z`；`MSG_QUAT_ORIEN` 和 `UKF_QUAT` 的
`Q0,Q1,Q2,Q3` 为 `w,x,y,z`。姿态始终从单帧完整四元数更新。

`device_body_frame` 默认为 `frd`（设备 X 前、Y 右、Z 下），请核对设备外壳
轴向；若原始机体系为 X 前、Y 左、Z 上，设置为 `flu`。输出的 `imu_link`
采用 FLU（前、左、上），世界系 `map` 采用 ENU（东、北、上）。姿态同时
转换世界系和机体系；机体角速度和比力同步转换到 FLU。静止水平时，比力
Z 应约为 +9.8 m/s²。`frame_id` 与 `child_frame_id` 应指向该输出机体系，
更改名称不会执行额外的安装角旋转。

`imu.linear_acceleration` 仅使用 `MSG_RAW_SENSORS`（0x58）、`MSG_IMU`（0x40）
或 CAN `IMU_ACCEL` 的单帧原始加速度计比力，不使用 `BODY_ACCELERATION_*`。
实测 0x62 的该组字段已去重力，且会与 0x50 的同名字段混淆。尚未收到原始
加速度计数据时，`linear_acceleration_covariance[0]` 为 -1，表示该项暂不可用。
收到后缓存最近完整三轴比力，再转换为 FLU；仍需注意跨报文缓存的采样时间差。

`pose` 和 `odometry.pose` 中的位置、姿态使用 ENU。按 ROS 消息定义，
`odometry.twist` 的线速度和角速度使用 `child_frame_id` 对应的 FLU
机体系；在获得首帧姿态前，线速度暂填零。

设备采用北为 0°、顺时针为正的 HEADING 时，输出 yaw 满足
`yaw_ENU = 90° - HEADING`（按 ±180° 归一化）。朝北、东、南、西分别
对应 ROS yaw 的 90°、0°、−90°、±180°。该转换不校准磁偏角或安装角，
也不证明设备绝对航向准确；与手机比较时仍需统一真北/磁北参考。
`bytes`、`raw` 保留设备原始数据。已有录包不会随驱动修改而变化。

当前默认通过 **UDP** 监听本机 `8001` 端口接收来自 `192.168.1.10` 的数据，对应惯导接网关 **CAN1**。
节点、raw/record 工具和 launch 均使用此默认配置；若切回 TCP 模式或更换端口，请指定 `transport`、`host`、`port`。
网络解帧格式仍为 GCAN-212 的 13 字节格式，其他型号的 CANNet 网关需确认格式兼容。
