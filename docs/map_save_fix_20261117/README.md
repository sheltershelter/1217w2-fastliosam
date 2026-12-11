# 2026-11-17 在线建图保存错误修复

## 结论与证据

今天在线建图保存的是**保存时的一帧原始 Fairy 扫描**，并非 LeGO-LOAM 沿途累计的地图。
这是已确认的保存链路错误；这些证据不足以评判当时 LeGO-LOAM 内部拼接质量。

| 文件 | WIDTH × HEIGHT | POINTS | 有限 XYZ 点数 |
|---|---:|---:|---:|
| `src/map/2026-11-17_10-43-36/2026-11-17_10-44-28.pcd` | 48 × 1440 | 69120 | 61508 |
| `src/map/2026-11-17_10-57-28/2026-11-17_10-58-29.pcd` | 48 × 1440 | 69120 | 61792 |

两份文件保留了原始雷达单帧的组织结构。原始实际启动参数也证明保存节点订阅错误：

- [第二轮保存节点实际参数](evidence/before_map_saver_params.yaml)：来自 `/tmp/launch_params_rl7nlhnp`，生成于 2026-11-17 10:58:29。
- [雷达投影节点实际参数](evidence/before_image_projection_params.yaml)。
- [修复前完整启动文件展开结果](evidence/launch_before.json)：两节点均使用 `/rslidar_points_fairy`。
- [PCD 统计](evidence/pcd_stats.json)。
- [地图加载日志](evidence/map_loader.log)：11:05:16 导航加载的正是第二轮错误 PCD。

截图打开 `common/rviz/control.rviz`，其中 `PCD_points_map` 默认关闭，启用的
`GlobalOccupancyGridMap` 订阅 `/grid_cost_map/global_occupancy_grid_map`。
因此看到的是错误 PCD 转换后的栅格代价图；改变 RViz 角度或栅格分辨率不能补回沿途地图。

## 根因与改动

`running/slam.launch.py` 先 include `lego_loam/run.launch.py`，它声明
`point_cloud_topic=/rslidar_points_fairy`。ROS 2 launch 在这里共享启动配置；随后
include `map_saver/map_saver.launch.py` 时，同名参数已有值，因此保存 launch 声明的
`/laser_cloud_surround` 默认值不会覆盖已有原始点云话题。

保存节点只缓存最近一条输入消息，调用保存服务时对该消息做 TF 变换再写 PCD，
不会自行累积扫描。因此它一直收到原始雷达单帧时，最终只保存一帧。

修复：

1. `src/running/launch/slam.launch.py`：在单独 `GroupAction` 作用域中启动保存节点，
   显式传入 `point_cloud_topic=/laser_cloud_surround`，避免继承雷达输入或修改外围同名参数。
2. `src/slam/map_saver/src/map_saver.cpp`：直接运行节点时的默认输入也改为
   `/laser_cloud_surround`；启动日志打印实际订阅话题、目标坐标系和保存模式。

不修改原始两份 PCD 和 GNSS 配置。它们不能作为完整路线的建图结果继续使用。

## 验证

`colcon build --packages-select running map_saver --event-handlers console_direct+`
成功，2 个包完成。

完整启动展开检查拦截所有 `Node.execute` 和 `ExecuteProcess.execute`，只解析实际安装的
启动文件，不启动硬件、RViz 或其他进程：

```bash
source /opt/ros/humble/setup.bash
source /home/shelter/ros2_ws/install/setup.bash
cd /home/shelter/ros2_ws
python3 docs/map_save_fix_20261117/check_launch.py \
  --output docs/map_save_fix_20261117/evidence/launch_after.json
```

[修复后结果](evidence/launch_after.json)：投影输入保持 `/rslidar_points_fairy`，保存输入为
`/laser_cloud_surround`，自定义 `map_dir` 和手动保存模式保持有效。

隔离运行测试只启动安装后的 `map_saver` 和合成点云测试节点，使用 ROS domain 94、
localhost，不连接硬件：

```bash
ROS_DOMAIN_ID=94 ROS_LOCALHOST_ONLY=1 \
  python3 docs/map_save_fix_20261117/check_saver.py
```

[结果](evidence/saver_runtime_result.json)：原始话题订阅数 0、地图话题订阅数 1；只发原始扫描时
保存服务拒绝且无 PCD；发送 5 个合成地图点后保存成功，读回 PCD 坐标逐点匹配，节点正常退出。
[运行日志](evidence/saver_runtime.log)、[测试 PCD](evidence/synthetic_saved_map.pcd)。

这验证了启动参数和保存链路，没有替代新的实车拼图质量验证。

## 重新采集

截至本次排查，在本机 `/home/shelter`、`/media/shelter`、`/mnt` 可检索文件中，
只发现 11 月 13 日及 11 月 16 日的旧 ROS bag，没有找到今天完整采集的 bag。
单帧 PCD 无法还原没有保存下来的沿途点云；需要重新采集，或提供存放在其他位置的今日 bag。

使用新的输出目录，并在开始移动前确认：

```bash
ros2 param get /imageProjection point_cloud_topic
# /rslidar_points_fairy
ros2 param get /map_saver point_cloud_topic
# /laser_cloud_surround
```

建图 RViz 查看 `SLAM filtered map`（`/laser_cloud_surround`）。完成路线后停车等待至少一轮
地图发布，再调用 `/map_saver/save`；成功后退出。建议同步保留原始雷达和惯导 bag，完整步骤见
[建图操作说明](/home/shelter/ros2_ws/docs/建图完整操作_IMU默认开启_2026-11-16.md)。
