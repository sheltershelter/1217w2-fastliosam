# 第三包全局代价地图

看 [对齐后的全图](aligned/overview.png)、[不叠加轨迹](aligned/cost.png)、[局部放大](aligned/details.png) 和 [原始栅格范围](aligned/full.png)。最终栅格为 [processed_map.npz](aligned/processed_map.npz)。父目录同名图为未对齐对照，不能用于导航。

- 原包 field_20261217_123204 共 6687 帧雷达，IMU 32964 条。使用已有 field_20261217_123204_imu_repaired 建图结果，IMU 66855 条，GNSS 仍仅 3351 条。源目录为 ~/fastlio_dynamic/runs/map-20261217-124713-67yy6pc7 。读取原包轨迹时间范围内 6681 帧完整雷达扫描，5345 帧用于建图，1336 帧留出。
- 地图使用本包 FAST-LIO-SAM 最终关键帧坐标。对连续轨迹插值施加关键帧位置和旋转修正，超出两端的修正保持端值。未套用第一包的高程校正。96865 个共同低离散地面格与静态点云格内 P25 的绝对差中位数由 13.11 cm 降至 0.64 cm。这是同源一致性，不能代表绝对高程精度。
- 沿用第九轮参数，0.20 m 栅格，离线注入真实 global_planning，附加净空层为 -1，回读 /processed_map 与输入逐格一致。未运行全套实时导航。边界复核保留全部过滤后留出正负覆盖，未过滤留出正向覆盖比复核前少 1 格。
- 蓝线为 520 个关键帧按车辆外参换算的中心折线，全长 541.45 m。每 2 cm 检查一次，硬格 1.393%，未知 0%。最长连续硬格段 521.15～522.77 m，长 1.62 m。末关键帧中心为硬格。该指标不包含车身扫掠，不是通行率。
- 复现请进入 aligned 目录，依次运行 python3 align.py、python3 scan.py、bash run.bash、python3 plot.py、python3 review.py。需原包、本机 ROS 环境及原 FAST-LIO-SAM 结果。中间 near 缓存可由 scan.py 再生成。
