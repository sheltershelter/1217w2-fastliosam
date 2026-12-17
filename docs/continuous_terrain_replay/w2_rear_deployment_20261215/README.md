# SCOUT MINI W2 车后历史复核部署记录

2026-12-15 已切换本机 W2 实车导航安装目录。切换前未检测到运行中的 W2 进程。没有启动实车导航、连接底盘或发送运动指令。按[实车环境脚本](../../../bags/w2_140126_env.bash)加载 W2 并使用 W2_ARGS，下次启动时使用新版。

## 实际改动

W2 的 532 个非缓存文件中仅以下两项变化。普通安装目录的 1,066 个非缓存文件校验一致。源代码的参数默认关闭，只在 W2 安装的试验配置中显式启用。以后若用源码 YAML 重建 W2，需要保留这两个参数。

| W2 相对路径 | 新 SHA-256 |
|---|---|
| grid_cost_map/lib/grid_cost_map/build_cost_map | 97cc311f58e6b7bdb0c2b700759cbd44daee823ab9d42477f0ec5f1124268c8a |
| common/share/common/config/scout_mini_continuous_trial.yaml | 0d1881af07e9183ae93e20a7fa0329c4081bb585a249dc59855dcdaacc205c1f |

- 新节点包含稀疏地面复核和 [NDT 启动期历史检查](../w2_startup_memory_20261214/README.md)。参数 `gate_startup_history` 已开启。保留地面历史 15 秒与硬障碍 2 秒保护。
- `enable_rear_history_review` 已开启。[车后复核](../../../src/planning/grid_cost_map/src/rear_history_review.cpp)仅针对单一相邻来源造成的历史否决，保留原有低代价静态先验。要求可靠输入、精确位姿、匹配的雷达安装位置、完整历史和穿透观测。连续 5 帧通过才能恢复，冲突时立即撤回。多来源、源格本身、近地回波、证据不完整时不采用此例外。没有把盲区整体设为可通行。
- 与[离线候选](../w2_blind_history_20261215/README.md)相比，实时版限制历史容量，检查来源和中心格是否连续，确认窗口内投影中心变化超过 3 cm 会重新计数。规划器、跟踪器、急停设置、三圆和四圆模型均未改动，原地对准每圆未知格上限仍为 20%。

## 检查结果

- [地图模块测试](ctest.txt)通过 6/6。12 月 11 日 16:08 包 1,441 帧开关对照占据图一致。主包另取 28 帧进行地面分类缺失测试，与上一轮同条件对照一致。
- 12 月 14 日 14:14:41 包 636 帧。安装后的节点与待部署节点在原始地形代价和膨胀占据图上逐格一致。关闭车后复核作为对照，开启后恢复 293 格次，其中左后 B 格 258 帧，其余右后 35 帧。全部落在离线候选的 306 格次内，原有已知代价和硬格未改变。只去掉 rslidar_link 静态外参后，新复核没有放行，输出与关闭复核时一致。见[复核结果](verified.json)。
- 160 条冻结路径中，78 条在经过 B 格时不再受该格的历史阻断，离线脚本为 81 条。下一处左后未知格仍在。待部署程序生成的地图另做 405 组局部规划对照，均为 190 组常规有解、215 组失败，路径几何未改变。不能据此确认实车已能完成掉头，也不能用高处射线判断盲区的地面及人员安全。

## 校验和回退

备份位于 [scout-continuous-w2-backup-pre-rear-20261215](/home/shelter/.cache/scout-continuous-w2-backup-pre-rear-20261215)。目录中的 old 保留原安装，swap 用于原子交换，verify-rear 保留本次安装验证数据。安装后可用以下命令核验。

```bash
python3 "$HOME/.cache/scout-continuous-w2-backup-pre-rear-20261215/install_w2.py" verify
```

如需回退，在车辆停稳且 W2 已停止后执行以下命令。工具会检查运行进程和两套文件清单，再恢复部署前版本。

```bash
python3 "$HOME/.cache/scout-continuous-w2-backup-pre-rear-20261215/install_w2.py" restore
```
