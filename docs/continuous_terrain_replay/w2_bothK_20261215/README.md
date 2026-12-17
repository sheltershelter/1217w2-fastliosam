# SCOUT MINI W2 局部规划 bothK 部署记录

2026-12-15 已将带维护注释的 bothK 合入[局部规划源码](../../../src/planning/local_planning/src/terrain_trajectory.cpp#L606)，用 Release 构建并切换本机 W2 安装。下次按原 [W2 环境脚本](../../../bags/w2_140126_env.bash)启动时生效。未启动底盘或实车导航。

## 变更范围

- 快速层缓存法向量图层，去掉近似车速和通行时间。终选沿用完整速度剖面，取消 Frenet 档位差评分。保留两层的方向坡度、曲率平方和曲率变化能量，以及终选的几何一致性和 12% 切换迟滞。terrain_switch_weight 继续声明和校验，仅旧生成器用它打分。
- 与切换前相比，W2 的 532 个非缓存文件中只有 local_planning/lib/local_planning/local_planning 变化。原 SHA-256 为 03d67333ca82861351314c5789377a016dffe39d23a3ddf714fe9e8cec8b707f，新 SHA-256 为 57380b56180a0594badd8f06fbcdf0db8fac32f3acf0e756228edc049b606dbd。
- 普通 install 的 1,066 个非缓存文件哈希一致。W2 专用 YAML 和地图程序保持[车后历史复核部署](../w2_rear_deployment_20261215/README.md)版本，保留 gate_startup_history、enable_rear_history_review。以后重建时注意源码 YAML 未包含这两个安装版开关。

## 验证

- [基础测试](ctest.txt) 3/3 通过。[慢弯多周期测试](cycles.log)通过。
- 将本次正式构建的规划器目标文件与离线驱动链接，替换 main 入口，使用 W2 安装版参数。与审查版 bothK 比对 [3,099 条主输入、72 组坡面、270 帧重规划](verification.txt)，所有非耗时字段一致，包括路径和速度摘要。地图来自历史录包及合成用例，没有重生成新版历史地图。
- 切换后用安装版局部规划器及跟踪器完成三次[本机隔离联测](../w2_curve_20261213/installed_chain.py)，见[第一轮](chain_1.json)、[第二轮](chain_2.json)、[第三轮](chain_3.json)。域 196，独立话题，合成静止反馈。每轮产生 14–15 条非空慢弯轨迹，峰值指令 0.19429 m/s。注入车前硬障后轨迹清空、许可撤销，末 6 个周期速度为零且制动。未验证实际绕行、车辆净空和物理制动距离。

## 校验与回退

[备份目录](/home/shelter/.cache/scout-continuous-w2-backup-pre-bothK-20261215)保存旧安装、前后源码、补丁及校验清单。以下命令只校验。

```bash
python3 ~/.cache/scout-continuous-w2-backup-pre-bothK-20261215/install_w2.py verify
```

如需回退，在车辆停稳且 W2 节点已退出后执行下方命令。脚本会检查进程与目录清单，恢复切换前的 W2 安装，工作区源码保持不变。

```bash
python3 ~/.cache/scout-continuous-w2-backup-pre-bothK-20261215/install_w2.py restore
```
