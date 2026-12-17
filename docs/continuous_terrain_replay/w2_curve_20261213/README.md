# SCOUT MINI 全局曲率软约束与局部低速绕障对照

**已部署**　2026-12-13 已更新 W2 试验安装，见[部署记录与回退](deployment.md)。下文保留部署前的验证记录。

**第二轮复审**　[低速起步与航向纠偏制动](startup.md)记录了首点限速和跟踪器制动修订。当前代码以此为准。

**复审更新**　[急弯控制与多周期复核](review.md)记录了后续修订。当前试验版需要配套构建 common、两个规划器和 tracking。下文保留首轮对照数据，末尾复现命令已更新。

2026-12-13 首轮，ROS 2 Humble，W2 隔离构建。只实现连续前进的方案一、二。没有增加停车旋转点、改变原地旋转检查、修改跟踪器或替换 W2 安装。没有启动底盘或控制器。

**实录结论**　16:08 的 15 个全局请求中，采用备选走廊后成功数从 5 增至 7，曲率软约束没有单独增加成功数。局部在相同实录输入下没有增加有效轨迹，低速绕障的收益只在部分合成场景得到验证。建议继续将低速候选作为试验项。

## 方案一

[全局搜索](../../../src/planning/global_planning/src/planners/TSHAstar.cpp)先按原始 0.50 m⁻¹ 约束搜索。若启用已有的走廊重试，优先尝试能满足原约束的其他走廊。所有额外尝试共用原来的 200 ms 重试预算。首次搜索和无法抢占的计算不受该预算的硬实时保证。

[QP 平滑](../../../src/planning/global_planning/src/smoothers/piecewise_jerk_smoother.cpp)在重试时增加带平方惩罚的有符号松弛量，权重与横向二阶导项相同。按地图分辨率转换单位后，约束线性曲率近似值与松弛量之差的绝对值不超过 0.50 m⁻¹，近似值本身仍不得超过 1.20 m⁻¹。输出折线独立复核三点曲率、栅格及插值净空。线性近似满足原约束、实际几何曲率只满足放宽上限的路径可作备选。保留端点、边界、连续性、障碍与未知格净空。1.20 与局部常规上限一致，不能保证局部一定能跟踪。

使用 12 月 11 日 16:08 录包提取的[静态地图和 15 个起终位姿](../../../src/planning/global_planning/test/field1608.yml.gz)，同一新二进制加载四组开关。全局节点使用隔离话题，无动态障碍反馈。另在每条输出线段上以 201 个点复核端点与地图距离。

| 组别 | 成功 | 第 10 个目标峰值曲率 m⁻¹ | 第 11、12 个目标 |
|---|---:|---:|---|
| W2 原配置 | 5/15 | 0.763 | 均失败 |
| 只启用软约束 | 5/15 | 0.763 | QP 出解，净空检查拒绝 |
| 只启用原有走廊重试 | 7/15 | 0.080 | 均通过 |
| 两者启用 | 7/15 | 0.080 | 均通过 |

第 11、12 个目标的备选路径最小栅格净空均为 0.721 m，峰值曲率分别为 0.445、0.449 m⁻¹。前 8 个请求在搜索前即被起点检查拒绝，距未知格约 0.283 m，要求 0.65 m。第 10 个目标原路径的几何曲率高于线性近似约束，初版只启用软约束曾丢失该目标，现已修复并复测。逐路径结果见 [global.json](global.json)。

## 方案二

[局部 Frenet](../../../src/planning/local_planning/src/terrain_trajectory.cpp)先尝试常规拼接与常规重算。两者均无解、非 INS 间断、当前线速度绝对值不大于 0.20 m/s 且角速度在上限内时，才从实测位置重新采样。普通候选上限为 1.2 m⁻¹ 和 4 m⁻²，低速试验上限为 2.0 m⁻¹ 和 8 m⁻²。参考线采样间隔缩至 0.05 m。先保留原 4 m 第一层，若有地图或最终复核拒绝且仍无解，再试 2.5 m 第一层。第二层终点仍取 8 m 或参考线末端。保留车体碰撞、Frenet 折叠、地形及速度检查，低速路径附加跟踪余量扫掠，不把低速前缀拼入常速轨迹。

按整条低速轨迹的峰值绝对曲率 K 和对实际弧长的峰值曲率导数 D 分配上限。按 ω = vκ，取 v ≤ min(0.20, W_MAX/K, √(0.15/D))，纵向加减速度幅值 ≤ 0.15/K，零分母作极小值保护。这样给 |aκ| 和 |v² dκ/ds| 各预留 0.15 rad/s²。若当前速度已经超过该路线限速就拒绝，未让控制器承担瞬时降速。保留原速度包络、地形限速和控制器约束。该估计限于采样参考轨迹，未验证实车滑移或瞬态角加速度。

### 局部实录

[独立帧对照](local.py)按局部地图采样时刻取 TF、此前最近的有效全局路径消息和不超过 100 ms 的里程计。空路径覆盖旧路径。调用[测试程序](../../../src/planning/local_planning/test/curve_replay.cpp)中的实际地图回调、局部截取、Frenet 求解、车身检查与速度包络。每帧清除上次轨迹与偏移选择，先关后开新分支。没有运行完整状态机、闭环跟踪、姿态校正或跨帧拼接，未注入单独的地形法向层。固定地图延迟 160 ms。此处的成功仅指该帧有局部候选，不能当作到达率。采用实录中已经发布的参考路径，未将新全局解注入历史车辆轨迹。

| 日期与起始时间 | 参与局部求解 | 原版成功 | 新版成功 | 原版失败帧改用全零代价图后有解 |
|---|---:|---:|---:|---:|
| 12 月 11 日 16:08 | 296 | 266 | 266 | 30/30 |
| 12 月 11 日 15:13 | 614 | 585 | 585 | 29/29 |
| 12 月 9 日 10:30 | 812 | 791 | 791 | 21/21 |
| 12 月 7 日 14:58，分片 0 | 463 | 320 | 320 | 0/143 |
| 12 月 7 日 15:21，分片 0 | 112 | 112 | 112 | 无失败帧 |
| 合计 | 2297 | 2074 | 2074 | 80/223 |

2950 帧配对后，排除 653 帧靠近起点且方向差超过 35° 的场景，未将需要起步转正的情况计入普通绕障。12 月 7 日另外两个分片单独读取时没有完整可配对输入。全零代价图只用于失败原因对照，主结果保留实录障碍。最初三段的 80 帧均受地图输入影响，不能据此判定障碍为误报。另 143 帧最近点均为终点，距终点约 0.198～0.232 m，原本就处在 Frenet 最小剩余长度 0.25 m 附近，未据此修改终点行为。

### 合成场景

| 独立场景 | 原版 | 新版 |
|---|---:|---:|
| 空旷场地，改变横向偏差和车头方向 | 174/189 | 189/189 |
| 10 m 直道横障、封路与速度对照 | 50/88 | 50/88 |
| 4～7 m 短距离绕过横障并回到中心 | 9/96 | 28/96 |

短距离组新增 19 条轨迹，峰值速度 0.1943 m/s、参考角速度 0.1918 rad/s、相邻采样点角加速度估计 0.1500 rad/s²。横向封路没有通过，0.4 m/s 组没有启用低速恢复。合成横障使用 0.30 m 栅格、中心线对称的 2、4、6 格宽硬障，平地模型。对照仅说明特定几何下新分支能工作，不足以证实实车绕障提升。

[局部统计和逐组排除原因](local.json) · [短距离横障数据](bypass.json) · [试验配置](../../../src/common/config/scout_mini_curvature_trial.yaml)

## 复现

工作区根目录执行。使用新的输出目录，避免复用历史中间输入。试验 YAML 叠加在已有 W2 配置之后，需与更新后的跟踪器配套。ROS 仅限本机域 197。全局、局部各 3 项 CTest 均通过，局部完整对照两次运行的非耗时统计一致。

```bash
set -e
source /opt/ros/humble/setup.bash
source install/setup.bash
source ~/.cache/scout-continuous-w2/install/local_setup.bash
w=$(mktemp -d /tmp/w2_curve.XXXXXXXX)
r=docs/continuous_terrain_replay/w2_curve_20261213
export ROS_LOCALHOST_ONLY=1 ROS_DOMAIN_ID=197 ROS_LOG_DIR="$w/roslog" PYTHONDONTWRITEBYTECODE=1
cmake -S src/common -B "$w/build/common" -DCMAKE_BUILD_TYPE=Release -DCMAKE_INSTALL_PREFIX="$w/install/common"
cmake --build "$w/build/common" -j3
cmake --install "$w/build/common"
source "$w/install/common/share/common/local_setup.bash"
export CMAKE_PREFIX_PATH="$w/install/common:$CMAKE_PREFIX_PATH"
for src in src/planning/global_planning src/planning/local_planning src/control/tracking; do
    pkg=$(basename "$src")
    cmake -S "$src" -B "$w/build/$pkg" -DCMAKE_BUILD_TYPE=Release -DBUILD_TESTING=ON -DCMAKE_INSTALL_PREFIX="$w/install/$pkg"
    cmake --build "$w/build/$pkg" -j4
    cmake --install "$w/build/$pkg"
    ctest --test-dir "$w/build/$pkg" --output-on-failure
done
cmake --build "$w/build/local_planning" --target curve_replay -j4
bash "$r/global.sh" "$w"
python3 "$r/audit.py" "$w"
python3 "$r/local.py" "$w" /home/shelter/bags_tmp/*1608/*db3 /home/shelter/data/bags/w2_p1*1513/*db3 /home/shelter/data/bags/stage4_w2_flat_20261209_1030/*db3 /home/shelter/data/bags/navigation_20261207*/*[01].db3
python3 "$r/short_bypass.py" "$w"
CURVE_CYCLES=1 "$w/build/local_planning/curve_replay" --ros-args \
  --params-file src/common/config/scout_mini_continuous_trial.yaml \
  --params-file src/common/config/scout_mini_curvature_trial.yaml \
  -p use_sim_time:=true -r /local_planning/curve_profiled_path:=/offline_cycles/profile
bash "$r/feedback.sh" "$w"
CURVE_DEADBAND=0.03 bash "$r/feedback.sh" "$w"
CURVE_DEADBAND=0.05 bash "$r/feedback.sh" "$w"
CURVE_REFIT=1 CURVE_DEADBAND=0.05 bash "$r/feedback.sh" "$w"
```
