# SCOUT MINI · W2 Lattice 改动纪要

**日期：2026-12-11（北京时间）** · **范围：W2 独立试验版，不含旧二值障碍方案。**

本纪要区分 **已编入 W2**、**有独立候选配置但未启用**、**仅离线诊断**。单测和开环录包回放不代表车端闭环验收。

## 1. 今日版本总览

| 改动 | 截至今日状态 |
|---|---|
| v2 假未知格、v3 滑移转向和输入时序、v4 侧后软限速 | 12 月 10 日验证，12 月 11 日同步并编入 W2 |
| P1 两层 Frenet 五次多项式 Lattice | 已编入、默认开启；旧 W2 生成器保留作 A/B 基线 |
| 全局动态障碍重规划衔接、局部碰撞查询优化 | 已编入；未把收到的任意空路径解释为可继续行驶 |
| 速度释放鲜度修复、起步大航向差原地转正、滞回和 NDT 回退时限调整 | 已编入、默认开启；原地转正实车尚未授权成功 |
| 小车尺码与局部膨胀匹配 | **独立软靶标定配置**，未替换 W2 默认几何 |
| 按实际角度计算车身扫掠、按历史地面证据补证 | **仅离线候选**；未接入规划或控制节点 |
| 全局起点未知格、返程 QP 无解及 11.26 PCD 覆盖 | **仅诊断**；未放宽全局净空或改地图 |

运行配置以 [W2 安装副本](file:///home/shelter/.cache/scout-continuous-w2/install/common/share/common/config/scout_mini_continuous_trial.yaml) 为准，与 [源码配置](file:///home/shelter/ros2_ws/src/common/config/scout_mini_continuous_trial.yaml) 一致。常规 `install/`、原有地图及两份旧导航配置共 **1,176 个文件**的 SHA-256 均未改变。W2 实装不代表修改了雷达固件、底盘固件或 NDT 算法。

## 2. 已编入 W2 的改动

### 2.1 v2–v4：沿用今天上午实装的基线

- **v2 假未知格**：修正全局先验取样、历史地面补证及局部未知格判定。历史证据按世界坐标重投影，保留非地面否决，不把无观测的区域直接当作空地。试验配置仍用 `15 s` 地面历史窗口、`0.50 s` 当前扫描鲜度门槛、`2 s` 历史硬格窗口；前两者不是同一个时钟。局部地形速度使用 `0.25` 未知比例阈值，未知区候选限速 `0.30 m/s`。见 [全局先验](file:///home/shelter/ros2_ws/src/planning/grid_cost_map/src/build_cost_map_core.cpp#L503-L580)、[历史补证](file:///home/shelter/ros2_ws/src/planning/grid_cost_map/src/temporal_ground_prior.cpp)、[W2 参数](file:///home/shelter/ros2_ws/src/common/config/scout_mini_continuous_trial.yaml#L13-L39)。
- **v3 滑移转向与时序**：跟踪端将小角速度死区与滑移补偿纳入整形，配置为 `angular_deadband_radps=0.03`、`skid_steer_angular_gain=1.6`；轻转向阈值 `0.22 rad/s`、转向线速度限制 `0.25 m/s`。地形反应预瞄 `0.42 s`，运行时另外考虑地图时龄；不是通过提高 NDT 刷新频率实现。保留已验证的归中权重 `0.9`。见 [试验配置](file:///home/shelter/ros2_ws/src/common/config/scout_mini_continuous_trial.yaml#L205-L225)、[跟踪参数](file:///home/shelter/ros2_ws/src/common/config/scout_mini_continuous_trial.yaml#L256-L279)。
- **v4 侧后软限速**：侧后会车软限速走廊从近似半宽 `1.20 m`、后界 `-0.625 m` 收到半宽 `0.60 m`、后界 `-0.42 m`；缩的是软限速触发范围，不是前向急停扫掠或硬碰撞检查。见 [v4 实装回放](file:///home/shelter/ros2_ws/docs/continuous_terrain_replay/w2_deployed_v4_20261211/smoke_replay.json)。

### 2.2 P1：替换局部轨迹生成器

- 原 W2 生成流程为平行偏移、曲线拟合再用 Pure Pursuit 滚动。P1 改为**参考线三次样条 + Frenet 五次多项式边 + 两层搜索**；通常在前方 **4 m、8 m** 布层，近中心横向以 **0.20 m** 加密，远端非均匀采样。
- 起点从实车或拼接状态换算横向位置、一阶和二阶导数，使相邻边界匹配；允许在两层选择不同横向偏移，为绕障后回中提供路径几何。第二层无可行边时，不把只检查过第一层的半条轨迹当成可通行结果。
- 复用现有连续地形碰撞查询、坡度与代价评分、轨迹拼接和速度剖面；没有把局部规划换成 TSHAstar，也没有新增局部 OSQP 精修。`use_frenet_lattice=false` 可在 W2 内切回原生成器做对照，和切回旧二值方案是两个操作。
- 第一轮回放发现短距离终点附近断轨和极低速跟踪问题。已修正**终点附近不强迫短距离回中、避免共点导致起步速度剖面过低、清理过短的拼接段**，随后重跑同源平地包。

入口：[Frenet 实现](file:///home/shelter/ros2_ws/src/planning/local_planning/src/frenet_lattice.cpp) · [几何测试](file:///home/shelter/ros2_ws/src/planning/local_planning/test/frenet_lattice.cpp) · [布层与采样参数](file:///home/shelter/ros2_ws/src/common/config/scout_mini_continuous_trial.yaml#L194-L205)。

### 2.3 全局重规划衔接和局部算力清理

- 已在历史平地包定位到 **24.950–25.309 s** 的约 **0.36 s** 全局空路径窗口。修复放在**全局路径发布端**：动态障碍重规划时，只有同任务旧局部轨迹、轮速、地图和定位有效，且当前地图复核整段停车走廊无硬障碍、未知格和越界时，才短时保留旧路线。保留时发布 **`0.65 m/s` 上限**，其它更严格的限速仍生效。
- 无法证明停车走廊安全时，先撤销路线停车，达到最短重试间隔后尽快重算；真正的空路径仍然表示撤销。该逻辑不是在新目标到来后盲目沿用旧目标。
- 前向硬障碍查询由线性扫障碍列表变成基于局部栅格范围的索引查询；去掉主循环重复 `LatticeFlag()`。索引曾与原查询做 **2,000 次**对照，碰撞判定一致。默认硬碰撞包络与膨胀参数未随此改动收小。
- 已有单测覆盖保留、撤销与立即重算的分支；**P1 平地 A/B 使用包里原有全局路径，不能拿那个空窗统计证明新版全局节点已在实车消除空窗**。

入口：[重规划策略](file:///home/shelter/ros2_ws/src/planning/global_planning/include/global_planning/replan_hold_policy.hpp) · [停车走廊复核与发布](file:///home/shelter/ros2_ws/src/planning/global_planning/src/live_obstacle_replan.cpp#L220-L301) · [占据查询](file:///home/shelter/ros2_ws/src/planning/local_planning/include/lattice_planner/scout_hardware.hpp) · [局部主循环](file:///home/shelter/ros2_ws/src/planning/local_planning/src/main_lattice.cpp#L24-L63)。

### 2.4 15:13 实车包后的三项修复

| 实车问题 | 实装处理 |
|---|---|
| 地图时间戳到达时龄 P95 约 `0.314 s`，旧 `0.25 s` 门槛拦住障碍限速的正常释放 | 新增 `obstacle_speed_release_map_age_sec=0.50 s`，只放宽地图采样时龄；最近一条消息的接收时龄仍不得超过 `0.25 s`，原释放确认逻辑保留，不改障碍降速和急停。 |
| 大航向差时 Frenet 起不了步 | 新增 `START_ALIGNMENT=3`。仅新任务起步时，航向差 `>35°`、车速 `≤0.03 m/s`、进入时实测角速度 `≤0.05 rad/s`、轮速及定位/地图等输入有效，且 **半径 `0.905 m` 整圆**内无未知、越界或 `>50` 的格子时才授权。跟踪强制 `v=0`，`|ω|≤0.18 rad/s`；`≤15°` 转入收敛等待，稳定至少 `200 ms` 后重规划。授权撤回、输入失效、扫掠不再安全、超过 `32 s` 或转轴中心漂移超过 `0.10 m` 时不能继续转。 |
| 偏移档来回切换；NDT 偶有比旧门槛更长的更新间隔 | `terrain_switch_hysteresis: 0.08 → 0.12`；`fallback_ndt_timeout_sec: 0.55 → 0.65`。这是通用回退时限调整；**原地转正仍单独要求 NDT 和地图时龄 `≤0.35 s`**，不能混用。 |

入口：[限速释放检查](file:///home/shelter/ros2_ws/src/control/tracking/src/sub_path_follow.cpp#L155-L223) · [转正授权](file:///home/shelter/ros2_ws/src/planning/local_planning/src/start_turn.cpp#L226-L318) · [控制转正与撤销](file:///home/shelter/ros2_ws/src/control/tracking/src/core_path_follow.cpp#L143-L199) · [模式接口](file:///home/shelter/ros2_ws/src/common/msg/NavigationFallback.msg)。

## 3. 回归与实车结果

### 3.1 软件与录包回归

- 最终 W2 编译成功，**8/8 CTest** 通过：`skid_steer_shaper`、`front_obstacle_layer`、`local_terrain_geometry`、`test_distance_map`、`test_replan_hold_policy`、`frenet_lattice`、`terrain_slope`、`scout_hardware`。
- **同源 P1 A/B**：用 `stage4_w2_flat_20261209_1030` 平地包，P1 修正后通过 **9/9** 开环回放门槛。轨迹起点跨帧曲率跳变 P95 从 `0.0692` 降到 `0.0402 m⁻¹`，最大从 `4.9513` 降到 `0.1173 m⁻¹`；1–4 m 预瞄段偏离中位从 `0.0861` 降到 `0.0335 m`。局部规划计算 P50 从 `3.02` 降到 `1.43 ms`，**P95 从 `7.19` 升到 `11.27 ms`**。两组各有 **1,090** 个跟踪帧；剔除录包全局重规划窗口后，空轨迹均为 **2 帧**。[旧生成器](file:///home/shelter/ros2_ws/docs/continuous_terrain_replay/w2_p1_frenet_20261211/baseline_replay.json) · [Frenet 回放](file:///home/shelter/ros2_ws/docs/continuous_terrain_replay/w2_p1_frenet_20261211/smoke_replay.json)
- **速度释放 A/B**：在 `w2_p1_20261211_1513` 上，`0.25 → 0.50 s` 后，指令 `v>0.40 m/s` 的帧数 **590 → 652**，有效上限落在 `0.40 m/s` 的帧数 **142 → 74**，速度指令 P50 **0.4422 → 0.4609 m/s**。这是指令回放，不是实车速度提升的证明。[速度释放结果](file:///home/shelter/ros2_ws/docs/continuous_terrain_replay/w2_alignment_20261211/release_replay.json)
- **起步转正夹具 3/3**：[空旷 60°](file:///home/shelter/ros2_ws/docs/continuous_terrain_replay/w2_alignment_20261211/clear_60.json)进入模式 3，`v=0`、`|ω|≤0.18 rad/s`；[173° 途中撤销](file:///home/shelter/ros2_ws/docs/continuous_terrain_replay/w2_alignment_20261211/clear_173_revoke.json)制动并归零；[后方阻挡](file:///home/shelter/ros2_ws/docs/continuous_terrain_replay/w2_alignment_20261211/blocked_rear.json)不授权转向。

### 3.2 16:08 实车包：分清全局无路与局部未授权

源数据：[16:08 实车包](file:///home/shelter/bags_tmp/w2_align_20261211_1608) · [11.26 PCD](file:///home/shelter/ros2_ws/src/map/2026-11-26_134714_online/2026-11-26_13-47-14.pcd)。

1. **前 8 次起点被拒**：车一直在约 `(17.04, -31.71)`；全局起点格自身代价 `6`，但最近未知格约 `0.28 m`，不足 `0.65 m` 净空。该检查范围 37 格有 30 格有 PCD 点、7 格没有；7 格附近有足够邻格，但邻格最低点跨度 `0.33–0.40 m`，超过 `0.18 m` 补洞上限。旧版预处理默认地面体素为 `0.60 m`，日志未证实那次实际体素；当前地面预处理 `0.22 m` 和 PCD 全局输出 `0.20 m` 是两个参数。只凭成品 PCD 无法归因于某个旧体素值。[栅格复算](file:///home/shelter/.agy-lab-cli/gemini/agy-lab-cli/brain/4dd60e1b-490e-462b-9d52-d6c2e0866fbe/scratch/pcd_1126_coverage.txt#L13-L52)
2. **另 2 次返程目标无全局路径**：起终点合法，A* 和 DP 通过，最终 QP 的候选走廊与 `0.50 m⁻¹` 曲率上限不兼容。离线改起步朝向，第 11 个目标恢复 40 点路径，第 12 个仍失败；换成八邻域两次都没恢复。拟议方向是重试不同走廊，不是无条件调大曲率上限。该功能未实现。[离线复现与对照](file:///home/shelter/.agy-lab-cli/gemini/agy-lab-cli/brain/4dd60e1b-490e-462b-9d52-d6c2e0866fbe/scratch/global_1608_replay.txt)
3. **77° 与 158° 两次掉头有全局路径，但没有局部授权**：包里两段均未发布 `START_ALIGNMENT=3`，`/cmd_vel` 始终为零。不能据此判断底盘能否响应 `0.18 rad/s`。[时序分析](file:///home/shelter/.agy-lab-cli/gemini/agy-lab-cli/brain/4dd60e1b-490e-462b-9d52-d6c2e0866fbe/scratch/u_turn_1608.txt#L107-L118)

## 4. 候选方案与未完成的验收

### 4.1 车身尺码候选配置 · 未启用

已单独保存 [footprint 候选](file:///home/shelter/ros2_ws/src/common/config/scout_mini_continuous_trial_footprint_candidate.yaml)：局部膨胀 `0.30 → 0.00 m`，三圆半径 `0.30 → 0.34 m`、前后圆中心间距设为 `0.18 m`（相对中圆），停车半径 `1.00 → 0.50 m`。**它是单独的早期标定快照，不是最新版 W2 默认配置**；没有自动带入下午的限速与起步转正改动。默认局部栅格仍 `0.30 m`、局部膨胀 `0.30 m`、前后圆偏移 `+0.325 / -0.12 m`、圆半径 `0.30 m`。候选须分项做无人软靶和制动标定，不能按名义车身尺寸直接替换。

### 4.2 车身实际旋转扫掠 · 仅离线

用名义外廓 `0.696 × 0.580 m`、假设车体中心为转轴，按录包角度计算矩形扫掠。每侧加 `5 cm` 时，检查格从 **44 → 16**；77° 段 41 帧中，扫掠内/外未知格中位 **2/6**；158° 段 68 帧每帧 **2/3**。两段一直扫到相同的左前方格 `(0.45, 0.15)` 和 `(0.45, 0.45) m`。历史地面补证筛查取 `15–30 s` 都未放行，因为重叠的历史栅格有非地面否决。在第一张掉头地图对应的回波对照中，`5 cm` 与 `10 cm` 的余量会改变部分回波是否落入几何扫掠区；不能由回放反推实车应该选 `5 cm`。

**障碍注入 109/109 帧通过几何回归**：扫掠内的硬障碍和无补证未知格均拒绝；仅在旧整圆内但位于候选扫掠外的障碍，不触发该项几何检查。这里没有验证候选算法接入实时节点后的授权/制动链路。雷达约 **2.5 m** 的近场盲区是本轮的硬件约束，低速或延长历史窗口都不能证明盲区内此刻没有新障碍。

[扫掠图](file:///home/shelter/ros2_ws/docs/continuous_terrain_replay/w2_alignment_20261211/turn_sweep/turn_sweep_comparison.png) · [逐帧数据](file:///home/shelter/ros2_ws/docs/continuous_terrain_replay/w2_alignment_20261211/turn_sweep/turn_sweep_comparison.json) · [可复现脚本](file:///home/shelter/ros2_ws/docs/continuous_terrain_replay/w2_alignment_20261211/compare_turn_sweeps.py)。

### 4.3 下次优先验证

1. 在受控空旷场地标定实际旋转中心、转动滑移、停车后的角度超调和外伸部件；先实测余量，再决定是否接入候选扫掠算法。
2. 补扫 11.26 起步区，验证 `0.65 m` 检查范围内的未知格，而非只比较 PCD 总点数；若有原始包，再控制其它条件做 `0.60 / 0.22 m` 预处理的同源 A/B。
3. 对全局返程目标验证多候选走廊及实车动态重规划空窗。未拿到新的闭环证据前，不把 QP 不可行、局部转正未授权或真实底盘死区混为同一问题。

## 5. 录包和回退索引

- 完整录包脚本：[record_w2.sh](file:///home/shelter/bags_tmp/record_w2.sh)。15:59 包只有 6 个话题，16:04 包也不完整；本纪要的晚间导航诊断以 [16:08 完整包](file:///home/shelter/bags_tmp/w2_align_20261211_1608)为准。
- W2 分阶段备份：[v2–v4 之前](file:///home/shelter/.cache/scout-continuous-w2-backup-20261211/) · [P1 之前](file:///home/shelter/.cache/scout-continuous-w2-backup-pre-p1-20261211/) · [重规划/尺码候选之前](file:///home/shelter/.cache/scout-continuous-w2-backup-pre-p2fit-20261211/) · [起步转正与限速释放之前](file:///home/shelter/.cache/scout-continuous-w2-backup-pre-align-20261211/)。旧方案可从未加载 W2 的新终端使用原安装和原配置，无需把 W2 覆盖回常规安装。
