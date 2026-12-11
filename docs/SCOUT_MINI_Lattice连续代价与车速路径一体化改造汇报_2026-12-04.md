# SCOUT MINI Lattice 连续代价与车速—路径一体化改造方案汇报

> **文档日期**：2026-12-04  
> **适用用途**：技术汇报与 PPT 制作母稿（按推荐 PPT 页序编排，每页含核心结论、结构化内容、公式/对照表、图表建议与口播要点）  
> **数据与代码基线**：ROS 2 Humble 工作区 `/home/shelter/ros2_ws`，整合 2026-12-01 技术调研、12-02 初版闭环对照、12-03 Stage 1–3 隔离改造及 **12-03 复审修复后最新离线验证**（[SCOUT_MINI_连续地形复审离线验证_20261203.json](file:///home/shelter/ros2_ws/docs/continuous_terrain_replay/SCOUT_MINI_%E8%BF%9E%E7%BB%AD%E5%9C%B0%E5%BD%A2%E5%A4%8D%E5%AE%A1%E7%A6%BB%E7%BA%BF%E9%AA%8C%E8%AF%81_20261203.json)）。  
> **验证边界声明**：全部改动仅构建于隔离目录，未覆盖车端常规安装，尚未上电启动 SCOUT MINI 实车。

---

## PPT 结构总览（建议 10 页，汇报时长 8–12 分钟）

| 页码 | 页面主题 | 核心表达目标 | 建议配图/视觉元素 |
| :---: | :--- | :--- | :--- |
| **P1** | 封面与核心结论 | 一句话定义方案 + 三大阶段性结论 | 标题卡 + 3 个核心指标 KPI 卡片 |
| **P2** | 背景痛点与路线选型 | 为什么抛弃二值解耦 + 为何优先 Lattice 而非 MPPI | 旧/新行为对比示意 + 3 路线对照表 |
| **P3** | 端到端系统架构与隔离改造全景 | 全链路改动地图与零侵入隔离机制 | 端到端 Mermaid 数据流架构图 |
| **P4** | 上游基础：0–100 连续代价图与近场盲区治理 | 代价分层契约 + 细体素/粗 NDT 分流 + 时序补证 | 四段式色阶表 + 点云双流示意图 |
| **P5** | Lattice 改造一：等弧长采样与弯道进度判据 | 解决低速前瞻缩水与急弯外侧误拒 | 固定步数 vs 等弧长对比 + 弯道弧长修正图 |
| **P6** | Lattice 改造二：三圆足印风险与车速预瞄 | 讲透 Top-20% 尾部风险、延迟前移与加减速扫描 | 三圆足印示意图 + 速度包络曲线图 |
| **P7** | Lattice 改造三：多目标选路与 Tracking 闭环保护 | 讲透绕行/降速权衡与控车侧防闪现/断流保护 | 综合打分公式卡 + 规划-控制时序保护链 |
| **P8** | 离线验证一：兼容性、合成闭环与专项回归 | 用硬数据证明“兼容不退化、闭环更强、安全无漏洞” | S1–S4 对比柱状图 + 弯道闪现修复前后对照 |
| **P9** | 离线验证二：实录录包回放与失败归因 | 展示近场未知/低速帧阶梯收益 + 客观拆解失败帧 | 14:20 / 14:11 阶梯下降折线/柱状图 |
| **P10** | 参数清单、当前卡点与 Stage 4/5 路线图 | 透明交代定位覆盖卡点与实车标定/验收计划 | 参数速查表 + 阶段甘特/里程碑流程图 |

---

## P1：封面与核心结论（Executive Summary）

> **PPT 主标题**：SCOUT MINI 连续代价与“车速—路径”一体化 Lattice 改造方案  
> **副标题**：从二值避障到 0–100 连续地形感知、车速预瞄与控制闭环保护

### 核心结论（放首页 3 张指标卡片）
1. **架构升级**：建立 `0 / 1–98 / 99–100 / -1` 统一连续代价契约，将局部 Lattice 从“二值贪心选路”升级为**等弧长采样 + 足印尾部风险评估 + 延迟补偿速度预瞄 + 多目标选路**，并通过 `SpeedLimitedPath` 与 Tracking 形成闭环保护。
2. **离线验证收益**：旧链路 4 场景 **2,219 帧**逐帧一致；新 Lattice 在 S1–S4 合成闭环全部通关（耗时较 MPPI 缩短 **20%–48%**，规划 P95 约 **3.3 ms**）；两份实录包在可靠输入 + 细体素 + 复审版补证下，近场未知中位数由 **~80%** 降至 **21.8% / 15.7%**，传输丢帧降至 **0**。
3. **当前边界与卡点**：全部验证在隔离离线环境完成，实车未启动；实录精确位姿配对率为 **87.5% / 84.4%**（未达 **95%** 验收线），时序回波补证保持默认关闭，待完成定位覆盖收口与 Stage 4/5 实车标定验收。

> **口播要点**：今天重点汇报我们围绕非结构化地面推进的 Lattice 一体化改造方案——核心是把原来的“只管能不能走”，升级成“基于 0–100 连续代价同时决定走哪边、开多快”，同时保证对现有稳定链路完全隔离、零侵入。

---

## P2：背景痛点与技术路线选型

> **核心结论句**：旧版“二值障碍图 + 路径/车速解耦”在非结构化地面必然导致误停或硬闯；同场景对比下，改进型时空 Lattice 兼具最优效率、最低算力与最低落地风险。

### 1. 旧链路三大本质痛点
1. **二值截断丢失决策空间**：旧局部规划器将 `0–50` 一律视为无代价自由区、`>50` 视为不可通行障碍，失去**“旁路平整则绕行、整路颠簸则减速直穿”**的权衡能力。
2. **几何路径与车速解耦**：旧接口仅输出纯几何 `nav_msgs/Path`，下游跟踪器缺乏前方地形风险先验，只能在冲上颠簸区后被动减速。
3. **未知区域与动力学约束失真**：局部未知格（`NaN`）若被抹成 `0` 会掩盖盲区坑洞，若直接当障碍又会因近场稀疏点云频繁卡死；且高差曲线在旧版存在反转与均值滤波抹平尖刺的风险。

### 2. 三类一体化路线综合对比（基于 12-01 调研与 12-02 闭环实测）

| 评估维度 | 改进型时空 Lattice（**本次主力**） | Nav2 MPPI（**隔离对照**） | TEB / 时空走廊 QP |
| :--- | :--- | :--- | :--- |
| **核心原理** | 多横向偏移等弧长采样 + 动力学速度剖面 + 耦合打分 | 控制空间高斯扰动 Rollouts + 多 Critic Softmax 加权 | 稀疏图/凸走廊梯度优化 $(x,y,\theta,\Delta t)$ |
| **噪声栅格适应性** | **中–强**（不依赖代价可微，足印尾部抗噪） | **强**（天然免疫非凸不可微代价场） | 弱–中（易在噪声地形陷入局部极小或震荡） |
| **S1–S4 合成闭环耗时** | **13.8 / 17.4 / 24.0 / 29.4 s**（全通关） | 23.5 / 21.7 / 29.3 / 56.5 s（全通关，较慢 20%–48%） | 未搭建（前端走廊 + 求解器改造成本高） |
| **实测计算开销** | **P95 ≈ 2.8–3.4 ms**（延迟场景 4.2–9.3 ms） | 20 Hz 端到端 P95 ≈ 12.9 ms | 高 |
| **工程复用与风险** | **直接复用现有 C++ 链路，参数开关隔离** | 需引入完整 Nav2 Costmap2D + Controller 栈 | 改动面最大 |

> **PPT 制图建议**：左侧放“旧链路 vs 新链路”在 S1（可绕行软高代价带）与 S2（必经高代价带）上的行为对比示意图；右侧放精简版对比表，突出 **Lattice 全部通关且比 MPPI 快 20%–48%**。

---

## P3：系统总体架构与改动全景（隔离设计）

> **核心结论句**：全链路打通“点云预处理 → 连续代价建图 → 全局软代价搜索 → Lattice 车速-路径联合规划 → Tracking 闭环保护”，所有新能力均受参数开关控制，旧命令行为保持逐帧一致。

### 端到端数据流架构（可直接转绘为 PPT 架构图）

```mermaid
flowchart LR
    RAW["原始点云 /rslidar_points_fairy"] --> PREP["lidar_preprocess<br/>• 地面体素 0.6m → 0.22m<br/>• 保留独立 0.6m 粗点云流<br/>• 修复节点退出析构异常"]
    PREP -->|"粗点云 /all_lidars_preprocessed_ndt_ros"| NDT["ndt_localizer<br/>定位输入与旧产线字节一致"]
    PREP -->|"细点云 + 地面/非地面分类流"| GCM["grid_cost_map<br/>• 0 / 1-98 / 99-100 / -1 契约<br/>• 软硬分离膨胀 + 全局小孔补全<br/>• 0.10s TF等待 + 可靠订阅<br/>• 时序回波补证(默认关闭)"]
    NDT -->|"/tf (map → veh)"| GCM
    GCM -->|"全局连续代价图"| GP["global_planning (TSHAstar)<br/>• 保留 1-98 软代价边权<br/>• 普通底图支持动态障碍重规划"]
    GCM -->|"局部连续代价图"| LP["local_planning (Lattice)<br/>• 10m 等弧长预测 + 弯道进度修正<br/>• 三圆足印 Top-20% 尾部风险<br/>• 延迟前移 + 加减速速度预瞄<br/>• 综合代价选路"]
    GP -->|"/global_planning/path"| LP
    LP -->|"/local_planning/speed_limited_path<br/>(path + map_stamp + target_speed)"| TRK["tracking (LQR PathFollow)<br/>• 0.5s 地图鲜度校验 → 超时制动<br/>• TerrainSpeedCeiling 统一限幅<br/>• 1.2 m/s² 降速斜坡防闪现"]
    TRK -->|"/cmd_vel + /brake"| BASE["scout_mini_base<br/>• 实验配置轮速反馈提频至 25Hz<br/>• /chassis/state 维持 10Hz"]
```

### 模块级改动与隔离开关一览

| 模块 | 关键改动文件 | 隔离开关（默认值） | 旧方案影响 |
| :--- | :--- | :--- | :--- |
| **公共契约** | `terrain_cost.hpp`, `SpeedLimitedPath.msg`, `scout_mini_continuous_trial.yaml` | 独立试验配置文件 | 零影响 |
| **点云预处理** | `preprocess_core.cpp`, `read_yaml.cpp`, `preprocess_node.cpp`, `static_params.yaml` | `ground_voxel_leaf_size: 0.6`, `publish_legacy_ndt_cloud: false` | 零影响（默认沿用 0.6 m + 旧分类） |
| **代价地图** | `build_cost_map_core.cpp`, `temporal_ground_prior.cpp` | `enable_continuous_terrain: false`, `enable_temporal_ground_prior: false` | 零影响（关闭时直通旧路径） |
| **全局规划** | `global_planning.cpp`, `live_obstacle_replan.cpp`, `TSHAstar.cpp` | `enable_continuous_terrain: false` | 仅普通底图开启 `global_obstacle_replan` 时补全了动态重规划 |
| **局部 Lattice** | `core_lattice.cpp`, `sub_lattice.cpp`, `pub_lattice.cpp`, `terrain_trajectory.cpp` | `enable_terrain_trajectory: false` | 零影响（关闭时走旧 `ObsCheck` 贪心选路） |
| **路径跟踪** | `core_path_follow.cpp`, `sub_path_follow.cpp`, `pub_path_follow.cpp` | `enable_terrain_trajectory: false` | 零影响 |
| **底盘反馈** | `scout_mini_base/node.py` | `feedback_period_sec: 0.1`（试验配 `0.04`） | 零影响（`/chassis/state` 恒为 10 Hz） |

---

## P4：上游基础——0–100 连续代价地图与近场盲区治理

> **核心结论句**：先治地图再谈规划——通过分层代价语义、软硬分离膨胀、细体素/粗 NDT 双流分轨与可靠输入队列，将近场未知占比从 ~80% 压降至 15.7%–21.8% 且不伤 NDT 定位。

### 1. 统一的 `0–100 / -1` 分层语义契约（[terrain_cost.hpp](file:///home/shelter/ros2_ws/src/common/include/common/terrain_cost.hpp)）

| 代价值 | 语义定义 | 建图生成规则 | 下游规划/控制策略 |
| :---: | :--- | :--- | :--- |
| **`-1`** | **未知 / 无观测区** | 无有效点云且无充分先验支持时严格保留 `-1` | 严禁视作 `0`；不作硬墙卡死，强制触发 `0.30 m/s` 低速保护 |
| **`0`** | **已知平整自由区** | 栅格高差 `< terrain_height_dead_m (0.06 m)` 且无特征风险 | 允许按巡航上限速度通行 |
| **`1 – 98`** | **连续软风险区** | 高差在 `[0.06 m, lethal]` 间单调映射，结合坡度/粗糙度/边缘特征；**软膨胀封顶 98** | 全局作为搜索边权；局部作为绕行代价与降速依据 |
| **`99 – 100`** | **硬阻挡 / 致命区** | 高差达致命阈值、实体障碍、前向矮障检测及硬半径膨胀 | 绝对禁入；触及即淘汰候选轨迹或触发制动 |

### 2. 近场盲区与定位解耦的四项关键工程改进
1. **地面细体素 + 独立粗 NDT 双流分轨**（[preprocess_core.cpp](file:///home/shelter/ros2_ws/src/slam/lidar_preprocess/src/preprocess_core.cpp)）
   - 试验配置将地面点云体素由 `0.6 m` 细化至 `0.22 m`，近场未知中位数直接从 **~80% 降至 48.6%**；
   - 同步生成独立 `0.6 m` 粗点云话题 `/all_lidars_preprocessed_ndt_ros` 供给 `ndt_localizer`，在单雷达与多雷达模式下均通过 **12/12 帧 SHA-256 字节一致验证**，确保细体素不影响定位配准。
2. **可靠输入 + 精确 TF 等待机制**（[build_cost_map_core.cpp](file:///home/shelter/ros2_ws/src/planning/grid_cost_map/src/build_cost_map_core.cpp)）
   - `DrainLocalScans()` 支持最长 `terrain_prior_tf_wait_sec = 0.10 s` 等待与扫描时间戳严格对齐的 `map → veh` TF，再用 **中心 + 4 角点（至少 3 点支撑且观测计数 ≥ 2）** 借用全局先验填补局部空洞；
   - 试验配置启用 `terrain_reliable_scan_input: true`，消除原 BEST_EFFORT `keep_last(1)` 在高频回放时的丢帧（丢帧从 7 / 14 次降至 **0**）；换图时无论补证是否开启均清空待处理扫描队列。
3. **全局有支撑小孔补全**：对半径 `0.80 m` 内四象限均有地面观测、且地面高差跨度 `≤ 0.18 m` 的全局小空洞补软代价 `30`，解决起点紧贴未知格导致全局规划无解的问题（3 份录包 7 个目标全部出线）。
4. **近期地面回波时序补证（实验开关，默认关闭）**（[temporal_ground_prior.cpp](file:///home/shelter/ros2_ws/src/planning/grid_cost_map/src/temporal_ground_prior.cpp)）
   - 要求同一世界格在 `8.0 s` 窗口内至少 **2 次不同扫描** 观测为纯地面才填入软代价 `20`，避免单次误检污染；
   - **12-03 复审重点安全加固**：
     - **平顶矮障防护**：若栅格仅有非地面点且 `elevation ≤ terrain_height_dead_`（如平顶石墩多点落入死区），显式置未知而非误判自由；
     - **SAT 旋转足印查询**：用分离轴算法查询局部格覆盖的全部世界格，防止车体平移/转向时网格混叠导致盲区硬障消失；
     - **时间自适应跳变阈值**：位移/偏航跳变判据改为 `0.10 + 2.0·dt (m)` 与 `0.10 + dt (rad)`，避免正常提速或偶发丢帧误清库，同时迟到扫描不再清空已有硬障记忆。

---

## P5：Lattice 改造核心一——等弧长候选轨迹生成与弯道进度判据

> **核心结论句**：用固定弧长积分取代固定时间步数，消除低速前瞻缩水；引入外侧弯道弧长修正与防回退校验，既杜绝“短螺旋骗分”，又避免急弯外侧绕行被误杀。

### 1. 候选生成升级：`Track()` → `TrackByArcLength()`（[core_lattice.cpp](file:///home/shelter/ros2_ws/src/planning/local_planning/src/core_lattice.cpp#L722-L820)）
- **旧版缺陷**：`Track(path, len)` 按固定控制周期步数 `len ∈ [80, 200]`、步长 `cmd_u / RATE` 前向积分。车速低时（如 `0.3 m/s`），即使迭代 200 步也只覆盖极短距离，导致高低速候选无法在相同前瞻范围内比较，也难以提前看见前方 8–10 m 的高代价/未知带。
- **新版实现**：
  - `TrackByArcLength()` 按恒定空间步长 $\Delta s = 0.10\text{ m}$ 积分，直至累计弧长达到配置前瞻距离 $L_{\text{pred}} = \text{terrain\_prediction\_length\_m} = 10.0\text{ m}$：
    $$x_{k+1} = x_k + \Delta s \cos\psi_k,\quad y_{k+1} = y_k + \Delta s \sin\psi_k,\quad \psi_{k+1} = \psi_k + \Delta s \cdot \frac{\omega_{\text{cmd}}}{u_{\text{cmd}}}$$
  - 每次规划对全部 $2 \times \text{OFFSET\_NUM} + 1 = 43$ 条横向偏移参考线（间距 `0.4 m`，覆盖 `±8.4 m`）统一生成等弧长候选，取消旧版“找到第一条无碰撞路径就提前返回”的贪心逻辑。

### 2. 前进进度校验与急弯外侧弧长修正（[terrain_trajectory.cpp](file:///home/shelter/ros2_ws/src/planning/local_planning/src/terrain_trajectory.cpp#L138-L214)）
- **为何需要进度门槛**：若不限制沿全局参考线的前进量，一条绕远/打转的慢速螺旋线可能根本没走到前方高代价带，从而靠“看不见风险”在打分中作弊胜出。
- **基础门槛**：要求候选终点相对起点的参考线前进量 $\Delta s_{\text{ref}} \ge s_{\min} = \max(0,\ \min(s_{\text{rem}},\ 0.9 L_{\text{pred}}) - 0.5)$（剩余路程充足时为 `8.5 m`）。
- **12-03 复审关键升级——弯道平行曲线弧长补偿**：
  - 在急弯中（实录包参考曲率峰值达 `0.68–0.78 m⁻¹`，半径约 `1.3–1.5 m`），外侧偏移 $d$ 走完 $10\text{ m}$ 弧长对应的中心线前进量天然小于 $10\text{ m}$。
  - 利用平行曲线几何关系 $ds_{\text{offset}} = ds_{\text{ref}} - d \cdot d\phi$，计算外侧补偿弧长：
    $$s_{\text{outside}} = -d_{\text{reached}} \cdot (\phi_{\text{end}} - \phi_{\text{start}})$$
  - 当 $\Delta s_{\text{ref}} > 0$ 且 $\Delta s_{\text{ref}} + s_{\text{outside}} \ge s_{\min}$ 时，判定该外侧绕行覆盖完整前瞻视野（`covers_horizon = true`）。
- **兜底与防回退分级**：
  - 优先采用满足完整视野（`covers_horizon = true`）的可行候选；
  - 仅当所有完整视野候选均不可行时，才允许保留向前推进（$\Delta s_{\text{ref}} \ge \text{map\_res}$）、终点朝向一致（$\cos(\phi_{\text{end,pdt}} - \phi_{\text{end,ref}}) > 0$）且全程不沿参考线倒退的短绕行兜底，避免无故锁死。

---

## P6：Lattice 改造核心二——三圆足印尾部风险与车速预瞄

> **核心结论句**：用三圆足印 Top-20% 尾部均值守住局部尖刺风险，用“延迟前移 + 前向加速 + 后向制动”三步速度规划实现入高风险区前提前平稳降速。

以下四步均在 `EvaluateTerrain()`（[terrain_trajectory.cpp](file:///home/shelter/ros2_ws/src/planning/local_planning/src/terrain_trajectory.cpp#L10-L129)）中逐候选执行：

### 第 1 步：三圆足印采样与 Top-20% 尾部风险（防均值稀释）
对轨迹上每个位姿 $(x_i, y_i, \phi_i)$，沿车身纵轴布置 3 个碰撞圆（间距 `0.325 m`，半径 `OBS_DIS = 0.30 m`），遍历重叠栅格：
- 任一栅格代价值 $\ge 99$（硬障碍） → **整条候选轨迹直接判废**；
- 任一栅格代价值 $= -1$（未知） → 标记 `unknown_i = true`；
- 对所有已知栅格 $0\text{–}98$ 建立直方图，取**最高 20% 栅格均值**（$n_{\text{tail}} = \lceil n_{\text{known}}/5 \rceil$）并归一化得到该点地形风险 $c_i \in [0, 1]$：
  $$c_i = \frac{1}{98 \cdot n_{\text{tail}}} \sum_{\text{top } 20\%} \text{cost}_k$$
  > **设计意义**：避免大片平地（0 分）把车轮下方局部尖刺或窄沟（80–95 分）平均稀释。

### 第 2 步：三项静态安全速度上限
结合轨迹局部曲率 $\kappa_i$ 与等效附着衰减因子 $g_i = 1 - \alpha c_i$（$\alpha = \text{terrain\_speed\_reduction} = 0.85$），计算静态速度包络：
$$v_{\text{limit},i} = \min\left( v_{\text{cruise}} \cdot g_i,\quad \sqrt{\frac{a_{\text{lat,max}} \cdot g_i}{\max(|\kappa_i|, 10^{-4})}},\quad v_{\text{unknown}} \text{ (若触及未知格)} \right)$$
其中试验配置默认 $v_{\text{cruise}} = 0.8\text{ m/s}$、$a_{\text{lat,max}} = 0.8\text{ m/s}^2$、$v_{\text{unknown}} = 0.30\text{ m/s}$。

### 第 3 步：执行与地图延时前移（单调队列滑动最小值）
针对实车底盘执行滞后与地图传输延时，计算前移距离：
$$d_{\text{delay}} = \max(0, v_{\text{now}}) \cdot \left(t_{\text{reaction}} + \text{clamp}(t_{\text{now}} - t_{\text{map}},\ 0,\ t_{\text{map\_timeout}})\right)$$
使用 $O(N)$ 单调队列将前方 $[s_i,\ s_i + d_{\text{delay}}]$ 区间内的最低限速前移至 $s_i$：
$$\tilde{v}_i = \min_{s_j \in [s_i,\ s_i + d_{\text{delay}}]} v_{\text{limit},j}$$
确保在 `0.30 s` 执行延迟叠加地图延时下，车辆依然不会超速冲入高代价区或未知带。

### 第 4 步：前向加速 + 后向制动动力学扫描
- **前向加速约束**（$a_+ = 0.5\text{ m/s}^2$）：从当前车速 $v_{\text{now}}$ 出发，满足 $v_i \le \sqrt{v_{i-1}^2 + 2 a_+ \Delta s_i}$；
- **后向制动预瞄**（$a_- = 0.4\text{ m/s}^2$）：从终点反向回推，满足 $v_{i-1} \le \sqrt{v_i^2 + 2 a_- \Delta s_i}$。
最终 `samples.front().speed` 即为当前周期下发给控制器的**动力学可执行目标车速**。

> **PPT 制图建议**：画一张“位置 $s$ — 速度 $v(s)$ 剖面图”：底层用色块标出平地（绿）、软高代价带（黄）、未知带（灰），叠加三条曲线——虚线为静态限速 $v_{\text{limit}}$、点划线为延迟前移后限速 $\tilde{v}$、实线为经前/后向动力学扫描后的平滑速度剖面，直观呈现“入区前提前降速、出区后平滑恢复”。

---

## P7：Lattice 改造核心三——多目标综合选路与 Tracking 闭环保护

> **核心结论句**：用统一代价函数自动权衡“绕行 vs 慢穿”，再通过 `SpeedLimitedPath` 与 `TerrainSpeedCeiling()` 把地图鲜度校验、断流制动与弯道防闪现斜坡闭环到控制层。

### 1. 多目标综合打分与换道防抖（[terrain_trajectory.cpp](file:///home/shelter/ros2_ws/src/planning/local_planning/src/terrain_trajectory.cpp#L120-L214)）
每条候选轨迹先沿程积分得到基础剖面代价 $J_{\text{profile}}$（记速度比 $r_i = v_i / v_{\text{cruise}}$）：
$$J_{\text{profile}} = \sum_{i=1}^{N-1} \Delta s_i \left( \underbrace{\frac{w_t}{\max(v_i, 0.05)}}_{\text{通行时间 }(w_t=0.20)} + \underbrace{w_r \cdot c_i \cdot r_i^2}_{\text{动能型地形风险 }(w_r=3.0)} + \underbrace{w_u \cdot \mathbb{I}(\text{unknown}_i) \cdot r_i}_{\text{未知区风险 }(w_u=1.5)} \right)$$
为避免短进尺轨迹占便宜，先按比较距离归一化，再叠加横向偏离与帧间换道迟滞惩罚：
$$J_{\text{total}} = J_{\text{profile}} \cdot \frac{\max(0.1,\ \min(s_{\text{rem}}, L_{\text{pred}}))}{\max(0.1,\ \Delta s_{\text{ref}})} + \underbrace{w_{\text{off}} |d_{\text{off}}|}_{w_{\text{off}}=0.18} + \underbrace{w_{\text{sw}} |d_{\text{off}} - d_{\text{prev}}|}_{w_{\text{sw}}=0.25}$$
- **直观行为**：旁路平整时，绕行省下的 $w_r c_i r_i^2$ 与时间成本大于 $w_{\text{off}}|d_{\text{off}}|$ → **自动绕行**；整路颠簸时，绕行无收益 → **保中线提前降速直穿**；两侧等价时，$w_{\text{sw}}$ 抑制左右高频摆动。

### 2. 规划—控制接口契约（[SpeedLimitedPath.msg](file:///home/shelter/ros2_ws/src/common/msg/SpeedLimitedPath.msg)）
```text
nav_msgs/Path path                # 选中轨迹（map 坐标系，header.stamp 绑定 goal_stamp）
builtin_interfaces/Time map_stamp # 生成该轨迹所依据的局部代价地图时间戳
float64 target_speed_mps          # 经延迟前移与动力学预瞄后的当前目标速度
```

### 3. Tracking 侧三重闭环安全保护（`control/tracking`）
1. **地图时间戳合法性与鲜度门禁**（[sub_path_follow.cpp](file:///home/shelter/ros2_ws/src/control/tracking/src/sub_path_follow.cpp#L57-L81), [core_path_follow.cpp](file:///home/shelter/ros2_ws/src/control/tracking/src/core_path_follow.cpp#L77-L79)）：
   - 拒绝无效/倒流/超时 `map_stamp`（超时阈值 `terrain_map_timeout_sec = 0.5 s`）；
   - 离线地图断流预检实测：自最后一张正常地图起 **550 ms** 内切换 `BLOCKED`，下发零速并置 `brake = true`；首张横向堵路地图在**当周期内**即刻制动。
2. **统一地形速度上限 `TerrainSpeedCeiling()`**（[core_path_follow.cpp](file:///home/shelter/ros2_ws/src/control/tracking/src/core_path_follow.cpp#L166-L167), [pub_path_follow.cpp](file:///home/shelter/ros2_ws/src/control/tracking/src/pub_path_follow.cpp#L67-L69)）：
   $$v_{\text{terrain\_cap}} = \max\left(v_{\text{target}},\ v_{\text{last\_pub}} - \frac{\max(a_{\text{decel}},\ a_{\text{terrain\_decel}})}{\text{RATE}}\right)$$
   其中 $a_{\text{terrain\_decel}} = 1.2\text{ m/s}^2$、$\text{RATE} = 20\text{ Hz}$，每周期最多平滑下降 `0.06 m/s`，杜绝单帧未知闪现引发骤刹。
3. **12-03 复审修复——LQR 前馈与发布限幅同源**：
   - 修复前 `ComputeLqrCommand()` 直接用未限幅的 `0.30 m/s` 算前馈角速度，而 `PubCmd()` 发布 `1.64 m/s`，弯道闪现时引入欠转向扰动（角速度由 `0.067 → 0.052 → 0.037 rad/s`）；
   - 修复后两处统一调用 `TerrainSpeedCeiling()`，参考线速与发布线速严格同步（`1.70 → 1.64 → 1.58 m/s`），弯道角速度平滑稳定（`0.067 → 0.069 → 0.062 rad/s`）。

---

## P8：离线验证结果一——兼容性、合成闭环与专项回归

> **核心结论句**：旧链路逐帧字节级兼容，新 Lattice 在 0.30 s 执行延迟、堵路、弯道闪现与 10+ 项时序安全回归中全部通过。

### 1. 旧链路与定位兼容性验证
- **运动与控制逐帧一致**：S1（843 帧）、S2（489 帧）、S3（467 帧）、S4（420 帧）共 **2,219 帧** 控制状态、速度指令与位姿完全一致。
- **自动净空栅格字节一致**：14:11 与 14:20 两份录包抽查 **4 张全局栅格 + 16 张局部栅格** `byte_equal = true`。
- **NDT 粗点云字节一致**：单雷达 **12/12 帧**、多雷达 **12/12 帧** 与旧版点云 SHA-256 完全一致；`preprocess_node` 退出崩溃问题（原退出码 `-11`）修复后空载 10/10、带载 6/6 均正常退出（退出码 `0`）。
- **底盘周期兼容**：旧配置 `/chassis/state` 维持 `10 Hz`（`100 ms`），仅试验配置额外开启 `25 Hz`（`40 ms`）轮速反馈定时器。

### 2. 合成闭环测试结果（含 `0.30 s` 执行延迟，[复审验证 JSON](file:///home/shelter/ros2_ws/docs/continuous_terrain_replay/SCOUT_MINI_%E8%BF%9E%E7%BB%AD%E5%9C%B0%E5%BD%A2%E5%A4%8D%E5%AE%A1%E7%A6%BB%E7%BA%BF%E9%AA%8C%E8%AF%81_20261203.json)）

| 场景 | 是否到达 | 耗时 (s) | 8 m 入区速度 (m/s) | 硬障接触 | 未知超速样本 | 规划 P95 (ms) | 核心表现说明 |
| :--- | :---: | :---: | :---: | :---: | :---: | :---: | :--- |
| **S1-soft（可绕行软带）** | 到达 | 18.45 | 1.53 | 0 | 0 | 9.34 | 主动绕行低代价通道（0 延迟对比耗时 14.85 s，累计代价降 ~80.9%） |
| **S2（必经高代价带）** | 到达 | 20.75 | **0.87** | 0 | 0 | 6.88 | 入区前提前减速到位，无冲击 |
| **S3（必经未知带）** | 到达 | 28.30 | **0.30** | 0 | **0** | 7.09 | 180 个未知接触样本零超速（严格压在 0.30 m/s） |
| **S4（软硬混合走廊）** | 到达 | 27.95 | 0.70 | **0** | 0 | 4.54 | 降速绕障并行，零硬碰 |
| **flash（单帧未知闪现）** | 到达 | 15.80 | 1.49 | 0 | 0 | 7.78 | 闪现帧线速仅从 `1.29 → 1.23 m/s`（`brake=false`），无骤刹 |
| **blocked（横向封堵）** | 停车 | 12.00 | — | 0 | 0 | 4.24 | 立即安全停车，零前窜 |

### 3. 专项安全与边界回归（全部 PASS）
- **时序补证 10 项安全回归**：延迟 TF、双帧确认、未观测凹坑、盲区硬障保持、窗口过期、位姿跳变、迟到输入、**平顶矮障多点死区**、**移动/旋转 SAT 足印**、换图清库全部通过。
- **动态障碍与队列回归**：普通底图替换自动清空旧路径 + 动态硬障确认后代价 `0 → 100` 并触发 `2.15 m` 绕行；关闭补证时换图同样清空待处理扫描队列。
- **地图断流预检**：最后有效地图到零速 + `brake=true` 耗时 **550 ms**（超时参数 `500 ms`），畅通运行 1 s 内误制动次数为 **0**。

---

## P9：离线验证结果二——实录录包回放与失败归因

> **核心结论句**：细体素 + 可靠扫描输入 + 复审版补证将近场未知占比从 ~80% 压降至 15.7%–21.8% 且实现零丢帧；但实录精确位姿配对率（87.5% / 84.4%）仍是开启时序补证前的核心卡点。

### 1. 两份实录包地图与低速帧阶梯改善（14:20 与 14:11）

| 录包 | 指标 | 旧粗体素 (`0.6 m`) | 细体素 (`0.22 m`) | 细体素 + 初版补证 | **复审版（可靠输入 + 加固补证）** |
| :--- | :--- | :---: | :---: | :---: | :---: |
| **14:20** | 近场未知占比中位数 | 80.5% | 48.6% | 38.8% | **21.8%** |
| | 车体未知格中位数 | 4.0 格 | 4.0 格 | 3.0 格 | **2.0 格** |
| | 地图回放丢帧（含采样帧） | — | — | 7（0 采样） | **0（1,529 帧 0 重试）** |
| | 低速帧（≤0.30 m/s，同批可跟踪） | 51/51 | 51/51 | **29/51** | 显著减少（基准同口径） |
| | 精确位姿可配对率 | 87.5% | 87.5% | 87.5% | **87.5%**（未达 95%） |
| **14:11** | 近场未知占比中位数 | 80.0% | 48.6% | 18.2% | **15.7%** |
| | 车体未知格中位数 | 4.0 格 | 4.0 格 | 2.0 格 | **2.0 格** |
| | 地图回放丢帧（含采样帧） | — | — | 14（1 采样） | **0（2,076 帧 0 重试）** |
| | 低速帧（≤0.30 m/s，同批可跟踪） | 44/44 | 44/44 | **22/44**（中位 0.34 m/s） | 显著减少 |
| | 精确位姿可配对率 | 84.4% | 84.4% | 84.2% | **84.4%**（未达 95%） |

### 2. 固定位姿实录可跟踪帧的客观归因分析（体现严谨度）
在固定历史位姿与路线的开环抽样重算中，新版连续地形的可跟踪帧数低于旧二值基线（14:20：`47/60` vs `56/60`；14:11：`45/56` vs `54/56`，较弯道修正前 `44/56` 恢复 1 帧）。反事实拆解显示失败原因清晰可控：
- **14:20 录包 9 帧差异**：`7 帧` 来自更严格的近障停车走廊（`stopping_corridor`），`2 帧` 来自全候选足印/地形无解（`no_valid_candidate`），`0 帧` 由进度门槛导致；
- **14:11 录包 10 帧差异**：`6 帧` 来自 `stopping_corridor`，`4 帧` 来自 `no_valid_candidate`。
- **工程解读**：这主要源于当前试验配置使用了未经实车标定的偏保守致命高差初值（`terrain_height_lethal_m = 0.15 m`）以及开环固定旧轨迹未让车辆提前微调姿态，属于 Stage 4 实车高差与净空标定需重点校准的参数项。

---

## P10：关键参数清单、当前卡点与 Stage 4/5 推进路线

> **核心结论句**：算法闭环与软件安全门禁已基本就绪，下一步聚焦“定位覆盖率达标（≥95%）→ Stage 4 实车物理标定 → Stage 5 场地 A/B 验收”。

### 1. 试验配置文件核心参数速查（[scout_mini_continuous_trial.yaml](file:///home/shelter/ros2_ws/src/common/config/scout_mini_continuous_trial.yaml)）

| 模块 | 参数名 | 试验初值 | 备注 / 标定状态 |
| :--- | :--- | :---: | :--- |
| `lidar_preprocess` | `ground_voxel_leaf_size` / `publish_legacy_ndt_cloud` | `0.22 m` / `true` | 已验证粗 NDT 流 12/12 字节一致 |
| `grid_cost_map` | `terrain_height_dead_m` / `terrain_height_lethal_m` | `0.06 m` / `0.15 m` | **待 Stage 4 实车几何与越障标定** |
| `grid_cost_map` | `terrain_prior_tf_wait_sec` / `terrain_reliable_scan_input` | `0.10 s` / `true` | 0 丢帧验证通过 |
| `grid_cost_map` | `enable_temporal_ground_prior` / `window` / `cost` | **`false`** / `8.0 s` / `20` | **定位覆盖 ≥95% 前保持默认关闭** |
| `local_planning` | `terrain_prediction_length_m` / `terrain_reaction_time_sec` | `10.0 m` / `0.30 s` | 等弧长前瞻与执行延迟补偿 |
| `local_planning` | `terrain_cruise_speed_mps` / `terrain_unknown_speed_mps` | `0.80 m/s` / `0.30 m/s` | 试验保守巡航封顶，标定后放开 |
| `local_planning` | `terrain_acceleration_mps2` / `terrain_deceleration_mps2` | `0.5` / `0.4 m/s²` | **待 Stage 4 实车制动距离标定** |
| `path_follow` | `terrain_map_timeout_sec` / `terrain_decel_limit_mps2` | `0.50 s` / `1.2 m/s²` | 断流 550 ms 制动；单步最大降速 0.06 m/s |
| `scout_mini_base` | `feedback_period_sec` / `linear_limit` / `angular_limit` | `0.04 s` / `0.8` / `0.3` | 仅试验配置提频至 25 Hz |

### 2. 当前卡点与下一步三阶段路线图

```mermaid
flowchart LR
    S0["前置收口（当前）<br/>• 排查精确位姿配对率 84%–88% 根因<br/>• 推动定位覆盖达到 ≥95% 验收线<br/>• 评估后再决定是否开启时序补证"] --> S4["Stage 4：实车物理标定<br/>• 标定高差死区/致命阈值与底盘净空<br/>• 标定制动距离、执行延迟与加减速度<br/>• 实测 IMU 垂向加速度/俯仰角速度指标<br/>• 验证车端命令仲裁与断流急停"]
    S4 --> S5["Stage 5：场地 A/B 验收<br/>• 同场地旧链路 vs 新 Lattice 对照<br/>• 验证可绕行软带、必经颠簸带与矮障安全<br/>• 确认低速抖动、通过耗时与乘坐平稳性达标"]
```

---

## 附录：源码与验证材料溯源索引（制作 PPT 核对用）

- **核心技术调研**：[非结构化地面_连续代价与车速路径一体化规划_技术调研_20261201.md](file:///home/shelter/%E4%B8%8B%E8%BD%BD/%E9%9D%9E%E7%BB%93%E6%9E%84%E5%8C%96%E5%9C%B0%E9%9D%A2_%E8%BF%9E%E7%BB%AD%E4%BB%A3%E4%BB%B7%E4%B8%8E%E8%BD%A6%E9%80%9F%E8%B7%AF%E5%BE%84%E4%B8%80%E4%BD%93%E5%8C%96%E8%A7%84%E5%88%92_%E6%8A%80%E6%9C%AF%E8%B0%83%E7%A0%94_20261201.md)
- **初版交接与 MPPI 对照**：[SCOUT_MINI_连续代价与车速路径规划_会话交接_2026-12-02.docx](file:///home/shelter/ros2_ws/docs/SCOUT_MINI_%E8%BF%9E%E7%BB%AD%E4%BB%A3%E4%BB%B7%E4%B8%8E%E8%BD%A6%E9%80%9F%E8%B7%AF%E5%BE%84%E8%A7%84%E5%88%92_%E4%BC%9A%E8%AF%9D%E4%BA%A4%E6%8E%A5_2026-12-02.docx)
- **Stage 1–3 离线验证数据**：
  - 初轮验证：[SCOUT_MINI_离线整改验证_20261203.json](file:///home/shelter/ros2_ws/docs/continuous_terrain_replay/SCOUT_MINI_%E7%A6%BB%E7%BA%BF%E6%95%B4%E6%94%B9%E9%AA%8C%E8%AF%81_20261203.json)
  - 复审修复后最新验证：[SCOUT_MINI_连续地形复审离线验证_20261203.json](file:///home/shelter/ros2_ws/docs/continuous_terrain_replay/SCOUT_MINI_%E8%BF%9E%E7%BB%AD%E5%9C%B0%E5%BD%A2%E5%A4%8D%E5%AE%A1%E7%A6%BB%E7%BA%BF%E9%AA%8C%E8%AF%81_20261203.json)
  - 地图断流与堵路预检：[Stage4_地图断流与堵路_离线预检_20261203.json](file:///home/shelter/ros2_ws/docs/continuous_terrain_replay/Stage4_%E5%9C%B0%E5%9B%BE%E6%96%AD%E6%B5%81%E4%B8%8E%E5%A0%B5%E8%B7%AF_%E7%A6%BB%E7%BA%BF%E9%A2%84%E6%A3%80_20261203.json)
- **核心改动源码**：
  - 局部 Lattice：[terrain_trajectory.cpp](file:///home/shelter/ros2_ws/src/planning/local_planning/src/terrain_trajectory.cpp)、[core_lattice.cpp](file:///home/shelter/ros2_ws/src/planning/local_planning/src/core_lattice.cpp)、[sub_lattice.cpp](file:///home/shelter/ros2_ws/src/planning/local_planning/src/sub_lattice.cpp)、[pub_lattice.cpp](file:///home/shelter/ros2_ws/src/planning/local_planning/src/pub_lattice.cpp)
  - 代价地图与补证：[build_cost_map_core.cpp](file:///home/shelter/ros2_ws/src/planning/grid_cost_map/src/build_cost_map_core.cpp)、[temporal_ground_prior.cpp](file:///home/shelter/ros2_ws/src/planning/grid_cost_map/src/temporal_ground_prior.cpp)
  - 控制闭环：[core_path_follow.cpp](file:///home/shelter/ros2_ws/src/control/tracking/src/core_path_follow.cpp)、[pub_path_follow.cpp](file:///home/shelter/ros2_ws/src/control/tracking/src/pub_path_follow.cpp)、[sub_path_follow.cpp](file:///home/shelter/ros2_ws/src/control/tracking/src/sub_path_follow.cpp)
  - 预处理与配置：[preprocess_core.cpp](file:///home/shelter/ros2_ws/src/slam/lidar_preprocess/src/preprocess_core.cpp)、[scout_mini_continuous_trial.yaml](file:///home/shelter/ros2_ws/src/common/config/scout_mini_continuous_trial.yaml)

---

## 附：PPT 逐页通俗口播稿（已同步写入 `.pptx` 每页演讲备注）

- **P1（封面）**：各位老师、同学大家好。今天我汇报的是 SCOUT MINI 的 Lattice 局部规划改造方案。用一句话概括：以前我们的小车像新手开车，眼里只有“平地”和“墙”；这次改造后，小车学会了给路况打 0 到 100 分，能提前往前看 10 米，旁边平整就主动绕开，整条路都颠就提前平稳减速，而且全程跟车端现有稳定版本完全隔离，不影响旧方案使用。
- **P2（目录）**：汇报一共分六部分：先讲清楚为什么要改、为什么选 Lattice 这条路线；接着看整个系统怎么做到“改新不碰旧”；然后重点拆解地图打分、等弧长选路、提前控速和控制端保护这四个核心环节；最后汇报离线复测的真实数据和下一步上实车的计划。
- **P3（背景与选型）**：先说为什么要做这次改造。以前小车的局部地图是“黑白一刀切”的：代价大于 50 就当成一堵墙，小于等于 50 就当成柏油路一样全速冲。结果碰到碎石带、颠簸带，小车要么直接卡死不动，要么冲上去颠起来了才被动刹车。我们在同样四个典型场景里把旧链路、新 Lattice 和业界常用的 Nav2 MPPI 放一起跑了一遍：旧链路在必经颠簸带、未知带和软硬混合区全卡死了；新 Lattice 和 MPPI 都全部通关，但 Lattice 跑得快了 20% 到 48%，单次规划只要 3 毫秒左右，还能直接复用我们现有的代码框架，所以优先推进 Lattice。
- **P4（总体架构）**：这一页看整体架构，核心就两点：一是打通全链路，二是严格隔离。从上到下，激光点云进来后先一分为二：一份变细给建图用，让小车看清脚下；另一份保留原来的粗点云给 NDT 定位用，避免影响定位。地图把路况打成 0 到 100 分后，全局规划先选好大方向，局部 Lattice 负责眼前 10 米走哪边、开多快，再把路线、目标速度和地图时间戳一起打包交给底层控制去执行。所有新功能都做了总开关，默认关闭，而且只编在隔离目录里，车上原来的常规安装完全没动。
- **P5（上游连续代价图）**：想让规划变聪明，得先把“眼睛”擦亮。我们把地图统一分成四档：0 分是平整好路；1 到 98 分是不同程度的颠簸和坡坎，而且软颠簸再怎么膨胀最多封顶 98 分，不会把窄路胀成死胡同；99 到 100 分是硬障碍，绝对不能碰；-1 分是雷达暂时没照到的盲区，不能假装是平地，必须慢速探路。针对实录数据里车头附近盲区太大的问题，我们把地面点云体素从 0.6 米加密到 0.22 米，单这一步就把近场盲区从 80% 压到 48.6%，同时留给 NDT 的粗点云经过 12 帧逐字节核对完全一致。另外把地图输入改成可靠传输后，回放丢帧直接降到了 0。我们还做了用历史地面回波补盲区的功能，并针对平顶石墩、转弯错位和定位跳变做了安全加固，不过目前默认先关着，等定位覆盖达标再开。
- **P6（等弧长采样与急弯补偿）**：接下来讲 Lattice 本身的第一个核心改动：看得够远、算得公道。以前小车是按“固定步数”往外预测轨迹，车开得慢的时候往前看不了两三米，根本看不见前面的颠簸带；而且以前是找到第一条不撞墙的路就走了，不挑好坏。现在不管车快车慢，都统一往前看够 10 米，把直走、向左偏、向右偏一共 43 条备选路线全画出来一起比。为了防止某些绕圈的慢路线“靠看不见前方风险来作弊”，我们设了前进距离门槛；同时针对录包里特别急的弯（半径只有 1.3 到 1.5 米），我们在 12 月 3 日复审时加了外侧弯道弧长补偿——因为拐弯时走外圈本来弧长就比内圈长，补上这段几何差后，急弯外侧的合法绕行就不会被误杀了。
- **P7（足印尾部风险与速度预瞄）**：第二个核心改动，是在选路的同时把每一步“该开多快”提前算出来。具体分四步：第一步，用三个圆模拟小车真实车身去压地图，碰到硬障碍直接淘汰，碰到未知盲区就强制限速 0.3 m/s；如果压在颠簸带上，我们不取全车平均分，而是专门盯住最颠的那 20% 区域，防止一小块大坑被周围平地平均掉。第二步，结合路有多颠、弯有多急和盲区限制算出静态安全车速；第三步，把小车 0.3 秒的刹车反应时间和地图延迟算进去，把前面的低速要求提前往前挪；第四步，再按加减速物理极限从头到尾顺一遍。这样小车在还没压上颠簸带之前，就已经提前平稳把速度降到位了。
- **P8（多目标选路与控制保护）**：第三个核心改动，是怎么拍板选路，以及交给底层控制时怎么兜底。选路时我们把时间、颠簸风险、盲区风险、偏离中心线多少，以及会不会频繁左右换道放在一起综合算账：旁边平就绕一下，整条路都颠就早点慢下来直过，左右差不多就延续刚才的方向不乱晃。交给底层跟踪控制时，我们打包下发路线、目标速度和地图时间戳，加了两道保险：第一道是地图断流超过半秒（实测 550 毫秒）就立刻停车拉刹，遇到突然堵路当周期就刹停；第二道是给速度降幅加斜坡限幅，就算某一帧闪出一小块盲区，车速也只是平稳微降，不会猛踩急刹——并且 12 月 3 日复审后让 LQR 转向参考速和发布线速共用同一个限幅，彻底消除了弯道闪现时角速度骤降的问题。
- **P9（离线验证成效）**：这一页汇报最新的离线复测结果，主要看三组数：第一，旧方案完全没被破坏——4 个场景 2,219 帧指令、20 张自动净空地图、单多雷达 12 帧 NDT 点云全部逐帧一致。第二，加上 0.3 秒执行延迟后，新 Lattice 在 6 个合成场景里全部达标：必经颠簸带准确降到 0.87 m/s 入区，未知带稳稳压在 0.30 m/s 零超速，单帧闪现也只轻微减速、不急刹。第三，在 14:20 和 14:11 两份实录包上，可靠输入配合细体素和加固版补证，把近场盲区从 80% 压到了 21.8% 和 15.7%，全程 0 丢帧，低速帧少了一半。同时我们也客观核查了开环重算中少掉的几帧可跟踪样本，主要是目前 0.15 米的致命高差初值偏保守，触发了近障停车走廊，这正好是下一步实车标定要校准的参数。
- **P10（总结与计划）**：最后总结一下现状和下一步计划。左边绿色部分是我们已经在离线隔离环境全部闭环的成果：连续代价地图、时空耦合 Lattice、Tracking 防断流防闪现保护，以及 10 多项专项安全回归都已经通过，且完全没覆盖车端稳定版本。右边蓝色部分是剩下的核心工作：当前最主要的卡点是两份录包的精确位姿配对率只有 87.5% 和 84.4%，还没达到 95% 的验收线，所以近期回波补证先默认关着；下一步我们先排查把定位覆盖提上去，然后进入 Stage 4 上实车标定真实的高差阈值、净空和刹车距离，最后在 Stage 5 做同场地的新旧方案 A/B 实车对照验收。以上就是我的全部汇报，恳请各位老师和同学批评指正，谢谢大家！
