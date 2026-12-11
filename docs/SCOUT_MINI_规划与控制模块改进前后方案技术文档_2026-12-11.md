# SCOUT MINI 规划与控制模块改进前后方案技术文档

> **文档日期**：2026-12-11  
> **适用平台**：SCOUT MINI 四轮差速/滑移底盘 · ROS 2 Humble（工作区 `/home/shelter/ros2_ws`）  
> **文档范围**：系统梳理规划链（`grid_cost_map`、`global_planning`、`local_planning`）与控制链（`control/tracking` 及底盘安全交互）在**改进前（传统常规基线）**与**改进后（连续地形代价与车速—路径一体化方案）**的架构、算法原理、数学模型、接口契约、参数配置及验证边界。

---

## 0. 文档约定与版本基线边界

在阅读本文前，需严格区分当前工程中并存的三层基线状态，避免将“源码已实现”或“离线候选通过”等同于“实车常规运行”：

| 基线层级 | 对应配置 / 代码位置 | 核心特征 | 部署状态 |
| :--- | :--- | :--- | :--- |
| **改进前（常规基线）** | [scout_mini_navigation.yaml](file:///home/shelter/ros2_ws/src/common/config/scout_mini_navigation.yaml)（`enable_continuous_terrain: false`、`enable_terrain_trajectory: false`） | 二值化障碍语义、局部固定步数贪心避障、纯几何 `nav_msgs/Path` 下发、无地形速度预瞄 | 车端常规稳定基线 |
| **改进后（主工作区连续地形方案）** | [scout_mini_continuous_trial.yaml](file:///home/shelter/ros2_ws/src/common/config/scout_mini_continuous_trial.yaml) + `src/` 主工作区源码 | `0 / 1–98 / 99–100 / -1` 连续代价、TSHAstar 保留软代价、等弧长多目标 Lattice + 坡度/延迟/双向速度剖面、`SpeedProfiledPath` 闭环保护、非对称后圆（`0.12 m`） | 试验开关隔离，仅构建于隔离目录，尚未覆盖常规 `install/` |
| **隔离演进候选（v2–v4）** | `~/.cache/scout-lattice-fix/` 离线回放分支 | 未知格比例混合（`q ≥ 0.25`）、有界时序补证、侧后软限速走廊收窄、四轮滑移角速度整形 `skid_steer_shaper.hpp` 等 | 离线回放验证阶段，未合入车端常规部署 |

---

## 1. 系统总体架构对比（改进前 vs 改进后）

### 1.1 改造动因

改进前方案面向结构化平地设计，在碎石、低矮路缘、颠簸坡面、近场雷达盲区等非结构化地面暴露出三类结构性缺陷：
1. **代价二值截断丢失决策空间**：旧局部规划将 `0–50` 一律当作无代价平地、`>50` 一律当作不可通行墙体，无法权衡“旁路平整则绕行、整路颠簸则减速直穿”。
2. **几何路径与车速解耦**：旧规划器仅输出纯几何 `nav_msgs/Path`，控制器缺少前方地形风险与曲率/坡度速度先验，只能冲入颠簸区或弯道后被动限速。
3. **未知区域、盲区与控车保护不足**：近场点云稀疏造成大面积未知格；若当成 `0` 会掩盖坑洞，若当成硬障则频繁卡死；同时缺少地图鲜度门控与防单帧闪现降速斜坡。

### 1.2 端到端数据流架构（改进后）

```mermaid
flowchart LR
    RAW["RS-Fairy 原始点云<br/>/rslidar_points_fairy"] --> PREP["lidar_preprocess<br/>• 细体素 0.22m 供给建图<br/>• 独立 0.60m 粗流供给 NDT"]
    PREP -->|"/all_lidars_preprocessed_ndt_ros"| NDT["ndt_localizer<br/>定位输入与旧版字节一致"]
    PREP -->|"/all_lidars_preprocessed_ros<br/>+ 地面/非地面分类流"| GCM["grid_cost_map<br/>• 0/1-98/99-100/-1 连续契约<br/>• 局部台阶/粗糙度/法向<br/>• 前向近障层 + 全局先验"]
    NDT -->|"/tf (map -> veh)<br/>/ndt_out/ndt_pose"| GCM
    GCM -->|"/grid_cost_map/global_occupancy_grid_map"| GP["global_planning (TSHAstar)<br/>• 保留 1-98 软代价边权<br/>• 7步搜索+Frenet DP/QP<br/>• 可选在线动态障碍重规划"]
    GCM -->|"/grid_cost_map/local_occupancy_grid_map<br/>/grid_cost_map/local_grid_map"| LP["local_planning (改进 Lattice)<br/>• 10m 等弧长 43 条偏移候选<br/>• 三圆足印 Top-20% 尾部风险<br/>• 坡度+延迟+双向速度剖面<br/>• 多目标综合打分 + 缝合迟滞"]
    GP -->|"/global_planning/path<br/>/global_planning/replan_speed_limit"| LP
    LP -->|"/local_planning/speed_profiled_path<br/>/local_planning/obstacle_speed_limit<br/>/local_planning/navigation_fallback"| TRK["tracking (LQR PathFollow)<br/>• 0.5s 地图鲜度门控 + INS回退<br/>• 多源限速仲裁 + TerrainSpeedCeiling<br/>• 20Hz 离散 Riccati LQR<br/>• 转向衰减 + 19项限速归因"]
    TRK -->|"/cmd_vel + /brake"| BASE["scout_mini_base (CAN)<br/>• 0.25s 命令 / 0.30s 状态看门狗<br/>• 试验轮速反馈 25Hz"]
    BASE -->|"/chassis/measured_twist"| LP
```

### 1.3 全链路改进前后核心对比总览

| 维度 | 改进前（常规基线） | 改进后（连续地形一体化方案） |
| :--- | :--- | :--- |
| **代价语义** | 局部规划实际按 `≤50` 自由、`>50` 障碍二值处理 | 统一 `0`（自由）、`1–98`（连续软风险，膨胀封顶 98）、`99–100`（硬阻挡）、`-1`（未知低速保护） |
| **点云与建图** | `0.60 m` 粗体素，近场未知 ~80%；BEST_EFFORT 易丢帧 | 地面 `0.22 m` 细体素 + 独立 `0.60 m` NDT 粗流；可靠输入 + `0.10 s` TF 等待；局部台阶/粗糙度/法向提取 |
| **全局规划** | TSHAstar 叠加自身 15×15 核膨胀；静态单次规划 | 关闭重复核膨胀、保留 `1–98` 软代价、距离场净距 `0.65 m`；支持 5 帧 3 票动态障碍重规划 |
| **局部候选生成** | 固定步数 `Track(path, len)`（80–200 步），低速前瞻缩水 | 固定空间弧长 `TrackByArcLength`（$\Delta s \le 0.10\text{ m}$，$L=10\text{ m}$）+ 短前缀缝合 |
| **局部选路机制** | 从中线向两侧贪心遍历，找到第一条无碰撞轨迹即返回 | 评估全部 43 条候选：三圆足印 Top-20% 尾部风险 + 坡度约束 + 延迟前移 + 双向速度剖面 + 多目标综合打分与迟滞 |
| **规控接口** | 纯几何 `nav_msgs/Path`（无车速、无地图时间戳） | `SpeedProfiledPath`（含 `map_stamp`、`target_speed_mps`、逐点 `profile_s / speeds / curvatures`） |
| **跟踪控制** | LQR 追固定 `desired_speed=2.0 m/s`，无地形鲜度门控 | 20 Hz LQR + 多源速度上限仲裁 + `TerrainSpeedCeiling` 降速斜坡（前馈与发布同源）+ INS 断流租约回退 + 地图超时制动 |
| **安全隔离** | 无隔离开关 | 全链路参数开关隔离（默认关闭），旧配置 2,219 帧逐帧一致 |

---

## 2. 上游感知与代价地图模块（`lidar_preprocess` + `grid_cost_map`）

### 2.1 改进前方案与问题

- **点云预处理**：单一 `0.60 m` 体素滤波流同时供给 NDT 定位和局部建图，导致近场地面点极度稀疏（实录包 14:11 / 14:20 近场未知格占比中位数达 **~80%**）。
- **代价地图**：
  - 使用传统 `gridMapCv/InpaintFilter`、`MedianFillFilter` 及 `slope / roughness / edges` 组合生成全局 `traversability`，再量化输出栅格；局部栅格未系统区分单格高差、邻格台阶与平面拟合粗糙度/法向。
  - 局部点云使用 `BEST_EFFORT` 订阅且无 TF 等待缓冲，高频场景下出现丢帧；未知格与低代价格边界在下游容易被模糊处理。

### 2.2 改进后方案详解

#### （1）统一连续代价契约（[terrain_cost.hpp](file:///home/shelter/ros2_ws/src/common/include/common/terrain_cost.hpp)）

| 代价值 | 语义 | 建图生成规则 | 下游规划与控制响应 |
| :---: | :--- | :--- | :--- |
| **`-1`** | 未知 / 无观测 | 无有效回波且无充分先验支持时严格保留 `-1` | 全局视为不可穿越（转内部 `255`）；局部不作硬墙卡死，但触发 `0.30 m/s` 未知区限速 |
| **`0`** | 已知平整自由 | 高度指标 `< terrain_height_dead_m`（试验 `0.06 m`）且无特征风险 | 允许按巡航上限通行 |
| **`1–98`** | 连续软风险 | 在 `[dead, lethal)` 间线性映射并融合滤波特征；**软膨胀封顶 98** | 全局作为指数边权；局部同时参与尾部风险、静态限速和综合打分 |
| **`99–100`** | 硬阻挡 / 致命 | 高度指标 $\ge$ `terrain_height_lethal_m`（试验 `0.15 m`）、实体障碍、前向矮障及硬膨胀 | 绝对禁入：全局距离场排障、局部直接淘汰候选或触发紧急停车 |

高度指标 $h$ 到高度代价分量的映射逻辑为：
$$
\text{cost}_{\text{height}}(h) = \begin{cases}
0, & h < h_{\text{dead}} \\
1 + 97 \cdot \dfrac{h - h_{\text{dead}}}{h_{\text{lethal}} - h_{\text{dead}}}, & h_{\text{dead}} \le h < h_{\text{lethal}} \\
100, & h \ge h_{\text{lethal}}
\end{cases}
$$

#### （2）细体素 + 粗 NDT 双流分轨（[preprocess_core.cpp](file:///home/shelter/ros2_ws/src/slam/lidar_preprocess/src/preprocess_core.cpp)）
- 试验配置开启 `ground_voxel_leaf_size: 0.22`、`use_autoware_scan_ground_filter: true` 与 `publish_legacy_ndt_cloud: true`：
  - **建图流**：`0.22 m` 细体素点云与地面/非地面分类流送入 `grid_cost_map`，单此一项即将实录近场未知中位数从 **~80%** 压降至 **48.6%**。
  - **定位流**：独立发布 `0.60 m` 粗点云 `/all_lidars_preprocessed_ndt_ros` 供给 `ndt_localizer`，经单/多雷达 12/12 帧 SHA-256 校验与旧版字节完全一致，避免细体素影响定位精度或耗时。

#### （3）全局与局部连续地形构建（[build_cost_map_core.cpp](file:///home/shelter/ros2_ws/src/planning/grid_cost_map/src/build_cost_map_core.cpp)、[local_terrain_geometry.h](file:///home/shelter/ros2_ws/src/planning/grid_cost_map/include/grid_cost_map/local_terrain_geometry.h)）
- **全局图（`map` 系，`0.20 m`/格）**：
  1. 统计每格高差跨度 `z_max - z_min` 与回波计数；
  2. 执行 10 级滤波链（`ClearanceInpaintFilter` → `MedianFillFilter` → `NormalVectorsFilter` → `slope` → `MeanInRadiusFilter` → `roughness` → `SlopeDeviationFilter` → `traversability_raw = 0.4·slope + 0.8·roughness + 0.5·edges` → 均值平滑与截断）；
  3. **硬障连通域确认**：要求原始硬障候选至少 `3` 格连通且含至少 `4` 个高回波（或单格高回波达到 `2×4=8` 保留窄石墩），抑制孤立噪点；
  4. **有支撑小孔补全**：对半径 `0.80 m` 内四象限均有地面观测且高差跨度 `≤ 0.18 m` 的小空洞填软代价 `30`，防止起点贴近空洞导致全局无解；
  5. 执行 `0.40 m` 全局硬膨胀与软硬分离传播。
- **局部图（`veh` 系，`0.30 m`/格，`30 × 30 m`）**：
  - 提取**单格高差**、**邻格台阶** `terrain_step`（扣除 `12°` 连续坡度容差）、**3×3 平面拟合粗糙度** `terrain_roughness` 与**局部单位法向** `terrain_normal_x/y/z`，取高度信号最大值送入连续高度代价函数，并通过 `/grid_cost_map/local_grid_map` 向局部规划提供多层法向数据。
  - 叠加前向近障层（[front_obstacle_layer.h](file:///home/shelter/ros2_ws/src/planning/grid_cost_map/include/grid_cost_map/front_obstacle_layer.h)）捕捉低矮障碍，防止粗格高差漏检。
  - **近场假未知治理**：
    - 可靠输入订阅（`terrain_reliable_scan_input: true`）+ `0.10 s` 精确 TF 等待（`terrain_prior_tf_wait_sec`），消除高频回放丢帧；
    - 通过**中心 + 4 角点（至少 3 点支撑）**投影借用全局先验填补近场扫描盲区；
    - 实现了世界系**时序地面回波补证**（[temporal_ground_prior.cpp](file:///home/shelter/ros2_ws/src/planning/grid_cost_map/src/temporal_ground_prior.cpp)，含双帧确认、平顶矮障死区防护、SAT 旋转足印查询、时间自适应跳变检测与可选标量卡尔曼融合），因实录精确位姿配对率尚未达 95% 验收线，主试验配置默认保持关闭（`enable_temporal_ground_prior: false`）。

---

## 3. 全局规划模块（`global_planning` / `TSHAstar`）

核心源码：[global_planning.cpp](file:///home/shelter/ros2_ws/src/planning/global_planning/src/global_planning.cpp)、[TSHAstar.cpp](file:///home/shelter/ros2_ws/src/planning/global_planning/src/planners/TSHAstar.cpp)、[discrete_point_smoother.cpp](file:///home/shelter/ros2_ws/src/planning/global_planning/src/smoothers/discrete_point_smoother.cpp)、[piecewise_jerk_smoother.cpp](file:///home/shelter/ros2_ws/src/planning/global_planning/src/smoothers/piecewise_jerk_smoother.cpp)、[live_obstacle_replan.cpp](file:///home/shelter/ros2_ws/src/planning/global_planning/src/live_obstacle_replan.cpp)。

### 3.1 改进前方案

- 接收 `/grid_cost_map/global_occupancy_grid_map` 与 `/move_base_simple/goal`，以 `TSHAstar` 为主力规划器。
- **地图预处理缺陷**：旧版 `setMap()` 在全局图已膨胀的基础上，又按 `KERNEL_SIZE=15`、`EXPANDED_K=1.3` 做二次卷积核膨胀，容易把窄通道或石墩间隙过度扩张；且非连续模式下对软/硬/未知边界的语义约束不如连续契约严格。
- **动态场景缺失**：旧版以静态 PCD 全局图单次规划为主，普通底图在路上出现临时障碍时缺乏多帧确认与全局重规划联动。

### 3.2 改进后方案详解

#### （1）连续代价地图预处理（`TSHAstar::setMap`）
- 开启 `enable_continuous_terrain: true` 后：
  - **严格保留 `1–98` 软代价**用于 A* 搜索边权；
  - 硬障碍门槛为 `99`，未知格 `-1` 映射为内部无符号 `255` 并视作不可穿越障碍；
  - **跳过旧版二次卷积核膨胀**，避免与 `grid_cost_map` 的 `0.40 m` 全局膨胀叠加；
  - 使用 OpenCV `distanceTransform` 构建障碍距离场，排除距障小于 `COLLISION_DISTANCE = 0.65 m` 的栅格，防止搜索钻入后续优化器无法展开的死胡同。

#### （2）两阶段七步求解流程（`TSHAstar::getPath`）

```mermaid
flowchart TD
    M["setMap: 连续代价解析 + 障碍距离场"] --> S1["1. generateRawNodes: 地形与转向加权 A*"]
    S1 --> S2["2. nodesToPath: 回溯原始折线并重置搜索状态"]
    S2 --> S3["3. removeRedundantPoints: DPPlus 净距保安全抽稀"]
    S3 --> S4["4. smoothPath: 4阶 B 样条平滑 + 真实起终点锚定"]
    S4 --> S5["5. optimizeDiscretePointsPath: OSQP 离散点参考线平滑"]
    S5 --> S6["6. findPathTunnel: Frenet 采样 + DP 求横向走廊 [l_min, l_max]"]
    S6 --> S7["7. optimizePiecewiseJerkPath: 分段 Jerk QP + 全折线净距复检"]
    S7 --> PUB["发布 /global_planning/path"]
```

- **第一阶段（通道搜索与参考线构建）**：
  1. **地形与转向加权 A***：支持 5 邻域（`NEIGHBOR_TYPE=1`）与欧氏启发（`HEURISTICS_TYPE=2`），单步边代价为：
     $$
     w_{\text{edge}} = d_{\text{step}} \cdot w_{\text{turn}} \cdot \exp\left(\text{cost} \times 0.01 \times K_{\text{trav}}\right)
     $$
     其中 $d_{\text{step}} \in \{1, \sqrt{2}\}$，$w_{\text{turn}} \in \{1.0, 1.4, 2.0, 3.0\}$ 分别对应直行、斜行、垂直、反斜转向，$K_{\text{trav}} = 2.0$（代价 50 的栅格比 0 代价贵约 $e^1 \approx 2.72$ 倍，自然引导“宁绕平路、不走颠路”）。
  2. **折线提取与 `DPPlus` 抽稀**：在 Douglas–Peucker 抽稀时利用障碍净距掩码逐段校验连线，避免拉直折线切入障碍。
  3. **B 样条与离散点平滑（OSQP）**：先用 4 阶 B 样条圆滑拐角并恢复连续起终点坐标，再以盒约束（`REF_BUFFER_DISTANCE = 1.0 m`）求解类似 FEM 的二次规划，目标函数权重为 `平滑 100 : 长度 1 : 偏离 50`，得到光滑参考线。
- **第二阶段（Frenet 走廊与分段 Jerk QP）**：
  4. **Frenet 采样 + DP 走廊**：沿参考线每 `0.50 m` 一层、横向 `±10.0 m` 内每 `0.50 m` 采样（起终点强制 $l=0$），综合横向偏离（`50`）、近障（`100`，预警距 `5.0 m`）、航向变化（`1000`）与参考航向差（`1`）求最优粗路径，再向两侧以 `0.30 m` 步长试探边界，形成可行横向走廊 $[l_{\min}(s), l_{\max}(s)]$。
  5. **分段 Jerk 二次规划（OSQP）**：优化每层状态 $(l_i, l'_i, l''_i)$（导数均对弧长 $s$），权重分别为 `WEIGHT_L=1`、`WEIGHT_DL=100`、`WEIGHT_DDL=1000`、`WEIGHT_DDDL=7000`、`WEIGHT_CENTER=0.6`；相邻层满足分段常 jerk 运动学连续约束：
     $$
     l'_{i+1} - l'_i = \Delta s \cdot \frac{l''_i + l''_{i+1}}{2}, \qquad
     l_{i+1} - l_i = \Delta s \cdot l'_i + \Delta s^2 \left(\frac{l''_i}{3} + \frac{l''_{i+1}}{6}\right)
     $$
     边界约束含走廊 $[l_{\min}, l_{\max}]$、$|l'| \le 2.0$ 及相对参考曲率界 $-\kappa_{\max} - \kappa_{\text{ref}} \le l'' \le \kappa_{\max} - \kappa_{\text{ref}}$（$\kappa_{\max} = 0.5\text{ m}^{-1}$）。
  6. **全折线净距复检**：求解完成后按不超过 `0.25 格`（`0.05 m`）的加密步长全线复查障碍距离场，任一处净距不足即拒绝结果。

#### （3）在线动态障碍重规划（[live_obstacle_replan.cpp](file:///home/shelter/ros2_ws/src/planning/global_planning/src/live_obstacle_replan.cpp)）
- 将前向观察区（约 `x ∈ [0.35, 4.5] m`，`|y| ≤ 1.20 m`）的局部硬障碍用扫描时刻 TF 投影到全局图。
- 采用**近 5 帧中至少 3 帧命中**确认临时硬障、**连续 3 帧地面支持清除 + 保留期届满**解除的投票机制，避免单帧噪点触发误重规划。
- 当确认的临时障碍阻断当前全局路径时触发同目标重算，并通过 `/global_planning/replan_speed_limit` 向控制层下发重规划过渡限速。

---

## 4. 局部规划模块（`local_planning` / Lattice）

核心源码：[main_lattice.cpp](file:///home/shelter/ros2_ws/src/planning/local_planning/src/main_lattice.cpp)、[core_lattice.cpp](file:///home/shelter/ros2_ws/src/planning/local_planning/src/core_lattice.cpp)、[terrain_trajectory.cpp](file:///home/shelter/ros2_ws/src/planning/local_planning/src/terrain_trajectory.cpp)、[terrain_slope.hpp](file:///home/shelter/ros2_ws/src/planning/local_planning/include/lattice_planner/terrain_slope.hpp)、[fallback_lattice.cpp](file:///home/shelter/ros2_ws/src/planning/local_planning/src/fallback_lattice.cpp)、[start_turn.cpp](file:///home/shelter/ros2_ws/src/planning/local_planning/src/start_turn.cpp)。

### 4.1 改进前方案与痛点（`enable_terrain_trajectory: false`）

1. **固定步数前推导致低速视野缩水**：旧版 `Track(path, len)` 在 `len ∈ [Pdt_len_min=80, Pdt_len_max=200]`（步长 `-10`）内按控制步数前推，步进量与当前车速成正比。低速（如 `0.3 m/s`）时即使迭代 200 步前瞻距离也远短于高速，无法提前看到前方 8–10 m 的地形变化。
2. **二值碰撞贪心选路**：`GenTrajectory()`（[core_lattice.cpp](file:///home/shelter/ros2_ws/src/planning/local_planning/src/core_lattice.cpp#L789-L815)）外层从 `200` 逐步缩短到 `80`，内层从中心偏移 `i = 0` 向左右 `±i` 依次调用 `ObsCheck()`，**只要找到第一条无碰撞路径就立即 `return`**。
   - 对 `0–50` 的颠簸路面完全无感，不会主动绕行更平整的旁路；
   - 对 `>50` 的软高代价带直接一刀切为不可通行，遇整路颠簸直接报 `Replan Failed!` 卡死。
3. **仅输出纯几何路径**：只发布 `/local_planning/pdt_path_in_map`（`nav_msgs/Path`），不生成速度剖面，也不随轨迹绑定地图时间戳。
4. **对称三圆车尾过长**：旧版三圆偏移对称分布在 `−0.325 / 0 / +0.325 m`（半径 `0.30 m`），后缘延伸至原点后方 `0.625 m`，在实车平地测试中容易被车尾近距点云或跟车观测误触发无解。

### 4.2 改进后方案详解（车速—路径一体化连续地形 Lattice）

改进后的局部规划运行于 `10 Hz` 主循环，采用**“先过安全门控 → 等弧长生成全部候选 → 逐候选算地形速度剖面 → 多目标综合选路与防抖 → 发布带速度剖面轨迹”**的闭环架构。

#### （1）前置安全门控与应急机制
- **双时钟输入鲜度检查**（`LatticeFlag()`）：同时校验消息头时间戳时龄与本机接收经过时间（`odom_timeout_sec=0.5 s`、`map_timeout_sec=0.5 s`、`tf_timeout_sec=1.5 s`）。
- **INS 短时断流回退**（[fallback_lattice.cpp](file:///home/shelter/ros2_ws/src/planning/local_planning/src/fallback_lattice.cpp)）：开启 `enable_ins_gap_fallback: true` 时，若 INS 里程计短暂中断或航向失锁，在满足连续 NDT 位姿、地图与底盘轮速有效条件下，发布带有限租约（以已确认 INS 状态为基准最长约 `2 s`）的 `NavigationFallback` 许可，允许控车侧降速至 `0.5 m/s` 维持安全通行；租约耗尽立即切 `BLOCKED`。
- **前方紧急停车扫掠与锁存停车**（[core_lattice.cpp](file:///home/shelter/ros2_ws/src/planning/local_planning/src/core_lattice.cpp#L116-L303)）：
  - 在选路前先判断“此刻立即制动，前圆沿当前运动弧线是否会撞上前方硬格”，前圆扫掠距离模型为：
    $$
    \text{extra} = R_{\text{obs}} \cdot \text{clamp}\!\left(\frac{v - 0.45}{0.35},\, 0,\, 1\right), \qquad
    d_{\text{sweep}} = \text{extra} + v \cdot (0.30 + t_{\text{scan\_age}}) + \frac{v^2}{2 \times 2.0}
    $$
    采样上限 `4.5 m`、步长 `≤ 0.10 m`、额外圆边余量 `0.08 m`。
  - 一旦触发紧急停车即进入**锁存状态**，不会因下一帧雷达偶发无回波就误松刹车；默认需新目标解除（自动恢复开关默认关闭）。

#### （2）等弧长候选生成与短前缀缝合
1. **平行偏移参考簇（`LocalPathOffset`）**：沿截取的局部全局参考线法向生成 $2 \times 21 + 1 = 43$ 条平行偏移参考线（`OFFSET_DIS = 0.40 m`，覆盖 `±8.40 m`），对内弯半径小于偏移量导致的折返点执行修剪与弧长三次拟合。
2. **短前缀轨迹缝合（`ComputeStitchPlan`）**：开启 `enable_trajectory_stitching: true` 时，若当前位姿距上一周期轨迹 `≤ 0.25 m` 且航向差 `≤ 0.25 rad`，沿旧轨迹截取约 $\max(0, u) / \text{RATE}$ 长度的无碰撞短前缀作为起点锚点，再从锚点继续前推，显著抑制相邻周期的起始曲率跳变。
3. **等弧长运动学前推（`TrackByArcLength` / `PredictPath`）**：对全部 43 条参考线统一以纯跟踪简化运动学按**恒定弧长步长 $\Delta s \le 0.10\text{ m}$** 积分至前瞻距离 $L_{\text{pred}} = 10.0\text{ m}$：
   $$
   x_{k+1} = x_k + \Delta s \cos\psi_k,\quad
   y_{k+1} = y_k + \Delta s \sin\psi_k,\quad
   \psi_{k+1} = \psi_k + \Delta s \cdot \frac{\omega_{\text{cmd}}}{u_{\text{cmd}}}
   $$
   其中预瞄距 $L_d = \text{PRE\_DIS} + u_{\text{weight}} \cdot u$（`2.0 m + 0.35·u`），角速度限幅 `W_MAX = 0.30 rad/s`。无论车速快慢，所有候选均在统一的 `10 m` 空间视野内公平比较。

#### （3）核心：`EvaluateTerrain()` 七步地形风险与速度剖面计算
对每条候选轨迹逐点执行以下七步（[terrain_trajectory.cpp](file:///home/shelter/ros2_ws/src/planning/local_planning/src/terrain_trajectory.cpp#L10-L231)）：

1. **三圆足印碰撞筛选（含 12-09 非对称后圆）**：
   - 沿车体纵轴在 `[-rear_collision_circle_spacing, 0, +collision_circle_spacing]` 布置 3 个半径 `OBS_DIS = 0.30 m` 的圆（连续地形试验配置中后圆偏移已由 `0.325 m` 调整为 `0.12 m`，后缘由 `-0.625 m` 收至 `-0.42 m`）。
   - 任一重叠栅格代价 $\ge 99$ 或 `FootprintBlocked` 为真 → **整条候选直接淘汰**。
2. **Top-20% 尾部地形风险（防均值稀释）**：
   - 对足印覆盖的全部已知非硬格（`0–98`）统计直方图，取最高 $n_{\text{tail}} = \lceil n_{\text{known}} / 5 \rceil$ 个栅格的归一化均值作为该点风险 $c_i \in [0, 1]$：
     $$
     c_i = \frac{1}{98 \cdot n_{\text{tail}}} \sum_{\text{top } 20\%} \text{cost}_k
     $$
   - 既防止大片 `0` 分平地把局部尖刺/沟槽稀释，也避免单点噪点主导整条曲线。
3. **未知格限速**：
   - 主工作区连续版：足印触及任一未知格（`-1`）即标记 `unknown_i = true`，对该点施加 $v_{\text{unknown}} = 0.30\text{ m/s}$ 上限。
   - *（隔离版 v2 候选）*：改按未知占比 $q = N_{\text{unknown}} / N_{\text{total}}$ 处理，$q \ge 0.25$ 时压至 `0.30 m/s`，否则线性混合。
4. **方向坡度分解与约束**（[terrain_slope.hpp](file:///home/shelter/ros2_ws/src/planning/local_planning/include/lattice_planner/terrain_slope.hpp)）：
   - 当局部法向图层时间戳有效时，将单位法向 $(n_x, n_y, n_z)$ 按轨迹航向 $\phi$ 分解为纵向俯仰角 $\theta$（上坡为正）与侧倾角 $\gamma$：
     $$
     \theta = \arcsin\!\left(-\frac{n_x \cos\phi + n_y \sin\phi}{\|n\|}\right), \qquad
     \gamma = \arcsin\!\left(\frac{n_x \sin\phi - n_y \cos\phi}{\|n\|}\right)
     $$
   - 三圆取最不利值：若 $|\gamma| > 15^\circ$ 或 $|\theta| > 20^\circ$ 直接淘汰候选；
   - 侧倾折减可用横向加速度：$a_{\text{lat,eff}} = \max\!\left(0.05,\ a_{\text{lat,base}} \cdot g_i \cdot \max(0.15,\ 1 - (\gamma / \gamma_{\max})^2)\right)$；
   - 超过 `5°` 死区后，侧倾最多将巡航上限折减 `60%`，下坡最多折减 `55%`；
   - 上坡有效加速度与下坡有效减速度实时随重力分量折减：
     $$
     a_{\text{eff}} = a_+ \cdot \max\!\left(0.30,\ 1 - \frac{9.81 \sin\theta}{a_{\text{climb,ref}}}\right), \qquad
     d_{\text{eff}} = a_- \cdot \max\!\left(0.25,\ 1 + \frac{9.81 \sin\theta}{a_{\text{brake,ref}}}\right)
     $$
5. **单点静态安全速度上限**：
   - 记等效附着衰减因子 $g_i = 1 - \alpha c_i$（$\alpha = 0.85$），结合轨迹曲率 $\kappa_i$ 得：
     $$
     v_{\text{limit},i} = \min\!\left(v_{\text{cruise}} \cdot g_i,\quad v_{\text{slope},i},\quad \sqrt{\frac{a_{\text{lat,eff}}}{\max(|\kappa_i|, 10^{-4})}},\quad v_{\text{unknown}}\text{ (若触及未知)}\right)
     $$
   - 若开启可选开关 `terrain_optimal_speed_allocation`（试验默认关闭），且 $c_i > 0.15$，额外叠加速度-风险最优点 $v^* = \sqrt[3]{\frac{w_t v_{\text{cruise}}^2}{2 w_r c_i}}$。
6. **执行与地图延迟前移预瞄**：
   - 计算总延迟 $\tau = t_{\text{reaction}} + \text{clamp}(t_{\text{now}} - t_{\text{map}}, 0, t_{\text{map\_timeout}})$（默认 $t_{\text{reaction}} = 0.30\text{ s}$）。
   - 开启 `terrain_envelope_delay_preview: true` 时，先沿程估算加速包络速度 $v_{\text{env},i}$，将前方 $[s_i,\ s_i + v_{\text{env},i} \tau]$ 区间内的最低静态限速提前映射到点 $i$；关闭该开关时退化为基于当前车速的 $O(N)$ 单调队列固定前移距离 $d_{\text{delay}} = v_{\text{now}} \tau$。
7. **双向动力学速度剖面扫描**：
   - **前向加速扫描**（$a_+ = 0.5\text{ m/s}^2$）：$v_i \leftarrow \min\!\left(v_i,\ \sqrt{v_{i-1}^2 + 2 a_{\text{eff},i} \Delta s_i}\right)$；
   - **后向制动预瞄**（$a_- = 0.4\text{ m/s}^2$）：$v_{i-1} \leftarrow \min\!\left(v_{i-1},\ \sqrt{v_i^2 + 2 d_{\text{eff},i} \Delta s_i}\right)$。
   - **手算示例**：若某点 10 个已知格最高两格为 `49, 35`，则 $c_i = (49+35)/(2\times 98) = 0.429$，仅地形即把 `0.80 m/s` 巡航压至约 `0.51 m/s`；若前方 `0.20 m` 处存在 `0.30 m/s` 未知限速且有效减速度 `0.40 m/s²`，后向扫描会把前一点上限进一步压至 $\sqrt{0.30^2 + 2\times 0.40\times 0.20} = 0.50\text{ m/s}$，从而实现**入区前提前平稳降速**。

#### （4）进度门槛、弯道弧长修正与多目标选路
- **防“短圈作弊”与急弯外侧补偿**：
  - 要求候选沿参考线推进量 $\Delta s_{\text{ref}} \ge s_{\min} = \max(0,\ \min(s_{\text{rem}}, 0.9 L_{\text{pred}}) - 0.5)$。
  - 在急弯中，外侧平行偏移 $d$ 走完 $10\text{ m}$ 弧长对应的中心线推进量天然偏短，引入平行曲线补偿 $s_{\text{outside}} = -d_{\text{reached}} \cdot (\phi_{\text{end}} - \phi_{\text{start}})$，满足 $\Delta s_{\text{ref}} > 0$ 且 $\Delta s_{\text{ref}} + s_{\text{outside}} \ge s_{\min}$ 即视为覆盖完整视野；仅当所有完整视野候选皆失败时，才允许向前推进且不回退的短路径兜底。
- **综合代价函数**（记速度比 $r_i = v_i / v_{\text{cruise}}$）：
  $$
  J_{\text{profile}} = \sum_{i=1}^{N-1} \Delta s_i \left(
  \frac{w_t}{\max(v_i, 0.05)}
  + w_r c_i r_i^2
  + w_u \mathbb{I}(\text{unknown}_i) r_i
  + w_{\text{clr}} \left(\frac{\max(0, m_{\text{clr}} - d_{\text{clr},i})}{m_{\text{clr}}}\right)^2
  + w_\kappa \kappa_i^2
  + w_{\text{roll}}\!\left(\frac{\gamma_i}{\gamma_{\max}}\right)^2
  + w_{\text{pitch}}\!\left(\frac{\max(\theta_{\text{up},i}, -\theta_{\text{dn},i})}{\theta_{\max}}\right)^2
  \right)
  $$
  按比较距离归一化后，叠加横向偏离、换档惩罚与轨迹一致性：
  $$
  J_{\text{total}} = J_{\text{profile}} \cdot \frac{\max(0.1,\ \min(s_{\text{rem}}, L_{\text{pred}}))}{\max(0.1,\ \Delta s_{\text{ref}})}
  + w_{\text{off}} |d_{\text{off}}|
  + w_{\text{sw}} |d_{\text{off}} - d_{\text{prev}}|
  + w_{\text{cons}} \cdot \text{Dev}_{L2}(\text{cand}, \text{prev})
  $$
  - 若上一周期偏移档仍可行且视野类型相同，施加 `terrain_switch_hysteresis = 0.08` 迟滞门槛（新候选改善不足 8% 时保持旧档），有效抑制左右摇摆。

#### （5）大角度起步与旁路软限速
- **起步转向弧（[start_turn.cpp](file:///home/shelter/ros2_ws/src/planning/local_planning/src/start_turn.cpp)）**：可选功能；当新目标近端参考线与车头夹角 $\ge 90^\circ$ 且车近乎静止时，用 6 种候选半径的 Dubins 前进曲线生成无碰接入弧，避免原地硬扭。
- **旁路障碍软限速**：独立发布 `/local_planning/obstacle_speed_limit`，前方近障提前降速、侧后近障维持约 `0.40 m/s` 会车限速（*隔离 v4 候选已将其侧后走廊由半宽 `1.20 m` / 后界 `-0.625 m` 收窄至 `0.60 m` / `-0.42 m`，实录复算 `≤0.405 m/s` 限速帧由 `72.2%` 降至 `22.7%` 且前向 3 m 触发不变*）。

---

## 5. 跟踪控制模块（`control/tracking` + 底盘保护）

核心源码：[path_follow.h](file:///home/shelter/ros2_ws/src/control/tracking/include/tracking/path_follow.h)、[lqr_solver.hpp](file:///home/shelter/ros2_ws/src/control/tracking/include/tracking/lqr_solver.hpp)、[sub_path_follow.cpp](file:///home/shelter/ros2_ws/src/control/tracking/src/sub_path_follow.cpp)、[core_path_follow.cpp](file:///home/shelter/ros2_ws/src/control/tracking/src/core_path_follow.cpp)、[pub_path_follow.cpp](file:///home/shelter/ros2_ws/src/control/tracking/src/pub_path_follow.cpp)。

### 5.1 改进前方案与问题

- **纯几何输入**：仅订阅 `/local_planning/pdt_path_in_map`（`nav_msgs/Path`），按固定 `desired_speed = 2.0 m/s`、`Linear_max = 2.0 m/s`、`Angular_max = 1.0 rad/s` 驱动 LQR。
- **缺少地形速度与鲜度闭环**：无法感知局部规划所依据的代价地图是否已过期或断流；一旦局部地图停更而轨迹尚未超时，控制器可能继续按旧路径高速行驶。
- **单帧闪现易致骤刹与欠转向**：若直接把瞬时低速目标（如 `0.30 m/s`）同时喂给 LQR 前馈却对发布线速另做斜坡限幅，会导致弯道前馈角速度骤降与发布线速失配。

### 5.2 改进后方案详解

#### （1）规划—控制接口演进
根据参数开关自动切换订阅链路（[sub_path_follow.cpp](file:///home/shelter/ros2_ws/src/control/tracking/src/sub_path_follow.cpp#L67-L83)）：
- 改进前：`nav_msgs/Path`（`/local_planning/pdt_path_in_map`）
- 改进阶段 1：`SpeedLimitedPath`（`/local_planning/speed_limited_path`：路径 + `map_stamp` + 标量 `target_speed_mps`）
- 改进阶段 2（当前试验默认 `enable_terrain_speed_profile: true`）：[`SpeedProfiledPath.msg`](file:///home/shelter/ros2_ws/src/common/msg/SpeedProfiledPath.msg)（`/local_planning/speed_profiled_path`）：
  ```text
  nav_msgs/Path path                # map 系局部轨迹（header.stamp 绑定任务 goal_stamp）
  builtin_interfaces/Time map_stamp # 生成该轨迹所依据的局部代价地图时间戳
  float64 target_speed_mps          # 起始点动力学可行目标车速
  float32[] profile_s               # 与 path.poses 一一对齐的弧长序列 (m)
  float32[] profile_speeds_mps      # 逐点速度剖面 (m/s)
  float32[] profile_curvatures      # 逐点有符号曲率 (1/m)
  ```
- 接收时严格校验 `goal_stamp` 一致性、`map_stamp` 合法性与单调性（不接受倒流或超过 `terrain_map_timeout_sec = 0.5 s` 的旧图）、以及 `profile_s` 与几何路径总长偏差 `≤ 0.05 m`。

#### （2）四态安全状态机与输入门控（`CallbackFlag()`）
控制器维护 `WAITING`、`TRACKING`、`BLOCKED`、`REACHED` 四种状态，在每个 `20 Hz` 周期首部依次核查：
1. 是否已收到带有效时间戳的目标且未到达 `d_stop = 1.0 m` 终止圈；
2. 里程计（`0.5 s`）、`map → veh` TF（`1.5 s`）、NDT 定位（`1.5 s`）及轨迹（`1.0 s`）的双时钟鲜度；
3. 开启 `enable_ins_gap_fallback` 时，经 `SelectPlannerNavigationMode()` 校验 `NavigationFallback` 许可租约（`kPlannerLease = 0.20 s`），INS 断流期间无缝切换至规划器下发的 NDT 位姿并触发 `ins_gap_speed_limit_mps = 0.5 m/s` 限速；
4. 开启 `enable_terrain_trajectory` 时，额外校验 `terrain_map_stamp_` 鲜度（`0.5 s`），地图断流实测 **550 ms** 内切换 `BLOCKED`、发零速并拉起 `/brake = true`。

#### （3）多源速度上限仲裁与 `TerrainSpeedCeiling()`
在 `ComputeLqrCommand()` 中，先将当前位姿投影到局部轨迹最近线段得到当前弧长 `station` 与横向误差 `lateral_error`，调用 `InterpolateTerrainProfileSpeed(station)` 线性插值出当前位置的地形目标速度 `active_terrain_target_speed_mps_`，随后按以下优先级链依次收紧参考线速 $v$：
1. `LinearMax`：$\min(\text{desired\_speed}, \text{Linear\_max})$（试验 `0.8 m/s`）
2. `ObstacleApproach`：旁路障碍软限速 `/local_planning/obstacle_speed_limit`（开启恢复时支持连续 3 帧清空后按 `0.4 m/s²` 缓释）
3. `ReplanHold`：全局重规划过渡限速 `/global_planning/replan_speed_limit`
4. **`TerrainPreview`**：统一地形速度上限 `TerrainSpeedCeiling()`：
   $$
   v_{\text{terrain\_cap}} = \max\!\left(v_{\text{terrain\_target}}(s),\quad v_{\text{last\_pub}} - \frac{\max(a_{\text{decel}},\ a_{\text{terrain\_decel}})}{\text{RATE}}\right)
   $$
   其中 $a_{\text{terrain\_decel}} = 1.2\text{ m/s}^2$、$\text{RATE} = 20\text{ Hz}$，每周期最多平滑降速 `0.06 m/s`，杜绝单帧未知闪现引发急刹；且 **`ComputeLqrCommand()` 与 `PubCmd()` 共同调用同一函数**，彻底消除弯道闪现时前馈速度与发布速度失配导致的欠转向扰动。
5. `InsGapSpeedCap`：INS 回退限速（`0.5 m/s`）
6. `StoppingDistance`：$\sqrt{2 a_{\text{decel}} \cdot \min(s_{\text{rem}}, d_{\text{goal}})}$
7. `CurveSpeedPreview`：沿剩余路径反向传播前方弯道稳态转弯速度（结合 `SteeringGain` 二分求解），提前在入弯前按 $a_{\text{decel}}$ 减速
8. `Curvature`：低通滤波曲率 $\bar{\kappa}_k = 0.8 \kappa_k + 0.2 \bar{\kappa}_{k-1}$ 对应的角速度上限 $\omega_{\max} / |\bar{\kappa}_k|$

#### （4）大角度对准与离散时间 Riccati LQR 求解器（[lqr_solver.hpp](file:///home/shelter/ros2_ws/src/control/tracking/include/tracking/lqr_solver.hpp)）
- **单步前瞻参考点**：取 `target_s = min(s_end, station + v·dt)`（`dt = 0.05 s`），避免老式 PID 多米预瞄在急弯切内角。
- **大角度原地对准分支**：当 $|\Delta\psi| > \text{alignment\_threshold} = 0.6\text{ rad}$ 时，直接输出 `v = 0`、`ω = 1.5 · Δψ` 原地对准。
- **LQR 线性化模型与控制律**：
  在参考位姿 $(x_r, y_r, \psi_r)$ 与前馈输入 $u_{\text{ff}} = [v_r,\ v_r \bar{\kappa}]^\top$ 处对差速运动学离散线性化（世界坐标误差 $e = [x - x_r,\ y - y_r,\ \text{wrap}(\psi - \psi_r)]^\top$）：
  $$
  A = \begin{bmatrix} 1 & 0 & -v_r \sin\psi_r \Delta t \\ 0 & 1 & v_r \cos\psi_r \Delta t \\ 0 & 0 & 1 \end{bmatrix}, \qquad
  B = \begin{bmatrix} \cos\psi_r \Delta t & 0 \\ \sin\psi_r \Delta t & 0 \\ 0 & \Delta t \end{bmatrix}
  $$
  权重矩阵 $Q = \text{diag}(2.0, 2.0, 3.0)$、$R = \text{diag}(7.0, 4.0)$，迭代求解离散代数 Riccati 方程（最多 2000 次、容差 `0.005`，`LDLT` 正定校验）：
  $$
  P_{k+1} = Q + A^\top P_k A - A^\top P_k B (R + B^\top P_k B)^{-1} B^\top P_k A
  $$
  收敛后输出：
  $$
  u = u_{\text{ff}} - (R + B^\top P B)^{-1} B^\top P A \cdot e
  $$
  若求解器未收敛或出现非有限值，立即切入 `BLOCKED` 保护停车。

#### （5）发布级硬限幅、转向线速衰减与诊断埋点（[pub_path_follow.cpp](file:///home/shelter/ros2_ws/src/control/tracking/src/pub_path_follow.cpp)）
在 `PubCmd()` 中对 LQR 输出施加最终执行保护：
1. **角速度与角加速度限幅**：$|\omega| \le 0.30\text{ rad/s}$、$|\Delta\omega| \le a_{\omega,\max} / 20$（全局重规划切换后 `1.0 s` 内角加速度收紧至 `≤ 0.30 rad/s²`）；
2. **转弯线速度线性衰减（`SteeringLinearAttenuation`）**：当 $|\omega|$ 从 `w_threshold_gentle_turn = 0.15 rad/s` 增至 `w_threshold_sharp_turn = 0.25 rad/s` 时，线速度平滑衰减至 `turn_linear_limit = 0.10 m/s`；
3. **线加减速斜坡与硬顶复核**：施加 `max_acceleration = 0.5 m/s²`、`max_deceleration = 0.4 m/s²` 斜坡，再依次复核 `SteeringHardCap`、`ReplanHold`、`ObstacleApproach`、`TerrainSpeedCeiling`、`InsGapSpeedCap`；
4. **全链路诊断埋点**：发布 `/tracking/metrics` JSON，含横向误差、航向误差、曲率、目标/发布速度以及 **19 种限速归因位掩码**（`limit_reasons`），便于一键定位“究竟是哪一层压低了车速”；
5. **底盘层看门狗与高频轮速**：`scout_mini_base` 保持 `0.25 s` 命令超时与 `0.30 s` 状态超时保护；试验配置将轮速反馈周期由 `0.10 s` 提升至 `0.04 s`（`25 Hz`）供局部规划使用，`/chassis/state` 维持 `10 Hz`。
6. **隔离演进候选（v3 滑移整形）**：针对四轮滑移小车低角速度死区与转向阻力，隔离分支在 LQR 正常输出后增加连续死区+增益整形 $\omega' = \text{sign}(\omega)\cdot\max(0, |\omega| - d)\cdot g$（候选 `d=0.03 rad/s, g=1.6`），尚待实车闭环验证。

---

## 6. 改进前后核心参数对照表

| 模块 | 参数名 | 改进前（[scout_mini_navigation.yaml](file:///home/shelter/ros2_ws/src/common/config/scout_mini_navigation.yaml)） | 改进后（[scout_mini_continuous_trial.yaml](file:///home/shelter/ros2_ws/src/common/config/scout_mini_continuous_trial.yaml)） | 隔离回放候选（v2–v4） | 工程说明 |
| :--- | :--- | :---: | :---: | :---: | :--- |
| `lidar_preprocess` | `ground_voxel_leaf_size` | `0.60 m`（默认） | `0.22 m` | `0.22 m` | 细化地面点云，压降近场盲区 |
| `lidar_preprocess` | `publish_legacy_ndt_cloud` | `false` | `true` | `true` | 保留独立 `0.60 m` 粗流给 NDT |
| `grid_cost_map` | `enable_continuous_terrain` | `false` | `true` | `true` | 连续代价总开关 |
| `grid_cost_map` | `terrain_height_dead_m` / `lethal_m` | 无（二值） | `0.06 m` / `0.15 m` | `0.03 m` / `0.15 m` | 软代价起点与硬障门槛（待实车标定） |
| `grid_cost_map` | `terrain_reliable_scan_input` / `tf_wait` | `false` / `0` | `true` / `0.10 s` | `true` / `0.10 s` | 消除丢帧并精确对齐扫描 TF |
| `grid_cost_map` | `enable_temporal_ground_prior` | `false` | `false`（window `8.0 s`） | `true`（`15 s / 2 s`） | 定位配对率 ≥95% 前默认关闭 |
| `global_planning` | `enable_continuous_terrain` | `false` | `true` | `true` | 保留 `1–98` 软代价、跳过二次核膨胀 |
| `global_planning` | `COLLISION_DISTANCE` / `TRAV_COST_K` | `0.65 m` / `2.0` | `0.65 m` / `2.0` | `0.65 m` / `2.0` | 搜索净距与地形指数权重 |
| `local_planning` | `enable_terrain_trajectory` | `false` | `true` | `true` | 启用车速—路径一体化 Lattice |
| `local_planning` | `terrain_prediction_length_m` | 固定步数 80–200 | `10.0 m` | `10.0 m` | 等弧长统一前瞻距离 |
| `local_planning` | `collision_circle_spacing` / `rear_*` | `0.325 m` / 对称 `0.325 m` | `0.325 m` / **`0.12 m`** | `0.325 m` / `0.12 m` | 后圆前收，直行后缘 `-0.625 → -0.42 m` |
| `local_planning` | `terrain_cruise_speed_mps` / `unknown` | 无（固定 2.0） | `0.80 m/s` / `0.30 m/s` | `0.80 m/s` / 比例阈值 `0.25` | 试验保守巡航与未知区限速 |
| `local_planning` | `terrain_reaction_time_sec` | 无 | `0.30 s` | `0.42 s` | 执行延迟前移补偿 |
| `local_planning` | `terrain_acceleration` / `deceleration` | 无 | `0.50` / `0.40 m/s²` | `0.50` / `0.40 m/s²` | 速度剖面双向加减速约束 |
| `local_planning` | `enable_terrain_slope_constraints` | `false` | `true`（`15° / 20°`） | `true` | 侧倾/俯仰硬限与降速折减 |
| `local_planning` | `U_MIN` / `W_MAX` | `0.50 m/s` / `0.55 rad/s` | `0.20 m/s` / `0.30 rad/s` | `0.20 m/s` / `0.30 rad/s` | 匹配试验低速与转向能力 |
| `path_follow` | `enable_terrain_speed_profile` | `false` | `true` | `true` | 订阅逐点速度剖面并插值 |
| `path_follow` | `terrain_map_timeout_sec` / `decel_limit` | 无 | `0.50 s` / `1.20 m/s²` | `0.50 s` / `1.20 m/s²` | 断流制动与防闪现降速斜坡 |
| `path_follow` | `desired_speed` / `Linear_max` / `Angular_max` | `2.0` / `2.0` / `1.0` | `0.8` / `0.8` / `0.3` | `0.8` / `0.8` / `0.3` | 试验安全限幅 |
| `path_follow` | `w_threshold_gentle` / `sharp` / `turn_linear` | `0.55` / `0.90` / `0.50` | `0.15` / `0.25` / `0.10` | `0.22` / `0.30` / `0.25` | 转弯线速衰减区间 |
| `scout_mini_base` | `feedback_period_sec` | `0.10 s`（10 Hz） | `0.04 s`（25 Hz） | `0.04 s` | 提高轮速反馈频率供局部规划使用 |

---

## 7. 离线验证结果摘要与当前工程边界

### 7.1 已完成的离线验证成效

1. **旧链路零侵入兼容**：S1–S4 共 **2,219 帧**控制状态/速度/位姿逐帧一致；自动净空 4 张全局 + 16 张局部栅格字节一致；NDT 粗点云单/多雷达 12/12 帧 SHA-256 一致。
2. **合成闭环与路线对比（S1–S4，含 `0.30 s` 延迟）**：
   - 旧链路在必经高代价带（S2）、未知带（S3）、软硬混合区（S4）全部卡死；
   - 改进 Lattice 全部通关且耗时较隔离对照的 Nav2 MPPI 缩短 **20%–48%**，规划 P95 约 **2.8–9.3 ms**；
   - S3 未知带 180 个接触样本 **0 超速**（严格压在 `0.30 m/s`）；单帧未知闪现线速仅微降 `1.29 → 1.23 m/s` 且不拉刹；地图断流 **550 ms** 内安全制动；横向封堵当周期即刻停车。
3. **实录包地图与非对称后圆收益**：
   - 14:20 与 14:11 两份实录包在可靠输入 + 细体素 + 加固版时序补证下，近场未知中位数由 **~80%** 降至 **21.8% / 15.7%**，回放丢帧降至 **0**；
   - 12-09 平地录包（`stage4_w2_flat_20261209_1030`）启用非对称后圆 `0.12 m` 后，行驶段空 `SpeedProfiledPath` 由 **32/562** 降至 **3/561**，26–33.5 s 区间由 `7/75` 降至 `0/75`。

### 7.2 当前遗留问题与上车前放行边界

- **P0｜定位与后圆实车核验**：实录精确位姿配对率为 **87.5% / 84.4%**（未达 `95%` 验收线），时序补证保持关闭；非对称后圆 `0.12 m` 尚未完成真实车体轮廓/转向扫掠/无人软靶近距制动闭环验收。
- **P1｜平地录包遗留现象**：行驶段仍有高比例 `0.30 m/s` 未知限速（`553/561` 帧）、局部路径偏离后归中不足（偏移档切换频繁）以及全局重规划消息空窗约 `0.36 s`，需按单变量 A/B 分别验证。
- **P2｜Stage 4 实车物理标定**：高差死区/致命阈值（`0.06 / 0.15 m` vs 候选 `0.03 / 0.18–0.20 m`）、实车制动距离与执行延迟、颠簸路面在线建图 Z 轴漂移均需结合受控场地实测最终定型。

---

## 8. 源码与关联文档索引

- **配置文件**：[scout_mini_navigation.yaml](file:///home/shelter/ros2_ws/src/common/config/scout_mini_navigation.yaml) · [scout_mini_continuous_trial.yaml](file:///home/shelter/ros2_ws/src/common/config/scout_mini_continuous_trial.yaml)
- **公共消息与契约**：[terrain_cost.hpp](file:///home/shelter/ros2_ws/src/common/include/common/terrain_cost.hpp) · [SpeedLimitedPath.msg](file:///home/shelter/ros2_ws/src/common/msg/SpeedLimitedPath.msg) · [SpeedProfiledPath.msg](file:///home/shelter/ros2_ws/src/common/msg/SpeedProfiledPath.msg)
- **代价地图**：[build_cost_map_core.cpp](file:///home/shelter/ros2_ws/src/planning/grid_cost_map/src/build_cost_map_core.cpp) · [local_terrain_geometry.h](file:///home/shelter/ros2_ws/src/planning/grid_cost_map/include/grid_cost_map/local_terrain_geometry.h) · [front_obstacle_layer.h](file:///home/shelter/ros2_ws/src/planning/grid_cost_map/include/grid_cost_map/front_obstacle_layer.h) · [temporal_ground_prior.cpp](file:///home/shelter/ros2_ws/src/planning/grid_cost_map/src/temporal_ground_prior.cpp)
- **全局规划**：[global_planning.cpp](file:///home/shelter/ros2_ws/src/planning/global_planning/src/global_planning.cpp) · [TSHAstar.cpp](file:///home/shelter/ros2_ws/src/planning/global_planning/src/planners/TSHAstar.cpp) · [discrete_point_smoother.cpp](file:///home/shelter/ros2_ws/src/planning/global_planning/src/smoothers/discrete_point_smoother.cpp) · [piecewise_jerk_smoother.cpp](file:///home/shelter/ros2_ws/src/planning/global_planning/src/smoothers/piecewise_jerk_smoother.cpp) · [live_obstacle_replan.cpp](file:///home/shelter/ros2_ws/src/planning/global_planning/src/live_obstacle_replan.cpp)
- **局部规划**：[core_lattice.cpp](file:///home/shelter/ros2_ws/src/planning/local_planning/src/core_lattice.cpp) · [terrain_trajectory.cpp](file:///home/shelter/ros2_ws/src/planning/local_planning/src/terrain_trajectory.cpp) · [terrain_slope.hpp](file:///home/shelter/ros2_ws/src/planning/local_planning/include/lattice_planner/terrain_slope.hpp) · [fallback_lattice.cpp](file:///home/shelter/ros2_ws/src/planning/local_planning/src/fallback_lattice.cpp) · [start_turn.cpp](file:///home/shelter/ros2_ws/src/planning/local_planning/src/start_turn.cpp)
- **跟踪控制**：[path_follow.h](file:///home/shelter/ros2_ws/src/control/tracking/include/tracking/path_follow.h) · [lqr_solver.hpp](file:///home/shelter/ros2_ws/src/control/tracking/include/tracking/lqr_solver.hpp) · [sub_path_follow.cpp](file:///home/shelter/ros2_ws/src/control/tracking/src/sub_path_follow.cpp) · [core_path_follow.cpp](file:///home/shelter/ros2_ws/src/control/tracking/src/core_path_follow.cpp) · [pub_path_follow.cpp](file:///home/shelter/ros2_ws/src/control/tracking/src/pub_path_follow.cpp)
- **关联工程报告**：[SCOUT_MINI_Lattice连续代价与车速路径一体化改造汇报_2026-12-04.md](file:///home/shelter/ros2_ws/docs/SCOUT_MINI_Lattice%E8%BF%9E%E7%BB%AD%E4%BB%A3%E4%BB%B7%E4%B8%8E%E8%BD%A6%E9%80%9F%E8%B7%AF%E5%BE%84%E4%B8%80%E4%BD%93%E5%8C%96%E6%94%B9%E9%80%A0%E6%B1%87%E6%8A%A5_2026-12-04.md) · [平地局部规划修复进展与遗留问题交接_2026-12-09.md](file:///home/shelter/ros2_ws/docs/%E5%B9%B3%E5%9C%B0%E5%B1%80%E9%83%A8%E8%A7%84%E5%88%92%E4%BF%AE%E5%A4%8D%E8%BF%9B%E5%B1%95%E4%B8%8E%E9%81%97%E7%95%99%E9%97%AE%E9%A2%98%E4%BA%A4%E6%8E%A5_2026-12-09.md) · [SCOUT_MINI_全局规划与改进Lattice从零学习指南_2026-12-10.md](file:///home/shelter/ros2_ws/docs/SCOUT_MINI_%E5%85%A8%E5%B1%80%E8%A7%84%E5%88%92%E4%B8%8E%E6%94%B9%E8%BF%9BLattice%E4%BB%8E%E9%9B%B6%E5%AD%A6%E4%B9%A0%E6%8C%87%E5%8D%97_2026-12-10.md)
