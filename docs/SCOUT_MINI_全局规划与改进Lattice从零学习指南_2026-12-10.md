# SCOUT MINI：全局规划与改进 Lattice 从零学习指南

**阅读对象**：第一次接触机器人路径规划，想弄懂这台车为什么绕、为什么慢、为什么停的人。懂一点直角坐标就能开始；看到公式时，可以先看下方算例。

> [!IMPORTANT]
> 本文讲两个不同层面的实现：**主工作区源码**中的连续地形实验方案，以及**隔离版 v2–v4**中的候选改进。主工作区有代码不等于车上正在运行；隔离版通过回放也不等于已经部署。下文数值若未另注，来自[连续地形实验配置](file:///home/shelter/ros2_ws/src/common/config/scout_mini_continuous_trial.yaml)，不是所有启动方式的默认值。

**建议读法**：先读第 1 章画出系统，再读第 3 章理解路线从哪来，重点读第 4 章的速度剖面算例；最后用第 7 章的方法回放一段数据。第 2、5、6 章适合对照查阅。

---

## 第一章｜全景：从「看到路」到「开过去」

### 1.1 一辆车，一条园区路

假设目标在 30 m 外，中间要左拐；拐弯前有一排石墩，右边有低矮路缘，路面还有一些碎石。

| 模块 | 它回答什么 | 它不回答什么 |
|---|---|---|
| 定位 | 我现在位于地图上的哪个位置、朝哪边？ | 从哪边绕过石墩？ |
| 代价地图 | 哪些地方已知可考虑通行、哪些未观测、哪些有障碍或地形代价？ | 最终走哪条线？ |
| 全局规划 | 从起点到目标总体走哪一侧，经过哪个通道？ | 当前这一秒怎么操纵底盘？ |
| 局部规划 | 基于当前姿态和新观测，接下来这一段怎样走、每处多快？ | 在更远的路网里该选哪条路？ |
| 跟踪和底盘 | 如何用此刻的 `v` 和 `ω` 逼近选中轨迹，并在输入失效时停止？ | 路面是否可越过？ |

只用全局线，路上临时出现的障碍和颠簸不会自动按机会处理；只用局部规划，车可能绕进近处看似可走、远处没有出口的通道；只给定一条路径而没有跟踪器，则没有从位置误差到电机指令的闭环。

```mermaid
flowchart LR
    L["RS-Fairy 雷达"] --> P["点云预处理"]
    I["DETA100 惯导"] --> N["INS 与 NDT 定位"]
    P --> N
    P --> M["grid_cost_map"]
    A["已保存 PCD"] --> M
    A --> N
    N -->|TF| M
    M -->|全局栅格| G["全局 TSHAstar"]
    Q["任务目标"] --> G
    Q --> T["tracking：LQR"]
    N -->|位姿与里程计| S["局部 Lattice"]
    N --> T
    G -->|全局路线| S
    M -->|实时局部栅格与地形层| S
    M -->|可选实时障碍观测| G
    S -->|带速度剖面的路径与导航状态| T
    T -->|cmd_vel 与 brake| C["scout_mini_base：CAN"]
    C -->|实测轮速| S
```

### 1.2 三组容易混的术语

**坐标系。** `map` 是地图参考系，目标和全局路径通常在这里；`odom` 是 TF 链中的里程计参考系，项目中应按实际发布链核对，不要把 `/odom_by_imu_gnss` 的话题名当作 TF 的父子关系；`veh` 随车运动，X 向前、Y 向左、Z 向上，局部图在这里。`rslidar_link`、`imu_link` 是传感器坐标系，通过[静态外参](file:///home/shelter/ros2_ws/src/common/launch/sensors_static_tf.launch.py)关联到 `veh`。定位提供 `map` 到 `veh` 的可查询变换，不要求必有一条直接发布的 TF 边。

如果车在 `map` 的 `(10, 5)`、朝世界 Y 正向，世界点 `(10, 7)` 在车体坐标里是 `(2, 0)`，不是 `(0, 2)`。对于二维路径，转换可写成 `p_veh = R(-yaw) × (p_map - vehicle_position)`。错把 `map` 中的 X 当车头方向，会把侧方误判成前方。

**笛卡尔与 Frenet。** `(x, y)` 像地图经纬网，`(s, l)` 像沿公路的里程牌和离道路参考线的横向距离：`s` 沿参考线递增，`l` 取左正右负。参考线切向角为 `φ` 时，左法向 `n = (-sinφ, cosφ)`，由 `p(s,l)=r(s)+l·n(s)` 得到地图点。注意工程中也有**候选轨迹本身的弧长** `s`；它不一定等于全局参考线的里程。速度数组里的 `profile_s` 对应发布的局部折线，不是规划时间。

**路径、轨迹、指令。** 路径只有几何；严格的时间轨迹还要知道何时到哪。这里的局部输出是「路径 + 沿弧长的速度剖面」，并不是给每个点下发不可更改的到达时间。`/cmd_vel` 则是当前控制周期希望底盘执行的线速度和角速度。

**代价值不是概率。** [编码定义](file:///home/shelter/ros2_ws/src/common/include/common/terrain_cost.hpp)：`-1` 未知、`0` 零代价、`1–98` 正软代价、`99–100` 硬障碍。零代价不是物理安全证明；未知是没得到足够证据，不等于空地。该工程的连续模式对全局未知倾向于不穿越，局部未知则可以进入速度与风险评估；二者不矛盾，因为一个是在决定长距离路线，一个是在有限视野内实时判断。

---

## 第二章｜代价地图：把点云变成规划器能用的二维信息

### 2.1 为什么不能直接把点云给 A*？

一帧点云是一堆散落的三维点，A* 要的是有限数量、能查邻居的状态。做法是把平面划为小格，把每格收到的点按高度汇总。这样能快速查「这里是什么地形」，但也丢掉了形状细节：同一个格里几块石子、一个立面、一个无效点，都可能产生类似的高度跨度。

| 图 | 参考系与本实验尺寸 | 数据用途 |
|---|---|---|
| `/grid_cost_map/global_occupancy_grid_map` | `map`；`0.20 m`/格，范围由 PCD 决定 | 静态长程路线；也可给局部提供有配准条件的先验 |
| `/grid_cost_map/local_occupancy_grid_map` | `veh`；`0.30 m`/格，`30 × 30 m` | 实时局部碰撞、地形评价与限速 |
| `/grid_cost_map/local_grid_map` | `veh`；多层浮点图 | 高程、台阶、粗糙度、法向；用于规划或诊断，不能和整数占据图混用 |

### 2.2 全局图：从静态 PCD 到可搜索路网

实际处理顺序：

1. `fillElevation` 统计每格最低、最高与回波计数；`elevation` 在这里是 `z_max - z_min`，**不是**地面的绝对海拔。
2. `global_filters_.update` 按实验 YAML 配链：生成空洞填补掩码、用 `MedianFill` 做有条件填补；估计法向，再算坡度、粗糙度与边缘变化，组合成通行代价层。不是所有空洞都会填，也不是拿低代价当作某个物体已离开的证据。
3. 对原高度跨度产生的硬障碍候选做连通域确认：实验配置为至少 `3` 格且至少 `4` 个高回波，或者高回波数达到阈值的两倍（此处 `8`），可以保留窄而点数充足的障碍。缺少支持的原始硬候选被降级，不能理解成整个位置从此必然安全。
4. 合并连续高度代价与过滤链证据；发布时执行全局 `0.40 m` 栅格膨胀。连续模式的 TSHAstar **不重复执行它自己的旧卷积核膨胀**；但仍对障碍距离场施加搜索净距，两者不能混成同一个参数。

对应：[全局地形构建与发布](file:///home/shelter/ros2_ws/src/planning/grid_cost_map/src/build_cost_map_core.cpp)、[实验地图滤波链](file:///home/shelter/ros2_ws/src/common/config/scout_mini_continuous_trial.yaml#L4-L126)。

### 2.3 局部图：高度、台阶、粗糙度和法向分别看什么？

- **单格跨度**：同一格最高点减最低点，识别格内的高度变化。相邻两块平台各自很平，若恰好分在两格，单格跨度可能都很小。
- **邻格台阶 `terrain_step`**：比较相邻格的低点高程；有条件地扣除连续坡面的变化，用于区分渐变坡与突变台阶。这不等于完整的落差或悬崖检测。
- **粗糙度 `terrain_roughness`**：在 `3 × 3` 邻域用有限且有支持的低点拟合平面，用本格低点相对拟合平面的残差描述粗糙程度。无足够支持时没有可信法向。
- **法向 `terrain_normal_x/y/z`**：垂直于拟合平面的向量。沿同一个斜坡正上坡或横穿，车感受到的前后坡和侧倾不同；第 4 章会用轨迹航向分解它。

局部高度信号有有效值时，可将高度跨度、台阶和粗糙度取较大值送给高度代价函数。简化（略去浮点舍入容差）：

```text
h < dead                  → 0
 dead ≤ h < lethal        → 1 + 97 × (h − dead) / (lethal − dead)，编码为软代价
h ≥ lethal                → 100
```

例：取 `dead=0.03 m`、`lethal=0.15 m`，`h=0.075 m` 的这个**高度分量**约是 `37`，不保证最终栅格就是 `37`；近障、地图先验和膨胀等还会影响它。`0.15 m` 是试验地图门槛，**不是车能爬过 15 cm 台阶的保证**。旧实验 YAML 死区为 `0.06 m`，`0.03 m` 是隔离回放候选。

前向近障层另用局部地面轮廓和空间相邻回波支持识别近障，避免仅依赖粗格高差。连续地图对硬格按距离膨胀；软代价按格衰减传播，通常不会靠软传播把未知格写成已知。局部地图的 `0.30 m` 膨胀也不是下文三圆半径，评估窄路时两层都要看。

对应：[局部地形几何](file:///home/shelter/.cache/scout-lattice-fix/src/grid_cost_map/include/grid_cost_map/local_terrain_geometry.h) · [高度代价及先验合成](file:///home/shelter/.cache/scout-lattice-fix/src/grid_cost_map/src/build_cost_map_core.cpp#L509-L621) · [前向障碍层](file:///home/shelter/.cache/scout-lattice-fix/src/grid_cost_map/include/grid_cost_map/front_obstacle_layer.h)。

### 2.4 为什么平地会有「假未知」？

车顶单雷达的下视角受限，当前姿态下近处地面可能进入扫描盲区；实测前方近场缺测约 `2.5 m`，不是每个方向、每种姿态都固定为该值。前几秒明明扫过的地面开进车身附近之后，本帧却没有地面点。若每帧从零开始，会反复把这些格记为未知。

1. **全局先验**：用当次扫描的 `map ↔ veh` 关系，将局部格中心和四角投到全局图。并非有一格能读到就信：中心须通过支持检查，五点中至少三点有效。隔离候选放宽单回波/有条件填补格的支持要求，但不把实时硬障碍改成可通行。
2. **时序地面补证**：取能和本帧结合的地面/非地面分类回波，将证据维护在世界位置上，而不是把上一帧格号直接复制到移动后的车体系。可选标量卡尔曼更新融合高程均值与方差；方差和证据年龄会影响历史软代价。遇到新非地面冲突、配对失败、证据过旧或位姿跳变时不能盲信历史。
3. **隔离回放方案**分别设置 `15 s` 地面保留、`2 s` 历史硬格且只向车前重投影、新证据最大时龄 `0.50 s`、无法配到精确 TF 时最多 `0.25 s` 的有界回退。保留窗口和新证据最大时龄是两个不同的门槛；后向历史硬格不重投影也不意味着忽略**实时**后向障碍。
4. **IMU 候选**按扫描时间配对重力方向，修正局部地形几何，同时保留原始硬障碍否决。它不重写 XY、不改 PCD、不等于点云逐点去畸变，也不应把录包均值直接当作安装偏角。`1609` 颠簸对照中硬格帧 `319 → 319`，覆盖仅略降，不能说已经解决颠簸误报。

> [!WARNING]
> 历史可见地面只说明「过去观测到过」。障碍停车后需要现在有足够的清除证据；无回波、历史地面和看不到障碍顶面都不能单独证明近场已清空。

[时序补证源码](file:///home/shelter/.cache/scout-lattice-fix/src/grid_cost_map/src/temporal_ground_prior.cpp) · [颠簸、石墩、路缘 IMU 对照](file:///home/shelter/ros2_ws/docs/continuous_terrain_replay/hardware_alignment_v4_20261210/imu_scenes.json)。

---

## 第三章｜全局规划 TSHAstar：先选通道，再平滑成路线

### 3.1 输入、输出和地图预处理

[全局节点](file:///home/shelter/ros2_ws/src/planning/global_planning/src/global_planning.cpp#L341-L470)接收全局占据栅格与 `/move_base_simple/goal`，用 TF 得到 `map` 中的起点。典型输出是 `/global_planning/path`（`nav_msgs/Path`）；其中头部时间戳在这条链上用于识别任务，不应用它直接计算局部地图时龄。`/processed_map` 和 `/auxiliary_info` 可以辅助看地图与搜索/优化中间结果。

在真正求路之前，`setMap` 把栅格转换成搜索图和距离场。连续模式保留软代价，硬格阈值为 `99`，未知转为内部无符号 `255` 并作为障碍；不走旧的核膨胀分支。`distanceTransform` 回答「离最近硬格或未知格有几格」。本试验把距离场上小于 `COLLISION_DISTANCE=0.65 m` 的区域排除在 A* 搜索外，也用于后续净距判定。这样可以避免点机器人先钻进窄通道，优化器却无路可走。这个距离是**到规划器收到的地图障碍的净距**；不能简单当成实际车体到墙的精确距离。

[地图预处理源码](file:///home/shelter/ros2_ws/src/planning/global_planning/src/planners/TSHAstar.cpp#L95-L262)。

### 3.2 两阶段七步：跟着 `getPath` 读

```mermaid
flowchart TD
    M["setMap：预处理和距离场"] --> A["1. 地形与转向代价 A*"]
    A --> B["2. 节点回溯结果转成折线并重置搜索状态"]
    B --> C["3. DPPlus 抽稀"]
    C --> D["4. B 样条平滑并锚定起终点"]
    D --> E["5. 离散点优化，得到参考线"]
    E --> F["6. Frenet 采样和动态规划，得到横向走廊"]
    F --> G["7. 分段 jerk QP 和全折线净距复检"]
    G --> H["发布全局路径"]
```

**第一阶段：找对通道，建立参考线。**

1. **`generateRawNodes`：搜索。** A* 可想成从起点扩散、优先处理「已花代价 `g` + 预计余下代价 `h`」较小的格。本试验 `h` 用欧氏距离；5 邻域根据进入节点的方向优先向前及侧向扩展，支持也可配置为 4 或 8 邻域。边代价是 `grid_step × turn_weight × exp(cost × 0.01 × TRAV_COST_K)`。`grid_step` 为 `1` 或 `√2`；不同方向关系的权重为 `1.0 / 1.4 / 2.0 / 3.0`，不是以角度连续插值。例：同样走一格直线、`TRAV_COST_K=2`，代价 `50` 的格比 `0` 的格约贵 `e¹=2.72` 倍，因而可以「宁走稍远的平路」。这是工程搜索实现，不要把它视作物理车辆轨迹的全局最优证明。
2. **`nodesToPath`：拿到折线。** 搜索阶段按父节点回溯并翻转成起点到终点的链；此步把链复制成路径点，再清理搜索状态以备下次求解。原始折线的格中心、阶梯拐角和几何可跟踪性是三回事。
3. **`removeRedundantPoints`：抽稀。** 普通 Douglas–Peucker 问「用直线替代这一段，误差大吗？」`DPPlus` 还利用净距掩码检查连线，避免把绕角折线直接拉直穿进不可行区域。这里的 **DPPlus** 是抽稀算法名，和第 6 步的动态规划不是一件事。
4. **`smoothPath`：B 样条。** 代码给 `BSpline::SmoothCurve` 的阶参数为 `4`。样条把折点变圆滑，但平滑本身不提供碰撞保证。之后恢复连续坐标中的真实起终点，不能把格中心坐标当成用户点选的目标。
5. **`optimizeDiscretePointsPath`：离散点平滑。** 用类似 FEM 的二次代价：`100×二阶差分平方 + 1×相邻点差分平方 + 50×偏离参考点平方`，内部点的 X/Y 有盒约束（参考缓冲 `1.0 m`），两端固定。OSQP 求的是这些约束下的平滑参考线，不是最后发布的速度轨迹。

**第二阶段：在参考线两边找走廊，再做有约束优化。**

6. **`findPathTunnel`：Frenet 采样 + 动态规划。** 沿参考线约每 `0.50 m` 一层，横向在约 `±10 m` 范围每 `0.50 m` 取样；起点和末层强制 `l=0`。排除距障过近和越过局部曲率中心的点。每层向上一层找父节点，累计横向偏离（权重 `50`）、近障（`100`，预警距离 `5 m`）、相邻航向变化（`1000`）、相对参考航向差（`1`）。回溯粗解，再从它的每一层向两侧以 `0.30 m` 试探边界，得到 `[l_min(s), l_max(s)]`。这一步侧重找通道，不能仅凭离散节点保证每条连线安全。
7. **`optimizePiecewiseJerkPath`：分段 jerk 二次规划。** 每层取三个变量 `l, l', l''`，撇号是**对弧长 `s` 的导数**，不是时间导数；这里的 jerk 惩罚是空间形状项，不是底盘纵向加加速度。权重 `1 / 100 / 1000 / 7000` 分别约束偏移、横向导数、二阶导数、二阶导数沿程变化；`WEIGHT_CENTER=0.6` 属于居中项，居中梯度的实际启用还受走廊条件限制。保持起点状态与终点横移硬约束，终点导数以软代价趋近目标值。每层的 `l` 有走廊边界，`l'` 有 `±2.0` 界，`l''` 的实现用了相对参考曲率的界，概念上 `−κ_max−κ_ref ≤ l'' ≤ κ_max−κ_ref`，`κ_max=0.50 m⁻¹`；不能把近似界当成对任意连续轨迹的精确曲率证明。

第 7 步怎样避免断层？对每段使用实际 `Δs`，假设 `l''` 在段内线性变化，积分得到：

```text
l'[i+1] − l'[i] = Δs × (l''[i] + l''[i+1]) / 2
l[i+1] − l[i]  = Δs × l'[i] + Δs² × (l''[i]/3 + l''[i+1]/6)
```

求完再按不超过 `0.25 格` 的间距沿输出折线查地图净距；全局 `0.20 m` 格时约为 `0.05 m`。如果某一截净距不够，拒绝结果，而不是只验证路点。它仍不是局部三圆动态扫掠，也不保证实车跟踪误差为零。

[七步调用链](file:///home/shelter/ros2_ws/src/planning/global_planning/src/planners/TSHAstar.cpp#L420-L497) · [A* 边代价](file:///home/shelter/ros2_ws/src/planning/global_planning/src/planners/TSHAstar.cpp#L500-L609) · [DP 采样与边界](file:///home/shelter/ros2_ws/src/planning/global_planning/src/planners/TSHAstar.cpp#L1026-L1283) · [离散点优化](file:///home/shelter/ros2_ws/src/planning/global_planning/src/smoothers/discrete_point_smoother.cpp) · [分段 jerk QP](file:///home/shelter/ros2_ws/src/planning/global_planning/src/smoothers/piecewise_jerk_smoother.cpp) · [最终折线复检](file:///home/shelter/ros2_ws/src/planning/global_planning/src/planners/TSHAstar.cpp#L1318-L1352)。

### 3.3 在线全局重规划：不是见一个点就挖掉原路线

开启相关功能时，前向观察区域约 `x=0.35–4.5 m`、`|y|≤1.20 m`（筛格时允许半格边缘），用对应扫描时刻的 TF 把局部硬格投到全局。在最多 5 帧的近期投票中至少 3 帧命中才确认为临时障碍；有小范围位置容差。清除则要匹配当帧地面支持、连续 3 帧清除观测，并满足障碍保留期。局部碰撞不需要等全局投票完成才生效。

临时障碍与任务路线冲突时，尝试按同一目标换一条全局路线；旧轨迹只有在同任务、局部轨迹/轮速/地图足够新，并且停车走廊核验通过时才可能继续，并有重规划限速。否则可以发布空路径。`1030` 平地包曾观察到全局空路径到新非空路径约 `0.36 s`；这是特定回放中的消息空窗，不是 TSHAstar 所有调用的固定计算时间。

[在线重规划源码](file:///home/shelter/ros2_ws/src/planning/global_planning/src/live_obstacle_replan.cpp) · [联动回放记录](file:///home/shelter/ros2_ws/docs/continuous_terrain_replay/hardware_alignment_v3_20261210/comparison_report.json)。

---

## 第四章｜改进 Lattice：在多条可开路径中联选路线和速度

### 4.1 先弄清这里的 Lattice 是什么

有些教科书的 state lattice 是预先布置一张包含位置、航向甚至速度状态的图，再用运动原语搜索。**本项目的局部 Lattice 是围绕全局参考线生成横向偏移候选，再从车的当前状态推演、筛选和评分。** 它不是把全局 TSHAstar 的 Frenet DP/QP 再执行一遍。

| 问题 | 旧式局部避障分支 | 连续地形 Lattice |
|---|---|---|
| 地面信息 | 主要看二值通行与障碍 | 区分硬障碍、软地形、未知与坡度 |
| 候选形成 | 中心线附近偏移；按预测步数推演 | 保留偏移簇；按固定空间弧长推演，可接旧轨迹短前缀 |
| 如何选 | 先找到通过碰撞检测的候选，可缩短推演步数再试 | 对每条可比候选算速度上限与积分代价，再比较偏移和稳定性 |
| 输出 | 几何预测路径 | 几何路径 + 可选逐点速度剖面；控制还有自己的限幅和保护 |

### 4.2 10 Hz 主循环：每一轮实际出了什么？

```mermaid
flowchart TD
    A["接收地图、全局路径、里程计和 TF"] --> B{"LatticeFlag：输入有效且允许导航？"}
    B -->|否| Z["发布失效路径与阻塞状态"]
    B -->|是| C{"GetLocalPath：截取局部参考段成功？"}
    C -->|否| Z
    C -->|是| D{"WhetherReplan：需要更新候选？"}
    D -->|是| E["LocalPathOffset：生成候选参考线"]
    E --> F["GenTrajectory：预测并评分"]
    F --> G{"重规划后保护复检通过？"}
    G -->|否| Z
    G -->|是| H["GenPathMsg：打包路径及速度剖面"]
    D -->|否| H
    H --> J["发布；无有效轨迹则阻塞"]
```

- `GetLocalPath` 按车的位置在全局路径上找近处，截取车附近的参考段；不是拿整条全局路径逐点做局部碰撞。近终点也不能把最近点索引当成已经到达任务点。
- `WhetherReplan` 在没有预测路径、新全局路径到来、新地图到来（连续地形）、前移一定距离或旧路径被挡时重新求。10 Hz 是循环设定，不是每轮都恰好 `100 ms` 更不是所有输入同步到达。
- 看 RViz 时，`/local_path_in_veh` 是截取的原参考线，`/offset_path_in_veh` 是选中的偏移参考线，`/local_planning/pdt_path_in_map` 才是最后选中的预测几何路径。绕障时这三条线不重合是正常的；空路径或长期偏离才需要分类定位。

[主循环](file:///home/shelter/.cache/scout-lattice-fix/src/local_planning/src/main_lattice.cpp) · [截取与重规划条件](file:///home/shelter/.cache/scout-lattice-fix/src/local_planning/src/core_lattice.cpp#L305-L585)。

### 4.3 先过保护，再谈最优

**输入门控。** 检查路径、地图、里程计、TF 是否有效且足够新，许多门限同时检查消息头时龄和本机从收包到现在的时间。导航短时回退不是「NDT 可以无限替代 INS」：启用后，在条件满足时用 NDT 位姿和轮速短时接管；还要检查导航任务、地图、轮速和连续 NDT 证据，最长以已确认的 INS 状态为基准约 `2 s`。规划许可是短租约；耗尽或条件不再满足则阻塞。隔离版的 `0.55 / 0.50 s` 是部分 NDT/地图鲜度门限，不等于放宽所有 TF 或定位质量检查。

**前方紧急停车扫掠。** 则问：「如果现在开始制动，前圆沿直线或转弯弧移动，会碰到前方硬格吗？」使用的距离模型是：

```text
extra = OBS_DIS × clamp((v − 0.45) / 0.35, 0, 1)
travel = extra + v × (0.30 s + scan_age) + v² / (2 × 2.0 m/s²)
```

代码先限制速度范围，实际采样行程上限 `4.5 m`，采样步长不大于 `0.10 m`，扫掠用 `0.08 m` 的额外圆边余量。例：`v=0.60 m/s`、图龄 `0.16 s`、`OBS_DIS=0.30 m`，三项分别约 `0.129 + 0.276 + 0.090 = 0.495 m`。这是**前圆中心从其初始位置向前的扫掠距离**，不是车鼻从当前点出发的实测停止距离；`2.0 m/s²` 也是此层模型，不是普通速度剖面的 `0.4 m/s²`。

**锁存停车。** 检出碰撞不宜因为下一个扫描暂时无回波就松刹。逻辑可以等新任务，或在显式启用自动恢复时等位姿、轮速、清障证据和出发轨迹检查。隔离 v4 另可要求原障碍落格有同一扫描分类地面回波；本试验自动恢复默认未启用，没有从台架开环推导近场自动恢复已可用。

[停车扫掠与锁存](file:///home/shelter/.cache/scout-lattice-fix/src/local_planning/src/core_lattice.cpp#L116-L303) · [INS 短时回退](file:///home/shelter/.cache/scout-lattice-fix/src/local_planning/src/fallback_lattice.cpp)。

### 4.4 偏移参考线不是可直接发布的轨迹

1. **平行候选。** 取 `d=(OFFSET_NUM−i)×OFFSET_DIS`，用第一章的左法向偏移。`21` 档/侧、`0.40 m` 间距，含中间 `43` 条，末档理论偏移 `±8.40 m`；大偏移候选会被几何或地图条件筛掉。内弯半径小于或等于偏移量时，平行线可能折返；实现跳过不合理点，对受影响候选做邻近关系修剪、必要时按弧长做三次拟合，并保留端点。修剪不替代最后的安全校验。
2. **短前缀缝合。** 若上一轮轨迹离车够近、航向差也小，沿它向前约 `max(0,u)/RATE` 找锚点，把仍然检查无碰撞的前缀接到这次的推演上。取很短的前缀是为了减少相邻周期突然换方向，不是沿着过期轨迹一直开。无效的前缀不用；隔离版还会在「使用缝合时所有候选都失败」时从当前位姿重试一次。
3. **纯跟踪前推。** 每条偏移线只是计划参考；`PredictPath` 从车辆状态出发，追一个前方点，用简化 `(x,y,ψ)` 运动学预测真正能接上的路线。设目标距离为 `L`、相对航向为 `α`，纯跟踪近似 `κ = 2 sinα / L`、`ω = uκ`。预瞄约 `PRE_DIS + u_weight × u`（配置 `2.0 m` 和 `0.35`）；用 `U_MIN` 给预测速度设下限、将 `ω` 限制在 `±W_MAX`（配置 `0.30 rad/s`）。连续分支按不超过 `0.10 m` 的弧长步进，更新 `x += Δs cosψ`、`y += Δs sinψ`、`ψ += Δs ω/u`，设定视野 `10 m`，到参考末端时可提前停止。模型是近似，不含滑移和真实驱动迟滞；**这不是实车控制器在发 Pure Pursuit 指令**。

[候选生成](file:///home/shelter/.cache/scout-lattice-fix/src/local_planning/src/core_lattice.cpp#L588-L675) · [局部缝合](file:///home/shelter/.cache/scout-lattice-fix/src/local_planning/src/terrain_trajectory.cpp#L296-L326) · [纯跟踪前推](file:///home/shelter/.cache/scout-lattice-fix/src/local_planning/src/core_lattice.cpp#L882-L1029)。

### 4.5 核心：`EvaluateTerrain` 的七步速度计算

对每条前推路径，问「这条线安全么？如果允许走，要提前多久开始慢？整体值不值得选？」

| 步骤 | 操作 | 为什么 |
|---|---|---|
| ① 碰撞筛选 | 三个圆心沿车朝向分别位于 `−0.12 / 0 / +0.325 m`，半径均 `0.30 m`。用距离与前障碍检查，并核查包络重叠格；硬格 `≥99` 否决整条候选。 | 不能只检测轨迹几何中心；尾部和车角附近也会扫过障碍。三圆是车辆包络近似，不是实际车长。 |
| ② 地形风险 | 对包络内**已知非硬格，包括 0**，取代价最大的 `ceil(N/5)` 个的均值，再除以 `98`，得 `r∈[0,1]`。 | 全部平均可能稀释一块颠簸，单点最大值又容易被噪点支配。硬格不参与平均，先否决；未知不补成零。 |
| ③ 未知比例 | 主工作区连续版任一包络未知便给该采样点加 `0.30 m/s` 上限。隔离版用 `q=N_unknown/N_total`；`q≥0.25` 或没有已知格时仍压到上限，否则按 `α=q/0.25` 在地形巡航值和未知速度之间混合。 | 少量边缘未知不必和整个脚下未知等价；另有未知风险项，混合结果仍要与其他上限取小。 |
| ④ 坡度投影 | 把单位法向在沿轨迹、横穿轨迹两个方向投影，得到上/下坡角和侧倾角；三圆位置采用有法向支持的较不利值。试验上限 `15°` 侧倾、`20°` 俯仰；有有效法向且超限时淘汰候选。 | 同一坡面正向上坡与横穿坡的风险不同；有匹配的有效法向才施加这层。 |
| ⑤ 单点限速 | `grip = 1 − terrain_speed_reduction × r`；基础上限取 `min(v_cruise×grip, v_slope, sqrt(a_lat_eff/max(abs(κ),1e-4)), v_unknown_if_applicable)`。 | 圆周运动的 `a_lat≈v²×abs(κ)`，弯越紧，速度上限越低；抓地系数是经验量，不是直接测得的摩擦系数。 |
| ⑥ 延迟预瞄 | `τ = terrain_reaction_time_sec + map_age`。沿路线构造速度包络，用 `v_env × τ` 找前方一小段，在策略启用时将其中最低上限提前到当前点。 | 减速不应等轮子压到坏地形才开始。速度高时，同样延迟会走更远。 |
| ⑦ 双向速度剖面 | 前向按允许加速度传播；后向从未来低速点传播制动约束。 | 防止刚起步就要求巡航，也防止接近低速区时刹不下来。 |

坡度直觉延伸：航向 `φ` 的前向分量为 `-(nx cosφ + ny sinφ)`，横向用于侧倾的分量为 `nx sinφ - ny cosφ`，分别归一化后取 `asin`。侧倾会折减横向加速度能力；超过约 `5°` 死区后，侧倾或下坡还会额外降低巡航上限。上坡有效加速度、下坡有效减速度另随坡度折减，**不是只有超过 `5°` 才折减这两项**。[确切公式](file:///home/shelter/.cache/scout-lattice-fix/src/local_planning/include/lattice_planner/terrain_slope.hpp)。

可选的 `terrain_optimal_speed_allocation` 来自一个直觉：单点按 `w_time/v + w_risk·r·(v/v_cruise)²` 折中耗时和随速度增长的风险，对 `v` 求导，可得 `v* = cbrt(w_time·v_cruise² / (2·w_risk·r))`。实现只在开关打开且规定的风险与权重条件成立时把 `v*` 作为又一个上限。**实验配置默认关闭**；整条轨迹并不是一个全局连续速度 QP。

**可手算的例子。** 候选某处 10 个已知格代价最高两格为 `49, 35`，其余低于这两格，则 `r=(49+35)/(2×98)=0.429`。取 `v_cruise=0.80`、`terrain_speed_reduction=0.85`，仅地形就把该处上限压到约 `0.51 m/s`。若后面另有一处未知上限 `0.30`，与前一点相隔 `0.20 m`，假设有效减速度 `0.40 m/s²`，前一点为能刹住必须不超过 `sqrt(0.30² + 2×0.40×0.20)=0.50 m/s`。所以**上一格地面即便没变差，也可能要降速**。

```text
前向：v[i]   ≤ sqrt(v[i−1]² + 2 a_eff Δs)
后向：v[i−1] ≤ sqrt(v[i]²   + 2 d_eff Δs)
每一步更新都再与该点已有的速度上限取较小值。
```

注意 `τ` 的口径：隔离 v3 回放用 `0.42 s`，若本帧图龄 `0.16 s`，代码实际计算 `τ≈0.58 s`；在 `0.60 m/s` 下对应约 `0.35 m` 的预瞄距离，不是 `0.42 s` 端到端实测值。初始速度来自车辆状态，速度剖面在发布时根据当前进度和发布折线重新计算/对齐，不应直接拿候选评估内部数组当成最终消息。

[完整地形与速度评估](file:///home/shelter/.cache/scout-lattice-fix/src/local_planning/src/terrain_trajectory.cpp#L10-L245) · [发布速度和弧长对齐](file:///home/shelter/.cache/scout-lattice-fix/src/local_planning/src/terrain_trajectory.cpp#L462-L508)。

### 4.6 多目标打分：为什么不总选最短、最近、最快的一条？

先按**参考线前进量**检查候选。用 `min(剩余长度, 0.9×预测视野)−0.5 m`（下限为 0）作基本进度约束；必要时允许给实际达到的外弯偏移补偿一部分弧长。仍不足时，只在没有完整候选的前提下考虑能前进、末端朝前、没有明显回退的短方案。首条合格的完整候选取代短方案，此后同档按照代价比较。否则绕着原地画短圈可能因为总耗时小而错误胜出。

从 `EvaluateTerrain` 得到沿路累积的代价，核心项可以读成：

```text
每段代价 ≈ Δs × [时间权重 / max(v, 0.05)
                 + 风险权重 × r × (v / v_cruise)²
                 + 未知权重 × 未知因子 × (v / v_cruise)
                 + 与障碍过近、曲率、坡度等惩罚]
总分 = 路段代价 × max(0.1, 比较距离) / max(0.1, 参考线前进量)
      + 偏移权重 × |偏移量| + 换档权重 × |偏移档变化量对应的距离|
      + 一致性权重 × 与上一轮轨迹的几何偏差
```

越快，时间项越便宜，但高风险地形上的风险项越贵。同一条路线可能因为需要一路慢行，输给长度稍长的平路路线；所以这里的「联合」是**先为每条几何候选求速度，再用速度反过来参与选路**。不是把 `x、y、v` 同时塞进一个求解器。

一致性函数虽叫 `ComputePathDeviationL2`，实际是沿候选按共同长度均匀取最多 20 个弧长样本，用旧路径上索引单调向前的近邻，算**平均欧氏距离**；不是整条轨迹误差的均方根。若旧档仍可行、视野覆盖类型相同，迟滞 `0.08` 使新档改善不足约 `8%` 时倾向保留旧档；当旧档被硬障挡住时，不因迟滞继续使用它。[候选评分与迟滞](file:///home/shelter/.cache/scout-lattice-fix/src/local_planning/src/terrain_trajectory.cpp#L266-L459)。

### 4.7 两个例外：大角度起步与旁路限速

- **起步转向弧**是可选功能，不是每次运行都会触发。对新目标、车近乎静止、输入新鲜且无 INS 间隙，若近端参考线与车头方向差至少 `90°`，用六种候选半径的 Dubins 前进曲线尝试接入参考线。每条弧要检查起点、扫掠与额外跟踪余量；候选失败则不强行走，已选弧也会检查进度及重算净距。[起步转向源码](file:///home/shelter/.cache/scout-lattice-fix/src/local_planning/src/start_turn.cpp#L89-L220)。
- **`/local_planning/obstacle_speed_limit`** 是独立的软限速输出。前方近障提早降速，侧后区域近障可将会车限速维持在 `0.40 m/s` 附近。隔离 v4 只把侧后软限速走廊按车体尺寸缩窄：半宽 `1.20 → 0.60 m`、后界 `−0.625 → −0.42 m`，前向近障触发和硬停车扫掠未放宽。相同实车地图复算，`≤0.405 m/s` 的限速帧从 `72.2% → 22.7%`，前方 3 m 触发仍为 `76` 帧；联动回放保护刹车仍为 `10` 帧。注意这是控制附加上限，并非所选路径的几何改变。[限速走廊、减速和保持](file:///home/shelter/.cache/scout-lattice-fix/src/local_planning/src/sub_lattice.cpp) · [相同地图复算](file:///home/shelter/ros2_ws/docs/continuous_terrain_replay/hardware_alignment_v4_20261210/flat_inputs.json)。

---

## 第五章｜跟踪控制：为什么有了速度剖面还要 LQR？

### 5.1 从一条计划到一个控制周期

[`SpeedProfiledPath.msg`](file:///home/shelter/ros2_ws/src/common/msg/SpeedProfiledPath.msg)中，`path` 是几何位姿；`map_stamp` 是对应地图版本的时间；`target_speed_mps` 是当下目标速度；`profile_s / profile_speeds_mps / profile_curvatures` 与路径点对齐。`path.header.stamp` 关联任务目标，不可和 `map_stamp` 互换。典型实验链路订阅 `/local_planning/speed_profiled_path`，未开启速度剖面时使用相应的不同输入分支。

跟踪器循环约 `20 Hz`，先核查是否有任务、路径、定位/TF、导航许可。如果输入失效或目标已到达，进入相应停止状态，不继续沿着缓存路径发正常速度。正常时大致如下：

1. 将车的位置投到局部路径的最近线段，得到当前弧长，插值出这个位置的地形速度上限。
2. 综合线速度上限、障碍/重规划限速、地形剖面、剩余停车距离、弯道预瞄等；有些限速还会结合上一周期速度做渐变，并不是所有量在同一处简单 `min` 一次。
3. 若前方参考航向与车头差足够大（试验阈值 `0.6 rad`），进入大角度对准分支，计算原地对准请求。否则利用参考 `(x,y,yaw)` 和近似差速模型，计算 `v,ω`：先有曲率前馈 `ω_ref≈v_ref·κ`，再由 LQR 根据当前位置和航向误差补偿。
4. 输出先检查有限值，再做角速度和每周期变化限幅、转弯线速度衰减、线速度加减速斜坡及上限复核；保护停车能直接覆盖正常斜坡。执行层接收 `/cmd_vel` 和 `/brake`，底盘看门狗还检查命令、制动与 CAN 状态时效。

### 5.2 LQR 和滑移补偿，各管哪一层？

LQR 可读成「在简化运动模型下，用多少修正指令能让下一段误差小、又不乱打方向」。常用教学形式：`J=Σ(eᵀQe + ΔuᵀRΔu)`。这里 `Q_Set` 是世界坐标下 `x,y,yaw` 的权重（地图路径跟踪分支），**第二项不是无论车头朝哪儿都等于横向误差**。所以实验版比较 `Q=[2,2,3]` 和各向一致的 `Q=[1.5,1.5,3]`，而不是单减世界 Y 权重。调 Q 不能修复坏地图、不稳定的定位或底盘低速死区。

四轮滑移小车并不精确满足纯差速模型。隔离 v3 在 LQR 正常跟踪的角速度输出后增加连续整形：`|ω|≤d` 时设零，否则 `sign(ω)×(|ω|−d)×g`，回放候选 `d=0.03 rad/s, g=1.6`。例如输入 `0.02 → 0`，`0.05 → 0.032`，`0.15 → 0.192 rad/s`；最终 `0.30 rad/s` 上限与变化率约束仍生效。它抑制无效的微小修正，并对较大输入增加补偿，但也可能使轻微弯道跟得更松；录包不会响应新指令，不能凭开环证明实车横向误差变小。

[控制输入与状态](file:///home/shelter/ros2_ws/src/control/tracking/src/sub_path_follow.cpp) · [LQR 核心](file:///home/shelter/ros2_ws/src/control/tracking/include/tracking/lqr_solver.hpp) · [控制限速与跟踪](file:///home/shelter/ros2_ws/src/control/tracking/src/core_path_follow.cpp) · [最终限幅与发布](file:///home/shelter/ros2_ws/src/control/tracking/src/pub_path_follow.cpp) · [隔离滑移整形](file:///home/shelter/.cache/scout-lattice-fix/src/tracking/include/tracking/skid_steer_shaper.hpp) · [底盘看门狗](file:///home/shelter/ros2_ws/src/veh_io/scout_mini_base/scout_mini_base/protocol.py)。

---

## 第六章｜版本对照与参数速查

### 6.1 哪些已经有实现，哪些还只是实验候选？

| 模块 | 主工作区连续地形实验 | 隔离改进及证据边界 |
|---|---|---|
| 全局 TSHAstar | 地形加权搜索、参考线平滑、Frenet DP/QP，可选在线重规划 | v2–v4 本轮关注局部链，未消除 `1030` 重规划空窗 |
| 地图 | 有连续代价、前向近障、地形法向；历史先验能力存在但该 YAML 默认关闭 | v2 开启有界历史补证、支持条件与前向历史硬障调整；v4 有可选 IMU 几何修正，不是地图 Z 漂移修复 |
| 局部 Lattice | 有固定弧长推演、坡度/延迟和速度剖面、缝合与迟滞；未知格可触发速度上限 | v2 加未知比例混合和缝合失败重试；v3 验证反应时间与部分超时；v4 验证侧后软限速、细栅格/采样候选、可选轮速预瞄和更严格清障证据 |
| 控制及底盘 | 有 LQR、参考速度、转弯限速、保护停车与看门狗 | v3 加滑移整形及候选转弯限速；v4 增加诊断，未放宽看门狗；未做本轮实车闭环 |
| NDT | 整车启动实际传地图/扫描体素 `0.50/0.50 m`、迭代 `30`、最低分 `3.0` | v4 增加区分输入丢失、运算和拒绝的诊断；`0.65 m` 扫描体素提速未改善位姿间隔 P95，不替换原值 |

[整车定位参数来源](file:///home/shelter/ros2_ws/src/running/launch/localization.launch.py#L27-L76) · [隔离 v3 报告](file:///home/shelter/ros2_ws/docs/continuous_terrain_replay/hardware_alignment_v3_20261210/comparison_report.json) · [隔离 v4 平地报告](file:///home/shelter/ros2_ws/docs/continuous_terrain_replay/hardware_alignment_v4_20261210/flat_replay.json)。

### 6.2 参数调大或调小，先猜会怎样

下表用**配置/字段名**定位源码。箭头表示隔离回放候选，不表示推荐实车部署。一次只改一个因素，并用同一参考段比较。

| 层 | 参数 | 主试验值 / 隔离回放候选 | 调整时要预期什么 |
|---|---|---|---|
| 图 | `global_map_res_` / `local_map_res_` | `0.20 / 0.30 m`；局部试 `0.20 m` | 小格保留更多几何但有更多格要更新；同样数量的未知格不代表同样面积。 |
| 图 | `terrain_height_dead_m` | `0.06 → 0.03 m` | 减小则更敏感；要查姿态误差和地面噪声。 |
| 图 | `terrain_height_lethal_m` | `0.15 m` | 不是车辆越障认证，改动会改变硬障判定，不能只看速度收益。 |
| 图 | `global_inflation_radius` / `local_inflation_radius` | `0.40 / 0.30 m` | 增大会让窄通道更容易规划失败；减小必须验证真实余量。 |
| 图 | `temporal_ground_window_sec` / `temporal_hard_window_sec` | 主 YAML 前者 `8 s` 且补证关闭；隔离 `15 / 2 s` | 记得更久可填盲区，但也可能保留旧障碍/错配地面。 |
| 全局 | `COLLISION_DISTANCE` | `0.65 m` | 增大提高净距要求、减少可行通道，和图膨胀分开理解。 |
| 全局 | `TRAV_COST_K` | `2.0` | 增大强化经过高代价格的惩罚，不会把硬障改成软障。 |
| 全局 | `LONGITUDIAL_SAMPLE_SPACING` / `LATERAL_SAMPLE_SPACING` | `0.50 / 0.50 m` | 小间距候选更密，算量上升。参数拼写以 YAML 为准。 |
| 局部 | `OFFSET_NUM` / `OFFSET_DIS` | `21` / `0.40 m`；候选 `0.20 m` | 档数不变时，减步长增加近线分辨率但缩小最远绕行范围。 |
| 局部 | `OBS_DIS` / `rear_collision_circle_spacing` | `0.30 / 0.12 m` | 前者是圆半径，后者是后圆心位置偏移。不要把缩短后圆间距误写成缩小后圆半径。 |
| 局部 | `terrain_prediction_length_m` | `10 m` | 视野长能更早处理远处地形，也可能提高计算与有效感知的要求。 |
| 局部 | `terrain_unknown_speed_mps` / `terrain_unknown_fraction_threshold` | `0.30 m/s`；主源码按有无未知，隔离阈值 `0.25` | 比例阈值越大，小块未知的限速越宽松；没观测不代表没障碍。 |
| 局部 | `terrain_reaction_time_sec` | `0.30 → 0.42 s` | 大会提前减速；实际反应项还叠加地图时龄。 |
| 局部 | `terrain_acceleration_mps2` / `terrain_deceleration_mps2` | `0.50 / 0.40` | 增大两者分别允许更快拉升速度、允许更晚开始制动；不是急停模型。 |
| 局部 | `terrain_offset_weight` / `terrain_switch_hysteresis` | 未覆写偏移权重 `0.18`，隔离试 `0.9`；迟滞 `0.08` | 偏移权重增大更归中；迟滞增大换档更少，不覆盖硬约束。 |
| 局部 | `fallback_ndt_timeout_sec` / `fallback_map_timeout_sec` | 隔离 `0.55 / 0.50 s`；主源码部分旧硬编码约 `0.30–0.35 s` | 放宽可降低误触发，但要验证位姿与地图实际可用性。 |
| 局部 | `use_footprint_pass_corridor` / `pass_corridor_side_margin_m` | 隔离开关默认关，回放开 / `0.30 m` | 改侧后软限速影响区域，不应改变硬停车扫掠。 |
| 跟踪 | `w_threshold_gentle_turn` / `w_threshold_sharp_turn` / `turn_linear_limit` | `0.15 / 0.25 rad/s / 0.10 m/s`；候选 `0.22 / 0.30 / 0.25` | 缓转少受限；阈值提高不是取消大转弯保护，必须测轮速、轨迹误差。 |
| 跟踪 | `angular_deadband_radps` / `skid_steer_angular_gain` | 隔离默认 `0 / 1`；候选 `0.03 / 1.6` | 大死区减少微转也可能累计偏差；大增益可能使转向更激进。 |
| 跟踪／底盘 | `Angular_max` / `max_angular_acceleration` / `status_timeout_sec` | `0.30 rad/s / 0.30 rad/s² / 0.30 s` | 前两项和底盘上限及模型一致性相关；不要为了掩盖频繁 `STATUS_TIMEOUT` 就延长失效保护。 |

> [!TIP]
> 先看指标再看参数：速度低不一定是 `desired_speed` 太小。它可能来自地图未知、障碍软限速、局部速度规划、转向衰减、输入超时或底盘不响应。先找**最先限住的那一层**。

---

## 第七章｜四阶段上手路线：读懂、能手算、会验证

### 阶段一：认识消息与地图（建议 1–2 天）

读[实验配置](file:///home/shelter/ros2_ws/src/common/config/scout_mini_continuous_trial.yaml)和[带速度剖面的消息](file:///home/shelter/ros2_ws/src/common/msg/SpeedProfiledPath.msg)。先能回答：全局路径、局部栅格、轮速分别是什么坐标系？全局路径的任务时间和局部地图时龄由哪个字段辨认？录包学习先看元数据和已有 JSON，避免误启动底盘或将指令话题回放到实车所在域。

### 阶段二：按六处入口跟读（建议 2–3 天）

1. [build_cost_map_core.cpp](file:///home/shelter/.cache/scout-lattice-fix/src/grid_cost_map/src/build_cost_map_core.cpp)：从 `ProcessLocalScan` 读到 `publishGrid`，写下「哪些地方改的是代价，哪些是在补观测」。
2. [TSHAstar.cpp](file:///home/shelter/ros2_ws/src/planning/global_planning/src/planners/TSHAstar.cpp#L420-L497)：逐个圈出七步的输入/输出，画出「折线 → 参考线 → 走廊 → 路径」。
3. [main_lattice.cpp](file:///home/shelter/.cache/scout-lattice-fix/src/local_planning/src/main_lattice.cpp)：用一张纸追一帧地图来后，何时重算、何时失效。
4. [core_lattice.cpp](file:///home/shelter/.cache/scout-lattice-fix/src/local_planning/src/core_lattice.cpp#L530-L1029)：把 `LocalPathOffset` 生成的参考候选和 `PredictPath` 生成的运动路径区分开。
5. [terrain_trajectory.cpp](file:///home/shelter/.cache/scout-lattice-fix/src/local_planning/src/terrain_trajectory.cpp)：先手算一遍单点速度，再看前后扫和总分；跟踪一条候选为何被否决或留下。
6. [core_path_follow.cpp](file:///home/shelter/ros2_ws/src/control/tracking/src/core_path_follow.cpp)：从 `CallbackFlag` 顺着 `ComputeLqrCommand` 看。若要定位最终限幅，再向下追 [pub_path_follow.cpp](file:///home/shelter/ros2_ws/src/control/tracking/src/pub_path_follow.cpp)。

### 阶段三：做一次只改一个变量的离线对比（建议 2–3 天）

最好的起点不是换规划器，而是复现一个小结论：在相同 `1030` 地图帧上，仅替换侧后软限速走廊（半宽 `1.20 → 0.60 m`，后界 `−0.625 → −0.42 m`），保留前向判据、地图和其他参数。这里验证的是一项走廊改动；如果要区分半宽和后界各贡献多少，再把其中一个固定，单独改另一个。先读[同图复算脚本](file:///home/shelter/.cache/scout-lattice-fix/audit_hardware_v4.py)与[结果](file:///home/shelter/ros2_ws/docs/continuous_terrain_replay/hardware_alignment_v4_20261210/flat_inputs.json)，写下预期：「侧后触发减少，前向触发不变」。再用[隔离联动回放脚本](file:///home/shelter/.cache/scout-lattice-fix/run_hardware_alignment_v4.py)理解为什么不能把地图里的限速比例直接等同于控制器限速触发比例。脚本只用于隔离离线域，未经核查不要接入车辆运行域。

记录五个指标：候选/空轨迹帧、地图未知**比例**、限速原因、保护停车和输出速度分位数。给空轨迹标出共同的全局重规划时段，不要默默剔除。若两个试验还同时改了分辨率和轮速使用，就只能说「组合有效/无效」，不能把变化全部归给某个参数。

**一张排查表。**

| 现象 | 优先顺着哪条链查 |
|---|---|
| 无全局线或全局线忽然为空 | 目标及 TF → 全局图净距 → A*/DP/QP 是否失败 → 重规划前后消息 |
| 全局线正常而局部空 | `/local_planning/pdt_path_in_map` → 地图/里程计/TF 的时龄 → 导航许可 → 前障锁存 → 候选碰撞与进度 |
| 局部线看起来正确但车慢 | 速度剖面 → `/local_planning/obstacle_speed_limit` → `/tracking/metrics` 的 `limit_reasons` → `/cmd_vel` 与 `/chassis/measured_twist` |
| 只在颠簸路出现大量硬格 | 上游原始回波 → 时刻和姿态配对 → 区分高度跨度、台阶、近障层及全局先验；不要先调高硬阈值 |
| 周期顿一下或掉帧 | 比对消息头、录包接收时刻和诊断；区分全局换路、规划授权中断、底盘 watchdog、传输和控制限幅 |

### 阶段四：有监督的低速实车验证

先在受控空场做直线和缓弯，记录跟踪误差及底盘轮速；再用可控软障碍验证距离、制动和绕障；最后才做带明确测量的坡面/颠簸试验。每一轮只启用一个候选；保留原硬保护和人工停车手段，并检查复位不会复用旧命令。车端不具备近场观测时，不以「没有回波」批准自动起步。停止验证条件、障碍误报与漏报都要留档，不能只看平均速度提高。

### 学完的自测（附答案）

1. **为什么全局看得见路，局部还是空？** 局部有自身的几何、鲜度、许可与实时障碍门控；全局线不是通行许可。
2. **为什么地图上突然少量未知格，就能在几格之外让控制减速？** 未知改变局部某处的上限，延迟预瞄与后向减速传播把限制带到前面的轨迹点。
3. **为什么 Lattice 不总跟全局中心线？** 全局线指通道；绕开局部风险可能更好，但正常情况下归中、换档和一致性惩罚会抵制没必要的偏移。
4. **为什么静态回放里的控制速度更好，不能直接宣称实车开得更稳？** 回放中的车轨迹和轮速不响应新命令；真实转向死区、滑移、安装与制动误差需要闭环测量。
5. **如何用一句话复述这套方案？** 全局用地形加权网格搜索找到通道并用 Frenet DP/QP 整理成路线；局部围绕路线生成能从当前姿态接上的候选，先排碰撞，再为各候选算速度和代价，最后让 LQR 与底盘保护把选中的结果变成指令。
