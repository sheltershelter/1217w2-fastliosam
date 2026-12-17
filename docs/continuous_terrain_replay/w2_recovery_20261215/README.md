# W2 起步对准的停稳检查与短时恢复

2026-12-16 更新。已切换 W2 实车安装，未启动底盘，尚未验证实车运动。本文对应 [15:24:53 实车复盘](../w2_review_20261215_152453/README.md)。[联测用配置](candidate.yaml)额外保留 W2 安装专有的 NDT 启动检查和车后历史复核。

## 起步、转动与恢复

1. [局部规划](../../../src/planning/local_planning/src/start_turn.cpp)和[跟踪控制](../../../src/control/tracking/src/core_path_follow.cpp)的对准地图、NDT 和对应 TF 年龄上限统一为 500 ms。旋转许可仍为 200 ms，底盘反馈时效仍为 250 ms。常规行驶、INS 缺口降级和急停逻辑沿用原配置。
2. W2 对准期间两端都使用 /chassis/measured_twist 的纵向速度绝对值，最大 0.10 m/s。轮速缺失或无效时禁止放行，不回退到惯导水平合速度。起转、重新起转和转完后交回行驶规划时，另需底盘角速度绝对值不超过 0.10 rad/s，连续 3 个不同时间戳的 NDT 位姿任意两帧的平面距离不超过 10 cm、航向差不超过 0.02 rad，相邻间隔不超过 250 ms。上述三个上限均允许取等号。停稳角速度只在判停时检查。旋转指令线速度始终为零，转动中继续复核转轴偏移与已检查位姿。
3. 已授权期间若地图或定位超龄、中心圆或某个扫掠圆根本没有已知地面，则撤销许可并停车。保留原转轴、原目标方向和 32 秒总计时。等待时使用最新姿态和剩余转角重新执行中心圆、四圆、偏移沿途以及高代价检查。恢复前要求停稳，且暂停后的新地图连续通过至少 1.5 秒，间隔不超过 250 ms。起步即全未知仍不授权。
4. 同一目标最多暂停恢复两次。连续 3 秒没有新的合格扫掠，或单次等待达 10 秒，均中止。路径撤销、扫掠发现高代价障碍、定位跳变、轮速保护触发、转轴超限等不走自动恢复。已中止的目标仍需换目标。停止后可能自动重新起转，现场人员不能把临时停车当作任务结束。

以上容差用于软件判定，低速滑移也可能满足条件。停稳阈值、稳定窗口和重试次数尚未经过实车标定。1.5 秒取值针对本包出现的间歇性全未知，避免几帧好图就反复启动。

## 离线验证

- [目标 8、9 复算](replay.txt)使用录包中的规划模式发布时间作为近似判断时刻，保留原许可转轴和目标方向，调用 C++ 扫掠函数。[逐帧数据](samples.csv)中原中止时刻地图年龄分别约 350.1 和 357.4 ms，两次均通过新时效及几何检查。随后仍会发生缺少覆盖的暂停。按录包静止后的反馈，首次满足所复算的停稳、时效、连续扫掠条件分别需 2.699 秒、2.802 秒，与调整停稳阈值前相同。之后仍存在新的不合格帧。
- 录包复算只是在固定历史轨迹上寻找恢复窗口。没有模拟放行后的实际运动和新观测，也未复现所有调度、通信和互锁条件，不能把这两次计为实车到达。
- [基础测试](tests.txt)包含线速度、角速度和位移的等值与超限检查、500 ms 边界、过期轮速和有效轮速替代惯导等。双节点联测采用独立本地域 193、话题重映射及合成反馈，未连接底盘。

## 在工作区根目录复核

```bash
source bags/w2_140126_env.bash
export ROS_LOCALHOST_ONLY=1 ROS_DOMAIN_ID=193
D=docs/continuous_terrain_replay/w2_recovery_20261215
V=docs/continuous_terrain_replay/w2_review_20261215_152453
H=$(mktemp -d)
for pkg in src/planning/local_planning src/control/tracking; do
  b="$H/$(basename "$pkg")"
  cmake -S "$pkg" -B "$b" -DCMAKE_BUILD_TYPE=Release -DBUILD_TESTING=ON
  cmake --build "$b" -j2
  ctest --test-dir "$b" --output-on-failure
done
python3 "$V/read.py" "$H"
g++ -std=c++17 -O2 -Isrc/planning/local_planning/include "$V/probe.cpp" -o "$H/probe"
PYTHONPATH="$V:$PYTHONPATH" python3 "$D/replay.py" "$H"
python3 "$D/smoke.py" "$H/local_planning/local_planning" "$H/tracking/main_path_follow" "$D/candidate.yaml" "$H/smoke.log"
```

### 双节点联测结果

[28 个阶段](smoke.json)通过。底盘反馈为 -0.10 m/s、0.10 rad/s 时允许起转，单项绝对值 0.1001 时禁止起转，旋转中轮速断流后制动。其他场景包含惯导水平速度为 0.088 m/s 但轮速为零、NDT 位移尚未稳定、地图断流、NDT 断流、整圆暂时未知、复核时出现障碍、定位突跳、长时间断流和重试次数耗尽。[状态切换日志](transitions.txt)显示三次停车后恢复，超过次数、硬障碍、位置突跳和超时均中止。

早期启动复测曾出现地图正常但定位和反馈未就绪，节点保持停车。联测脚本原先只等待每个话题至少一个订阅者，新增轮速订阅后无法确保两个节点都连接。改为等待全部预期订阅后，连续三次单独复测启动、全未知和惯导速度偏高场景均通过。不能据此断定早期故障唯一原因。

### 2026-12-16 W2 安装复核

已按 bags/w2_140126_env.bash 指向的安装路径更新局部规划、跟踪和试验配置。[三个文件的 SHA-256](installed.sha256) 已核对。旧版文件备份位于 `/home/shelter/.cache/scout-continuous-w2/backups/alignment_20261216_000217`，已校验。

直接使用安装后的程序和参数文件完成 [28 阶段隔离联测](installed_smoke.json)，全部通过。未启动底盘。短时停车后可能自动恢复旋转，不能根据暂停状态判断任务已结束。
