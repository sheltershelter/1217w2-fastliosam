# SCOUT MINI 第二轮地面恢复条件复核

2026-12-12 在隔离目录构建新版 grid_cost_map。对照版本为安装在 W2 的第二轮程序，两者使用相同的 W2 参数。所有实录回波都保留，包括疑似网线点。没有运行底盘或控制器。

## 录包依据

按 W2 的 0.30 m 世界栅格、车体坐标 x 从 −3 m 到 8 m、左右各 2.5 m 统计。地面高度使用扫描时刻的地图坐标。栅格归属按车体 z = −0.1225 m 投影，和节点一致。统计的是预处理后地面点，未标注行人是否离开。

| 12 月 11 日录包 | 可取得扫描时刻 TF 的帧数 | 帧间隔中位数 | 每格 1 点的格次 | 2 点 | ≥3 点 |
|---|---:|---:|---:|---:|---:|
| 16:04 | 1488 | 99.96 ms | 203101 | 190304 | 55758 |
| 16:08 | 1441 | 99.96 ms | 200437 | 179020 | 50358 |

16:04 缺少配对非地面点云，只用于统计密度。16:08 中，筛选此前有非地面命中、当前九宫格无非地面点、当帧地面高差不超过 6 cm 的格次，得到 16512 格次。其中 13807 格次只有 1～2 点，占 83.6%。相邻合格观测间隔中位数约 100 ms，95 分位约 199 ms。该筛选未检查代价、硬障、轨迹及等待时间，不能作为可放行数量。

16:08 的 1441 帧中有 1339 帧在距车辆原点 2.5 m 内至少出现一个分类地面点。覆盖范围随位置、姿态和方向变化。即使其他方向有地面点，右后方世界格 (60, 2) 和两组疑似网线点投影到的左前方世界格 (56, 6) 在最后 109 帧中都没有地面点。现有四圆扫掠在这两段没有碰到较远的右后方未知格，左前方仍受阻。见[原始回波对照](turn030.md)。

## 修改后的判断

- 保留连续 3 帧且每帧至少 3 点的路径。新增稀疏路径，最近 6 帧中至少 5 帧在同一世界格看到地面，含当前帧。观测跨度 0.35～0.55 s，单帧最多计 3 点，总计至少 9 点，所有参与帧的地图高程极差不超过 6 cm。按 10 Hz 可容忍一次该格漏观测。保留原总点数下限，增加时间上的重复确认。窗口与门限是工程选值，没有独立真值证明最优。
- 每次有效观测仍要求局部代价在 0～50，单帧高差不超过 6 cm。本格或八邻域命中、实测代价不合格、单帧地面起伏过大都会中断累计。时间重复、配对或定位失效、扫描间断超过 0.25 s 同样中断。没有当前地面观测时不解除。
- 保留轨迹离开复核、未确认移动至少等待 15 s、硬障保护 2 s、地面历史 15 s。解除只撤销该世界格的历史阻断，其他重叠格和当前障碍仍生效。未改动四圆扫掠、0.50 m 高代价检查或控制器。

## 回放验证

两次对照分别使用可配对的全段和从第 130 秒开始的末段。节点在本机域 196 中运行，输入包含点云和对应时刻的 TF。没有将车端时延和丢包作为测试条件。两个节点重建的全局图完全相同，与录包的全局图有 9 格差异。

| 录包区间 | 原版解除次数 | 新版解除次数 | 其中走稀疏路径 | 未知变低代价格次 |
|---|---:|---:|---:|---:|
| 15.72～159.67 s，1441 帧 | 36 | 174 | 163 | 4731 |
| 129.88～159.67 s，299 帧 | 6 | 21 | 18 | 40 |

解除次数按世界格的阻断事件计数，同一位置再次命中、解除可重复计数。稀疏路径也可能较原有路径提前解除，所以稀疏解除次数与净增次数不同。格次按局部地图栅格逐帧累加，不能换算成独立障碍物数量或安全通行率。

完整对照中，新版提前解除 66 次、常规等待后解除 108 次。两版所有 5248167 个原代价大于 50 的格次输出值相同。共有 523 帧出现未知变低代价，原 0.905 m 整圆中变化 0 格次。当前四圆及 0.50 m 高代价检查下，77° 转正仍为 0/41 帧通过，158° 仍为 0/68。未验证实车闭环，也不能从回放断定盲区内此时无人。

首次全段回放在 111.205406 s 和 111.304981 s 出现异常。对照程序在原 0.905 m 圈内 44 格全部未知，两帧分别有 4563 和 4554 格输出差异，远超历史模块能影响的范围。这两帧双方均未解除任何记录。增加回放时钟重发和对区域外差异的断言后，第二次在 101.324864 s 再次出现区域外差异并停止。两次均有沙箱 UDP 通信告警。解除 UDP 限制后，第三次对照在 99.732540 s 出现 6 个历史区域外的高代价差异，旧版调试日志比新版晚约 100 ms，未确认根因。前三次全段结果均弃用。最终全段对照保留高代价和区域外逐格检查，在等待节点输出时补发同一时刻的时钟和 TF，不重发点云、不调整节点参数。只比较同一输入下的算法输出，不能把本机回放当成车端通信稳定性验证。

4 项 CTest 全部通过。障碍记忆单元测试另以 AddressSanitizer 和 UndefinedBehaviorSanitizer 运行，通过且未报告泄漏。节点合成场景在目标位置重新命中并等待超过 15 s 后，连续输入 6 帧，其中第 4 帧漏观测，其余每帧 2 点。原版 6 帧都是未知，新版前 5 帧未知，最后一帧代价为 0。另一个场景中实测硬障输出 100，重新出现单次非地面回波后保持未知。

[统计与结果](recovery_result.json)中 sampling 的分位数顺序为 10%、50%、90%、95%，点数分组为 1、2、至少 3。previous_totals 与 motion_totals 依次记录提前解除、常规等待后解除、其中走稀疏路径。changes 各行是秒数、变化格数和原 0.905 m 圈内变化格数。

## 复现方法

在工作区根目录执行，previous 指向本轮修改前的 W2 程序。省略 --full-history 时从录包第 130 s 开始，独立初始化两个节点。两段回放有重叠，结果不能相加。

```bash
set -e
source /opt/ros/humble/setup.bash
source install/setup.bash
source ~/.cache/scout-continuous-w2/install/local_setup.bash
previous=~/.cache/scout-continuous-w2/install/grid_cost_map/lib/grid_cost_map/build_cost_map
w=/tmp/w2_recovery
d=docs/continuous_terrain_replay/w2_history_20261212
b=/home/shelter/bags_tmp/w2_align_20261211_1608/w2_align_20261211_1608_0.db3
export ROS_LOCALHOST_ONLY=1 ROS_DOMAIN_ID=196 ROS_LOG_DIR="$w/roslog" PYTHONDONTWRITEBYTECODE=1
cmake -S src/planning/grid_cost_map -B "$w/build/grid_cost_map" -DCMAKE_BUILD_TYPE=Release -DBUILD_TESTING=ON -DCMAKE_INSTALL_PREFIX="$w/install/grid_cost_map"
cmake --build "$w/build/grid_cost_map" -j3
ctest --test-dir "$w/build/grid_cost_map" --output-on-failure
cmake --install "$w/build/grid_cost_map"
source "$w/install/grid_cost_map/share/grid_cost_map/local_setup.bash"
python3 "$d/ground_support.py" /home/shelter/bags_tmp/*1604/*db3 "$b"
python3 "$d/replay.py" "$w/install/grid_cost_map/lib/grid_cost_map/build_cost_map" "$b" "$w/full" --previous-motion "$previous" --save-turn-grids --full-history
g++ -O2 -std=c++17 -Isrc/planning/local_planning/include "$d/turn030.cpp" -o "$w/check"
python3 "$d/turn030.py" "$w/check" --grids "$w/full/turn_grids.npz"
```
