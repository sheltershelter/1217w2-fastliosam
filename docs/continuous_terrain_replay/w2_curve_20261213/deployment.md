# SCOUT MINI 方案一、二 W2 部署记录

2026-12-13，ROS 2 Humble。已将通过测试的全局、局部、跟踪、配套 common 消息和录包配置切换至 `/home/shelter/.cache/scout-continuous-w2/install`。使用目录原子交换，保留上一版。未改常规安装、地图、栅格生成程序、传感器程序或底盘程序。未实施方案三。所有验证进程已退出。

## 使用范围

仍按原 W2 流程加载环境，启动导航时指定 `navigation_params_file` 为 W2 的 [scout_mini_continuous_trial.yaml](../../../src/common/config/scout_mini_continuous_trial.yaml)。下次按此配置启动即可生效，不用再叠加第二份 YAML。普通导航 YAML 没有打开两项试验。下面只设置终端环境、检查路径，不启动车辆。

```bash
cd /home/shelter/ros2_ws
source /opt/ros/humble/setup.bash
source install/setup.bash
source ~/.cache/scout-continuous-w2/install/local_setup.bash
W2_PARAMS="$(ros2 pkg prefix common)/share/common/config/scout_mini_continuous_trial.yaml"
echo "$W2_PARAMS"
```

- 方案一启用全局备选走廊和曲率软约束重试。优先常规 0.50 m⁻¹，恢复上限 1.20 m⁻¹，保留净空检查。
- 方案二启用低速急弯候选和跟踪器指令限幅。曲率上限 2.0 m⁻¹，速度上限 0.20 m/s，角速度与角加速度上限分别为 0.30 rad/s、0.30 rad/s²。包含起步和航向纠偏制动修复。局部与跟踪开关需配套启停。
- [实装参数读回](installed_parameters.json)确认四圆起步转正、0.50 m 高代价半径、15 s 地面记忆、2 s 历史硬格、动态障碍记忆仍生效。急弯时旧路径接口发布空路径，使用 W2 配置的 record_navigation 会额外记录 `/local_planning/curve_profiled_path`。启用全局动态重规划时，旧路径为空可能导致无法沿用旧路线。
- 此次未运行底盘或下发实车运动指令。启动检查使用仅本机的独立 ROS 域和重映射的指令、制动、目标话题。

## 验证

- 三包共 8 项 CTest 通过。多周期、两档模拟起动门槛、每周期重规划和理想运动反馈结果见[第二轮复审](startup.md)。实车起动门槛、起动偏航和实际制动距离未标定。
- 使用安装版 planning_control 启动文件，分别在全局动态重规划关闭与开启时检查。确认 4 个节点参数和新消息的发布、订阅关系，无目标时指令为零、制动为真。录包清单已核对。没有运行实际底盘、定位或录制任务。
- 安装版全局规划使用已部署的单份 YAML 重放 16:08 的 15 个请求，7 个成功，输出与部署前双开结果逐字节一致。四组复测均与[原始复核结果](global.json)一致，原配置和单开软约束为 5/15，单开走廊和两项全开为 7/15。已将对照脚本改为显式指定两个开关，避免新默认值污染基线。
- 额外的起步转向合成测试中，新旧版均出现过未授权。车角硬障仍被旧地图观测到时就发新目标，可能使停车锁定持续。另有外围未知格测试间歇阻断，未确定具体原因。增加先清空障碍再发送新目标的阶段后，使用 W2 的 navigation_fastdds.xml 连续两次通过 77°、158°、内部未知、障碍撤销和转轴偏移检查。该结果不能证明间歇现象已消除。未放宽实车停车保护。

## 安装版带目标联测

[测试脚本](installed_chain.py)直接启动 W2 的局部规划器和跟踪器，输入 5 m 参考线、合成短横障案例 5157、带时间戳的目标以及持续静止的模拟定位与速度反馈。所有目标和运动指令话题均在本机独立域重映射。测试未启动底盘，也没有实际移动机器人。

[三轮结果](installed_chain_results.json)均收到 14～15 条非空急弯轨迹和 27 条正向速度指令。每轮峰值 0.19429 m/s，未超过本路径的限速。按 20 Hz 折算，最大正向加速度指令为 0.16887 m/s²，最大角加速度指令为 0.05342 rad/s²。该案例曲率低于固定圆弧测试，限幅随轨迹变化。加入车前硬障碍后，轨迹清空、通行许可撤销，末 6 个控制周期速度均为零并制动。

这个测试检查静止反馈下是否能持续爬升和接收障碍停止信号，不能推断车辆已绕过横障。若实车因机械阻滞或其他原因一直不动，指令仍可能升到路径限速。静摩擦释放瞬间的车体响应和制动距离尚未实测。

复现时先按上文加载 W2 环境，再在工作区执行以下命令。

```bash
export ROS_LOCALHOST_ONLY=1 ROS_DOMAIN_ID=196 PYTHONDONTWRITEBYTECODE=1
export FASTRTPS_DEFAULT_PROFILES_FILE="$(ros2 pkg prefix running)/share/running/config/navigation_fastdds.xml"
python3 docs/continuous_terrain_replay/w2_curve_20261213/installed_chain.py "$(mktemp -d)"
```

## 备份与回退

[备份及安装校验目录](/home/shelter/.cache/scout-continuous-w2-backup-pre-curve-20261213)保存了初始副本、校验清单、切换脚本与测试记录。原 W2 511 个文件，新版 532 个文件，忽略 Python 字节码缓存。常规安装 1066 个文件哈希不变。先停止使用 W2 的节点再回退。脚本拒绝覆盖与记录不符的安装目录，只切换安装副本，不回退工作区源码。回退后应使用安装目录中的旧版 W2 配置。

```bash
python3 /home/shelter/.cache/scout-continuous-w2-backup-pre-curve-20261213/install_w2.py restore
```
