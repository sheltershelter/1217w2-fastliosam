# FAST-LIO-SAM 动态点滤除版 · ROS 2 启动说明

适用 Ubuntu 22.04 64 位 Intel / AMD 电脑，ROS 2 Humble，Bash。程序使用 CPU，不依赖 CUDA、显卡训练环境、FRNet 或原车工作空间。首次安装依赖需要网络和 sudo。建议预留 16 GB 内存及 15 GB 可用磁盘。默认使用同一台电脑接收传感器并运行算法。

**想先看到小车怎样在地图上移动，完成第 1 节后运行 `bash run.sh view-prior`。** 想重新建立整张 L 区域地图，请看第 3 节。实车接入见第 4 节。

## 1　首次安装和编译

在放压缩包的文件夹空白处右键，选择“在终端中打开”。如果主目录已有同名文件夹，请选一个新的解压位置，避免把两个版本混在一起。不要在另一个 ROS 工作空间的 src 内解压。请先退出 Conda 环境。

```bash
# 如果系统没有 unzip，先运行 sudo apt-get install unzip
unzip FASTLIO_L1059.zip -d "$HOME"
cd "$HOME/fastlio_dynamic"
bash install_deps.sh
bash build.sh
```

- 安装脚本检查已安装的包。若是新装 Ubuntu，请先完成系统软件更新。没有 ROS 软件源时，脚本会配置 Ubuntu Universe 和包内的官方 ROS 2 Jammy 软件源，再用 apt 安装缺少的依赖。仅检查可执行 `bash install_deps.sh --check`。软件源已损坏或网络不可用时，先处理 apt 报错。参见 [ROS 2 Humble 官方安装说明](https://docs.ros.org/en/humble/Installation/Ubuntu-Install-Debs.html)。
- 编译脚本把随包的 GTSAM 4.2 解到本目录的 .deps 下，校验 SHA-256，编译主程序、消息接口及实车驱动。无需自行克隆 GitHub。每条启动命令会加载环境。不要使用 sudo 编译和运行。
- 看到“编译及动态链接检查通过”即可继续。若显示 `cc1plus: Killed`，关闭其他大型程序，再运行 `JOBS=1 bash build.sh`。仅离线使用可运行 `bash build.sh --core-only`。编译后要移动目录，请在新位置从 ZIP 重新解压编译。

## 2　不接小车，先验证安装

示例包中 `example/demo` 是原 1059 包第 28 至 36 秒的片段，只有 80 帧雷达、800 帧 IMU 和 800 帧 GNSS。示例定位使用随包附带的完整 L 区域地图，示例建图只生成这 8 秒的小地图。

```bash
cd "$HOME/fastlio_dynamic"
bash run.sh map
bash run.sh prior
```

本机快速测试输出约 5.45 万个保留点，Prior 输出 72 帧地图位姿。查看 `runs/last_prior/trajectory_map.csv`，首行为列名，后面每行是一个位姿。输出点数、帧数可能随计算机或回放方式浮动。

**想看动画时，以下命令逐条执行，前一条结束后再执行下一条。**

```bash
bash run.sh view-map
bash run.sh view-prior
bash run.sh show
```

前两条自动打开 RViz 并以 0.5 倍速播放原始传感器话题，结束后自动关闭。可在末尾加 `--rate 1`。不要同时开启其他回放。灰蓝色为地图，绿色为当前激光扫描，橙线为轨迹，车辆坐标轴红色指向前方。第三条单独查看完整的示例 PCD，关闭窗口即可退出。示例包还有 `example/static_3d.png` 和 `example/before_after.png` 可直接打开。

## 3　用完整 1059 录包建图、标定、定位

完整录包 `mapping_2026-12-10_1059.zip` 与 `FASTLIO_L1059.zip` 在同一个交付文件夹内。回到该文件夹，右键重新打开终端，再解压录包。若已解压，BAG 指向同时含 metadata.yaml 和四个 .db3 文件的目录。路径变量在当前终端有效。

```bash
unzip mapping_2026-12-10_1059.zip -d "$HOME/fastlio_dynamic/bags"
cd "$HOME/fastlio_dynamic"
BAG="$PWD/bags/mapping_2026-12-10_1059"
bash run.sh map "$BAG"
MAP="$(readlink -f runs/last_map)"
bash run.sh calibrate "$MAP" "$BAG" 100
bash run.sh prior "$BAG" "$MAP"
bash run.sh view-prior "$BAG" "$MAP"
```

1. **Online 建图** 用雷达和 IMU 估计运动，在结束时用优化后的关键帧滤除动态残影。上面的 map 直接读取录包，不用另开 ros2 bag play。想观看建图过程，可用 `bash run.sh view-map "$BAG"` 代替 map。正式复现建议用 map，图形回放会受到机器负载影响。
2. **calibrate 标定** 用同次建图录包的前 100 秒，将 GNSS 经纬度、惯导航向与地图关键帧对齐，写入新地图的 georeference.yaml。此步骤每张图做一次，已有的文件会保留。已配对的示例地图可以跳过标定。短示例缺少足够转弯，不能用来标定。
3. **Prior 定位** 将指定的 global.pcd 转为索引，并校验地图与标定是否成对。GNSS 和惯导航向用于给初始位置和方向，再由点云匹配修正。初始化成功后使用雷达、IMU 与先验地图跟踪，无需手点。此版没有持续加入 GNSS 约束。
4. **应用到另一份录包** 时，保持 MAP 不变，把 prior 或 view-prior 后的第一个参数换成同一场地另一份原始录包目录。用建图包自身定位只能验证流程，评估跨趟效果应换用另一趟数据。未指定地图时固定读取 example，与最近一次建图无关。

### 在哪里看结果

每次运行创建独立的 runs 子目录，终端会打印绝对路径。last_map 和 last_prior 分别指向最近成功的建图结果和定位结果。请在下一次建图前记下要保留的 MAP 绝对路径。

| 文件 | 用途 |
|---|---|
| runs/last_map/global.pcd | 已做动态点滤除，供定位使用 |
| runs/last_map/unfiltered.pcd | 滤除前的地图 |
| runs/last_map/dynamic_candidates.pcd | 被剔除的候选点，零候选时没有此文件 |
| runs/last_map/keyframe_pose.txt 和 scans/ | 优化后关键帧位姿与扫描 |
| runs/last_prior/trajectory_map.csv | 时间戳（秒）、地图坐标 x、y、z（米）和姿态四元数 qx、qy、qz、qw |
| 各次运行目录下的 run.log 和 params.yaml | 算法日志和实际使用参数 |

```bash
bash run.sh show "$MAP/global.pcd"
bash run.sh show "$MAP/unfiltered.pcd"
bash run.sh show "$MAP/dynamic_candidates.pcd"
head -n 4 runs/last_prior/trajectory_map.csv
```

**不要用建图过程中的绿色点云判断滤除结果。** 当前扫描会显示行人。最终导出时，程序把地图划为 20 cm 的小格，统计多帧中激光打中该格和穿过该格打到更远处的次数。穿过至少 3 帧、次数达到命中次数的两倍、命中不超过 4 帧，并避开反复观测的稳定表面后，才把点列为候选。它能减弱运动残影，无法保证每个人都被识别。Prior 不会改写原地图。

本机完整 1059 参考结果为 99 个关键帧、1,544,451 个输入点、141,582 个动态候选点、1,402,869 个保留点。标定用 54 个关键帧，平面拟合残差约 0.107 m，仅反映拟合效果。录包最初约 2.3 秒只有雷达，可能短暂显示 No IMU for lidar scan。若贯穿全程则需检查话题和时间戳。

## 4　连接同一台小车

该配置对应 RS-Fairy 48 线、DETA100 惯导和当前安装外参。换车需要重核雷达型号、安装方向、雷达到 IMU 外参、话题名和时钟。换场地需要重新建图和标定。命令只涉及采集、建图和定位，不发送底盘控制指令。

**终端 1，查看网卡并启动传感器。** 下方 eno1 换成对方实际有线网卡名。传感器 UDP 目标 IP 要与该电脑有线网卡匹配。原车网关为 192.168.1.10，原接收机曾用 192.168.1.20/24。先核对设备配置，避免同网段地址冲突。脚本不会修改网络。

```bash
cd "$HOME/fastlio_dynamic"
ip -br -4 addr
ping -I eno1 -c 3 -W 1 192.168.1.10
bash run.sh sensors eno1
```

**终端 2，检查实际输入。** 驱动启动后执行。约 6 秒后显示三路数据的频率和最大间隔。参考值为雷达 10 Hz、IMU 100 Hz、GNSS 消息约 100 Hz。端口分别为雷达 UDP 6699/7788、惯导 UDP 8001。能 ping 通只说明网络可达，还要看是否实际收到了正确格式的数据。

```bash
cd "$HOME/fastlio_dynamic"
bash run.sh check
```

**已有 L 区域地图，要看车在哪里。** 在地图有覆盖、能扫到固定结构的位置开始。终端 1 保持运行，终端 2 继续执行下列一条。使用自己新标定的地图时，改用 `bash run.sh live-prior runs/last_map` 或明确指定地图目录。

```bash
bash run.sh live-prior
```

**需要新建地图。** 与 live-prior 二选一。在终端 2 执行下列命令，并建议在终端 3 同步录包，便于随后标定。若计划用本次录包标定，先开录包再开始建图。等待初始姿态稳定后，沿包含转弯的路径采集。

```bash
bash run.sh live-map
```

**终端 3，保存新一趟原始数据。** 记录 /rslidar_points_fairy、/imu/raw_data、/gnss，路径打印在终端。无需保存旧位姿才能重放。

```bash
cd "$HOME/fastlio_dynamic"
bash run.sh record
```

结束时先在建图或定位终端按一次 Ctrl+C，等程序完成地图导出或轨迹保存。再在录包终端按一次 Ctrl+C，等 metadata.yaml 写完。最后关闭驱动。如果仅录包也可以在回到室内后用第 3 节命令离线处理。

**新场地首次定位前**，先把下面的录包路径换成终端 3 打印的实际路径，再标定并用录包自检。下一次实车定位使用同一地图目录。若校验不通过，先检查是否用了同次采集的建图结果与录包、是否有有效 GNSS 位置和惯导绝对航向、标定时段内是否有足够转弯。可延长标定时段。

```bash
cd "$HOME/fastlio_dynamic"
BAG="$PWD/bags/替换为实际录包名"
MAP="$(readlink -f runs/last_map)"
bash run.sh calibrate "$MAP" "$BAG" 100
bash run.sh prior "$BAG" "$MAP"
# 下次接车并启动传感器后
bash run.sh live-prior "$MAP"
```

## 5　选做，复核 6 至 15 cm 的疑似脚部残影

标准动态点滤除默认开启。低矮残影复核是额外的试验步骤，需要同一坐标系的地面 PCD、关键帧扫描和动态候选点。完成第 3 节完整包建图、标定后可以执行下列命令。脚本会检查随包地面是否与重建地图匹配。若校验不符，应换成这次新地图自身的地面点云。不要直接把地图坐标 Z 低于 0.15 m 的点全部删掉。

```bash
bash run.sh low "$MAP" example/ground.pcd
bash run.sh show runs/last_low/global.pcd
bash run.sh prior "$BAG" runs/last_low
```

程序只复核接近行驶轨迹、邻近其他动态候选、且有多次射线穿过证据的低点。原 1059 参考结果额外剔除 39 个候选点，另存 1,402,830 点试验地图。默认定位仍使用标准滤除版。低于 6 cm 的点保留以减少地面误删。

## 6　如何判断定位正常

- 日志中的 loaded prior ikdtree snapshot 说明索引加载完成。出现 GNSS prior seed 和 refined，且终端提示已输出地图位姿，才表示初始化已通过。再检查轨迹是否连续、当前扫描和固定墙面是否重合。12 月 15 日的实车包用本版回放时约 43.2 秒后首次输出，随后 889 帧。场地覆盖、初始航向和匹配条件会影响启动时间。
- 长时间出现 prior init alignment failed 时，核对地图版本、所在区域、GNSS 有效性和点云时间戳。查看实车话题时另开终端执行以下命令。/Odometry 是 odom 坐标下的里程计，地图下位姿请查看 TF 或导出的 CSV。
```bash
cd "$HOME/fastlio_dynamic"
source env.bash
ros2 topic hz /Odometry
# Ctrl+C 结束查看频率，再查看地图中的位置和姿态
ros2 run tf2_ros tf2_echo map base_link
```
- 实车默认 ROS_DOMAIN_ID=114，回放为 115，静态查看为 116，均为 ROS_LOCALHOST_ONLY=1。若实车已有自己的驱动，请勿重复启动，先让它和算法使用同一 ROS 域及相同的三个话题。雷达字段要求 x/y/z/intensity 为 float32、ring 为 uint16、timestamp 为 float64 秒。
- 无桌面时使用 map / prior。实车可加 --no-rviz。遇到图形卡顿可改用快速离线模式，或降低 view-prior 的 --rate。所有命令可通过 `bash run.sh help` 查看。

## 代码和版本

基于 [RightTr/FAST-LIO-SAM](https://github.com/RightTr/FAST-LIO-SAM/tree/bfe9453c55e90b791d00ed2e5edae062b3976aa8) 修改。动态点滤除在 src/FAST-LIO-SAM/include/map/dynamic_filter.hpp 与 src/globalGraph.cpp，GNSS 初始化与轨迹导出在 src/FAST-LIO-SAM/src/laserMapping.cpp。部署副本支持独立输出目录，雷达 SDK 编译为 XYZIRT。组件的版权和许可证声明保留在各源码目录。vendor 包含 ROS Humble 的 GTSAM 4.2.0 amd64 包，以及 [ROS 2 官方软件源配置包](https://github.com/ros-infrastructure/ros-apt-source/releases/tag/1.3.0) 和校验值。

本交付包含现场地图、地面参考、GNSS 经纬度标定、8 秒示例和完整 1059 录包，请仅向可接收现场数据的人员转发。
