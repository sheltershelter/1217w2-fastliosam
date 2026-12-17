# W2 与 FAST-LIO-SAM 离线对照试验

## 2026-12-16 第一步　原 W2 基准

从 bags/w2_140126_env.bash 解析启动输入，未启动 ROS 节点。00_baseline/snapshot 按 HOME 相对路径保存了 153 个文件。包含原地图与标定、启动脚本、选定包的安装程序和配置、源码参数对照和已有录包元数据。未复制数据库、系统依赖或完整安装树，不能作为独立运行环境。

- [启动输入](00_baseline/launch_inputs.txt) 和 [软件包路径](00_baseline/prefixes.tsv)。NDT 来自 ros2_ws/install，规划、控制及 common 来自 W2 缓存安装。
- [参数差异](00_baseline/params.diff)。安装版多启用 gate_startup_history 与 enable_rear_history_review。后续沿用安装版。
- auto_drive 默认启用 GNSS、全局障碍重规划和底盘，自动净空关闭，航向目标文件为空。离线测试避免直接启动带底盘的整车入口。
- 建图包 140122 和主验证包 152453 均有 metadata.yaml。补充包 151323 缺元数据，见[分卷只读检查](00_baseline/151323.txt)。后续如需标准回放，在独立目录重建索引并验证，保留原包。

在 00_baseline 下执行以下命令可复核副本和原件。原件变化会导致第二条报告差异。

```bash
sha256sum --quiet -c snapshot.sha256
sha256sum --quiet -c originals.sha256
```

下一步使用 140122 离线建图。尚未执行。
