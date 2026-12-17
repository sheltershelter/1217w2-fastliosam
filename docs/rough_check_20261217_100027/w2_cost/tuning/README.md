# 第一包 W2 全局代价降权试验

仅针对 field_20261217_100027 和高程校正 B 图。原包、地图和实车安装未变。输出 weighted/verified.npz 保存全局规划节点回传的栅格 grid、原点 xy、分辨率 res 和 frame。没有自动加载至导航。单独的 params.yaml 都是诊断对照组，不能实现最终降权。

![区域对比](comparison.png)

## 方法与复现

在当前目录执行。test.sh 调用四个独立本机域，需约 4 GB 可用内存。原始 15 cm、膨胀 0.4 m 基线来自 ../B。raw 仅用于恢复膨胀前障碍位置，按两格半径重建出的硬障碍掩码与基线逐格一致。h18 仅用于寻找敏感区域。pts8 和 pts16 分别改变全局连通区域最少高点数。

```bash
source /opt/ros/humble/setup.bash
bash test.sh
python3 scans.py
python3 hold.py
python3 weighted.py
python3 compare.py > stats.csv
bash verify.sh
python3 plot.py
```

每个分卷按雷达消息序号每五帧分别抽第 5 与第 2 帧，约 174–595 秒。使用轨迹近邻扫描中点位姿和建图外参，1.1–9 m 范围，每格每帧至少 4 点，单帧高差小于 7 cm 计平整，15 至不足 80 cm 计高差。未逐点去畸变。两组帧分离但共用地图和场景。高差反复出现至少 4 次的基线硬格为复核样本，不能代表所有真实障碍。未使用轨迹位置作为降权条件。

weighted.py 末段为选用的方案。对 15 cm 与 18 cm 模型发生分歧的已知栅格，复查膨胀前来源。保留重复高差、密集高点、平整证据不足、垂直跨度至少 18 cm 或周围地面支撑不足的硬格及其 0.4 m 膨胀。仅当受影响栅格至少 4 帧平整、高差最多 1 帧、平整帧数至少为高差帧数的 10 倍且无密集高点时，取 18 cm 对照图代价与软代价下限的较大值。原障碍格下限 95，原膨胀区 62。未知不变。verify.sh 将候选结果送入已安装的全局规划节点，检查 /processed_map 返回值。尚未验证路径、定位、局部控制或实车。

stats.csv 中 hard_pct 为关键帧车体中心折线每 2 cm 采样的硬障碍占比，west_pct 限定 34<X<38、30<Y<48。max_run 和 unknown_m 单位为米。demoted 为全图降级数，dense_lost 为密集高点代理样本降级数，repeated 与 hold 分别为调参与留出帧的重复高差检查。没有人工真值，不能推断误判率或安全通行能力。
