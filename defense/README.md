# 室内移动机器人导航 · 期末答辩素材

**组员先看 [逐页编排与讲稿提示](OUTLINE.md)，再下载 [离线素材包](starter.zip)**（点 Download raw file）。解压后可直接插入图片、视频，用 CSV 生成可编辑图表。文件名开头的数字对应建议页码。虚拟机端另读 [采集和发布任务](VM_AGENT.md)。

本版整理自 `a67b0c5` 及此前实验。当前在跑的独立评测、新录屏和自主 SLAM 证据尚未收录。先排第 1–7、9–10 页，等新数据回来后更新第 8、11、12 页和第 4 页的建图状态。**最终主结果请以明确标注协议、模型和任务数的新表为准。**

## 可以立即使用的内容

| 页码 | 文件和来源 | 使用说明 |
|---|---|---|
| 3、5 | [BEV 测试图](../experiments/figures/bev_fixtures.png) · [节点接口](../ros2_ws/src/bev_pkg/README.md) | 图是测试样例，实时运行画面请另取 RViz 的 /bev_grid |
| 4、8 | [住宅](../experiments/review_20261217_172237/unseen_v3/figures/unseen_home.png) · [窄门](../experiments/review_20261217_172237/unseen_v3/figures/unseen_rooms_narrow.png) · [密集障碍](../experiments/review_20261217_172237/unseen_v3/figures/unseen_clutter_open.png) | 每张图 4 个任务，适合单独放宽屏。住宅用课程地图，另两张为合成布局。三图均为轨迹叠加图 |
| 6 | [候选模型配置](../models/ppo_s103_500k/config.yaml) · [训练记录](../models/ppo_s103_500k/training_result.json) · [安全节点](../ros2_ws/src/safety_pkg/src/safety_node.cpp) | 实测前视使用运行时覆盖值，以回合日志为准 |
| 7、8 | [系统对照原表](../experiments/review_20261217_172237/unseen_v3/paired_unseen.csv) · [作图表](data/08_system.csv) · [逐任务差值](data/08_pairs.csv) | 已探索的 12 项。时间差为 PPO 减 Nav2，负数表示 PPO 较快 |
| 9 | [局部对照原表](../experiments/ppo_multimap_opt_20261217_235043/fair_unseen_0.8/paired_fair.csv) · [配对表](data/09_s43.csv) · [本轮报告](../experiments/ppo_multimap_opt_20261217_235043/REPORT.md) | s43 的退化案例。旧版仍有定时重规划，不可写成固定路径回放 |
| 10 | [横穿轨迹](../experiments/ppo_multimap_opt_20261217_235043/dynamic_crossing_0.8_v2/figures/dynamic_crossing_0.8_v2.png) · [原始时序](../experiments/ppo_multimap_opt_20261217_235043/dynamic_crossing_0.8_v2/ep_00_s-4.3_-1.4_g+0.5_-0.9.csv) | 位置曲线单独看不出停车时间，配速度时序一起讲。可用离线包 10_speed.csv |
| 11 | [Nav2 住宅演示](../experiments/videos/nav2_home.mp4) 23.47 s · [PPO 住宅演示](../experiments/videos/ppo_home.mp4) 24.27 s · [简单场景](../experiments/videos/ppo_simple.mp4) 13.67 s | 旧版演示，仅展示运行流程。两段住宅视频合计约 48 s，适合作为新版缺席时的备选，不能根据视频时长计算成绩 |
| 11 备用 | [PPO 轨迹回放](../experiments/videos/ppo_home_goal_23_overlay.mp4) 38.4 s | CSV 轨迹动画，必须标明回放。避免与实录混淆 |

## 两个容易讲错的地方

1. 开题报告第 6 页要求 **5–10 张过程截图和不超过 1 分钟的运行视频**。加载已有栅格地图、程序生成地图、自主 SLAM 建图是三类不同证据。只有具备实际建图记录、保存的 YAML/PGM 和重载验证，才把自主建图列为已完成。
2. 当前完整系统开发集有时间优势，旧局部对照测的是另一版模型。把两组数据分别放在第 8、9 页。没有物理接触传感器的场景将碰撞率填为“未测量”。安全干预计数、近距采样和碰撞次数分列。

## 交接

新素材由 VM 从此分支建立独立的 `presentation/media-日期时间` 分支，入口为 `defense/latest/README.md`。新分支必须附素材 ZIP、来源清单和缺失项。以 VM 返回的实际链接为准。本目录的 [来源清单](SOURCES.csv) 可追溯离线包中的原始文件。
