# PPO 多地图局部导航优化与 Nav2 公平对照报告

- 仓库工作树：`/home/qiqi/ros2/ROS2proj_review`
- 分支：`vm/ppo-multimap-opt-20261217`
- 最终代码提交：`a93eae0`（新分支 `vm/ppo-multimap-opt-20261217`）
- 基线提交：`4251dfcbaeeb1aab2966c7c9e7df64366fa68e52`（包含 `review/ppo-final-874` 的 `369860b` 与上一轮 Gazebo 复测）
- 基线要求提交：`369860b58b2f27995bbbeb189a9379e8a38d13d6`
- 未修改 `main` / `develop`；未修改地图、机器人足迹、到达半径、安全层参数或碰撞判据；未降低 Nav2 速度或规划能力；未删除任何失败回合。
- 所有新结果目录：`experiments/ppo_multimap_opt_20261217_235043/`
- 共享目录副本：`/mnt/hgfs/share_file/vm_ppo_multimap_opt_20261217_235043/`
- 主表运行时的代码为基线提交 + 本分支工作树修改；主表运行后仅将阻塞检测速度阈值由 `0.1` 修正为 `0.05 m/s` 并增加日志，见第 9 节，未混入主表。
- 任务清单 SHA-256：
  - 未见 12 任务 `review/unseen_pairs.json`：`9c47a1f184ad6a77ff03c4acaff52e2c7e4fb5e3c1f0c5214d47f771de284005`
  - 已知 32 任务 `review/known_pairs.json`：`b22b31e5522be2816696a32024b5235d277d9ad280084b142fedc22111abbbe4`
- 静态场景无物理接触传感器：`episodes_with_obstacle_data=0`、`episodes_with_contact=null`，因此**静态碰撞率未测量**，不能写成 0%。

## 1. 复核现有实验

| 命令 | 结果 |
| --- | --- |
| `python3 training/scripts/verify_project.py` | FAIL：首个不匹配为 `ros2_ws/src/rl_nav_pkg/rl_nav_pkg/launch_support.py`（本轮修改了该文件；上一轮还修改过 `setup/eval_home_goals.py`），未伪造或回退既有修改 |
| `.venv/bin/python models/ppo_s103_500k/deployment/verify_bundle.py` | PASS：manifest hashes and deterministic inference reference；PASS：rclpy and SB3 import in the same interpreter |
| `.venv/bin/python models/multimap_opt_s43_150k/deployment/verify_bundle.py` | PASS：manifest hashes and deterministic inference reference；PASS：rclpy and SB3 import in the same interpreter |
| `bash training/scripts/build_ros_interfaces.sh` | 5 packages finished |
| `.venv/bin/python -m pytest -q training/tests/unit` | 98 passed |
| `python3 review/recheck.py archive` | 已执行，输出 `experiments/review_20261217_233849/`；归档复核：原 PPO 已知 31/32、候选 30/32、Nav2 30/32；未见 11/12、12/12、12/12，与上一轮报告一致 |

运行前后均检查了 ROS/Gazebo 进程，未发现需要清理的遗留进程；评测脚本自带的进程守卫在每次回合前后检查并只清理本回合进程组。

## 2. 训练模型与选择规则

- 新增多地图二维训练环境：固定 `home`、`rooms_narrow`、`clutter_open` 三布局 + 25% 程序化双门布局（随机门宽 0.75–1.2 m、通道宽 0.9–1.5 m）；排除已知 32 + 未见 12 的 53 个测试端点（半径 0.5 m）。
- 扰动写入训练/验证配置与 summary：激光噪声 0.02 m、扫描延迟 1 步、控制延迟 1 步、定位偏置标准差 0.04 m、局部目标延迟 1 步、初始朝向扰动 0.15 rad。
- 奖励新增：安全干预惩罚 -0.15、线速度平滑 -0.01、路径偏离 -0.05；保留进度、成功、碰撞、清晰度、角速度平滑等项。安全节点仍是唯一 `/cmd_vel` 出口，未放宽安全参数。
- 三个随机种子各训练 300k 步，按**测试前固定规则**（验证确认成功率优先，其次碰撞/安全违规率、安全干预持续时间、平均成功时间）选择：

| 种子 | 选择的 checkpoint | 验证成功 | 验证碰撞率 | 平均干预时长 | 平均成功时间 | 失败原因 |
| --- | --- | --- | --- | --- | --- | --- |
| 42 | `best_model.zip` @250k | 10/12 (83.3%) | 0.0 | 2.575 s | 19.01 s | stuck 2 |
| 43 | `best_model.zip` @150k | **11/12 (91.7%)** | 0.0 | **1.275 s** | 34.42 s | stuck 1 |
| 103 | `best_model.zip` @250k | 9/12 (75.0%) | 0.0 | 4.842 s | 21.52 s | stuck 3 |

选择种子 43 的 `best_model.zip`（150k 步），导出为模型 `models/multimap_opt_s43_150k`。验证集不包含测试起终点；测试集未用于选择 checkpoint。

## 3. 三方案基线（上一轮同口径 Gazebo 复测）

上一轮报告 `experiments/review_20261217_172237/REPORT.md` 的原始 summary 保留；本报告用同一汇总函数重新计算，结果一致。

### 3.1 已知 32 任务（22 home + 5 rooms_narrow + 5 clutter_open）

| 方案 | 确认成功 | 确认成功率 | 超时 | 平均完成时间 | 平均 `/odom` 路径 | 路径效率 | 安全干预次数（回合数） | 累计干预时长 |
| --- | --- | --- | --- | --- | --- | --- | --- | --- |
| 原 PPO `ppo_v2_recommended` 1.2 m | 31/32 | 96.88% | 0 | 33.381 s | 8.066 m | 0.819 | 75（6 回合） | 19.4 s |
| 候选 PPO `ppo_s103_500k` 0.8 m | 30/32 | 93.75% | 1（基础设施 `home:10` gzserver 崩溃，保留；同条件重跑成功） | 33.173 s | 8.287 m | 0.805 | 2（2 回合） | 0.0 s |
| Nav2 | 30/32 | 93.75% | 1（真实超时 `rooms_narrow:3`） | 33.580 s | 8.157 m | 0.812 | 0（0 回合） | 0.0 s |

### 3.2 未见 12 任务（每图 4 组，冻结清单 V3）

| 方案 | 确认成功 | 确认成功率 | 超时 | 平均完成时间 | 平均 `/odom` 路径 | 路径效率 | 安全干预次数（回合数） | 累计干预时长 |
| --- | --- | --- | --- | --- | --- | --- | --- | --- |
| 原 PPO 1.2 m | 11/12 | 91.67% | 0 | 25.482 s | 6.220 m | 0.864 | 9（2 回合） | 0.4 s |
| 候选 PPO 0.8 m | 12/12 | 100.00% | 0 | 25.267 s | 6.233 m | 0.867 | 1（1 回合） | 0.0 s |
| Nav2 | 12/12 | 100.00% | 0 | 26.367 s | 6.314 m | 0.858 | 0（0 回合） | 0.0 s |

## 4. 新模型 Gazebo 结果

### 4.1 未见 12 任务：固定前视距离对比（新模型 `multimap_opt_s43_150k`）

| 前视 | 确认成功 | TF-only | 超时 | 平均完成时间 | 平均 `/odom` 路径 | 路径效率 | 安全干预次数（回合数） | 累计干预时长 |
| --- | --- | --- | --- | --- | --- | --- | --- | --- |
| 1.2 m | 2/12 (16.67%) | 7 | 3 | 64.85 s | 7.285 m | 0.807 | 210（3 回合） | 365.0 s |
| 1.0 m | 3/12 (25.00%) | 6 | 3 | 62.10 s | 6.893 m | 0.797 | 130（2 回合） | 259.6 s |
| 0.8 m | **5/12 (41.67%)** | 5 | 2 | 55.32 s | 6.032 m | 0.855 | 140（2 回合） | 258.1 s |
| 0.6 m | 3/12 (25.00%) | 7 | 2 | 63.17 s | 7.010 m | 0.783 | 149（2 回合） | 259.8 s |

### 4.2 未见 12 任务：局部目标策略对比（基准前视 0.8 m）

| 策略 | 确认成功 | TF-only | 超时 | 平均完成时间 | 平均 `/odom` 路径 | 路径效率 | 安全干预次数（回合数） | 累计干预时长 |
| --- | --- | --- | --- | --- | --- | --- | --- | --- |
| 固定前视 `fixed` | **5/12** | 5 | 2 | 55.32 s | 6.032 m | 0.855 | 140（2 回合） | 258.1 s |
| 路径曲率 `curvature` | 4/12 | 6 | 2 | 57.78 s | 6.447 m | 0.843 | 131（3 回合） | 261.1 s |
| 局部净空 `clearance` | **5/12** | 5 | 2 | 54.94 s | 6.024 m | 0.856 | 136（2 回合） | 262.1 s |
| 门口居中 `doorway` | 4/12 | 6 | 2 | 56.93 s | 6.357 m | 0.854 | 151（2 回合） | 263.0 s |

实际前视距离记录在每回合日志中：`curvature` 模式实际值在 0.60–0.80 m 之间变化；`clearance`/`doorway` 模式在低净空时切换到 0.60 m，其余为 0.80 m；切换条件为路径曲率或路径净空阈值，不依据目标结果切换。

### 4.3 已知 32 任务回归（新模型 0.8 m 固定前视）

| 地图 | 确认成功 | TF-only | 超时 | 平均完成时间 | 平均 `/odom` 路径 | 路径效率 | 安全干预次数 |
| --- | --- | --- | --- | --- | --- | --- | --- |
| home（22） | 18/22 | 4 | 0 | 71.783 s | 7.943 m | 0.772 | 1（1 回合） |
| rooms_narrow（5） | 4/5 | 1 | 0 | 96.175 s | 10.220 m | 0.661 | 0 |
| clutter_open（5） | 4/5 | 1 | 0 | 100.625 s | 10.950 m | 0.887 | 0 |
| **合计 32** | **26/32 (81.25%)** | **6** | **0** | **79.973 s** | **8.756 m** | **0.773** | **1（1 回合，0.0 s）** |

已知任务未确认明细（均为 TF 到达但 Gazebo 真值距离 >0.30 m）：

- `home_00` `(-3.9,-2.89)->(0,0)`：TF 0.286 m / 真值 0.321 m
- `home_05` `(-3.9,2.51)->(0,0)`：TF 0.262 m / 真值 0.320 m
- `home_10` `(4.2,1.6)->(0,0)`：TF 0.287 m / 真值 0.373 m
- `home_12` `(4.2,1.6)->(2.0,3.0)`：TF 0.278 m / 真值 0.402 m
- `rooms_narrow_02` `(0.0,2.0)->(4.5,1.8)`：TF 0.285 m / 真值 0.307 m
- `clutter_open_00` `(-4.4,-0.5)->(4.4,-1.0)`：TF 0.281 m / 真值 0.312 m

### 4.4 新模型未见任务失败明细（固定 0.8 m）

- 超时（2）：`clutter_open_00` `(4.43,1.23)->(2.03,-1.77)` 140.1 s，54 次干预，最终真值距离 3.976 m；`clutter_open_02` `(-2.92,-2.52)->(-2.81,3.46)` 140.1 s，86 次干预，最终真值距离 5.812 m。两回合均从起点附近即持续 `footprint_overlap`，路径仅 0.31–0.32 m。
- TF-only（5）：`home_01`（真值 0.324 m）、`rooms_narrow_00`（0.307 m）、`rooms_narrow_02`（0.342 m）、`clutter_open_01`（0.323 m）、`clutter_open_03`（0.345 m）。
- 三张地图的 `clutter_open` 4 个未见任务在新模型所有前视/策略下均 0 确认成功，其中 2 个超时、2 个 TF-only。

## 5. 公平局部控制器对照（同一全局路径、同一安全节点）

使用 `fair_local.launch.py`：两侧共用同一地图、起终点、AMCL、Nav2 `planner_server`、`route_manager`（`blocked_timeout=0.0`，不自动重规划）和同一 `safety_node` 参数；Nav2 侧用 `controller_server + velocity_smoother`，PPO 侧用 `local_goal_node + bev_node + policy_node`；两侧 `/cmd_vel` 唯一发布者均为 `safety_node`。新模型 0.8 m 固定前视，同一份未见 12 任务清单：

| 局部控制器 | 确认成功 | TF-only | 超时 | 平均完成时间 | 平均 `/odom` 路径 | 路径效率 | 安全干预次数（回合数） | 累计干预时长 |
| --- | --- | --- | --- | --- | --- | --- | --- | --- |
| PPO `policy_node` | 5/12 (41.67%) | 5 | 2 | 63.40 s | 7.046 m | 0.822 | 90（2 回合） | 265.9 s |
| Nav2 `controller_server` | **12/12 (100%)** | 0 | 0 | 26.28 s | 6.308 m | 0.858 | 0（0 回合） | 0.0 s |

- 共同确认成功 5 个任务：`home_00`、`home_02`、`home_03`、`rooms_narrow_00`、`rooms_narrow_01`。
- 仅 PPO 成功：无。仅 Nav2 成功：`home_01`、`rooms_narrow_02`、`rooms_narrow_03`、`clutter_open_00/01/02/03`。
- 共同成功任务上平均：PPO 63.40 s / 7.046 m，Nav2 28.86 s / 6.990 m。
- 按地图：home PPO 3/4 vs Nav2 4/4；rooms_narrow PPO 2/4 vs Nav2 4/4；clutter_open PPO 0/4（2 超时、90 次干预）vs Nav2 4/4。

## 6. 动态障碍横穿测试

- 有效测试（`dynamic_crossing_0.8_v2`）：home 任务 `(-4.3,-1.38)->(0.5,-0.9)`，障碍物沿 `(-3.0,-2.8)->(-3.0,0.2)` 以 0.14 m/s 横穿机器人路径，新模型 0.8 m 固定前视。
  - 结果：TF 到达（`goal_reached`，45.0 s，路径 4.61 m），但 Gazebo 真值终点距离 0.309 m > 0.30 m，按两级判据记为**未确认**。
  - 安全停车：3 次干预，47 个采样；`footprint_overlap` 连续区间约 13.7–18.8 s，持续约 **5.1 s**；障碍物通过后 **0.2 s** 恢复运动（19.0 s 起 `cmd_v>0.05`）。
  - 最小障碍距离 **0.389 m**；`/obstacle/pose` 与机器人距离 < `0.226+0.18=0.406 m` 的近距/接触样本 30 个。
  - 接触数据可用性：**没有物理接触传感器**；`episodes_with_contact=1` 是按位姿距离阈值统计的近距接触样本，不代表真实碰撞传感器触发。
- 另一条路线 `(-2.5,1.5)->(-2.5,-3.5)`（`dynamic_crossing_0.8`）因障碍物在 home 地图 y≈0.66 m 处被墙体阻挡，实际未横穿路径（最小距离 1.836 m、无安全干预）；该原始记录保留，并视为被拒绝的障碍路线。

## 7. 门口诊断、路径质量与阻塞检测

- 重点任务 19 `(2.4,-2.9,0)->(-3.5,-2.0)` 新模型 0.8 m 诊断（`diagnostics_task19_new_0.8`）：
  - 结果 `goal_reached`，65.7 s，0 次安全干预；地图位置与 Gazebo 真值偏差均值 0.088 m、最大 0.135 m；`/local_goal` 最小净空 0.48 m（0 个采样低于 0.266 m 足迹阈值）；全局路径最小净空 **0.36 m**，0 个路径快照低于足迹阈值（说明该任务下全局路径不再切角）。
  - `/cmd_vel`、`/cmd_vel_rl`、`/global_path`、`/local_goal` 均只有 1 个发布者（`safety_node`、`policy_node`、`route_manager`、`local_goal_node`）。
- 阻塞检测/重规划：`route_manager` 新增阻塞检测（安全原因 `footprint_overlap`/`braking_sweep`、PPO 请求前进、位置进展 ≤0.05 m 持续 ≥2 s），清除局部路径并请求全局重规划，不绕过安全节点、不发布 `/cmd_vel`。
  - 主表运行时阈值为 `blocked_min_rl_v=0.1`；clutter_open 超时回合中 PPO 请求速度约 0.092–0.097 m/s，未达到 0.1 阈值，因此主表日志中未触发 `blocked_replan`。
  - 发现后已将默认阈值修正为 `0.05` 并增加日志，单回合验证 `blocked_replan_check`：clutter_open 任务 40 s 内触发多次 `blocked_replan seconds=2.00 reason=footprint_overlap rl_v≈0.093`，`/planning/status` 记录 `blocked_replans`；但安全层仍因局部障碍持续 `footprint_overlap`，说明仅重规划全局路径不足以解决该起点附近持续重叠，需要后续调整局部目标/起步策略。该验证不混入主表。

## 8. 基础设施失败与原始记录保留

- 主表新实验中的基础设施警告（均保留原始记录）：
  - `known_fixed_0.8/home_13`：结果 `goal_reached`、确认成功，但回合结束时 `gzserver` 退出码 -6（boost thread_resource_error，发生在关闭阶段）。
  - `unseen_fixed_0.6/rooms_narrow_00`：结果 `goal_reached`、确认成功，但回合结束时 `gzserver` 退出码 -6（同上，关闭阶段）。
  - `dynamic_crossing_0.8_v2`：有效动态横穿，结果 TF 到达但真值距离 0.309 m，未确认。
- 上一轮保留的基础设施/超时记录未被覆盖：候选 PPO `home:10` 原始 gzserver -6（已同条件重跑成功并保留原始失败）、Nav2 `rooms_narrow:3` 真实超时、Nav2 未见 `home_02` 启动竞态（门控重试成功）。
- 静态场景碰撞未测量（无接触传感器）；动态场景接触数据为位姿距离统计，非物理接触传感器。

## 9. 代码修改列表

- 训练环境与配置：
  - `training/envs/navrl/env.py`、`config.py`、`evaluation.py`：多布局（home/rooms_narrow/clutter_open + 程序化双门）、随机门宽/通道宽、端点排除、六类扰动、安全干预/线速度平滑/路径偏离奖励、验证统计扩展。
  - `training/layouts/{home,rooms_narrow,clutter_open}.json`、`training/task_splits/excluded_test_endpoints.json`、`config/multimap_opt_s{42,43,103}.yaml`。
  - `models/multimap_opt_s43_150k/`：导出的种子 43 模型包（含 verify_bundle 通过的部署校验文件）。
- ROS 运行时：
  - `model_profile.py`、`launch_support.py`：`lookahead_mode` 配置；支持 0.6/0.8/1.0/1.2 m 前视与 `fixed/curvature/clearance/doorway` 模式；启动日志打印 `[review] model=... lookahead=... m mode=...`。
  - `path_tracking.py`、`local_goal_node.py`：基于路径曲率/路径净空的预先规定自适应前视、门口居中局部目标、实际前视日志与状态上报。
  - `route_manager.py`：阻塞检测与重规划（`blocked_timeout=2.0`、`blocked_progress=0.05`、`blocked_min_rl_v=0.05` 最终值，主表运行时为 0.1）。
  - `path_follow_bridge.py`、`setup.py`：Nav2 FollowPath 桥接节点。
  - `ros2_ws/src/project_bringup/launch/fair_local.launch.py`、`setup/run_fair_ppo.sh`、`setup/run_fair_nav2.sh`、`setup/eval_home_goals.py`：公平局部控制器对照栈与生命周期门控。
- 评测/分析脚本：
  - `review/multimap_eval.py`、`review/fair_local.py`、`review/summarize_multimap.py`、`review/plot_multimap.py`、`review/known_pairs.json`。

## 10. 最终结论（对应 8 个问题）

1. **PPO 是否在多地图上优于 Nav2？**
   - 新训练模型 `multimap_opt_s43_150k` 在未见 12 任务上确认成功率 5/12（固定 0.8 m，最优前视）远低于 Nav2 的 12/12；公平局部对照（同一全局路径/安全节点）下 PPO 5/12 对 Nav2 12/12。**新模型没有在多地图上优于 Nav2**。原 PPO/候选 PPO 上一轮在未见 12 任务达到 11/12 与 12/12，但已知 32 任务与 Nav2 接近且候选有一次基础设施失败，不能据此宣称新模型更优。
2. **优势来自成功率、时间、路径还是安全干预？**
   - 新模型没有形成优势：未见任务成功率、时间、路径均劣于 Nav2，安全干预反而显著更多（0.8 m 固定前视 140 次/2 回合、累计 258.1 s；Nav2 0 次）。上一轮候选 PPO 的优势主要来自未见 12 任务成功率（12/12）和较少干预，而非明显时间/路径优势；但本轮新模型没有复现该优势。
3. **哪些任务 PPO 失败？**
   - 新模型未见 0.8 m：超时 `clutter_open_00`、`clutter_open_02`；TF-only `home_01`、`rooms_narrow_00`、`rooms_narrow_02`、`clutter_open_01`、`clutter_open_03`。所有策略/前视下 clutter_open 4 个未见任务均未确认成功。已知 32 任务失败/未确认为 `home_00`、`home_05`、`home_10`、`home_12`、`rooms_narrow_02`、`clutter_open_00`（均为 TF-only）。
4. **哪些任务 Nav2 失败？**
   - 本轮公平对照未见 12 任务 Nav2 12/12 全部确认成功；上一轮全量 32 任务 Nav2 30/32，唯一真实超时为 `rooms_narrow:3`（`(-2.0,1.15)->(4.0,-1.5)`），另 `home:12` TF-only 未确认；上一轮未见 12 任务 Nav2 12/12。
5. **是否存在基础设施失败？**
   - 有但均保留且可解释：本轮 `known_fixed_0.8/home_13` 与 `unseen_fixed_0.6/rooms_narrow_00` 在确认成功后的关闭阶段出现 `gzserver` 退出码 -6；上一轮候选 `home:10` gzserver -6 已同条件重跑成功并保留原始失败；上一轮 Nav2 未见 `home_02` 生命周期竞态经门控重试成功。静态碰撞未测量。
6. **推荐哪个模型和前视距离？**
   - 按任务书推荐标准，新模型在已知/未见任务均未优于原 PPO/Nav2，且窄门/clutter 仍有持续安全干预，**不推荐作为默认**。保留原 PPO `ppo_v2_recommended` + 1.2 m 为默认方案；`ppo_s103_500k` + 0.8 m 作为实验候选；新训练模型 `multimap_opt_s43_150k`（0.8 m 固定前视，或 clearance 0.8 m）仅作为实验模型记录，不作为默认。
7. **代码改了什么？**
   - 见第 9 节：多地图训练环境/扰动/奖励、新模型导出、自适应前视与门口居中、阻塞检测与重规划、公平局部对照栈与评测脚本、模型选择与结果分析脚本。
8. **如何复现？**
   - 训练与选择：
     - `.venv/bin/python training/scripts/run.py --config config/multimap_opt_s43.yaml train --name multimap_opt_s43`
     - `.venv/bin/python training/scripts/run.py export --model training/runs/multimap_opt_s43/best_model.zip --name multimap_opt_s43_150k`
     - `.venv/bin/python models/multimap_opt_s43_150k/deployment/verify_bundle.py`
   - 已知 32 任务：
     - `python3 review/multimap_eval.py --manifest review/known_pairs.json --out experiments/ppo_multimap_opt_20261217_235043/known_fixed_0.8 --stack ppo --model-id multimap_opt_s43_150k --lookahead 0.8 --lookahead-mode fixed --execute`
   - 未见 12 任务前视/策略：
     - `python3 review/multimap_eval.py --manifest review/unseen_pairs.json --out experiments/ppo_multimap_opt_20261217_235043/unseen_fixed_0.8 --stack ppo --model-id multimap_opt_s43_150k --lookahead 0.8 --lookahead-mode fixed --execute`（其余 `--lookahead 1.2/1.0/0.6` 与 `--lookahead-mode curvature/clearance/doorway` 同理）
   - 公平局部对照：
     - `python3 review/fair_local.py --manifest review/unseen_pairs.json --out experiments/ppo_multimap_opt_20261217_235043/fair_unseen_0.8 --execute --runs ppo,nav2 --model-id multimap_opt_s43_150k --lookahead 0.8 --lookahead-mode fixed`
   - 动态横穿：
     - `NAV_LOOKAHEAD_M=0.8 NAV_LOOKAHEAD_MODE=fixed bash setup/run_eval_home.sh --stack ppo --pair zip --starts='-4.3,-1.38,0.0' --goals='0.5,-0.9' --sim-timeout=140 --wall-timeout=280 --out experiments/ppo_multimap_opt_20261217_235043/dynamic_crossing_0.8_v2 --tag dynamic_crossing_0.8_v2 --model-id multimap_opt_s43_150k --obstacle-route='-3.0,-2.8;-3.0,0.2' --obstacle-speed=0.14`
   - 汇总与轨迹图：
     - `python3 review/summarize_multimap.py experiments/ppo_multimap_opt_20261217_235043`
     - `python3 review/plot_multimap.py experiments/ppo_multimap_opt_20261217_235043/<run_dir>`

## 11. 交付文件说明

- 每个运行组均保存 `summary.json`、`results.json`、每回合 CSV/日志、`results.csv`、轨迹图（`figures/` 下每回合 PNG + 地图网格图）、模型 ID、前视距离、任务清单 SHA-256、运行命令（`config.json` 及本报告）。
- 完整原始数据：`experiments/ppo_multimap_opt_20261217_235043/`（556 个文件，约 31 MB）。
- 共享目录副本：`/mnt/hgfs/share_file/vm_ppo_multimap_opt_20261217_235043/`。
