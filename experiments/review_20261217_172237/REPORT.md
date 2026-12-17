# ROS 2 室内导航复测报告（review/ppo-final-874）

- 仓库工作树：`/home/qiqi/ros2/ROS2proj_review`
- 分支：`review/ppo-final-874`
- 基线提交：`369860b58b2f27995bbbeb189a9379e8a38d13d6`
- 未修改 `main` / `develop`；未修改地图、机器人足迹、安全层参数、到达半径或碰撞判据；未降低 Nav2 性能。
- 所有方案使用相同的起点/目标、地图、机器人、安全约束和评测规则。

## 1. 编译与完整性检查

| 命令 | 结果 |
| --- | --- |
| `python3 training/scripts/verify_project.py` | PASS: 1798 packaged file hashes |
| `.venv/bin/python models/ppo_s103_500k/deployment/verify_bundle.py` | PASS: manifest hashes and deterministic inference reference；PASS: rclpy and SB3 import in the same interpreter |
| `bash training/scripts/build_ros_interfaces.sh` | 5 packages finished [21.0s] |

## 2. 评测范围与原始数据目录

| 范围 | 任务数 | 目录 |
| --- | --- | --- |
| 小规模复测 `check` | 4 任务 × 3 方案 = 12 回合 | `experiments/review_20261217_171330/` |
| 全量 `full` | 32 任务 × 3 方案 = 96 回合 | `experiments/review_20261217_172237/` |
| 未见任务 `unseen_v3` | 12 任务 × 3 方案 = 36 回合 | `experiments/review_20261217_172237/unseen_v3/` |
| 任务 19 诊断 | 原 PPO / 候选 PPO 各 1 回合 | `experiments/review_20261217_172237/diagnostics/` |

- 全量 32 任务：home 22、rooms_narrow 5、clutter_open 5。
- 未见 12 任务：每张地图 4 组，全部使用同一份冻结清单（manifest SHA-256：`9c47a1f184ad6a77ff03c4acaff52e2c7e4fb5e3c1f0c5214d47f771de284005`，`review/unseen_pairs.json`）。
- 未见任务清单在运行前用地图（含 home Gazebo 家具碰撞矩形）做净空 ≥0.30 m 与 BFS 连通性检查，且与原始 32 任务端点距离 ≥0.65 m。
- 失败回合全部保留在原始 `summary.json` / `paired.csv` / 日志中；未删除失败回合，未挑选起点/目标。

### 2.1 预检查被拒绝的清单（保留透明记录）

- V1（仅用 `map.pgm` 检查 home，未包含 Gazebo 家具）：home 多组起点/终点与家具重叠，已停止并保留为 `review/unseen_pairs_v1_rejected.json`、`experiments/review_20261217_172237/unseen_v1_rejected_precheck/`。
- V2（PGM 行方向未翻转，导致自定义地图净空检查错误）：`clutter_open` 起点/终点实际净空不足（例如 `(4.15,1.30)` 距障碍 0.245 m、`(4.39,-2.54)` 距障碍 0.09 m），出现起点即 `footprint_overlap`、目标在障碍膨胀区、Nav2 生命周期启动竞态。已停止并保留为 `review/unseen_pairs_v2_rejected.json`、`experiments/review_20261217_172237/unseen_v2_rejected_precheck/`。
- V3 修正了 PGM 垂直翻转，并重新冻结有效任务集；本报告所有 unseen 数据均来自 V3。

## 3. 总表：确认成功率、超时、时间、路径、安全干预

“确认成功”定义：TF `map->base_footprint` 在目标半径 0.30 m 内保持 1.0 s，且 Gazebo 真值位置（加 spawn 标定偏移）也在 0.30 m 内。碰撞率：本轮没有动态障碍接触传感器数据，`episodes_with_obstacle_data = 0`、`episodes_with_contact = null`，因此**接触/碰撞率未测量**（不能写成 0%）。安全干预按 `/safety/status` 原因计数，累计时长用 `safety_sim_s_est`（仿真时间）求和。

### 3.1 全量 32 任务（`full`）

| 方案 | 确认成功 | 确认成功率 | 超时率（原因） | 平均完成时间 | 平均路径（/odom） | 路径效率 | 安全干预次数（回合数） | 累计干预时长 |
| --- | --- | --- | --- | --- | --- | --- | --- | --- |
| 原 PPO `ppo_v2_recommended`，前视 1.2 m | 31/32 | 96.88% | 0.00% | 33.381 s | 8.066 m | 0.819 | 75（6 回合） | 19.4 s |
| 候选 PPO `ppo_s103_500k`，前视 0.8 m | 30/32 | 93.75% | 3.12%（1 次 `timeout`） | 33.173 s | 8.287 m | 0.805 | 2（2 回合） | 0.0 s |
| Nav2 | 30/32 | 93.75% | 3.12%（1 次 `timeout`） | 33.580 s | 8.157 m | 0.812 | 0（0 回合） | 0.0 s |

全量失败/未确认明细：

- 原 PPO：32 回合均 `goal_reached`（TF），其中 `home:12`（起点 `(4.2,1.6)` → 目标 `(2.0,3.0)`）TF 距离 0.215 m 但 Gazebo 真值距离 0.305 m，超过 0.30 m，按两级判据记为未确认。
- 候选 PPO：31 回合 `goal_reached`，其中 `home:12` TF 0.198 m / 真值 0.327 m，未确认；1 回合 `timeout` 为 `home:10`（`(4.2,1.6)->(0,0)`），日志出现 `spawn_entity` 超时后 `gzserver` exit code -6（boost shared_ptr 断言），`sim_seconds=0`、真值为空，属于 Gazebo 基础设施故障。该任务同条件单独重跑 `experiments/review_20261217_172237/reruns/home_candidate_ep10/` 成功：20.4 s、路径 4.92 m、真值距离 0.29 m、0 次安全干预。原始失败记录保留，不覆盖。
- Nav2：31 回合 `goal_reached`，其中 `home:12` TF 0.225 m / 真值 0.388 m，未确认；1 回合 `timeout` 为 `rooms_narrow:3`（`(-2.0,1.15)->(4.0,-1.5)`，140.1 s，路径 7.62 m，最终真值距离 2.167 m），日志为 `controller_server: Failed to make progress` 与 `backup failed`，属于真实导航超时。

### 3.2 未见 12 任务（`unseen_v3`）

| 方案 | 确认成功 | 确认成功率 | 超时率（原因） | 平均完成时间 | 平均路径（/odom） | 路径效率 | 安全干预次数（回合数） | 累计干预时长 |
| --- | --- | --- | --- | --- | --- | --- | --- | --- |
| 原 PPO，1.2 m | 11/12 | 91.67% | 0.00% | 25.482 s | 6.220 m | 0.864 | 9（2 回合） | 0.4 s |
| 候选 PPO，0.8 m | 12/12 | 100.00% | 0.00% | 25.267 s | 6.233 m | 0.867 | 1（1 回合） | 0.0 s |
| Nav2 | 12/12 | 100.00% | 0.00% | 26.367 s | 6.314 m | 0.858 | 0（0 回合） | 0.0 s |

未见失败/未确认明细：

- 原 PPO：`clutter_open_01`（`(-3.77,3.46)->(-1.61,-1.81)`）TF 距离 0.219 m 但真值 0.306 m，未确认；其余 11 任务确认成功。
- 候选 PPO / Nav2：12/12 确认成功。
- Nav2 `home_02`（`(-0.95,-1.38)->(-4.3,1.98)`）首次启动遇到 `bt_navigator` 生命周期 bringup 中止（`bt_navigator/get_state service client: async_send_request failed`）；新增的生命周期就绪门控将其判为 `stack_not_ready` 并自动重试 1 次，重试后 27.7 s 确认成功（`launch_attempts=2`、`retried_episodes=1`、`failed_launch=0`）。该启动失败未被计为算法超时。
- 原 PPO 在 `rooms_narrow_01` 有 8 次安全干预（4 个采样，0.4 s）；候选 PPO 在 `clutter_open_02` 有 1 次瞬态干预（0 个采样，0.0 s）。

### 3.3 合并 44 任务（full + unseen_v3）

| 方案 | 确认成功 | 确认成功率 | 超时率 | 平均完成时间 | 平均路径（/odom） | 路径效率 | 安全干预次数（回合数） | 累计干预时长 |
| --- | --- | --- | --- | --- | --- | --- | --- | --- |
| 原 PPO | 42/44 | 95.45% | 0.00% | 31.312 s | 7.583 m | 0.831 | 84（8 回合） | 19.8 s |
| 候选 PPO（原始） | 42/44 | 95.45% | 2.27%（1 次基础设施超时） | 30.914 s | 7.700 m | 0.823 | 3（3 回合） | 0.0 s |
| 候选 PPO（含 `home:10` 同条件重跑） | 43/44 | 97.73% | 0.00% | — | — | — | — | — |
| Nav2 | 42/44 | 95.45% | 2.27%（1 次真实超时） | 31.519 s | 7.631 m | 0.825 | 0（0 回合） | 0.0 s |

说明：候选 PPO 原始 3 次干预中，1 次来自 `home:10` 的 gzserver 崩溃回合（`sim_seconds=0`，2471 个采样是崩溃后记录伪影，不计为真实停车时长），另 2 次为 0 采样的瞬态触发；因此候选 PPO 的真实累计干预时长约 0.0 s。原 PPO 84 次干预、19.8 s 中，主要来自 `clutter_open` 长回合（30 次/13.3 s）、`rooms_narrow` 1 回合（21 次/3.7 s）和 home 3 回合（22 次/2.3 s）。

### 3.4 小规模 check（4 任务，含重点任务 19）

| 方案 | 确认成功 | 平均完成时间 | 平均路径 | 安全干预次数 / 时长 |
| --- | --- | --- | --- | --- |
| 原 PPO | 4/4 | 27.050 s | 6.180 m | 22 / 4.0 s |
| 候选 PPO | 4/4 | 25.225 s | 6.240 m | 0 / 0.0 s |
| Nav2 | 4/4 | 25.875 s | 6.123 m | 0 / 0.0 s |

重点任务 19 `(2.4,-2.9,0)->(-3.5,-2.0)`：

| 方案 | check 结果 | full 结果 |
| --- | --- | --- |
| 原 PPO | 29.2 s 确认成功，1 次瞬态干预（0.0 s） | 29.0 s 确认成功，1 次干预（0.1 s） |
| 候选 PPO | 29.3 s 确认成功，0 次干预 | 29.0 s 确认成功，0 次干预 |
| Nav2 | 29.6 s 确认成功，0 次干预 | 29.4 s 确认成功，0 次干预 |

check 中 `ep_01` / `ep_02`（同样从 `(2.4,-2.9)` 出发）原 PPO 出现门口瞬态 `braking_sweep` / `footprint_overlap`，最长连续 `footprint_overlap` 约 0.7 s，随后自行恢复，不是持续停车。

## 4. 门口卡死诊断（任务 19，`diagnostics/`）

诊断脚本记录 `/scan`、`/odom`、`/tf`、`/global_path`、`/local_goal`、`/cmd_vel_rl`、`/cmd_vel`、`/safety/status`、`/amcl_pose`、`/planning/status`、Gazebo 真值以及发布者数量。诊断回合中**原 PPO 1.2 m 复现了持续门口停车**，候选 PPO 0.8 m 通过。

### 4.1 原 PPO 1.2 m（`diagnostics/task19_base/`）

- 结果：`timeout`，139.6 s，最终地图位置 `(1.226,-1.694)`，Gazebo 真值 `(1.224,-1.751)`，最终距离 4.73 m，安全干预 40 次。
- 首次 `footprint_overlap` 触发：仿真时间 10.9 s，位置 `(1.292,-1.744)`，此时 `/cmd_vel_rl` 仍给 `v=0.26`，安全层正确将 `/cmd_vel` 置为 `v=0, w=0`。
- 持续停车区间：`10.9–12.7 s`（1.8 s）、`16.3–20.5 s`（4.2 s）、`21.7–61.4 s`（39.7 s）、`62.6–114.3 s`（51.7 s）、`115.5–139.6 s`（24.1 s），几乎一直卡在门口 `(1.26,-1.72)` 附近；原因包括 `footprint_overlap`（209 采样）和 `braking_sweep`（3 采样）。
- 定位/时钟：`map_vs_world_m` 均值 0.059 m、最大 0.115 m；`map - odom` 偏移 y 方向 0.000–0.082 m（触发时 `map_odom_dy=0.0568 m`）；`map` 与 `/amcl_pose` 距离均值 0.106 m、最大 0.25 m；`tf_age` 范围 `-0.084…0.016 s`，仿真时钟/TF 时间戳无跳变或缺失。
- 路径与局部目标：`/local_goal` 最小净空 0.319 m（无低于 0.266 m 的采样），**不是局部目标落在门框边缘**；但 `/global_path` 最小净空仅 **0.234 m**（< 0.266 m 足迹阈值），67 个路径快照中 **61 个**低于足迹阈值，路径在门框附近 `(1.29,-1.75)` 切角。
- 安全层行为：`footprint_overlap` 时正确执行停车（`safety_v=0, safety_w=0, cmd_v=0, cmd_w=0`），没有乱发速度；问题是缺少阻塞检测/局部重规划，`route_manager` 周期性重规划仍生成切角路径，机器人持续被安全层停住直到超时。
- 首次触发前后 ±3 s 数据：`diagnostics/task19_base/first_intervention_pm3s.csv`（完整 233 行见 `diagnostic.csv`，路径快照见 `paths.json`，分析见 `analysis.json`）。

首次 `footprint_overlap` 前后关键行（节选）：

| sim (s) | map x,y | world x,y | AMCL x,y | map-world (m) | local_goal x,y | min_scan (m) | cmd v,w | rl v,w | safety |
| --- | --- | --- | --- | --- | --- | --- | --- | --- | --- |
| 7.9 | 1.406,-1.791 | 1.343,-1.842 | 1.505,-1.855 | 0.082 | 0.881,-1.410 | 0.340 | 0.26,-0.00 | 0.26,0.02 | ok |
| 8.5 | 1.339,-1.767 | 1.313,-1.822 | 1.505,-1.855 | 0.061 | 0.969,-1.435 | 0.287 | 0.05,-0.20 | 0.26,-0.95 | ok |
| 9.1 | 1.317,-1.750 | 1.312,-1.820 | 1.322,-1.770 | 0.070 | 0.640,-1.408 | 0.268 | 0.00,0.00 | 0.00,0.00 | ok |
| 9.7 | 1.315,-1.756 | 1.304,-1.814 | 1.322,-1.770 | 0.059 | 0.998,-1.440 | 0.271 | 0.05,-0.20 | 0.26,-0.73 | ok |
| 10.3 | 1.300,-1.752 | 1.292,-1.804 | 1.322,-1.770 | 0.052 | 0.820,-1.419 | 0.269 | 0.05,-0.20 | 0.26,-0.29 | ok |
| **10.9** | 1.292,-1.744 | 1.287,-1.799 | 1.322,-1.770 | 0.055 | 1.278,-1.661 | 0.269 | 0.00,0.00 | 0.26,-1.00 | **footprint_overlap** |
| 11.5 | 1.289,-1.742 | 1.280,-1.793 | 1.322,-1.770 | 0.051 | 0.756,-1.430 | 0.250 | 0.00,0.00 | 0.26,0.21 | footprint_overlap |
| 12.1 | 1.280,-1.734 | 1.278,-1.791 | 1.322,-1.770 | 0.057 | 0.756,-1.430 | 0.263 | 0.00,0.00 | 0.26,-0.13 | footprint_overlap |
| 12.7 | 1.280,-1.734 | 1.278,-1.791 | 1.322,-1.770 | 0.057 | 0.734,-1.422 | 0.258 | 0.00,0.00 | 0.26,-0.03 | footprint_overlap |
| 13.3 | 1.279,-1.733 | 1.272,-1.786 | 1.322,-1.770 | 0.054 | 0.734,-1.422 | 0.263 | 0.05,0.04 | 0.26,0.19 | ok |
| 13.9 | 1.274,-1.729 | 1.269,-1.784 | 1.322,-1.770 | 0.055 | 0.674,-1.421 | 0.265 | 0.00,0.00 | 0.26,0.12 | footprint_overlap |

### 4.2 候选 PPO 0.8 m（`diagnostics/task19_candidate/`）

- 结果：28.7 s 确认成功，最终真值距离 0.170 m，0 次安全干预。
- 路径/局部目标：`/global_path` 最小净空 0.36 m，低于足迹阈值的快照 0 个；`/local_goal` 最小净空 0.48 m。
- 定位/时钟：`map_vs_world_m` 均值 0.125 m、最大 0.183 m；`map - odom` 偏移 y 0.000–0.120 m；`map` 与 `/amcl_pose` 距离均值 0.118 m、最大 0.299 m；`tf_age` `-0.087…0.013 s`。
- 结论：0.8 m 前视让机器人在门口重规划前通过，避免切角路径导致的安全层持续停车；这是本轮 Gazebo 中候选模型优于原 PPO 的直接机制证据。

### 4.3 发布者与残留进程

- `diagnostics/task19_base/publishers.json` 与 `task19_candidate/publishers.json` 显示：
  - `/scan`、`/odom`、`/global_path`、`/local_goal`、`/cmd_vel_rl`、`/cmd_vel`、`/safety/status`、`/amcl_pose`、`/navigation/status`、`/planning/status` 发布者数量均为 **1**。
  - `/cmd_vel` 唯一发布者为 `/safety_node`；`/cmd_vel_rl` 唯一发布者为 `/policy_node`。
  - `/tf` 有 3 个发布者：`/amcl`、`/base_controller`、`/robot_state_publisher`，为预期组成，无重复节点。
- 每次评测启动前 `reap_stacks()` 检查并拒绝已有 ROS/Gazebo 会话；每回合结束清理进程组；全量、unseen_v3 和诊断结束后 `ps` 检查无残留 `gzserver` / `ros2 launch` / `policy_node` / `safety_node` / `bev_node` / `local_goal` / `route_manager` / `amcl` 进程。

## 5. 模型 ID 与实际前视距离

- 原 PPO：模型 `ppo_v2_recommended`，实际 `NAV_LOOKAHEAD_M=1.2`。全量 home 22/22 日志、check 4/4 日志、unseen_v3 全部日志均包含 `[review] model=ppo_v2_recommended lookahead=1.2 m`。
- 候选 PPO：模型 `ppo_s103_500k`，实际 `NAV_LOOKAHEAD_M=0.8`。模型 config 中默认 `lookahead: 1.2` 被运行时 `NAV_LOOKAHEAD_M` 覆盖为 0.8；全量 home 22/22 日志、check 4/4 日志、unseen_v3 全部日志均包含 `[review] model=ppo_s103_500k lookahead=0.8 m`，`summary.json` 中 `lookahead_override_m=0.8`。
- Nav2：`nav2` 基线，无模型/前视参数。
- 评测器与 `review/unseen_gazebo.py` 均校验 `protocol=first_goal_sim_hold_v1`、`model_id` 与启动日志标记；未发现标记缺失或模型错配。

## 6. 共同成功 / 仅一方成功任务

### 6.1 全量 32 任务

- 原 PPO vs Nav2：共同确认成功 30；仅原 PPO 成功：`rooms_narrow:3`（Nav2 真实超时）；仅 Nav2 成功：无。
- 候选 PPO vs Nav2：共同确认成功 29；仅候选 PPO 成功：`rooms_narrow:3`；仅 Nav2 成功：`home:10`（候选该回合为 gzserver 崩溃；同条件重跑候选成功）。
- 原 PPO vs 候选 PPO：共同确认成功 30；仅原 PPO：`home:10`（候选崩溃回合）；仅候选：无。
- 共同成功任务上的均值（原 PPO vs Nav2，30 个）：原 PPO 33.247 s / 8.022 m，Nav2 33.580 s / 8.157 m。
- 共同成功任务上的均值（候选 PPO vs Nav2，29 个）：候选 32.990 s / 8.240 m，Nav2 34.028 s / 8.273 m。

### 6.2 未见 12 任务

- 原 PPO vs Nav2：共同确认成功 11；仅原 PPO：无；仅 Nav2：`clutter_open_01`（原 PPO TF 0.219 m / 真值 0.306 m 未确认）。
- 候选 PPO vs Nav2：共同确认成功 12；仅候选：无；仅 Nav2：无。
- 候选 PPO vs 原 PPO：共同 11；仅候选：`clutter_open_01`；仅原 PPO：无。
- 共同成功任务均值（候选 vs Nav2，12 个）：候选 25.267 s / 6.233 m，Nav2 26.367 s / 6.314 m。

### 6.3 合并 44 任务

- 原 PPO vs Nav2：共同 41；仅原 PPO：`full:rooms_narrow:3`；仅 Nav2：`unseen:clutter_open_01`。
- 候选 PPO vs Nav2：共同 41；仅候选：`full:rooms_narrow:3`；仅 Nav2：`full:home:10`（候选基础设施崩溃；重跑成功）。
- 原 PPO vs 候选 PPO：共同 41；仅原 PPO：`full:home:10`；仅候选：`unseen:clutter_open_01`。
- 合并共同成功任务均值（41 个）：原 PPO vs 候选 PPO：31.583 s / 7.650 m vs 31.098 s / 7.747 m；原 PPO vs Nav2：31.163 s / 7.539 m vs 31.688 s / 7.672 m；候选 PPO vs Nav2：30.729 s / 7.652 m vs 31.785 s / 7.700 m。

## 7. 代码修改列表

相对 `review/ppo-final-874` 基线提交 `369860b58b2f27995bbbeb189a9379e8a38d13d6`：

1. `setup/eval_home_goals.py`
   - 为 Nav2 增加生命周期就绪门控：发目标前通过 `/controller_server/get_state` 等 7 个 Nav2 节点的 `lifecycle_msgs/GetState` 服务确认全部处于 ACTIVE（状态 3）。
   - 若 `bt_navigator` 等节点尚未就绪或 bringup 中止，则返回 `stack_not_ready`，由现有重试逻辑重新拉起；避免目标在配置完成前被丢弃。仅对 Nav2 生效，不改变 PPO 行为，不降低 Nav2 性能参数。
2. `review/select_unseen.py`（新增）
   - 冻结未见过任务清单；修复 PGM 行方向（`np.flipud`）以正确对应 ROS 地图 `origin` 在左下角。
   - 加入 home 家具碰撞矩形（桌椅、柜子、茶几、布局矩形），检查起终点净空 ≥0.30 m、BFS 连通性 ≥0.30 m、与原始 32 任务端点距离 ≥0.65 m。
3. `review/unseen_gazebo.py`（新增）
   - 读取冻结 manifest，按相同 `run_eval_home.sh` 选项运行 base/candidate/nav2 三方案；写入 `paired_unseen.csv`；校验 protocol/model/日志标记；标记 `infra_failure`。
4. `review/summarize_review.py`（新增）
   - 读取 `paired.csv` / `paired_unseen.csv` 与原始 `summary.json`，汇总确认成功率、TF-only、超时、失败原因、时间、路径、效率、安全干预次数/采样/仿真时长、接触可测性及两两共同/独有成功任务。
5. `review/plot_review.py`（新增）
   - 按地图生成三方案轨迹对比图（使用 `map_x/map_y` 地图坐标）；支持 `full` 与 `unseen` 目录。
6. `review/diagnose_episode.py`、`review/analyze_diagnostic.py`（新增）
   - 单回合记录全部导航话题、TF 时间戳/年龄、AMCL/odom/Gazebo 对比、路径快照、局部目标、发布者数量；分析首次安全干预前后 3 s 窗口、路径/局部目标净空、定位与时钟偏差；修复地图方向与 `rclpy.init()`。
7. `review/unseen_pairs.json`（新增，V3 有效清单）；`review/unseen_pairs_v1_rejected.json`、`review/unseen_pairs_v2_rejected.json`（保留被拒绝清单）。
8. 新增实验摘要/图表：`experiments/review_20261217_172237/REPORT.md`、`summary_report_full.json`、`combined_summary.json`、`unseen_v3/summary_report.json`、`figures/*.png`、`diagnostics/*`。

未修改：PPO 权重、安全层参数、机器人足迹/半径、到达半径、碰撞判据、地图文件、Nav2 参数、`main`/`develop` 分支。

## 8. 复现实验命令

```bash
cd /home/qiqi/ros2/ROS2proj_review
git rev-parse HEAD   # 369860b58b2f27995bbbeb189a9379e8a38d13d6

python3 training/scripts/verify_project.py
.venv/bin/python models/ppo_s103_500k/deployment/verify_bundle.py
bash training/scripts/build_ros_interfaces.sh

# 小规模复测
python3 review/recheck.py check --execute

# 全量 32 任务 × 3 方案
python3 review/recheck.py full --execute

# 未见 12 任务 × 3 方案（V3 冻结清单）
python3 review/select_unseen.py --out review/unseen_pairs.json
python3 review/unseen_gazebo.py --manifest review/unseen_pairs.json \
  --out experiments/review_20261217_172237/unseen_v3 --execute

# 汇总与轨迹图
python3 review/summarize_review.py experiments/review_20261217_172237 \
  --json experiments/review_20261217_172237/summary_report_full.json
python3 review/summarize_review.py experiments/review_20261217_172237/unseen_v3 \
  --json experiments/review_20261217_172237/unseen_v3/summary_report.json
python3 review/plot_review.py experiments/review_20261217_172237 --prefix full_
python3 review/plot_review.py experiments/review_20261217_172237/unseen_v3 --prefix unseen_

# 任务 19 门口诊断（原 PPO / 候选 PPO）
python3 review/diagnose_episode.py --stack ppo --model-id ppo_v2_recommended --lookahead 1.2 \
  --start 2.4,-2.9,0.0 --goal=-3.5,-2.0 \
  --out experiments/review_20261217_172237/diagnostics/task19_base
python3 review/diagnose_episode.py --stack ppo --model-id ppo_s103_500k --lookahead 0.8 \
  --start 2.4,-2.9,0.0 --goal=-3.5,-2.0 \
  --out experiments/review_20261217_172237/diagnostics/task19_candidate
python3 review/analyze_diagnostic.py experiments/review_20261217_172237/diagnostics/task19_base
python3 review/analyze_diagnostic.py experiments/review_20261217_172237/diagnostics/task19_candidate
```

说明：`review/unseen_gazebo.py` 的 `--out` 目录必须尚不存在；重跑时请换新目录或先归档旧目录，以免覆盖失败记录。

## 9. 原始文件与轨迹图路径

- 小规模 check：`experiments/review_20261217_171330/`（`summary.json`、各 `home_*_1/`、`summary_report.json`）
- 全量：`experiments/review_20261217_172237/`（`paired.csv`、`summary_report_full.json`、`home_*_1/`、`rooms_narrow_*_1/`、`clutter_open_*_1/`、`reruns/home_candidate_ep10/`）
- 未见 V3：`experiments/review_20261217_172237/unseen_v3/`（`paired_unseen.csv`、`summary_report.json`、`unseen_<map>_<run>/summary.json` 与逐回合 CSV/日志）
- 诊断：`experiments/review_20261217_172237/diagnostics/task19_base/`（`diagnostic.csv`、`first_intervention_pm3s.csv`、`paths.json`、`publishers.json`、`analysis.json`、`launch.log`）、`.../task19_candidate/`
- 轨迹图：
  - `experiments/review_20261217_172237/figures/full_home.png`
  - `experiments/review_20261217_172237/figures/full_rooms_narrow.png`
  - `experiments/review_20261217_172237/figures/full_clutter_open.png`
  - `experiments/review_20261217_172237/unseen_v3/figures/unseen_home.png`
  - `experiments/review_20261217_172237/unseen_v3/figures/unseen_rooms_narrow.png`
  - `experiments/review_20261217_172237/unseen_v3/figures/unseen_clutter_open.png`
- 被拒绝预检查保留：`experiments/review_20261217_172237/unseen_v1_rejected_precheck/`、`.../unseen_v2_rejected_precheck/`
- 共享目录副本：`/mnt/hgfs/share_file/vm_ppo_review_20261217_172237/`

## 10. 最终推荐

**推荐候选模型 `ppo_s103_500k` + 前视距离 0.8 m。**

依据（相同 Gazebo 评测条件）：

- 未见 12 任务：候选 **12/12（100%）** 确认成功，高于原 PPO **11/12（91.67%）**，与 Nav2 12/12 持平；候选平均完成时间 25.267 s、路径 6.233 m，优于 Nav2 的 26.367 s / 6.314 m。
- 全量 32 任务：候选原始 30/32，与原 PPO 31/32 的唯一差距是 `home:10` 的 gzserver exit -6 基础设施故障；同条件重跑候选成功（20.4 s、0 干预）。算法可归因确认成功率为 31/32，与原 PPO 持平。
- 安全干预：候选全量+未见仅 3 次触发（其中 1 次崩溃伪影、2 次 0 采样瞬态，累计真实时长 0.0 s），显著低于原 PPO 的 84 次 / 19.8 s，接近 Nav2 的 0 次；原 PPO 在 `clutter_open`、`rooms_narrow` 和 home 多个回合有持续/多次安全干预。
- 完成时间/路径：在共同成功任务上候选比原 PPO 更快（31.098 s vs 31.583 s），路径略长（7.747 m vs 7.650 m）；相对 Nav2 在共同任务上更快（30.729 s vs 31.785 s），路径略短（7.652 m vs 7.700 m）。
- 门口任务 19 诊断：原 PPO 1.2 m 在诊断回合复现持续 `footprint_overlap`（139.6 s 超时），候选 0.8 m 28.7 s 通过且 0 干预；候选在未见任务上唯一额外成功 `clutter_open_01` 也优于原 PPO。

保守说明：若答辩/评审要求严格只接受原始全量表、不接受基础设施故障的同条件重跑，则原 PPO 与候选在全量确认率上为 31/32 vs 30/32（差距仅来自 gzserver 崩溃回合），此时可将原 PPO 保留为回退默认；但结合未见任务、安全干预与门口诊断证据，候选 `ppo_s103_500k` + 0.8 m 已通过本轮 Gazebo 验证，建议作为新的默认 PPO 配置。
