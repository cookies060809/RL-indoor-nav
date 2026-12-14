# Gazebo 主表评测口径（2026-12-14 定稿）

这份东西是给报告里的 Gazebo 表用的。所有数字都是 `setup/eval_home_goals.py` 直接产出的，
Win 端不需要重跑，但如果要并列二维表，判据必须照这份写。

## 1. 一回合是怎么跑的

```text
每个 (起点, 目标) = 一整套栈从零重启（home_sim + bev + policy + safety [+ nav2]）
                  + 一个只属于本回合的评测节点（Recorder）
出生位姿同时喂给 Gazebo (pose_x/y/yaw) 和 AMCL (initial_x/y/yaw)
出生校验：Gazebo 真值 与 map TF 都必须离请求位姿 ≤ `--spawn-tolerance`（默认 0.5 m）
回合结束 → stop_stack → node.destroy_node() → reap_stacks（清掉一切残留栈进程）→ 下一回合
```

主表设置：4 起点 × 6 目标，剔除直线距离 <2.0 m 的组合 = **22 回合/栈**，`ppo` 与 `nav2` 同一份列表。

```text
starts: (-3.90,-2.89) (-3.90,2.51) (4.20,1.60) (2.40,-2.90)   yaw 全 0
goals : (0,0) (0,-2.5) (2,3) (-3.5,-2) (-4.3,3.2) (4.4,-1.2)
```

起点/目标是拿 `wpr_simulation2/maps/map.pgm`（res 0.03，origin (-6,-4.03)）逐个探过的：
以该点为圆心 0.30 m 半径内 **占用像素 = 0 且未知像素 = 0**。
原先想用的 (3.90,2.51) 和 (3.5,3.0) 在地图里大片未知，已换掉。

## 2. 判据（两级，表里都要写）

| 级别 | 定义 | 说明 |
|---|---|---|
| `reached` | TF `map -> base_footprint` 距目标 ≤0.30 m 且保持 ≥1.0 s | 与策略/Nav2 自己报的 `reached` 无关，两套栈同一把尺子 |
| `reached_world` | 回合结束后再用 `gz model -m wpb_home -p` 取 Gazebo 真值，套上本回合实测的 `world→map` 偏移，重算距目标 ≤0.30 m | **表里的成功率一律用 `success_rate_confirmed`（两级都过）** |

为什么要第二级：实测 AMCL 在机器人移动过程中最多滞后 Gazebo 真值 **0.6 m**（停下后 1–2 s 收敛到
0.05 m 以内）。只看 TF 的话，"到了"可能是定位没收敛造成的假阳性。`world_to_map_offset_m` 是**本回合出生时**
静态标定的（`spawn_state()` 取 3 帧中位数），修复后实测为 0.0，说明这张图里 map 系和 world 系重合，
所以世界真值可以直接对目标点算。

出生这一屏还有第三个字段：`spawn_world_offset_m`（Gazebo 真值离请求位姿多远）和
`spawn_map_offset_m`（map TF 离请求位姿多远）。超过 `--spawn-tolerance` 的回合判 `spawn_offset`，
**不计入策略表现**，因为机器人根本没在这条路线上。

## 3. 长度类指标用哪个

| 字段 | 来源 | 能不能用 |
|---|---|---|
| `path_length_m` | `/odom` 逐帧累加 | **用它** = 真实执行长度（planar_move/驱动插件的 odom 已对 `gz model` 验过是真位姿） |
| `path_length_map_m` | map TF 逐帧累加 | 只当诊断。AMCL 一动就滞后，转弯处会被"拉直"，实测出现过 6.73 m 而直线 8.34 m 的荒谬值 |
| `mean_path_efficiency` | `straight_line_m / path_length_m` | 主表用这个衡量绕行程度 |

## 4. 安全层是怎么数出来的

```text
safety_interventions   /safety/status 里的 interventions 计数（节点自报的干预次数）
intervention_samples   采样里 /safety/status.reason != "ok" 的帧数，× 0.1 s = 按住时长
stopped_samples        /cmd_vel 线速度 < 0.02 的帧数
contact_samples        与移动障碍中心距 < robot_radius + obstacle_radius = 0.406 m 的帧数
```

报告里说"安全层干预"请用 **按住时长**（`intervention_samples × dt`），不要只报次数：
移动障碍那次是 2 次干预但按住了 26.8 s，只报次数会把效果讲小。

## 5. 跑之前必须确认评测器本身没有坑（本表实际踩过的两个）

### 5.1 残留栈会把每一回合都拖慢

被手工 `kill` 掉的 `ros2 launch` 会把 `local_goal_node` / `policy_node` / `route_manager` 留成孤儿进程，
它们还在往 `/cmd_vel_rl` 发指令（泄漏的那个发的是 0）。底盘同时听两个发布者，之后**每一回合**都被拖慢：

| 情形 | `mean_cmd_v` | 结果 |
|---|---|---|
| 干净环境 | 0.246 | (-3.90,-2.89)→(0,0) 实测 18.6 s 到达，`reached_world=true` |
| 有一个泄漏的 policy 节点 | 0.008 | 同一对起点目标，140 s 只走 1.1 m，判为 timeout |

所以 `eval_home_goals.py` 现在每回合启动前和收尾后都调 `reap_stacks()`，按进程组 SIGTERM→SIGKILL
清掉 `gzserver`、`ros2 launch`、nav2 节点、`*_pkg` 节点和 `setup/run_*_home.sh`；匹配只看可执行文件名与
脚本参数，不会误杀只是提到这些路径的 shell。手工核对可以用：

```bash
ps -eo pid,pgid,etime,comm | grep -E 'gzserver|bev_node|safety_node|local_goal_node|route_manager'
```

除当前回合那一组（同一个 PGID）之外，出现任何残留都不要相信这一批数字。

### 5.2 跨回合复用的 tf2 缓存会让"到达"变成假象

第一版评测脚本只在 `main()` 里建一个 `Recorder`，22 个回合共用它的 `tf2_ros.Buffer`。问题出在
`lookup_transform(..., Time())` 取的是**缓存里时间戳最新**的那条变换，而每个回合的 gzserver 都把仿真时钟
从 0 重新开始：上一回合那些戳在 100 s、200 s 的位姿，在新的低时钟里仍然是"最新"的。于是地图位姿会**冻在
上一回合的目标点**上，直到缓存自然老化。表现就是：

| 字段 | 共享缓存的第一版 | 每回合新建 Recorder |
|---|---|---|
| `world_to_map_offset_m` | nav2 22 回合里 21 个非零，4.48 / 4.64 / 5.88 / 6.16 / 8.26 / 8.94 m | 3 回合全 0.0 |
| `nav2` 判定 | 22/22 `reached`，但 `reached_world` 只有 1 | — |
| `ppo` 判定 | 4/22，其中 17 回合 `stack_not_ready` | — |

也就是说第一版主表的行数和成功率**全部作废**，不是策略差，是尺子坏了。现在改成：
每回合 `node = Recorder()` 新建、`finally` 里 `node.destroy_node()`，出生时先做
`spawn_state()` 校验（离请求位姿 > `--spawn-tolerance` 判 `spawn_offset`），
`stack_not_ready` / `stack_exited` / `spawn_offset` 会自动重启栈重来一次
（`--launch-retries`，默认 1），ppo 的就绪窗口从 90 s 放宽到 120 s。
3 回合背靠背验证（症状只在第 2 回合之后才出现）：3/3 `reached` 且 `reached_world=true`，
偏移 0.0，用时 18.9 / 36.2 / 28.1 s。

## 6. 与旧数据的关系（重要，别混着用）

- 课程默认出生点 `(-6.0,-0.5)` 落在 **x=-5.04 那道西墙以西的窄条里**，该处在 `map.pgm` 中是**未知区**
  （半径 0.226 m 内 202 个未知像素）。所以"8 目标 8/8"那批是**未定位起点**跑出来的链路验证，
  不能当成功率，也不能和这张表并列。
- 第一版 4×6 主表（`experiments/ppo_v2/linux_home/multi_4x6_ppo`、`multi_4x6_nav2`，未入库）
  **作废**：它跑在 5.2 那个共享 tf2 缓存的评测器上，nav2 的 22/22 与 ppo 的 4/22 都是尺子坏了的产物。
  Win 端如果看到过这两个数，请当不存在。
- 这张新表是第一个"起点在已知自由空间 + 每回合独立 Recorder + 出生校验 + 两级判据"的 Gazebo 结果。
  旧的两组（8 目标单起点、以及任何 `map_path` 当执行长度的数）在主表出来后作废，报告里如果要留，
  标注"链路验证，非成功率"。
- 时间预算：每回合 ≈ 50 s 启动 + 20–45 s 行驶 ≈ 100–140 s，22 回合/栈 ≈ 40–50 min，两栈串行约 1.5 h。

## 7. 复现命令

```bash
cd ~/ros2/ROS2proj
bash setup/run_eval_home.sh --stack ppo \
  --starts='-3.90,-2.89,0.0;-3.90,2.51,0.0;4.20,1.60,0.0;2.40,-2.90,0.0' \
  --goals='0,0;0,-2.5;2,3;-3.5,-2;-4.3,3.2;4.4,-1.2' \
  --min-distance=2.0 --sim-timeout=140 --wall-timeout=280 \
  --tag multi_4x6 --out experiments/ppo_v2/linux_home/multi_4x6_ppo
# 换 --stack nav2 再跑一遍就是基线列
```

负数一律 `--opt=value` 形式；必须走 `run_eval_home.sh`（内部固定 `/usr/bin/python3`，venv 里没有 rclpy）。
