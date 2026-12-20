# 窄门导航与动态横穿补测

2026-12-20，ROS 2 Humble 和 Gazebo Classic。沿用[保存再重载的 SLAM 地图](../slam/README.md)，起点 (−4.00, 1.15)，目标 (3.80, 2.15)。沿用 ppo_s103_500k 和固定 0.8 m 前视。动态场景在静态底图上加入会移动的扫地机器人模型，激光观测与规划代价地图随之变化。没有在线重建底图或训练障碍速度预测模型。

[动态实录](../video/11_crossing.mp4) · [静态精停实录](../video/11_precision.mp4) · [原实录加目标标记](../video/11_marked.mp4) · [四次补测数据](stats.json)

![移动障碍经过门前](crossing.png)

黄色十字表示目标，黄圈标示定位判定范围。箭头、青色描边和局部放大为后期解说标注。左侧相机与右侧 RViz 取自同一次仿真，画面按相机时间重采样，话题有延迟。停车误差用 Gazebo 模型最终平面坐标计算。播放时长包括等待和结尾定格时间，不用于计时对比。

## 为什么之前看起来提前停了

原演示按 30 cm 半径保持 1 秒，到点时 TF 估计误差约 23.8 cm，停车后真值误差 26.6 cm。机器人进入了允许范围，中心仍与指定点有距离。新版将局部跟踪器与策略的停止半径改为 8 cm，保持 1 秒。AMCL 更新距离由 0.25 m 改为 0.05 m，更新角度由 0.2 rad 改为 0.08 rad，激光采样由 60 束增至 180 束，并调整了定位噪声参数以适配仿真。具体值见 [precision.launch.py](precision.launch.py)。这些改动共同影响结果。原来的 30 项对照不改分、不合并。

| 回合 | 配置与结果 | 停车真值距目标 | 最小中心距估计 | 跟踪期干预增量 |
|---|---|---:|---:|---:|
| [静态](static1/) | 精停配置，穿过两道门 | 6.48 cm | 无移动障碍 | 0 |
| [动态 1](dynamic1/) | 4 cm 安全余量。规划失败后无路径，人工结束，未到达 | 6.258 m | 43.93 cm | 4 |
| [动态 2](dynamic2/) | 增加有限重试，4 cm 余量。到达，但近距离交会 | 5.75 cm | 39.64 cm | 1 |
| [动态 3](dynamic3/) | 保留有限重试，余量增至 10 cm。制动后继续，达到目标范围 | 5.98 cm | 55.52 cm | 3 |

- 扫地机器人从 (−2.15, −0.10) 出发，经 (−2.15, 1.06) 停留约 3 秒，再向 (−2.15, 2.40) 移动，设定速度 0.32 m/s。模型与机器人目标分别启动，相对时序存在差异。三次调试的配置不同，无法单独归因于安全余量，也不应合并宣称动态成功率。
- 动态 1 的原路径管理器在全局规划失败后清除了目标。后两次使用 [retry_route.py](retry_route.py)，失败先发布空路径停车，保留当前目标，按 2 秒周期最多重试 4 次。离线分支测试检查了重试上限、旧目标回调和规划拒绝。后两次实录中没有触发空路径重试，尚未在真实失败时验证恢复。安全节点仍是底盘速度的唯一发布者。
- 各目录包含相机时间采样 samples.csv、里程计记录 motion.csv、停车后执行 `gz model -m wpb_home -p` 所得 final.txt 和日志节选 events.txt。干预按首次 tracking 至首次 goal_reached 或终止的计数增量统计。动态 2 到达后另有一次 sensor_timeout。退出时部分 Python 节点返回错误，四次 gzserver 均正常退出。
- 按 odom_s 对 obs_s 线性插值后计算两者中心距，间隔最大 0.10 s。机器人名义半径 0.226 m，扫地机器人半径 0.17 m。动态 2 最小间距与两半径之和几乎相同，且出现 footprint_overlap。动态 3 记录三次 braking_sweep，最小中心距约 0.555 m。未配备物理接触传感器，无法断言零碰撞或 PPO 单独学会了动态避障。只有位置到达检查，没有要求终点朝向。

![动态测试终点](dynamic3_end.png)

## 旧实验与这次测试分开看

[早期记录汇总](history/episodes.csv)与同目录的 CSV、results.json 来自项目 experiments/multi_map 和 ppo_multimap_opt_20261217_235043。12 月 15 日的住宅地图中，原版 PPO 与 Nav2 各做一次狗模型和一次扫地机模型横穿，4 次均通过原到达判定。狗模型 PPO 18.2 秒、Nav2 19.0 秒，扫地机 PPO 19.1 秒、Nav2 18.8 秒。12 月 17 日另一组 s43 横穿中，TF 报到达，但真值误差 0.309 m，超过原 0.30 m 标准，未确认成功。没有用旧版结果替代当前 s103 对照，本轮未同步复测 Nav2。

## 复跑方式

仅用于隔离的 Gazebo。需要原虚拟机实验工作区的源代码、安装环境及 s103 模型。按照[建图说明](../slam/README.md)设置各终端环境，确保没有其他仿真或速度控制节点。D 设为本目录绝对路径，ROOT 设为实验项目根目录。以下命令按阶段分终端运行，先启动导航等待规划激活，再生成相机和障碍，最后启动横穿和目标。RViz 可用相邻 slam 目录中的 demo.rviz。

```bash
export D
export ROOT="$PWD"
export NAV_LOOKAHEAD_M=0.8 NAV_LOOKAHEAD_MODE=fixed
export W="$ROOT/ros2_ws/src/project_bringup/worlds/rooms_narrow.world"
ros2 launch "$D/cautious.launch.py" project_root:="$ROOT" gui:=false rviz:=false world:="$W" furniture:=false pose_x:=-4.0 pose_y:=1.15 pose_yaw:=0.0 initial_x:=-4.0 initial_y:=1.15 initial_yaw:=0.0 map_yaml:="$D/../slam/maps/rooms_slam.yaml" model_id:=ppo_s103_500k

ros2 run gazebo_ros spawn_entity.py -file "$D/../slam/cam.sdf" -entity demo_camera -x 0 -y 0 -z 16.2 -Y 1.5707963
bash "$D/vacuum"
bash "$D/cross"

bash "$D/goal" 3.8 2.15
```

静态和动态 1 用 precision.launch.py，动态 2 用 recovery.launch.py，动态 3 用 cautious.launch.py。静态跳过 vacuum 和 cross。capture.py 仅用于原专用虚拟显示器 :84，不影响导航。
