# 窄门世界的建图与导航演示

2026-12-20 在 Ubuntu 22.04、ROS 2 Humble 和 Gazebo Classic 中采集。使用虚拟机实验工作区的 a67b0c5 基线及其本地修改。此演示使用新建地图，原有 30 项留出评测继续使用各自的原地图和原始数据。

## 地图从哪里来

场景是项目的 rooms_narrow.world。按房间布局设定采集路线，[脚本](drive.py)依据仿真里程计控制全向底盘，通过 19 个路点后返回起点附近。[到点记录](waypoints.txt)中的 t、ts 是进程的单调时钟。路线已知，未实现自主探索。slam_toolbox 使用激光扫描和里程计变换建图，没有导入评测 PGM。仿真里程计接近理想值，结果不代表实机精度。

[起点](01_start.png) → [穿门](03_door.png) → [南侧房间](05_south.png) → [建图结束](08_slam_final.png) → [保存记录](save_excerpt.txt) → [重载后](09_reloaded.png)

保存得到 [PGM](maps/rooms_slam.pgm) 和 [YAML](maps/rooms_slam.yaml)。首次按默认 free_thresh=0.25 重载时，灰度 205 的未知区域被解释为空闲。将本次地图 YAML 的 free_thresh 改为 0.19，保留 occupied_thresh=0.65 和原始 PGM，停止建图节点并重启 Gazebo、Nav2 map_server 与 AMCL。最终检查见 [reload.json](reload.json)。

| 检查 | 观察结果 |
|---|---|
| 逐格核对 | 按 YAML 解码 PGM，翻转图像行序后与 /map 对照。371 × 272，分辨率 0.03 m，100,912 格中差异为 0 |
| 类别 | 空闲 78,505，未知 17,590，占用 4,817 |
| 起点静止单帧 | 360 个有效扫描端点都在地图内，距最近占用格均不超过 0.09 m，距离的第 95 百分位约 0.03 m。此项仅检验局部对齐 |

## 演示记录

[双画面视频](../video/11_navigation.mp4)左侧是 Gazebo 顶置相机话题，右侧是 RViz 窗口。按相机时间采样，同一次运行中截取 RViz 和最近收到的状态，各话题有延迟。视频按仿真时间用近邻帧重采样至 12 fps，无插值。另有 [RViz 延时片](../video/04_mapping.mp4)，开头和结尾有定格。

起点 (−4.00, 1.15)，目标 (3.80, 2.15)。Nav2 全局规划，ppo_s103_500k 固定前视 0.8 m，安全节点是 /cmd_vel 唯一发布者。[采样表](../live/samples.csv)第一条 tracking 的相机时间为 37.213 s，第一条 goal_reached 为 68.822 s。定位估计距目标约 0.238 m。停车后用 `gz model -m wpb_home -p` 读取[真值](../live/gz_pose.txt)，平面距离约 0.266 m。安全节点在目标发布前启动时记录一次 sensor_timeout，演示期间累计计数保持 1。[日志节选](../live/demo_excerpt.txt)可供核查。采集结束后用 SIGINT 关闭节点，部分 Python 节点在退出阶段报错，Gazebo 服务端正常退出。

[局部数据](../live/local0051.npz)中 scan 和 grid 的时间戳均为 48.753 s，分别位于 laser_link 和 base_footprint 坐标系。右图仅画局部占据通道。对应相机帧 51 的时间戳为 48.584 s，两个画面并非严格同步。samples.csv 的 sim_s 是图像时间，bev_sim_s 是最近的栅格时间。count 是安全节点累计值。

## 在同一实验环境中复核

从已构建的 ROS 项目根目录运行，设 D 为本文件所在目录的绝对路径。需要包含实验代码、模型和依赖的工作区。仅在独立 Gazebo 仿真中使用。每个终端先执行下面的环境设置。

```bash
source /opt/ros/humble/setup.bash
source setup/workspaces.sh
source ros2_ws/install/setup.bash
export ROS_DOMAIN_ID=64 ROS_LOCALHOST_ONLY=1 GAZEBO_MASTER_URI=http://127.0.0.1:11464
export NAV_LOOKAHEAD_M=0.8 NAV_LOOKAHEAD_MODE=fixed
export W="$PWD/ros2_ws/src/project_bringup/worlds/rooms_narrow.world"
```

如需重新建图，将下列各行分终端执行，等待机器人生成和建图节点就绪后再启动采集。待脚本结束，再另存地图，避免覆盖本包的原始文件。

```bash
ros2 launch project_bringup home_sim.launch.py world:="$W" pose_x:=-4.0 pose_y:=1.15 pose_yaw:=0.0 gui:=false furniture:=false
ros2 run slam_toolbox async_slam_toolbox_node --ros-args --params-file "$D/mapper.yaml" -p use_sim_time:=true
rviz2 -d "$D/slam.rviz" --ros-args -p use_sim_time:=true
python3 "$D/drive.py"
ros2 run nav2_map_server map_saver_cli -f "$D/rooms_repeat" --free 0.19 --occ 0.65 --ros-args -p use_sim_time:=true -p save_map_timeout:=10.0
```

关闭建图和旧仿真后，分终端加载随包地图。等待定位、规划就绪后静止运行 check.py，它会写入当前目录包内的 reload.json，复核前请使用副本。最后一行下发演示目标。

```bash
bash setup/run_ppo_home.sh gui:=false rviz:=false world:="$W" furniture:=false pose_x:=-4.0 pose_y:=1.15 pose_yaw:=0.0 initial_x:=-4.0 initial_y:=1.15 initial_yaw:=0.0 map_yaml:="$D/maps/rooms_slam.yaml" model_id:=ppo_s103_500k
rviz2 -d "$D/demo.rviz" --ros-args -p use_sim_time:=true
python3 "$D/check.py"
ros2 run gazebo_ros spawn_entity.py -file "$D/cam.sdf" -entity demo_camera -x 0 -y 0 -z 16.2 -Y 1.5707963
ros2 topic pub --once /goal_pose geometry_msgs/msg/PoseStamped "{header: {frame_id: map}, pose: {position: {x: 3.8, y: 2.15}, orientation: {w: 1.0}}}"
```

随附的 record.py 是本次原始采集脚本，固定从专用虚拟显示器 :84 读取 RViz。只适用于已隔离的同配置显示环境，验证地图和复跑导航无需启动录制。
