# 话题清单 / Topic Inventory

采集时间：2026/06/19
环境：ROS1 Noetic · Gazebo · 双机器人（命名空间 `robot_1` / `robot_2`）
系统：FAR Planner + 局部规划（localPlanner / pathFollower / terrainAnalysis）+ Gazebo 仿真

本文件夹用于在**替换仿真环境**时对齐话题，避免缺失关键话题。

## 文件说明

| 文件 | 内容 |
|------|------|
| `README.md` | 本说明，含 sim↔planner 接口边界 |
| `topics_full.txt` | `rostopic list -v` 原始输出（含发布/订阅计数） |
| `topic_types.csv` | 话题→类型表。`robot_1`/`robot_2` 镜像，已折叠为 `/<ns>/...` |
| `msg_defs/` | 自定义/关键消息类型的字段定义 |

## 命名空间约定

`robot_1` 与 `robot_2` 的话题完全镜像。`topic_types.csv` 中以 `/<ns>/` 表示
机器人命名空间前缀。换仿真环境时，新仿真器需对每个机器人在各自命名空间下提供同名话题。

## 节点构成

仿真侧（替换目标）：
- `/gazebo`, `/gazebo_gui`
- `/<ns>/robot_state_publisher`, `/<ns>/base_controller_spawner`
- `/<ns>/pub_registered_scan`（点云配准 + 里程计转 odom 帧）
- `/<ns>/dynamic_obstacle_publisher`
- 一组静态/动态 TF：`/static_tf_pub_map_to_odom_*`, `/world_to_map_tf_*`

自主导航侧（保持不变）：
- `/<ns>/far_planner`, `/<ns>/graph_decoder`
- `/<ns>/localPlanner`, `/<ns>/pathFollower`
- `/<ns>/terrainAnalysis`, `/<ns>/terrainAnalysisExt`

---

## ★ 关键接口：替换仿真环境必须对齐的话题

下面这些是仿真器输出、被自主导航栈消费的话题。换仿真环境时**必须**逐项提供，
类型与帧（frame）要一致，否则规划器无法工作。

### 仿真器 → 导航栈（输入，必须提供）

| 话题 | 类型 | 说明 |
|------|------|------|
| `/<ns>/velodyne_points` | sensor_msgs/PointCloud2 | 激光雷达原始点云。terrainAnalysis 与 pub_registered_scan 的输入 |
| `/<ns>/lidar/odometry_gt` | nav_msgs/Odometry | 里程计真值（9 个订阅者，核心定位源） |
| `/<ns>/registered_scan` | sensor_msgs/PointCloud2 | 已配准到地图帧的点云（通常由 pub_registered_scan 产生） |
| `/<ns>/state_estimation` | nav_msgs/Odometry | 状态估计（位姿），导航栈定位输入 |
| `/<ns>/joint_states` | sensor_msgs/JointState | 关节状态，供 robot_state_publisher 发 TF |
| `/clock` | rosgraph_msgs/Clock | 仿真时钟（use_sim_time） |
| `/tf`, `/tf_static` | tf/tfMessage, tf2_msgs/TFMessage | 坐标变换树。map→odom→base→sensor 必须完整 |

可选传感器（若新仿真器/算法需要相机）：
| `/<ns>/front_camera/image_raw` | sensor_msgs/Image |
| `/<ns>/front_camera/camera_info` | sensor_msgs/CameraInfo |

### 关键话题的实测 frame_id（采集自 robot_1，2026/06/19）

新仿真器输出的话题 frame_id 必须与此一致（命名空间前缀随机器人变化）：

| 话题 | header.frame_id | child_frame_id |
|------|-----------------|----------------|
| `/<ns>/velodyne_points` | `<ns>/velodyne` | — |
| `/<ns>/lidar/odometry_gt` | `map` | `base_link` |
| `/<ns>/registered_scan` | `<ns>/odom` | — |
| `/<ns>/terrain_map` | `<ns>/odom` | — |

TF 树关键链路：`map → <ns>/odom → base_link → <ns>/velodyne`。

### 导航栈 → 仿真器（输出，仿真器需接收）

| 话题 | 类型 | 说明 |
|------|------|------|
| `/<ns>/mr1000_velocity_controller/cmd_vel` | geometry_msgs/Twist | 速度指令。新仿真器需用此话题驱动机器人，或改 pathFollower 的输出重映射 |

> 注：当前机器人底盘控制器为 `mr1000_velocity_controller`。若新仿真器底盘控制器
> 命名不同，需在 launch 里 remap `cmd_vel`，或统一命名。

---

## 内部话题（导航栈内部产生与消费，换仿真环境一般无需改）

- 地形：`/<ns>/terrain_map`, `/<ns>/terrain_map_ext`, `/<ns>/filtered_scan`,
  `/<ns>/un_filtered_registered_scan`
- 规划：`/<ns>/path`, `/<ns>/free_paths`, `/<ns>/way_point`, `/<ns>/goal_point`,
  `/<ns>/navigation_boundary`, `/<ns>/new_direction`, `/<ns>/speed`, `/<ns>/stop`
- 可见图：`/<ns>/robot_vgraph`, `/<ns>/decoded_vgraph`,
  `/<ns>/update_visibility_graph`, `/<ns>/reset_visibility_graph`
- 可视化（RViz）：`/<ns>/viz_*`, `/<ns>/priority_edges*`, `/<ns>/graph_decoder_viz`,
  `/<ns>/FAR_*_debug`, `/local_terrain_*_debug`
- 状态/计时：`/<ns>/runtime`, `/<ns>/planning_time`, `/<ns>/far_traverse_time`,
  `/<ns>/far_reach_goal_status`, `/<ns>/planning_attemptable`
- 文件交互：`/<ns>/read_file_dir`, `/<ns>/save_file_dir`

## Gazebo 专有话题（替换后由新仿真器决定，可不保留同名）

`/gazebo/model_states`, `/gazebo/link_states`, `/gazebo/set_model_state`,
`/gazebo/set_link_state`, `/gazebo/performance_metrics`,
`/gazebo/parameter_*`, `/<ns>/lidar/odometry_gt`,
各 `*/parameter_descriptions`、`*/parameter_updates`、`*/compressed*`、`*/theora*`
（image_transport 自动派生，无需手动对齐）。

---

## 对齐检查清单（换仿真环境时）

1. 新仿真器是否为每个机器人在 `/<ns>/` 下发布上面"输入"表的全部话题？
2. 点云/里程计的 **frame_id** 是否与导航栈期望一致（map / odom / base_link / sensor）？
3. `/tf` 树是否完整连通？特别是 map→odom→base_link。
4. `use_sim_time` 是否为 true，且 `/clock` 是否发布？
5. 底盘是否订阅 `cmd_vel`？命名不一致则在 launch 中 remap。
6. 自定义消息 `visibility_graph_msg/Graph` 的包是否已编译进新环境的工作空间。
