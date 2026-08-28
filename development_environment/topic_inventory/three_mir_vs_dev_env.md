# three_mir.launch ↔ development_environment 话题对比

目的：把当前 `three_mir.launch`（cure_planner）的仿真环境替换为
`development_environment` 的仿真环境，确认哪些话题 dev_env 已有、哪些缺失。

采集时间：2026/06/19
- three_mir 系统：cure_planner，4× p3dx，2D 激光(sgm) + gmapping
- dev_env 系统：FAR planner，2× 机器人，3D Velodyne 点云

---

## 一、重要前提：先分清"仿真器话题"和"算法内部话题"

three_mir 当前发布的 119 个话题里，**绝大多数是 cure_planner 算法节点自己产生的**，
不是仿真器产生的。换仿真环境时，这些算法话题会照常再生，**不需要 dev_env 提供**。

数据流：
```
Gazebo+p3dx ──/<ns>/scan──> scan_filter ──/<ns>/filtered_scan──┬─> slam_gmapping ─/<ns>/map─> merge_map ─> /map,/planning_map
                                                              └─> pub_flipped_convexhull ─> /<ns>/convexhull,/scp_*
```

算法内部话题（**换 sim 无需对齐**）：
`filtered_scan`, `filter_cloud`, `map`, `map_metadata`, `convexhull`,
`vertices_convexhull`, `scp_boundary/vertices/reflectPoints/augment`,
`test_points`, `max_distance`, `slam_gmapping/entropy`, `/map`, `/planning_map`,
各 `RosAria/parameter_*`, `gazebo/parameter_*`。

所以真正要对齐的，只有下面这张"仿真器输入/输出"小表。

---

## 二、仿真环境真正需要提供的话题（逐项对齐）

下表 = three_mir 中由「Gazebo / p3dx 模型 / 控制器」产生或消费、且被 cure_planner
依赖的话题。这才是替换仿真环境时必须对齐的集合。

| three_mir 话题 | 类型 | dev_env 是否已有 | dev_env 对应话题 | 结论 |
|----------------|------|------------------|------------------|------|
| `/<ns>/scan` | sensor_msgs/LaserScan | △ 内容不同 | `/<ns>/filtered_scan` (LaserScan) | **需确认**：dev_env 是 3D 点云降维的过滤扫描；cure 要的是原始 2D 360° 激光。类型同，内容/视场可能不一致 |
| `/<ns>/joint_states` | sensor_msgs/JointState | ✅ 已有 | `/<ns>/joint_states` | 对齐 |
| `/<ns>/base_pose_ground_truth` | nav_msgs/Odometry | ✅ 已有(改名) | `/<ns>/lidar/odometry_gt` | 内容相同(真值里程计)，**话题名不同，需 remap** |
| `/<ns>/RosAria/odom` | nav_msgs/Odometry | ✅ 已有(改名) | `/<ns>/lidar/odometry_gt` | 内容相同(轮式里程计)，**名不同，需 remap** |
| `/<ns>/RosAria/cmd_vel` | geometry_msgs/Twist | ✅ 已有(改名) | `/<ns>/mr1000_velocity_controller/cmd_vel` | 速度指令，**名不同，需 remap** |
| `/clock` | rosgraph_msgs/Clock | ✅ 已有 | `/clock` | 对齐 |
| `/tf`, `/tf_static` | tf/tfMessage, tf2_msgs/TFMessage | ✅ 已有 | 同名 | 对齐(但 frame 命名/链路需核对) |
| `/gazebo/*` | gazebo_msgs/* | ✅ 已有 | 同名 | 对齐(两边都是 Gazebo) |

dev_env 额外提供、three_mir 没有的传感器（可忽略或可利用）：
- `/<ns>/velodyne_points` (3D 点云)、`/<ns>/registered_scan`、`/<ns>/state_estimation`、
  `/<ns>/front_camera/*`（相机）。cure_planner 用不到，留着无害。

---

## 三、缺失 / 需要处理的项（替换时的实际工作）

### 1. ★ 唯一真正的内容缺口：2D 激光 `/<ns>/scan`
cure_planner 的整条链（scan_filter → gmapping → convexhull）都从 `/<ns>/scan`
这个**原始 2D LaserScan** 起步。dev_env 没有同义的原始 2D 激光：
- dev_env 的 `/<ns>/filtered_scan` 虽是 LaserScan，但它是 3D 点云处理后的产物，
  视场角/角分辨率/最大距离很可能与 p3dx 的 SICK 2D 激光不同，gmapping 直接吃可能建图异常。
- **方案 A**：在 dev_env 机器人模型上加一个 2D laser 插件，直接发 `/<ns>/scan`（最稳）。
- **方案 B**：用 `pointcloud_to_laserscan` 把 `/<ns>/velodyne_points` 转成 `/<ns>/scan`。

### 2. 话题改名 → 用 remap 解决（无内容缺口）
在新的 launch 里对 cure_planner 节点做 remap，或反过来在 sim 侧 remap：
- `base_pose_ground_truth`  ←→  `lidar/odometry_gt`
- `RosAria/odom`            ←→  `lidar/odometry_gt`
- `RosAria/cmd_vel`         ←→  `mr1000_velocity_controller/cmd_vel`

### 3. 机器人数量：4 vs 2
three_mir 起 4 个机器人(robot_1..4)，dev_env 当前只有 2 个(robot_1,2)。
需把 dev_env 的机器人 spawn 扩展到 4 个，命名空间 robot_1..robot_4。

### 4. TF 帧命名与链路
- three_mir：`/map → /<ns>/map`（多机各自地图，静态 TF 拼接），`tf_prefix=<ns>`。
- dev_env：`map → <ns>/odom → base_link → <ns>/velodyne`。
两套 TF 结构不同。换 sim 后需保证 cure_planner 期望的 `<ns>/map`、`base_link`、
激光 frame 等仍然连通；gmapping 需要 odom→base 链。**这是最易出错处，需逐帧核对。**

---

## 四、一句话总结
内容上真正缺的只有 **原始 2D 激光 `/<ns>/scan`**（dev_env 是 3D 点云体系）；
其余差异都是**话题改名**(remap 可解) 和 **机器人数量/TF 帧** 的工程适配。
cure_planner 的 filtered_scan / map / convexhull 等都是算法自产，与仿真环境无关。
