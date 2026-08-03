# MPC / plan_manager 交接备忘

2026-08-02 排查"机器人扭动、不沿 mincoPath 前进"时整理。**未做任何代码改动**，以下均为待修项。

## 一、两个必须先知道的约定

**1. MINCO 轨迹的两个通道是 `(θ, s)`，不是 `(x, y)`。**

`getVel()` 返回 `(ω, v)`——`.x()` 是角速度，`.y()` 是线速度。x/y 坐标要靠
`∫v·cosθ dt` 积分出来。这个积分在两处实现，改一处必须同步另一处：

- `mpc_controller/include/mpc_controller/traj_anal.hpp:50-107`（MPC 参考轨迹）
- `back_end/src/optimizer.cpp:1630+` `mincoPathPub()`（rviz 可视化）

两者不一致时，rviz 里的路径和 MPC 实际跟踪的路径就是两条线。

**2. MPC 的控制量本身就是速度。**

决策变量 `z = [x,y,θ | v,ω]`（`mpc.cpp:386-388`），QP 解出的 `v/ω` 直接发
`cmd_vel`，不存在积分/力矩转换。`scale_down_param_` 直接乘在 QP 上下界上
（`mpc.cpp:544-547`），这是限速的唯一入口。

注意发布的是 `output(·, delay_num)` 而非第 0 列（`mpc.cpp:243-255`）。

## 二、待修问题（按影响排序）

### P0 `delay_num` 与 `dt` 差 10 倍

`mpc3ms_unknown.yaml`: `dt=0.1`、`cmd_timer_rate=100`、`delay_num=5`。

命令周期 0.01s，但模型步长 0.1s。`output_buff` 每个命令周期压一次
（`mpc.cpp:689-693`），5 个元素只覆盖**过去 50ms**；而 `predictMotion()` 把每个
元素按 `dt=0.1` 往前推（`mpc.cpp:339-349`），于是 `xbar[5]` 是**0.5s 后**的状态。

QP 在 `xbar[delay_num]` 线性化（`mpc.cpp:450`），解出的 `u_0` 是给 0.5s 后那个位姿
用的，却被立刻发出去 → 最多 0.35m / 45° 超前量（`max_vel=0.7`、`max_omega=1.571`）。
表现为提前打方向、过冲、反向修正，朝向始终对不上路径切线。

**改**：`delay_num: 0`。真实作动延迟远小于 `dt=0.1`，维度计算能自洽。

### P0 里程计 twist 是世界系，被当成机体前向速度

odometry 来自 p3d 插件，`frameName=map`
（`development_environment/vehicle_simulator/urdf/mr1000_motor.urdf.xacro:240-250`）。
该插件对 `map`/`world` 会让 `reference_link_` 保持空，twist 就是 `WorldLinearVel()`。

`plan_manager.hpp:1343` 直接当机体前向速度用，经 `plan_start_state_VAJ` 成为 MINCO
的初始速度约束：

| 朝向 | 真实前向速度 | 规划器以为 |
|---|---|---|
| +x | 0.7 | 0.7 ✓ |
| +y | 0.7 | ~0（以为停着）|
| −x | 0.7 | −0.7（以为倒车）|

这是"路径起点切向和机器人朝向对不上"的直接原因。

**改**：同一回调里已有 `yaw`，投影一下即可。`angular.z` 不用改（平面绕 z 旋转两系相同）。

```cpp
const double v_body = msg->twist.twist.linear.x * cos(yaw)
                    + msg->twist.twist.linear.y * sin(yaw);
```

MPC 侧不受影响：`stateTrans` 位置更新用的是传入指令而非 `s.v`，且 `s.v` 随后被覆盖，
`delay_num>0` 时 `now_state.v` 进不了 QP；`now_state.w` 完全没被用到。

### P1 权重助长振荡

`matrix_q: [15,15,0,1]`、`matrix_rd: [1.0,0.05]`。

差速底盘只能靠转向消侧向误差，θ 权重比 x/y 低 15 倍 → 求解器大幅甩 θ 追位置误差；
ω 变化率惩罚仅 0.05，几乎无阻尼。`Q[2]=0` 关掉了速度前馈，所以 `dref(1,·)`
（`mpc.cpp:236`）算了但在 QP 里是死数据。

修完 P0 若仍抖，试 `q:[10,10,0.5,4.0]`、`rd:[1.0,0.5]`。

### P1 求解预算几乎为零 + 静默失败

`max_mpc_time=0.0097` vs 命令周期 0.01（`use_sim_time=true`，单位是仿真秒）。
`nx≈250`，而 `solveMPCV()` 每次调用都重建稀疏矩阵并新建 `OsqpEigen::Solver`
——`setWarmStart(true)` 对新实例无意义。实际只跑完 1–3 次 SQP 迭代。

`mpc.cpp:586-599` 一串 `if (!...) return;` 失败时不打日志，`output` 保持上周期值
继续发。**至少加 `ROS_WARN_THROTTLE`**，否则这类问题查不出来。

### P1 `emergencyStop()` 两个 bug

`mpc.cpp:696-717`：

- **`msg->data` 从没被检查**。plan_manager 解除急停时发 `false`
  （`plan_manager.hpp:1605-1610`、`1751-1755`），这条"解除"消息同样清掉
  `receive_traj_`，MPC 到下一条轨迹前不发指令。配合 `replan_time=0.08` → 走走停停。
  开头加 `if (!msg->data) return;`。
- **`cmd_vel` 构造了但没 `publish`**，真急停时底盘保持上一个速度。

## 三、其他坑

- **话题名带前导斜杠**：`/mpc/Ref_path`、`/mpc/cmd_path`、`/mpc/sequence`
  （`mpc.cpp:62-71`）绕过了 namespace，4 个机器人全发同一话题，rviz 里混叠。
  不影响控制，但调试时会误导。
- **`getPstate()` 无边界检查**：`floor(t/state_seq_res_)` 直接索引
  `state_sequence_`（`traj_anal.hpp:90`）。`start_time=-1` 时 `t_cur` 为负 → 越界。
- **`has_target_type_` 由 `/robot_N/scale_down_pram` 触发**（`mpc.cpp:719-722`），
  且是 `CmdCallback` 的硬门（`mpc.cpp:197`）。plan_manager 不发这个话题，
  MPC 一条 `cmd_vel` 都不会发。
- **工作区里有两个 `cmd_vel` 发布者**：MPC 和
  `local_planner/pathFollower`。`develop_environment.launch:95` 把后者重映射到
  `mr1000_velocity_controller/cmd_vel`——和 MPC 同一话题。当前 `new_env.launch`
  不启动 local_planner，所以没冲突；但走 `multi_robot.launch` 那条链会两者同时发。
  查异常时先 `rostopic info` 确认发布者只有一个。
- **`stateTrans` 里对 `s.v` 的限幅是死代码**（`mpc.cpp:323-335`）：位置更新用参数
  `a`，`s.v` 随后被 `a` 覆盖。实际限幅靠 QP 上下界。参数名 `a` 是速度不是加速度。

## 四、本次排查的验证边界

- **已核实**：静态代码；`rosparam get /robot_1/mpc` 实际加载值；
  `rosnode info /robot_1/mpc` 确认 `cmd_vel` 发布者只有 MPC 一个、`use_sim_time=true`。
- **未能核实**：任何话题数据。该 shell 收不到入向 TCP（`/clock` 对照组同样超时），
  所以 P0 两项的**运行时**表现没有实测确认，仅为代码推断。
  修改后请用 `rostopic echo` 实测。
