#!/bin/bash
# 日志固定写到 ./logs/(相对本脚本),每次运行覆盖,不再按时间戳建目录。
#   logs/planner_N.log   每台机器人规划器的完整输出
#   logs/explorer_N.log  每台探索管理器的完整输出
#   logs/diag_all.log    << 只含诊断行的汇总,贴这个给我就够了
#
# 两点要注意:
# 1) 必须 2>&1 —— ROS_ERROR/ROS_WARN 走 stderr,而 [DIAG-4]/[FIX-1] 的关键分支
#    都是 ERROR/WARN 级,只重定向 stdout 会漏掉全部证据。
# 2) 终端里只显示过滤后的诊断行(完整输出仍落盘),否则 goal_callback 那堆
#    分隔线会以 10 Hz 把屏幕冲掉,根本没法看。
cd "$(dirname "$0")" || exit 1
LOG_DIR="./logs"
mkdir -p "$LOG_DIR"
rm -f "$LOG_DIR"/planner_*.log "$LOG_DIR"/explorer_*.log "$LOG_DIR"/diag_all.log
: > "$LOG_DIR/diag_all.log"

# 诊断行的过滤模式。行都很短,O_APPEND 下多进程追加同一文件是原子的,
# 所以八个节点共写 diag_all.log 不会互相截断。
# 注意两个坑:
#  - FIX-1 已回退,别再留在这里,否则 grep 恒不命中会让人以为"日志丢了"。
#  - 旧模式里的 'TOO FAR' 匹配不到现在的 '[DIAG-5][TOO-FAR]'(空格 vs 连字符),
#    那条超距减速日志一直没进 diag_all.log。改成按 tag 匹配,不再依赖日志正文措辞。
PAT='\[DIAG-4\]|\[DIAG-5\]|\[DIAG-7\]|\[DIAG-8\]|\[FIX-2|\[FIX-5\]|\[FIX-8\]|\[DIAG\]\[MPC-GATE\]|\[scale_down\]|Lbfgs:|Solver error|EMERGENCY_STOP|LoS STOP|STOP RELEASE'

echo "logs -> $(cd "$LOG_DIR" && pwd)"

for i in 1 2 3 4; do
  gnome-terminal -- bash -c "source ~/ws_case/devel/setup.bash; roslaunch cure_planner traj_opt.launch robot_name:=robot_$i 2>&1 | tee $LOG_DIR/planner_$i.log | grep --line-buffered -E '$PAT' | sed -u 's/^/[R$i] /' | tee -a $LOG_DIR/diag_all.log"
  sleep 1
done

for i in 1 2 3 4; do
  gnome-terminal -- bash -c "source ~/ws_case/devel/setup.bash; roslaunch exploration_manager single_drone_subcluster_exploration.xml drone_id:=$i world_name:=larger_garage odom_prefix:=/robot drone_num:=4 2>&1 | tee $LOG_DIR/explorer_$i.log"
  sleep 1
done

cat <<EOF

日志目录: $(cd "$LOG_DIR" && pwd)

复现出"跟随机器人变慢"之后,直接把这个文件贴给我:
  $(cd "$LOG_DIR" && pwd)/diag_all.log

想自己先看的话:
  tail -100 $LOG_DIR/diag_all.log

  # FIX-8 主判据:end_fix 出现说明确实拦下了凭空多出的 π。
  grep "\[FIX-8\]"      $LOG_DIR/diag_all.log | tail -30
  # DIAG-7:看转角到底是起步(start)、中途(mid)还是终点(end)贡献的。
  # 旧基线 0.704m 分了 3.706s = 0.19 m/s,其中 end 独占约 3.14 rad。
  grep "\[DIAG-7\]"     $LOG_DIR/diag_all.log | tail -30
  # DIAG-8:星凸约束是否真的在影响优化。cost_active=0 => 邻居位置/凸包对轨迹零影响。
  grep "\[DIAG-8\]"     $LOG_DIR/diag_all.log | tail -30
  # FIX-5:GOINGTOGOAL 不再是吸收态的证据
  grep "\[FIX-5\]"      $LOG_DIR/diag_all.log | tail -30
  # 超距减速(只对 GREEN 生效);closing<0 表示目标方向在远离该邻居
  grep "\[DIAG-5\]"     $LOG_DIR/diag_all.log | tail -30
  grep "\[scale_down\]" $LOG_DIR/diag_all.log | tail -30
EOF
