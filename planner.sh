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
PAT='\[DIAG-4\]|\[DIAG-5\]|\[DIAG-7\]|\[FIX-2|\[FIX-5\]|\[FIX-8\]|\[FIX-9\]|\[FIX-10\]|\[FIX-11\]|\[DIAG\]\[MPC-GATE\]|\[scale_down\]|Lbfgs:|Solver error|EMERGENCY_STOP|LoS STOP|STOP RELEASE'

echo "logs -> $(cd "$LOG_DIR" && pwd)"

# ---- 实验指标目录:一次运行只能有一个 exp_NNN ----
# 必须在这里分配好 exp_index 再传给四个节点。ExplMetrics 在构造函数里就建目录,
# 而 exp_index 缺省 0 时它退化成"扫 result/ 取最大值 +1"。四个节点隔 1s 起,
# 于是 R1 建 exp_001、R2 看见它建 exp_002 ……一次运行摊成四个目录,
# 每个目录只有一台机器人的 path_length/robot_N.csv。分配一次就都落进同一个目录。
source ~/ws_case/devel/setup.bash
PKG_DIR="$(rospack find exploration_manager)" || PKG_DIR=""
if [ -z "$PKG_DIR" ]; then
  # 不能兜底成相对路径:那样算出来的编号会和节点内部(用 ros::package::getPath
  # 解析,和这里未必同一个目录)不一致,exp_index 会退回 1 并覆盖已有的 exp_001。
  echo "ERROR: rospack find exploration_manager 失败,先 catkin_make 或检查 devel/setup.bash" >&2
  exit 1
fi
RESULT_ROOT="$PKG_DIR/result"
mkdir -p "$RESULT_ROOT" || exit 1
# 取已有 exp_NNN 的最大编号 +1,和节点内的 fallback 规则保持一致。
EXP_INDEX=$(( $(ls -1 "$RESULT_ROOT" 2>/dev/null \
  | sed -n 's/^exp_0*\([0-9][0-9]*\)$/\1/p' \
  | sort -n | tail -1 | grep -E '^[0-9]+$' || echo 0) + 1 ))
EXP_DIR="$RESULT_ROOT/$(printf 'exp_%03d' "$EXP_INDEX")"
echo "metrics -> $EXP_DIR  (exp_index=$EXP_INDEX, 四台机器人共用)"

for i in 1 2 3 4; do
  gnome-terminal -- bash -c "source ~/ws_case/devel/setup.bash; roslaunch cure_planner traj_opt.launch robot_name:=robot_$i 2>&1 | tee $LOG_DIR/planner_$i.log | grep --line-buffered -E '$PAT' | sed -u 's/^/[R$i] /' | tee -a $LOG_DIR/diag_all.log"
  sleep 1
done

for i in 1 2 3 4; do
  gnome-terminal -- bash -c "source ~/ws_case/devel/setup.bash; roslaunch exploration_manager single_drone_subcluster_exploration.xml drone_id:=$i world_name:=larger_garage odom_prefix:=/robot drone_num:=4 exp_index:=$EXP_INDEX 2>&1 | tee $LOG_DIR/explorer_$i.log"
  sleep 1
done

cat <<EOF

日志目录: $(cd "$LOG_DIR" && pwd)
指标目录: $EXP_DIR
  path_length/robot_1..4.csv  四台机器人的里程,同一目录
  grid_completion.csv         只有 compute host 写
  connectivity/               需要 connectivity_exploration 发 /connectivity/directional_weight,
                              本工作空间没这个包,所以是空的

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
