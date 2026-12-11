#!/bin/bash
# 排障专用：手动让小车动 5 秒，一次判断"小车不动"卡在哪一层。
#
# 用法：另开一个 WSL 终端，bash test_move.sh
#
# 它做四件事：解暂停 → 起 bridge → 记录小车位姿 → 直接发 /cmd_vel 5 秒 → 再看位姿。
#
# 结论怎么读：
#   位姿变了                    → 物理 / bridge / 话题全通，问题在导航脚本
#   位姿没变但 sim_time 在涨    → 指令发出去了但车不动 = 模型 / 关节 / 摩擦问题
#   位姿没变、sim_time 也不涨   → 仿真处于暂停（点 Gazebo 底部 ▶）

source /opt/ros/jazzy/setup.bash 2>/dev/null || true
HERE="$(cd "$(dirname "$0")" && pwd)"
WORLD="house_patrol"

echo "=========== 小车能动性检测 ==========="

# ---------- 0) DiffDrive 插件是否存在 ----------
echo "[0/4] 检查 DiffDrive 插件文件..."
DD=$(find /opt -name "*diff-drive*" 2>/dev/null | head -3)
if [ -n "$DD" ]; then
  echo "$DD" | sed 's/^/      /'
else
  echo "      [!] 系统里找不到 diff-drive 插件 —— 这就是轮子不转的根因。"
  echo "          安装： sudo apt install ros-jazzy-ros-gz-sim"
fi

# ---------- 1) 解暂停 ----------
echo "[1/4] 检查世界控制服务..."
if gz service -l 2>/dev/null | grep -q "^/world/$WORLD/control$"; then
  gz service -s "/world/$WORLD/control" \
    --reqtype gz.msgs.WorldControl --reptype gz.msgs.Boolean \
    --req "pause: false" --timeout 3000 >/dev/null 2>&1 \
    && echo "      已发送播放指令" \
    || echo "      [警告] 播放指令发送失败，请手动点 Gazebo 底部 ▶"
else
  echo "      [错误] 找不到 /world/$WORLD/control —— Gazebo 没开，或世界名不对" >&2
  exit 1
fi

# ---------- 2) 起 bridge ----------
echo "[2/4] 启动 ros_gz_bridge..."
pkill -f "parameter_bridge.*bridge.yaml" 2>/dev/null
sleep 1
ros2 run ros_gz_bridge parameter_bridge --ros-args -p config_file:="$HERE/bridge.yaml" &
BRIDGE_PID=$!
sleep 3

# ---------- 3) 记录初始状态 ----------
read_pose() {
  timeout 3 ros2 topic echo /robot_pose --once 2>/dev/null \
    | grep -A3 "position:" | tr -d ' \n' | head -c 120
}
# odom 是 DiffDrive 按“轮子转了多少”积分的里程计。
# 它变了 = 轮子确实在转（此时车不动就是打滑/被卡）；它不变 = 关节根本没被驱动。
read_odom() {
  timeout 3 ros2 topic echo /odom --once 2>/dev/null \
    | grep -A3 "position:" | tr -d ' \n' | head -c 120
}
read_simtime() {
  timeout 3 gz topic -e -t "/world/$WORLD/stats" -n 1 2>/dev/null \
    | tr -d ' \n' | grep -o 'sim_time{[^}]*}' | head -1
}

P0=$(read_pose)
O0=$(read_odom)
S0=$(read_simtime)
echo "[3/4] 初始状态"
echo "      位姿: ${P0:-（收不到 /robot_pose）}"
echo "      里程计: ${O0:-（收不到 /odom）}"
echo "      sim_time: ${S0:-（收不到 stats）}"

# ---------- 4) 直行 5 秒 ----------
echo "[4/4] 下发 /cmd_vel：直行 0.2 m/s，5 秒..."
timeout 5 ros2 topic pub -r 20 /cmd_vel geometry_msgs/msg/Twist \
  "{linear: {x: 0.2, y: 0.0, z: 0.0}, angular: {x: 0.0, y: 0.0, z: 0.0}}" >/dev/null 2>&1
timeout 2 ros2 topic pub -r 20 /cmd_vel geometry_msgs/msg/Twist \
  "{linear: {x: 0.0}, angular: {z: 0.0}}" >/dev/null 2>&1

P1=$(read_pose)
O1=$(read_odom)
S1=$(read_simtime)
echo "      停车。结束状态："
echo "      位姿: ${P1:-（收不到 /robot_pose）}"
echo "      里程计: ${O1:-（收不到 /odom）}"
echo "      sim_time: ${S1:-（收不到 stats）}"

kill "$BRIDGE_PID" 2>/dev/null

echo "--------------------------------------"
# 判据说明：SceneBroadcaster 只在 model 位姿【变化】时发布 pose 话题，
# 静止时收不到 /robot_pose 是正常的（不是故障）。所以：
#   · 结束时能收到 P1            → 车真的位移了
#   · 只有里程计变、P1 仍收不到  → 轮子空转/打滑（旧版本的经典症状）
if [ -n "$P1" ]; then
  echo "结论：车【动了】。物理 / bridge / 话题全通，问题只在导航层。"
  echo "      位姿 = $P1"
elif [ -n "$O0" ] && [ -n "$O1" ] && [ "$O0" != "$O1" ]; then
  echo "结论：轮子在【转】（里程计在变），但车身位移为 0 → 轮子空转/打滑。"
  echo "      检查：轮底是否接地(DART 需少量穿透)、轮子碰撞体是否 sphere、地面摩擦。"
elif [ -n "$S0" ] && [ "$S0" != "$S1" ]; then
  echo "结论：仿真在推进，轮子【没转】→ 驱动链问题：DiffDrive 插件未生效，"
  echo "      或关节没被驱动。请把【启动 Gazebo 那个终端】的报错行发我。"
else
  echo "结论：仿真【没有推进】→ 处于暂停。点 Gazebo 底部 ▶ 后重跑本脚本。"
fi
