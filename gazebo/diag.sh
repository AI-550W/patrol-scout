#!/bin/bash
# 一键体检：小车不动 / 画面异常时先跑这个，把输出整段发回来即可定位。
# 用法：bash diag.sh
# 只读，不改任何东西。

source /opt/ros/jazzy/setup.bash 2>/dev/null || true

echo "===== 1. 相关进程 ====="
pgrep -af "gz sim"          | head -3 || echo "  [无] gz sim（Gazebo 没开？）"
pgrep -af parameter_bridge  | head -3 || echo "  [无] parameter_bridge（bridge 没起）"
pgrep -af patrol_nav        | head -3 || echo "  [无] patrol_nav（导航节点没跑）"

echo
echo "===== 2. Gazebo 服务（关键：有没有 control 和 move_to）====="
gz service -l 2>/dev/null | grep -E "house_patrol/control|move_to/model" | sed 's/^/  /'
gz service -l 2>/dev/null | grep -q "house_patrol/control" || echo "  [缺] /world/house_patrol/control（世界名不对或 Gazebo 没加载场景）"
gz service -l 2>/dev/null | grep -q "move_to/model"        || echo "  [缺] /gui/move_to/model（View Angle 插件没加载，视角无法自动切换）"

echo
echo "===== 3. 仿真是否在推进（sim_time 两次采样）====="
sample() {
  timeout 5 gz topic -e -t /world/house_patrol/stats -n 1 2>/dev/null \
    | grep -A2 "sim_time" | tr -d '\n' | tr -s ' '
}
S1=$(sample)
sleep 1
S2=$(sample)
echo "  第一次: ${S1:-（收不到 stats）}"
echo "  第二次: ${S2:-（收不到 stats）}"
if [ -z "$S1" ]; then
  echo "  → 收不到 /world/house_patrol/stats，Gazebo 可能没在跑这个场景"
elif [ "$S1" = "$S2" ]; then
  echo "  → 仿真【没在推进】：处于暂停，或物理卡死（先点底部 ▶）"
else
  echo "  → 仿真在推进（正常）"
fi

echo
echo "===== 3b. 实时因子 RTF（软件渲染过低会让车'看起来不动'）====="
timeout 6 gz topic -e -t /world/house_patrol/stats -n 3 2>/dev/null \
  | grep -E "real_time_factor|sim_time" | tail -4 | sed 's/^/  /' \
  || echo "  收不到 stats"
echo "  说明：RTF 是"仿真1秒/真实1秒"的比例。"
echo "        < 0.2 时车看上去几乎不动（其实在动，只是时间被拉慢）；"
echo "        ≈ 1.0 为正常。若很低，把 house.sdf 里 physics 的"
echo "        max_step_size 调大（当前 0.004）或加大 PATROL_PHYS_DT。"

echo
echo "===== 4. ROS / Gazebo 话题对接 ====="
echo "  ROS 侧话题："
ros2 topic list 2>/dev/null | grep -E "cmd_vel|robot_pose|/odom|/clock" | sed 's/^/    /'
echo "  /cmd_vel 发布者数量：$(ros2 topic info /cmd_vel 2>/dev/null | grep -i 'publisher count' | tr -d '\n')"
echo "  注意：'有发布者' ≠ '有数据'。bridge 是先建 ROS 发布者再等 gz 数据，"
echo "        gz 侧话题名写错时照样显示 1 个发布者、但永远 0 帧。"
echo "  Gazebo 侧话题（关键：必须能看到 /patrol_robot_pose）："
gz topic -l 2>/dev/null | grep -E "cmd_vel|odom|pose" | sed 's/^/    /'
if gz topic -l 2>/dev/null | grep -qx "/patrol_robot_pose"; then
  echo "    ✓ /patrol_robot_pose 存在（PosePublisher 插件已生效）"
else
  echo "    ✗ 没有 /patrol_robot_pose → PosePublisher 插件没加载，"
  echo "      /robot_pose 不会来数据，导航会退回 /odom 定位"
fi

echo
echo "===== 4b. 定位数据实际速率（有数据才是通的）====="
for t in /robot_pose /odom; do
  echo "  $t："
  timeout 5 ros2 topic hz "$t" 2>/dev/null | tail -2 | sed 's/^/    /' \
    || echo "    收不到数据"
done

echo
echo "===== 5. 小车当前位姿 ====="
echo "  /robot_pose（真值）："
timeout 4 ros2 topic echo /robot_pose --once 2>/dev/null | head -12 | sed 's/^/    /' \
  || echo "    收不到（PosePublisher 未生效 → 主要靠 /odom 定位）"
echo "  /odom（里程计）："
timeout 4 ros2 topic echo /odom --once 2>/dev/null | grep -A4 "position:" | head -5 | sed 's/^/    /' \
  || echo "    收不到"

echo
echo "===== 完 ====="
echo "小贴士：如果第 3 项显示'没在推进'，先跑  bash test_move.sh  看车能不能动。"
