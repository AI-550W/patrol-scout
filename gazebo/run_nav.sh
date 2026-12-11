#!/bin/bash
# 启动自然语言导航（前提：Gazebo 已用 run_gazebo.sh 打开场景）
#
# 用法：
#   bash run_nav.sh                     # 默认指令
#   bash run_nav.sh "先去主卧，再去厨房"  # 自定义指令
#
# ============================== 视角约定 ==============================
# 本脚本【完全不碰相机】。不调用任何 /gui/move_to/* 服务，不切 top、不切 follow。
#   · 开局：场景自带的俯视姿态（house.sdf 里 MinimalScene 的 camera_pose）
#   · 过程中：鼠标左键拖动 = 旋转，滚轮 = 缩放，始终有效
#   · 想看小车：Gazebo 左侧 Entity Tree 里【右键 patrol_robot → Follow】
# 为什么要这样：自动切镜依赖 /gui/move_to/model，而该服务在本环境对
# visual 名字的解析不稳定（一直报 Failed to get visual with ID），
# 与其反复试错，不如把相机交还给人，车能不能走才是主线。
#
# ============================== 本脚本做四件事 ==============================
#   1) 解除 Gazebo 暂停，并【验证】仿真确实在推进
#   2) 启动 ros_gz_bridge
#   3) 验证 ROS / Gazebo 两侧话题确实接上
#   4) 启动导航节点
#
# 注意：这里【不用 set -e】。以前用 set -e 时，任何一步非零退出都会让脚本
# 静默中断，表现就是"命令跑完但小车一动不动"，很难和"根本没发指令"区分开。
# 现在每一步都显式打印结果，卡在哪一步一眼能看到。

source /opt/ros/jazzy/setup.bash 2>/dev/null || true

HERE="$(cd "$(dirname "$0")" && pwd)"
MAP="$HERE/../map.json"
INSTRUCTION="${1:-先去客厅，再去厨房，最后回起点}"
WORLD="house_patrol"

echo "=============================================="
echo " 自然语言巡检导航"
echo " 指令：$INSTRUCTION"
echo " 地图：$MAP"
echo "=============================================="

# ---------------- 1) 解除暂停 + 验证仿真在推进 ----------------
echo "[1/4] 检查仿真是否在运行..."
gz service -s "/world/$WORLD/control" \
  --reqtype gz.msgs.WorldControl --reptype gz.msgs.Boolean \
  --req "pause: false" --timeout 3000 >/dev/null 2>&1 \
  && echo "      已发送播放指令" \
  || echo "      [!] 播放指令未送达（世界名不是 $WORLD？Gazebo 没开？）"

sim_time() {
  timeout 4 gz topic -e -t "/world/$WORLD/stats" -n 1 2>/dev/null \
    | tr -d ' \n' | grep -o 'sim_time{[^}]*}' | head -1
}
T1=$(sim_time)
sleep 1
T2=$(sim_time)
if [ -z "$T1" ]; then
  echo "      [!] 收不到 /world/$WORLD/stats —— Gazebo 可能没在跑这个场景"
elif [ "$T1" = "$T2" ]; then
  echo "      [!] 仿真【没有推进】（sim_time 不变）"
  echo "          请到 Gazebo 窗口点底部 ▶ 播放按钮，然后重跑本脚本"
else
  echo "      仿真在推进，可以开车"
  echo "      sim_time: $T1 -> $T2"
fi

# ---------------- 2) 启动 bridge ----------------
echo "[2/4] 启动 ros_gz_bridge..."
pkill -f "parameter_bridge.*bridge.yaml" 2>/dev/null
sleep 1
ros2 run ros_gz_bridge parameter_bridge \
  --ros-args -p config_file:="$HERE/bridge.yaml" &
BRIDGE_PID=$!
sleep 3

if ! kill -0 "$BRIDGE_PID" 2>/dev/null; then
  echo "      [!] bridge 启动失败并退出（ros_gz_bridge 装了吗？）"
  echo "          检查： ros2 pkg executables ros_gz_bridge"
fi

# ---------------- 3) 验证话题 ----------------
echo "[3/4] 检查话题对接..."
echo "      ROS /cmd_vel 订阅者： $(ros2 topic info /cmd_vel 2>/dev/null \
  | grep -i 'subscription count' | tr -d '\n' | sed 's/^ *//')"
echo "      ROS /robot_pose 发布者： $(ros2 topic info /robot_pose 2>/dev/null \
  | grep -i 'publisher count' | tr -d '\n' | sed 's/^ *//')"
# 发布者数量只能当参考：bridge 刚启动时 DDS 发现可能还没收敛，数量可能是 0；
# 真正的判据是"有没有收到一帧真实数据"。/odom 是 20Hz 连续发布，链路通就一定有帧。
if timeout 6 ros2 topic echo /odom --once >/dev/null 2>&1; then
  echo "      /odom 已收到真实数据（定位链路通）"
else
  echo "      [!] 6 秒内 /odom 没有任何数据"
  echo "          → Gazebo 是否在播放？bridge 是否还活着？(bash diag.sh 可查)"
fi
if gz topic -l 2>/dev/null | grep -qx "/cmd_vel"; then
  echo "      Gazebo 侧 /cmd_vel 通道存在"
else
  echo "      [!] Gazebo 侧没有 /cmd_vel —— 小车 DiffDrive 没订阅上"
  echo "          检查 house.sdf 里 DiffDrive 的 <topic> 是否为 /cmd_vel"
fi

# 位姿通道：必须验证 gz 侧真有 /patrol_robot_pose，
# 光看 ROS 侧"发布者数量=1"没有意义 —— bridge 是先建发布者再等数据。
if gz topic -l 2>/dev/null | grep -qx "/patrol_robot_pose"; then
  echo "      Gazebo 侧 /patrol_robot_pose 存在（PosePublisher 已生效）"
else
  echo "      [!] Gazebo 侧没有 /patrol_robot_pose"
  echo "          → PosePublisher 插件没加载，/robot_pose 不会来数据"
  echo "          → 导航会自动退回 /odom 里程计定位（能跑完，但撞墙检测降级）"
fi

# ---------------- 4) 跑导航 ----------------
echo "[4/4] 启动导航节点（Ctrl+C 可随时停止）..."
echo "      视角请自行操作：拖动旋转 / 滚轮缩放 / 右键小红车 → Follow"
echo "----------------------------------------------"
python3 "$HERE/patrol_nav.py" --map "$MAP" "$INSTRUCTION"
NAV_RC=$?

kill "$BRIDGE_PID" 2>/dev/null
echo "----------------------------------------------"
if [ "$NAV_RC" -eq 0 ]; then
  echo "[完成] 巡检结束"
elif [ "$NAV_RC" -eq 2 ]; then
  echo "[完成] 退出码 2 = 启动自检未通过（定位通道没收到数据），未执行任何动作"
  echo "       处理：确认 Gazebo 正在播放，再原样重跑一次本命令即可"
else
  echo "[完成] 导航节点退出码 $NAV_RC（非 0 = 异常中断，原因在上方日志）"
fi
