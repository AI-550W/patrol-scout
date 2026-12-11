#!/bin/bash
# 一键把 Gazebo 世界恢复到初始状态：小车回到起点、odom 清零、仿真继续播放。
# 用法： Gazebo 窗口保持打开，在任意 WSL 终端执行  bash reset_world.sh
# 适用场景：小车跑偏到地图外、导航报"当前位置在地图外，无法规划"时。
#
# 注意：reset 服务在软件渲染 / 高负载下可能超时。若失败，脚本会明确提示
#       关闭 Gazebo 窗口重开——那是唯一能同时复位小车与 odom 的可靠方式。

source /opt/ros/jazzy/setup.bash

echo "[1/2] 重置世界（小车回起点 + odom 清零）..."
if gz service -s /world/house_patrol/reset \
    --reqtype gz.msgs.Empty --reptype gz.msgs.Boolean --req ''; then
  echo "      世界已重置"
else
  echo ""
  echo "[失败] 重置服务超时——Gazebo 未响应。"
  echo "       软件渲染下该服务常超时。请按下面步骤手动重启（唯一可靠方式）："
  echo "       1) 在 Gazebo 窗口按 Ctrl+C 或直接关闭窗口"
  echo "       2) 重新执行: bash run_gazebo.sh"
  echo "       3) 确认场景出现后点播放，再运行 bash run_nav.sh"
  exit 1
fi

echo "[2/2] 解除暂停（开始播放）..."
gz service -s /world/house_patrol/control \
  --reqtype gz.msgs.WorldControl --reptype gz.msgs.Boolean \
  --req "pause: false" > /dev/null 2>&1 \
  && echo "      已播放" \
  || echo "      请在 Gazebo 窗口手动点底部播放按钮"

echo "[完成] 小车已回到起点。现在执行："
echo '  bash run_nav.sh "先去客厅，再去厨房，最后回起点"'
