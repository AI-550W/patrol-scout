#!/bin/bash
# 一键干净重启：清掉所有残留进程后重新打开 Gazebo 场景。
# 用途：解决"播放/暂停来回跳、小车无法控制、视角异常"——这些多是
#       之前崩溃/关窗遗留的 gz sim / bridge / 导航进程互相抢 world 导致。
# 用法：bash restart_clean.sh

set -e

echo "[1/3] 清理残留进程（Gazebo / bridge / 导航 / 视角）..."
# 注意：只杀本 demo 相关进程，不影响系统其他程序
for pat in "patrol_nav.py" "parameter_bridge" "camera_view.sh" "gz sim"; do
  pkill -f "$pat" 2>/dev/null || true
done
sleep 2
if pgrep -f "gz sim" >/dev/null 2>&1; then
  echo "      仍有 gz 进程，强制结束..."
  pkill -9 -f "gz sim" 2>/dev/null || true
  sleep 1
fi
echo "      已清理"

echo "[2/3] 重新生成场景（确保用最新相机/SDF 配置）..."
HERE="$(cd "$(dirname "$0")" && pwd)"
python3 "$HERE/gen_gazebo_world.py" >/dev/null 2>&1 && echo "      场景已更新" || echo "      跳过（可忽略）"

echo "[3/3] 启动 Gazebo..."
exec bash "$HERE/run_gazebo.sh"
