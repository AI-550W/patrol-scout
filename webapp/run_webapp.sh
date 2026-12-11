#!/bin/bash
# 一页式 Demo：户型图 → 3D 场景 → 自然语言巡检（在 Ubuntu / WSL 里运行）
#
# 用法：
#   bash webapp/run_webapp.sh              # 默认 8000 端口
#   bash webapp/run_webapp.sh --port 8080  # 换端口
#
# 启动后：Windows 浏览器打开 http://localhost:8000
# 需要的东西（都会先自检一遍，缺什么会告诉你装什么）：
#   ROS 2 Jazzy + Gazebo Harmonic + ros_gz_bridge   ← 跑仿真
#   python3-opencv + rapidocr-onnxruntime           ← 识别户型图（缺了也能用，只是要手画墙）

HERE="$(cd "$(dirname "$0")" && pwd)"
ROOT="$(cd "$HERE/.." && pwd)"
cd "$ROOT" || exit 1

if [ -f /opt/ros/jazzy/setup.bash ]; then
  # shellcheck disable=SC1091
  source /opt/ros/jazzy/setup.bash
else
  echo "[警告] 没找到 /opt/ros/jazzy/setup.bash —— 没装 ROS 2 Jazzy？"
  echo "       没有 ROS 也能开网页，但无法启动 Gazebo。"
  echo "       只想看界面：python3 webapp/mock_server.py"
fi

echo "=============================================="
echo " 户型图 → 3D 巡检  (一页式 Demo)"
echo " 仓库：$ROOT"
echo "=============================================="

# WSLg：从非登录 shell 启动时可能没有 DISPLAY，补一个，否则 Gazebo 窗口出不来
if [ -z "${DISPLAY:-}" ] && [ -S /tmp/.X11-unix/X0 ]; then
  export DISPLAY=:0
  echo "[信息] 已自动补 DISPLAY=:0（WSLg）"
fi

# --- 自检：缺什么提示什么，但不阻止启动 ---
python3 -c "import cv2" 2>/dev/null \
  || echo "[提示] 缺少 opencv → 识别墙体不可用（手画也能用）：sudo apt install -y python3-opencv"
python3 -c "import rapidocr_onnxruntime" 2>/dev/null \
  || echo "[提示] 缺少 rapidocr → 房间名识别不可用：python3 -m pip install --break-system-packages rapidocr-onnxruntime"
python3 -c "import rclpy" 2>/dev/null \
  || echo "[提示] 缺少 rclpy → 网页上没有位姿镜像（Gazebo 窗口仍可用）"
command -v gz >/dev/null 2>&1 \
  || echo "[提示] 找不到 gz 命令 → 装 Gazebo Harmonic：sudo apt install -y gz-harmonic"

PORT=8000
if [ "$1" = "--port" ] || [ "$1" = "-p" ]; then PORT="${2:-8000}"; fi
if command -v ss >/dev/null 2>&1 && ss -ltn 2>/dev/null | grep -q ":$PORT "; then
  echo "[错误] 端口 $PORT 已被占用，换一个：bash webapp/run_webapp.sh --port 8080"
  exit 1
fi

echo "[信息] 打开 http://localhost:$PORT  （Windows 浏览器直接访问即可）"
echo "[信息] 停止服务：Ctrl+C"
echo "----------------------------------------------"

exec python3 "$HERE/server.py" "$@"
