#!/bin/bash
# 在 WSL Ubuntu 中启动户型图 3D 巡检场景（第 6 步）
# 用法：bash run_gazebo.sh
# 若窗口黑屏，脚本已自动启用软件渲染回退。

set -e
source /opt/ros/jazzy/setup.bash

HERE="$(cd "$(dirname "$0")" && pwd)"

# 核显 / WSLg 软件渲染回退（Gazebo 黑屏时必需）
export LIBGL_ALWAYS_SOFTWARE=1
# 渲染引擎默认 ogre2（gz-sim 8 官方默认）。ogre1 已弃用，在软件渲染下会
# 出现界面泛橙、鼠标无法拖动/缩放。退回 ogre： PATROL_ENGINE=ogre bash run_gazebo.sh
export PATROL_ENGINE="${PATROL_ENGINE:-ogre2}"
export GZ_SIM_RENDER_ENGINE="$PATROL_ENGINE"

WORLD_DIR="$HOME/patrol_ws/worlds"
mkdir -p "$WORLD_DIR"

# 场景文件位置：本脚本同目录 house.sdf
# （HERE 由脚本自身位置推导，仓库放在 /mnt/d、~/ 还是别处都能跑）
SRC="$HERE/house.sdf"
if [ -f "$SRC" ]; then
  cp "$SRC" "$WORLD_DIR/house.sdf"
  echo "[信息] 已复制场景文件到 $WORLD_DIR"
  # 房间中文标牌纹理与材质脚本（file://labels 相对 URI 依赖此目录）
  if [ -d "$HERE/labels" ]; then
    mkdir -p "$WORLD_DIR/labels"
    cp -r "$HERE/labels/." "$WORLD_DIR/labels/"
    echo "[信息] 已复制房间标牌纹理到 $WORLD_DIR/labels"
  fi
fi

# 让 Gazebo 能从 worlds 目录解析 file://labels 材质脚本
export GZ_SIM_RESOURCE_PATH="$WORLD_DIR:${GZ_SIM_RESOURCE_PATH:-}"

# 把 SDF 里的相对材质 URI 换成绝对路径：
# OGRE 的 <script><uri> 对 file:// 相对路径解析不稳，绝对路径最可靠。
if [ -d "$WORLD_DIR/labels" ] && [ -f "$WORLD_DIR/house.sdf" ]; then
  sed -i "s|file://labels|file://$WORLD_DIR/labels|g" "$WORLD_DIR/house.sdf"
fi

if [ ! -f "$WORLD_DIR/house.sdf" ]; then
  echo "[错误] 找不到 house.sdf" >&2
  echo "       先生成场景：  python3 gen_gazebo_world.py  （或 Windows 侧 python gen_gazebo_world.py）" >&2
  exit 1
fi

# 启动前 SDF 语法预检：拦住 cylinder 用 <height> 之类的非法标签，
# 避免 Gazebo 加载时崩溃（本次崩溃即由这类问题 + 方向光/阴影引发）。
if command -v gz >/dev/null 2>&1; then
  CHECK=$(gz sdf -k "$WORLD_DIR/house.sdf" 2>&1 || true)
  if echo "$CHECK" | grep -qiE "error|not defined|invalid"; then
    echo "[警告] SDF 预检发现问题（通常为可忽略的渲染警告）：" >&2
    echo "$CHECK" | head -10 >&2
  else
    echo "[信息] SDF 语法预检通过"
  fi
fi

echo "[信息] 启动 Gazebo，场景：$WORLD_DIR/house.sdf"
echo "[信息] 界面 = Gazebo 官方默认布局（house.sdf 里不再自定义 <gui>）"
echo "[信息] 视角【不锁定】：鼠标左键拖动 = 旋转，中键 = 平移，滚轮 = 缩放"
echo "[信息] 想看房子全貌：菜单 View → Top；想看小车：Entity Tree 里右键 patrol_robot → Follow"
echo "[信息] 注意：Gazebo 只是“世界”，不会自己开车。"
echo "       要让小车动，必须另开一个终端执行： bash run_nav.sh"

# 默认 gui.config 的 WorldControl 通常不会暂停，但个别版本启动后仍停在暂停态。
# 这里在 GUI 起来约 8 秒后补发一次"播放"，只发一次、不循环（循环会拖垮软件渲染）。
( sleep 8; gz service -s /world/house_patrol/control \
    --reqtype gz.msgs.WorldControl --reptype gz.msgs.Boolean \
    --req "pause: false" --timeout 3000 >/dev/null 2>&1 ) &

gz sim "$WORLD_DIR/house.sdf"
