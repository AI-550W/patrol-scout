#!/bin/bash
# 视角说明 / 可选尝试
#
# 现状（重要）：本环境里自动切镜不可靠，已从所有启动脚本中移除。
#   /gui/move_to/model 内部用 scene->VisualByName(名字) 找目标，
#   而 gz-sim 渲染层给出的 visual 名字与 SDF 里 <visual name='...'> 并不一致
#   （实测传 vis_robot_chassis / house_center 都报
#    [ViewAngle.cc:333] Failed to get visual with ID [...]），
#   与其反复试错，不如把相机交给人。
#
# 手动操作（推荐，永远有效）：
#   · 旋转：鼠标左键拖动
#   · 平移：鼠标中键拖动
#   · 缩放：滚轮
#   · 跟随小车：左侧 Entity Tree 里右键 patrol_robot → Follow
#               （或直接在画面里右键那台小红车 → Follow）
#   · 回到俯视：View 菜单 → Top，或 View → Reset View
#
# 本脚本不带参数时只打印上面的说明；
# 带 top / follow 参数时会尝试调用服务（部分环境可用，失败属正常）。

source /opt/ros/jazzy/setup.bash 2>/dev/null || true

usage() {
  cat <<'EOF'
手动视角操作（推荐）：
  旋转 = 鼠标左键拖动     平移 = 鼠标中键拖动     缩放 = 滚轮
  跟随小车 = Entity Tree 里右键 patrol_robot → Follow
  回到俯视 = View 菜单 → Top / Reset View
EOF
}

SERVICE="/gui/move_to/model"
ROBOT_VIS="vis_robot_chassis"
CENTER_VIS="vis_house_center"

case "${1:-}" in
  top|follow)
    if ! gz service -l 2>/dev/null | grep -qx "$SERVICE"; then
      echo "[视角] 服务 $SERVICE 不存在（View Angle 插件没加载）。"
      usage
      exit 0
    fi
    if [ "$1" = "top" ]; then
      NAME="$CENTER_VIS"; DIST="${PATROL_TOP_Z:-20}"
      DIRQ="{x: 0, y: 0, z: -1, w: 0}"
    else
      NAME="$ROBOT_VIS"; DIST="${PATROL_FOLLOW_Z:-3.5}"
      DIRQ="{x: 0.34, y: 0, z: -0.94, w: 0}"
    fi
    echo "[视角] 尝试通对准 $NAME ..."
    if gz service -s "$SERVICE" \
        --reqtype gz.msgs.GUICamera --reptype gz.msgs.Boolean \
        -r "name: \"$NAME\", pose: {position: {z: $DIST}, orientation: $DIRQ}, projection_type: \"orbit\"" \
        --timeout 4000 >/dev/null 2>&1; then
      echo "[视角] 调用已发出"
    else
      echo "[视角] 调用失败（本环境常见）。请手动操作："
      usage
    fi
    ;;
  ""|-h|--help)
    usage
    ;;
  *)
    echo "用法: bash camera_view.sh [top|follow]" >&2
    exit 1
    ;;
esac
