"""把 map.json（户型栅格地图）转成 Gazebo Harmonic 可直接打开的 3D 世界文件。

纯 Python 标准库实现，Windows / Ubuntu 均可运行，无需任何第三方依赖。

用法：
    python gen_gazebo_world.py [map.json 路径] [输出 .sdf 路径]

默认：
    输入 = ../map.json （上一级目录的 map.json）
    输出 = ./house.sdf （本目录下）

生成内容：
    1) 地面平面 + 太阳光
    2) 墙体：把每行连续的 '#' 合并成一个静态长方体，减少模型数量
    3) 房间地标：每个房间放一个彩色圆盘，起点为绿色
    4) 巡检小车：差速轮模型，预挂 DiffDrive 插件（话题 /cmd_vel、/odom）

坐标约定（与 grid_map.py 的 to_world 完全一致）：
    格子 (col, row) 中心的世界坐标 x=(col+0.5)*cell, y=(row+0.5)*cell
"""

from __future__ import annotations

import json
import math
import os
import sys
from pathlib import Path

# 房间地标配色（RGB，取值 0~1），按地图中房间出现顺序循环取用
PALETTE = [
    (0.20, 0.55, 0.95),  # 蓝
    (0.95, 0.55, 0.15),  # 橙
    (0.65, 0.30, 0.90),  # 紫
    (0.15, 0.75, 0.70),  # 青
    (0.95, 0.80, 0.20),  # 黄
    (0.95, 0.35, 0.55),  # 粉
    (0.40, 0.80, 0.30),  # 绿
    (0.75, 0.75, 0.75),  # 灰
]
START_COLOR = (0.10, 0.85, 0.25)  # 起点固定绿色


def _mat(rgb: tuple[float, float, float], alpha: float = 1.0) -> str:
    r, g, b = rgb
    return (
        f"<material><ambient>{r} {g} {b} {alpha}</ambient>"
        f"<diffuse>{r} {g} {b} {alpha}</diffuse>"
        f"<specular>0.2 0.2 0.2 1</specular></material>"
    )


def build_wall_links(grid: list[str], cell: float, height: float) -> list[str]:
    """逐行扫描，把连续的 '#' 合并成一个长方体 link。"""
    links: list[str] = []
    for row, line in enumerate(grid):
        col = 0
        while col < len(line):
            if line[col] != "#":
                col += 1
                continue
            start = col
            while col < len(line) and line[col] == "#":
                col += 1
            end = col - 1
            # 世界坐标：合并段的中心与长度
            x0 = (start + 0.5) * cell
            x1 = (end + 0.5) * cell
            cx = (x0 + x1) / 2.0
            length = x1 - x0 + cell
            cy = (row + 0.5) * cell
            links.append(
                f'      <link name="wall_r{row}_c{start}">\n'
                f"        <pose>{cx:.4f} {cy:.4f} {height / 2:.4f} 0 0 0</pose>\n"
                "        <collision name='col'><geometry><box>"
                f"<size>{length:.4f} {cell:.4f} {height:.4f}</size>"
                "</box></geometry></collision>\n"
                "        <visual name='vis'><geometry><box>"
                f"<size>{length:.4f} {cell:.4f} {height:.4f}</size>"
                "</box></geometry>"
                "<material><ambient>0.82 0.84 0.86 1</ambient>"
                "<diffuse>0.82 0.84 0.86 1</diffuse>"
                "<specular>0.1 0.1 0.1 1</specular></material>"
                "</visual>\n"
                "      </link>"
            )
    return links


def build_marker_links(
    markers: dict[str, list[int]], cell: float
) -> tuple[list[str], list[tuple[str, tuple[float, float, float]]]]:
    """为每个房间/起点生成一个彩色圆盘地标，返回 (link 列表, 配色对照)。"""
    links: list[str] = []
    legend: list[tuple[str, tuple[float, float, float]]] = []
    idx = 0
    for name, cell_xy in markers.items():
        col, row = int(cell_xy[0]), int(cell_xy[1])
        x, y = (col + 0.5) * cell, (row + 0.5) * cell
        rgb = START_COLOR if name == "起点" else PALETTE[idx % len(PALETTE)]
        idx += 1
        legend.append((name, rgb))
        links.append(
            f'      <link name="mark_{idx}">\n'
            f"        <pose>{x:.4f} {y:.4f} 0.011 0 0 0</pose>\n"
            "        <visual name='vis'><geometry><cylinder>"
            "<radius>0.20</radius><length>0.022</length>"
            "</cylinder></geometry>" + _mat(rgb) + "</visual>\n"
            "      </link>"
        )
    return links, legend


def build_robot(sx: float, sy: float) -> str:
    """差速轮巡检小车：车身 + 左右驱动轮 + 前后 caster + revolute 关节 + DiffDrive。

    两个曾把车"卡死 / 打滑 / 翻倒"的坑，几何上都已处理：
      · **必须留穿透**：模型 z=0.115，轮心相对车身 z=-0.07，半径 0.05 →
        轮底 = 0.115-0.07-0.05 = **-0.005 m**（5mm 压入地面）。
        早先 z=0.12 时轮底正好切于地面(0)，DART 得不到接触力 → 轮子空转、
        里程计照涨、车身不动。
      · **必须有第三/第四支点**：只有两个轮子时，沿前进方向无支撑，
        车体会绕 X 轴前栽（现象就是"车头朝地、两轮悬空"）。
        故在车身底面前后各加一个低摩擦小球 caster(见 chassis collision)，
        与两轮一起构成稳定四点支撑。
      · 轮子碰撞体用 **cylinder**（不是 sphere）：圆柱带侧向约束(mu2)，
        球体会横向乱滑，车走不直、循不了 A* 路径。
    车身碰撞盒比视觉盒小（0.18x0.13 vs 0.30x0.22），减少拐角蹭墙。
    """
    return f"""    <model name="patrol_robot" canonical_link="chassis">
      <pose>{sx:.4f} {sy:.4f} 0.115 0 0 0</pose>
      <link name="chassis">
        <inertial>
          <mass>1.0</mass>
          <inertia>
            <ixx>0.01</ixx><ixy>0</ixy><ixz>0</ixz>
            <iyy>0.01</iyy><iyz>0</iyz><izz>0.01</izz>
          </inertia>
        </inertial>
        <visual name='vis_robot_chassis'><geometry><box>
          <size>0.30 0.22 0.12</size></box></geometry>
          <material><ambient>0.90 0.15 0.15 1</ambient>
          <diffuse>0.90 0.15 0.15 1</diffuse>
          <specular>0.3 0.3 0.3 1</specular></material>
        </visual>
        <collision name='col'><geometry><box>
          <size>0.18 0.13 0.10</size></box></geometry></collision>
        <!-- 前后万向支撑球（caster）：差速车上只有两个轮子时，沿前进方向
             没有任何支撑点，车体会绕 X 轴翻倒（"车头栽地、轮子悬空"）。
             这里在车身底面前后各加一个小球做第三/第四支点，构成稳定四点支撑。
             给极低摩擦(mu=0.03)，只做支撑、不产生行进阻力；不设 visual，画面里看不见。 -->
        <collision name='caster_front'>
          <pose>0.10 0 -0.100 0 0 0</pose>
          <geometry><sphere><radius>0.02</radius></sphere></geometry>
          <surface><friction>
            <ode><mu>0.03</mu><mu2>0.03</mu2></ode>
            <dart><mu>0.03</mu></dart>
          </friction></surface>
        </collision>
        <collision name='caster_rear'>
          <pose>-0.10 0 -0.100 0 0 0</pose>
          <geometry><sphere><radius>0.02</radius></sphere></geometry>
          <surface><friction>
            <ode><mu>0.03</mu><mu2>0.03</mu2></ode>
            <dart><mu>0.03</mu></dart>
          </friction></surface>
        </collision>
      </link>
      <link name="left_wheel">
        <pose relative_to="chassis">0 0.10 -0.07 -1.5708 0 0</pose>
        <inertial>
          <mass>0.1</mass>
          <inertia>
            <ixx>0.001</ixx><ixy>0</ixy><ixz>0</ixz>
            <iyy>0.001</iyy><iyz>0</iyz><izz>0.001</izz>
          </inertia>
        </inertial>
        <visual name='vis'><geometry><cylinder>
          <radius>0.05</radius><length>0.03</length>
        </cylinder></geometry>
          <material><ambient>0.1 0.1 0.1 1</ambient>
          <diffuse>0.1 0.1 0.1 1</diffuse></material>
        </visual>
        <collision name='col'><geometry><cylinder>
          <radius>0.05</radius><length>0.03</length>
        </cylinder></geometry>
          <surface>
            <friction>
              <!-- mu = 滚动方向摩擦，mu2 = 侧向摩擦。
                   侧向必须大，否则球/短圆柱会横着滑，车走不直、无法循 A* 路径。 -->
              <ode><mu>1.2</mu><mu2>1.5</mu2></ode>
              <dart><mu>1.2</mu></dart>
            </friction>
            <bounce><restitution_coefficient>0</restitution_coefficient></bounce>
            <contact>
              <ode><min_depth>0.0005</min_depth><max_vel>0.1</max_vel></ode>
              <dart><collide_bitmask>0x01</collide_bitmask></dart>
            </contact>
          </surface>
        </collision>
      </link>
      <link name="right_wheel">
        <pose relative_to="chassis">0 -0.10 -0.07 -1.5708 0 0</pose>
        <inertial>
          <mass>0.1</mass>
          <inertia>
            <ixx>0.001</ixx><ixy>0</ixy><ixz>0</ixz>
            <iyy>0.001</iyy><iyz>0</iyz><izz>0.001</izz>
          </inertia>
        </inertial>
        <visual name='vis'><geometry><cylinder>
          <radius>0.05</radius><length>0.03</length>
        </cylinder></geometry>
          <material><ambient>0.1 0.1 0.1 1</ambient>
          <diffuse>0.1 0.1 0.1 1</diffuse></material>
        </visual>
        <collision name='col'><geometry><cylinder>
          <radius>0.05</radius><length>0.03</length>
        </cylinder></geometry>
          <surface>
            <friction>
              <!-- mu = 滚动方向摩擦，mu2 = 侧向摩擦。
                   侧向必须大，否则球/短圆柱会横着滑，车走不直、无法循 A* 路径。 -->
              <ode><mu>1.2</mu><mu2>1.5</mu2></ode>
              <dart><mu>1.2</mu></dart>
            </friction>
            <bounce><restitution_coefficient>0</restitution_coefficient></bounce>
            <contact>
              <ode><min_depth>0.0005</min_depth><max_vel>0.1</max_vel></ode>
              <dart><collide_bitmask>0x01</collide_bitmask></dart>
            </contact>
          </surface>
        </collision>
      </link>
      <joint name="left_wheel_joint" type="revolute">
        <parent>chassis</parent><child>left_wheel</child>
        <axis><xyz expressed_in='__model__'>0 1 0</xyz>
          <limit><lower>-1e9</lower><upper>1e9</upper><effort>50</effort><velocity>50</velocity></limit>
        </axis>
        <dynamics><damping>0.05</damping><friction>0.0</friction></dynamics>
      </joint>
      <joint name="right_wheel_joint" type="revolute">
        <parent>chassis</parent><child>right_wheel</child>
        <axis><xyz expressed_in='__model__'>0 1 0</xyz>
          <limit><lower>-1e9</lower><upper>1e9</upper><effort>50</effort><velocity>50</velocity></limit>
        </axis>
        <dynamics><damping>0.05</damping><friction>0.0</friction></dynamics>
      </joint>
      <plugin filename="gz-sim-diff-drive-system"
              name="gz::sim::systems::DiffDrive">
        <left_joint>left_wheel_joint</left_joint>
        <right_joint>right_wheel_joint</right_joint>
        <wheel_separation>0.20</wheel_separation>
        <wheel_radius>0.05</wheel_radius>
        <odom_publish_frequency>20</odom_publish_frequency>
        <topic>/cmd_vel</topic>
        <odom_topic>/odom</odom_topic>
        <frame_id>odom</frame_id>
        <child_frame_id>chassis</child_frame_id>
        <!-- 速度/加速度限值：必须显式写。只写轮距和轮半径时，部分版本
             会把 max_linear_acceleration 之类的默认值取成 0，
             结果就是"收到 /cmd_vel 但轮速被限成 0"，车纹丝不动。 -->
        <max_linear_acceleration>2.0</max_linear_acceleration>
        <min_linear_acceleration>-2.0</min_linear_acceleration>
        <max_angular_acceleration>4.0</max_angular_acceleration>
        <min_angular_acceleration>-4.0</min_angular_acceleration>
        <max_linear_velocity>1.0</max_linear_velocity>
        <min_linear_velocity>-1.0</min_linear_velocity>
        <max_angular_velocity>2.0</max_angular_velocity>
        <min_angular_velocity>-2.0</min_angular_velocity>
      </plugin>
      <!-- 位姿发布器：把本模型的真实世界位姿（物理引擎 ground truth）以固定
           频率发布到 gz 话题 /patrol_robot_pose。

           为什么必须挂这个插件：SceneBroadcaster 只发 /world/<world>/pose/info
           这种"全场景打包"话题，**不会**生成 /world/<world>/model/<名字>/pose。
           之前 bridge 里配的正是那个不存在的名字 → ROS 侧有发布者却永远 0 帧，
           导航节点因此永远拿不到真实位姿。

           为什么显式写 <topic>：官方默认话题名是按"作用域名 + /pose"拼的，
           不同小版本拼出来的前缀不完全一致（有的带 /model/ 有的不带）。
           直接给死一个话题名，就不用再猜。 -->
      <plugin filename="gz-sim-pose-publisher-system"
              name="gz::sim::systems::PosePublisher">
        <topic>/patrol_robot_pose</topic>
        <publish_link_pose>false</publish_link_pose>
        <publish_visual_pose>false</publish_visual_pose>
        <publish_collision_pose>false</publish_collision_pose>
        <publish_sensor_pose>false</publish_sensor_pose>
        <publish_model_pose>true</publish_model_pose>
        <use_pose_vector_msg>false</use_pose_vector_msg>
        <update_frequency>50</update_frequency>
      </plugin>
    </model>"""


def generate(map_path: Path, out_path: Path) -> None:
    data = json.loads(map_path.read_text(encoding="utf-8"))
    grid = [str(r) for r in data["grid"]]
    cell = float(data.get("cell_size", 0.5))
    markers = data.get("markers", {})
    cols = int(data.get("cols", len(grid[0]) if grid else 0))
    rows = int(data.get("rows", len(grid)))
    wall_h = 1.2  # 墙高（米），俯视时能看到房间内部

    if "起点" not in markers:
        raise ValueError("map.json 缺少『起点』标记，无法确定小车初始位置")
    sx = (int(markers["起点"][0]) + 0.5) * cell
    sy = (int(markers["起点"][1]) + 0.5) * cell

    wall_links = build_wall_links(grid, cell, wall_h)
    marker_links, legend = build_marker_links(markers, cell)
    robot = build_robot(sx, sy)

    cx, cy = cols * cell / 2.0, rows * cell / 2.0
    cam_eye_z = max(cols, rows) * cell * 0.9

    out = []
    out.append('<?xml version="1.0" ?>')
    out.append('<sdf version="1.10">')
    out.append('  <world name="house_patrol">')
    out.append("    <!-- 物理与必备系统插件（Gazebo Harmonic） -->")
    # 物理步长：1ms 对软件渲染太奢侈（每步都要算碰撞+同步渲染），
    # 实测会导致 RTF 极低、小车看起来"走得特别慢"。4ms 对 0.35m/s 的小车
    # 每步仅位移 1.4mm，精度完全够，速度可提升约 4 倍。
    phys_dt = float(os.environ.get("PATROL_PHYS_DT", "0.004"))
    out.append("    <physics name='patrol_px' type='dart' default='true'>")
    out.append(f"      <max_step_size>{phys_dt}</max_step_size>")
    # 注意：不要再写 <real_time_factor>——它不是 SDF 的 physics 元素，
    # gz sdf -k 会报 "Element <real_time_factor> not defined"。
    # 实时因子由 GUI 的 WorldStats 显示，命令行用 gz sim -z 控制。
    out.append("    </physics>")
    out.append('    <plugin filename="gz-sim-physics-system" name="gz::sim::systems::Physics"/>')
    out.append('    <plugin filename="gz-sim-user-commands-system" name="gz::sim::systems::UserCommands"/>')
    out.append('    <plugin filename="gz-sim-scene-broadcaster-system" name="gz::sim::systems::SceneBroadcaster"/>')
    # ---------- 光照（决定画面是"灰蒙蒙"还是"有明暗"） ----------
    # 之前为了绕开 CreateLight 崩溃，把方向光整个删了，只留 ambient 0.75。
    # 后果：场景没有任何直射光，所有面亮度 = ambient(0.75) × 材质色，
    #       墙面(0.82) 算出来约 0.61 —— 这就是用户看到的"蒙上一层灰色"，
    #       地板贴图也被这层 0.75 灰压掉对比度，房间名发灰。
    # 真正的修法不是删光，而是把方向光写【规范】：
    #   ① cast_shadows 必须是【子元素】，写成 light 的属性会解析异常；
    #   ② <direction> 必须存在且非空 —— 上次崩在 CreateLight 里的
    #      basic_string/_M_construct null，就是这项缺失导致方向字符串为空。
    #   ③ 阴影保持关闭：软件渲染(llvmpipe)下 shadow map 是崩溃/黑屏高危项。
    # 想退回"无光纯 ambient"的旧观感：PATROL_NO_SUN=1 重新生成。
    ambient = "0.35 0.35 0.35 1" if os.environ.get("PATROL_NO_SUN") != "1" else "0.75 0.75 0.75 1"
    out.append("    <scene>")
    out.append(f"      <ambient>{ambient}</ambient>")
    out.append("      <background>0.70 0.78 0.86 1</background>")
    out.append("    </scene>")
    if os.environ.get("PATROL_NO_SUN") != "1":
        out.append("    <light type='directional' name='sun'>")
        out.append("      <cast_shadows>false</cast_shadows>")
        out.append("      <pose>0 0 20 0 0 0</pose>")
        out.append("      <diffuse>0.95 0.95 0.92 1</diffuse>")
        out.append("      <specular>0.15 0.15 0.15 1</specular>")
        out.append("      <direction>-0.35 0.25 -0.90</direction>")
        out.append("    </light>")
        # 补一盏很弱的补光，从反方向照，避免背面全黑（无阴影时也好看）
        out.append("    <light type='directional' name='fill'>")
        out.append("      <cast_shadows>false</cast_shadows>")
        out.append("      <pose>0 0 20 0 0 0</pose>")
        out.append("      <diffuse>0.35 0.36 0.40 1</diffuse>")
        out.append("      <specular>0 0 0 1</specular>")
        out.append("      <direction>0.45 -0.35 -0.80</direction>")
        out.append("    </light>")
    out.append("    <model name='ground'>")
    out.append("      <static>true</static>")
    out.append("      <link name='link'>")
    out.append("        <collision name='col'><geometry><plane>")
    out.append("          <normal>0 0 1</normal><size>100 100</size>")
    out.append("        </plane></geometry>")
    # 地面摩擦必须显式给：DART 下 surface 缺省时轮子容易打滑。
    out.append("          <surface><friction>")
    out.append("            <ode><mu>1.5</mu><mu2>1.5</mu2></ode>")
    out.append("            <dart><mu>1.5</mu></dart>")
    out.append("          </friction></surface>")
    out.append("        </collision>")
    out.append("        <visual name='vis'><geometry><plane>")
    out.append("          <normal>0 0 1</normal><size>100 100</size>")
    out.append("        </plane></geometry>")
    out.append("          <material><ambient>0.88 0.88 0.88 1</ambient>")
    out.append("          <diffuse>0.88 0.88 0.88 1</diffuse></material>")
    out.append("        </visual>")
    out.append("      </link>")
    out.append("    </model>")
    # 房子中心瞄准锚点：静态小圆柱，专供 /gui/move_to/model 服务对准。
    # 放在地面以下 5cm —— 只为让服务有个"朝房子中心看"的目标，不需要被看见
    # （否则地板正中间会出现一个暗色小圆点）。
    out.append("    <model name='house_center'>")
    out.append("      <static>true</static>")
    out.append(f"      <pose>{cx:.4f} {cy:.4f} -0.05 0 0 0</pose>")
    out.append("      <link name='link'>")
    out.append("        <visual name='vis_house_center'><geometry><cylinder>")
    out.append("          <radius>0.12</radius><length>0.01</length>")
    out.append("        </cylinder></geometry>")
    out.append("          <material><ambient>0.20 0.20 0.20 1</ambient>")
    out.append("          <diffuse>0.20 0.20 0.20 1</diffuse></material>")
    out.append("        </visual>")
    out.append("      </link>")
    out.append("    </model>")
    out.append(f"    <!-- 墙体：{cols} 列 x {rows} 行，共 {len(wall_links)} 段合并墙 -->")
    out.append("    <model name='walls'>")
    out.append("      <static>true</static>")
    out.extend(wall_links)
    out.append("    </model>")
    out.append(f"    <!-- 房间地标：{len(marker_links)} 个 -->")
    out.append("    <model name='room_markers'>")
    out.append("      <static>true</static>")
    out.extend(marker_links)
    out.append("    </model>")
    # 房间中文名：一张带贴图的地板网格（OBJ + MTL + PNG），铺在地板上方 5mm。
    # 为什么不用 <material><script>：gz-sim 8 对 OGRE 材质脚本支持不稳，
    # <script><uri> 指目录会被静默忽略，整块 plane 退化成默认材质糊住地板
    # （前两版"看不到房间名"的真正原因）。贴图走 OBJ 的 map_Kd，加载路径可靠。
    labels_obj = out_path.parent / "labels" / "floor_labels.obj"
    if labels_obj.is_file() and os.environ.get("PATROL_NO_LABELS") != "1":
        out.append("    <!-- 房间中文名地板贴图（俯视可见） -->")
        out.append("    <model name='room_labels'>")
        out.append("      <static>true</static>")
        out.append("      <pose>0 0 0.005 0 0 0</pose>")
        out.append("      <link name='label_link'>")
        out.append("        <visual name='labels_vis'>")
        out.append("          <geometry><mesh>")
        out.append("            <uri>file://labels/floor_labels.obj</uri>")
        out.append("          </mesh></geometry>")
        # 注意：这里【故意不写 <material>】。网格自带 MTL（map_Kd 指向 PNG），
        # 一旦在 SDF 里覆盖材质，贴图会被纯色顶掉，字又看不见了。
        out.append("        </visual>")
        out.append("      </link>")
        out.append("    </model>")
    out.append("    <!-- 巡检小车（差速轮 + DiffDrive） -->")
    out.append(robot)
    # GUI / 视角：【刻意不写 <gui> 块】，完全交给 Gazebo 官方默认 gui.config。
    #   曾经这里自定义了 MinimalScene + GzSceneManager + WorldControl +
    #   WorldStats + EntityTree + ViewAngle 一整块，结果是：界面泛橙、
    #   鼠标拖不动、滚轮缩放失效。换成 ogre2 也无效 —— 说明根因是这套
    #   自定义 GUI 配置本身，不是渲染引擎。
    #   现在全部删掉，回到官方默认：默认 3D View、默认交互、默认主题，
    #   也就是用户要的"默认的那种视角"。
    #   开局视角 = 官方默认（斜俯视）。需要俯视全貌：菜单 View → Top；
    #   需要跟随小车：左侧 Entity Tree 里右键 patrol_robot → Follow。
    out.append("  </world>")
    out.append("</sdf>")

    out_path.write_text("\n".join(out) + "\n", encoding="utf-8")

    print(f"[OK] 场景已生成: {out_path}")
    print(f"     地图尺寸: {cols} x {rows} 格, 每格 {cell} m -> {cols * cell:.1f} x {rows * cell:.1f} m")
    print(f"     墙体: {len(wall_links)} 段合并墙")
    print(f"     起点: ({sx:.2f}, {sy:.2f}) m")
    print("     房间配色对照（俯视时按颜色辨认）:")
    for name, rgb in legend:
        r, g, b = (int(v * 255) for v in rgb)
        print(f"       {name:<8} RGB({r:3d},{g:3d},{b:3d})")


def main() -> None:
    here = Path(__file__).resolve().parent
    map_path = Path(sys.argv[1]) if len(sys.argv) > 1 else here.parent / "map.json"
    out_path = Path(sys.argv[2]) if len(sys.argv) > 2 else here / "house.sdf"
    if not map_path.is_file():
        print(f"[错误] 找不到地图文件: {map_path}", file=sys.stderr)
        sys.exit(1)
    generate(map_path, out_path)


if __name__ == "__main__":
    main()
