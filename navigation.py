"""导航控制器：A* 全局规划 + 纯跟踪（Pure Pursuit）局部控制。

这是仿真与真机共用的核心逻辑，只通过 RobotBase 接口驱动机器人。
"""

from __future__ import annotations

import math

from robot_base import RobotBase
from grid_map import astar

# 真机调参入口：速度上限与跟踪增益
MAX_V = 0.35          # m/s
MAX_W = 1.2           # rad/s
KV = 1.2              # 线速度增益
KW = 1.8              # 角速度增益
ARRIVE_TOL = 0.10     # 到达判定距离（米）
DT = 0.05             # 控制周期（秒）→ 20Hz
MAX_STEPS = 4000      # 单次导航最大步数，防止死循环


def _normalize_angle(a: float) -> float:
    return math.atan2(math.sin(a), math.cos(a))


def drive_to(
    robot: RobotBase,
    target: tuple[float, float],
    render_cb=None,
) -> tuple[bool, int, float]:
    """导航到目标点。返回 (是否到达, 步数, 耗时秒)。

    控制闭环：读取位姿 → 计算航向误差 → 下发 (v, w) → step(dt) → 重复。
    真机上 step() 内部会 spin_once 更新 /odom，逻辑与仿真完全一致。
    """
    start = (robot.get_pose().x, robot.get_pose().y)
    waypoints = astar(start, target)
    if waypoints is None:
        return False, 0, 0.0

    steps = 0
    for wp in waypoints:
        for _ in range(MAX_STEPS):
            pose = robot.get_pose()
            dx, dy = wp[0] - pose.x, wp[1] - pose.y
            dist = math.hypot(dx, dy)
            if dist < ARRIVE_TOL:
                break
            desired_yaw = math.atan2(dy, dx)
            err = _normalize_angle(desired_yaw - pose.yaw)
            v = min(MAX_V, KV * dist)
            if abs(err) > 1.0:
                v *= 0.3  # 大角度先转向
            w = max(-MAX_W, min(MAX_W, KW * err))
            robot.set_velocity(v, w)
            robot.step(DT)
            steps += 1
            if render_cb:
                render_cb(target)
        else:
            robot.set_velocity(0.0, 0.0)
            return False, steps, steps * DT

    robot.set_velocity(0.0, 0.0)
    return True, steps, steps * DT
