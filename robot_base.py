"""机器人抽象接口。

仿真后端与 ROS 2 真机后端都实现这个接口，
因此上层的巡检与导航代码不需要任何修改即可换到真机。
"""

from __future__ import annotations

from abc import ABC, abstractmethod
from dataclasses import dataclass
from typing import Optional


@dataclass
class Pose:
    """机器人位姿，单位：米 / 弧度。与 ROS 的 nav_msgs/Odometry 对齐。"""

    x: float = 0.0
    y: float = 0.0
    yaw: float = 0.0


class RobotBase(ABC):
    """真机与仿真共用的最小契约。"""

    @abstractmethod
    def get_pose(self) -> Pose:
        """读取当前位姿（来自真机 /odom 或仿真状态）。"""

    @abstractmethod
    def set_velocity(self, v: float, w: float) -> None:
        """下发线速度 v (m/s) 与角速度 w (rad/s)。真机对应 /cmd_vel。"""

    @abstractmethod
    def step(self, dt: float) -> None:
        """推进一个控制周期：真机 spin_once，仿真积分运动学。"""

    @abstractmethod
    def close(self) -> None:
        """停车并释放资源。"""

    def get_sensor_status(self, target: str) -> Optional[str]:
        """巡检点状态。

        仿真后端返回模拟值；真机后端可覆盖此方法接入真实传感器读数。
        返回 None 表示未接入传感器，巡检流程会记为「已到达，待人工确认」。
        """
        return None
