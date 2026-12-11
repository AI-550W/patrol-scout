"""ROS 2 真机后端：订阅 /odom，发布 /cmd_vel。

在真机（Ubuntu + ROS 2 Humble/Jazzy）上运行。
本文件不依赖仿真环境，且实现与 SimRobot 完全相同的 RobotBase 接口，
因此 patrol.py 与 navigation.py 无需任何修改即可在真机运行。

前置条件（真机上）：
  1. 底盘节点已启动，订阅 /cmd_vel (geometry_msgs/Twist)
  2. 定位已就绪：IMU+轮速里程计融合 或 SLAM/AMCL，发布 /odom (nav_msgs/Odometry)
  3. 地图与 grid_map.py 中的 GRID 对齐（见 README）
"""

from __future__ import annotations

import math

from robot_base import Pose, RobotBase


class Ros2Robot(RobotBase):
    def __init__(
        self,
        odom_topic: str = "/odom",
        cmd_vel_topic: str = "/cmd_vel",
        node_name: str = "indoor_patrol",
    ):
        import rclpy
        from geometry_msgs.msg import Twist
        from nav_msgs.msg import Odometry

        self._rclpy = rclpy
        rclpy.init()
        self._node = rclpy.create_node(node_name)
        self._Twist = Twist
        self._pose = Pose()

        self._publisher = self._node.create_publisher(Twist, cmd_vel_topic, 10)
        self._node.create_subscription(Odometry, odom_topic, self._on_odom, 10)
        self._node.get_logger().info(f"ROS2 后端就绪：{odom_topic} -> {cmd_vel_topic}")

    def _on_odom(self, msg) -> None:
        position = msg.pose.pose.position
        q = msg.pose.pose.orientation
        # 四元数 -> yaw（忽略横滚俯仰，地面机器人足够）
        yaw = math.atan2(
            2.0 * (q.w * q.z + q.x * q.y),
            1.0 - 2.0 * (q.y * q.y + q.z * q.z),
        )
        self._pose = Pose(position.x, position.y, yaw)

    def get_pose(self) -> Pose:
        return self._pose

    def set_velocity(self, v: float, w: float) -> None:
        msg = self._Twist()
        msg.linear.x = float(v)
        msg.angular.z = float(w)
        self._publisher.publish(msg)

    def step(self, dt: float) -> None:
        """处理回调并等待一个控制周期，使 /odom 更新。"""
        self._rclpy.spin_once(self._node, timeout_sec=dt)

    def get_sensor_status(self, target: str) -> str | None:
        """预留：在此接入真实传感器（温度、门磁、摄像头识别结果）。"""
        return None

    def close(self) -> None:
        self.set_velocity(0.0, 0.0)
        self._node.destroy_node()
        self._rclpy.shutdown()
