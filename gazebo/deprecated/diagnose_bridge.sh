#!/bin/bash
# 诊断 ros_gz_bridge 链路：Gazebo /odom -> bridge -> ROS2 /odom
# 用法：在 gazebo 目录下执行  bash diagnose_bridge.sh
# 注意：执行时请保持 Gazebo 窗口打开且处于播放状态

source /opt/ros/jazzy/setup.bash

echo "=========================================="
echo " 1. 环境变量（Gazebo / ROS 通信域）"
echo "=========================================="
echo "GZ_PARTITION = '${GZ_PARTITION:-<未设置>}'"
echo "GZ_SIM_PARTITION = '${GZ_SIM_PARTITION:-<未设置>}'"
echo "ROS_DOMAIN_ID = '${ROS_DOMAIN_ID:-<未设置，默认0>}'"

echo ""
echo "=========================================="
echo " 2. Gazebo 话题列表（gz topic -l）"
echo "=========================================="
gz topic -l 2>&1 | grep -E 'odom|cmd_vel' || echo "(gazebo 侧无 odom/cmd_vel)"

echo ""
echo "=========================================="
echo " 3. Gazebo /odom 的实际消息类型"
echo "=========================================="
gz topic -i -t /odom 2>&1 | head -20

echo ""
echo "=========================================="
echo " 4. 直接读 Gazebo 的 /odom（5秒，应看到 x y 坐标）"
echo "=========================================="
timeout 5 gz topic -e -t /odom 2>&1 | head -30 || echo "(5秒内 gazebo 未发布 odom 数据)"

echo ""
echo "=========================================="
echo " 5. bridge 进程是否存活"
echo "=========================================="
ps -ef | grep -i parameter_bridge | grep -v grep || echo "(无 bridge 进程在运行)"

echo ""
echo "=========================================="
echo " 6. ROS2 话题列表（ros2 topic list）"
echo "=========================================="
ros2 topic list 2>&1 | grep -E 'odom|cmd_vel' || echo "(ROS2 侧无 odom/cmd_vel)"

echo ""
echo "=========================================="
echo " 7. 直接读 ROS2 的 /odom（5秒，应看到 x y 坐标）"
echo "=========================================="
timeout 5 ros2 topic echo /odom --once 2>&1 | head -30 || echo "(5秒内 ROS2 未收到 odom 数据)"

echo ""
echo "=========================================="
echo " 诊断结束。请把以上全部输出发给 WorkBuddy。"
echo "=========================================="
