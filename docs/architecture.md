# 架构与数据流

## 一句话链路

```
中文指令  →  [1] 解析  →  目标点列表
                              ↓
户型图    →  [2] 地图  →  栅格 map.json  →  [3] 全局规划 A*  →  路径点
                                                                    ↓
                              [4] 局部控制 Pure Pursuit（20 Hz）  →  /cmd_vel
                                                                    ↓
                              [5] Gazebo DiffDrive + DART 物理  →  车真的动了
                                                                    ↑
                                              /odom、/robot_pose  ──┘  回读位姿
```

## 五个组件各干什么

> **注意：这里没有「ROS 2 组件」。** ROS 2 不是一层，而是贯穿全程的通信总线——上表第 1~4 项都是 Python 代码，它们通过 ROS 2 的话题互相说话；ROS 2 本身不做任何决策。很多架构图把 ROS 2 画成「大脑」，那是不对的，大脑是 `patrol_nav.py`。

| # | 组件 | 代码 | 输入 → 输出 | 一句话职责 |
|---|---|---|---|---|
| 1 | 指令解析 | `patrol.py` / `patrol_nav.py` | 中文句子 → `["卫生间","厨房","阳台"]` | 把「先去A再去B」拆成有序任务；有 API Key 走 LLM，没有则用关键词规则 |
| 2 | 地图 | `grid_map.py` + `map.json` | 户型图 → 栅格（墙 / 空地 / 房间标记） | 世界坐标 ↔ 格子坐标换算；答案只有「能走 / 不能走」 |
| 3 | 全局规划 | `grid_map.astar()` | 起点格 + 终点格 → 格子路径 | 在栅格里找最短可行路径，绕开墙 |
| 4 | 局部控制 | `navigation.py` / `NavCore` | 当前位姿 + 前方路径点 → (v, w) | Pure Pursuit：盯住前方 1 个路点，算「该多快、该转多少」，20 Hz 修正 |
| 5 | 执行 / 物理 | Gazebo `DiffDrive` + DART | (v, w) → 轮速 → 真实位移 | 插件把整车速度分解成左右轮转速，物理引擎算出真实位置 |

## 话题与文件（ROS 2 侧）

| 名字 | 方向 | 类型 | 谁发 | 谁收 |
|---|---|---|---|---|
| `/cmd_vel` | ROS → Gazebo | `geometry_msgs/Twist` | 导航节点 | DiffDrive 插件 |
| `/odom` | Gazebo → ROS | `nav_msgs/Odometry` | DiffDrive | 导航节点（兜底定位） |
| `/robot_pose` | Gazebo → ROS | `geometry_msgs/PoseStamped` | PosePublisher 插件 | 导航节点（首选定位） |
| `/clock` | Gazebo → ROS | `rosgraph_msgs/Clock` | Gazebo | 全网（仿真时间） |
| `map.json` | 文件 | 栅格 + 房间标记 | `auto_map.py` | 规划器 / 场景生成器 |
| `house.sdf` | 文件 | 3D 世界描述 | `gen_gazebo_world.py` | Gazebo |

四组话题的映射写在 `gazebo/bridge.yaml`，由 `ros_gz_bridge` 负责翻译。

## 为什么「没有 VLN 模型」也能跑

VLN（Vision-and-Language Navigation）解决的是：**只给一张从没见过的照片/视频，让模型自己判断往哪走**。

这个 Demo 里，「往哪走」由**地图 + A\*** 回答，属于经典机器人导航；语言只负责**选目标**（「去厨房」= 地图上标着厨房的那个格子）。两者分工明确，所以不需要任何视觉语言模型。

代价是：地图得先有（本 Demo 从户型图自动生成）。换成完全未知的场地、或要理解「绕过那盆花」这种视觉指令，才需要 VLN / VLA 这类模型。

## 与端到端 VLA 的边界

| | 本 Demo（分层） | 端到端 VLA |
|---|---|---|
| 语言的作用 | 选目标点 | 直接输出动作 |
| 可解释性 | 高（每一步可打印） | 低 |
| 需要训练 | 不需要 | 需要大量数据 |
| 出错定位 | 一眼看出是哪一层 | 难 |

分层不是「落后」，而是工程上更容易调试和上真机；后续加 VLM 时，把它当作「第 1 层的外挂」即可——VLM 负责理解场景，路径仍交给 A\* 与控制器。
