#!/usr/bin/env python3
"""Gazebo + ROS 2 自然语言巡检导航节点（第 7 步）。

数据链路：
    自然语言指令 → 房间名解析 → A* 全局规划 → Pure Pursuit 局部控制
    → 发布 /cmd_vel (ROS) → ros_gz_bridge → Gazebo 小车
    → Gazebo 位姿 → 桥接回 ROS → 读取位姿闭环

设计要点：
    1) 核心算法（解析/寻路/控制）与 ROS 接口分离，可在无 rclpy 的环境做逻辑验证；
    2) 定位分两级：首选 /robot_pose（PosePublisher 发的物理真值，世界坐标即地图坐标）；
       拿不到时退回 /odom（DiffDrive 里程计，首帧自动标定到世界坐标）。
       注意"话题有发布者"≠"有数据"：bridge 先建发布者再等 gz 数据，
       gz 话题名写错时照样显示 Publisher count: 1，但永远 0 帧。
    3) 每个目标的到达判定用与控制周期无关的"距离阈值"，且必须闭环定位，
       避免"用推算位置误报已到达"。

用法（Ubuntu）：
    source /opt/ros/jazzy/setup.bash
    python3 patrol_nav.py --map ../map.json "先去客厅，再去厨房，最后回起点"
"""

from __future__ import annotations

import argparse
import heapq
import json
import math
import os
import sys
import time
from pathlib import Path

# ---- 与 run_nav.sh 的"视角信号"通道 ----
# 本脚本不直接操作 GUI；它只在关键节点往 FLAG_DIR 里 touch 一个空文件：
#   moving  -> 小车第一次真正开始前进（run_nav.sh 据此切到跟随视角）
#   done    -> 巡检全部结束（run_nav.sh 据此切回俯视全貌）
FLAG_DIR = Path(os.environ.get("PATROL_FLAG_DIR", "/tmp/patrol_flags"))


def flag(name: str) -> None:
    try:
        FLAG_DIR.mkdir(parents=True, exist_ok=True)
        (FLAG_DIR / name).touch()
    except OSError:
        pass


# ---------------- 控制参数（与 navigation.py 保持一致） ----------------
MAX_V = 0.35        # m/s
MAX_W = 1.2         # rad/s
KV = 1.2
KW = 1.8
ARRIVE_TOL = 0.12   # 到达判定（米）
DT = 0.05           # 控制周期 20Hz
MAX_STEPS = 8000    # 单段最大步数（4000 在 RTF 偏低时不够，会半路停住）

# ---- 卡住检测与脱困（撞墙 bug 修复） ----
STUCK_WINDOW = 16       # 连续多少步"有速度指令但几乎没位移"判定撞墙（16*0.05=0.8s）
STUCK_MOVE_EPS = 0.02   # 窗口内累计位移低于此值视为卡住（米）
ESCAPE_BACK_STEPS = 12  # 脱困倒车步数（0.6s）
ESCAPE_TURN_STEPS = 16  # 脱困转向步数（0.8s）
MAX_ESCAPE = 5          # 同一段内最多脱困次数，超过即判定"不是撞墙"并放弃
POSE_TIMEOUT = 3.0      # 真实位姿超过此秒数未更新则视为"暂时没有闭环"
                        # 原值 1.0 太短：Gazebo 的 pose 话题在慢速/静止时发布稀疏，
                        # 1 秒就判失效会让控制律在"真值"和"推算"之间来回切换，
                        # 导致转向量算错、车斜着走偏。
BLIND_LIMIT = 5.0       # 开始移动后连续多少秒拿不到真实位姿就主动停车
                        # （桥没通 / 话题名错时，盲走必然越走越偏，不如立刻停）

# 房间别名表：把口语说法映射到地图里的房间名
ALIASES = {
    "起点": ["起点", "原点", "出发", "回去", "返回", "回家", "回起点", "初始值"],
    "阳台": ["阳台", "晾衣", "晾台"],
    "厨房": ["厨房", "做饭", "灶台"],
    "卧室": ["卧室", "主卧", "睡觉", "卧室1"],
    "卫生间": ["卫生间", "厕所", "洗手间", "浴室", "卫生间1"],
    "卫生间2": ["卫生间2", "次卫", "客卫", "第二个卫生间"],
    "客厅": ["客厅", "起居室", "大厅", "客厅区"],
    "卧室2": ["卧室2", "次卧", "第二间卧室", "客房"],
    "卧室3": ["卧室3", "第三间卧室", "书房"],
}


def _norm_angle(a: float) -> float:
    return math.atan2(math.sin(a), math.cos(a))


# ---------------- 核心算法：地图 / 解析 / 寻路 / 控制 ----------------
class NavCore:
    def __init__(self, map_path: str | Path):
        data = json.loads(Path(map_path).read_text(encoding="utf-8"))
        self.cell = float(data.get("cell_size", 0.5))
        self.grid = [str(r) for r in data["grid"]]
        self.h = len(self.grid)
        self.w = len(self.grid[0])
        self.markers: dict[str, list[int]] = data.get("markers", {})
        # 按地图中实际存在的房间名过滤别名表，避免解析出不存在的目标
        self.aliases = {
            room: [a for a in ALIASES.get(room, [room]) ]
            for room in self.markers
        }
        for room in self.markers:
            if room not in self.aliases:
                self.aliases[room] = [room]

    # --- 坐标换算 ---
    def to_world(self, cell_xy: tuple[int, int]) -> tuple[float, float]:
        return ((cell_xy[0] + 0.5) * self.cell, (cell_xy[1] + 0.5) * self.cell)

    def to_cell(self, world: tuple[float, float]) -> tuple[int, int]:
        return (int(world[0] / self.cell), int(world[1] / self.cell))

    def is_free(self, x: int, y: int) -> bool:
        return 0 <= x < self.w and 0 <= y < self.h and self.grid[y][x] != "#"

    def room_position(self, name: str) -> tuple[float, float] | None:
        if name not in self.markers:
            return None
        return self.to_world((int(self.markers[name][0]), int(self.markers[name][1])))

    # --- 自然语言解析：按每个房间别名的最早出现位置排序 ---
    def parse(self, text: str) -> list[str]:
        found: list[tuple[int, str]] = []
        for room, names in self.aliases.items():
            best = -1
            for alias in names:
                idx = text.find(alias)
                if idx >= 0 and (best < 0 or idx < best):
                    best = idx
            if best >= 0:
                found.append((best, room))
        found.sort(key=lambda t: t[0])

        # 返回检测：出现返回类词，但结果里没有起点 -> 末尾追加
        return_words = ["回起点", "返回", "回去", "回家", "回到起点", "原点"]
        wants_return = any(w in text for w in return_words)
        tasks = [room for _, room in found]
        if wants_return and "起点" not in tasks:
            tasks.append("起点")
        if not tasks:
            tasks = ["起点"]
        return tasks

    # --- A* 寻路（世界坐标输入/输出） ---
    def astar(self, start: tuple[float, float], goal: tuple[float, float]):
        s, g = self.to_cell(start), self.to_cell(goal)
        if not self.is_free(*s) or not self.is_free(*g):
            return None
        if s == g:
            return [goal]
        frontier = [(0, s)]
        dist = {s: 0.0}
        prev: dict[tuple[int, int], tuple[int, int]] = {}
        while frontier:
            _, cur = heapq.heappop(frontier)
            if cur == g:
                break
            for dx, dy in ((1, 0), (-1, 0), (0, 1), (0, -1)):
                nxt = (cur[0] + dx, cur[1] + dy)
                if not self.is_free(*nxt):
                    continue
                turn = 0.15 if (nxt in prev and prev[nxt] != cur) else 0.0
                nd = dist[cur] + 1 + turn
                if nd < dist.get(nxt, float("inf")):
                    dist[nxt] = nd
                    prev[nxt] = cur
                    h = abs(nxt[0] - g[0]) + abs(nxt[1] - g[1])
                    heapq.heappush(frontier, (nd + h, nxt))
        if g not in dist:
            return None
        cells = []
        node = g
        while node != s:
            cells.append(node)
            node = prev[node]
        cells.reverse()
        return [self.to_world(c) for c in cells]

    # --- Pure Pursuit：给当前位姿和目标路点，返回 (v, w) ---
    def control(self, pose: tuple[float, float, float], wp: tuple[float, float]):
        dx, dy = wp[0] - pose[0], wp[1] - pose[1]
        dist = math.hypot(dx, dy)
        if dist < ARRIVE_TOL:
            return 0.0, 0.0, True
        desired = math.atan2(dy, dx)
        err = _norm_angle(desired - pose[2])
        v = min(MAX_V, KV * dist)
        if abs(err) > 1.0:
            # 大角度偏差先原地转向：贴着地图边缘掉头时若边转边走会冲出房子
            v = 0.0
        w = max(-MAX_W, min(MAX_W, KW * err))
        return v, w, False


# ---------------- ROS 2 节点 ----------------
def run_ros(map_path: str, instruction: str) -> None:
    import rclpy
    from geometry_msgs.msg import Twist, PoseStamped
    from nav_msgs.msg import Odometry

    core = NavCore(map_path)
    tasks = core.parse(instruction)

    rclpy.init()
    node = rclpy.create_node("patrol_nav")
    pub = node.create_publisher(Twist, "/cmd_vel", 10)

    # 起点：小车出生位姿由 house.sdf 的 <pose> 确定 = 地图起点，朝向 0。
    home = core.room_position("起点") or (4.25, 12.25)

    # ---- 位姿锚点：让"第二次、第三次跑任务"也能正确定位 ----
    # 出生点只在第一次任务成立。之后再跑任务，小车停在上一次的终点，
    # 而 /odom 兜底定位原本靠"首帧是否落在出生点附近"来猜原点，
    # 车一旦不在出生点，这个猜法就失效，会把当前位置算成出生点。
    # 因此每 2 秒把可信真值落盘一份，作为下一次 /odom 标定的锚点。
    ANCHOR_PATH = Path(os.environ.get("PATROL_ANCHOR", "/tmp/patrol_last_pose.json"))

    def read_anchor():
        """读上一次落盘的可信位置；没有或损坏则返回 None。"""
        try:
            _d = json.loads(ANCHOR_PATH.read_text(encoding="utf-8"))
            return (float(_d["x"]), float(_d["y"]))
        except Exception:  # noqa: BLE001
            return None

    # 定位策略（这是"每次路线都不准"的根）：
    #   1) 唯一可信来源 = /robot_pose（Gazebo 物理引擎的真值，SceneBroadcaster 发布，
    #      世界坐标与地图坐标同一原点，无需变换）。
    #   2) 航位推算只是"短暂兜底"，绝不能当主定位：它按 wall time 积分，
    #      而 bridge 没桥 /clock，wall 时间与仿真时间能差 3 倍以上 →
    #      该转 90° 实际只转 27° → 车斜着冲出路径，还误以为已到目标。
    #      所以：拿不到真值就停车（见 BLIND_LIMIT），而不是继续盲走。
    #   3) 真实位姿同时是"撞墙检测"的前提：发了速度却不动 → 撞墙 → 脱困。
    state = {
        "x": home[0], "y": home[1], "yaw": 0.0,
        "pose_t": 0.0,     # 最近一次收到可信定位（真值或里程计）的墙上时间
        "have_pose": False,
        "pose_count": 0,   # 累计收到的 /robot_pose 帧数（用于实测频率）
        "loc_count": 0,    # 累计收到的定位帧数（pose + odom，用于实测频率）
        "src": "none",     # 当前定位来源：pose / odom / none
        "odom_off": None,  # /odom 到世界坐标的偏移（首帧自动标定）
        "anchor_t": 0.0,   # 上次落盘锚点的时间（限流用）
    }

    def on_pose(msg: PoseStamped) -> None:
        p = msg.pose.position
        q = msg.pose.orientation
        yaw = math.atan2(2.0 * (q.w * q.z + q.x * q.y),
                         1.0 - 2.0 * (q.y * q.y + q.z * q.z))
        state["x"], state["y"], state["yaw"] = p.x, p.y, yaw
        state["pose_t"] = time.time()
        state["have_pose"] = True
        state["pose_count"] += 1
        state["loc_count"] += 1
        if state["src"] != "pose":
            state["src"] = "pose"
        # 每 2 秒把可信真值落盘，供下一次任务的 /odom 兜底定位做锚点
        if time.time() - state["anchor_t"] > 2.0:
            state["anchor_t"] = time.time()
            try:
                ANCHOR_PATH.write_text(
                    json.dumps({"x": round(state["x"], 3), "y": round(state["y"], 3),
                                "yaw": round(state["yaw"], 4)}),
                    encoding="utf-8")
            except Exception:  # noqa: BLE001
                pass

    node.create_subscription(PoseStamped, "/robot_pose", on_pose, 10)

    # ---- 兜底定位：/odom（DiffDrive 里程计）----
    # 为什么需要它：/robot_pose 走的是 PosePublisher 插件的单模型话题，
    # 一旦那个插件因版本/参数没生效，导航会直接"没有位姿"而中止。
    # /odom 是 DiffDrive 必然发布的，用它托底至少能让小车跑完任务。
    #
    # 关键点：不同版本 /odom 的原点不一样（有的是世界原点，有的从模型出生位姿起算）。
    # 所以在**首帧**做一次自动标定：
    #   · 若首帧就落在出生点附近（<0.8m）→ 判定为世界坐标，偏移 (0,0)
    #   · 否则判定为相对里程 → 偏移 = 出生点 − 首帧
    # 这样两种版本都能对齐到地图坐标。
    def on_odom(msg: Odometry) -> None:
        if state["src"] == "pose" and time.time() - state["pose_t"] < 0.5:
            return  # 真值在线时不掺和，避免两路坐标打架
        ox = msg.pose.pose.position.x
        oy = msg.pose.pose.position.y
        oq = msg.pose.pose.orientation
        oyaw = math.atan2(2.0 * (oq.w * oq.z + oq.x * oq.y),
                          1.0 - 2.0 * (oq.y * oq.y + oq.z * oq.z))
        if state["odom_off"] is None:
            a = read_anchor()
            if math.hypot(ox - home[0], oy - home[1]) < 0.8:
                # 首帧就落在出生点 → 这版 /odom 直接给世界坐标
                state["odom_off"] = (0.0, 0.0)
            elif a is not None:
                # 车不在出生点（第二次、第三次跑任务）→ 以上次已知位置为锚，
                # 绝不能硬套出生点，否则会把当前位置算成出生点、整条路线错位。
                state["odom_off"] = (a[0] - ox, a[1] - oy)
            else:
                state["odom_off"] = (home[0] - ox, home[1] - oy)
        state["x"] = ox + state["odom_off"][0]
        state["y"] = oy + state["odom_off"][1]
        state["yaw"] = _norm_angle(oyaw)
        state["pose_t"] = time.time()
        state["have_pose"] = True
        state["loc_count"] += 1
        if state["src"] != "pose":
            state["src"] = "odom"

    node.create_subscription(Odometry, "/odom", on_odom, 10)

    logger = node.get_logger()
    logger.info(f"巡检任务: {' -> '.join(tasks)}")

    # ---- 定位链路准入检查：顺序必须是"先等数据，再看发现表" ----
    # 【2026-12-11 教训，务必保留】判据顺序错了会误杀：
    #   · `ros2 topic info` 会**阻塞等待 DDS 发现**，所以它报 Publisher count: 1 可信；
    #   · 而 rclpy 的 get_publishers_info_by_topic() **不阻塞**，只读本节点的发现缓存。
    #   节点刚创建 1 毫秒就去读，缓存必然是空 → 读到 0，
    #   这和"链路断了"完全无关，纯粹是竞态。
    #   实测症状：同一次启动里，run_nav.sh 第 [3/4] 步报 1/1，
    #   紧接着本节点报 0/0 并中止 —— 相隔不到 1 秒、同一个话题、两个相反的数字。
    #   结论：发布者数量只能在"发现已收敛"之后读；而在此之前，
    #   数据本身才是最有力的证据（/odom 是 20Hz 连续发布，链路通就一定有帧）。
    GRACE = 5.0
    deadline = time.time() + GRACE
    next_hint = time.time() + 1.5
    while not state["have_pose"] and time.time() < deadline and rclpy.ok():
        rclpy.spin_once(node, timeout_sec=0.05)
        if not state["have_pose"] and time.time() >= next_hint:
            logger.info(f"等待定位首帧 ...（剩 {max(0.0, deadline - time.time()):.0f} 秒）")
            next_hint = time.time() + 1.5

    # 到这里发现已经基本收敛，此时读发布者数量才有参考价值
    try:
        n_pose = len(node.get_publishers_info_by_topic("/robot_pose"))
        n_odom = len(node.get_publishers_info_by_topic("/odom"))
    except Exception:  # noqa: BLE001
        n_pose = n_odom = -1

    logger.info(f"定位通道：/robot_pose 发布者={n_pose}  /odom 发布者={n_odom}"
                f"  首帧={'已收到' if state['have_pose'] else '未收到'}")

    # 一帧都没收到 = 真的不能开跑。宁可停下报错，也不许盲走
    # （盲走会走偏、还会把"推算位置到了"当成"已到达"，误报完成任务）。
    if not state["have_pose"]:
        logger.error(f"等了 {GRACE:.0f} 秒仍然没有收到任何定位数据。")
        if n_pose == 0 and n_odom == 0:
            logger.error("  两条通道都没有发布者 → bridge 可能刚启动、DDS 发现尚未收敛。")
            logger.error("  处理：直接重跑一次 bash run_nav.sh（第二次通常就通了）。")
            logger.error("  若连续多次如此：bash diag.sh 看 gz topic -l | grep pose 是否有话题。")
        else:
            logger.error("  通道有发布者但没有数据 → 常见是 Gazebo 处于暂停（点底部 ▶ 播放），")
            logger.error("  或位姿插件未真正发布。bash diag.sh 能看到是哪一层。")
        node.destroy_node()
        rclpy.shutdown()
        sys.exit(2)

    if state["src"] == "pose":
        logger.info(f"定位来源：/robot_pose（真值），起点 ({state['x']:.2f}, {state['y']:.2f}, "
                    f"yaw={state['yaw']:.2f})")
        logger.info("闭环定位已启用：撞墙会自动倒车脱困")
    elif state["src"] == "odom":
        logger.warning("/robot_pose 没有数据，已切换到 /odom 里程计定位"
                       f"（偏移 {state['odom_off']}），起点 ({state['x']:.2f}, {state['y']:.2f})")
        logger.warning("  里程计定位能跑完任务，但轮子打滑时看不出位移，"
                       "撞墙检测会降级。建议修好 /robot_pose（加 PosePublisher 插件）。")
    # （没有 else 分支：能走到这里就一定有定位数据，无数据已在上面中止）

    # 工具函数：读取当前位姿（真实优先，超时则航位推算变量）
    def current_pose():
        return (state["x"], state["y"], state["yaw"])

    # 工具函数：按发出的速度推进航位推算（仅在没有真实位姿时生效）
    def integrate(v: float, w: float) -> None:
        if time.time() - state["pose_t"] < POSE_TIMEOUT and state["have_pose"]:
            return  # 有真实位姿，回调已更新，不再积分
        state["x"] += v * math.cos(state["yaw"]) * DT
        state["y"] += v * math.sin(state["yaw"]) * DT
        state["yaw"] = _norm_angle(state["yaw"] + w * DT)

    # 工具函数：撞墙脱困——倒车 + 原地转向，用真实位姿时靠回调更新，
    # 无真实位姿时手动积分倒车位移。
    def escape(v_sign: float) -> None:
        logger.warning("检测到撞墙，执行脱困：倒车 + 转向 ...")
        pub.publish(Twist())  # 先停
        time.sleep(0.1)
        back = Twist()
        back.linear.x = float(-0.15)
        for _ in range(ESCAPE_BACK_STEPS):
            if not rclpy.ok():
                return
            rclpy.spin_once(node, timeout_sec=0.01)
            pub.publish(back)
            integrate(-0.15, 0.0)
            time.sleep(DT)
        turn = Twist()
        turn.angular.z = float(0.9 * v_sign)
        for _ in range(ESCAPE_TURN_STEPS):
            if not rclpy.ok():
                return
            rclpy.spin_once(node, timeout_sec=0.01)
            pub.publish(turn)
            integrate(0.0, 0.9 * v_sign)
            time.sleep(DT)
        pub.publish(Twist())
        logger.info("脱困完成，重新规划路径")

    stop = Twist()
    failures: list[str] = []
    aborted = False
    for ti, room in enumerate(tasks):
        goal = core.room_position(room)
        if goal is None:
            logger.warning(f"跳过未知房间: {room}")
            failures.append(room)
            continue

        # 规划（可能重试：脱困后位置变了要重规划）
        waypoints = core.astar(current_pose()[:2], goal)
        if not waypoints:
            logger.error(f"规划失败: 当前位置 -> {room} {goal}")
            failures.append(room)
            continue
        logger.info(f"[{ti + 1}/{len(tasks)}] 前往 {room} {goal}，路径 {len(waypoints)} 点")

        idx = 0
        steps = 0
        arrived = False
        pc0, pt0 = state["loc_count"], time.time()
        # 卡住检测状态：仅在"本段已跑起来"后生效，避免起步原地转向误判
        stuck_steps = 0
        win_start = current_pose()[:2]
        win_steps = 0
        turn_sign = 1.0

        while rclpy.ok() and idx < len(waypoints) and steps < MAX_STEPS:
            rclpy.spin_once(node, timeout_sec=0.01)
            pose = current_pose()
            v, w, wp_done = core.control(pose, waypoints[idx])
            msg = Twist()
            msg.linear.x = float(v)
            msg.angular.z = float(w)
            pub.publish(msg)
            # 第一次真正往前开 → 通知 run_nav.sh 切到"跟随小车"视角
            if v > 0.05 and not state.get("moving"):
                state["moving"] = True
                state["moving_t"] = time.time()
                flag("moving")
            integrate(v, w)
            if wp_done:
                idx += 1
            steps += 1
            time.sleep(DT)

            # ---- 盲走保护 ----
            # 已经动起来却长时间收不到真实位姿：说明闭环断了（bridge 掉了 /
            # 话题名变了）。此时航位推算按 wall time 积分，与仿真时间不同步，
            # 继续跑必然越走越偏，还会因"推算位置到了"而误报"已到达"。
            # 与其给出错误的巡检结论，不如立刻停车并说明原因。
            closed_now = state["have_pose"] and (time.time() - state["pose_t"] < POSE_TIMEOUT)
            # 计时基准 = 最近一次真实位姿（从未收到过就用开始移动的时刻）
            blind_for = time.time() - max(state["pose_t"], state.get("moving_t", 0.0))
            if state.get("moving") and not closed_now and blind_for > BLIND_LIMIT:
                logger.error(f"已移动 {BLIND_LIMIT:.0f} 秒，/robot_pose 与 /odom 都没有数据，"
                             "当前位置不可信，主动停车。")
                logger.error("  盲走的推算与仿真时间不同步，会走偏并误报到达。")
                logger.error("  排查：bash diag.sh（看位姿通道是否有数据），"
                             "或重跑 bash run_nav.sh（bridge 可能已断）")
                pub.publish(stop)
                aborted = True
                break

            # ---- 撞墙卡住检测（仅在真实位姿闭环时可靠） ----
            use_gt = state["have_pose"] and (time.time() - state["pose_t"] < POSE_TIMEOUT)
            if use_gt and v > 0.05:  # 只在"确实想往前走"时统计位移
                win_steps += 1
                if win_steps >= STUCK_WINDOW:
                    moved = math.hypot(state["x"] - win_start[0], state["y"] - win_start[1])
                    if moved < STUCK_MOVE_EPS:
                        stuck_steps += 1
                        # 安全阀：反复脱困仍不动，多半不是撞墙，而是仿真暂停 /
                        # 关节驱动失效 / 车被卡在墙里。此时继续脱困只会让车
                        # 原地抖动，看上去就是"一直不动"，还刷满日志。
                        if stuck_steps >= MAX_ESCAPE:
                            logger.error(
                                f"连续脱困 {stuck_steps} 次仍然没有位移，放弃本段。"
                                " 常见原因：① 仿真处于暂停（点 Gazebo 底部 ▶）"
                                " ② 轮子关节没驱动（effort=0）③ 车被墙卡住。"
                                " 可先跑 bash test_move.sh 单独验证。"
                            )
                            break
                        turn_sign = -turn_sign  # 交替方向，避免二次顶墙
                        escape(turn_sign)
                        # 脱困后从新位置重规划本段
                        new_wps = core.astar(current_pose()[:2], goal)
                        if new_wps:
                            waypoints = new_wps
                            idx = 0
                        steps = 0  # 重置步数上限，给脱困后重新机会
                    win_steps = 0
                    win_start = current_pose()[:2]
            else:
                win_steps = 0
                win_start = current_pose()[:2]

        pub.publish(stop)
        pos_end = current_pose()
        d_end = math.hypot(pos_end[0] - goal[0], pos_end[1] - goal[1])
        closed_end = state["have_pose"] and (time.time() - state["pose_t"] < POSE_TIMEOUT)
        # 只有"闭环定位 + 真的贴近目标"才算到达。
        # 之前仅凭 idx>=len(waypoints) 就报到达，若当时代码在用推算位置，
        # 就会出现"物理上还在走廊/别的房间，日志却说已到达"的假结论。
        dur = max(1e-6, time.time() - pt0)
        hz = (state["loc_count"] - pc0) / dur
        src = state["src"]
        arrived = (idx >= len(waypoints)) and closed_end and d_end <= ARRIVE_TOL * 3
        if arrived:
            logger.info(f"[{ti + 1}/{len(tasks)}] 已到达 {room}  坐标=({pos_end[0]:.2f}, {pos_end[1]:.2f})"
                        f" 距目标 {d_end:.2f}m（{steps} 步，脱困 {stuck_steps} 次，定位 {src} {hz:.1f}Hz）")
        else:
            failures.append(room)
            logger.warning(f"[{ti + 1}/{len(tasks)}] 未到达 {room}  坐标=({pos_end[0]:.2f}, {pos_end[1]:.2f})"
                           f" 距目标 {d_end:.2f}m 闭环={closed_end}（{steps} 步，脱困 {stuck_steps} 次，"
                           f"定位 {src} {hz:.1f}Hz）")
            if hz < 5.0:
                logger.warning("  位姿频率过低（<5Hz）：控制律大部分时间在靠推算，必然走偏。"
                               " 这是精度问题的直接原因。")
        if aborted:
            break

    pub.publish(stop)
    # 结论必须如实：以前无论到没到都打"巡检完成"，最容易被误读成"任务成功"。
    if failures:
        logger.error(f"巡检结束：{len(tasks) - len(failures)}/{len(tasks)} 个点位已到达；"
                     f"未到达：{', '.join(failures)}")
        if aborted:
            logger.error("（本次因失去真实位姿而主动中止，不是路走不通）")
    else:
        logger.info(f"巡检完成：{len(tasks)} 个点位全部到达，小车已停止")
    flag("done")   # 通知 run_nav.sh 切回俯视全貌
    node.destroy_node()
    rclpy.shutdown()


def main() -> None:
    parser = argparse.ArgumentParser(description="Gazebo 自然语言巡检导航")
    parser.add_argument("instruction", nargs="?", default="先去客厅，再去厨房，最后回起点",
                        help="自然语言指令")
    parser.add_argument("--map", default="", help="map.json 路径")
    args = parser.parse_args()

    map_path = args.map or str(Path(__file__).resolve().parent.parent / "map.json")
    if not Path(map_path).is_file():
        print(f"[错误] 找不到地图: {map_path}", file=sys.stderr)
        sys.exit(1)

    run_ros(map_path, args.instruction)


if __name__ == "__main__":
    main()
