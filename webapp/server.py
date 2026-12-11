#!/usr/bin/env python3
"""一页式 Demo 后端：上传户型图 → 建栅格地图 → 打开 Gazebo → 自然语言巡检。

设计原则（很重要，改动前先读）：

1) **只用一个 Gazebo 进程，跑多条指令。**
   /api/patrol 的逻辑是「Gazebo 活着就复用，只换导航节点」。
   换指令不需要重建世界，也就不需要重启 Gazebo —— 这是本文件的核心。
   只有当「地图变了」（上传了新图 / 在网页上改过格子）才会重建 SDF 并重启 Gazebo，
   因为 SDF 里写死了墙体位置，地图一改世界必须重生成。

2) **bridge（ros_gz_bridge）也常驻。**
   以前 run_nav.sh 每跑一条指令就起一次 bridge、跑完杀掉。
   DDS 发现要时间，第二次任务常因此拿不到首帧位姿而失败。
   现在 bridge 跟随 Gazebo 生命周期，导航节点可以反复起停。

3) **Gazebo 窗口是独立窗口，不能嵌进网页。**
   Harmonic 的 gui 是 Qt 桌面程序，没有官方 web 版（gzweb 只支持老的 Classic）。
   所以网页负责「上传 / 改图 / 下发指令 / 看进度 / 看位姿镜像」，
   真实画面在 Gazebo 窗口里（WSLg 会自动弹出）。

4) **只用标准库 + 可选 rclpy。**
   不引入 FastAPI/Flask，避免在 WSL 里为跑 Demo 再装一套 web 框架。
   位姿用 rclpy 订阅 /robot_pose；rclpy 不可用时网页仍可用，只是没有位姿镜像。

启动（在 Ubuntu 里）：
    bash webapp/run_webapp.sh
然后 Windows 浏览器打开 http://localhost:8000

作者注：没有 ROS 的机器想看界面，用 webapp/mock_server.py（纯模拟，不跑物理）。
"""

from __future__ import annotations

import hashlib
import json
import os
import re
import shutil
import signal
import subprocess
import sys
import threading
import time
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path
from urllib.parse import urlparse, parse_qs

WEBAPP = Path(__file__).resolve().parent
ROOT = WEBAPP.parent                      # indoor_patrol_robot/
GAZEBO = ROOT / "gazebo"
STATIC = WEBAPP / "static"
UPLOADS = WEBAPP / "uploads"
MAP_PATH = ROOT / "map.json"
WORLD = "house_patrol"                    # 与 house.sdf / bridge.yaml 一致

LOG_MAX = 800
LOCK = threading.RLock()                  # 进程状态锁
PREP_LOCK = threading.Lock()              # 「准备世界」串行锁，防连点重复启动

STATE: dict = {
    "map": None,
    "image": None,          # 相对仓库根的路径，写进 map.json 的 image 字段
    "dirty": False,         # 地图改过、世界还没重建
    "world_sig": "",        # 当前 Gazebo 里那个世界对应的地图指纹

    "gz_proc": None,
    "bridge_proc": None,
    "nav_proc": None,
    "nav_state": "idle",    # idle | running | done | failed | stopped
    "nav_rc": None,
    "nav_started": 0.0,
    "nav_instruction": "",

    "pose": {"x": 0.0, "y": 0.0, "yaw": 0.0, "src": "", "t": 0.0},
    "log": [],
    "ros": None,            # RosBridge 实例
    "ocr": None,            # auto_map 依赖是否齐（None=未知）
}

MARKER_CHARS = set("SABCDEFGHIJKLMNOPQRSTUVWXYZ")
ANSI = re.compile(r"\x1b\[[0-9;]*[A-Za-z]")


# ============================ 小工具 ============================

def log(text: str, cls: str = "") -> None:
    """写一行到内存日志（网页轮询/推送用），同时打到终端。"""
    text = ANSI.sub("", str(text)).rstrip()
    if not text:
        return
    with LOCK:
        STATE["log"].append({"t": time.time(), "text": text, "cls": cls})
        if len(STATE["log"]) > LOG_MAX:
            del STATE["log"][: len(STATE["log"]) - LOG_MAX]
    print(text, flush=True)


def classify(text: str) -> str:
    """给日志行粗略分类，网页按类上色。"""
    if "已到达" in text or "巡检完成" in text:
        return "ok"
    if "未到达" in text or "失败" in text or "错误" in text or "error" in text.lower():
        return "bad"
    if "前往 " in text or "巡检任务" in text:
        return "start"
    return ""


KEEP = re.compile(
    r"错误|失败|警告|信息|无法|中止|error|warn|fail|cannot|critical|traceback",
    re.IGNORECASE,
)
NOISE = re.compile(r"QStandardPaths|wrong permissions|libEGL|MESA-LOADER|swrast", re.IGNORECASE)
TAIL_KEEP = 30


def pump(proc: subprocess.Popen, tag: str) -> None:
    """把子进程输出搬进日志。

    gz / bridge 的输出非常啰嗦（渲染警告、插件加载信息一大堆），全量转进
    网页会把导航日志埋掉。所以这里只保留「像是有事」的行，另外在进程
    异常退出时把最后 30 行原始输出补出来，避免错失崩溃原因。
    """
    tail: list[str] = []
    verbose = tag in ("gz", "bridge")
    try:
        for line in proc.stdout:            # type: ignore[union-attr]
            txt = ANSI.sub("", line).rstrip()
            if not txt:
                continue
            if verbose:
                tail.append(txt)
                if len(tail) > TAIL_KEEP:
                    tail.pop(0)
                if NOISE.search(txt) or not KEEP.search(txt):
                    continue
            log(f"[{tag}] {txt}", classify(txt))
    except Exception:                       # noqa: BLE001
        pass
    finally:
        try:
            rc = proc.wait(timeout=1)
        except Exception:                   # noqa: BLE001
            rc = None
        if verbose and rc not in (0, None):
            log(f"[{tag}] 进程异常退出（退出码 {rc}），最后 {len(tail)} 行输出：", "bad")
            for t in tail:
                log(f"[{tag}]   {t}", "bad")
        if tag == "nav":
            with LOCK:
                STATE["nav_rc"] = rc
                if STATE["nav_state"] == "running":
                    STATE["nav_state"] = "done" if rc == 0 else "failed"
            # 导航退出后必须发一次零速，否则 Gazebo 会让小车保持最后一条速度指令
            if STATE["ros"]:
                STATE["ros"].request_stop()
            log(f"[nav] 导航节点退出（退出码 {rc}）",
                "ok" if rc == 0 else "bad")


def shell(cmd: list[str], timeout: float = 10) -> tuple[int, str]:
    try:
        r = subprocess.run(cmd, capture_output=True, text=True, timeout=timeout)
        return r.returncode, (r.stdout or "") + (r.stderr or "")
    except FileNotFoundError:
        return 127, f"命令不存在：{cmd[0]}"
    except subprocess.TimeoutExpired:
        return 124, "超时"
    except Exception as exc:                # noqa: BLE001
        return 1, str(exc)


def wait_until(fn, timeout: float, step: float = 1.5) -> bool:
    end = time.time() + timeout
    while time.time() < end:
        try:
            if fn():
                return True
        except Exception:                   # noqa: BLE001
            pass
        time.sleep(step)
    try:
        return bool(fn())
    except Exception:                       # noqa: BLE001
        return False


# ============================ 地图规范化 ============================

def normalize_map(data: dict) -> dict:
    """把任意来源的 map.json 整理成统一格式。

    为什么要做：auto_map.py 会把房间标记写进 grid（'S'/'A'/'B'…），
    但网页编辑器只认 '#' 和 '.'。用户在网页上改过格子后，旧标记字符可能
    残留在错误的位置。这里统一「先清掉所有标记字符，再按 markers 重建」，
    保证 grid 与 markers 永远一致。
    """
    grid = ["".join(row) if not isinstance(row, str) else row
            for row in data.get("grid", [])]
    grid = ["".join("." if ch in MARKER_CHARS else ch for ch in row) for row in grid]
    rows = len(grid)
    cols = max((len(r) for r in grid), default=0)
    grid = [r.ljust(cols, ".") for r in grid]

    raw = data.get("markers", {}) or {}
    markers: dict[str, list[int]] = {}
    if "起点" in raw:                        # 起点永远排第一，方便分配字符
        markers["起点"] = [int(raw["起点"][0]), int(raw["起点"][1])]
    for name, xy in raw.items():
        if name == "起点":
            continue
        markers[name] = [int(xy[0]), int(xy[1])]
    if "起点" not in markers:
        # 没有起点就取底部中间的空白格（入户门通常在下方）
        start = None
        for r in range(rows - 1, -1, -1):
            mid = cols // 2
            for c in range(mid, -1, -1):
                if c < cols and grid[r][c] == ".":
                    start = (c, r)
                    break
            if start:
                break
        markers["起点"] = list(start or (0, 0))

    chars: dict[str, str] = {}
    for i, name in enumerate(markers):
        ch = "S" if i == 0 else chr(ord("A") + i - 1)
        chars[name] = ch
        c, r = markers[name]
        if 0 <= r < rows and 0 <= c < cols:
            if grid[r][c] == "#":
                grid[r] = grid[r][:c] + "." + grid[r][c + 1:]
            grid[r] = grid[r][:c] + ch + grid[r][c + 1:]

    return {
        "image": data.get("image", "house.png"),
        "cols": cols,
        "rows": rows,
        "cell_size": float(data.get("cell_size", 0.5)),
        "grid": grid,
        "markers": markers,
        "marker_chars": chars,
    }


def load_map() -> dict | None:
    if not MAP_PATH.is_file():
        return None
    try:
        return normalize_map(json.loads(MAP_PATH.read_text(encoding="utf-8")))
    except Exception as exc:                # noqa: BLE001
        log(f"[地图] 读取 map.json 失败：{exc}", "bad")
        return None


def save_map(data: dict) -> dict:
    m = normalize_map(data)
    MAP_PATH.write_text(json.dumps(m, ensure_ascii=False, indent=2), encoding="utf-8")
    with LOCK:
        STATE["map"] = m
        STATE["dirty"] = True
    return m


def map_sig() -> str:
    if not MAP_PATH.is_file():
        return ""
    return hashlib.sha1(MAP_PATH.read_bytes()).hexdigest()[:12]


def parse_targets(text: str, markers: dict) -> list[str]:
    """粗略解析目标序列，只为前端先列出待办；权威结果以导航节点日志为准。"""
    found: list[tuple[int, str]] = []
    for name in markers:
        if name == "起点":
            continue
        idx = text.find(name)
        if idx >= 0:
            found.append((idx, name))
    found.sort()
    tasks = [n for _, n in found]
    if any(w in text for w in ("回起点", "返回", "回去", "回家", "回到起点", "原点")):
        if "起点" not in tasks:
            tasks.append("起点")
    return tasks or ["起点"]


# ============================ Gazebo 生命周期 ============================

def gz_pids() -> list[int]:
    rc, out = shell(["pgrep", "-f", r"gz sim "])
    if rc not in (0, 1):
        return []
    return [int(x) for x in out.split() if x.strip().isdigit()]


def gz_running() -> bool:
    p = STATE.get("gz_proc")
    if p is not None and p.poll() is None:
        return True
    return bool(gz_pids())                  # 可能是用户在终端里手动开的

def gz_ready() -> bool:
    """世界真的在跑（能列出 gz 话题）。比只看进程存活可靠。"""
    if not gz_running():
        return False
    rc, out = shell(["gz", "topic", "-l"], timeout=8)
    return rc == 0 and "/world/" in out


def start_gazebo(timeout: float = 60) -> bool:
    """启动 Gazebo（复用外部已开的实例）。阻塞到世界就绪。"""
    if gz_ready():
        log("[gz] 检测到已在运行的 Gazebo，直接复用（不重启）")
        return True

    if gz_running():
        log("[gz] Gazebo 进程存在但世界还没就绪，等待 ...")
        if wait_until(gz_ready, timeout):
            return True
        log("[gz] 等了很久世界仍未就绪，尝试重新启动", "bad")

    log("[gz] 启动 Gazebo（首次约 5~15 秒，窗口会自动弹出）")
    env = os.environ.copy()
    proc = subprocess.Popen(
        ["bash", str(GAZEBO / "run_gazebo.sh")],
        cwd=str(GAZEBO), env=env,
        stdout=subprocess.PIPE, stderr=subprocess.STDOUT,
        text=True, bufsize=1, start_new_session=True,
    )
    with LOCK:
        STATE["gz_proc"] = proc
    threading.Thread(target=pump, args=(proc, "gz"), daemon=True).start()

    ok = wait_until(gz_ready, timeout)
    if not ok:
        log("[gz] 启动失败：世界没有就绪。看上面 [gz] 日志里的报错", "bad")
    return ok


def stop_gazebo() -> None:
    stop_nav()
    stop_bridge()
    if not gz_running():
        with LOCK:
            STATE["gz_proc"] = None
            STATE["world_sig"] = ""
        return
    p = STATE.get("gz_proc")
    if p is not None and p.poll() is None:
        try:
            os.killpg(os.getpgid(p.pid), signal.SIGTERM)
        except Exception:                   # noqa: BLE001
            pass
        try:
            p.wait(timeout=8)
        except Exception:                   # noqa: BLE001
            try:
                os.killpg(os.getpgid(p.pid), signal.SIGKILL)
            except Exception:               # noqa: BLE001
                pass
    # 兜底：清掉外部启动/残留的 gz 进程（和 restart_clean.sh 同一套规则）
    for pat in (r"gz sim ", r"gz-server", r"gz-gui"):
        shell(["pkill", "-f", pat])
    with LOCK:
        STATE["gz_proc"] = None
        STATE["world_sig"] = ""
    time.sleep(1.0)
    log("[gz] 已关闭")


def start_bridge(timeout: float = 30) -> bool:
    p = STATE.get("bridge_proc")
    if p is not None and p.poll() is None:
        return True

    log("[bridge] 启动 ros_gz_bridge（常驻，跨任务复用）")
    proc = subprocess.Popen(
        ["ros2", "run", "ros_gz_bridge", "parameter_bridge",
         "--ros-args", "-p", f"config_file:={GAZEBO / 'bridge.yaml'}"],
        cwd=str(ROOT),
        stdout=subprocess.PIPE, stderr=subprocess.STDOUT,
        text=True, bufsize=1, start_new_session=True,
    )
    with LOCK:
        STATE["bridge_proc"] = proc
    threading.Thread(target=pump, args=(proc, "bridge"), daemon=True).start()

    # 真正的判据是「有没有收到一帧位姿」，不是「发布者数量」
    ros = STATE.get("ros")

    def got_pose() -> bool:
        if not ros or not ros.available:
            return False
        return (time.time() - STATE["pose"]["t"]) < 3.0

    if wait_until(got_pose, timeout, 1.0):
        log("[bridge] /robot_pose 已收到真实位姿，定位链路通")
        return True
    log("[bridge] 30 秒内没收到 /robot_pose：导航仍可跑（会退回 /odom），"
        "但撞墙检测会降级", "bad")
    return proc.poll() is None


def stop_bridge() -> None:
    p = STATE.get("bridge_proc")
    if p is not None and p.poll() is None:
        try:
            os.killpg(os.getpgid(p.pid), signal.SIGTERM)
        except Exception:                   # noqa: BLE001
            pass
    shell(["pkill", "-f", "parameter_bridge.*bridge.yaml"])
    with LOCK:
        STATE["bridge_proc"] = None


# ============================ 导航节点 ============================

def stop_nav() -> None:
    p = STATE.get("nav_proc")
    if p is not None and p.poll() is None:
        try:
            os.killpg(os.getpgid(p.pid), signal.SIGTERM)
        except Exception:                   # noqa: BLE001
            pass
        try:
            p.wait(timeout=4)
        except Exception:                   # noqa: BLE001
            try:
                os.killpg(os.getpgid(p.pid), signal.SIGKILL)
            except Exception:               # noqa: BLE001
                pass
    if STATE["ros"]:
        STATE["ros"].request_stop()
    with LOCK:
        STATE["nav_proc"] = None
        if STATE["nav_state"] == "running":
            STATE["nav_state"] = "stopped"


def start_nav(instruction: str) -> dict:
    stop_nav()
    time.sleep(0.3)
    env = os.environ.copy()
    env["PYTHONUNBUFFERED"] = "1"
    log(f"[nav] 下发指令：{instruction}", "start")
    proc = subprocess.Popen(
        [sys.executable, str(GAZEBO / "patrol_nav.py"),
         "--map", str(MAP_PATH), instruction],
        cwd=str(ROOT), env=env,
        stdout=subprocess.PIPE, stderr=subprocess.STDOUT,
        text=True, bufsize=1, start_new_session=True,
    )
    with LOCK:
        STATE["nav_proc"] = proc
        STATE["nav_state"] = "running"
        STATE["nav_rc"] = None
        STATE["nav_started"] = time.time()
        STATE["nav_instruction"] = instruction
    threading.Thread(target=pump, args=(proc, "nav"), daemon=True).start()
    return {"pid": proc.pid}


def build_world() -> bool:
    """由 map.json 生成 house.sdf。"""
    if not MAP_PATH.is_file():
        log("[world] 没有 map.json，无法生成世界", "bad")
        return False
    log("[world] 由地图生成 3D 世界 ...")
    rc, out = shell([sys.executable, str(GAZEBO / "gen_gazebo_world.py"),
                     str(MAP_PATH), str(GAZEBO / "house.sdf")], timeout=120)
    for line in out.strip().splitlines():
        log(f"[world] {line}", "bad" if "错误" in line else "")
    if rc != 0:
        log(f"[world] 生成失败（退出码 {rc}）", "bad")
        return False
    return True


def prepare_world(force: bool = False) -> bool:
    """保证「地图 ↔ 世界 ↔ Gazebo ↔ bridge」四者一致。返回是否重启了 Gazebo。"""
    with PREP_LOCK:
        sig = map_sig()
        need = force or STATE["dirty"] or (not gz_ready()) or \
               (STATE["world_sig"] and STATE["world_sig"] != sig)

        if not need:
            # 复用：不重建世界、不重启 Gazebo、不动 bridge
            if not start_bridge():
                log("[bridge] 复用失败，尝试重启 bridge", "bad")
                stop_bridge()
                start_bridge()
            return False

        log("[world] 地图有变化或 Gazebo 未运行 → 重建场景并启动")
        if not build_world():
            return False
        stop_gazebo()
        if not start_gazebo():
            return False
        with LOCK:
            STATE["dirty"] = False
            STATE["world_sig"] = sig
        start_bridge()
        return True


# ============================ ROS 位姿桥 ============================

class RosBridge(threading.Thread):
    """订阅 /robot_pose 供网页显示，同时能发 /cmd_vel 急停。

    只有 /robot_pose（PosePublisher 发的物理真值）。不订阅 /odom：
    里程计在本环境不可靠（重启后读数会跳），用它显示反而误导。
    """

    def __init__(self) -> None:
        super().__init__(daemon=True)
        self.available = False
        self.err = ""
        self._stop_req = False
        self._pub = None
        self._node = None

    def run(self) -> None:
        try:
            import rclpy
            from rclpy.node import Node  # noqa: F401
            from geometry_msgs.msg import PoseStamped, Twist
        except Exception as exc:            # noqa: BLE001
            self.err = f"rclpy 不可用（{exc}）"
            log(f"[ros] {self.err} —— 网页可以继续用，但没有位姿镜像", "bad")
            return

        try:
            rclpy.init()
        except Exception:                   # noqa: BLE001  已初始化过
            pass

        node = rclpy.create_node("webapp_pose_bridge")
        self._node = node

        def on_pose(msg) -> None:           # noqa: ANN001
            q = msg.pose.orientation
            yaw = 2.0 * __import__("math").atan2(q.z, q.w)
            with LOCK:
                STATE["pose"] = {"x": float(msg.pose.position.x),
                                 "y": float(msg.pose.position.y),
                                 "yaw": float(yaw), "src": "pose",
                                 "t": time.time()}

        node.create_subscription(PoseStamped, "/robot_pose", on_pose, 20)
        self._pub = node.create_publisher(Twist, "/cmd_vel", 10)
        self.available = True
        log("[ros] 已订阅 /robot_pose，网页位姿镜像可用")

        while rclpy.ok():
            if self._stop_req:
                self._stop_req = False
                try:
                    self._pub.publish(Twist())      # 全零 = 停车
                    rclpy.spin_once(node, timeout_sec=0.02)
                    self._pub.publish(Twist())
                except Exception:               # noqa: BLE001
                    pass
            try:
                rclpy.spin_once(node, timeout_sec=0.05)
            except Exception:                   # noqa: BLE001
                time.sleep(0.1)

    def request_stop(self) -> None:
        self._stop_req = True


# ============================ HTTP 服务 ============================

def status_payload() -> dict:
    p = STATE["pose"]
    fresh = (time.time() - p["t"]) < 5.0
    return {
        "mode": "gazebo",
        "mock": False,
        "gz": gz_running(),
        "gz_ready": gz_ready() if gz_running() else False,
        "bridge": bool(STATE["bridge_proc"] and STATE["bridge_proc"].poll() is None),
        "nav": STATE["nav_state"],
        "nav_rc": STATE["nav_rc"],
        "instruction": STATE["nav_instruction"],
        "ros": bool(STATE["ros"] and STATE["ros"].available),
        "ros_err": (STATE["ros"].err if STATE["ros"] else "未初始化"),
        "ocr": STATE["ocr"],
        "has_map": STATE["map"] is not None,
        "dirty": STATE["dirty"],
        "pose": p if fresh else None,
        "log": STATE["log"][-30:],
    }


def multipart_file(raw: bytes, ctype: str) -> bytes | None:
    if "multipart/form-data" not in ctype:
        return None
    boundary = ctype.split("boundary=")[-1].strip().encode()
    for part in raw.split(b"--" + boundary):
        if b"filename=" in part and b"\r\n\r\n" in part:
            return part.split(b"\r\n\r\n", 1)[1].rsplit(b"\r\n", 1)[0]
    return None


class Handler(BaseHTTPRequestHandler):
    server_version = "PatrolWeb/2.0"
    protocol_version = "HTTP/1.1"

    def log_message(self, fmt, *args):      # 关掉默认访问日志
        # 不能把每个 API 请求都写进网页日志：状态轮询 4 秒一次，会把导航日志埋掉。
        pass

    # ---------- 输出工具 ----------
    def _send(self, code: int, body: bytes, ctype: str) -> None:
        self.send_response(code)
        self.send_header("Content-Type", ctype)
        self.send_header("Content-Length", str(len(body)))
        self.send_header("Cache-Control", "no-store")
        self.end_headers()
        try:
            self.wfile.write(body)
        except (BrokenPipeError, ConnectionResetError):
            pass

    def _json(self, obj, code: int = 200) -> None:
        self._send(code, json.dumps(obj, ensure_ascii=False).encode("utf-8"),
                   "application/json; charset=utf-8")

    def _file(self, path: Path, ctype: str) -> None:
        if not path.is_file():
            self._json({"error": "not found"}, 404)
            return
        self._send(200, path.read_bytes(), ctype)

    def _body(self) -> bytes:
        n = int(self.headers.get("Content-Length") or 0)
        return self.rfile.read(n) if n else b""

    def _json_body(self) -> dict:
        try:
            return json.loads(self._body().decode("utf-8") or "{}")
        except Exception:                   # noqa: BLE001
            return {}

    # ---------- GET ----------
    def do_GET(self) -> None:
        url = urlparse(self.path)
        p = url.path
        if p in ("/", "/index.html"):
            self._file(STATIC / "index.html", "text/html; charset=utf-8")
        elif p == "/api/status":
            self._json(status_payload())
        elif p == "/api/map":
            self._json(STATE["map"] or load_map() or
                       {"cols": 20, "rows": 25, "cell_size": 0.5,
                        "grid": ["." * 20] * 25, "markers": {"起点": [10, 23]}})
        elif p == "/api/image":
            self._file(UPLOADS / "plan.png", "image/png")
        elif p == "/api/log":
            with LOCK:
                self._json({"log": STATE["log"][-200:]})
        elif p == "/api/pose_stream":
            self._sse(url)
        elif p.startswith("/static/"):
            rel = p[len("/static/"):]
            ctype = ("application/javascript" if rel.endswith(".js")
                     else "text/html; charset=utf-8" if rel.endswith(".html")
                     else "text/css" if rel.endswith(".css")
                     else "image/png" if rel.endswith(".png")
                     else "application/octet-stream")
            self._file(STATIC / rel, ctype)
        else:
            self._json({"error": "not found"}, 404)

    # ---------- POST ----------
    def do_POST(self) -> None:
        p = urlparse(self.path).path
        try:
            if p == "/api/upload":
                self._upload()
            elif p == "/api/map":
                self._save_map()
            elif p == "/api/world":
                self._world()
            elif p == "/api/gazebo":
                self._gazebo()
            elif p == "/api/patrol":
                self._patrol()
            elif p == "/api/stop":
                stop_nav()
                self._json({"ok": True, "nav": STATE["nav_state"]})
            else:
                self._json({"error": "not found"}, 404)
        except Exception as exc:            # noqa: BLE001
            log(f"[http] {p} 出错：{exc}", "bad")
            self._json({"error": str(exc)}, 500)

    # ---------- 处理函数 ----------
    def _upload(self) -> None:
        raw = self._body()
        data = multipart_file(raw, self.headers.get("Content-Type", ""))
        if not data:
            self._json({"error": "没有收到图片（需要 multipart/form-data）"}, 400)
            return

        UPLOADS.mkdir(parents=True, exist_ok=True)
        img = UPLOADS / "plan.png"
        img.write_bytes(data)
        rel = "webapp/uploads/plan.png"

        # 跑 auto_map.py：它固定写到 ROOT/map.json
        log("[识别] 上传户型图，开始识别墙体与房间名 ...")
        rc, out = shell([sys.executable, str(ROOT / "auto_map.py"), str(img)],
                        timeout=300)
        for line in out.strip().splitlines():
            log(f"[识别] {line}")

        if rc != 0:
            # 只有「连墙都识别不了」才会走到这里（缺 OCR 已在 auto_map 内部降级）
            miss = re.search(r"No module named '([^']+)'", out)
            mod = miss.group(1) if miss else ""
            if mod:
                hint = (f"缺少 Python 包 {mod}。在 Ubuntu(WSL) 里执行一次即可：\n"
                        "  bash webapp/setup_deps.sh")
                if mod.startswith("cv2"):
                    hint += "\n（识别墙体必需：sudo apt install -y python3-opencv）"
                STATE["ocr"] = False
            else:
                tail = [ln for ln in out.strip().splitlines() if ln.strip()]
                hint = tail[-1][:400] if tail else f"auto_map.py 退出码 {rc}"
            self._json({"error": hint}, 500)
            return

        # auto_map 把 OCR 状态写在 map.json 里；normalize_map 只保留固定字段，
        # 所以要在 load_map() 之前从原始文件读出来
        try:
            ocr_state = json.loads(
                MAP_PATH.read_text(encoding="utf-8")).get("ocr", "ok")
        except Exception:                   # noqa: BLE001
            ocr_state = "ok"

        m = load_map()
        if not m:
            self._json({"error": "识别完成但 map.json 不可读"}, 500)
            return
        m["image"] = rel
        m = save_map(m)
        with LOCK:
            STATE["image"] = rel

        STATE["ocr"] = ocr_state == "ok"
        warn = ""
        if ocr_state != "ok":
            why = "没装 rapidocr" if ocr_state == "missing" else "OCR 没认出房间名"
            warn = (f"墙体已识别，房间名没认出来（{why}）。"
                    "右侧输入房间名 → 新增 → 点一格放置即可；"
                    "想自动识别：bash webapp/setup_deps.sh 后重新上传。")

        rooms = [n for n in m["markers"] if n != "起点"]
        if rooms:
            log(f"[识别] 完成：{m['cols']}×{m['rows']} 格，房间 {len(rooms)} 个："
                f"{'、'.join(rooms)}", "ok")
        else:
            log(f"[识别] 完成：{m['cols']}×{m['rows']} 格，未识别到房间名（需手动添加）", "warn")
        self._json({"ok": True, "map": m, "warn": warn,
                    "image_url": f"/api/image?v={int(time.time())}",
                    "rooms": rooms})

    def _save_map(self) -> None:
        body = self._json_body()
        if not body.get("grid"):
            self._json({"error": "缺少 grid"}, 400)
            return
        # 网页编辑器不回传 image 字段，这里沿用原来的，别把上传路径冲掉
        body.setdefault("image", (STATE["map"] or {}).get("image", "house.png"))
        m = save_map(body)
        log(f"[地图] 已保存（{m['cols']}×{m['rows']}，"
            f"{len(m['markers']) - 1} 个房间）→ 下次开始巡检会重建场景", "ok")
        self._json({"ok": True, "map": m, "dirty": True})

    def _world(self) -> None:
        if not MAP_PATH.is_file() and not STATE["map"]:
            self._json({"error": "还没有地图"}, 400)
            return
        restarted = prepare_world(force=True)
        self._json({"ok": True, "restarted": restarted,
                    "message": "场景已重建，Gazebo 正在运行" if restarted
                    else "场景已就绪"})

    def _gazebo(self) -> None:
        action = self._json_body().get("action", "start")
        if action == "stop":
            stop_gazebo()
            self._json({"ok": True, "gz": False})
            return
        ok = start_gazebo()
        if ok:
            start_bridge()
        self._json({"ok": ok, "gz": ok}, 200 if ok else 500)

    def _patrol(self) -> None:
        body = self._json_body()
        instruction = str(body.get("instruction") or "").strip()
        if not instruction:
            self._json({"error": "指令不能为空"}, 400)
            return
        m = STATE["map"] or load_map()
        if not m:
            self._json({"error": "还没有地图，先上传户型图"}, 400)
            return

        with LOCK:
            was_running = STATE["nav_state"] == "running"
        if was_running:
            log("[nav] 有巡检在跑，先停下上一条")
            stop_nav()
            time.sleep(0.3)

        # 世界/桥不一致才重建；否则复用同一个 Gazebo（这正是需求）
        restarted = prepare_world()
        if not gz_ready():
            self._json({"error": "Gazebo 没起来，看日志里的 [gz] 报错"}, 500)
            return

        start_nav(instruction)
        self._json({"ok": True, "job": f"nav-{int(time.time())}",
                    "tasks": parse_targets(instruction, m["markers"]),
                    "gazebo_restarted": restarted,
                    "reused_gazebo": not restarted})

    def _sse(self, url) -> None:
        from_q = parse_qs(url.query).get("from")
        self.send_response(200)
        self.send_header("Content-Type", "text/event-stream; charset=utf-8")
        self.send_header("Cache-Control", "no-store")
        self.send_header("Connection", "close")
        self.end_headers()
        self.close_connection = True

        with LOCK:
            idx = int(from_q[0]) if from_q else len(STATE["log"])
            idx = max(0, min(idx, len(STATE["log"])))
        last_pose_t = 0.0

        def send(obj) -> None:
            self.wfile.write(("data: " + json.dumps(obj, ensure_ascii=False) +
                              "\n\n").encode("utf-8"))

        try:
            while True:
                batch = []
                with LOCK:
                    total = len(STATE["log"])
                    if idx < total:
                        batch = STATE["log"][idx:]
                        idx = total
                for e in batch:
                    send({"type": "log", "text": e["text"], "cls": e["cls"]})
                if batch:
                    self.wfile.flush()
                    continue

                p = STATE["pose"]
                if p["t"] > last_pose_t:
                    last_pose_t = p["t"]
                    send({"type": "pose", "x": p["x"], "y": p["y"],
                          "yaw": p["yaw"], "src": p["src"],
                          "age": round(time.time() - p["t"], 2)})
                else:
                    send({"type": "ping", "nav": STATE["nav_state"]})
                self.wfile.flush()
                time.sleep(0.1)
        except (BrokenPipeError, ConnectionResetError):
            return


# ============================ 启动 ============================

def check_env() -> None:
    for mod, hint in (
        ("cv2", "sudo apt install -y python3-opencv"),
        ("rapidocr_onnxruntime", "python3 -m pip install --break-system-packages rapidocr-onnxruntime"),
        ("rclpy", "source /opt/ros/jazzy/setup.bash（run_webapp.sh 已自动做）"),
    ):
        rc, _ = shell([sys.executable, "-c", f"import {mod}"], timeout=30)
        if mod == "rapidocr_onnxruntime":
            STATE["ocr"] = (rc == 0)
        if rc != 0:
            log(f"[环境] 缺少 {mod}：{hint}", "bad")


def main() -> None:
    port = 8000
    for i, a in enumerate(sys.argv[1:]):
        if a in ("--port", "-p") and i + 2 <= len(sys.argv[1:]):
            port = int(sys.argv[i + 2])

    UPLOADS.mkdir(parents=True, exist_ok=True)
    STATE["map"] = load_map()
    if STATE["map"]:
        log(f"[启动] 已载入 map.json（{STATE['map']['cols']}×{STATE['map']['rows']}）")
    if not (UPLOADS / "plan.png").is_file() and (ROOT / "house.png").is_file():
        shutil.copy(ROOT / "house.png", UPLOADS / "plan.png")

    check_env()
    STATE["ros"] = RosBridge()
    STATE["ros"].start()

    log(f"[启动] 服务已就绪 → http://localhost:{port}")
    log("[启动] 点「开始巡检」会自动打开 Gazebo，不需要另开终端")
    ThreadingHTTPServer(("0.0.0.0", port), Handler).serve_forever()


if __name__ == "__main__":
    try:
        main()
    except KeyboardInterrupt:
        stop_nav()
        print("\n[退出] 网页服务已停止（Gazebo 若还在，可手动关闭窗口）")
