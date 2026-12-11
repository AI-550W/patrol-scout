"""无 ROS 的演示后端：界面与交互的本地预览，不包含真实物理。

用途：在没有 WSL / ROS / Gazebo 的机器上先看界面、验证前端逻辑。

    python webapp/mock_server.py          然后浏览器打开 http://127.0.0.1:8000

它与 app.py 的 API 完全一致，区别只有一处：位姿是这里按固定速度推算的，
不是 Gazebo 物理算出来的。所以只能用来调界面，不能用来验证导航算法。
"""

from __future__ import annotations

import json
import math
import shutil
import threading
import time
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path
from urllib.parse import urlparse

ROOT = Path(__file__).resolve().parent.parent          # indoor_patrol_robot/
WEBAPP = Path(__file__).resolve().parent
STATIC = WEBAPP / "static"
UPLOADS = WEBAPP / "uploads"
MAP_PATH = ROOT / "map.json"

STATE = {
    "map": None,
    "image": None,
    "patrol": None,      # dict: 线程控制
    "log": [],
}
LOCK = threading.Lock()


def load_default_map() -> dict:
    if MAP_PATH.is_file():
        data = json.loads(MAP_PATH.read_text(encoding="utf-8"))
        data.pop("marker_chars", None)
        data["grid"] = [row if isinstance(row, str) else "".join(row) for row in data["grid"]]
        return data
    return {"cols": 20, "rows": 25, "cell_size": 0.5,
            "grid": ["." * 20 for _ in range(25)], "markers": {"起点": [10, 23]}}


def parse_targets(instruction: str, markers: dict) -> list[str]:
    hits = []
    for name in markers:
        if name == "起点":
            continue
        if name in instruction:
            hits.append((instruction.index(name), name))
    hits.sort()
    out = [n for _, n in hits]
    if any(k in instruction for k in ("回起点", "返回", "回到起点", "回家")):
        out.append("起点")
    return out


class Handler(BaseHTTPRequestHandler):
    server_version = "PatrolMock/1.0"

    def log_message(self, fmt, *args):  # 安静一点
        pass

    # ---------- 工具 ----------
    def _json(self, obj, code: int = 200):
        body = json.dumps(obj, ensure_ascii=False).encode("utf-8")
        self.send_response(code)
        self.send_header("Content-Type", "application/json; charset=utf-8")
        self.send_header("Content-Length", str(len(body)))
        self.send_header("Cache-Control", "no-store")
        self.end_headers()
        self.wfile.write(body)

    def _file(self, path: Path, ctype: str):
        if not path.is_file():
            self._json({"error": "not found"}, 404)
            return
        data = path.read_bytes()
        self.send_response(200)
        self.send_header("Content-Type", ctype)
        self.send_header("Content-Length", str(len(data)))
        self.send_header("Cache-Control", "no-store")
        self.end_headers()
        self.wfile.write(data)

    def _body(self) -> bytes:
        n = int(self.headers.get("Content-Length") or 0)
        return self.rfile.read(n) if n else b""

    # ---------- 路由 ----------
    def do_GET(self):
        p = urlparse(self.path).path
        if p in ("/", "/index.html"):
            self._file(STATIC / "index.html", "text/html; charset=utf-8")
        elif p == "/api/status":
            nav = STATE["patrol"]["state"] if STATE["patrol"] else "idle"
            self._json({"mock": True, "gz": False, "gz_ready": False,
                        "bridge": False, "ros": False, "nav": nav,
                        "nav_rc": None, "instruction": "", "ocr": True,
                        "dirty": False, "pose": None,
                        "log": [{"t": 0, "text": x, "cls": ""} for x in STATE["log"][-40:]],
                        "has_map": STATE["map"] is not None})
        elif p == "/api/image":
            self._file(UPLOADS / "plan.png", "image/png")
        elif p == "/api/map":
            self._json(STATE["map"] or load_default_map())
        elif p == "/api/log":
            self._json({"log": [{"t": 0, "text": x, "cls": ""} for x in STATE["log"][-200:]]})
        elif p == "/api/pose_stream":
            self._sse()
        elif p.startswith("/static/"):
            rel = p[len("/static/"):]
            ctype = "application/javascript" if rel.endswith(".js") else \
                    "text/css" if rel.endswith(".css") else "application/octet-stream"
            self._file(STATIC / rel, ctype)
        else:
            self._json({"error": "not found"}, 404)

    def do_POST(self):
        p = urlparse(self.path).path
        if p == "/api/upload":
            self._upload()
        elif p == "/api/map":
            try:
                data = json.loads(self._body().decode("utf-8"))
                data.setdefault("cell_size", 0.5)
                STATE["map"] = data
                self._json({"ok": True})
            except Exception as exc:
                self._json({"error": str(exc)}, 400)
        elif p == "/api/world":
            self._json({"ok": True, "message": "演示模式：不会真的启动 Gazebo"})
        elif p == "/api/gazebo":
            self._json({"ok": True, "gz": False,
                        "message": "演示模式：不会真的启动 Gazebo"}, 200)
        elif p == "/api/patrol":
            self._patrol_start()
        elif p == "/api/stop":
            st = STATE["patrol"]
            if st:
                st["stop"] = True
            self._json({"ok": True})
        else:
            self._json({"error": "not found"}, 404)

    # ---------- 具体处理 ----------
    def _upload(self):
        raw = self._body()
        ctype = self.headers.get("Content-Type", "")
        if "multipart/form-data" not in ctype:
            self._json({"error": "需要 multipart/form-data"}, 400)
            return
        boundary = ctype.split("boundary=")[-1].encode()
        parts = raw.split(b"--" + boundary)
        data = None
        for part in parts:
            if b"filename=" in part and b"\r\n\r\n" in part:
                data = part.split(b"\r\n\r\n", 1)[1].rsplit(b"\r\n", 1)[0]
                break
        if not data:
            self._json({"error": "没有收到图片"}, 400)
            return
        UPLOADS.mkdir(parents=True, exist_ok=True)
        (UPLOADS / "plan.png").write_bytes(data)

        # 演示模式不跑 OCR，直接用仓库里已有的地图，假装是刚识别出来的
        if MAP_PATH.is_file():
            shutil.copy(MAP_PATH, UPLOADS / "map_from_upload.json")
        m = load_default_map()
        STATE["map"] = m
        STATE["log"].append("[mock] 已接收图片，使用示例地图（未跑 OCR）")
        self._json({"ok": True, "map": m, "image_url": "/api/image?v=%d" % time.time()})

    def _patrol_start(self):
        try:
            body = json.loads(self._body().decode("utf-8") or "{}")
        except Exception:
            body = {}
        instruction = str(body.get("instruction") or "")
        m = STATE["map"] or load_default_map()
        targets = parse_targets(instruction, m.get("markers", {}))
        if not targets:
            self._json({"error": "指令里没有识别到任何房间名"}, 400)
            return
        if STATE["patrol"]:
            STATE["patrol"]["stop"] = True
            time.sleep(0.15)
        st = {"state": "running", "stop": False, "targets": targets, "events": []}
        STATE["patrol"] = st
        threading.Thread(target=self._patrol_loop, args=(st, m), daemon=True).start()
        self._json({"ok": True, "job": "mock", "tasks": targets})

    def _patrol_loop(self, st, m):
        """按固定速度沿直线开向各目标。只为了看界面动起来。"""
        markers = m.get("markers", {})
        cell = float(m.get("cell_size", 0.5))
        start = markers.get("起点", [m["cols"] // 2, m["rows"] - 1])
        pose = [(start[0] + 0.5) * cell, (start[1] + 0.5) * cell, -math.pi / 2]
        speed = 0.35
        dt = 0.05
        for i, name in enumerate(st["targets"]):
            goal_cell = markers.get(name)
            if not goal_cell:
                continue
            st["events"].append({"type": "task", "index": i})
            gx, gy = (goal_cell[0] + 0.5) * cell, (goal_cell[1] + 0.5) * cell
            while not st["stop"]:
                dx, dy = gx - pose[0], gy - pose[1]
                dist = math.hypot(dx, dy)
                if dist < 0.10:
                    break
                want = math.atan2(dy, dx)
                err = math.atan2(math.sin(want - pose[2]), math.cos(want - pose[2]))
                w = max(-1.2, min(1.2, 1.8 * err))
                v = 0.0 if abs(err) > 1.0 else min(speed, 1.2 * dist)
                pose[2] += w * dt
                pose[0] += v * math.cos(pose[2]) * dt
                pose[1] += v * math.sin(pose[2]) * dt
                st["events"].append({"type": "pose", "x": pose[0], "y": pose[1],
                                     "yaw": pose[2], "src": "mock"})
                time.sleep(dt)
            if st["stop"]:
                break
        st["events"].append({"type": "task", "index": len(st["targets"]), "done": True})
        st["events"].append({"type": "done", "status": "ok" if not st["stop"] else "stopped"})
        st["state"] = "done"

    def _sse(self):
        self.send_response(200)
        self.send_header("Content-Type", "text/event-stream; charset=utf-8")
        self.send_header("Cache-Control", "no-store")
        self.send_header("Connection", "keep-alive")
        self.end_headers()
        ptr = 0
        try:
            while True:
                st = STATE["patrol"]
                batch = []
                if st:
                    with LOCK:
                        if ptr < len(st["events"]):
                            batch = st["events"][ptr:]
                            ptr = len(st["events"])
                for ev in batch:
                    self.wfile.write(("data: " + json.dumps(ev, ensure_ascii=False) + "\n\n").encode("utf-8"))
                if not batch:
                    self.wfile.write(b": ping\n\n")
                self.wfile.flush()
                time.sleep(0.05 if batch else 1.0)
        except (BrokenPipeError, ConnectionResetError):
            return


def main():
    STATE["map"] = load_default_map()
    UPLOADS.mkdir(parents=True, exist_ok=True)
    src = ROOT / "house.png"
    if src.is_file():
        shutil.copy(src, UPLOADS / "plan.png")
    port = 8000
    print(f"[mock] 演示服务启动： http://127.0.0.1:{port}")
    print("       这是无 ROS 的界面预览，不会跑真实物理。")
    ThreadingHTTPServer(("127.0.0.1", port), Handler).serve_forever()


if __name__ == "__main__":
    main()
