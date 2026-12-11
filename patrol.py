"""语言指令驱动的室内巡检：主程序。

用法：
    python patrol.py --offline --no-window
    python patrol.py --no-window
    python patrol.py

架构：
    DeepSeek API / 规则解析 → 任务序列 → navigation.drive_to() → RobotBase
    换真机：见 README.md，只需改 LAST LINE 的后端选择。
"""

from __future__ import annotations

import argparse
import csv
import json
import os
import sys
from datetime import datetime
from pathlib import Path

try:
    sys.stdout.reconfigure(encoding="utf-8")
except Exception:
    pass

from grid_map import POSITIONS
from navigation import drive_to

_TARGETS = "、".join(POSITIONS.keys())
_FIRST_TARGET = next((n for n in POSITIONS if "起点" not in n), "起点")
SYSTEM_PROMPT = f"""你是室内巡检指令解析器。只输出 JSON，不要解释。
格式：{{"tasks":[{{"action":"inspect","target":"{_FIRST_TARGET}"}}]}}
action 只能是 inspect 或 goto；target 只能是：{_TARGETS}。
按指令出现顺序排列；提到返回或回到起点时，最后追加 {{"action":"goto","target":"起点"}}。
"""


def parse_rules(text: str) -> list[dict]:
    ordered = []
    for name in POSITIONS:
        if name == "起点":
            continue  # 起点只作为「返回」目标，不作为巡检点
        idx = text.find(name)
        if idx >= 0:
            ordered.append((idx, name))
    ordered.sort()
    tasks = [
        {"action": "inspect", "target": name, "point": POSITIONS[name]}
        for _, name in ordered
    ]
    if any(w in text for w in ("起点", "返回", "回到")):
        tasks.append({"action": "goto", "target": "起点", "point": POSITIONS["起点"]})
    if not tasks:
        first = next((n for n in POSITIONS if "起点" not in n), "起点")
        tasks = [{"action": "inspect", "target": first, "point": POSITIONS[first]}]
    return tasks


def parse_deepseek(text: str) -> list[dict]:
    api_key = os.environ.get("DEEPSEEK_API_KEY")
    if not api_key:
        raise RuntimeError("未设置 DEEPSEEK_API_KEY")
    from openai import OpenAI

    client = OpenAI(api_key=api_key, base_url="https://api.deepseek.com", timeout=30.0)
    response = client.chat.completions.create(
        model="deepseek-flash",
        messages=[
            {"role": "system", "content": SYSTEM_PROMPT},
            {"role": "user", "content": text},
        ],
        response_format={"type": "json_object"},
        max_tokens=300,
    )
    raw = response.choices[0].message.content
    if not raw or not raw.strip():
        raise RuntimeError("DeepSeek 返回空内容（JSON 解析失败），请重试")
    tasks = []
    for item in json.loads(raw).get("tasks", []):
        action, target = item.get("action"), item.get("target")
        if action in ("inspect", "goto") and target in POSITIONS:
            tasks.append(
                {"action": action, "target": target, "point": POSITIONS[target]}
            )
    if not tasks:
        raise RuntimeError("解析结果中没有合法巡检点")
    return tasks


def parse_instruction(text: str, offline: bool) -> tuple[list[dict], str]:
    if offline:
        return parse_rules(text), "关键词规则（离线）"
    try:
        return parse_deepseek(text), "DeepSeek API"
    except Exception as exc:
        print(f"[提示] DeepSeek 不可用：{exc}；已回退到规则解析。")
        return parse_rules(text), "关键词规则（回退）"


def run(args: argparse.Namespace) -> None:
    tasks, parser_name = parse_instruction(args.instruction, args.offline)
    print(f"[解析器] {parser_name}")
    print("[任务序列] " + json.dumps([{"action": t["action"], "target": t["target"]} for t in tasks], ensure_ascii=False))

    # === 唯一的后端选择点：换真机时把这里改成 Ros2Robot() ===
    if args.backend == "sim":
        from sim_robot import SimRobot

        robot = SimRobot(window=not args.no_window)
    else:
        from ros2_robot import Ros2Robot

        robot = Ros2Robot()

    log_dir = Path(__file__).resolve().parent / "logs"
    log_dir.mkdir(exist_ok=True)
    log_file = log_dir / f"patrol_{datetime.now():%Y%m%d_%H%M%S}.csv"
    records = []

    try:
        for task in tasks:
            pose = robot.get_pose()
            print(f"[导航] ({pose.x:.2f}, {pose.y:.2f}) -> {task['target']} {task['point']}")
            arrived, steps, elapsed = drive_to(
                robot,
                task["point"],
                render_cb=(lambda tgt: robot.render(tgt)) if not args.no_window else None,
            )
            if not arrived:
                print(f"[失败] 未能到达 {task['target']}")
                status = "未到达"
            elif task["action"] == "inspect":
                status = robot.get_sensor_status(task["target"]) or "已到达，待人工确认"
            else:
                status = "已返回起点"
            print(f"[{task['action']}] {task['target']} -> {status}（{steps} 步 / {elapsed:.1f}s）")
            records.append(
                {
                    "时间": datetime.now().isoformat(timespec="seconds"),
                    "任务": task["action"],
                    "巡检点": task["target"],
                    "位姿": f"{robot.get_pose().x:.2f},{robot.get_pose().y:.2f}",
                    "状态": status,
                }
            )
        with log_file.open("w", newline="", encoding="utf-8-sig") as fh:
            writer = csv.DictWriter(fh, fieldnames=["时间", "任务", "巡检点", "位姿", "状态"])
            writer.writeheader()
            writer.writerows(records)
        print(f"[日志] {log_file}")
        print(f"[完成] 共 {len(records)} 条记录")
    finally:
        robot.close()


def main() -> None:
    parser = argparse.ArgumentParser(description="语言指令驱动的室内巡检（真机就绪架构）")
    _cfg_path = Path(__file__).resolve().parent / "config.json"
    _cfg = {}
    if _cfg_path.is_file():
        try:
            _cfg = json.loads(_cfg_path.read_text(encoding="utf-8"))
        except Exception as exc:
            print(f"[警告] 读取 config.json 失败：{exc}")
    _rooms = [n for n in POSITIONS if "起点" not in n][:2]
    _fallback = "先去" + "巡检，再去".join(_rooms) + "巡检，最后回到起点"
    _cfg_instruction = _cfg.get("instruction")
    if _cfg_instruction and not any(n in _cfg_instruction for n in POSITIONS if "起点" not in n):
        _cfg_instruction = None
    _default_instruction = _cfg_instruction or _fallback
    parser.add_argument("--instruction", default=_default_instruction)
    parser.add_argument("--offline", action="store_true", help="跳过 DeepSeek，用关键词规则")
    parser.add_argument("--no-window", action="store_true", help="不打开可视化窗口")
    parser.add_argument("--backend", choices=["sim", "ros2"], default="sim", help="仿真或真机后端")
    run(parser.parse_args())


if __name__ == "__main__":
    main()
