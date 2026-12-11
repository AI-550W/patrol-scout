"""栅格地图与 A* 寻路。

优先加载 map.json（由 map_builder.py 从户型图标注生成）；
不存在时使用内置的 9x4 示例地图。
单位：格子坐标；真实尺度由 CELL_SIZE（米/格）换算。
"""

from __future__ import annotations

import heapq
import json
from pathlib import Path

CELL_SIZE = 0.5
GRID = [
    "S..#....A",
    "....#....",
    ".#..#....",
    "C......B.",
]
MARKERS = {"S": "起点", "A": "会议室", "B": "机房", "C": "配电室"}

_map_file = Path(__file__).resolve().parent / "map.json"
if _map_file.is_file():
    try:
        _data = json.loads(_map_file.read_text(encoding="utf-8"))
        CELL_SIZE = float(_data.get("cell_size", CELL_SIZE))
        GRID = [str(r) for r in _data["grid"]]
        _chars = _data.get("marker_chars", {})
        _cells = _data.get("markers", {})
        MARKERS = {
            _chars.get(name, "S" if name == "起点" else chr(ord("A") + i)): name
            for i, (name, _cell) in enumerate(_cells.items())
        }
        for name, cell in _cells.items():
            x, y = int(cell[0]), int(cell[1])
            if 0 <= y < len(GRID) and 0 <= x < len(GRID[y]):
                ch = next((c for c, n in MARKERS.items() if n == name), None)
                if ch:
                    GRID[y] = GRID[y][:x] + ch + GRID[y][x + 1 :]
    except Exception as exc:
        print(f"[警告] 读取 map.json 失败，使用内置地图：{exc}")

W, H = len(GRID[0]), len(GRID)


def is_free(x: int, y: int) -> bool:
    return 0 <= x < W and 0 <= y < H and GRID[y][x] != "#"


def to_world(cell: tuple[int, int]) -> tuple[float, float]:
    """格子坐标 -> 世界坐标（米），取格子中心。"""
    return ((cell[0] + 0.5) * CELL_SIZE, (cell[1] + 0.5) * CELL_SIZE)


def to_cell(world: tuple[float, float]) -> tuple[int, int]:
    return (int(world[0] / CELL_SIZE), int(world[1] / CELL_SIZE))


POSITIONS = {
    MARKERS[ch]: to_world((x, y))
    for y, row in enumerate(GRID)
    for x, ch in enumerate(row)
    if ch in MARKERS
}


def astar(
    start: tuple[float, float], goal: tuple[float, float]
) -> list[tuple[float, float]] | None:
    """A* 寻路，输入输出均为世界坐标（米）。返回路点列表（不含起点）。"""
    s, g = to_cell(start), to_cell(goal)
    if not is_free(*s) or not is_free(*g):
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
            if not is_free(*nxt):
                continue
            # 转弯代价：鼓励走直线，减少真机频繁转向
            turn_penalty = 0.0
            if nxt in prev:
                p = prev[nxt]
                if p != cur:
                    turn_penalty = 0.15
            new_dist = dist[cur] + 1 + turn_penalty
            if new_dist < dist.get(nxt, float("inf")):
                dist[nxt] = new_dist
                prev[nxt] = cur
                h = abs(nxt[0] - g[0]) + abs(nxt[1] - g[1])
                heapq.heappush(frontier, (new_dist + h, nxt))

    if g not in dist:
        return None
    cells: list[tuple[int, int]] = []
    node = g
    while node != s:
        cells.append(node)
        node = prev[node]
    cells.reverse()
    return [to_world(c) for c in cells]
