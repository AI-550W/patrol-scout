"""仿真后端：差分轮机器人 + pygame 可视化。

实现 RobotBase 接口，因此上层导航代码与真机完全一致。
"""

from __future__ import annotations

import math
import random

from robot_base import Pose, RobotBase
from grid_map import GRID, MARKERS, W, H, CELL_SIZE, to_world, to_cell, is_free

COLORS = {"#": "#9CA3AF", ".": "#F3F4F6"}
_MARKER_COLORS = ["#93C5FD", "#86EFAC", "#FCD34D", "#F9A8D4", "#C4B5FD", "#FDBA74"]
for _i, _ch in enumerate(MARKERS):
    COLORS[_ch] = _MARKER_COLORS[_i % len(_MARKER_COLORS)]


class SimRobot(RobotBase):
    def __init__(self, window: bool = True, cell_px: int = 64, seed: int = 2026):
        start_name = next((n for n in MARKERS.values() if "起点" in n), "起点")
        start_ch = next((c for c, n in MARKERS.items() if n == start_name), None)
        start_cell = next(
            (
                (x, y)
                for y, row in enumerate(GRID)
                for x, ch in enumerate(row)
                if ch == start_ch
            ),
            (0, 0),
        )
        sx, sy = to_world(start_cell)
        self._pose = Pose(sx, sy, 0.0)
        self._v = 0.0
        self._w = 0.0
        self._rng = random.Random(seed)
        self._trail: list[tuple[float, float]] = [(sx, sy)]
        self._window = window
        self._pygame = None
        self._screen = None
        self._clock = None
        self._cell_px = cell_px
        if window:
            self._init_window()

    def _init_window(self) -> None:
        import pygame

        pygame.init()
        self._pygame = pygame
        self._screen = pygame.display.set_mode((W * self._cell_px, H * self._cell_px))
        pygame.display.set_caption("室内巡检 - 仿真后端（差分轮运动学）")
        self._clock = pygame.time.Clock()

    def get_pose(self) -> Pose:
        return self._pose

    def set_velocity(self, v: float, w: float) -> None:
        self._v = max(-0.5, min(0.5, v))
        self._w = max(-2.0, min(2.0, w))

    def step(self, dt: float) -> None:
        p = self._pose
        new_yaw = p.yaw + self._w * dt
        nx = p.x + self._v * math.cos(new_yaw) * dt
        ny = p.y + self._v * math.sin(new_yaw) * dt
        if is_free(*to_cell((nx, ny))):
            self._pose = Pose(nx, ny, new_yaw)
            self._trail.append((nx, ny))
        else:
            # 撞墙：停止平移，仅保留转向能力
            self._pose = Pose(p.x, p.y, new_yaw)

    def get_sensor_status(self, target: str) -> str:
        return self._rng.choices(
            ["正常", "异常：温度偏高", "异常：门禁未关"], weights=[7, 2, 1]
        )[0]

    def close(self) -> None:
        self._v = self._w = 0.0
        if self._pygame:
            self._pygame.quit()

    def render(self, target: tuple[float, float] | None = None, fps: int = 30) -> None:
        if not self._window:
            return
        p = self._pygame
        for event in p.event.get():
            if event.type == p.QUIT:
                p.quit()
                raise SystemExit(0)
        c = self._cell_px
        self._screen.fill("white")
        for y, row in enumerate(GRID):
            for x, ch in enumerate(row):
                p.draw.rect(self._screen, COLORS.get(ch, "#F3F4F6"), (x * c, y * c, c - 2, c - 2))
                if ch in MARKERS and "起点" not in MARKERS[ch]:
                    p.draw.circle(self._screen, "#854F0B", (x * c + c // 2, y * c + c // 2), 6)
        if target:
            tx, ty = target
            p.draw.rect(self._screen, "#BA7517", (int(tx / CELL_SIZE * c) + 6, int(ty / CELL_SIZE * c) + 6, c - 14, c - 14), 2)
        for wx, wy in self._trail[::2]:
            p.draw.circle(self._screen, "#F0997B", (int(wx / CELL_SIZE * c), int(wy / CELL_SIZE * c)), 2)
        rx, ry = int(self._pose.x / CELL_SIZE * c), int(self._pose.y / CELL_SIZE * c)
        p.draw.circle(self._screen, "#DC2626", (rx, ry), 10)
        hx = rx + 16 * math.cos(self._pose.yaw)
        hy = ry + 16 * math.sin(self._pose.yaw)
        p.draw.line(self._screen, "#7F1D1D", (rx, ry), (hx, hy), 3)
        p.display.flip()
        self._clock.tick(fps)
