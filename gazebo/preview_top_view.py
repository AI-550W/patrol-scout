#!/usr/bin/env python3
"""生成"预期俯视图"预览：把墙体/地标/小车叠在地板贴图上，像素对齐。

用途：Gazebo 里渲染出来的画面应当和这张图基本一致（朝向、房间名位置）。
若不一致，说明相机 yaw 或贴图方向有问题，拿这张图对照即可一眼看出。

用法：python preview_top_view.py
产物：gazebo/preview_top_view.png
"""

from __future__ import annotations

import json
from pathlib import Path

from PIL import Image, ImageDraw

HERE = Path(__file__).resolve().parent
MAP_PATH = HERE.parent / "map.json"
PX_PER_M = 100


def main() -> None:
    data = json.loads(MAP_PATH.read_text(encoding="utf-8"))
    cell = float(data.get("cell_size", 0.5))
    grid = [str(r) for r in data["grid"]]
    cols = int(data.get("cols", len(grid[0])))
    rows = int(data.get("rows", len(grid)))
    markers = data.get("markers", {})
    w_m, h_m = cols * cell, rows * cell

    base = Image.open(HERE / "labels" / "floor_labels.png").convert("RGBA")
    draw = ImageDraw.Draw(base, "RGBA")

    # 屏幕映射：贴图横 = 世界 X（向右），贴图竖 = 世界 Y（向上）
    def px(wx: float, wy: float) -> tuple[float, float]:
        return wx * PX_PER_M, (h_m - wy) * PX_PER_M

    # 墙体：一格一格填，和 gen_gazebo_world.py 的 cell -> (col=x, row=y) 一致
    for r, line in enumerate(grid):
        for c in range(min(cols, len(line))):
            if line[c] != "#":
                continue
            x0, y0 = px(c * cell, (r + 1) * cell)
            x1, y1 = px((c + 1) * cell, r * cell)
            draw.rectangle([x0, y0, x1, y1], fill=(176, 180, 186, 255),
                           outline=(150, 154, 160, 255))

    # 小车：0.30 x 0.22 的车身，朝向 +X（在屏幕上朝上）
    sx, sy = (markers["起点"][0] + 0.5) * cell, (markers["起点"][1] + 0.5) * cell
    cx, cy = px(sx, sy)
    hw, hh = 0.15 * PX_PER_M, 0.11 * PX_PER_M   # 半宽(世界X) / 半高(世界Y)
    draw.rectangle([cx - hw, cy - hh, cx + hw, cy + hh], fill=(230, 40, 40, 255))

    out = HERE / "preview_top_view.png"
    base.convert("RGB").save(out)
    print(f"[OK] 预期俯视图: {out}  ({base.width}x{base.height} px, "
          f"{w_m:.1f}x{h_m:.1f} m, 屏幕上方=世界+Y, 右方=世界+X)")


if __name__ == "__main__":
    main()
