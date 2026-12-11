"""户型图 -> 栅格地图标注工具。

用法：
    python map_builder.py 户型图.png --rooms 主卧,次卧,客厅,厨房,卫生间
    python map_builder.py 户型图.png --rooms 主卧,客厅 --cols 24 --cell-size 0.4

操作：
    左键单击：切换墙 / 空地
    右键单击：按顺序放置标记（起点 -> 房间1 -> 房间2 ...）
    数字键 0-9：把当前鼠标所在格子指定为「起点 / 第1个房间 / ...」
    Enter：保存 map.json 并退出
    Esc：不保存退出
"""

from __future__ import annotations

import argparse
import json
import math
from pathlib import Path

import pygame

WALL = "#"
FREE = "."
PALETTE = [
    (220, 38, 38),
    (37, 99, 235),
    (22, 163, 74),
    (234, 88, 12),
    (147, 51, 234),
    (13, 148, 136),
    (202, 138, 4),
    (225, 29, 72),
    (100, 116, 139),
    (79, 70, 229),
]


def _load_config() -> dict:
    path = Path(__file__).resolve().parent / "config.json"
    if path.is_file():
        try:
            return json.loads(path.read_text(encoding="utf-8"))
        except Exception as exc:
            print(f"[警告] 读取 config.json 失败：{exc}")
    return {}


def main() -> None:
    cfg = _load_config()
    parser = argparse.ArgumentParser(description="把户型图标注成仿真栅格地图")
    parser.add_argument("image", help="户型图路径（png/jpg）")
    parser.add_argument(
        "--rooms",
        default=",".join(cfg.get("rooms", ["主卧", "次卧", "客厅", "厨房", "卫生间"])),
        help="房间名，逗号分隔；默认读 config.json",
    )
    parser.add_argument("--cols", type=int, default=cfg.get("cols", 20), help="横向格子数，越大越精细")
    parser.add_argument("--cell-size", type=float, default=cfg.get("cell_size", 0.5), help="每格实际米数")
    parser.add_argument("--out", default=cfg.get("out", "map.json"), help="输出 json 路径")
    args = parser.parse_args()

    image_path = Path(args.image).resolve()
    if not image_path.is_file():
        raise SystemExit(f"找不到图片：{image_path}")

    rooms = [r.strip() for r in args.rooms.split(",") if r.strip()]
    names = ["起点"] + rooms
    marker_chars = {name: ("S" if i == 0 else chr(ord("A") + i - 1)) for i, name in enumerate(names)}

    pygame.init()
    img = pygame.image.load(str(image_path))
    max_w, max_h = 1000, 700
    scale = min(max_w / img.get_width(), max_h / img.get_height())
    disp = pygame.transform.smoothscale(img, (int(img.get_width() * scale), int(img.get_height() * scale)))
    win_w, win_h = disp.get_size()
    screen = pygame.display.set_mode((win_w, win_h))
    disp = disp.convert()
    pygame.display.set_caption("户型图标注：左键墙/空地，数字键放标记，Enter保存")

    cell_px = win_w / args.cols
    rows = max(1, math.ceil(win_h / cell_px))
    cols = args.cols
    grid = [[FREE for _ in range(cols)] for _ in range(rows)]
    markers: dict[str, tuple[int, int]] = {}
    next_marker = 0
    font = pygame.font.Font(None, 22)
    clock = pygame.time.Clock()

    def draw() -> None:
        screen.blit(disp, (0, 0))
        shade = pygame.Surface((win_w, win_h), pygame.SRCALPHA)
        shade.fill((255, 255, 255, 120))
        screen.blit(shade, (0, 0))
        for x in range(1, cols):
            pygame.draw.line(screen, (150, 150, 150), (x * cell_px, 0), (x * cell_px, win_h), 1)
        for y in range(1, rows):
            pygame.draw.line(screen, (150, 150, 150), (0, y * cell_px), (win_w, y * cell_px), 1)
        for y, row in enumerate(grid):
            for x, cell in enumerate(row):
                if cell == WALL:
                    pygame.draw.rect(screen, (90, 90, 90), (x * cell_px, y * cell_px, cell_px, cell_px))
        for i, name in enumerate(names):
            if name in markers:
                x, y = markers[name]
                color = PALETTE[i % len(PALETTE)]
                pygame.draw.circle(
                    screen,
                    color,
                    (int((x + 0.5) * cell_px), int((y + 0.5) * cell_px)),
                    max(6, int(cell_px / 3)),
                )
        tip = font.render(
            f"左键:墙/空地  右键/数字:标记({names[next_marker % len(names)]})  Enter:保存  Esc:退出",
            True,
            (20, 20, 20),
        )
        screen.blit(tip, (10, 10))
        pygame.display.flip()

    def place(idx: int, cell: tuple[int, int]) -> None:
        nonlocal next_marker
        x, y = cell
        if not (0 <= x < cols and 0 <= y < rows):
            return
        grid[y][x] = FREE
        markers[names[idx]] = (x, y)
        next_marker = (idx + 1) % len(names)

    running = True
    while running:
        clock.tick(30)
        draw()
        for event in pygame.event.get():
            if event.type == pygame.QUIT:
                running = False
            elif event.type == pygame.KEYDOWN:
                if event.key == pygame.K_RETURN:
                    out = Path(args.out)
                    if not out.is_absolute():
                        out = Path(__file__).resolve().parent / out
                    payload = {
                        "image": str(image_path),
                        "cols": cols,
                        "rows": rows,
                        "cell_size": args.cell_size,
                        "grid": ["".join(r) for r in grid],
                        "markers": {name: list(cell) for name, cell in markers.items()},
                        "marker_chars": marker_chars,
                    }
                    out.write_text(json.dumps(payload, ensure_ascii=False, indent=2), encoding="utf-8")
                    print(f"[保存] {out}")
                    print("[标记] " + ", ".join(f"{k}={v}" for k, v in markers.items()))
                    running = False
                elif event.key == pygame.K_ESCAPE:
                    running = False
                elif pygame.K_0 <= event.key <= pygame.K_9:
                    idx = event.key - pygame.K_0
                    if idx < len(names):
                        mx, my = pygame.mouse.get_pos()
                        place(idx, (int(mx / cell_px), int(my / cell_px)))
            elif event.type == pygame.MOUSEBUTTONDOWN:
                mx, my = pygame.mouse.get_pos()
                cell = (int(mx / cell_px), int(my / cell_px))
                x, y = cell
                if not (0 <= x < cols and 0 <= y < rows):
                    continue
                if event.button == 1:
                    grid[y][x] = WALL if grid[y][x] == FREE else FREE
                elif event.button == 3:
                    place(next_marker % len(names), cell)
    pygame.quit()


if __name__ == "__main__":
    main()
