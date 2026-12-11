#!/usr/bin/env python3
"""生成"带房间中文名的地板贴图"，供 Gazebo 俯视时看清客厅/厨房/卧室/卫生间。

用法（Windows，需 Pillow）：
    python make_labels.py

产物（写到本目录 labels/）：
    floor_labels.png   不透明地板贴图（地板底色 + 房间淡色块 + 黑色中文名）
    floor_labels.mtl   OBJ 材质文件（map_Kd 指向上面那张 PNG）
    floor_labels.obj   一块 10 x 12.5 m 的水平四边形，UV 与贴图一一对应

为什么不用 SDF 的 <material><script>（之前两版的做法）：
    gz-sim 8 对 OGRE 材质脚本的支持很不稳，<script><uri> 即使写成目录也
    可能被静默忽略，退化成一整块默认材质 —— 表现就是"地板被糊住、字看不见"。
    改用带贴图的 OBJ 网格：贴图由 assimp 在加载模型时按 MTL 解析，
    走的是 Gazebo 加载普通 3D 模型的标准通路，是本环境最可靠的做法。

若换户型图，重跑本脚本 + gen_gazebo_world.py 即可刷新标注。
"""

from __future__ import annotations

import json
from pathlib import Path

from PIL import Image, ImageDraw, ImageFont

HERE = Path(__file__).resolve().parent
MAP_PATH = HERE.parent / "map.json"
LABEL_DIR = HERE / "labels"

PX_PER_M = 100          # 贴图分辨率：每米 100 像素
FLOOR_RGB = (236, 232, 224)   # 地板底色（暖浅灰）
TEXT_RGB = (25, 25, 30)       # 房间名字色
DISC_ALPHA = 70               # 房间淡色块透明度
LABEL_DY_M = 0.42             # 房间名相对房间中心上移（世界 +Y），躲开彩色圆点

FONT_CANDIDATES = [
    Path("C:/Windows/Fonts/simhei.ttf"),   # Windows 黑体
    Path("C:/Windows/Fonts/msyh.ttc"),     # 微软雅黑
    Path("/usr/share/fonts/truetype/wqy/wqy-zenhei.ttc"),  # Linux 文泉驿
    Path("/usr/share/fonts/truetype/dejavu/DejaVuSans.ttf"),
]

MTL = """newmtl floor_labels
Ka 1.000 1.000 1.000
Kd 1.000 1.000 1.000
Ks 0.000 0.000 0.000
d 1.0
illum 1
map_Kd floor_labels.png
"""


def load_font(size: int) -> ImageFont.FreeTypeFont:
    for p in FONT_CANDIDATES:
        if p.is_file():
            return ImageFont.truetype(str(p), size)
    return ImageFont.load_default()


def main() -> None:
    data = json.loads(MAP_PATH.read_text(encoding="utf-8"))
    cell = float(data.get("cell_size", 0.5))
    cols = int(data.get("cols", len(data["grid"][0])))
    rows = int(data.get("rows", len(data["grid"])))
    markers: dict[str, list[int]] = data.get("markers", {})

    w_m, h_m = cols * cell, rows * cell
    w_px, h_px = int(w_m * PX_PER_M), int(h_m * PX_PER_M)

    # 世界坐标 -> 贴图像素。
    # 约定（必须与 gen_gazebo_world.py 的相机 yaw=+90° 匹配）：
    #   贴图 u（横向）  <- 世界 +X
    #   贴图 v（向上）  <- 世界 +Y
    # 所以在俯视图里，贴图"横"是世界的 X、"竖"是世界的 Y，字才不会是躺着的。
    def to_px(wx: float, wy: float) -> tuple[int, int]:
        return int(wx * PX_PER_M), int((h_m - wy) * PX_PER_M)

    img = Image.new("RGBA", (w_px, h_px), (*FLOOR_RGB, 255))
    draw = ImageDraw.Draw(img)

    # 1) 每个房间画一个淡色圆斑，俯视时一眼看出"这里是个房间"
    r = int(0.45 * PX_PER_M)
    for name, (col, row) in markers.items():
        wx, wy = (col + 0.5) * cell, (row + 0.5) * cell
        px, py = to_px(wx, wy)
        tint = (255, 255, 255, DISC_ALPHA) if name == "起点" else (120, 150, 170, DISC_ALPHA)
        draw.ellipse([px - r, py - r, px + r, py + r], fill=tint)

    # 2) 房间名：黑字，按房间宽度自动缩字号，过长则换行（如"卫生间2"）
    for name in markers:
        if name == "起点":
            continue  # 起点用绿色圆点标识，不写字避免压住小车
        col, row = markers[name]
        wx, wy = (col + 0.5) * cell, (row + 0.5) * cell + LABEL_DY_M
        cx, cy = to_px(wx, wy)

        size = 50
        font = load_font(size)
        bbox = draw.textbbox((0, 0), name, font=font)
        tw = bbox[2] - bbox[0]
        max_w = int(1.45 * PX_PER_M)          # 单行最宽 1.45 m，避免压到墙上
        while tw > max_w and size > 24:
            size -= 3
            font = load_font(size)
            bbox = draw.textbbox((0, 0), name, font=font)
            tw = bbox[2] - bbox[0]
        th = bbox[3] - bbox[1]

        # 轻微白色描边底，保证压在墙线/色块上也可读
        pad = 6
        draw.rounded_rectangle(
            [cx - tw // 2 - pad, cy - th // 2 - pad,
             cx + tw // 2 + pad, cy + th // 2 + pad],
            radius=8, fill=(255, 255, 255, 210),
        )
        draw.text((cx - tw // 2 - bbox[0], cy - th // 2 - bbox[1]), name,
                  font=font, fill=(*TEXT_RGB, 255))

    LABEL_DIR.mkdir(parents=True, exist_ok=True)
    img.convert("RGB").save(LABEL_DIR / "floor_labels.png")
    (LABEL_DIR / "floor_labels.mtl").write_text(MTL, encoding="utf-8")

    # 3) 一块正好覆盖房子的水平四边形（世界坐标 0..W, 0..H）
    #    显式给法线 vn，避免部分引擎在缺法线时把面渲染成黑/透明。
    obj = f"""# 房间名地板贴图（由 make_labels.py 自动生成）
mtllib floor_labels.mtl
o floor_labels
v 0.000000 0.000000 0.000000
v {w_m:.6f} 0.000000 0.000000
v {w_m:.6f} {h_m:.6f} 0.000000
v 0.000000 {h_m:.6f} 0.000000
vt 0.000000 0.000000
vt 1.000000 0.000000
vt 1.000000 1.000000
vt 0.000000 1.000000
vn 0.000000 0.000000 1.000000
usemtl floor_labels
s off
f 1/1/1 2/2/1 3/3/1 4/4/1
"""
    (LABEL_DIR / "floor_labels.obj").write_text(obj, encoding="utf-8")

    print(f"[OK] 地板贴图: {LABEL_DIR / 'floor_labels.png'} ({w_px}x{h_px} px, {w_m:.1f}x{h_m:.1f} m)")
    print(f"[OK] 网格模型: {LABEL_DIR / 'floor_labels.obj'} + floor_labels.mtl")
    print(f"     已标注房间: {', '.join(n for n in markers if n != '起点')}")


if __name__ == "__main__":
    main()
