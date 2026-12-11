"""户型图自动识别 -> 栅格地图（自动生成本版 map.json）。

原理：
1. 墙体：黑像素 + 横竖长线形态学提取（家具/文字/尺寸线因线段短被滤掉）。
2. 房间名：RapidOCR 中文识别，取房间名文字框的中心作为房间标记点。
3. 输出 map.json（与 map_builder.py 格式一致），可直接被 patrol.py 使用。

局限：
- 门洞、弧线、斜墙可能识别不全；家具密集处可能有零星误检。
- 生成后建议用 build_map.bat 打开核对，必要时微调几格。

OCR 是可选的：没装 rapidocr（或 onnxruntime 起不来）时会跳过房间名识别，
照样输出墙体地图，房间名到网页上手动加。

用法：双击 auto_map.bat，或：
    python auto_map.py house.png
"""

from __future__ import annotations

import json
import math
import sys
from pathlib import Path

import cv2
import numpy as np

ROOT = Path(__file__).resolve().parent
ROOM_WORDS = ["阳台", "厨房", "卧室", "卫生间", "客厅", "餐厅", "书房", "玄关", "主卧", "次卧", "儿童房", "储物间"]


class OcrUnavailable(RuntimeError):
    """OCR 依赖不可用（没装 rapidocr，或 onnxruntime 缺失/加载失败）。"""


def _last_line(exc: BaseException) -> str:
    """异常里最有信息量的那行（ModuleNotFoundError 的最后一行最直观）。"""
    text = str(exc).strip()
    if not text:
        return type(exc).__name__
    return text.splitlines()[-1].strip()[:160]


def detect_walls(image_path: Path, cols: int) -> tuple[list[str], float, float, float, float]:
    """返回 (栅格墙列表, x_offset, y_offset, cell_w, cell_h)，坐标单位为原图像素。"""
    img = cv2.imread(str(image_path))
    gray = cv2.cvtColor(img, cv2.COLOR_BGR2GRAY)
    h_img, w_img = gray.shape

    # 1) 找户型图主体：用长直线形态学把墙体连成几个大块，
    #    取所有「够大」的连通块的并集包围盒（避免只取到单面墙）
    _, bw = cv2.threshold(gray, 110, 255, cv2.THRESH_BINARY_INV)
    hk0 = cv2.getStructuringElement(cv2.MORPH_RECT, (28, 1))
    vk0 = cv2.getStructuringElement(cv2.MORPH_RECT, (1, 28))
    skeleton = cv2.bitwise_or(
        cv2.morphologyEx(bw, cv2.MORPH_OPEN, hk0),
        cv2.morphologyEx(bw, cv2.MORPH_OPEN, vk0),
    )
    close = cv2.morphologyEx(skeleton, cv2.MORPH_CLOSE, cv2.getStructuringElement(cv2.MORPH_RECT, (15, 15)))
    contours, _ = cv2.findContours(close, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
    boxes = [cv2.boundingRect(c) for c in contours if cv2.contourArea(c) > 500]
    if not boxes:
        raise RuntimeError("未检测到户型图主体")
    xs = [bx for bx, by, bw_, bh in boxes]
    ys = [by for bx, by, bw_, bh in boxes]
    xes = [bx + bw_ for bx, by, bw_, bh in boxes]
    yes = [by + bh for bx, by, bw_, bh in boxes]
    x, y = min(xs), min(ys)
    w, h = max(xes) - x, max(yes) - y

    # 2) 在主体内提取横竖长直线（墙体）
    roi = bw[y:y + h, x:x + w]
    hk = cv2.getStructuringElement(cv2.MORPH_RECT, (28, 1))
    vk = cv2.getStructuringElement(cv2.MORPH_RECT, (1, 28))
    hlines = cv2.morphologyEx(roi, cv2.MORPH_OPEN, hk)
    vlines = cv2.morphologyEx(roi, cv2.MORPH_OPEN, vk)
    wall = cv2.bitwise_or(hlines, vlines)
    wall = cv2.dilate(wall, cv2.getStructuringElement(cv2.MORPH_RECT, (3, 3)), iterations=1)

    # 3) 收缩到目标列数，按比例取每格黑像素密度判定是否墙
    cell_w = w / cols
    rows = max(1, round(h / cell_w))
    cell_h = h / rows
    grid = []
    for r in range(rows):
        row = ""
        for c in range(cols):
            x0, x1 = int(c * cell_w), int((c + 1) * cell_w)
            y0, y1 = int(r * cell_h), int((r + 1) * cell_h)
            patch = wall[y0:y1, x0:x1]
            density = patch.sum() / 255 / max(1, patch.size)
            # 墙体是细长线：只要格子内有足够墙像素即判为墙
            row += "#" if density > 0.14 else "."
        grid.append(row)
    return grid, float(x), float(y), float(cell_w), float(cell_h)


def detect_rooms(image_path: Path, x0: float, y0: float, cell_w: float, cell_h: float, cols: int, rows: int) -> dict[str, list[int]]:
    """用 OCR 识别房间名，文字框中心映射到栅格。

    依赖缺失时抛 OcrUnavailable，由调用方决定降级（不是致命错误）。
    """
    try:
        from rapidocr_onnxruntime import RapidOCR
    except Exception as exc:          # 缺包、缺 onnxruntime、DLL 加载失败都走这里
        raise OcrUnavailable(_last_line(exc)) from exc

    try:
        engine = RapidOCR()
        result, _ = engine(str(image_path))
    except Exception as exc:          # 模型文件缺失、推理失败等
        raise OcrUnavailable(_last_line(exc)) from exc
    found: dict[str, list[int]] = {}
    for item in result or []:
        text = str(item[1]).strip()
        word = next((w for w in ROOM_WORDS if w in text), None)
        if not word:
            continue
        box = item[0]
        cx = sum(float(p[0]) for p in box) / len(box)
        cy = sum(float(p[1]) for p in box) / len(box)
        cell = (int((cx - x0) / cell_w), int((cy - y0) / cell_h))
        if not (0 <= cell[0] < cols and 0 <= cell[1] < rows):
            continue
        name = word
        if name in found:
            # 同名房间（如两个卫生间）自动加序号
            i = 2
            while f"{word}{i}" in found:
                i += 1
            name = f"{word}{i}"
        found[name] = [cell[0], cell[1]]
    return found


def main() -> None:
    image = ROOT / (sys.argv[1] if len(sys.argv) > 1 else "house.png")
    image = image.resolve()
    if not image.is_file():
        raise SystemExit(f"找不到图片：{image}")
    cfg_path = ROOT / "config.json"
    cfg = json.loads(cfg_path.read_text(encoding="utf-8")) if cfg_path.is_file() else {}
    cols = int(cfg.get("cols", 20))
    cell_size = float(cfg.get("cell_size", 0.5))

    print("[1/3] 识别墙体...")
    grid, x0, y0, cw, ch = detect_walls(image, cols)
    rows = len(grid)

    print("[2/3] 识别房间名...")
    ocr_state = "ok"
    markers: dict[str, list[int]] = {}
    try:
        markers = detect_rooms(image, x0, y0, cw, ch, cols, rows)
    except OcrUnavailable as exc:
        ocr_state = "missing"
        print(f"[警告] 跳过房间名识别（OCR 不可用：{exc}）")
        print("       墙体已识别，房间名可在网页上手动添加；想自动识别先跑：")
        print("       bash webapp/setup_deps.sh")
        print("       或：sudo apt install -y python3-opencv && "
              "python3 -m pip install --break-system-packages rapidocr-onnxruntime")
    except Exception as exc:              # noqa: BLE001
        ocr_state = "error"
        print(f"[警告] 房间名识别出错（{type(exc).__name__}: {exc}），继续输出墙体地图")
    if ocr_state == "ok" and not markers:
        ocr_state = "empty"

    # 起点：取地图底部中间的可通行格（入户门通常在下方），没有则取左上角空白格
    mid_c = cols // 2
    start = None
    for r in range(rows - 1, -1, -1):
        for c in range(mid_c - 2, mid_c + 3):
            if 0 <= c < cols and grid[r][c] == ".":
                start = (c, r)
                break
        if start:
            break
    if start is None:
        start = next(
            ((c, r) for r, row in enumerate(grid) for c, ch_ in enumerate(row) if ch_ == "."),
            (0, 0),
        )
    markers = {"起点": list(start), **markers}

    # 写入标记字符，并强制标记格可通行
    chars = {}
    for i, name in enumerate(markers):
        chars[name] = "S" if i == 0 else chr(ord("A") + i - 1)
        c, r = markers[name]
        if 0 <= r < rows and 0 <= c < cols and grid[r][c] == "#":
            grid[r] = grid[r][:c] + "." + grid[r][c + 1 :]
        if 0 <= r < rows and 0 <= c < cols:
            grid[r] = grid[r][:c] + chars[name] + grid[r][c + 1 :]

    payload = {
        "image": str(image),
        "cols": cols,
        "rows": rows,
        "cell_size": cell_size,
        "grid": grid,
        "markers": markers,
        "marker_chars": chars,
        "auto_generated": True,
        "ocr": ocr_state,
    }
    out = ROOT / "map.json"
    out.write_text(json.dumps(payload, ensure_ascii=False, indent=2), encoding="utf-8")
    print(f"[3/3] 已保存 {out}")

    rooms = [n for n in markers if n != "起点"]
    if rooms:
        print(f"      栅格 {cols}x{rows}，房间 {len(rooms)} 个：{'、'.join(rooms)}")
    else:
        print(f"      栅格 {cols}x{rows}，房间：没有识别到")
        print("      → 没关系：网页第二步右侧输入房间名 → 点「新增」→ 在图上点一格放置")
    if ocr_state != "ok":
        print(f"      （房间名未自动识别：ocr={ocr_state}，见上面的警告）")
    print("      提示：可双击 build_map.bat 打开核对，微调少量格子")


if __name__ == "__main__":
    main()
