"""把 map.json + config.json 转成浏览器 3D 场景用的 scene_data.js。

用法：双击 gen_web3d.bat，或 python gen_web3d.py
每次用 auto_map.py 重新识别户型图后，运行本脚本更新 3D 场景。
"""
from __future__ import annotations

import json
from pathlib import Path

BASE = Path(__file__).resolve().parent
WEB = BASE / "web3d"


def main() -> None:
    map_path = BASE / "map.json"
    if not map_path.is_file():
        raise SystemExit("未找到 map.json，请先运行 auto_map.bat 生成地图")
    data_map = json.loads(map_path.read_text(encoding="utf-8"))

    cfg = {}
    cfg_path = BASE / "config.json"
    if cfg_path.is_file():
        cfg = json.loads(cfg_path.read_text(encoding="utf-8"))

    scene = {
        "cols": int(data_map["cols"]),
        "rows": int(data_map["rows"]),
        "cell": float(data_map.get("cell_size", 0.5)),
        "grid": [str(row) for row in data_map["grid"]],
        "markers": {
            str(name): [int(cell[0]), int(cell[1])]
            for name, cell in data_map.get("markers", {}).items()
        },
        "instruction": cfg.get("instruction", ""),
    }

    WEB.mkdir(exist_ok=True)
    out = WEB / "scene_data.js"
    out.write_text(
        "window.SCENE_DATA = "
        + json.dumps(scene, ensure_ascii=False, indent=2)
        + ";\n",
        encoding="utf-8",
    )
    rooms = [n for n in scene["markers"] if n != "起点"]
    print(f"[OK] 已生成 {out}")
    print(f"     地图 {scene['cols']}×{scene['rows']}，房间 {len(rooms)} 个：{'、'.join(rooms)}")


if __name__ == "__main__":
    main()
