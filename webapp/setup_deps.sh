#!/bin/bash
# 一次装齐「户型图自动识别」需要的 Python 依赖（在 Ubuntu / WSL 里跑）
#
# 用法：
#   bash webapp/setup_deps.sh
#
# 装的是两样东西：
#   python3-opencv           识别墙体（必需）
#   rapidocr-onnxruntime     识别房间名（可选，装不上也能用，房间名手动加）
#
# 都是幂等的：已经装好就跳过，不会重复下载。

set -u
PY="${PY:-python3}"

echo "=============================================="
echo " 户型图识别依赖安装"
echo "=============================================="

if ! command -v "$PY" >/dev/null 2>&1; then
  echo "[错误] 找不到 $PY，先装 Python 3：sudo apt install -y python3 python3-pip"
  exit 1
fi
echo "[信息] 使用 $($PY -V 2>&1)"

SUDO=""
if [ "$(id -u)" -ne 0 ]; then SUDO="sudo"; fi

# ---------- 1) OpenCV：识别墙体必需 ----------
if $PY -c "import cv2" >/dev/null 2>&1; then
  echo "[跳过] opencv 已安装（$($PY -c 'import cv2;print(cv2.__version__)' 2>/dev/null)）"
else
  echo "[1/2] 安装 python3-opencv ..."
  if $SUDO apt-get install -y python3-opencv; then
    echo "[完成] opencv 装好了"
  else
    echo "[警告] apt 装 opencv 失败。可以试："
    echo "        sudo apt-get update && sudo apt-get install -y python3-opencv"
    echo "        或：$PY -m pip install --break-system-packages opencv-python-headless"
  fi
fi

# ---------- 2) RapidOCR：识别房间名（可选） ----------
if $PY -c "import rapidocr_onnxruntime" >/dev/null 2>&1; then
  echo "[跳过] rapidocr 已安装"
else
  echo "[2/2] 安装 rapidocr-onnxruntime（约 100MB，优先用清华镜像）..."
  if ! $PY -m pip --version >/dev/null 2>&1; then
    echo "[信息] 先装 pip ..."
    $SUDO apt-get install -y python3-pip
  fi

  # 依次尝试：默认源 → 清华镜像；带/不带 --break-system-packages（PEP 668）
  ok=0
  for MIRROR in "" "-i https://pypi.tuna.tsinghua.edu.cn/simple"; do
    for FLAG in "--break-system-packages" ""; do
      # shellcheck disable=SC2086
      if $PY -m pip install -q $FLAG $MIRROR rapidocr-onnxruntime 2>/dev/null; then
        ok=1; break 2
      fi
    done
  done

  if [ "$ok" = "1" ] && $PY -c "import rapidocr_onnxruntime" >/dev/null 2>&1; then
    echo "[完成] rapidocr 装好了"
  else
    echo "[警告] rapidocr 没装上（这不影响主体功能）"
    echo "       手动试一次：$PY -m pip install --break-system-packages -i https://pypi.tuna.tsinghua.edu.cn/simple rapidocr-onnxruntime"
    echo "       装不上也没关系：房间名在网页第二步手动添加即可"
  fi
fi

# ---------- 3) 体检 ----------
echo "----------------------------------------------"
$PY - <<'EOF'
import importlib
for mod, need in (("cv2", "识别墙体"), ("rapidocr_onnxruntime", "识别房间名")):
    try:
        importlib.import_module(mod)
        print(f"[OK]   {mod:<22} {need}")
    except Exception as exc:              # noqa: BLE001
        print(f"[缺]   {mod:<22} {need} —— {type(exc).__name__}: {exc}")
EOF
echo "----------------------------------------------"
echo "体检完成后重启服务：bash webapp/run_webapp.sh"
echo "（房间名识别仍不可用也行，网页上手动加房间名即可）"
