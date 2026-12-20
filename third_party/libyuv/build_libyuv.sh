#!/usr/bin/env bash
# libyuv 静态库准备脚本：SCons 在检测到静态库缺失时会自动调用。
# 处理顺序：本仓库已有产物 -> 从参考检出复用 -> 本地构建。
# 参考检出需通过 LIBYUV_REFERENCE_DIR 显式指定，脚本不猜测任何机器的默认路径。
# 例：LIBYUV_REFERENCE_DIR=/path/to/other/openpilot scons -u -j$(nproc)
set -euo pipefail

DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"

# 与 SCons 的 arch 命名保持一致：larch64(车机) / Darwin(macOS) / uname -m
ARCH="$(uname -m)"
if [ -f /TICI ]; then
  ARCH="larch64"
else
  case "${OSTYPE:-}" in
    darwin*) ARCH="Darwin" ;;
  esac
fi

LIB="$DIR/$ARCH/lib/libyuv.a"
HEADER="$DIR/include/libyuv/convert.h"

# webcam 需要带 MJPGToNV12 的版本，头文件和静态库必须配套
has_mjpg() {
  [ -f "$1" ] && grep -q "MJPGToNV12" "$1"
}

if [ -f "$LIB" ] && has_mjpg "$HEADER"; then
  echo "[libyuv] $ARCH 静态库已存在，跳过：$LIB"
  exit 0
fi

# 1. 从其他 openpilot 检出复制现成产物，避免联网与 cmake 依赖。
# 只在显式设置 LIBYUV_REFERENCE_DIR 时复用，不猜测任何默认路径。
REF_LIBYUV=""
if [ -n "${LIBYUV_REFERENCE_DIR:-}" ]; then
  if [ -d "$LIBYUV_REFERENCE_DIR/third_party/libyuv" ]; then
    REF_LIBYUV="$LIBYUV_REFERENCE_DIR/third_party/libyuv"
  elif [ -d "$LIBYUV_REFERENCE_DIR" ]; then
    REF_LIBYUV="$LIBYUV_REFERENCE_DIR"
  fi
fi

if [ -n "$REF_LIBYUV" ] && [ -f "$REF_LIBYUV/$ARCH/lib/libyuv.a" ] && has_mjpg "$REF_LIBYUV/include/libyuv/convert.h"; then
  echo "[libyuv] 从参考目录复用：$REF_LIBYUV/$ARCH/lib/libyuv.a"
  mkdir -p "$DIR/$ARCH/lib"
  cp "$REF_LIBYUV/$ARCH/lib/libyuv.a" "$LIB"
  # 头文件只在缺失时补齐，不覆盖仓库里已跟踪的 include
  if [ ! -f "$HEADER" ]; then
    cp -r "$REF_LIBYUV/include" "$DIR/include"
  fi
  echo "[libyuv] 已就绪：$LIB"
  exit 0
fi

# 2. 本地构建，cmake 是 build.sh 的必需依赖
if ! command -v cmake >/dev/null 2>&1; then
  PYTHON="${PYTHON:-$DIR/../../.venv/bin/python}"
  [ -x "$PYTHON" ] || PYTHON="$(command -v python3)"
  echo "[libyuv] 未找到 cmake，尝试安装到 $PYTHON 所在环境..."
  if command -v uv >/dev/null 2>&1; then
    uv pip install --python "$PYTHON" cmake
  else
    "$PYTHON" -m pip install cmake
  fi
  export PATH="$("$PYTHON" -c 'import cmake; print(cmake.CMAKE_BIN_DIR)'):$PATH"
fi

echo "[libyuv] 开始本地构建 $ARCH 版本（首次需要联网拉取 libyuv 源码）"
bash "$DIR/build.sh"

if [ ! -f "$LIB" ]; then
  echo "[libyuv] 构建失败：未生成 $LIB" >&2
  exit 1
fi
echo "[libyuv] 构建完成：$LIB"
