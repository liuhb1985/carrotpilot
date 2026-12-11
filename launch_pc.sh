#!/usr/bin/env bash
# PC 启动脚本（开发机用）
#
# 与设备启动脚本 launch_chffrplus.sh 的区别：
#   1. 固定车型、不查 panda 固件（和 tools/sim/launch_openpilot.sh 一致）
#   2. 用 USB 摄像头（webcamerad），不是设备自带相机
#   3. 每套 checkout 用独立的 Params 目录：manager 启动时会删掉本版本
#      params_keys.h 里没有的键（openpilot/common/params.cc clearAll），
#      两个版本共用一套数据会互相删设置
#   4. 前台运行 manager，Ctrl+C（SIGINT）能传到它
#
# 首次运行参数目录是空的，想继承旧设置：
#   mkdir -p "$HOME/.comma/params-<目录名>/d"
#   cp -a "$(realpath "$HOME/.comma/params/d")/." "$HOME/.comma/params-<目录名>/d/"
set -u

# 进入脚本所在目录（不依赖文件夹名）
PILOT_ROOT="$(cd "$(dirname "$(readlink -f "$0")")" && pwd)"
cd "$PILOT_ROOT" || exit 1
export PILOT_ROOT

# 固定车型 + 跳过 panda 固件查询
export FINGERPRINT="HYUNDAI_SANTA_FE"
export SKIP_FW_QUERY="1"

# 本 checkout 独立的参数目录（想共用一套数据就删掉这行）
export PARAMS_ROOT="$HOME/.comma/params-$(basename "$PILOT_ROOT")"

# 放开 panda 的 USB 权限
sudo chmod -R 777 /dev/bus/usb/* 2>/dev/null

source .venv/bin/activate || { echo "缺少 .venv，先运行 tools/op.sh setup" >&2; exit 1; }

# 冷启动时 amdgpu/OpenCL(kfd+amdocl) 还没完全就绪，modeld 的 tinygrad CL 初始化会卡住；
# 先做一次有上限的预热，等 OpenCL 能枚举设备后再拉起 manager。
if command -v clinfo >/dev/null 2>&1; then
  if timeout 30 clinfo -l >/dev/null 2>&1; then
    echo "[launch] OpenCL ready"
  else
    echo "[launch] OpenCL warm-up timed out, continuing"
  fi
fi

# 摄像头按 USB 设备名字自动识别（参考 cpv9-pc-dst）：
#   长焦/road = /dev/v4l/by-id 名字含 RYS_RGB
#   广角/wide = /dev/v4l/by-id 名字含 LRCP_500W
# 名字片段可用 ROAD_CAM_NAME / WIDE_CAM_NAME 覆盖；也可直接用 ROAD_CAM / WIDE_CAM
# 显式指定设备路径。不再按 PCI 总线号写死，插拔 USB 口后无需改脚本。
find_cam_by_name() {
  local name="$1"
  local path
  path=$(ls /dev/v4l/by-id/*"${name}"*video-index0 2>/dev/null | head -n 1)
  if [ -n "$path" ] && [ -L "$path" ]; then
    echo "$path"
  fi
}

ROAD_CAM_NAME="${ROAD_CAM_NAME:-RYS_RGB}"
WIDE_CAM_NAME="${WIDE_CAM_NAME:-LRCP_500W}"
ROAD_PATH="${ROAD_CAM:-$(find_cam_by_name "$ROAD_CAM_NAME")}"
WIDE_PATH="${WIDE_CAM:-$(find_cam_by_name "$WIDE_CAM_NAME")}"

if [ -n "$ROAD_PATH" ]; then
  echo "[launch] Road camera: $ROAD_PATH ($(readlink -f "$ROAD_PATH" 2>/dev/null))"
else
  echo "[launch] WARN: road camera not found by name '$ROAD_CAM_NAME'" >&2
fi
if [ -n "$WIDE_PATH" ]; then
  echo "[launch] Wide camera: $WIDE_PATH ($(readlink -f "$WIDE_PATH" 2>/dev/null))"
else
  echo "[launch] WARN: wide camera not found by name '$WIDE_CAM_NAME'" >&2
fi

# CH347 sensord 可执行文件选择：
#   0) 尊重外部显式设置的 SENSORD_CH347_BIN
#   1) 优先用 ch347t.cc 编译的 ./ch347t-src（长期主线）
#   2) src 尚未编译或不可执行时，回退到随仓库分发的 ./ch347t
# 两者都不存在时保留 ./ch347t-src，由 manager 报错提示先编译。
SENSORD_DIR="$PILOT_ROOT/openpilot/system/sensord"
if [ -z "${SENSORD_CH347_BIN:-}" ]; then
  if [ -x "$SENSORD_DIR/ch347t-src" ]; then
    export SENSORD_CH347_BIN="./ch347t-src"
  elif [ -x "$SENSORD_DIR/ch347t" ]; then
    export SENSORD_CH347_BIN="./ch347t"
  else
    export SENSORD_CH347_BIN="./ch347t-src"
  fi
fi
echo "[launch] sensord_ch347 binary: $SENSORD_CH347_BIN"

# 盲区电子后视镜：需先编译 camera/cam_blindspot（scons camera/cam_blindspot），
# 摄像头路径见 camera/camera.json；进程由 manager 默认拉起，无需额外环境变量。
# 传绝对路径（by-id）让 camerad 直接打开；USE_CAMPATH 留空，避免数字索引被当成 by-path 名称。
# 默认走 C++ usbcamerad；外部指定 USE_WEBCAM=1 时改走 Python webcamerad，两者互斥。
if [ -n "${USE_WEBCAM:-}" ]; then
  unset USE_USBCAM
  export USE_WEBCAM=1
else
  unset USE_WEBCAM
  export USE_USBCAM=1
fi

BIG=1 USE_CAMPATH= \
  ROAD_CAM="$ROAD_PATH" \
  WIDE_CAM="$WIDE_PATH" \
  WIDE_ROAD_CAM_PATH="$WIDE_PATH" \
  ROAD_CAM_FRAMERATE="${ROAD_CAM_FRAMERATE:-20}" \
  exec python3 openpilot/system/manager/manager.py
