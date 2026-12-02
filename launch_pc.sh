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
export FINGERPRINT="HONDA_ACCORD"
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

# 备选：按 USB 插口路径指定相机（设备号不随插拔变化）。
# USE_CAMPATH 模式按 /dev/v4l/by-path/<值> 打开；也可用 ROAD_CAM_PATH/WIDE_ROAD_CAM_PATH
# 传绝对设备路径（优先级更高），与 camerad.cc 的解析逻辑一致。
# 盲区电子后视镜：需先编译 camera/cam_blindspot（scons camera/cam_blindspot），
# 摄像头路径见 camera/camera.json；进程由 manager 默认拉起，无需额外环境变量。
BIG=1 USE_USBCAM=1 USE_CAMPATH=1 \
  ROAD_CAM=pci-0000:c4:00.3-usb-0:1.1.1:1.0-video-index0 \
  WIDE_CAM=pci-0000:c6:00.4-usb-0:1.2:1.0-video-index0 \
  exec python3 openpilot/system/manager/manager.py

# 前台运行系统管理器（exec），保证 Ctrl+C 直接传给 manager 使其正常退出
# SCALE=1 USE_WEBCAM=1 BIG=1 ROAD_CAM=0 \
#   exec python3 openpilot/system/manager/manager.py
