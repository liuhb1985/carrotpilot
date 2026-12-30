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

# panda 通信由 pandad 负责；当前 panda 固件签名已与仓库匹配，不再屏蔽 pandad。
# 若需临时排除 pandad，可外部显式设置 BLOCK。

# 本 checkout 独立的参数目录（想共用一套数据就删掉这行）
export PARAMS_ROOT="$HOME/.comma/params-$(basename "$PILOT_ROOT")"

# 放开 panda 的 USB 权限
sudo chmod -R 777 /dev/bus/usb/* 2>/dev/null

# 设备上的 /data 路径（carrot_man 的 toggle_values.json、tmux.log 等硬编码依赖），
# PC 上补齐这些目录，避免 save_toggle_values / TMUX creation 报错。
sudo mkdir -p /data/media /data/params 2>/dev/null
sudo chown -R "$(id -un):$(id -gn)" /data 2>/dev/null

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
#   1) 优先用随仓库分发的 ./ch347t 二进制
#   2) 二进制缺失或不可执行时，回退到 ch347t.cc 编译的 ./ch347t-src（scons 产物）
# 两者都不存在时保留 ./ch347t，由 manager 报错提示先获取/编译。
SENSORD_DIR="$PILOT_ROOT/openpilot/system/sensord"
if [ -z "${SENSORD_CH347_BIN:-}" ]; then
  if [ -x "$SENSORD_DIR/ch347t" ]; then
    export SENSORD_CH347_BIN="./ch347t"
  elif [ -x "$SENSORD_DIR/ch347t-src" ]; then
    export SENSORD_CH347_BIN="./ch347t-src"
  else
    export SENSORD_CH347_BIN="./ch347t"
  fi
fi
echo "[launch] sensord_ch347 binary: $SENSORD_CH347_BIN"

# 盲区默认共享 usbcamerad 的 wide VisionIPC 流，避免与 wide 摄像头抢占 V4L2。
# 设置 USE_VISION_IPC=0 可回到 camera.json 里的直采路径。
if [ -z "${USE_VISION_IPC:-}" ]; then
  export USE_VISION_IPC=1
fi

# 盲区电子后视镜：需先编译 camera/cam_blindspot（scons camera/cam_blindspot），
# 并准备 camera/yolov5s.onnx；进程由 manager 默认拉起，DISABLE_CAM_BLINDSPOT 可关闭。
# 传绝对路径（by-id）让 camerad 直接打开；USE_CAMPATH 留空，避免数字索引被当成 by-path 名称。
# 默认走 C++ usbcamerad；外部指定 USE_WEBCAM=1 时改走 Python webcamerad，两者互斥。
if [ -n "${USE_WEBCAM:-}" ]; then
  unset USE_USBCAM
  export USE_WEBCAM=1
else
  unset USE_WEBCAM
  export USE_USBCAM=1
fi

# 借鉴 cpv9-pc-dst 的开机后布局守护：默认关闭。
# 启用后只读取主窗实际几何，把日志终端贴到主窗下方并在启动初期短暂置顶；
# 不设置主窗尺寸/全屏，raylib 的分辨率自适应和黑边居中逻辑完全保留。
if [ "${LAYOUT_GUARD:-0}" = "1" ] && command -v wmctrl >/dev/null 2>&1; then
  (
    ui_on_top_seconds="${UI_ON_TOP_SECONDS:-10}"
    elapsed=0
    aligned_ui=""
    release_at=-1
    log_win="${WINDOWID:-}"
    while [ "$elapsed" -lt 40 ]; do
      ui_win=$(wmctrl -l 2>/dev/null | grep -Ei '(^|[[:space:]])UI$|openpilot|MainWindow' \
               | grep -vEi 'code|chrome|firefox' | head -n 1 | cut -d' ' -f1)
      if [ -n "$ui_win" ] && [ "$ui_win" != "$aligned_ui" ]; then
        if [ "$ui_on_top_seconds" -gt 0 ]; then
          wmctrl -i -r "$ui_win" -b add,above 2>/dev/null || true
          wmctrl -i -a "$ui_win" 2>/dev/null || true
          release_at=$((elapsed + ui_on_top_seconds * 2))
        fi
        aligned_ui="$ui_win"
      fi
      if [ -n "$aligned_ui" ] && [ "$release_at" -ge 0 ] && [ "$elapsed" -ge "$release_at" ]; then
        wmctrl -i -r "$aligned_ui" -b remove,above 2>/dev/null || true
        release_at=-1
      fi

      target_y=0
      if [ -n "$ui_win" ]; then
        geom=$(wmctrl -l -G 2>/dev/null | awk -v id="$ui_win" '$1 == id { print; exit }')
        actual_y=$(echo "$geom" | awk '{print $4}')
        actual_h=$(echo "$geom" | awk '{print $6}')
        if [ -n "$actual_y" ] && [ -n "$actual_h" ] && \
           [ "$actual_y" -eq "$actual_y" ] 2>/dev/null && \
           [ "$actual_h" -eq "$actual_h" ] 2>/dev/null; then
          target_y=$((actual_y + actual_h))
        fi
      fi
      if [ -n "$log_win" ] && [ "$target_y" -gt 0 ]; then
        wmctrl -i -r "$log_win" -e 0,0,"$target_y",1280,360 2>/dev/null || true
      fi

      sleep 0.5
      elapsed=$((elapsed + 1))
    done
    if [ -n "$aligned_ui" ]; then
      wmctrl -i -r "$aligned_ui" -b remove,above 2>/dev/null || true
    fi
  ) &
fi

BIG=1 USE_CAMPATH= \
  ROAD_CAM="$ROAD_PATH" \
  WIDE_CAM="$WIDE_PATH" \
  WIDE_ROAD_CAM_PATH="$WIDE_PATH" \
  ROAD_CAM_FRAMERATE="${ROAD_CAM_FRAMERATE:-20}" \
  exec python3 openpilot/system/manager/manager.py
