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

# PC 上 panda 固件签名常与本版本不匹配，pandad 会尝试 DFU 恢复并因 DFU
# 设备 serial 不可读而无限循环刷屏；PC 开发模式跳过 pandad（与 SKIP_FW_QUERY 一致）。
# 实车跑连时取消下面这行注释的 BLOCK，让 pandad 自动刷写匹配固件并连接 panda。
# export BLOCK="${BLOCK:+$BLOCK,}pandad"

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

# 预编译 webcam camerad 的路径模式判定：只要环境里存在 USE_CAMPATH（即使值为空串或 0）
# 就进入 PCI_PATH 模式，把 ROAD_CAM 拼成 /dev/v4l/by-path/<ROAD_CAM>；只有完全不设置
# USE_CAMPATH 才是 VIDEO_NUMBER 模式（ROAD_CAM=2 -> /dev/video2，wide 支持绝对路径）。
# 因此下面必须 unset USE_CAMPATH（不能写成 USE_CAMPATH= 或 USE_CAMPATH=0）。
unset USE_CAMPATH

# 保持现有模式：把设备解析成 /dev/videoN，road 传纯数字索引（如 2 -> video2，RYS_RGB 长焦主用），
# wide 传 /dev/videoN 绝对路径。
resolve_video_node() {
  local resolved
  resolved=$(readlink -f "$1" 2>/dev/null || true)
  case "$resolved" in
    /dev/video[0-9]*) echo "$resolved" ;;
    *) echo "$1" ;;
  esac
}
ROAD_VIDEO="$(resolve_video_node "$ROAD_PATH")"
WIDE_VIDEO="$(resolve_video_node "$WIDE_PATH")"
ROAD_INDEX="${ROAD_VIDEO#/dev/video}"
echo "[launch] camerad ROAD_CAM=$ROAD_INDEX ($ROAD_VIDEO), WIDE_ROAD_CAM_PATH=$WIDE_VIDEO"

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

# 盲区默认共享 usbcamerad 的 wide VisionIPC 流，避免与 wide 摄像头抢占 V4L2。
# 设置 USE_VISION_IPC=0 可回到 camera.json 里的直采路径。
if [ -z "${USE_VISION_IPC:-}" ]; then
  export USE_VISION_IPC=1
fi

# 盲区电子后视镜：需先编译 camera/cam_blindspot（scons camera/cam_blindspot），
# 并准备 camera/yolov5s.onnx；进程由 manager 默认拉起，DISABLE_CAM_BLINDSPOT 可关闭。
# 传绝对路径（by-id）让 camerad 直接打开；USE_CAMPATH 必须 unset（见上），空值也会被当成 PCI_PATH。
# 默认走 C++ usbcamerad；外部指定 USE_WEBCAM=1 时改走 Python webcamerad，两者互斥。
if [ -n "${USE_WEBCAM:-}" ]; then
  unset USE_USBCAM
  export USE_WEBCAM=1
else
  unset USE_WEBCAM
  export USE_USBCAM=1
fi

# -----------------------------------------------------------------------------
# 三窗平铺布局（参考 cpv9-pc-dst start_carrotpilot_with_layout.sh）：
#   顶行   ：主界面 UI 窗口（占满屏幕宽度，高度按 UI 2:1 设计比例由 SCALE 决定）
#   底行左 ：盲区窗口 cam_blindspot 的 "All Cameras"（16:9，填满底行高度）
#   底行右 ：当前终端日志窗口（填满剩余空间）
# 依赖 X11 下的 wmctrl（可选 xprop/xrandr）。LAYOUT_GUARD=0 可完全关闭平铺，
# 关闭时保持原来的行为（UI 默认 SCALE=0.75，不做任何窗口搬运）。
# -----------------------------------------------------------------------------
detect_screen_size() {
  local geom="" w="" h=""
  if command -v xrandr >/dev/null 2>&1; then
    # xrandr: "Screen 0: ... current 2048 x 1536, maximum ..."
    geom=$(xrandr --current 2>/dev/null | awk '/ current /{for(i=1;i<=NF;i++) if($i=="current"){print $(i+1), $(i+3); exit}}')
  fi
  if [ -z "$geom" ] && command -v xdpyinfo >/dev/null 2>&1; then
    # xdpyinfo: "dimensions:    2048x1536 pixels (...)"
    geom=$(xdpyinfo 2>/dev/null | awk '/dimensions:/{gsub("x"," "); print $2, $3; exit}')
  fi
  w=${geom%% *}
  h=${geom##* }
  case "$w" in ''|*[!0-9]*) w=2048 ;; esac
  case "$h" in ''|*[!0-9]*) h=1536 ;; esac
  echo "$w $h"
}

LAYOUT_GUARD="${LAYOUT_GUARD:-1}"
TILE_ENABLED=0
SCREEN_W=2048
SCREEN_H=1536
if [ "$LAYOUT_GUARD" = "1" ] && command -v wmctrl >/dev/null 2>&1; then
  TILE_ENABLED=1
  read -r SCREEN_W SCREEN_H <<EOF
$(detect_screen_size)
EOF
  echo "[launch] tiled layout enabled, screen ${SCREEN_W}x${SCREEN_H}"
fi

# 主界面默认窗口化（不铺满屏幕，可看到下方平铺的盲区/日志画面）：
#   FULLSCREEN=1 可强制全屏；SCALE 可缩放窗口尺寸；PCFullscreen 参数不再强制全屏。
#   平铺启用且用户未显式指定 SCALE 时，按屏幕宽度自动算缩放让 UI 占满顶行
#   （2048x1536 -> SCALE≈0.9481，UI 2048x1024，底行剩 512 给盲区+日志）。
if [ -z "${SCALE:-}" ]; then
  if [ "$TILE_ENABLED" = "1" ]; then
    SCALE=$(awk -v w="$SCREEN_W" -v h="$SCREEN_H" \
      'BEGIN { s1=w/2160.0; s2=(h*0.70)/1080.0; s=(s1<s2)?s1:s2; if (s>1.0) s=1.0; if (s<0.30) s=0.30; printf "%.4f", s }')
  else
    SCALE=0.75
  fi
fi
export SCALE

# 给当前终端起个固定标题，方便布局守护按标题兜底定位日志窗口
if [ -t 1 ]; then
  printf '\033]0;CarrotPilot Log\007' 2>/dev/null || true
fi

if [ "$TILE_ENABLED" = "1" ]; then
  (
    set +e
    guard_seconds="${LAYOUT_GUARD_SECONDS:-60}"
    ui_on_top_seconds="${UI_ON_TOP_SECONDS:-10}"
    elapsed=0
    stable=0
    release_at=-1
    aligned_ui=""
    aligned_cam=""
    aligned_term=""
    log_win="${WINDOWID:-}"

    find_ui_win() {
      wmctrl -l 2>/dev/null | grep -Ei '(^|[[:space:]])UI$|openpilot|MainWindow' \
        | grep -vEi 'code|chrome|firefox|terminal' | head -n 1 | cut -d' ' -f1
    }
    find_cam_win() {
      wmctrl -l 2>/dev/null | grep -Ei 'All Cameras' \
        | grep -vEi 'code|chrome|firefox' | head -n 1 | cut -d' ' -f1
    }
    resolve_term_win() {
      if [ -n "${log_win:-}" ] && wmctrl -l 2>/dev/null | awk '{print $1}' | grep -qx "$log_win"; then
        echo "$log_win"
        return
      fi
      # 优先沿进程树向上找终端窗口（配合 _NET_WM_PID）
      local pid=$$
      local id=""
      while [ "$pid" -gt 1 ]; do
        id=$(wmctrl -lp 2>/dev/null | awk -v p="$pid" '$3 == p {print $1; exit}')
        if [ -n "$id" ]; then
          echo "$id"
          return
        fi
        pid=$(ps -o ppid= -p "$pid" 2>/dev/null | tr -d ' ')
        case "$pid" in ''|*[!0-9]*) break ;; esac
      done
      # 兜底按标题匹配
      wmctrl -l 2>/dev/null | grep -Ei 'Log Window|CarrotPilot Log|terminal|gnome-terminal|konsole|xterm|alacritty|kitty|bash|zsh' \
        | grep -vEi 'code|chrome|firefox' | head -n 1 | cut -d' ' -f1
    }
    win_geom() {
      wmctrl -l -G 2>/dev/null | awk -v id="$1" '$1 == id {print $3, $4, $5, $6; exit}'
    }
    undecorate() {
      # 去掉标题栏/边框：wmctrl 支持因 WM 而异，同时设置 _MOTIF_WM_HINTS 兜底
      wmctrl -i -r "$1" -b remove,fullscreen,maximized_horz,maximized_vert,decorations 2>/dev/null
      if command -v xprop >/dev/null 2>&1; then
        xprop -id "$1" -f _MOTIF_WM_HINTS 32c -set _MOTIF_WM_HINTS "0x2, 0x0, 0x0, 0x0, 0x0" 2>/dev/null
      fi
      return 0
    }
    set_geom() { # $1=id $2=x $3=y $4=w $5=h；几何已一致返回 1，改变返回 0
      local cur
      cur=$(win_geom "$1")
      [ "$cur" = "$2 $3 $4 $5" ] && return 1
      wmctrl -i -r "$1" -e 0,"$2","$3","$4","$5" 2>/dev/null
      return 0
    }

    # UI 窗口尺寸由 raylib 的 SCALE 决定（渲染纹理固定为 scaled 尺寸，外部拉大只会在
    # 右侧/底部留黑），这里只负责搬运；UI 尚未出现时先用预期高度算底行起点。
    expected_ui_h=$(awk -v s="${SCALE:-0.75}" 'BEGIN { v=int(1080*s); if (v%2!=0) v+=1; print v }')

    while [ "$elapsed" -lt $((guard_seconds * 2)) ]; do
      ui_win=$(find_ui_win)
      ui_x=""
      ui_y=""
      ui_w=""
      ui_h=""
      if [ -n "$ui_win" ]; then
        if [ "$ui_win" != "$aligned_ui" ]; then
          undecorate "$ui_win"
          if [ "$ui_on_top_seconds" -gt 0 ]; then
            wmctrl -i -r "$ui_win" -b add,above 2>/dev/null
            wmctrl -i -a "$ui_win" 2>/dev/null
            release_at=$((elapsed + ui_on_top_seconds * 2))
          fi
          aligned_ui="$ui_win"
        fi
        ui_geom=$(win_geom "$ui_win")
        ui_x=$(echo "$ui_geom" | awk '{print $1}')
        ui_y=$(echo "$ui_geom" | awk '{print $2}')
        ui_w=$(echo "$ui_geom" | awk '{print $3}')
        ui_h=$(echo "$ui_geom" | awk '{print $4}')
        if [ -n "$ui_x" ] && [ -n "$ui_y" ] && [ -n "$ui_w" ] && [ -n "$ui_h" ]; then
          if set_geom "$ui_win" 0 0 "$ui_w" "$ui_h"; then
            echo "[layout] UI -> 0,0 ${ui_w}x${ui_h}"
          fi
        fi
      fi

      if [ -n "$aligned_ui" ] && [ "$release_at" -ge 0 ] && [ "$elapsed" -ge "$release_at" ]; then
        wmctrl -i -r "$aligned_ui" -b remove,above 2>/dev/null
        release_at=-1
      fi

      # 底行起始 Y：以 UI 实际底边为准，UI 尚未出现时用预期高度
      target_y=$expected_ui_h
      if [ -n "${ui_y:-}" ] && [ -n "${ui_h:-}" ]; then
        target_y=$((ui_y + ui_h))
      fi
      strip_h=$((SCREEN_H - target_y))
      if [ "$strip_h" -ge 120 ]; then
        cam_h=$strip_h
        cam_w=$((cam_h * 16 / 9))
        max_cam_w=$((SCREEN_W / 2))
        if [ "$cam_w" -gt "$max_cam_w" ]; then
          # 宽度受限时按 16:9 反算高度，避免窗口内出现黑边
          cam_w=$((max_cam_w / 2 * 2))
          cam_h=$((cam_w * 9 / 16))
          cam_h=$((cam_h / 2 * 2))
        else
          cam_w=$((cam_w / 2 * 2))
        fi
        term_x=$cam_w
        term_w=$((SCREEN_W - term_x))
        term_h=$strip_h

        cam_win=$(find_cam_win)
        if [ -n "$cam_win" ]; then
          if [ "$cam_win" != "$aligned_cam" ]; then
            undecorate "$cam_win"
            aligned_cam="$cam_win"
          fi
          if set_geom "$cam_win" 0 "$target_y" "$cam_w" "$cam_h"; then
            echo "[layout] blindspot -> 0,${target_y} ${cam_w}x${cam_h}"
          fi
        fi

        term_win=$(resolve_term_win)
        if [ -n "$term_win" ]; then
          if [ "$term_win" != "$aligned_term" ]; then
            undecorate "$term_win"
            aligned_term="$term_win"
          fi
          if set_geom "$term_win" "$term_x" "$target_y" "$term_w" "$term_h"; then
            echo "[layout] terminal -> ${term_x},${target_y} ${term_w}x${term_h}"
          fi
        fi
      fi

      # 三个窗口都对上且置顶已解除后，连续稳定若干轮再退出
      if [ -n "$aligned_ui" ] && [ -n "$aligned_cam" ] && [ -n "$aligned_term" ] && [ "$release_at" -lt 0 ]; then
        stable=$((stable + 1))
        [ "$stable" -ge 4 ] && break
      else
        stable=0
      fi

      sleep 0.5
      elapsed=$((elapsed + 1))
    done

    if [ -n "$aligned_ui" ]; then
      wmctrl -i -r "$aligned_ui" -b remove,above 2>/dev/null
    fi
    echo "[layout] tiled layout guard finished"
  ) &
fi

# 主界面默认窗口化（不铺满屏幕，可看到下方平铺的盲区/日志画面）：
#   FULLSCREEN=1 可强制全屏；PCFullscreen 参数不再强制全屏（SCALE 已在前面算好）。
export FULLSCREEN="${FULLSCREEN:-0}"

# 盲区画面默认保持真实左右方向；BLINDSPOT_MIRROR=1 可恢复电子后视镜镜像。
export BLINDSPOT_MIRROR="${BLINDSPOT_MIRROR:-0}"

BIG=1 \
  ROAD_CAM="$ROAD_INDEX" \
  WIDE_CAM="$WIDE_VIDEO" \
  WIDE_ROAD_CAM_PATH="$WIDE_VIDEO" \
  ROAD_CAM_FRAMERATE="${ROAD_CAM_FRAMERATE:-20}" \
  exec python3 openpilot/system/manager/manager.py
