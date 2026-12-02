#!/bin/bash
# ============================================================
# 红熊（Red Panda / STM32H7）固件刷写脚本
#
# 固件布局（H7，1MB Flash / 8 个 128KB 扇区）：
#   0x08000000  bootstub  （bootstub.panda_h7.bin）
#   0x08020000  应用固件  （panda_h7.bin.signed）
#   0x080FFFC0  出厂信息扇区，脚本不会写入
#
# 用法（在项目根目录执行）：
#   ./flash_red_panda.sh              # 检测 DFU 设备并刷写
#   ./flash_red_panda.sh --build      # 先重新编译再刷写
#   ./flash_red_panda.sh --restart    # 把运行中的红熊重启到 DFU 后刷写
#   ./flash_red_panda.sh --dry-run    # 只检查设备和固件，不写入
#   ./flash_red_panda.sh -S <序列号>  # 多台设备时指定 DFU 序列号
#
# 说明：
#   - 需要已安装 dfu-util，且仓库存在 .venv（用于检测设备与校验）
#   - 若提示权限不足（LIBUSB_ERROR_ACCESS），请用 sudo 重新执行
# ============================================================
set -euo pipefail

# 脚本位于项目根目录
PILOT_ROOT=$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)
PANDA_BOARD="$PILOT_ROOT/panda/board"
OBJ_DIR="$PANDA_BOARD/obj"

APP_FW="$OBJ_DIR/panda_h7.bin.signed"
BOOTSTUB_FW="$OBJ_DIR/bootstub.panda_h7.bin"

# H7 的固件写入地址
APP_ADDR="0x08020000"
BOOTSTUB_ADDR="0x08000000:leave"

DO_BUILD=0
DO_RESTART=0
DRY_RUN=0
TARGET_SERIAL=""

usage() {
  sed -n '2,20p' "${BASH_SOURCE[0]}" | sed 's/^# \{0,1\}//'
}

log() {
  echo "[红熊刷写] $*"
}

# 解析命令行参数
while [ $# -gt 0 ]; do
  case "$1" in
    --build) DO_BUILD=1 ;;
    --restart) DO_RESTART=1 ;;
    --dry-run) DRY_RUN=1 ;;
    -S|--serial)
      shift
      TARGET_SERIAL=${1:-}
      if [ -z "$TARGET_SERIAL" ]; then
        echo "错误：-S 需要跟 DFU 序列号" >&2
        exit 2
      fi
      ;;
    -h|--help) usage; exit 0 ;;
    *)
      echo "错误：未知参数 $1" >&2
      usage
      exit 2
      ;;
  esac
  shift
done

# 激活虚拟环境，保证能 import panda
if [ -f "$PILOT_ROOT/.venv/bin/activate" ]; then
  # shellcheck disable=SC1091
  source "$PILOT_ROOT/.venv/bin/activate"
else
  log "警告：未找到 $PILOT_ROOT/.venv，将使用系统 python3"
fi
export PYTHONPATH="$PILOT_ROOT${PYTHONPATH:+:$PYTHONPATH}"

if ! command -v dfu-util >/dev/null 2>&1; then
  echo "错误：未找到 dfu-util，请先安装（sudo apt install dfu-util）" >&2
  exit 1
fi

# 列出处于 STM32 ROM bootloader（DFU）模式的设备序列号
list_dfu_serials() {
  local serials
  serials=$(python3 -c "from panda import PandaDFU; print('\n'.join(PandaDFU.usb_list()))" 2>/dev/null || true)
  if [ -n "$serials" ]; then
    printf '%s\n' "$serials"
    return 0
  fi
  # 兜底：字符串描述符读取失败时直接从 dfu-util 输出里解析
  dfu-util -l 2>/dev/null | sed -n 's/.*\[0483:df11\].*serial="\([^"]*\)".*/\1/p' | sort -u
}

# 校验 DFU 设备确实是 H7 平台（选项字节寄存器地址为 0x5200201C）
check_h7() {
  local info
  info=$(dfu-util -l 2>/dev/null | grep '0483:df11' || true)
  if echo "$info" | grep -q '0x5200201C'; then
    return 0
  fi
  echo "错误：当前 DFU 设备不是 STM32H7 平台，本脚本仅支持红熊（H7）固件" >&2
  echo "      设备描述：$(echo "$info" | head -2)" >&2
  echo "      F4 panda 请使用 panda/board/flash.py 或 dfu_util_f4.sh" >&2
  return 1
}

# 让正在运行的 panda 依次进入 bootstub -> ROM bootloader（DFU）
restart_to_dfu() {
  log "请求设备重启进入 DFU 模式"
  python3 - <<'PY'
from panda import Panda

serials = Panda.list()
if not serials:
  print("没有找到运行中的 panda 设备")
  raise SystemExit(1)

for s in serials:
  p = Panda(serial=s)
  print(f"正在重启 {s} ...")
  p.reset(enter_bootstub=True)   # 应用 -> bootstub
  p.reset(enter_bootloader=True) # bootstub -> ROM bootloader（DFU）
  p.close()
PY
  sleep 2
}

# 刷写单个固件；:leave 收尾时设备会先复位，get_status 报错属正常现象
flash_file() {
  local addr="$1"
  local file="$2"
  local serial="$3"
  local log_file
  log_file=$(mktemp)

  local args=(-d 0483:df11 -a 0 -s "$addr" -D "$file")
  if [ -n "$serial" ]; then
    args+=(-S "$serial")
  fi

  if dfu-util "${args[@]}" >"$log_file" 2>&1; then
    rm -f "$log_file"
    return 0
  fi

  if grep -q "File downloaded successfully" "$log_file"; then
    rm -f "$log_file"
    return 0
  fi

  cat "$log_file" >&2
  if grep -q "LIBUSB_ERROR_ACCESS" "$log_file"; then
    echo "提示：USB 权限不足，请用 sudo 重新执行本脚本" >&2
  fi
  rm -f "$log_file"
  return 1
}

# 刷写完成后读取设备信息，确认应用固件已正常启动
verify_device() {
  python3 - <<'PY'
import time

from panda import Panda

serials = []
deadline = time.time() + 10
while time.time() < deadline:
  serials = Panda.list()
  if serials:
    break
  time.sleep(0.5)

if not serials:
  print("❌ 刷写后未检测到 panda 设备")
  raise SystemExit(1)

for s in serials:
  p = Panda(serial=s)
  try:
    print(f"✅ 设备已启动：{s}")
    print(f"   硬件类型：{int.from_bytes(p.get_type(), 'big')}")
    print(f"   固件版本：{p.get_version()}")
    h = p.can_health(0)
    print("   CAN0 状态：" + ", ".join(f"{k}={h[k]}" for k in
          ("bus_off", "error_warning", "error_passive", "can_speed", "can_data_speed")))
  finally:
    p.close()
PY
}

# ---------------- 主流程 ----------------

# 1. 检查/编译固件
if [ ! -f "$APP_FW" ] || [ ! -f "$BOOTSTUB_FW" ]; then
  DO_BUILD=1
fi

if [ "$DO_BUILD" = "1" ]; then
  log "编译 H7 固件（scons）"
  (cd "$PANDA_BOARD" && scons -u -j"$(nproc)")
fi

for f in "$APP_FW" "$BOOTSTUB_FW"; do
  if [ ! -f "$f" ]; then
    echo "错误：缺少固件文件 $f" >&2
    exit 1
  fi
done

log "应用固件：$APP_FW ($(stat -c%s "$APP_FW") 字节)"
log "bootstub：$BOOTSTUB_FW ($(stat -c%s "$BOOTSTUB_FW") 字节)"
log "版本：$(cat "$OBJ_DIR/version" 2>/dev/null || echo 未知)"

# 2. 查找 DFU 设备
mapfile -t DFU_SERIALS < <(list_dfu_serials)

# 没有 DFU 设备但存在运行中的 panda 时，按需重启进入 DFU
if [ ${#DFU_SERIALS[@]} -eq 0 ] && [ "$DO_RESTART" = "1" ]; then
  restart_to_dfu
  mapfile -t DFU_SERIALS < <(list_dfu_serials)
fi

if [ ${#DFU_SERIALS[@]} -eq 0 ]; then
  echo "错误：未找到处于 DFU 模式的设备" >&2
  echo "      请确认红熊通过 USB 连接，或加 --restart 把运行中的设备重启进 DFU" >&2
  exit 1
fi

log "发现 ${#DFU_SERIALS[@]} 台 DFU 设备：${DFU_SERIALS[*]}"
check_h7

# 3. 执行刷写
for s in "${DFU_SERIALS[@]}"; do
  if [ -n "$TARGET_SERIAL" ] && [ "$s" != "$TARGET_SERIAL" ]; then
    continue
  fi

  if [ "$DRY_RUN" = "1" ]; then
    log "[dry-run] 将刷写 $s：应用固件 -> $APP_ADDR，bootstub -> $BOOTSTUB_ADDR"
    continue
  fi

  log "刷写 $s 的应用固件 -> $APP_ADDR"
  flash_file "$APP_ADDR" "$APP_FW" "$s"

  log "刷写 $s 的 bootstub -> $BOOTSTUB_ADDR"
  flash_file "$BOOTSTUB_ADDR" "$BOOTSTUB_FW" "$s"

  log "$s 刷写完成"
done

if [ "$DRY_RUN" = "1" ]; then
  log "dry-run 结束，未写入任何数据"
  exit 0
fi

# 4. 校验
sleep 1
verify_device
