#!/bin/bash
# ============================================================
# 红熊（panda）进入 DFU 模式脚本
#
# 作用：把运行中的红熊/ panda 依次切到 bootstub -> STM32 ROM bootloader(DFU)
#       之后即可用 dfu-util 或 ./flash_red_panda.sh 刷写固件
#
# 用法（在项目根目录执行）：
#   ./enter_dfu.sh                 # 所有正在运行的 panda 进入 DFU
#   ./enter_dfu.sh -S <序列号>     # 只让指定的 panda 进入 DFU
#
# 说明：
#   - 需要仓库 .venv（用于通过 USB 发送重启请求）
#   - 设备已经处于 DFU 时会直接提示，不会重复操作
#   - 若提示权限不足（LIBUSB_ERROR_ACCESS），请用 sudo 重新执行
# ============================================================
set -euo pipefail

# 脚本位于项目根目录
PILOT_ROOT=$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)

WAIT_TIMEOUT_S=10
TARGET_SERIAL=""

usage() {
  sed -n '2,16p' "${BASH_SOURCE[0]}" | sed 's/^# \{0,1\}//'
}

log() {
  echo "[进入 DFU] $*"
}

while [ $# -gt 0 ]; do
  case "$1" in
    -S|--serial)
      shift
      TARGET_SERIAL=${1:-}
      if [ -z "$TARGET_SERIAL" ]; then
        echo "错误：-S 需要跟 panda 序列号" >&2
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

# 输出当前处于 DFU 模式的设备信息（无设备时输出为空）
dfu_info() {
  dfu-util -l 2>/dev/null | grep '0483:df11' || true
}

# 等待 DFU 设备枚举出来，最多 WAIT_TIMEOUT_S 秒
wait_for_dfu() {
  local waited=0
  while [ "$waited" -lt $((WAIT_TIMEOUT_S * 2)) ]; do
    if [ -n "$(dfu_info)" ]; then
      return 0
    fi
    sleep 0.5
    waited=$((waited + 1))
  done
  return 1
}

# 打印 DFU 设备摘要（内部 Flash 扇区数量 / 选项字节地址可用于判断平台）
print_dfu_summary() {
  local info
  info=$(dfu_info)
  echo "$info" | while IFS= read -r line; do
    local name
    name=$(echo "$line" | sed -n 's/.*name="\([^"]*\)".*/\1/p')
    local serial
    serial=$(echo "$line" | sed -n 's/.*serial="\([^"]*\)".*/\1/p')
    case "$name" in
      @Internal*) log "内部 Flash：$name（DFU 序列号 $serial）" ;;
      @Option*)   log "选项字节：$name" ;;
    esac
  done
}

# ---------------- 主流程 ----------------

# 1. 已经在 DFU 就直接返回
if [ -n "$(dfu_info)" ]; then
  log "设备已在 DFU 模式，无需操作"
  print_dfu_summary
  exit 0
fi

# 2. 找到运行中的 panda，发送重启请求
log "查找运行中的 panda 设备"
python3 - "$TARGET_SERIAL" <<'PY'
import sys

from panda import Panda

target = sys.argv[1] if len(sys.argv) > 1 else ""

serials = Panda.list()
if target:
  serials = [s for s in serials if s == target]

if not serials:
  print("没有找到匹配的运行中 panda（可能已处于 DFU，或未连接）")
  raise SystemExit(1)

print(f"找到 {len(serials)} 台运行中的 panda：{serials}")
for s in serials:
  p = Panda(serial=s)
  try:
    # 第一步：应用固件 -> bootstub；第二步：bootstub -> ROM bootloader（DFU）
    p.reset(enter_bootstub=True)
    p.reset(enter_bootloader=True)
    print(f"{s} 已请求进入 DFU")
  finally:
    p.close()
PY

# 3. 等待并确认 DFU 枚举
if ! wait_for_dfu; then
  echo "错误：${WAIT_TIMEOUT_S}s 内未检测到 DFU 设备" >&2
  echo "      请检查 USB 连接，或重新插拔后重试" >&2
  exit 1
fi

log "已进入 DFU 模式"
print_dfu_summary
log "可执行 ./flash_red_panda.sh 刷写固件"
