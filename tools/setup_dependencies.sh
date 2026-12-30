#!/usr/bin/env bash
set -e

DIR="$( cd "$( dirname "${BASH_SOURCE[0]}" )" >/dev/null && pwd )"
ROOT="$(git -C "$DIR" rev-parse --show-toplevel)"

function retry() {
  local attempts=$1
  shift
  for i in $(seq 1 "$attempts"); do
    if "$@"; then
      return 0
    fi
    if [ "$i" -lt "$attempts" ]; then
      echo "  Attempt $i/$attempts failed, retrying in 5s..."
      sleep 5
    fi
  done
  return 1
}

function is_ubuntu_pc() {
  [[ ! -e "/AGNOS" && ! -e "/TICI" && -r "/etc/os-release" ]] || return 1
  (source /etc/os-release && [[ "${ID:-}" == "ubuntu" ]])
}

function install_linux_deps() {
  SUDO=""

  if [[ ! $(id -u) -eq 0 ]]; then
    if [[ -z $(which sudo) ]]; then
      echo "Please install sudo or run as root"
      exit 1
    fi
    SUDO="sudo"
  fi

  local -a ubuntu_tool_deps=()
  if command -v apt-get > /dev/null 2>&1 && is_ubuntu_pc; then
    # Runtime and plugin dependencies for the prebuilt PlotJuggler bundle.
    # Development package names stay stable across supported Ubuntu releases
    # while pulling in the release-specific runtime names (including t64).
    ubuntu_tool_deps=(
      qtbase5-dev
      libgles-dev
      libqt5charts5-dev
      libqt5svg5-dev
      libqt5websockets5-dev
      libqt5serialport5-dev
      libqt5opengl5-dev
      libqt5x11extras5-dev
      qtwayland5
      libprotoc-dev
      libzmq3-dev
      liblz4-dev
      libzstd-dev
      python3-dev
    )
  fi

  local missing_linux_deps=0
  # clang builds the CPU kernels tinygrad emits while lowering the model:
  # device-less constants are realized on the CPU backend during compilation.
  for cmd in gcc g++ make curl curl-config git clang; do
    if ! command -v "$cmd" > /dev/null 2>&1; then
      missing_linux_deps=1
      break
    fi
  done

  if [[ "$missing_linux_deps" -eq 0 ]]; then
    for package in "${ubuntu_tool_deps[@]}"; do
      if ! dpkg-query -W -f='${Status}\n' "$package" 2>/dev/null | grep -q '^install ok installed$'; then
        missing_linux_deps=1
        break
      fi
    done
  fi

  # normal stuff, this mostly for bare docker images
  if [[ "$missing_linux_deps" -eq 0 ]]; then
    # the native package managers are slow, so skip if we can
    echo "[ ] system packages already installed t=$SECONDS"
  elif command -v apt-get > /dev/null 2>&1; then
    $SUDO apt-get update
    $SUDO apt-get install -y --no-install-recommends \
      ca-certificates build-essential curl libcurl4-openssl-dev locales git clang \
      "${ubuntu_tool_deps[@]}"
  elif command -v dnf > /dev/null 2>&1; then
    $SUDO dnf install -y ca-certificates gcc gcc-c++ make curl libcurl-devel glibc-langpack-en git clang
  elif command -v yum > /dev/null 2>&1; then
    $SUDO yum install -y ca-certificates gcc gcc-c++ make curl libcurl-devel glibc-langpack-en git clang
  elif command -v pacman > /dev/null 2>&1; then
    $SUDO pacman -Syu --noconfirm --needed base-devel ca-certificates curl git clang
  elif command -v zypper > /dev/null 2>&1; then
    $SUDO zypper --non-interactive refresh
    $SUDO zypper --non-interactive install ca-certificates gcc gcc-c++ make curl libcurl-devel glibc-locale git clang
  elif command -v apk > /dev/null 2>&1; then
    $SUDO apk add --no-cache ca-certificates build-base curl curl-dev musl-locales git clang
  elif command -v xbps-install > /dev/null 2>&1; then
    $SUDO xbps-install -Syu base-devel ca-certificates curl git libcurl-devel glibc-locales clang
  else
    echo "Unsupported Linux distribution. Supported package managers: apt-get, dnf, yum, pacman, zypper, apk, xbps-install."
    exit 1
  fi

  if [[ -d "/etc/udev/rules.d/" ]]; then
    $SUDO tee /etc/udev/rules.d/11-openpilot.rules > /dev/null <<-EOF
	# Panda Jungle devices
	SUBSYSTEM=="usb", ATTRS{idVendor}=="3801", ATTRS{idProduct}=="ddcf", MODE="0666"
	SUBSYSTEM=="usb", ATTRS{idVendor}=="3801", ATTRS{idProduct}=="ddef", MODE="0666"
	SUBSYSTEM=="usb", ATTRS{idVendor}=="bbaa", ATTRS{idProduct}=="ddcf", MODE="0666"
	SUBSYSTEM=="usb", ATTRS{idVendor}=="bbaa", ATTRS{idProduct}=="ddef", MODE="0666"

	# Panda devices
	SUBSYSTEM=="usb", ATTRS{idVendor}=="0483", ATTRS{idProduct}=="df11", MODE="0666"
	SUBSYSTEM=="usb", ATTRS{idVendor}=="3801", ATTRS{idProduct}=="ddcc", MODE="0666"
	SUBSYSTEM=="usb", ATTRS{idVendor}=="3801", ATTRS{idProduct}=="ddee", MODE="0666"
	SUBSYSTEM=="usb", ATTRS{idVendor}=="bbaa", ATTRS{idProduct}=="ddcc", MODE="0666"
	SUBSYSTEM=="usb", ATTRS{idVendor}=="bbaa", ATTRS{idProduct}=="ddee", MODE="0666"

	# comma devices over ADB
	SUBSYSTEM=="usb", ATTR{idVendor}=="04d8", ATTR{idProduct}=="1234", ENV{adb_user}="yes"
	EOF

    # delete the old ones
    $SUDO rm -f /etc/udev/rules.d/11-panda.rules /etc/udev/rules.d/12-panda_jungle.rules /etc/udev/rules.d/50-comma-adb.rules

    # 触摸屏 UI 直接读 /dev/input/event*：给当前登录用户授权，否则读不到设备会静默退回鼠标。
    # 文件名要排在 60-input-id.rules 之后，才能看到它设置的 ID_INPUT_TOUCHSCREEN；
    # 用 MODE 而不是只靠 uaccess：开机枚举设备时还没有登录会话，uaccess 的 ACL 不会生效。
    $SUDO tee /etc/udev/rules.d/99-openpilot-touch.rules > /dev/null <<-EOF
	# touchscreen evdev access for the openpilot PC UI
	ACTION=="add|change", SUBSYSTEM=="input", KERNEL=="event*", ENV{ID_INPUT_TOUCHSCREEN}=="1", MODE="0666", TAG+="uaccess"
	EOF

    $SUDO udevadm control --reload-rules && $SUDO udevadm trigger || true
  fi
}

function install_python_deps() {
  # Increase the pip timeout to handle TimeoutError
  export PIP_DEFAULT_TIMEOUT=200

  cd "$ROOT"

  if ! command -v "uv" > /dev/null 2>&1; then
    echo "installing uv..."
    # TODO: outer retry can be removed once https://github.com/axodotdev/cargo-dist/pull/2311 is merged
    retry 3 sh -c 'curl --retry 5 --retry-delay 5 --retry-all-errors -LsSf https://astral.sh/uv/install.sh | UV_GITHUB_TOKEN="${GITHUB_TOKEN:-}" sh'
    UV_BIN="$HOME/.local/bin"
    PATH="$UV_BIN:$PATH"
  fi

  echo "updating uv..."
  # uv 0.14.0 rejects wheels whose console_scripts names contain '+', such as
  # "capnpc-c++" from the vendored capnproto wheel (commaai/dependencies).
  # Pin to the last compatible release until that wheel renames the entry point.
  # ok to fail, can also fail due to installing with brew
  uv self update 0.13.17 || true

  echo "installing python packages..."
  uv sync --frozen --all-extras
  source .venv/bin/activate
}

function install_standalone_tools() {
  if ! is_ubuntu_pc; then
    echo "[ ] standalone PC installers skipped (not Ubuntu PC)"
    return 0
  fi

  local ch347="$ROOT/install_ch347.sh"
  if [ -f "$ch347" ]; then
    echo "[ ] checking CH347 driver..."
    if [[ $(id -u) -eq 0 ]]; then
      CH347_NONINTERACTIVE=1 bash "$ch347" || echo "[WARN] CH347 install failed, continuing"
    else
      sudo env CH347_NONINTERACTIVE=1 bash "$ch347" || echo "[WARN] CH347 install failed, continuing"
    fi
  fi

  local icu="$ROOT/install_libicu66.sh"
  if [ -f "$icu" ]; then
    echo "[ ] checking libicu66..."
    if [[ $(id -u) -eq 0 ]]; then
      bash "$icu" || echo "[WARN] libicu66 install failed, continuing"
    else
      sudo bash "$icu" || echo "[WARN] libicu66 install failed, continuing"
    fi
  fi
}

# --- Main ---

if [[ "$OSTYPE" == "linux-gnu"* ]]; then
  install_linux_deps
  echo "[ ] installed system dependencies t=$SECONDS"
  install_standalone_tools
  echo "[ ] checked standalone installers t=$SECONDS"
elif [[ "$OSTYPE" == "darwin"* ]]; then
  if [[ $SHELL == "/bin/zsh" ]]; then
    RC_FILE="$HOME/.zshrc"
  elif [[ $SHELL == "/bin/bash" ]]; then
    RC_FILE="$HOME/.bash_profile"
  fi
fi

if [ -f "$ROOT/pyproject.toml" ]; then
  install_python_deps
  echo "[ ] installed python dependencies t=$SECONDS"
fi

if [[ "$OSTYPE" == "darwin"* ]] && [[ -n "${RC_FILE:-}" ]]; then
  echo
  echo "----   OPENPILOT SETUP DONE   ----"
  echo "Open a new shell or configure your active shell env by running:"
  echo "source $RC_FILE"
fi
