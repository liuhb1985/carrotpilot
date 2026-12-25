#!/bin/bash
# 幂等安装 libicu66（Ubuntu 24.04 等新版本软件源已不含该包）。
# 已安装则直接跳过；未安装时临时启用 focal/focal-security 源安装，结束后清理。

set -e

SUDO=""
if [[ $(id -u) -ne 0 ]]; then
  SUDO="sudo"
fi

libicu66_installed() {
  if dpkg-query -W -f='${Status}\n' libicu66 2>/dev/null | grep -q '^install ok installed$'; then
    return 0
  fi
  if ldconfig -p 2>/dev/null | grep -Eq 'libicu(uc|i18n|data)[^ ]*\.so\.66'; then
    return 0
  fi
  return 1
}

if libicu66_installed; then
  echo "[libicu66] 已安装，跳过"
  exit 0
fi

echo "[libicu66] 未安装，开始安装..."

CODENAME="$(. /etc/os-release 2>/dev/null && echo "${VERSION_CODENAME:-noble}")"
TMP_LIST="/etc/apt/sources.list.d/zz-libicu66-temp.list"

cleanup() {
  $SUDO rm -f "$TMP_LIST"
  $SUDO apt-get update >/dev/null 2>&1 || true
}
trap cleanup EXIT

$SUDO tee "$TMP_LIST" > /dev/null <<EOF
deb http://archive.ubuntu.com/ubuntu focal main
deb http://security.ubuntu.com/ubuntu focal-security main
EOF

$SUDO apt-get -o APT::Default-Release="$CODENAME" update
$SUDO apt-get -o APT::Default-Release="$CODENAME" install -y --no-install-recommends libicu66

if ! libicu66_installed; then
  echo "[libicu66] 安装后校验失败" >&2
  exit 1
fi

echo "[libicu66] 安装完成，临时源已清理"
