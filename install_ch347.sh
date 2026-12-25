#!/bin/bash
# CH347T USB-I2C 驱动统一安装/切换工具
# 功能：
#   1. WCH 厂商驱动 (ch34x_pis + libch347.so) → 对应 ch347t 程序
#   2. AYSTARIK 内核 I2C 驱动 (mfd-ch347 + i2c-ch347) → 对应 ubuntu347t 程序
#   3. 卸载所有 CH347 驱动
# 两套驱动互斥，切换时会自动卸载另一套。

echo "CH347T 驱动统一安装工具"
echo "========================"

if [ "$EUID" -ne 0 ]; then
    echo "请使用 sudo 运行: sudo bash install_ch347.sh"
    exit 1
fi

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
KERNEL_VERSION=$(uname -r)
MODULE_DIR="/lib/modules/$KERNEL_VERSION/extra"
KERNEL_HEADERS="/lib/modules/$KERNEL_VERSION/build"

# ============================================================
# 公共函数
# ============================================================

check_build_deps() {
    if [ ! -d "$KERNEL_HEADERS" ]; then
        echo "  未找到内核头文件，尝试安装 linux-headers-$KERNEL_VERSION ..."
        if command -v apt-get &>/dev/null; then
            apt-get install -y "linux-headers-$KERNEL_VERSION"
        elif command -v dnf &>/dev/null; then
            dnf install -y "kernel-devel-$KERNEL_VERSION"
        fi
    fi
    if [ ! -d "$KERNEL_HEADERS" ]; then
        echo "  错误：无法获取内核头文件: sudo apt-get install linux-headers-$(uname -r)"
        exit 1
    fi
    if ! command -v make &>/dev/null; then
        echo "  安装编译工具..."
        apt-get install -y build-essential 2>/dev/null || true
    fi
}

cleanup_legacy() {
    rm -f /etc/systemd/system/ch347-load.service
    rm -f /etc/systemd/system/ch347-check.service
    rm -f /etc/modprobe.d/ch347.conf
    rm -f /usr/local/bin/ch347-force-load.sh
    rm -f /usr/local/bin/ch347-device-check.sh
    rm -f /var/log/ch347-check.log
    systemctl daemon-reload 2>/dev/null || true
}

# ============================================================
# 卸载 WCH 厂商驱动 (ch34x_pis + libch347.so)
# ============================================================
uninstall_vendor() {
    echo -e "\n[清理] 卸载 WCH 厂商驱动 (ch34x_pis + libch347.so)..."

    # 先解绑 USB 接口，否则 rmmod 会因设备占用而失败
    if [ -d /sys/bus/usb/drivers/ch34x_pis ]; then
        for iface in /sys/bus/usb/drivers/ch34x_pis/*:*; do
            [ -L "$iface" ] || continue
            basename "$iface" | tee /sys/bus/usb/drivers/ch34x_pis/unbind 2>/dev/null
        done
    fi

    if lsmod | grep -q ch34x_pis; then
        rmmod ch34x_pis 2>/dev/null && echo "  已卸载 ch34x_pis 模块" || echo "  警告: ch34x_pis 卸载失败（可能正在使用）"
    fi

    find /lib/modules/ -name "ch34x_pis.ko" -delete 2>/dev/null
    rm -f /etc/udev/rules.d/99-ch347.rules
    rm -f /usr/local/lib/libch347.so
    ldconfig 2>/dev/null

    echo "  WCH 厂商驱动已卸载"
}

# ============================================================
# 卸载 AYSTARIK 驱动 (mfd-ch347 + i2c-ch347)
# ============================================================
uninstall_aystarik() {
    echo -e "\n[清理] 卸载 AYSTARIK 驱动 (mfd-ch347 + i2c-ch347)..."

    # 先解绑 USB 接口，否则 rmmod 会因设备占用而失败
    if [ -d /sys/bus/usb/drivers/ch347 ]; then
        for iface in /sys/bus/usb/drivers/ch347/*:*; do
            [ -L "$iface" ] || continue
            basename "$iface" | tee /sys/bus/usb/drivers/ch347/unbind 2>/dev/null
        done
    fi

    for mod in i2c-ch347 gpio-ch347 spi-ch347 mfd-ch347; do
        if lsmod | grep -q "$mod"; then
            rmmod "$mod" 2>/dev/null && echo "  已卸载 $mod" || echo "  警告: $mod 卸载失败"
        fi
    done

    for ko in mfd-ch347.ko i2c-ch347.ko gpio-ch347.ko spi-ch347.ko; do
        find /lib/modules/ -name "$ko" -delete 2>/dev/null
    done

    rm -f /etc/udev/rules.d/99-ch347_vcp.rules

    # 恢复 fwupd
    systemctl unmask fwupd.service fwupd-refresh.timer fwupd-refresh.service fwupd-offline-update.service 2>/dev/null
    systemctl enable fwupd.service fwupd-refresh.timer fwupd-refresh.service 2>/dev/null
    echo "  fwupd 已恢复"

    echo "  AYSTARIK 驱动已卸载"
}

# ============================================================
# 安装 WCH 厂商驱动
# ============================================================
install_vendor() {
    echo -e "\n========================================"
    echo "  安装 WCH 厂商驱动 (ch34x_pis + libch347.so)"
    echo "  对应程序: ch347t"
    echo "========================================"

    cleanup_legacy
    uninstall_aystarik

    echo -e "\n[1/4] 编译 ch34x_pis 模块（内核: $KERNEL_VERSION）..."
    check_build_deps

    SRC_DIR="$SCRIPT_DIR/third_party/ch347/src"
    if [ ! -f "$SRC_DIR/ch34x_pis.c" ] || [ ! -f "$SRC_DIR/Makefile" ]; then
        echo "  错误：源码文件缺失 ($SRC_DIR)"
        exit 1
    fi

    BUILD_TMP=$(mktemp -d)
    cp "$SRC_DIR/ch34x_pis.c" "$BUILD_TMP/"
    cp "$SRC_DIR/Makefile"    "$BUILD_TMP/"

    if ! make -C "$KERNEL_HEADERS" M="$BUILD_TMP" modules 2>&1; then
        rm -rf "$BUILD_TMP"
        echo "  编译失败！"
        exit 1
    fi
    echo "  编译成功!"

    echo -e "\n[2/4] 安装内核模块..."
    mkdir -p "$MODULE_DIR"
    cp "$BUILD_TMP/ch34x_pis.ko" "$MODULE_DIR/"
    chmod 644 "$MODULE_DIR/ch34x_pis.ko"
    rm -rf "$BUILD_TMP"
    depmod -a
    echo "  已安装: $MODULE_DIR/ch34x_pis.ko"

    echo -e "\n[3/4] 配置 udev 规则..."
    cat > "/etc/udev/rules.d/99-ch347.rules" << 'EOF'
SUBSYSTEM=="usb", ATTR{idVendor}=="1a86", ATTR{idProduct}=="55db", MODE="0666"
KERNEL=="ch34x_pis*", MODE="0666", GROUP="plugdev"
ACTION=="add", SUBSYSTEM=="usb", ATTR{idVendor}=="1a86", ATTR{idProduct}=="55db", RUN+="/sbin/modprobe ch34x_pis"
EOF
    udevadm control --reload-rules
    udevadm trigger
    echo "  udev 规则已配置"

    echo -e "\n[4/4] 安装 libch347.so..."
    ARCH=$(uname -m)
    case $ARCH in
        x86_64)   LIB_FILE="$SCRIPT_DIR/third_party/ch347/lib/x64/dynamic/libch347.so" ;;
        aarch64)  LIB_FILE="$SCRIPT_DIR/third_party/ch347/lib/aarch64/dynamic/libch347.so" ;;
        armv7l)   LIB_FILE="$SCRIPT_DIR/third_party/ch347/lib/arm-gnueabihf/dynamic/libch347.so" ;;
        *)        LIB_FILE="$SCRIPT_DIR/third_party/ch347/lib/x64/dynamic/libch347.so" ;;
    esac
    if [ -f "$LIB_FILE" ]; then
        cp "$LIB_FILE" "/usr/local/lib/"
        chmod 644 "/usr/local/lib/libch347.so"
        ldconfig
        echo "  已安装: /usr/local/lib/libch347.so"
    else
        echo "  警告：未找到 $ARCH 的 libch347.so"
    fi

    # 加载模块
    modprobe ch34x_pis 2>/dev/null && echo "  ch34x_pis 已加载" || echo "  提示: 插入设备后驱动会自动加载"

    echo ""
    echo "========================================"
    echo "  WCH 厂商驱动安装完成!"
    echo "========================================"
    echo "  内核模块: $MODULE_DIR/ch34x_pis.ko"
    echo "  udev规则: /etc/udev/rules.d/99-ch347.rules"
    echo "  I2C库:   /usr/local/lib/libch347.so"
    echo "  设备节点: /dev/ch34x_pis0 (插入设备后)"
    echo "  对应程序: ch347t"
}

# ============================================================
# 安装 AYSTARIK 驱动
# ============================================================
install_aystarik() {
    echo -e "\n========================================"
    echo "  安装 AYSTARIK 内核 I2C 驱动 (mfd-ch347 + i2c-ch347)"
    echo "  对应程序: ubuntu347t"
    echo "========================================"

    cleanup_legacy
    uninstall_vendor

    echo -e "\n[1/5] 编译 AYSTARIK 模块（内核: $KERNEL_VERSION）..."
    check_build_deps

    SRC_DIR="$SCRIPT_DIR/third_party/ch347_vcp"
    if [ ! -f "$SRC_DIR/mfd-ch347.c" ] || [ ! -f "$SRC_DIR/i2c-ch347.c" ]; then
        echo "  错误：源码文件缺失 ($SRC_DIR)"
        exit 1
    fi

    BUILD_TMP=$(mktemp -d)
    cp "$SRC_DIR/mfd-ch347.c" "$BUILD_TMP/"
    cp "$SRC_DIR/i2c-ch347.c" "$BUILD_TMP/"
    cp "$SRC_DIR/ch347.h"     "$BUILD_TMP/"

    cat > "$BUILD_TMP/Makefile" << 'MAKEFILE_EOF'
PWD := $(shell pwd)
KVERSION := $(shell uname -r)
KERNEL_SRC ?= /lib/modules/$(KVERSION)/build

obj-m += mfd-ch347.o
obj-m += i2c-ch347.o

all:
	$(MAKE) -C $(KERNEL_SRC) M=$(PWD) modules

clean:
	$(MAKE) -C $(KERNEL_SRC) M=$(PWD) clean
MAKEFILE_EOF

    if ! make -C "$KERNEL_HEADERS" M="$BUILD_TMP" modules 2>&1; then
        rm -rf "$BUILD_TMP"
        echo "  编译失败！"
        exit 1
    fi
    echo "  编译成功!"

    echo -e "\n[2/5] 安装内核模块..."
    mkdir -p "$MODULE_DIR"
    cp "$BUILD_TMP/mfd-ch347.ko" "$MODULE_DIR/"
    cp "$BUILD_TMP/i2c-ch347.ko" "$MODULE_DIR/"
    chmod 644 "$MODULE_DIR/mfd-ch347.ko" "$MODULE_DIR/i2c-ch347.ko"
    rm -rf "$BUILD_TMP"
    depmod -a
    echo "  已安装: mfd-ch347.ko + i2c-ch347.ko"

    echo -e "\n[3/5] 配置 udev 规则..."
    cat > "/etc/udev/rules.d/99-ch347_vcp.rules" << 'EOF'
SUBSYSTEM=="usb", ATTR{idVendor}=="1a86", ATTR{idProduct}=="55db", MODE="0666"
SUBSYSTEM=="usb", ATTR{idVendor}=="1a86", ATTR{idProduct}=="55dd", MODE="0666"
SUBSYSTEM=="usb", ATTR{idVendor}=="1a86", ATTR{idProduct}=="55db", ATTR{power/autosuspend}="-1"
SUBSYSTEM=="usb", ATTR{idVendor}=="1a86", ATTR{idProduct}=="55dd", ATTR{power/autosuspend}="-1"
KERNEL=="i2c-[0-9]*", MODE="0666", GROUP="plugdev"
ACTION=="add", SUBSYSTEM=="usb", ATTR{idVendor}=="1a86", ATTR{idProduct}=="55db", RUN+="/sbin/modprobe mfd-ch347"
ACTION=="add", SUBSYSTEM=="usb", ATTR{idVendor}=="1a86", ATTR{idProduct}=="55dd", RUN+="/sbin/modprobe mfd-ch347"
EOF
    udevadm control --reload-rules
    udevadm trigger
    echo "  udev 规则已配置"

    echo -e "\n[4/5] 禁用 fwupd（防止释放 CH347T 的 interface）..."
    systemctl stop fwupd.service fwupd-refresh.timer fwupd-refresh.service fwupd-offline-update.service 2>/dev/null
    systemctl mask fwupd.service fwupd-refresh.timer fwupd-refresh.service fwupd-offline-update.service 2>/dev/null
    echo "  fwupd 已 mask"

    echo -e "\n[5/5] 加载驱动模块..."
    modprobe mfd-ch347 2>&1 && echo "  mfd-ch347 已加载" || echo "  警告: mfd-ch347 加载失败"
    sleep 1
    modprobe i2c-ch347 2>&1 && echo "  i2c-ch347 已加载" || echo "  警告: i2c-ch347 加载失败"

    # 检测 I2C 总线
    CH347_BUS=""
    for bus_dir in /sys/bus/i2c/devices/i2c-*; do
        if [ -d "$bus_dir" ]; then
            bus_name=$(cat "$bus_dir/name" 2>/dev/null || echo "")
            if echo "$bus_name" | grep -qi "ch347"; then
                CH347_BUS=$(basename "$bus_dir" | sed 's/i2c-//')
                echo "  检测到 CH347 I2C 总线: /dev/i2c-$CH347_BUS"
            fi
        fi
    done

    echo ""
    echo "========================================"
    echo "  AYSTARIK 驱动安装完成!"
    echo "========================================"
    echo "  内核模块: mfd-ch347.ko + i2c-ch347.ko"
    echo "  udev规则: /etc/udev/rules.d/99-ch347_vcp.rules"
    [ -n "$CH347_BUS" ] && echo "  I2C总线: /dev/i2c-$CH347_BUS"
    echo "  对应程序: ubuntu347t"
}

# ============================================================
# 卸载全部
# ============================================================
uninstall_all() {
    echo -e "\n========================================"
    echo "  卸载所有 CH347 驱动"
    echo "========================================"
    uninstall_vendor
    uninstall_aystarik
    depmod -a 2>/dev/null
    udevadm control --reload-rules 2>/dev/null
    udevadm trigger 2>/dev/null
    echo ""
    echo "  所有 CH347 驱动已卸载"
}

# ============================================================
# 检测当前已安装的驱动
# ============================================================
detect_current() {
    local current=""
    if lsmod | grep -q ch34x_pis 2>/dev/null; then
        current="WCH厂商驱动(ch34x_pis)"
    elif lsmod | grep -q mfd_ch347 2>/dev/null; then
        current="AYSTARIK驱动(mfd-ch347)"
    elif [ -f "$MODULE_DIR/ch34x_pis.ko" ]; then
        current="WCH厂商驱动(ch34x_pis)"
    elif [ -f "$MODULE_DIR/mfd-ch347.ko" ]; then
        current="AYSTARIK驱动(mfd-ch347)"
    fi
    echo "$current"
}

# setup 自动安装用：内核模块 + udev 规则存在即视为驱动已安装
vendor_installed() {
    [ -f "$MODULE_DIR/ch34x_pis.ko" ] || return 1
    [ -f "/etc/udev/rules.d/99-ch347.rules" ] || return 1
}

libch347_installed() {
    [ -f "/usr/local/lib/libch347.so" ] && return 0
    ldconfig -p 2>/dev/null | grep -q 'libch347\.so' && return 0
    return 1
}

# ============================================================
# 主菜单
# ============================================================

CURRENT=$(detect_current)

# setup 调用：CH347_NONINTERACTIVE=1 或 --auto，已装好则直接跳过
if [[ "${CH347_NONINTERACTIVE:-}" == "1" || "${1:-}" == "--auto" ]]; then
    if vendor_installed; then
        echo "[auto] CH347 WCH 驱动已安装，跳过"
        if ! libch347_installed; then
            echo "[auto] 警告: libch347.so 未找到，CH347 用户态后端不可用（需手动提供）"
        fi
        exit 0
    fi
    if [[ "$CURRENT" == AYSTARIK* ]]; then
        echo "[auto] 检测到 AYSTARIK 驱动已安装，保留现状，跳过"
        exit 0
    fi
    echo "[auto] 未检测到完整 CH347 WCH 驱动，开始安装..."
    install_vendor
    exit 0
fi

echo ""
echo "当前状态: ${CURRENT:-未安装}"
echo ""
echo "请选择操作:"
echo ""
echo "  1) 安装 WCH 厂商驱动 (ch34x_pis + libch347.so)  → 对应 ch347t 程序"
echo "  2) 安装 AYSTARIK 内核 I2C 驱动 (mfd-ch347)      → 对应 ubuntu347t 程序"
echo "  3) 卸载所有 CH347 驱动"
echo "  0) 退出"
echo ""
read -p "请选择 [0-3]: " choice

case "$choice" in
    1) install_vendor ;;
    2) install_aystarik ;;
    3) uninstall_all ;;
    0) echo "已退出"; exit 0 ;;
    *) echo "无效选择"; exit 1 ;;
esac

echo ""
echo "提示: 插拔 CH347 设备后驱动自动加载"
echo "切换驱动只需重新运行此脚本选择另一项即可"
