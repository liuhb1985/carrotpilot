#!/usr/bin/env bash
# 傻瓜式 libyuv 构建脚本

set -e

echo "=== 傻瓜式 libyuv 构建脚本 ==="
echo

cd "$(dirname "$0")"

# 1. 备份旧文件
echo "1. 备份旧文件..."
BACKUP_DIR="third_party/libyuv/backup_$(date +%Y%m%d_%H%M%S)"
mkdir -p "$BACKUP_DIR"
if [ -d "third_party/libyuv/include" ]; then
    cp -r "third_party/libyuv/include" "$BACKUP_DIR/" 2>/dev/null || true
fi
if [ -d "third_party/libyuv/x86_64" ]; then
    cp -r "third_party/libyuv/x86_64" "$BACKUP_DIR/" 2>/dev/null || true
fi
echo "   备份到: $BACKUP_DIR"
echo

# 2. 检查是否已经构建了新版本的 libyuv
echo "2. 检查是否已经构建了新版本的 libyuv..."
LIBYUV_BUILT=false

# 检查库文件和头文件是否存在
if [ -f "third_party/libyuv/x86_64/lib/libyuv.a" ]; then
    # 检查头文件中是否有 MJPGToNV12 函数
    if [ -f "third_party/libyuv/include/libyuv/convert.h" ]; then
        if grep -q "MJPGToNV12" "third_party/libyuv/include/libyuv/convert.h"; then
            echo "   ✓ libyuv already built with MJPGToNV12 support"
            echo "   跳过构建..."
            LIBYUV_BUILT=true
        else
            echo "   ⚠️ 旧版本的 libyuv 检测到（没有 MJPGToNV12 支持）"
            echo "   将清理并重新构建..."
        fi
    else
        echo "   ⚠️ 头文件缺失，需要重新构建..."
    fi
else
    echo "   ⚠️ 库文件缺失，需要构建..."
fi

if [ "$LIBYUV_BUILT" = true ]; then
    echo
    echo "=== 构建完成（已存在） ==="
    echo "libyuv 已经构建，无需重新下载和构建。"
    echo "现在可以运行主项目编译:"
    echo "  source .venv/bin/activate && scons -u -j\$(nproc)"
    exit 0
fi

# 3. 清理旧文件（如果需要）
echo "3. 清理旧文件..."
rm -rf third_party/libyuv/include
rm -rf third_party/libyuv/x86_64
rm -rf third_party/libyuv/larch64
rm -rf third_party/libyuv/Darwin
rm -rf third_party/libyuv/libyuv 2>/dev/null || true
echo "   清理完成"
echo

# 3. 检查并设置代理（如果需要）
echo "3. 检查网络连接..."
if ping -c 1 -W 2 chromium.googlesource.com >/dev/null 2>&1; then
    echo "   网络连接正常"
else
    echo "   ⚠️ 网络可能不通，尝试使用代理..."
    export https_proxy=http://127.0.0.1:7897
    export http_proxy=http://127.0.0.1:7897
    export all_proxy=socks5://127.0.0.1:7897
fi
echo

# 4. 构建新版本
echo "4. 构建 libyuv 新版本..."
cd third_party/libyuv
chmod +x build.sh
echo "   运行构建脚本..."
./build.sh

# 5. 验证构建结果
echo
echo "5. 验证构建结果..."
if [ -f "x86_64/lib/libyuv.a" ]; then
    echo "   ✓ 库文件创建成功"
    ls -lh x86_64/lib/libyuv.a
else
    echo "   ❌ 库文件创建失败"
    exit 1
fi

if [ -f "include/libyuv/convert.h" ]; then
    echo "   ✓ 头文件创建成功"
    # 检查是否有 MJPGToNV12
    if grep -q "MJPGToNV12" "include/libyuv/convert.h"; then
        echo "   ✓ 确认包含 MJPGToNV12 函数"
    else
        echo "   ⚠️ 警告: 头文件中没有找到 MJPGToNV12 函数"
    fi
else
    echo "   ❌ 头文件创建失败"
    exit 1
fi

echo
echo "=== 构建完成 ==="
echo "现在可以运行主项目编译:"
echo "  source .venv/bin/activate && scons -u -j\$(nproc)"
echo
echo "注意: 如果之前编译失败，可能需要清理编译缓存:"
echo "  scons -c  # 清理编译输出"