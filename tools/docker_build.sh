#!/usr/bin/env bash
# 构建 dart-vision Docker 镜像（ARM64 / 板端）。
#   bash tools/docker_build.sh            # 构建镜像（含编译 + 单元测试）
#   bash tools/docker_build.sh --no-cache # 忽略缓存完全重建
#
# 前提：板上已安装 docker（sudo apt-get install -y docker.io 并把用户加入 docker 组）。
set -euo pipefail

HERE="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
IMAGE="${DART_VISION_IMAGE:-dart-vision:latest}"

if ! command -v docker >/dev/null 2>&1; then
    echo "[docker] 未安装 docker。安装：" >&2
    echo "  sudo apt-get update && sudo apt-get install -y docker.io" >&2
    echo "  sudo usermod -aG docker \$USER   # 注销重登生效" >&2
    exit 1
fi

if [ "$(uname -m)" != "aarch64" ]; then
    echo "[docker] 警告：当前架构 $(uname -m)，镜像内置的 MVS SDK 是 ARM64 的。" >&2
    echo "[docker] x86 主机请看 docs/环境移植Docker.md 的交叉开发说明。" >&2
fi

echo "[docker] 构建上下文: $HERE"
echo "[docker] 镜像标签:  $IMAGE"
docker build -t "$IMAGE" "$HERE"
echo "[docker] 完成。运行: bash tools/docker_run.sh"
