#!/usr/bin/env bash
# 运行 dart-vision 容器（参数透传给 tools/run_rk3576.sh）。
#   bash tools/docker_run.sh                 # 无窗口模式（与 systemd 服务一致）
#   bash tools/docker_run.sh --serial-test   # 串口链路自检
#   bash tools/docker_run.sh --rebuild       # 容器内重编译
#
# USB 访问：相机与 CH341 都走 --privileged（容器内 root 无需板上 udev 规则）。
# 录像/日志目录挂回宿主项目目录，容器删掉数据也不丢。
set -euo pipefail

HERE="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
IMAGE="${DART_VISION_IMAGE:-dart-vision:latest}"

if ! docker image inspect "$IMAGE" >/dev/null 2>&1; then
    echo "[docker] 镜像 $IMAGE 不存在，先构建: bash tools/docker_build.sh" >&2
    exit 1
fi

# X11 转发（--window 用；无桌面时自动跳过）
X_ARGS=()
if [ -n "${DISPLAY:-}" ] && [ -S /tmp/.X11-unix/X0 ]; then
    X_ARGS=(-e "DISPLAY=${DISPLAY}" -v /tmp/.X11-unix:/tmp/.X11-unix -v "${HOME}/.Xauthority:/root/.Xauthority:ro")
    echo "[docker] 检测到 X11，--window 可显示窗口"
fi

exec docker run --rm -it \
    --name dart-vision \
    --network host \
    --privileged \
    -v "$HERE/recordings:/rm_inventor_fly/recordings" \
    -v "$HERE/MvSdkLog:/rm_inventor_fly/MvSdkLog" \
    "${X_ARGS[@]}" \
    "$IMAGE" bash tools/run_rk3576.sh "$@"
