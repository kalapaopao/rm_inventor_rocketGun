# RK3576 飞镖视觉 —— 构建与运行镜像（ARM64）
#
# 目标：把"能编译、能运行本项目"的完整环境装进一个镜像，
#       换板子 / 重刷系统 / 换机器时不再手工装 OpenCV、MVS、libusb。
#
# 与板端环境的对应关系：
#   - 基础镜像 ubuntu:22.04（与板端系统一致），其 libopencv-dev 恰为 4.5.4，
#     与板上部署的 OpenCV 版本完全相同；
#   - 海康 MVS SDK 用项目内自带的 ARM64 副本（sdk/MVS，include+lib），
#     不依赖 /opt/MVS，镜像自包含；
#   - 构建产物（build/Camera/show）在镜像构建时生成并烧入镜像。
#
# 构建（在项目根目录，板上或任意 arm64 机器）：
#   bash tools/docker_build.sh
#
# 运行（需要 USB 相机 / CH341 串口权限，故用 --privileged）：
#   bash tools/docker_run.sh                 # 无窗口模式
#   bash tools/docker_run.sh --serial-test   # 串口自检
#
# 说明与限制见 docs/环境移植Docker.md
FROM ubuntu:22.04

ENV DEBIAN_FRONTEND=noninteractive
RUN apt-get update && apt-get install -y --no-install-recommends \
        build-essential \
        cmake \
        ca-certificates \
        libopencv-dev \
        libusb-1.0-0-dev \
        libusb-1.0-0 \
    && rm -rf /var/lib/apt/lists/*

WORKDIR /rm_inventor_fly
COPY . .

# 项目自带 ARM64 MVS SDK；run_rk3576.sh 运行时会把 sdk/MVS/lib/aarch64
# 注入 LD_LIBRARY_PATH，与板端裸机部署完全同一套逻辑。
RUN cmake -S . -B build -DCMAKE_BUILD_TYPE=Release \
        -DMVS_ROOT=/rm_inventor_fly/sdk/MVS \
    && cmake --build build -j"$(nproc)" \
    && ctest --test-dir build/Vision --output-on-failure

# 容器内默认无桌面：无窗口模式（与 systemd 服务行为一致）。
CMD ["bash", "tools/run_rk3576.sh"]
