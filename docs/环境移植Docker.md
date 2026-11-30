# 环境移植：Docker 化构建与运行

目的：把「能编译、能运行本项目」的环境做成镜像，换板子 / 重刷系统 / 换机器时
不再手工装 OpenCV、MVS SDK、libusb。

## 版本对应关系（为什么是 ubuntu:22.04）

| 组件 | 板端裸机 | Docker 镜像 | 一致性 |
|---|---|---|---|
| 系统 | Ubuntu 22.04.5 aarch64 | ubuntu:22.04 aarch64 | ✅ |
| OpenCV | 4.5.4（系统包） | 4.5.4（libopencv-dev） | ✅ 同版本 |
| MVS SDK | 项目内 `sdk/MVS`（ARM64） | 同一份（COPY 进镜像） | ✅ |
| 编译器 | gcc 11.4 | gcc 11.4（build-essential） | ✅ |
| libusb | 1.0.25 | 1.0.25 | ✅ |

镜像构建时执行完整编译 + 单元测试（`ctest`），失败则构建失败——镜像本身就是一次 CI。

## 前提（板端一次性）

```bash
sudo apt-get update && sudo apt-get install -y docker.io
sudo usermod -aG docker $USER    # 注销重登生效
```

## 构建

```bash
cd /rm_inventor_fly
bash tools/docker_build.sh           # 含编译 + ctest，约 10~20 分钟（板上 4 核）
```

镜像内不含仓库里的录像、参考 PDF、onnxruntime（.dockerignore 已排除），
构建上下文只有源码 + ARM64 SDK，约 130 MB。

## 运行

```bash
bash tools/docker_run.sh                 # 无窗口模式（等价于 systemd 服务行为）
bash tools/docker_run.sh --serial-test   # 串口链路自检
bash tools/docker_run.sh --rebuild       # 进容器重编译
```

- USB 相机与 CH341：`--privileged`，容器内 root 直接访问 `/dev/bus/usb`，
  **宿主机不需要装 99-ch341.rules / 99-hikrobot.rules**；
- 录像与 MVS 日志挂载回宿主 `recordings/`、`MvSdkLog/`，容器删除不丢数据；
- `--window` 窗口模式：板子有桌面时脚本自动转发 X11（WSLg/X11 均适用）。

## 替换 systemd 自启动（可选）

容器版单元见 `deploy/dart-vision-container.service`，与裸机版互斥使用：

```bash
sudo cp deploy/dart-vision-container.service /etc/systemd/system/
sudo systemctl daemon-reload
sudo systemctl disable dart-vision.service
sudo systemctl enable --now dart-vision-container.service
```

差别：无窗口（只能 headless）；相机等待由单元内 ExecStartPre 轮询 `lsusb` 实现。
回退时反向操作即可，裸机版单元文件不需要任何修改。

## 限制与注意事项

- **x86 开发机**：镜像里的 MVS SDK 是 ARM64 的，`run_rk3576.sh` 会在 x86 上拒绝执行
  （`uname -m` 检查）。x86 主机继续用现有 WSL 流程（`run.sh` + `/opt/MVS`），
  不要用 Docker 镜像跑 x86 构建。
- **交叉编译**：如需在 x86 主机出 aarch64 二进制，走 WSL 里的
  `aarch64-linux-gnu-gcc` 路线（本文档不覆盖），或直接用 QEMU binfmt + 此镜像
  （慢，仅验证用）。
- **磁盘**：镜像约 1.1 GB（base 77MB + OpenCV 开发包 + 编译工具链 + 源码）。
  板端根分区只剩约 3.8G 时注意清理旧镜像（`docker image prune`）。
- **烧写/换板**：新板只需 ① 装 docker.io ② 传项目目录 ③ `docker_build.sh`
  ④ 装 `dart-vision-container.service`，不再需要 apt 装 OpenCV、解压 MVS。
- **首次验证清单**（新板跑通的标准）：
  1. `docker run --rm dart-vision:latest bash -c 'uname -m && ls build/Camera/show'`
  2. `bash tools/docker_run.sh --serial-test` → PASS（接 CH341/CP2102）
  3. 接相机后 `bash tools/docker_run.sh` → `[STATS]` 持续输出
