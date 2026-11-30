# rm_inventor_fly — 飞镖镖架视觉（RK3576）

RoboMaster 飞镖系统视觉端：海康工业相机取流 → 传统算法检测靶纸绿灯 →
Kalman 跟踪/预测 → 串口（协议 v1，6 字节帧）发给镖架电控。

**工作分支：`deploy/stable`**（`dev`/`master` 为历史开发分支）。

## 硬件清单

| 硬件 | 用途 | 备注 |
|---|---|---|
| TL3576-MiniEVM（RK3576，aarch64） | 主控，跑 Ubuntu 22.04.5 | 网口 SSH 部署 |
| 海康 MV-CS016-10UC（USB3，`2bdf:0001`） | 取流 | 需 `tools/99-hikrobot.rules` |
| USB-TTL 转接板 | 串口发给电控 | **首选 CP2102/FT232**；CH340/CH341 走用户态后端（见下） |
| USB-TTL 三线 | 连电控 | TX↔RX 交叉、**共地**、跳线 3.3V |

## 快速部署（下一个人从这里开始）

板端裸机路线（当前生产方式）：

```bash
# 1. 板上装依赖
sudo apt-get install -y build-essential cmake libopencv-dev libusb-1.0-0-dev
# 2. 传项目目录（scp / git clone），然后
cd /rm_inventor_fly
cmake -S . -B build -DCMAKE_BUILD_TYPE=Release -DMVS_ROOT=$PWD/sdk/MVS
cmake --build build -j4
# 3. udev 规则（一次）
sudo cp tools/99-hikrobot.rules tools/99-ch341.rules /etc/udev/rules.d/
sudo udevadm control --reload-rules && sudo udevadm trigger --subsystem-match=usb
# 4. 自启动服务（一次）
sudo cp deploy/dart-vision.service /etc/systemd/system/
sudo systemctl daemon-reload && sudo systemctl enable --now dart-vision.service
```

Docker 路线（换板/重刷系统更省事，镜像内含全部依赖）：
[docs/环境移植Docker.md](docs/环境移植Docker.md)。

WSL/x86 开发机调试：`./run.sh`（脚本自动处理 usbipd 挂相机、MVS 库路径）。

⚠️ **`camera_intrinsics.yaml` 不在仓库里**（被 .gitignore 排除，属标定产物）。
拉取代码后必须单独获取（问上一届要 / 队内存储），放到仓库根目录；
否则视觉管线报 `[Calibration] loaded` 失败、只能发 TARGET=0。
需要重新标定时用 `./run.sh --calib`（WSL）或 `build/hik_calibration/hik_calibration`。

## 服务控制（不用记 systemctl 命令）

```bash
bash tools/dart_vision.sh            # 状态（默认）
bash tools/dart_vision.sh stop       # 彻底停止 + 取消自启
bash tools/dart_vision.sh pause      # 临时停止（保留自启）
bash tools/dart_vision.sh start / restart / help
```

> 不要 `kill` 程序：服务是 `Restart=always`，杀了 5 秒后自动复活。

## 串口链路自检（换转接板 / 联调前必跑）

```bash
sudo systemctl stop dart-vision.service
./build/Camera/show --serial-test    # PASS = 项目可正常发帧给电控
sudo systemctl start dart-vision.service
```

详见 [docs/串口链路测试.md](docs/串口链路测试.md)。

## 文档索引（按场景）

| 场景 | 文档 |
|---|---|
| 首次部署 / 服务不启动 | [docs/RK3576部署记录.md](docs/RK3576部署记录.md)、[docs/自启动配置.md](docs/自启动配置.md) |
| 串口发给电控的帧格式（电控同学看这个） | [docs/串口通讯协议_电控对接.md](docs/串口通讯协议_电控对接.md) |
| 串口不通 / 链路调试 | [docs/串口链路测试.md](docs/串口链路测试.md) |
| 换板 / 重刷系统 / Docker | [docs/环境移植Docker.md](docs/环境移植Docker.md) |
| 视觉算法与标定 | [docs/海康相机目标识别接入方案.md](docs/海康相机目标识别接入方案.md)、[docs/标定与绿灯精调.md](docs/标定与绿灯精调.md) |
| 部署踩坑历史 | [docs/RK3576路径修复与问题记录.md](docs/RK3576路径修复与问题记录.md) |

## 脚本与部署文件全清单（tools/ 与 deploy/）

**日常使用：**

| 文件 | 用途 |
|---|---|
| `tools/dart_vision.sh` | 服务控制（status/stop/pause/start/restart/help），日常只用这一个 |
| `tools/run_rk3576.sh` | 板端启动器：设 MVS 库路径 + 传配置。手动运行 `bash tools/run_rk3576.sh [--window|--serial-test|--rebuild]` |
| `tools/run.sh` | **WSL/x86 开发机**专用启动器：自动 usbipd 挂相机、注入 noreset、设 /opt/MVS 路径。板子上不要用它 |
| `tools/attach_hikrobot_camera.cmd` | Windows 侧手动把相机挂进 WSL（usbipd bind+attach，需管理员）。`run.sh` 会自动做，挂载失败时手动跑这个 |
| `tools/docker_build.sh` / `docker_run.sh` | Docker 镜像构建 / 运行（见环境移植文档） |

**调试与联调：**

| 文件 | 用途 |
|---|---|
| `./build/Camera/show --serial-test` | 串口链路自检（PASS = 项目可发帧给电控） |
| `tools/serial_monitor.ps1` | **PC 端模拟电控接收**：Windows 串口逐帧解码打印 TARGET/YAW + CRC 错误统计。`powershell -ExecutionPolicy Bypass -File tools\serial_monitor.ps1 -Port COM12 -Seconds 60`。没接电控时用它验证发送内容 |
| `tools/check_serial_port.sh` | 板端串口口位就绪检查：节点存在性/读写权限/getty 占用/波特率，`-l` 做 TX-RX 短接回环。主要针对板载 UART（USB-TTL 用 `--serial-test` 更直接） |
| `probe_camera_settings`（编译产物） | 相机寄存器探针：打印标定配置应用前后的曝光/增益/帧率，验证标定是否生效。先停服务再跑（相机独占） |

**部署文件（装到系统里的一次性配置）：**

| 文件 | 装到哪 | 用途 |
|---|---|---|
| `deploy/dart-vision.service` | `/etc/systemd/system/` | 裸机自启动单元（当前生产方式） |
| `deploy/dart-vision-container.service` | `/etc/systemd/system/` | 容器版自启动（与上面二选一） |
| `tools/99-hikrobot.rules` | `/etc/udev/rules.d/` | 海康相机 USB 权限（没它普通用户枚举不到相机） |
| `tools/99-ch341.rules` | `/etc/udev/rules.d/` | CH341 USB 权限（用户态后端需要；CP2102/FT232 不需要） |
| `tools/wait_hik_camera.sh` | 服务自动调用 | 开机后最多等 30s 让相机枚举，避免首启失败 |

## 当前状态（2026-11-30）

- ✅ 串口链路全通：`libusb:ch341` 用户态后端（内核无 ch341 驱动的绕行方案），电控确认收帧
- ✅ 检测器 v2：饱和占比 + 填充率判据（真实录像验证 0 误检、0 漏检，见 `TargetGeometry.hpp` 头注释）
- ✅ `--serial-test` 链路自检、`dart_vision.sh` 服务控制、Docker 环境镜像（**未实测**，板端未装 docker）
- ⚠️ 已知问题：CH341 用户态后端有间歇性 USB 掉线（比赛前建议换 CP2102/FT232）；
  检测的饱和阈值依赖曝光（改曝光需用 `--serial-test` 同款流程重验）；
  传统检测在"全黑背景"下调的参，实际赛场光照下需复核
