# 快速开始

[English](../en/getting-started.md)

## 1. 选择路线与检查环境

先完成[操作电脑统一安装和构建](#2-安装准备模型并编译)，再按下表选一条路线。**仿真只在操作电脑运行，不连机器人；实机才需要配置和部署 PC2。** 建议先完成对应路线的桌面仿真验收，再上实机。

| 环境 | Pico 遥操作 | 键盘步态 |
| --- | --- | --- |
| **仿真** | [§4 Pico 仿真](#4-pico-遥操作仿真) | [§3 键盘仿真](#3-键盘步态仿真) |
| **实机**（先做一次 [§5 PC2 部署](#5-pc2-实机部署与预检)） | [§6 Pico 实机](#6-pico-遥操作真机) | [§7 键盘实机](#7-键盘步态真机) |

## 2. 安装、准备模型并编译

**操作电脑 · SONIC 根目录。** 使用 Ubuntu 22.04 x86_64、Python 3.10 和 ROS 2 Humble。Pico 和键盘共用这套环境，**安装一次、构建一次**：

```bash
./app/gear_sonic/install.sh
```

在中国可加 `-cn`；首次安装系统依赖时按提示输入 `sudo` 密码。脚本安装依赖、Pico 接收服务和 MuJoCo，并下载校验两套路线的模型和 CPU 步态资源。看到「安装与资源准备完成」后，在同一目录执行：

```bash
./tools/build-pc.sh
```

构建只编译一次共用组件，准备步态 IK 库，并运行两套预检；可加 `--jobs N` 限定并行度。换电脑时重新执行上述两步。步态准备会校验并自动解压 `assets/sonic-x2-locomotion-resources-1.0.2.tar.xz`，复用操作端资源包里的匹配文件，其余资源按[步态资源锁](../../app/locomotion/resources.lock.json)下载。离线时可将已校验的资源按相对路径放入 `offline-bundle/`。Pico 模型来源与固定版本见[资源锁](../../ASSETS.lock.json)。

**不随 Git 提交的 ONNX 模型：** Pico 使用 SONIC 45K-dual 双头跟踪模型 `x2_sonic_v16ft8_45000_dual.onnx` 和 Pico Locomotion 模式的 KPlanner 模型 `x2_planner_template.onnx`，默认安装会按 `ASSETS.lock.json` 自动下载并校验。键盘使用 G1 Planner `planner_sonic.onnx` 和 Tracker `x2_sonic_v16ft8_45000_g1.onnx`，由步态资源准备步骤按 `resources.lock.json` 自动下载并校验。可选的键盘 CUDA Graph 专用模型 `x2_sonic_v16ft8_45000_g1_cuda.onnx` 没有自动下载源，不提供时仍使用普通 CUDA。

只需补齐 Pico 的两个模型时，在 SONIC 根目录运行：

```bash
./bin/sonic models
```

## 3. 键盘步态仿真

**只在操作电脑运行。** 不需要 Pico、PC2 或 `config/robot.env`。键盘和 ROS 步态目前仅供内部候选评估。

1. 完成第 2 节后，在 SONIC 根目录启动：

   ```bash
   ./bin/sonic locomotion sim --mode 1
   ```

   `--mode 1` 是初始步态模式。无图形桌面时加 `--headless`；只想预览启动计划时加 `--plan`。
2. 按一次 `Enter` 准备站姿，等终端提示 `interpolation done` 后再按一次 `Enter` 进入控制。操作见[键盘按键表](usage-examples.md#2-键盘按键和模式)。
3. 按 `Ctrl+C` 并等待会话退出。重启时会尝试清理当前用户在本目录中已失去启动器的仿真进程；若 `17558 / 17557 / 17553` 仍被占用，会显示监听信息。完整闭环和退出仍待验收。

## 4. Pico 遥操作仿真

**只在操作电脑运行。** Pico 与操作电脑接入同一局域网。不要在实机遥操作期间启动 Pico 仿真，`service` 会重启当前用户的接收服务并断开头显。

### 4.1 连接和校准 Pico

#### 4.1.1 前置准备

- **设备：** 推荐 Pico 4，也支持 Pico 4 Ultra。准备配套手柄和 PICO Motion Tracker；只有头显和手柄无法使用 **Full body** 全身追踪。头显与操作电脑接入同一局域网。
- **操作电脑：** 完成第 2 节的统一安装和构建；XRoboToolkit PC Service 安装在 `.deps/pc_service/`，不用另行安装。
- **头显：** 从 [XRoboToolkit Unity Client v1.1.1 Releases](https://github.com/XR-Robotics/XRoboToolkit-Unity-Client/releases/tag/v1.1.1) 下载 `XRoboToolkit-PICO-1.1.1.apk`。普通包不兼容时改用 `XRoboToolkit-PICO-1.1.1-SDK29.apk`，不需要 `.unitypackage`。可在头显浏览器下载并用文件管理器安装；也可开启开发者模式和 USB 调试，连接操作电脑后，在 APK 所在目录执行（使用 SDK29 包时替换文件名）：

  ```bash
  adb install -r XRoboToolkit-PICO-1.1.1.apk
  ```

#### 4.1.2 Pico 连接与校准 SOP（三步）

1. **启动接收服务｜操作电脑 · 终端 1。** 从 SONIC 根目录执行，并保持终端打开：

   ```bash
   ./bin/sonic service
   ```

2. **连接头显｜操作电脑 → Pico。** 在操作电脑查看与 Pico 同网段的 IPv4 地址：

   ```bash
   ip -br -4 address
   ```

   在头显打开 XRoboToolkit Unity Client，把查到的**操作电脑 IP**填入 **PC Service**，然后连接。

3. **校准并发送｜Pico。** 选择 **Full body**，确认手柄和身体追踪器都已连接，按头显提示完成体态标定，再开启 **Send Data**。


### 4.2 启动和退出仿真

开启 **Send Data** 后，保持终端 1 运行，再启动仿真。

1. **终端 2：** 从 SONIC 根目录启动仿真：

   ```bash
   ./bin/sonic sim
   ```

   等 MuJoCo 窗口打开后，再开终端 3。

2. **终端 3：** 从 SONIC 根目录启动 Pico 仿真发送：

   ```bash
   ./bin/sonic pico-sim
   ```

   按 [Pico 操作方式](usage-examples.md#12-遥操作方式)切入活动模式，确认 `tracker.log` 显示 `CONTROL`，且仿真响应输入。
3. **退出：** 先停止动作、退出全身跟踪，再依次对 `pico-sim`、`sim`、`service` 按 `Ctrl+C`，等待进程退出。

## 5. PC2 实机部署与预检

**以下仅供实机。** Pico 和键盘共用同一套 PC2 部署：操作电脑复制一次，在机器人上的 PC2 容器内准备和构建一次。日常启动直接选第 6 或第 7 节。

### 5.1 设备、固件与镜像

- 灵犀 X2 T2D5（X2 T2.5），配套 HAL 和 MC；PC2 为 ARM64 Jetson（Ubuntu 22.04、Python 3.10、ROS 2 Humble、JetPack 6.2 / L4T R36.4.3）。
- 先按 [AimDK 官方文档](https://x2-aimdk.agibot.com)选择对应 SDK 版本，完成「快速开始 → 在容器中开发」。在 PC2 确认已有基础镜像 `localhost/agi/aimdk-dev:dev`，本仓以它构建 `localhost/sonic-x2:pc2`。
- 操作电脑能访问 PC2，PC2 能访问运控板 PC0（SoC0）；两端需有 `rsync`，各至少预留 5 GiB，另为日志留空间。Pico 路线还需头显与操作电脑同一局域网。

### 5.2 操作电脑配置与同步

**操作电脑 · SONIC 根目录。** 编辑 `config/robot.env`，保留 `参数名=值` 格式。换机器人后重新核对并同步。

| 参数 | 设置 |
| --- | --- |
| `SOC1_HOST` | 必填，操作电脑可访问的 PC2 IP |
| `SOC0_HOST` | PC2 可访问的运控板 PC0 IP（按实际设备配置） |
| `SOC1_USER` | PC2 SSH 用户名，默认 `agi` |
| `SOC0_EM_PORT` / `ROS_DOMAIN_ID` | 按设备配置，默认 `50080` / `0` |
| `ROBOT_NAME` | 日志中的机器人名称，默认 `x2` |

```bash
./tools/copy-robot.sh
```

按提示输入 `SOC1_HOST` 对应的 PC2 IP。一次命令会校验并复制两套资源：Pico 模型进入 PC2 的常规模型目录，步态资源进入 `~/sonic-x2/offline-bundle/`，预编译 GPU 运行包以压缩文件同步到 `assets/pc2/onnxruntime-gpu/`。

### 5.3 PC2 宿主机复用或构建镜像

**PC2 宿主机。** 首次部署执行下列命令；在中国可给 `build_image.sh` 加 `-cn`（清华 Ubuntu Ports 源）。镜像指纹一致时会复用镜像。

```bash
cd ~/sonic-x2
./app/gear_sonic_deploy/container/build_image.sh &&
./app/gear_sonic_deploy/container/run.sh
```

日常进入已有容器，在 PC2 宿主机执行：

```bash
cd ~/sonic-x2
./app/gear_sonic_deploy/container/run.sh
```

源码在容器内挂载为 `/workspace/sonic-x2`。如提示镜像、挂载或后端配置不匹配，先结束现场控制和编译任务，再从宿主机停止旧 `sonic-pc2` 容器。重建会丢弃旧容器的可写层，项目目录及构建缓存仍保留。确认旧容器已停止后，在 PC2 宿主机执行：

```bash
cd ~/sonic-x2
./app/gear_sonic_deploy/container/run.sh --recreate
```

### 5.4 容器内准备模型、编译与预检

**机器人上的 PC2 容器内 · 默认 GPU 后端。** 执行一次，统一安装依赖、校验或导入模型、构建并运行两套预检。在中国可给 `build.sh` 加 `-cn`。

```bash
cd /workspace/sonic-x2
./app/gear_sonic_deploy/container/build.sh
```

构建会校验并解压预编译 ARM64 GPU ONNX Runtime（约 512 MiB 压缩包），复用已有校验通过的解压目录，不重新编译 ONNX Runtime。Pico 和键盘使用同一个容器及共用 Tracker。`run.sh` 从 PC2 宿主机挂载 NVIDIA CDI 设备、CUDA 工具链和 cuDNN 运行库；当前 GPU 路线要求匹配的 CUDA 12.6/cuDNN 9。CPU 容器不能原地变更后端。可显式设置 `SONIC_PC2_BACKEND=cpu` 保留 CPU 路线。

GPU 预检不启动控制，检查 CUDA 前向计算。运行日志中核对 Pico Planner 的 `active=...CUDAExecutionProvider`、键盘的 `G1 PLANNER BACKEND: cuda`，及共用 Tracker 的 `TRACKER BACKEND: cuda`。键盘未安装专用 CUDA Graph 模型时使用普通 CUDA，不降级为 CPU。

## 6. Pico 遥操作真机

### 6.1 Pico 安全须知

完成第 5 节。现场人员按厂商要求设置支撑或吊装保护、清空活动区域、确认硬件急停随时可用。紧急情况优先使用**硬件急停**。软件停止手势为按住 A+X，在约一秒内完成至少三次双扳机按下和松开；继续快速重复会进入 DAMP，机器人可能缓慢下沉。软件手势不能替代硬件急停。

### 6.2 Pico 启动与验收

1. **操作电脑。** 若已有实机会话，先按[正常退出流程](#63-pico-正常停止与退出)停止会话。`service` 会重启当前用户的接收服务并断开头显。确认旧会话已退出后，从 SONIC 根目录启动接收服务：

   ```bash
   ./bin/sonic service
   ```

   保持终端打开。Pico 安装 [XRoboToolkit Unity Client v1.1.1](https://github.com/XR-Robotics/XRoboToolkit-Unity-Client/releases/tag/v1.1.1)，与操作电脑接入同一局域网。头显的 **PC Service** 填**操作电脑 IP**，不是 PC2 IP。连接后选 **Full body**、完成标定并开启 **Send Data**。

2. **机器人 · 启动前。** 由现场人员按厂商流程停止 `pnc`、`perception` 和 `slam`（`aima em stop <应用名>`），避免原生导航栈抢占算力。Pico 遥操作启动前要求 MC 正常运行。如果之前为键盘控制停了 MC，先确认键盘会话已退出，再从机器人的 PC2 宿主机登录运控板 PC0（`10.0.1.40`，对应第 5.2 节的 `SOC0_HOST`），在 PC0 上执行：

   ```bash
   aima em start mc
   ```

   确认机器人处于 **Standing Default**，HAL 和 MC 正常，再继续。
3. **机器人上的 PC2 容器内。** 运行以下命令。若提示旧控制进程占用端口，先从旧终端正常退出并确认 MC 交接。出现 `Stop MC and launch policy? [y/N]` 时，核对 PC0 地址、模型、关节配置和现场安全条件，再由现场人员确认是否交接；输入 `n` 可取消。

   ```bash
   cd /workspace/sonic-x2
   ./bin/sonic stack
   ```

   保持 SSH 打开。确认 Tracker 显示 `kind=native_dual_head` 和 `CONTROL`，使用 Pico Locomotion 模式时确认 KPlanner 持续输出参考，且无 `FATAL` 或持续的数据过期提示。
4. **操作电脑 · 新终端。** 从 SONIC 根目录启动实机转发：

   ```bash
   ./bin/sonic pico-robot
   ```

   核对终端显示的 PC2 IP 与 `SOC1_HOST` 一致。
5. **Pico 手柄 · 启用遥操作。** 初始模式为 `OFF`。同时按下 **A + B + X + Y**，然后松开；等 `pico-robot` 终端显示已切换到 `LOCOMOTION`，再按 [Pico 操作方式](usage-examples.md#12-遥操作方式)操作。

### 6.3 Pico 正常停止与退出

1. 松开行走扳机、摇杆归零，等机器人停稳。若处于全身跟踪，按「右扳机+B」返回 LOCOMOTION；若正在录制，长按 Y 保存并确认路径。
2. 先在操作电脑的 `pico-robot` 终端按 `Ctrl+C`；再在 PC2 的 `stack` 终端按一次 `Ctrl+C`，等待 MC 接管并确认机器人恢复厂商站立状态。
3. 确认接管后再关闭 SSH，按需退出 `service`，并按厂商流程恢复原生导航栈（`slam` → `perception` → `pnc`）。若交接超时，保持 SSH 打开，确认 MC 状态并保存日志，联系技术支持。

## 7. 键盘步态真机

完成桌面闭环验收及第 5 节的 PC2 部署。**键盘控制在机器人上的 PC2 容器内运行，不需要 Pico。** 首次现场验收使用默认 GPU 路线，由现场人员按厂商要求确认支撑、场地、急停和关节命令控制权。键盘步态**不会自动停止或恢复 MC**。

1. **启动前 · 运控板 PC0（`10.0.1.40`）。** 现场人员按厂商流程确认机器人有可靠支撑、硬件急停可用，再从机器人的 PC2 宿主机登录 PC0，在 PC0 上执行：

   ```bash
   aima em stop mc
   ```

   确认 MC 已停止（EM 状态为 `Idel`）。再到**机器人上的 PC2 容器内**检查以下四组关节命令话题，确认均显示 `Publisher count: 0`。若仍有发布者或无法确认，不要继续。

   ```bash
   for t in leg waist arm head; do
     ros2 topic info /aima/hal/joint/$t/command
   done
   ```

2. **启动 · 机器人上的 PC2 容器内。** 执行下列命令；可先加 `--plan` 预览。按终端提示确认 DDS 发布权，依次验收站姿准备、控制交接、停止和退出。按键见 [键盘按键表](usage-examples.md#2-键盘按键和模式)。

   ```bash
   cd /workspace/sonic-x2
   ./bin/sonic locomotion real --mode 1
   ```

3. **退出：** 按 `X` 将运动目标归零，确认停稳后按 `Ctrl+C`。等待控制程序完全退出，再由现场人员按厂商流程在 PC0（`10.0.1.40`）执行 `aima em start mc` 恢复 MC。确认机器人状态后再关闭终端。目标设备上的构建、推理时延、交接和退出仍待现场验收。

## 8. PC2 所需模型

全身遥操作时，Pico 通过 XRoboToolkit 发送 SMPL 人体数据，由 SONIC 45K-dual 双头 Tracker 直接跟踪。切换到 Pico 的 Locomotion 模式后，KPlanner 使用 `x2_planner_template.onnx` 生成 X2 参考动作，再交给同一个 Tracker。两条路线都使用时，四个必需的 ONNX 文件合计约 1.53 GiB。

| 路线 | 模型 | 用途 | 大小 |
| --- | --- | --- | ---: |
| Pico Locomotion | `x2_planner_template.onnx` | KPlanner，生成参考动作 | 701.6 MiB |
| Pico 全身遥操作与 Locomotion | `x2_sonic_v16ft8_45000_dual.onnx` | SONIC 45K-dual 双头 Tracker，跟踪 Planner 输出的 X2 参考动作或 SMPL 人体数据并计算关节目标 | 73.5 MiB |
| 键盘步态 | `planner_sonic.onnx` | G1 Planner，生成步态参考 | 738.1 MiB |
| 键盘步态 | `x2_sonic_v16ft8_45000_g1.onnx` | 步态 Tracker，支持 CPU 和普通 CUDA | 55.8 MiB |
| 键盘步态（可选） | `x2_sonic_v16ft8_45000_g1_cuda.onnx` | CUDA Graph 专用 Tracker | 55.8 MiB |

可选的 CUDA Graph 模型需手动提供。缺省时，GPU 后端使用普通 CUDA。模型来源、固定版本与 SHA-256 见 [Pico 资源锁](../../ASSETS.lock.json)和[步态资源锁](../../app/locomotion/resources.lock.json)。

在操作电脑完成第 2 节的资源准备后，按[第 5.2 节](#52-操作电脑配置与同步)同步到 PC2。脚本默认同步两条路线，可用 `--pico-only` 或 `--locomotion` 单独同步对应路线。
