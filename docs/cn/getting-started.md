# 快速开始

[English](../en/getting-started.md)

第一次使用，按顺序完成 **第 1 节 → 第 2 节（仅 Pico）→ 第 4 节**。成功时，MuJoCo 仿真窗口里的虚拟 X2 会响应 Pico 输入。这个过程不连接机器人，也不用改 `config/robot.env`。

## 目录

1. [选择路线与检查环境](#1-选择路线与检查环境)
2. [安装、准备模型并编译](#2-安装准备模型并编译)
3. [键盘步态仿真](#3-键盘步态仿真)
4. [Pico 遥操作仿真](#4-pico-遥操作仿真)
5. [PC2 实机部署与预检](#5-pc2-实机部署与预检)
6. [Pico 遥操作真机](#6-pico-遥操作真机)
7. [键盘步态真机](#7-键盘步态真机)
8. [PC2 所需模型](#8-pc2-所需模型)

## 1. 选择路线与检查环境

Pico 桌面仿真需要带图形桌面的 Ubuntu 22.04 x86_64 操作电脑、Python 3.10、ROS 2 Humble，以及能联网下载依赖和模型的环境。安装脚本会安装缺少的 ROS 2 Humble 依赖。首次准备还需本仓库的 `assets/sonic-x2-operator-resources-1.0.2.tar.xz`（约 40 MiB；含仿真网格和提示音）以及约 868 MiB 的 Git LFS 模型空间，另需为依赖、编译和日志预留空间。桌面仿真使用 CPU，不需要 CUDA 或 GPU 运行包。设备清单见[第 4.1 节](#41-连接和校准-pico)。**键盘和 ROS 步态是候选功能，闭环仍待验收。** 实机才需要部署 PC2（机器人上的计算机）；先验证对应的桌面仿真，再考虑实机。

| 环境 | Pico 遥操作 | 键盘步态 |
| --- | --- | --- |
| **仿真** | [§4 Pico 仿真](#4-pico-遥操作仿真) | [§3 键盘仿真](#3-键盘步态仿真) |
| **实机**（先做一次 [§5 PC2 部署](#5-pc2-实机部署与预检)） | [§6 Pico 实机](#6-pico-遥操作真机) | [§7 键盘实机](#7-键盘步态真机) |

## 2. 安装、准备模型并编译

### 2.1 第一次使用：只安装 Pico 路线

1. 使用已安装 Git LFS 的 Git 克隆本仓库。在操作电脑打开包含 `README.md` 和 `bin/sonic` 的项目目录；下文称它为 **SONIC 根目录**。
2. **操作电脑 · SONIC 根目录。** 在这里打开终端，安装依赖、Pico 接收服务和模型。首次安装系统依赖时，按提示输入 `sudo` 密码：

   使用前核对[第三方声明](../../THIRD_PARTY_NOTICES-cn.md#2-模型权重)。先用 Git LFS 取回所需模型，再运行安装脚本；安装时不从上游重复下载权重。

   ```bash
   git lfs pull --include="app/models/planner_sonic.onnx,app/models/x2_sonic_v16ft8_45000_dual.onnx"
   ./app/gear_sonic/install.sh --pico-only
   ```

3. 看到「安装与资源准备完成」后，在同一终端编译并运行启动前检查：

   ```bash
   ./tools/build-pc.sh --pico-only
   ```

4. 命令成功退出后，继续[连接和校准 Pico](#41-连接和校准-pico)。如果下载或校验失败，先查[模型下载与校验](faq.md#1-模型下载与校验)。

### 2.2 候选功能：同时准备 Pico 和键盘步态

只体验 Pico 时跳过本小节。需要同时准备两条路线时，在操作电脑的 SONIC 根目录执行默认安装和构建：

```bash
git lfs pull --include="app/models/*.onnx"
./app/gear_sonic/install.sh
```

在中国可加 `-cn`；首次安装系统依赖时按提示输入 `sudo` 密码。脚本安装依赖、Pico 接收服务和 MuJoCo，并校验本地模型、准备 CPU 步态资源。看到「安装与资源准备完成」后，在同一目录执行：

```bash
./tools/build-pc.sh
```

构建只编译一次共用组件，准备步态 IK 库，并运行两套预检；可加 `--jobs N` 限定并行度。换电脑时重新执行上述两步。步态准备会校验并自动解压 `assets/sonic-x2-locomotion-resources-1.0.2.tar.xz`，复用操作端资源包里的匹配文件，其余资源按[步态资源锁](../../app/locomotion/resources.lock.json)下载。离线时可将已校验的资源按相对路径放入 `offline-bundle/`。Pico 模型来源与固定版本见[资源锁](../../ASSETS.lock.json)。

**模型位置：** 三个必需 ONNX 都在 `app/models/`，见本页模型表。Pico 与键盘使用不同 Tracker；Pico 摇杆和键盘共享 G1 Planner。可选键盘 CUDA Graph 权重不在这三个文件内。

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

   `--mode 1` 是初始步态模式。组合仿真启动 G1 Planner、Tracker 和 MuJoCo 桥。无图形桌面时加 `--headless`；只想预览启动计划时加 `--plan`。
2. 按一次 `Enter` 准备站姿，等终端提示 `interpolation done` 后再按一次 `Enter` 进入控制。操作见[键盘按键表](usage-examples.md#2-键盘按键和模式)。
3. 按 `Ctrl+C` 并等待会话退出。重启时会尝试清理当前用户在本目录中已失去启动器的仿真进程；若本机 ZeroMQ 的姿态参考端口 `17558`、调试数据端口 `17557` 或会话命令端口 `17553` 仍被占用，会显示监听信息。完整闭环和退出仍待验收。

## 4. Pico 遥操作仿真

**只在操作电脑运行。** Pico 与操作电脑接入同一局域网。不要在实机遥操作期间启动 Pico 仿真：`service` 会重启当前用户的接收服务并断开头显，`pico-sim` 也会替换同一仓库目录中的发送会话。

### 4.1 连接和校准 Pico

#### 4.1.1 前置准备

- **设备：** 推荐 Pico 4，也支持 Pico 4 Ultra。准备配套手柄和 PICO Motion Tracker；只有头显和手柄无法使用 **Full body** 全身追踪。头显与操作电脑接入同一局域网。
- **操作电脑：** 完成第 2 节的统一安装和构建；XRoboToolkit PC Service v1.0.0 安装在 `.deps/pc_service/`，不用另行安装。
- **头显：** 从 [XRoboToolkit Unity Client v1.1.1 Releases](https://github.com/XR-Robotics/XRoboToolkit-Unity-Client/releases/tag/v1.1.1) 下载 `XRoboToolkit-PICO-1.1.1.apk`。普通包不兼容时改用 `XRoboToolkit-PICO-1.1.1-SDK29.apk`，不需要 `.unitypackage`。可在头显浏览器下载并用文件管理器安装；也可在操作电脑另行安装 Android Platform Tools（安装脚本不提供 `adb`），在头显开启开发者模式和 USB 调试。用 USB 连接并在头显确认授权后，在操作电脑的 APK 所在目录执行（使用 SDK29 包时替换文件名）：

  ```bash
  adb install -r XRoboToolkit-PICO-1.1.1.apk
  ```

#### 4.1.2 启动接收服务、连接和校准

以下设置均在头显上的 XRoboToolkit Unity Client 内检查：

| 设置 | 填写或选择 | 如何确认 |
| --- | --- | --- |
| **PC Service** | 操作电脑与头显同一局域网的 IPv4 地址，例如 `192.168.1.25`；以实际查询结果为准，不填机器人 PC2 地址。 | 按步骤 2 查询地址并连接。 |
| **追踪模式** | **Full body**（全身追踪）。 | 手柄和身体追踪器都已连接，按头显提示完成标定。 |
| **Send Data** | 完成标定后开启。 | 按第 4.2 节检查发送端和仿真响应。 |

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

**执行位置：操作电脑 · SONIC 根目录。** 开启 **Send Data** 后，保持终端 1 运行。`pico-sim` 只向本机发送数据，仿真使用 CPU 推理。启动仿真会清理上次遗留的仿真进程，也可能结束当前用户占用仿真端口的进程；如端口仍被占用，见[仿真排查](faq.md#2-mujoco-窗口与桌面仿真)。

1. **终端 2：** 从 SONIC 根目录启动仿真：

   ```bash
   ./bin/sonic sim
   ```

   首次加载可能需要几十秒。等 MuJoCo 窗口打开后，再开终端 3。

2. **终端 3：** 从 SONIC 根目录启动 Pico 仿真发送：

   ```bash
   ./bin/sonic pico-sim
   ```

3. **验证全身跟踪。** 在手柄上同时按下 **A + B + X + Y** 后松开，等终端 3 显示 `LOCOMOTION`（摇杆移动模式）。保持摇杆居中，按住右扳机并按 **B** 切到全身跟踪。看到 `WHOLE-BODY ENGAGED` 和 `body OK` 后，小幅抬手，观察虚拟 X2 是否跟随。从终端 2 打印的 `logs/sim_<时间戳>/` 打开 `tracker.log`，核对是否进入 `CONTROL`。有窗口但不跟随时，见[仿真与 Pico 连接排查](faq.md#2-mujoco-窗口与桌面仿真)。

4. **退出。** 停止动作，按「右扳机 + B」退出全身跟踪。依次在终端 3（`pico-sim`）、终端 2（`sim`）、终端 1（`service`）按 `Ctrl+C`，等各进程退出。其他按键和录制方式见 [Pico 操作方式](usage-examples.md#12-遥操作方式)。

## 5. PC2 实机部署与预检

**以下仅供实机。** Pico 和键盘共用同一套 PC2 部署：操作电脑复制一次，在机器人上的 PC2 容器内准备和构建一次。日常启动直接选第 6 或第 7 节。

> **实机接管安全（Pico 和键盘均适用）：** SONIC 接管时，机器人可能突然动作、失稳或摔倒。接管前，必须按厂商要求吊起机器人并做好防坠，清空危险区域，由专人在危险区外值守硬件急停；厂商允许时，由受训人员在安全位置握住颈后把手辅助稳住机身。使用者须自行评估现场风险，并依法承担实机操作产生的风险和后果。

### 5.1 设备、固件与镜像

- 灵犀 X2 T2D5（X2 T2.5），配套 HAL 和 MC；PC2 为 ARM64 Jetson（Ubuntu 22.04、Python 3.10、ROS 2 Humble、JetPack 6.2 / L4T R36.4.3）。
- 先按 [AimDK 官方文档](https://x2-aimdk.agibot.com)选择对应 SDK 版本，完成「快速开始 → 在容器中开发」。在 PC2 确认已有基础镜像 `localhost/agi/aimdk-dev:dev`，本仓以它构建 `localhost/sonic-x2:pc2`。
- 默认 GPU 后端还要求 PC2 宿主机具备可供 Podman 使用的 NVIDIA CDI 设备配置、可读写的 GPU 设备节点（按设备权限配置，通常由 `video` 组授权）、CUDA 12.6 开发工具链（`nvcc` 和头文件）及匹配的 cuDNN 9 运行库。容器脚本挂载这些宿主机组件，不负责安装。
- 操作电脑能访问 PC2，PC2 能访问运控板 PC1（脚本配置中为 `SOC0_HOST`）；两端需有 `rsync`，各至少预留 5 GiB，另为日志留空间。Pico 路线还需头显与操作电脑同一局域网。

### 5.2 操作电脑配置与同步

**操作电脑 · SONIC 根目录。** 编辑 `config/robot.env`，保留 `参数名=值` 格式。换机器人后重新核对并同步。执行默认同步前，先完成第 2.2 节，准备两条路线的资源。

| 参数 | 设置 |
| --- | --- |
| `SOC1_HOST` | 必填。填写机器人端 PC2 的 IP 地址，操作电脑须能访问该地址。 |
| `SOC0_HOST` | PC2 可访问的运控计算单元 PC1 的 IP（按实际设备配置） |
| `SOC0_EM_PORT` | PC1 的环境管理器（EM）HTTP 端口，默认 `50080`；仅当设备配置不同时修改。 |
| `ROS_DOMAIN_ID` | 键盘步态实机启动读取此项；默认 `0`，以设备配置为准。 |

```bash
./tools/copy-robot.sh
```

按提示输入机器人端 PC2 的 IP 地址，与 `SOC1_HOST` 的填写值一致。同步脚本不从配置读取 SSH 目的地，固定使用 `agi` 账号，将文件写入该账号的 `~/sonic-x2/`。默认校验并复制两条路线的资源：所选标准模型放入 `app/models/`，其余步态资源放入 `offline-bundle/`，并同步 GPU 与 CPU 运行包。仅部署 Pico 时，给同步脚本和第 5.4 节的构建脚本都加 `--pico-only`，无需先准备键盘模型。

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

仅部署 Pico 时，按第 5.2 节加 `--pico-only`。默认构建会校验并解压预编译 ARM64 GPU ONNX Runtime（约 512 MiB 压缩包），复用已有校验通过的解压目录，不重新编译 ONNX Runtime。Pico 和键盘使用同一个容器，但各自加载对应的 Tracker 权重。`run.sh` 从 PC2 宿主机挂载 NVIDIA CDI 设备、CUDA 工具链和 cuDNN 运行库；当前 GPU 路线要求匹配的 CUDA 12.6/cuDNN 9。可选 CPU 路线在同步和创建容器时均设置 `SONIC_PC2_BACKEND=cpu`。已有容器不能原地切换后端。

GPU 预检不启动控制，检查 CUDA 前向计算。运行日志中核对 Pico 和键盘均显示 `G1 PLANNER BACKEND: cuda`，及对应 Tracker 的 `TRACKER BACKEND: cuda`。键盘未安装专用 CUDA Graph 模型时使用普通 CUDA，不降级为 CPU。

## 6. Pico 遥操作真机


### 6.1 Pico 安全须知

完成第 5 节，并确认满足其中的实机接管安全要求。紧急情况优先使用**硬件急停**。软件停止手势为按住 A+X，在约一秒内完成至少三次双扳机按下和松开；继续快速重复会进入 DAMP，机器人可能缓慢下沉。软件手势不能替代硬件急停。

### 6.2 Pico 启动与验收

1. **操作电脑。** 若已有实机会话，先按[正常退出流程](#63-pico-正常停止与退出)停止会话。`service` 会重启当前用户的接收服务并断开头显。确认旧会话已退出后，从 SONIC 根目录启动接收服务：

   ```bash
   ./bin/sonic service
   ```

   保持终端打开。Pico 安装 [XRoboToolkit Unity Client v1.1.1](https://github.com/XR-Robotics/XRoboToolkit-Unity-Client/releases/tag/v1.1.1)，与操作电脑接入同一局域网。头显的 **PC Service** 填**操作电脑的局域网 IP 地址**。机器人端 PC2 的 IP 地址填在 `SOC1_HOST`。连接后选 **Full body**、完成标定并开启 **Send Data**。

2. **机器人 · 启动前。** 按厂商流程释放原生导航栈占用的计算资源，确认上一控制会话已退出。在运控计算单元 PC1（机器人内网地址 `10.0.1.40`）执行 `aima em get-app mc`，确认 MC 为 `Running`。**不要手动关闭 MC**；若未运行，先按厂商流程恢复。下一步的启动脚本会在现场人员确认后自动交接。
3. **机器人上的 PC2 容器内。** 运行以下命令。若提示旧控制进程占用端口，先从旧终端正常退出。出现 `Stop MC and launch policy? [y/N]` 时，核对 `SOC0_HOST`、模型、关节配置和现场安全条件，再由现场人员确认是否交接；输入 `n` 可取消。

   ```bash
   cd /workspace/sonic-x2
   ./bin/sonic stack
   ```

   保持 SSH 打开。确认 Tracker 显示 `kind=native_dual_head` 和 `CONTROL`，使用 Pico Locomotion 模式时确认 G1 Planner 输出参考，且无 `FATAL` 或持续的数据过期提示。
4. **操作电脑 · 新终端。** 从 SONIC 根目录启动实机转发：

   ```bash
   ./bin/sonic pico-robot
   ```

   核对终端显示的机器人端 PC2 IP 地址与 `SOC1_HOST` 一致。
5. **Pico 手柄 · 启用遥操作。** 初始模式为 `OFF`。同时按下 **A + B + X + Y**，然后松开；等 `pico-robot` 终端显示已切换到 `LOCOMOTION`，再按 [Pico 操作方式](usage-examples.md#12-遥操作方式)操作。

### 6.3 Pico 正常停止与退出

1. 松开行走扳机、摇杆归零，等机器人停稳。若处于全身跟踪，按「右扳机+B」返回 LOCOMOTION；若正在录制，长按 Y 保存并确认路径。
2. 先在操作电脑的 `pico-robot` 终端按 `Ctrl+C`；再在 PC2 的 `stack` 终端按一次 `Ctrl+C`，等待 MC 接管并确认机器人恢复厂商站立状态。
3. 确认接管后再关闭 SSH，按需退出 `service`，并按厂商流程恢复原生导航栈（`slam` → `perception` → `pnc`）。若交接超时，保持 SSH 打开，确认 MC 状态并保存日志，联系技术支持。

### Pico 摇杆与全身跟踪

1. 先用桌面仿真验收。现场不要在新链路完成闭环验收前用于日常操作。操作电脑与 PC2 同步更新代码；当前 Pico 入口通过回传 Tracker 单调时钟判断指令新鲜度，不依赖两端系统时钟一致。保持 `x2_debug` 反馈可达，等待发送端显示 `freshness=robot_feedback`。旧发送端或显式关闭反馈时，仍需将两端系统时钟同步至相差小于 100 ms。
2. `CONTROL` 就绪后，同时按 A+B+X+Y 进入 `LOCOMOTION`。先松开左扳机，再按住使能：左摇杆前后、侧移，右摇杆左右转向。松开左扳机停车。
3. 停稳后按住右扳机并按 B，在 `LOCOMOTION` 与 `WHOLE_BODY` 之间切换。具体操作见[遥操作方式](usage-examples.md#12-遥操作方式)。

## 7. 键盘步态真机

完成桌面闭环验收及第 5 节的 PC2 部署，并遵守其中的实机接管安全要求。**键盘控制在机器人上的 PC2 容器内运行，不需要 Pico。** 首次现场验收使用默认 GPU 路线，由现场人员按厂商要求确认关节命令控制权。键盘步态**不会自动停止或恢复 MC**。

1. **启动前 · 机器人 PC1（内网地址 `10.0.1.40`）。** 确认已按第 5 节吊装防坠、清场，且硬件急停可用。由现场人员手动关闭原生运控 MC，再查询状态：

   ```bash
   aima em stop-app mc
   aima em get-app mc
   ```

   确认 MC 已停止且没有其他关节命令发布者，再启动键盘步态。
2. **启动 · 机器人上的 PC2 容器内。** 仅在确认满足交接条件后按现场验收流程执行。可先加 `--plan` 预览；按键约定见[键盘按键表](usage-examples.md#2-键盘按键和模式)。

   ```bash
   cd /workspace/sonic-x2
   ./bin/sonic locomotion real --mode 1
   ```

3. **退出。** 确认会话完全退出后，由现场人员按厂商流程恢复 MC 并确认设备状态。目标设备上的构建、推理时延、交接和退出仍待现场验收。

## 8. PC2 所需模型

Pico 全身遥操作仍直接跟踪 SMPL。Pico 摇杆与键盘共用 G1 Planner 及重定向；三个标准 ONNX 合计约 868 MiB。共享链路尚未完成真机闭环验收。

| 路线 | 模型 | 用途 | 大小 |
| --- | --- | --- | ---: |
| Pico 全身遥操作与 Locomotion | `x2_sonic_v16ft8_45000_dual.onnx` | SONIC 45K-dual 双头 Tracker，跟踪 Planner 输出的 X2 参考动作或 SMPL 人体数据并计算关节目标 | 73.5 MiB |
| Pico 摇杆仿真／键盘步态 | `planner_sonic.onnx` | G1 Planner，生成步态参考 | 738.1 MiB |
| 键盘步态 | `x2_sonic_v16ft8_45000_g1.onnx` | 步态 Tracker，支持 CPU 和普通 CUDA | 55.8 MiB |
| 键盘步态（可选） | `x2_sonic_v16ft8_45000_g1_cuda.onnx` | CUDA Graph 专用 Tracker | 55.8 MiB |

可选的 CUDA Graph 模型需手动提供。缺省时，GPU 后端使用普通 CUDA。模型来源、固定版本与 SHA-256 见 [Pico 资源锁](../../ASSETS.lock.json)和[步态资源锁](../../app/locomotion/resources.lock.json)。

在操作电脑完成第 2 节的资源准备后，按[第 5.2 节](#52-操作电脑配置与同步)同步到 PC2。脚本默认同步两条路线，可用 `--pico-only` 或 `--locomotion` 单独同步对应路线。
