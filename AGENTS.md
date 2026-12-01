# AGENTS.md

本文件为 ZCode / Claude Code 等 AI 编码代理提供**系统级**导航。
单板详情请配合阅读 `README.md`（STM32 完整说明）与 `CLAUDE.md`（开发规范）。

---

## 仓库性质：三端协同的视觉伺服云台系统

这是一个 **2025 全国电赛 E 题（自瞄）** 的完整机器人项目，物理上由三个独立的
嵌入式设备组成，**通过 UART + UDP 协同**。`stm32h750` 仓库是 monorepo，同时持有
三端的源代码：

```
                ┌─────────────────────────────────────────────────────┐
                │                 手机 / PC（调试端）                  │
                │   浏览器 http://192.168.4.1   或   TCP 192.168.4.1:23 │
                └───────────────┬─────────────────────────────────────┘
                                │ HTTP / TCP（WiFi AP: Robot_Link）
                                ▼
┌───────────────────┐  UDP 5005/5006   ┌──────────────────┐  UART4  ┌────────────────────┐
│    MaixCAM2       │ ───────────────▶ │   ESP32-S3       │ ──────▶ │     STM32H750      │
│  （视觉前端）      │   0xAA / 0xBB    │  （通信中枢）     │ 460800  │   （运动控制）      │
│  YOLO + OpenCV    │ ◀─────────────── │  Wifi.ino        │ ◀────── │   云台 + 视觉伺服    │
│  视觉相关/ 视觉2.0/ │    0xC0 模式回传  │  透明转发+环形记录 │ UART4   │   Core/             │
└───────────────────┘                  │                  │ ──────▶ │                     │
                                       │  GPIO16/15 UART2  │ USART1  │  PB14/PB15 Shell    │
                                       │  ← STM32 USART1   │ 115200  │                     │
                                       └──────────────────┘         └────────────────────┘
```

### 三个子项目（**改 A 不应破坏 B/C**）

| 子项目 | 目录 | 设备 | 运行平台 | 语言 |
|---|---|---|---|---|
| **运动控制固件** | `Core/`、`Drivers/`、根目录构建文件 | STM32H750VBT6 | Bare metal (Cortex-M7，固件400MHz) | C |
| **通信中枢** | `Wifi/Wifi.ino` | ESP32-S3 | Arduino Core | C++ (Arduino) |
| **视觉前端** | `视觉相关/`（v1）、`视觉2.0/`（v2） | MaixCAM2 | MaixPy (MicroPython) | Python |

辅助工具 `tools/`（Python）跑在开发 PC 上，用于离线分析三端 trace 日志。

### 两个视觉版本的关系（**重要**）

- **`视觉相关/`（v1.0.x）**：YOLO 检测 A4 黑框 + CV 同心圆检测 + 激光画圆。  
  `main_cv.py` + `target_circle_detector.py` 双文件，使用 9 字节 `0xAA` 靶心帧 + 10 字节 `0xBB` 圆航点帧。
- **`视觉2.0/`（v2.0.x）**：紫激光两阶段追踪器（COARSE→LOCK_PENDING→FINE→HOLD）。  
  仅 `main.py` 单文件，**复用 STM32 端原 9 字节 `0xAA` 协议**，FLAGS bit1-2 仅作诊断用。
  两个 `app.yaml` 的 `id` 不同（`z123` vs `w123`），可同时部署到不同 MaixCAM2。

两者**不互相依赖**，是同一赛事不同子题/不同迭代策略的并行方案。

---

## 关键协议（三端共享契约，改一处需同步三处）

| 方向 | 帧头 | 长度 | 用途 | 定义文件 |
|---|---|---|---|---|
| Maix → STM32 | `0xAA` | 9B | 靶心坐标（X/Y/SEQ/FLAGS/CSUM） | `Core/Src/vision_uart.c`、`视觉相关/main_cv.py`、`视觉2.0/main.py` |
| Maix → STM32 | `0xBB` | 10B | 圆圈航点（仅 v1 用） | `视觉相关/main_cv.py` |
| STM32 → Maix | `0xC0` | 7B | 模式命令（SEARCH/CENTER/CIRCLE6） | `Core/Src/gimbal.c` 或 `main.c` |

ESP32（`Wifi/Wifi.ino`）**不重新定义任何业务协议**，仅做透明转发 + UDP↔UART 桥接 + 环形记录。
修改帧格式时三处（STM32/Maix v1/Maix v2）必须一起改。

### ESP32 热点固定参数（设备互通依赖）

```
SSID: Robot_Link   Password: 12345678   IP: 192.168.4.1
UDP listen: 5005   UDP reply: 5006   HTTP: 80   TCP shell: 23
```

视觉脚本中的 `WIFI_SSID` / `ESP32_UDP_IP` 必须与此一致。

---

## 构建 / 烧录命令（**均已在本地实测通过**）

### 工具链前提（本机已装好，新机器需照此安装）

| 工具 | 路径 / 来源 | 版本（实测） |
|---|---|---|
| STM32 GCC | `C:\STM32-Toolchain\bundles\gnu-tools-for-stm32\13.3.1+st.9\bin\` | 13.3.1+st.9 |
| STM32Cube `cube` launcher | `C:\Users\<user>\.vscode\extensions\stmicroelectronics.stm32cube-ide-core-1.3.0-win32-x64\resources\binaries\win32\x86_64\cube.exe` | （随 VS Code 扩展） |
| `cube` 管理的 cmake / ninja | 通过 `cube --list` 查询（自动选 cmake 4.3.1+st.1 / ninja 1.13.2+st.1） | 自动 |
| Arduino CLI | `D:\Arduino\arduino-cli.exe` | 1.4.1，已装 `esp32:esp32@3.3.7` 核心 |
| OpenOCD（烧录用） | 项目根 `openocd.cfg` | — |

> **关键点**：VS Code 输出里的 `cube-cmake` 是 CMake Tools 扩展的别名包装，
> **命令行必须用 `cube cmake`**（不带连字符）。直接调 `cube-cmake.exe` 会因找不到
> `cube` 上下文而报 `'cube' command is not available in current context`。

### STM32 固件（**已实测：46/46 通过，FLASH 57%, RAM_D2 65.72%**）

```bash
# 1) 设置 PATH（每次新 shell 都要做）
export PATH="/c/STM32-Toolchain/bundles/gnu-tools-for-stm32/13.3.1+st.9/bin:$PATH"
CUBE="/c/Users/<user>/.vscode/extensions/stmicroelectronics.stm32cube-ide-core-1.3.0-win32-x64/resources/binaries/win32/x86_64/cube.exe"

# 2) 配置（首次或改了 CMakeLists.txt / .ioc 后执行）
"$CUBE" cmake --preset Debug        # 或 --preset Release

# 3) 编译
"$CUBE" cmake --build build/Debug

# 4) 产物（位于 build/Debug/）
#    stm32h750.elf   - ELF（调试用，含符号）
#    stm32h750.hex   - HEX（烧录用）
#    stm32h750.map   - 内存映射
```

- 工具链文件：`cmake/gcc-arm-none-eabi.cmake`（定义 `arm-none-eabi-` 前缀和 `-mcpu=cortex-m7 -mfpu=fpv5-d16 -mfloat-abi=hard`）
- 预设文件：`CMakePresets.json`（Debug / Release 两个 preset，均用 Ninja 生成器）
- **新增/删除 `.c` 文件后必须改 `CMakeLists.txt` 的 `target_sources`**（这是高频踩坑点）
- 烧录：`openocd -f openocd.cfg` 或 STM32CubeProgrammer，把 `.elf` 或 `.hex` 烧到 0x08000000

### ESP32-S3 固件（**已实测：FLASH 30%, RAM 35% 通过**）

```bash
# 1) 首次需确认已装 esp32 核心
/d/Arduino/arduino-cli.exe core list | grep esp32:esp32

# 2) 编译（用 Espressif 官方 S3 通用板型）
/d/Arduino/arduino-cli.exe compile \
  --fqbn esp32:esp32:esp32s3box \
  --build-path build/wifi \
  Wifi

# 3) 产物（位于 build/wifi/）
#    Wifi.ino.bin              - 应用固件
#    Wifi.ino.bootloader.bin   - bootloader
#    Wifi.ino.partitions.bin   - 分区表
#    Wifi.ino.merged.bin       - 合并整包（地址 0x0）
#    Wifi.ino.elf              - ELF（调试用）
#    flash_args                - esptool 烧录参数
```

- **无外部 Arduino 库依赖**（仅用 Arduino 内置的 LittleFS / WiFi / WiFiUdp）
- 若用其他 S3 板型，可改 `--fqbn` 为 `adafruit_feather_esp32s3_nopsram` 等
- 烧录：`/d/Arduino/arduino-cli.exe upload -p COM5 --fqbn esp32:esp32:esp32s3box Wifi`
  （或用 esptool.py 配合 `flash_args`）

### MaixCAM2 视觉脚本

不编译，直接上传到设备 `/root/`（或用 MaixVision 部署 `app.yaml`）。详见
`视觉相关/CLAUDE.md`。两个版本互不冲突：
- `视觉相关/app.yaml`（id=z123）→ 部署 v1 画圆方案
- `视觉2.0/app.yaml`（id=w123）→ 部署 v2 紫激光追踪

### PC 端分析工具（`tools/`，不依赖运行环境）
```bash
python tools/trace_dump.py    --file trace_out/stm_trace.bin --out trace_out/wifi_latest
python tools/merge_vision_debug.py --maix debug/tx.csv --esp esp_vision.csv \
                                   --stm trace_out/wifi_latest/trace.csv \
                                   --out trace_out/wifi_latest/merged_vision.csv
python tools/analyze_data.py   # 解析 视觉相关/数据.md 中的 VSDEBUG 记录
```

> 所有 `build/` 产物已被 `.gitignore` 排除，无需手动清理。

---

## STM32 模块边界（修改时务必分层）

```
应用层    │ main.c (AimMode 状态机) → gimbal.c (云台策略)
─────────┼────────────────────────────────────────────
控制层    │ visual_servo.c (速度环 PID) → pid.c
          │                            ↘
─────────┼────────────────────────────────────────────
驱动层    │ stepper.c + scurve.c (TIM3/TIM4 事件驱动 PWM 单脉冲)
          │ vision_uart.c (UART4 DMA) │ imu_adapter.c (ICM42688/JY901S)
          │ shell.c (USART1 DMA)     │ oled.c / w25q64.c / logger.c
─────────┼────────────────────────────────────────────
HAL 层    │ Drivers/STM32H7xx_HAL_Driver（CubeMX 生成，勿手改）
```

- `visual_servo.c` 只调 `Stepper_SetVelocity()`，**不应直接动 TIM 寄存器**
- `vision_uart.c` 与 `shell.c` 物理隔离（UART4 vs USART1），互不影响
- `imu_adapter.c` 是统一接口，切换传感器改 `Core/Inc/main.h` 的 `CURRENT_SENSOR_MODE`
- `trace_logger.c` 是 100Hz 环形 trace 缓冲，配合 ESP32 的 `TRACE DUMP` 命令导出

---

## 必须遵守的硬约束（违反会引发难以排查的 bug）

1. **DMA 缓冲区必须放在 RAM_D2（0x30000000）**：  
   用 `__attribute__((section(".dma_buffer")))`。放在 DTCM（0x20000000）会导致 DMA1 静默失败。
2. **浮点 printf 需 2KB 栈**：链接脚本 `_Min_Stack_Size = 0x800` + 链接参数 `-u _printf_float`。
3. **中断优先级**：TIM3/TIM4（步进）=0，DMA/UART=1，I2C=2，不可颠倒，否则可能产生脉冲间隔抖动。
4. **上电 2 秒内保持云台静止**：JY901S / ICM42688 在做零偏校准。
5. **IWDG 已启用（~33s 超时）**：主循环必须每 10ms 喂狗；长时间阻塞会触发复位。
6. **TMC2209 双电机各自独立 EN/MS1/MS2**：固定 16 细分（3200 步/圈），CLK 接地用内部 RC。
7. **STM32 与 ESP32 都是 3.3V 逻辑**，禁止接 5V 串口模块。

---

## Windows 文件编辑 / 补丁约定

原生 Windows 下，PowerShell 将多行参数转交给临时 `apply_patch.bat` 时可能截断补丁；
修改文件按以下优先级执行：

1. **原生补丁工具优先**：若当前会话直接提供 `apply_patch` 工具，优先使用该工具。
2. **直接补丁引擎作为回退**：若 `Get-Command apply_patch` 指向临时 `.bat`，禁止向该包装器传递多行补丁；可动态解析 `codex.exe`，将完整补丁作为单个参数传给
   `--codex-run-as-apply-patch`。若沙箱拒绝执行，应申请范围明确的单次授权，禁止擅自降低沙箱级别或修改全局配置。
3. **`node_repl` 精确编辑**：直接补丁引擎不可用且当前会话提供 `node_repl` 时，可使用 Node.js `fs` API 修改文件。写入前必须验证旧文本的匹配次数符合预期（通常恰好一次），并只写入目标文件。
4. **保持文件格式**：文本文件统一保持 UTF-8、无 BOM、LF 换行；禁止因编辑工具导致整文件换行符或编码变化。
5. **避免高风险重写**：除非用户明确要求，不使用 PowerShell `Set-Content`、`Out-File` 或无匹配次数检查的正则表达式整文件重写源代码。
6. **编辑后核查**：检查目标文件差异及 `git diff --check`；不得覆盖、格式化或清理用户已有的无关改动。

---

## Git 规范（已通过 `.gitattributes` + `.gitignore` 强制约束）

- **换行符统一 LF**（仓库 + 工作区均 LF）。本仓库已设 `core.autocrlf=false`，
  新克隆者无需再配置；已克隆者执行 `git rm --cached -r . && git reset --hard` 一次即可。
- **二进制文件**（`.a/.lib/.o/.elf/.bin/.hex/.map/.png/.jpg/.zip/.icf`）禁止做换行符转换。
- **trace 与视觉调试产物已忽略**：`trace_out/`、`trace_out_latest/`、`视觉2.0/debug*/`、
  `视觉2.0/数据/`、`视觉*/dist/`、`__pycache__/`。
- **根目录散落的 `main.py` / `main_cv.py` / `protocol.py` 已忽略**（正式版在 `视觉相关/` 下）。
- 提交风格：`<type>(<scope>): 中文简述`，type 用 `feat/fix/chore/docs/refactor`。

---

## 改动前应先读的文档

| 场景 | 必读 |
|---|---|
| 改 STM32 引脚 / 时钟 / 外设 | `stm32h750.ioc`、`接线图.md`、`README.md` 的硬件章节 |
| 改视觉伺服协议 | 本文件的「关键协议」表 + `Core/Src/vision_uart.c` + 对应 Maix 脚本 |
| 改 ESP32 转发逻辑 | `Wifi/README.md`（三端调试流程很复杂，必读） |
| 改视觉算法 | `视觉相关/CLAUDE.md`（v1 技术决策与性能数据） |
| 改 IMU / 校准 | `Core/Src/imu_adapter.c`、`JY901S底盘前馈第一阶段调试指南.md` |
| 调视觉伺服抖动 / 追不上 | `视觉相关/数据.md` + `tools/analyze_data.py`（已有 VSDEBUG 分析流程） |
| STM32 整体架构 / 开发规范 | `CLAUDE.md`（最详细） |

---

## 已知未完成 / 易踩坑点

- OLED 中文字模 `OLED_ShowChinese` 已禁用（缺 Hzk 字模数组）。
- ICM42688 软件融合未完全实现，生产用 `SENSOR_MODE_JY901S_ONLY`。
- 视觉伺服的 10 字节 `0xBB` 圆航点帧仅 v1 支持，v2.0 不发送。
- `trace_out/` 下 CSV 的 `tick-frame_tick` 只是「UART 收包到 100Hz 控制环采纳」的等待，
  **不等于** MaixCAM2 拍照到执行的端到端延迟；端到端分析需用 `tools/merge_vision_debug.py`
  按 `SEQ+X+Y+FLAGS` 三端对齐。
