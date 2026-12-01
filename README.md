# STM32H750 二轴云台控制系统

<p align="center">
  <img src="https://img.shields.io/badge/MCU-STM32H750VBT6-blue" alt="MCU">
  <img src="https://img.shields.io/badge/Core-Cortex--M7%20400MHz-green" alt="Core">
  <img src="https://img.shields.io/badge/Language-C-orange" alt="Language">
  <img src="https://img.shields.io/badge/Build-CMake-red" alt="Build">
</p>

基于 **STM32H750VBT6**（Cortex-M7，固件配置 400MHz）的高性能二轴（Pan/Tilt）步进电机云台控制系统。

## ✨ 功能特性

- 🚀 **事件驱动步进控制**: TIM3/TIM4 PWM 单脉冲 + 更新中断，仅在实际步频下调度 S 型曲线
- 🎯 **视觉伺服跟踪**: 速度环 PID 闭环控制，独立 UART4 通道，自动追踪视觉目标
- 🔧 **TMC2209 双独立控制**: 独立 EN/MS1/MS2 引脚，固定 16 细分（3200 步/圈）
- 🧭 **多 IMU 传感器支持**: ICM42688（软件融合）/ JY901S（硬件 Kalman）可选
- 💬 **UART 命令行 Shell**: DMA 收发，支持实时调试和控制
- 📺 **OLED 状态显示**: 1.3 寸 OLED 屏实时显示系统状态
- 💾 **QSPI Flash 日志**: W25Q64 8MB 存储，支持日志记录与读取

## 📁 项目结构

```
stm32h750/
├── Core/
│   ├── Inc/                    # 头文件
│   └── Src/
│       ├── main.c              # 主程序入口 + AimMode 状态机
│       ├── stepper.c           # 步进电机驱动（TIM3/TIM4 事件驱动 PWM）
│       ├── scurve.c            # S 型加减速曲线算法
│       ├── gimbal.c            # 云台控制逻辑
│       ├── visual_servo.c      # 视觉伺服速度环控制
│       ├── vision_uart.c       # 视觉数据串口接收 (UART4)
│       ├── pid.c               # 通用 PID 控制器
│       ├── imu_adapter.c       # IMU 统一适配层
│       ├── icm42688.c          # ICM42688 驱动
│       ├── jy901s.c            # JY901S 驱动
│       ├── soft_i2c.c          # 软件 I2C 驱动
│       ├── shell.c             # UART 命令行 Shell
│       ├── oled.c              # OLED 显示驱动
│       ├── w25q64.c            # QSPI Flash 驱动
│       ├── logger.c            # Flash 日志系统
│       └── dwt_delay.c         # DWT 微秒级延时
├── Drivers/                    # STM32 HAL 库
├── 视觉相关/                   # MaixCAM2 视觉检测项目
│   ├── main_cv.py              # YOLO + CV 综合脚本
│   ├── target_circle_detector.py # CV 同心圆检测核心模块
│   └── 效果验证总结.md         # 算法验证报告
├── cmake/                      # CMake 工具链配置
├── STM32H750XX_FLASH.ld        # 链接脚本
├── CMakeLists.txt              # CMake 构建配置
├── stm32h750.ioc               # STM32CubeMX 配置文件
├── README.md                   # 本文档
├── CLAUDE.md                   # Claude Code 开发指南
├── 总结.md                     # 技术总结
└── 接线图.md                   # 引脚连接图
```

## 🛠️ 硬件配置

### 核心参数

| 项目 | 配置 |
|------|------|
| **MCU** | STM32H750VBT6 (Cortex-M7) |
| **主频** | 400MHz（VOS1，HSI PLL 配置） |
| **FPU** | FPv5-D16 (硬件浮点，双精度) |
| **TIM3 / TIM4** | 1MHz 计数基准，按实际步频产生单脉冲和更新中断 |

### 内存布局

| 区域 | 地址 | 大小 | 说明 |
|------|------|------|------|
| **DTCM** | 0x20000000 | 128KB | 默认数据区（DMA1 无法访问） |
| **RAM** | 0x24000000 | 512KB | 常规 RAM，DMA 可访问 |
| **RAM_D2** | 0x30000000 | 288KB | DMA 缓冲区专用 |
| **RAM_D3** | 0x38000000 | 64KB | 备用 RAM，DMA 可访问 |

> ⚠️ **重要**: DMA 缓冲区必须使用 `__attribute__((section(".dma_buffer")))` 放置在 RAM_D2 区域

### 引脚分配

#### 步进电机驱动 — TMC2209 双独立控制

| 轴 | 功能 | 引脚 | 说明 |
|:---|:---|:---|:---|
| **Pan (水平)** | Step | PC6 | TIM3_CH1 PWM 单脉冲模式 |
| | Dir | PD1 | 方向控制 |
| | Enable | PD4 | 低电平有效 |
| | MS1 | PD5 | 高电平 (16 细分) |
| | MS2 | PD6 | 高电平 (16 细分) |
| **Tilt (俯仰)** | Step | PD14 | TIM4_CH3 PWM 单脉冲模式 |
| | Dir | PD3 | 方向控制 |
| | Enable | PD7 | 低电平有效 |
| | MS1 | PD8 | 高电平 (16 细分) |
| | MS2 | PD9 | 高电平 (16 细分) |
| **共用** | CLK | GND | 使用 TMC2209 内部 12MHz RC 振荡器 |

#### 传感器与外设

| 模块 | 接口 | 引脚 | 说明 |
|:---|:---|:---|:---|
| **Debug UART** | TX/RX | PB14 / PB15 | USART1，Shell 命令行 |
| **Vision UART** | TX/RX | PC10 / PC11 | UART4，460800 baud 视觉数据专用 |
| **IMU (ICM42688)** | SCL/SDA | PC4 / PB7 | 软件 I2C |
| **IMU (JY901S)** | SCL/SDA | PB10 / PB11 | I2C2 硬件 (DMA) |
| **OLED Display** | SCL/SDA | PB8 / PB9 | I2C4 硬件 |

#### QSPI Flash (W25Q64)

| 信号 | 引脚 |
|:---|:---|
| **QSPI_CLK** | PB2 |
| **QSPI_BK1_NCS** | PB6 |
| **QSPI_BK1_IO0~3** | PD11 / PD12 / PE2 / PD13 |

> 详细的引脚连接请参考 [接线图.md](./接线图.md)

## 🔧 编译与烧录

### 环境要求

- **工具链**: ARM GCC None EABI (13.3.1+)
- **构建工具**: CMake 3.20+, Ninja
- **IDE**: STM32CubeIDE / VS Code + Cortex-Debug

### 编译命令

```bash
# 配置（首次）
cmake -DCMAKE_COMMAND=cube-cmake -B build/Debug

# 编译
cmake --build build/Debug

# 或使用项目封装脚本（推荐）
cube-cmake --build build/Debug --
```

### 输出文件

- `build/Debug/stm32h750.elf` - ELF 可执行文件
- `build/Debug/stm32h750.hex` - HEX 烧录文件

> **注意**: 新增或删除文件后，务必修改 `CMakeLists.txt` 中的 `target_sources`

## 📖 使用指南

### Shell 命令

通过串口 (USART1, 115200 8N1) 连接后，可使用以下命令：

| 命令 | 功能 |
|:---|:---|
| `HELP` | 显示帮助信息（自动从命令表生成） |
| `GOTO <pan> <tilt>` | 移动到指定角度（度） |
| `HOME` | 设置当前位置为原点 (0, 0) |
| `STATUS` | 显示当前云台状态 |
| `IMU` | 显示 IMU 传感器数据 |
| `MODE <smooth\|fast\|ultra>` | 设置运动模式 |
| `SPEED <min> <max>` | 手动设置速度延时（微秒） |
| `PID` | 显示/设置视觉伺服 PID 参数 |
| `PID KP/KI/KD <pan> <tilt>` | 设置各轴 PID 系数 |
| `PID DEAD <px>` | 设置死区大小（像素） |
| `TRACK` | 显示视觉伺服跟踪状态 |
| `TRACKMODE <position\|velocity>` | 切换追踪模式 |
| `MOTOR` | 显示/控制 TMC2209 电机状态 |
| `VSDEBUG <0\|1>` | 视觉伺服调试输出开关 |
| `LOG TEST` | 写入测试日志 |
| `LOG READ` | 读取所有日志 |
| `LOG CLEAR` | 清除日志区域（耗时较长） |

### AimMode 瞄准模式

通过按键（PA0）循环切换瞄准模式，OLED 实时显示：

| 模式 | 说明 |
|:---|:---|
| `SEARCH` | 寻找目标，找到后锁定靶心 |
| `CENTER` | 持续跟踪靶心坐标 |
| `CIRCLE6` | 周期重扫 CV，按设定时长发送半径 6cm 圆航点 |

`视觉2.0/main_circle_lap.py` 提供紫激光闭环画圆版本：按时间连续推进圆相位，
并使用 JY901S 检测到的四次约 90 度转弯校正到 25%/50%/75%/100%。
具体协议、部署和调参见 `视觉2.0/画圆一圈说明.md`。

### 传感器切换

在 [`Core/Inc/main.h`](Core/Inc/main.h) 中修改：

```c
// 传感器模式定义
#define SENSOR_MODE_ICM42688_ONLY  1  // 仅 ICM42688（互补滤波）
#define SENSOR_MODE_JY901S_ONLY    2  // 仅 JY901S（内置 Kalman）
#define SENSOR_MODE_FUSION        3  // 双传感器融合（未完全实现）

// 当前传感器模式（修改此处切换）
#define CURRENT_SENSOR_MODE SENSOR_MODE_JY901S_ONLY
```

### 代码示例

```c
// 云台点对点运动控制
Point2D_t target = {.pan = 90.0f, .tilt = 45.0f};
Gimbal_Control(&gimbal, target);
Gimbal_SetHome(&gimbal);  // 设当前位置为原点

// 异步步进电机控制
Stepper_MoveAsync(&motor, dir, steps, use_scurve);
while (Stepper_IsBusy(&motor)) { /* 等待运动完成 */ }

// 速度环控制 (视觉伺服)
Stepper_SetVelocity(&motor, velocity_deg_per_sec);

// IMU 数据获取
IMU_Update(dt);
float pitch, roll, yaw;
IMU_GetAngles(&pitch, &roll, &yaw);
```

## ⚙️ 模块说明

### 步进电机驱动 ([`stepper.c`](Core/Src/stepper.c))

- **事件驱动调度**: TIM3_CH1 (Pan) / TIM4_CH3 (Tilt) 每个实际脉冲周期结束后调度下一步
- **PWM 单脉冲输出**: 固定 2μs 高电平，ARR 按目标步进周期动态更新
- **S 型曲线加减速** 实现平滑运动（[`scurve.c`](Core/Src/scurve.c)）
- **双模式**: 位置模式 (`Stepper_MoveAsync`) + 速度模式 (`Stepper_SetVelocity`)
- **TMC2209 独立控制**: 双电机各自独立 EN/MS1/MS2，16 细分固定

### 云台控制 ([`gimbal.c`](Core/Src/gimbal.c))

- **GOTO 模式**: 点对点 S 曲线加减速运动
- **Track 模式**: 视觉伺服追踪，支持位置环和速度环两种模式
- 两轴同时运动，平滑加减速

### 视觉伺服系统 ([`visual_servo.c`](Core/Src/visual_servo.c))

- **速度环控制**: `Stepper_SetVelocity()` 直接控制电机角速度
- **独立 UART4 通道**: 460800 baud，DMA 循环接收，与 Shell 完全分离
- **协议格式**: `[0xAA, XH, XL, YH, YL, SEQ, FLAGS, CSUM, 0x55]` (9字节)
- **死区过滤**: 减少微小抖动
- **目标丢失检测**: 自动暂停追踪
- **AimMode 支持**: SEARCH / CENTER / CIRCLE6 三种瞄准模式

### IMU 传感器 ([`imu_adapter.c`](Core/Src/imu_adapter.c))

统一接口适配多种传感器：
- **ICM42688**: 原始数据 + 软件互补滤波融合
- **JY901S**: 内置 Kalman 滤波，直接输出姿态角（推荐）

## ⚠️ 注意事项

1. **校准要求**: 上电后 **2 秒内保持云台静止**，用于 IMU 零偏校准
2. **DMA 缓冲区**: 必须放置在 RAM_D2 区域，否则 DMA 传输失败
3. **栈空间**: 使用浮点 printf 需要 2KB 栈空间 (`_Min_Stack_Size = 0x800`)
4. **中断优先级**: TIM3/TIM4 步进优先级 0，DMA/UART 优先级 1，I2C 优先级 2
5. **看门狗**: 已启用 IWDG 独立看门狗（~33s 超时），主循环 10ms 喂狗

## 📝 更新记录

| 日期 | 内容 |
|:---|:---|
| 2026-06 | **[重构]** TMC2209 双独立控制：拆分共用 EN→PD4/PD7，新增独立 MS1/MS2 |
| 2026-06 | **[新增]** AimMode 瞄准模式状态机 (SEARCH/CENTER/CIRCLE6) |
| 2026-06 | **[重构]** 视觉伺服切换为速度环 (`Stepper_SetVelocity`) |
| 2026-06 | **[新增]** IWDG 独立看门狗 (~33s 超时) |
| 2026-06 | **[新增]** Shell 命令 TRACKMODE、MOTOR、VSDEBUG |
| 2026-01 | **[新增]** 视觉伺服系统 (visual_servo.c + vision_uart.c) + UART4 通道 |
| 2026-01 | **[增强]** Shell 新增 PID、TRACK 命令支持实时调参 |
| 2026-01 | **[新增]** QSPI W25Q64 驱动及 Flash 日志系统 |
| 2025-01 | 重构 IMU 模块，统一传感器接口 |
| 2024-12 | 增加 OLED 显示模块、ICM42688 驱动 |

## 📚 相关文档

- [CLAUDE.md](./CLAUDE.md) - Claude Code 开发指南
- [总结.md](./总结.md) - 详细技术总结
- [接线图.md](./接线图.md) - 硬件引脚连接图
- [视觉相关/](./视觉相关/) - MaixCAM2 视觉检测子项目

## 📄 许可证

本项目暂未指定开源许可证。

## 🤝 贡献

欢迎提交 Issue 和 Pull Request！

---

<p align="center">Made with ❤️ for STM32 Embedded Development</p>
