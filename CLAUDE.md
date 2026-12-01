# STM32H750 二轴云台控制系统 - Claude Code 指南

本文档为 Claude Code (claude.ai/code) 提供项目指导，包含关键技术点、开发规范和注意事项。

---

## 项目概述

基于 **STM32H750VBT6**（Cortex-M7，固件配置 400MHz）的高性能二轴（Pan/Tilt）步进电机云台控制系统。

### 核心特性
- **事件驱动步进控制**: TIM3/TIM4 单脉冲更新中断按实际步频驱动 S 型加减速曲线
- **TMC2209 双电机独立控制**: 独立 EN/MS1/MS2 引脚，固定 16 细分（3200 步/圈）
- **视觉伺服跟踪**: PID 闭环控制，独立 UART4 通道接收视觉数据
- **多 IMU 传感器支持**: ICM42688（软件融合）/ JY901S（硬件 Kalman）可选
- **UART 命令行 Shell**: DMA 收发，支持调试和控制
- **OLED 状态显示**: 1.3 寸 OLED 屏实时显示系统状态
- **QSPI Flash 日志**: W25Q64 8MB 存储支持日志记录

---

## 构建命令

```bash
# 配置（首次设置）
cmake -DCMAKE_COMMAND=cube-cmake -B build/Debug

# 编译
cmake --build build/Debug

# 或使用自定义包装脚本（推荐）
cube-cmake --build build/Debug --
```

### 构建输出
- `build/Debug/stm32h750.elf` - ELF 可执行文件
- `build/Debug/stm32h750.hex` - HEX 烧录文件

### 构建系统说明
- **CMake + Ninja** 生成器
- **工具链**: ARM GCC None EABI (13.3.1+st.9)
- **FPU**: FPv5-D16 硬件浮点 (`-mfloat-abi=hard`)
- **浮点 printf**: 链接参数 `-u _printf_float` 启用浮点格式化输出
- **栈大小**: 增加至 2KB (`_Min_Stack_Size = 0x800`) 以支持浮点 printf

> **注意**: 新增或删除文件后，务必修改 `CMakeLists.txt` 中的 `target_sources`

---

## 关键内存架构

STM32H7 具有多个 RAM 区域，DMA 访问能力不同：

| 区域 | 地址 | 大小 | DMA 可访问 |
|------|------|------|------------|
| DTCM | 0x20000000 | 128KB | **否** (DMA1 无法访问) |
| RAM | 0x24000000 | 512KB | 是 |
| RAM_D2 | 0x30000000 | 288KB | 是 |
| RAM_D3 | 0x38000000 | 64KB | 是 |

**DMA 缓冲区必须放置在 RAM_D2**，使用 `__attribute__((section(".dma_buffer")))`。链接脚本在 RAM_D2 中定义了 `.dma_buffer` 段。如果缓冲区放在 DTCM，DMA 传输将失败。

---

## 引脚分配

### 步进电机 — TMC2209 双独立控制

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

### UART
- **Shell (USART1)**: TX=PB14, RX=PB15 — DMA 收发，命令行交互
- **视觉数据 (UART4)**: TX=PC10, RX=PC11 — 460800 baud，视觉伺服专用

### I2C 设备
- **IMU (ICM42688)**: PC4 (SCL), PB7 (SDA) - 软件 I2C
- **IMU (JY901S)**: PB10 (SCL), PB11 (SDA) - I2C2 硬件 (DMA)
- **OLED 显示屏**: PB8 (SCL), PB9 (SDA) - I2C4 硬件

### QSPI Flash (W25Q64)
- **CLK**: PB2, **NCS**: PB6
- **IO0~IO3**: PD11, PD12, PE2, PD13

详细接线图请参考 [接线图.md](./接线图.md)

---

## 模块架构

### 步进电机控制 ([`stepper.c`](Core/Src/stepper.c) + [`scurve.c`](Core/Src/scurve.c))

**核心机制**: TIM3/TIM4 使用 PWM 单脉冲模式，每个实际脉冲周期结束后进入更新中断并调度下一步

- **脉冲生成**: TIM3/TIM4 PWM 单脉冲模式，硬件自动生成精确脉冲
- **S 型曲线**: 实时计算每一步延时，实现平滑运动
- **异步 API**: `Stepper_MoveAsync()` 调度运动，非阻塞
- **并发保护**: 主循环更新共享状态时使用短临界区，方向变化在脉冲间隙生效
- **TMC2209 驱动**: 双电机独立 EN/MS1/MS2，16 细分（3200 步/圈），CLK 接地使用内部振荡器

```c
// 异步运动 API
Stepper_MoveAsync(&motor, dir, steps, use_scurve);
Stepper_IsBusy(&motor);  // 查询电机状态

// S 型曲线参数配置
motor.MinSpeedDelay = 100;   // 最小延时（微秒）= 最高速度
motor.MaxSpeedDelay = 1000;  // 最大延时（微秒）= 起止速度
motor.AccelSteps = 500;      // 加减速段步数
```

### 云台控制 ([`gimbal.c`](Core/Src/gimbal.c))

```c
// 点对点运动控制
Point2D_t target = {.pan = 90.0f, .tilt = 45.0f};
Gimbal_Control(&gimbal, target);
Gimbal_SetHome(&gimbal);  // 设当前位置为原点
```

### 视觉伺服系统 ([`visual_servo.c`](Core/Src/visual_servo.c) + [`vision_uart.c`](Core/Src/vision_uart.c))

- **PID 闭环控制**: 像素误差 → 角度误差 → 云台运动
- **独立 UART4 通道**: 460800 baud，DMA 循环接收，与 Shell 完全分离
- **二进制协议** (9字节): `[0xAA, XH, XL, YH, YL, SEQ, FLAGS, CSUM, 0x55]`
- **死区过滤**: 减少微小抖动
- **目标丢失检测**: `FLAGS bit0`，自动暂停追踪

### IMU 传感器系统 ([`imu_adapter.c`](Core/Src/imu_adapter.c))

统一接口支持多种传感器：

| 传感器 | 宏定义 | 特点 |
|--------|--------|------|
| **ICM42688** | `SENSOR_MODE_ICM42688_ONLY` | 原始数据 + 软件互补滤波融合 |
| **JY901S** | `SENSOR_MODE_JY901S_ONLY` | 内置 Kalman 滤波，直接输出姿态角（推荐） |

**传感器切换**: 编辑 [`Core/Inc/main.h`](Core/Inc/main.h) 中的 `CURRENT_SENSOR_MODE` 宏：

```c
#define CURRENT_SENSOR_MODE SENSOR_MODE_JY901S_ONLY
```

**主要接口**:
```c
IMU_Init();                           // 初始化
IMU_Update(dt);                       // 数据更新（200Hz）
IMU_GetAngles(&pitch, &roll, &yaw);   // 获取姿态角
IMU_CalibrateGyro();                  // 陀螺校准
```

### UART Shell ([`shell.c`](Core/Src/shell.c))

- **RX**: DMA 循环模式 + NDTR 寄存器轮询，高效不定长接收
- **TX**: 环形缓冲区 + DMA 正常模式，非阻塞发送
- **命令注册表**: 表驱动命令查找，易于扩展

**可用命令**:
| 命令 | 功能 |
|------|------|
| `HELP` | 显示帮助（自动从命令表生成） |
| `GOTO <pan> <tilt>` | 移动到指定角度 |
| `HOME` | 设当前位置为原点 |
| `STATUS` | 显示当前云台状态 |
| `IMU` | 显示 IMU 传感器数据 |
| `MODE <smooth\|fast\|ultra>` | 设置运动模式 |
| `SPEED <min> <max>` | 手动设置速度延时 |
| `PID` | 显示/设置视觉伺服 PID 参数 |
| `PID KP/KI/KD <pan> <tilt>` | 设置各轴 PID 系数 |
| `PID DEAD <px>` | 设置死区大小（像素） |
| `TRACK` | 显示视觉伺服跟踪状态 |
| `MOTOR` | 显示/控制 TMC2209 电机 |
| `LOG <READ\|CLEAR\|TEST>` | 日志管理 |

**添加新命令**:
```c
// 1. 实现命令处理函数
static void Cmd_NewCmd(void) {
    // 处理逻辑，使用 strtok(NULL, " ") 获取参数
}

// 2. 在 cmdTable 中注册
static const ShellCmd_t cmdTable[] = {
    // ...
    {"NEWCMD", Cmd_NewCmd, "Description"},
    {NULL, NULL, NULL}
};
```

### DWT 计时 ([`dwt_delay.c`](Core/Src/dwt_delay.c))

- 使用 Cortex-M7 DWT 周期计数器实现微秒级延时
- 必须在启动时调用 `DWT_Init()`
- `DWT_GetMicros()` 实现 32 位计数器的 64 位软件扩展

### PID 控制器 ([`pid.c`](Core/Src/pid.c))

- 通用 PID 控制器实现，支持比例/积分/微分三项
- 被视觉伺服和云台控制模块共用

---

## 视觉子项目 ([`视觉相关/`](视觉相关/))

基于 **MaixCAM2** (Sipeed) 的视觉检测系统：

| 文件 | 功能 |
|------|------|
| `main.py` | 简化版 YOLO 目标跟踪（仅发坐标） |
| `main_cv.py` | 综合脚本：YOLO + CV 同心圆检测 + 激光轨迹追踪 |
| `target_circle_detector.py` | CV 核心模块：内角点检测 + 透视画圆 |
| `效果验证总结.md` | 算法演进、性能数据、验证结果 |

**通信**: UART4 (A21-TX, A22-RX) @ 460800 baud，通过二进制协议发送目标坐标/圆圈航点

---

## 配置宏

在 [`Core/Inc/main.h`](Core/Inc/main.h) 中：

| 宏 | 说明 |
|----|------|
| `CURRENT_SENSOR_MODE` | 选择传感器类型 (ICM42688 / JY901S / FUSION) |

---

## 中断优先级

| 中断源 | 优先级 | 原因 |
|--------|--------|------|
| **TIM3/TIM4 (步进)** | 0 | 实际步进事件优先，保证双轴脉冲连续性 |
| **DMA/UART** | 1 | 通信由 DMA 承担，避免抢占步进事件 |
| **I2C** | 2 | IMU/OLED 后台数据通道 |

---

## 校准要求

**IMU 初始化时需要校准**：

- 系统启动时自动采集数据计算陀螺仪零偏
- **上电前 2 秒内务必保持云台静止**
- 启动时晃动会导致错误的零偏值，引起角度漂移
- 运行中重新校准可调用 `IMU_CalibrateGyro()`

---

## 常见问题

### DMA 与 DTCM 内存冲突

**问题**: DMA1 无法访问 DTCM (0x20000000)，默认变量分配在此处会导致 DMA 传输错误。

**解决**: 使用 `__attribute__((section(".dma_buffer")))` 将 DMA 缓冲区放入 RAM_D2。

### 浮点 printf HardFault

**问题**: 使用 `printf("%f")` 触发 HardFault。

**原因**: 浮点格式化占用大量栈空间，默认 0x400 不够。

**解决**:
1. 链接脚本中 `_Min_Stack_Size = 0x800`
2. 链接参数添加 `-u _printf_float`

### QSPI 驱动编译错误

**问题**: 手动添加 QSPI 驱动时报错 `unknown type name 'QSPI_HandleTypeDef'`。

**解决**: 在 `stm32h7xx_hal_conf.h` 中取消注释 `HAL_QSPI_MODULE_ENABLED`。

---

## 已知问题

1. **OLED 中文字体**: 缺少 Hzk 字模数组，`OLED_ShowCHinese` 暂时禁用
2. **ICM42688 软件融合**: 未完全实现，推荐使用 JY901S
3. **Yaw 漂移补偿**: 已实现但可能需要调参
4. **视觉伺服协议扩展**: STM32 端仅支持 9 字节基础协议，10 字节圆圈追踪帧 (0xBB) 待实现

---

## 目录结构

```
stm32h750/
├── Core/
│   ├── Inc/                    # 头文件
│   │   ├── main.h              # 主配置（传感器模式、系统参数）
│   │   ├── stepper.h           # 步进电机驱动
│   │   ├── scurve.h            # S 型加减速曲线
│   │   ├── gimbal.h            # 云台控制
│   │   ├── visual_servo.h      # 视觉伺服 PID
│   │   ├── vision_uart.h       # 视觉数据串口
│   │   ├── pid.h               # PID 控制器
│   │   ├── imu_adapter.h       # IMU 统一接口
│   │   ├── icm42688.h          # ICM42688 驱动
│   │   ├── jy901s.h            # JY901S 驱动
│   │   ├── soft_i2c.h          # 软件 I2C
│   │   ├── shell.h             # 命令行 Shell
│   │   ├── oled.h              # OLED 显示
│   │   ├── w25q64.h            # QSPI Flash
│   │   ├── logger.h            # 日志系统
│   │   └── dwt_delay.h         # DWT 计时
│   └── Src/                    # 源文件（对应上述头文件）
├── Drivers/                    # STM32 HAL 库
├── 视觉相关/                   # MaixCAM2 视觉检测项目
│   ├── main.py                 # YOLO 目标跟踪
│   ├── main_cv.py              # YOLO + CV 综合脚本
│   ├── target_circle_detector.py # 同心圆检测核心
│   ├── CLAUDE.md               # 视觉项目指南
│   └── 效果验证总结.md         # 算法验证报告
├── cmake/                      # CMake 工具链配置
├── STM32H750XX_FLASH.ld        # 链接脚本
├── CMakeLists.txt              # CMake 构建配置
├── stm32h750.ioc               # STM32CubeMX 配置
├── README.md                   # 项目说明
├── CLAUDE.md                   # 本文档
├── 总结.md                     # 技术总结
└── 接线图.md                   # 引脚连接图
```
