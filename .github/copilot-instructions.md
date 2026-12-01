# Copilot Instructions for STM32H750 Gimbal Project

## Project Overview
This is a high-performance Pan/Tilt Gimbal controller on STM32H750VBT6 (Cortex-M7, 480MHz).
- **Core Loop**: `TIM6` interrupt @ 100kHz drives the stepper motor S-curve planner.
- **Drivers**: HAL-based, with specific hardware handling for stepping and UART DMA.
- **Build System**: CMake + Ninja.

## Critical Memory & DMA Rules
**DMA cannot access DTCM (0x20000000).**
- **Rule**: All DMA buffers (UART RX/TX, IMU I2C buffers) MUST be placed in `RAM_D2`.
- **Implementation**: Use `__attribute__((section(".dma_buffer")))` for any buffer passed to HAL DMA functions.
- **Example**:
  ```c
  // CORRECT
  static uint8_t RxBuffer[256] __attribute__((section(".dma_buffer")));
  // WRONG (will cause DMA errors)
  static uint8_t RxBuffer[256];
  ```

## Architecture & Modules
### Stepper Control (`stepper.c`, `scurve.c`)
- **Mechanism**: Non-blocking S-curve acceleration.
- **Hardware**:
  - `TIM6`: Logic timing (100kHz ISR).
  - `TIM3_CH1` (Pan) / `TIM4_CH3` (Tilt): PWM One-Pulse Mode for precise step generation.
- **Concurrency**: Use `__DMB()` barriers when modifying volatile motor states shared with ISR.

### UART Shell (`shell.c`)
- **RX**: Circular DMA `HAL_UART_Receive_DMA`. Poll `NDTR` to detect new bytes.
- **TX**: RingBuffer + Normal DMA. Check `State == UART_STATE_READY` before transmitting.

### Visual Servo (`visual_servo.c`)
- **Protocol**: 9-byte binary protocol on **UART4** (separate from Debug UART1).
- **Control**: Position PID loop updates target angles based on pixel error.

### Sensors (`imu_adapter.c`)
- **Supported**: ICM42688 (Raw+Complementary) and JY901S (Hardware Fusion).
- **Switching**: Modify `CURRENT_SENSOR_MODE` in `Core/Inc/main.h`.

## Build & Workflow
- **CMake**: New source files must be manually added to `target_sources` in `CMakeLists.txt`.
- **Float Support**: Linker requires `-u _printf_float`.
- **Stack**: Minimum stack size is set to `0x800` (2KB) to support float formatting.

## Common Pitfalls
1. **ISR Priorities**:
   - **DMA/UART**: Priority 0 (Highest). Preempts stepping.
   - **TIM6 (Stepper)**: Priority 1.
   - *Note*: This configuration prioritizes communication stability. Ensure TIM6 ISR is efficient (< 5us) to avoid jitter.
2. **Calibration**: System assumes stationary start for 2 seconds to calibrate Gyro bias.
3. **QSPI**: Requires `HAL_QSPI_MODULE_ENABLED` in `stm32h7xx_hal_conf.h` (manual enable often needed).

## Coding Conventions
- **Delays**: Use `DWT_Delay_us()` for microsecond precision; avoid `HAL_Delay` inside critical ISRs.
- **Logging**: Use `Shell_Printf` for debug output (supports float).
- **Status**: Visual feedback via OLED (I2C4).
