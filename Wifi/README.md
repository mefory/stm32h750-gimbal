# ESP32-S3 + PC 实时调试链路

当前调试架构使用 Windows 移动热点，不再由 ESP32-S3 提供热点、网页或文件存储。

```text
MaixCAM2 --UDP 5005--> ESP32-S3 --UART4 460800--> STM32H750
MaixCAM2 <--UDP 5006-- ESP32-S3 <--UART4 460800-- STM32H750
    |                         |
    +--UDP 5100--> PC         +--UDP 5101 + TCP 23--> PC
                               http://127.0.0.1:8765
```

## 网络参数

Windows 移动热点：

```text
SSID: 666
Password: 12345689
```

MaixCAM2、ESP32-S3和电脑都通过DHCP接入同一个热点。网段不写死：
`10.41.84.x`、`192.168.137.x`等都可以。ESP根据本机IP和掩码计算广播地址，
每秒向UDP 5006发送发现包；Maix收到后自动将控制流从广播切换为直连ESP。
Maix诊断镜像使用受限广播，电脑根据UDP数据源自动识别两端IP。

电脑默认不转发控制帧，避免与正常的Maix→ESP直连产生重复包。只有确认热点隔离
客户端时，才使用 `--control-relay` 启动冗余转发；ESP仍会用完整帧和100ms窗口
去重，`0xC0`回复由电脑转回Maix UDP 5006。

手机网络只作为Windows热点的上游网络。三端调试数据全部在本地局域网传输，
即使手机没有互联网连接也不影响云台控制和日志采集。

## ESP32-S3职责

`Wifi.ino`只保留实时链路：

1. Maix `0xAA/0xBB` UDP帧转STM32 UART4。
2. STM32 `0xC0` 模式帧和 `0xC1` 圈进度帧转回Maix UDP 5006。
3. TCP 23透明转发STM32 USART1 Shell、实时Trace和完整Trace Dump。
4. UDP 5101上报ESP链路计数、堆内存、循环最大耗时和UART写入状态。

`TRACE LIVE/AUTO/STOP/DUMP/STATUS` 命令会由ESP转换为8字节 `0xD0` 控制帧，
通过已经验证双向可用的视觉UART4送入STM。Trace文本和二进制数据仍由STM PB14
经ESP GPIO16单向返回电脑，因此GPIO15→PB15异常时也能完成实时记录和Dump。

ESP固件不再包含HTTP页面、LittleFS、设备端CSV或大容量记录缓冲。

## 接线

```text
视觉链路 UART1:
ESP32-S3 GPIO18 RX  <- STM32 PC10 UART4_TX
ESP32-S3 GPIO17 TX  -> STM32 PC11 UART4_RX

调试链路 UART2:
ESP32-S3 GPIO16 RX  <- STM32 PB14 USART1_TX
ESP32-S3 GPIO15 TX  -> STM32 PB15 USART1_RX

ESP32-S3 GND        <-> STM32 GND
```

两端均为3.3V逻辑，不能接5V串口模块。

## 启动电脑服务

先开启Windows热点，再运行：

```powershell
python tools/live_debug_server.py --open-browser
```

页面地址：

```text
http://127.0.0.1:8765
```

第一次运行时Windows可能询问防火墙权限，需要允许专用网络访问。服务监听：

```text
UDP 5100: Maix逐包发送记录和追踪状态
UDP 5101: ESP转发结果和运行状态
TCP 23:   PC主动连接ESP，收发STM32 Shell/Trace
```

ESP和Maix的IP会根据UDP数据源自动识别。页面显示Maix IP后，可直接使用SSH进行
脚本部署、应用重启和图片下载；逐帧数据仍使用UDP镜像，避免SSH轮询影响视觉帧率。

## 记录与自动分析

点击“开始60秒”后：

1. 电脑建立新的会话目录。
2. 向STM32发送 `TRACE LIVE 50` 和 `TRACE AUTO 60 100`。
3. Maix、ESP和STM实时数据边接收边写入电脑。
4. 页面滚动计算误差RMS、丢靶率、过零次数和实时采样率。
5. STM32显示 `SAVE DONE` 后，电脑自动发送 `TRACE DUMP`。
6. 完整性校验通过后自动运行 `tools/trace_dump.py`。

输出目录：

```text
视觉2.0/debug_live/YYYYMMDD_HHMMSS_record_60s/
  maix_tx.csv
  maix_track.csv
  esp_vision.csv
  stm_live.csv
  stm_shell.log
  stm_uart.raw
  stm_trace.bin
  summary.json
  analysis/
    trace.csv
    trace_diagnostics.png
    trace_err_vs_speed.png
```

`TRACE LIVE 0`关闭实时STM数据，`TRACE LIVE 50`或`TRACE LIVE 100`设置采样率。
实时帧固定40字节并带CRC16；队列拥堵时STM整帧丢弃并累计drop，不会发送错位半帧。

## 构建

ESP32-S3：

```powershell
D:/Arduino/arduino-cli.exe compile `
  --fqbn esp32:esp32:esp32s3 `
  --build-path build/wifi `
  Wifi
```

STM32使用项目原有Debug配置构建。MaixCAM2上传 `视觉2.0/main.py`，或部署
`视觉2.0/app.yaml` 对应的 `w123` 应用。

## 重要限制

STM32 USART1当前仍是115200 baud。热点带宽不会缩短完整Trace Dump的串口时间；
约192KB数据理论最低需要约17秒。50Hz实时Trace只占约2KB/s，不影响正常Shell和
云台控制。完整Dump期间STM会主动停止云台，避免阻塞主循环时保持旧速度命令。
