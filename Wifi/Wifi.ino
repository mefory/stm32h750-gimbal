/*
 * ESP32-S3 station-mode bridge for the STM32H750 + MaixCAM2 project.
 *
 * The Windows hotspot is the network hub. This firmware intentionally has no
 * web UI and performs no flash logging. It keeps the realtime path small:
 *   1. MaixCAM2 UDP vision frames -> STM32 UART4.
 *   2. STM32 UART4 mode/lap-progress frames -> MaixCAM2 UDP.
 *   3. PC TCP port 23 <-> STM32 USART1 shell and binary trace stream.
 *   4. Compact ESP link telemetry -> PC UDP port 5101.
 */

#include <Arduino.h>
#include <cstdio>
#include <cstring>
#include <WiFi.h>
#include <WiFiClient.h>
#include <WiFiUdp.h>

// ==================== Windows hotspot ====================
static const char *WIFI_SSID = "666";
static const char *WIFI_PASSWORD = "12345689";
static const uint32_t WIFI_CONNECT_TIMEOUT_MS = 15000;
static const uint32_t WIFI_RETRY_MS = 5000;

// ==================== Network ports ====================
static const uint16_t VISION_UDP_PORT = 5005;
static const uint16_t MAIX_REPLY_PORT = 5006;
static const uint16_t TCP_DEBUG_PORT = 23;
static const uint16_t PC_TELEMETRY_PORT = 5101;

// ==================== STM32 UARTs ====================
static const int VISION_UART_RX_PIN = 18;
static const int VISION_UART_TX_PIN = 17;
static const uint32_t VISION_UART_BAUD = 460800;

static const int DEBUG_UART_RX_PIN = 16;
static const int DEBUG_UART_TX_PIN = 15;
static const uint32_t DEBUG_UART_BAUD = 115200;

HardwareSerial VisionSerial(1);
HardwareSerial DebugSerial(2);
WiFiUDP udp;
WiFiServer tcpDebugServer(TCP_DEBUG_PORT);
WiFiClient tcpDebugClient;

static bool networkServicesStarted = false;
static uint32_t lastWifiRetryMs = 0;
static uint32_t bootId = 0;

static IPAddress maixIp;
static uint16_t maixPort = 0;
static uint32_t lastMaixPacketMs = 0;

static uint32_t statUdpVision = 0;
static uint32_t statUartCmd = 0;
static uint32_t statBadUdp = 0;
static uint32_t statBadUart = 0;
static uint32_t statDebugRx = 0;
static uint32_t statDebugTx = 0;
static uint32_t statDebugDrops = 0;
static uint32_t statTraceControl = 0;
static uint32_t statSeqGaps = 0;
static uint32_t statSeqDuplicates = 0;
static uint32_t statVisionUartFails = 0;
static bool hasVisionSeq = false;
static uint8_t lastVisionSeq = 0;
static bool hasAcceptedAa = false;
static uint8_t lastAcceptedAa[9];
static uint32_t lastAcceptedAaMs = 0;
static uint32_t loopMaxUs = 0;

static uint8_t uartCmdBuf[8];
static uint8_t uartCmdIdx = 0;
static uint8_t uartCmdLen = 0;
static char tcpCommandBuf[128];
static size_t tcpCommandLen = 0;
static uint8_t traceControlSeq = 0;

static const size_t DEBUG_TCP_TX_CAPACITY = 16384;
static uint8_t debugTcpTxBuf[DEBUG_TCP_TX_CAPACITY];
static size_t debugTcpTxHead = 0;
static size_t debugTcpTxTail = 0;
static size_t debugTcpTxCount = 0;
static uint32_t debugTcpLastProgressMs = 0;

enum TelemetryType : uint8_t {
  TELEMETRY_VISION = 1,
  TELEMETRY_STATUS = 2,
};

#pragma pack(push, 1)
struct EspVisionTelemetryV1 {
  char magic[2];
  uint8_t version;
  uint8_t type;
  uint32_t rxMs;
  uint32_t rxUs;
  uint32_t total;
  uint16_t x;
  uint16_t y;
  uint8_t seq;
  uint8_t flags;
  uint8_t seqDelta;
  uint8_t uartWritten;
  uint32_t seqGaps;
  uint32_t seqDuplicates;
  uint32_t uartWriteFails;
};

struct EspStatusTelemetryV1 {
  char magic[2];
  uint8_t version;
  uint8_t type;
  uint32_t uptimeMs;
  uint32_t bootId;
  uint32_t freeHeap;
  uint32_t minFreeHeap;
  uint32_t loopMaxUs;
  uint32_t udpVision;
  uint32_t uartCmd;
  uint32_t badUdp;
  uint32_t badUart;
  uint32_t debugRx;
  uint32_t debugTx;
  uint32_t debugDrops;
  uint32_t traceControl;
  int32_t wifiRssi;
  uint32_t maixAgeMs;
  uint8_t tcpConnected;
};
#pragma pack(pop)

static uint8_t xorBytes(const uint8_t *data, size_t first,
                        size_t lastInclusive) {
  uint8_t value = 0;
  for (size_t i = first; i <= lastInclusive; ++i) {
    value ^= data[i];
  }
  return value;
}

static bool validAaFrame(const uint8_t *data, size_t len) {
  return len == 9 && data[0] == 0xAA && data[8] == 0x55 &&
         xorBytes(data, 1, 6) == data[7];
}

static bool validBbFrame(const uint8_t *data, size_t len) {
  return len == 10 && data[0] == 0xBB && data[9] == 0x55 &&
         xorBytes(data, 1, 7) == data[8];
}

static bool validC0Frame(const uint8_t *data, size_t len) {
  return len == 7 && data[0] == 0xC0 && data[6] == 0x55 &&
         (data[1] ^ data[2] ^ data[3] ^ data[4]) == data[5];
}

static bool validC1Frame(const uint8_t *data, size_t len) {
  return len == 8 && data[0] == 0xC1 && data[7] == 0x55 &&
         xorBytes(data, 1, 5) == data[6];
}

static IPAddress networkBroadcast() {
  IPAddress ip = WiFi.localIP();
  IPAddress mask = WiFi.subnetMask();
  if (ip == IPAddress(0, 0, 0, 0) || mask == IPAddress(0, 0, 0, 0)) {
    return IPAddress(255, 255, 255, 255);
  }
  return IPAddress(
      (ip[0] & mask[0]) | static_cast<uint8_t>(~mask[0]),
      (ip[1] & mask[1]) | static_cast<uint8_t>(~mask[1]),
      (ip[2] & mask[2]) | static_cast<uint8_t>(~mask[2]),
      (ip[3] & mask[3]) | static_cast<uint8_t>(~mask[3]));
}

static void sendTelemetry(const uint8_t *data, size_t len) {
  if (WiFi.status() != WL_CONNECTED) {
    return;
  }
  if (!udp.beginPacket(networkBroadcast(), PC_TELEMETRY_PORT)) {
    return;
  }
  udp.write(data, len);
  udp.endPacket();
}

static void sendVisionTelemetry(const uint8_t *frame, size_t uartWritten,
                                uint8_t seqDelta) {
  EspVisionTelemetryV1 packet = {};
  packet.magic[0] = 'E';
  packet.magic[1] = 'V';
  packet.version = 1;
  packet.type = TELEMETRY_VISION;
  packet.rxMs = millis();
  packet.rxUs = micros();
  packet.total = statUdpVision;
  packet.x = (static_cast<uint16_t>(frame[1]) << 8) | frame[2];
  packet.y = (static_cast<uint16_t>(frame[3]) << 8) | frame[4];
  packet.seq = frame[5];
  packet.flags = frame[6];
  packet.seqDelta = seqDelta;
  packet.uartWritten = static_cast<uint8_t>(uartWritten > 255 ? 255 :
                                             uartWritten);
  packet.seqGaps = statSeqGaps;
  packet.seqDuplicates = statSeqDuplicates;
  packet.uartWriteFails = statVisionUartFails;
  sendTelemetry(reinterpret_cast<const uint8_t *>(&packet), sizeof(packet));
}

static void sendStatusTelemetry() {
  static uint32_t lastStatusMs = 0;
  uint32_t now = millis();
  if (now - lastStatusMs < 1000 || WiFi.status() != WL_CONNECTED) {
    return;
  }
  lastStatusMs = now;

  EspStatusTelemetryV1 packet = {};
  packet.magic[0] = 'E';
  packet.magic[1] = 'V';
  packet.version = 1;
  packet.type = TELEMETRY_STATUS;
  packet.uptimeMs = now;
  packet.bootId = bootId;
  packet.freeHeap = ESP.getFreeHeap();
  packet.minFreeHeap = ESP.getMinFreeHeap();
  packet.loopMaxUs = loopMaxUs;
  packet.udpVision = statUdpVision;
  packet.uartCmd = statUartCmd;
  packet.badUdp = statBadUdp;
  packet.badUart = statBadUart;
  packet.debugRx = statDebugRx;
  packet.debugTx = statDebugTx;
  packet.debugDrops = statDebugDrops;
  packet.traceControl = statTraceControl;
  packet.wifiRssi = WiFi.RSSI();
  packet.maixAgeMs = maixPort ? now - lastMaixPacketMs : 0;
  packet.tcpConnected =
      (tcpDebugClient && tcpDebugClient.connected()) ? 1 : 0;
  sendTelemetry(reinterpret_cast<const uint8_t *>(&packet), sizeof(packet));
  loopMaxUs = 0;
}

static void sendEspDiscovery() {
  static uint32_t lastDiscoveryMs = 0;
  uint32_t now = millis();
  if (now - lastDiscoveryMs < 1000 || WiFi.status() != WL_CONNECTED) {
    return;
  }
  lastDiscoveryMs = now;
  const uint8_t message[] = {0xE1, 'E', 'S', 'P', 1};
  udp.beginPacket(networkBroadcast(), MAIX_REPLY_PORT);
  udp.write(message, sizeof(message));
  udp.endPacket();
}

static void startNetworkServices() {
  if (networkServicesStarted || WiFi.status() != WL_CONNECTED) {
    return;
  }
  bool udpOk = udp.begin(VISION_UDP_PORT);
  tcpDebugServer.begin();
  tcpDebugServer.setNoDelay(true);
  networkServicesStarted = true;
  Serial.printf("[net] STA ip=%s gateway=%s broadcast=%s udp=%s tcp=%u\n",
                WiFi.localIP().toString().c_str(),
                WiFi.gatewayIP().toString().c_str(),
                networkBroadcast().toString().c_str(),
                udpOk ? "OK" : "FAIL", TCP_DEBUG_PORT);
}

static void serviceWifi() {
  if (WiFi.status() == WL_CONNECTED) {
    startNetworkServices();
    return;
  }

  networkServicesStarted = false;
  if (tcpDebugClient) {
    tcpDebugClient.stop();
  }
  uint32_t now = millis();
  if (now - lastWifiRetryMs < WIFI_RETRY_MS) {
    return;
  }
  lastWifiRetryMs = now;
  Serial.printf("[wifi] reconnecting to %s\n", WIFI_SSID);
  WiFi.disconnect();
  WiFi.begin(WIFI_SSID, WIFI_PASSWORD);
}

static void rememberMaixEndpoint() {
  maixIp = udp.remoteIP();
  maixPort = udp.remotePort();
  lastMaixPacketMs = millis();
}

static bool isRecentAaDuplicate(const uint8_t *frame) {
  uint32_t now = millis();
  if (hasAcceptedAa && now - lastAcceptedAaMs <= 100 &&
      memcmp(lastAcceptedAa, frame, sizeof(lastAcceptedAa)) == 0) {
    statSeqDuplicates++;
    return true;
  }
  memcpy(lastAcceptedAa, frame, sizeof(lastAcceptedAa));
  hasAcceptedAa = true;
  lastAcceptedAaMs = now;
  return false;
}

static void processVisionFrame(const uint8_t *frame) {
  size_t written = VisionSerial.write(frame, 9);
  uint8_t delta = 1;
  if (hasVisionSeq) {
    delta = static_cast<uint8_t>(frame[5] - lastVisionSeq);
    if (delta == 0) {
      statSeqDuplicates++;
    } else if (delta > 1 && delta < 128) {
      statSeqGaps += static_cast<uint32_t>(delta - 1);
    } else if (delta >= 128) {
      statSeqDuplicates++;
    }
  }
  hasVisionSeq = true;
  lastVisionSeq = frame[5];
  if (written != 9) {
    statVisionUartFails++;
  }
  statUdpVision++;
  sendVisionTelemetry(frame, written, delta);
}

static void handleUdpPackets() {
  if (!networkServicesStarted) {
    return;
  }
  for (uint8_t packet = 0; packet < 8; ++packet) {
    int packetLen = udp.parsePacket();
    if (packetLen <= 0) {
      break;
    }

    uint8_t buf[128];
    int len = udp.read(buf, sizeof(buf));
    if (len <= 0) {
      continue;
    }
    if (buf[0] == 0xE0) {
      rememberMaixEndpoint();
      continue;
    }

    size_t i = 0;
    bool forwarded = false;
    while (i < static_cast<size_t>(len)) {
      if (buf[i] == 0xAA && i + 9 <= static_cast<size_t>(len) &&
          validAaFrame(&buf[i], 9)) {
        if (isRecentAaDuplicate(&buf[i])) {
          i += 9;
          forwarded = true;
          continue;
        }
        rememberMaixEndpoint();
        processVisionFrame(&buf[i]);
        i += 9;
        forwarded = true;
        continue;
      }
      if (buf[i] == 0xBB && i + 10 <= static_cast<size_t>(len) &&
          validBbFrame(&buf[i], 10)) {
        rememberMaixEndpoint();
        VisionSerial.write(&buf[i], 10);
        statUdpVision++;
        i += 10;
        forwarded = true;
        continue;
      }
      i++;
    }
    if (!forwarded) {
      statBadUdp++;
    }
  }
}

static void sendUdpToMaix(const uint8_t *data, size_t len) {
  if (!networkServicesStarted || maixPort == 0) {
    return;
  }
  udp.beginPacket(maixIp, maixPort);
  udp.write(data, len);
  udp.endPacket();
}

static void handleVisionUart() {
  while (VisionSerial.available() > 0) {
    uint8_t ch = static_cast<uint8_t>(VisionSerial.read());
    if (uartCmdIdx == 0) {
      if (ch == 0xC0) {
        uartCmdLen = 7;
      } else if (ch == 0xC1) {
        uartCmdLen = 8;
      } else {
        continue;
      }
    }
    uartCmdBuf[uartCmdIdx++] = ch;
    if (uartCmdIdx < uartCmdLen) {
      continue;
    }
    bool valid = (uartCmdBuf[0] == 0xC0)
                     ? validC0Frame(uartCmdBuf, uartCmdLen)
                     : validC1Frame(uartCmdBuf, uartCmdLen);
    if (valid) {
      sendUdpToMaix(uartCmdBuf, uartCmdLen);
      statUartCmd++;
    } else {
      statBadUart++;
    }
    uartCmdIdx = 0;
    uartCmdLen = 0;
  }
}

static void sendTraceControl(uint8_t command, uint16_t arg,
                             uint8_t arg2 = 0) {
  uint8_t frame[8];
  frame[0] = 0xD0;
  frame[1] = command;
  frame[2] = static_cast<uint8_t>(arg >> 8);
  frame[3] = static_cast<uint8_t>(arg & 0xFF);
  frame[4] = arg2;
  frame[5] = traceControlSeq++;
  frame[6] = frame[1] ^ frame[2] ^ frame[3] ^ frame[4] ^ frame[5];
  frame[7] = 0x55;
  if (VisionSerial.write(frame, sizeof(frame)) == sizeof(frame)) {
    statTraceControl++;
  }
}

static bool forwardTraceCommand(const char *text) {
  String command(text);
  command.trim();
  command.toUpperCase();
  if (!command.startsWith("TRACE")) {
    return false;
  }

  unsigned first = 0;
  unsigned second = 0;
  if (sscanf(command.c_str(), "TRACE LIVE %u", &first) == 1) {
    sendTraceControl(1, static_cast<uint16_t>(first));
    return true;
  }
  if (sscanf(command.c_str(), "TRACE AUTO %u %u", &first, &second) >= 1) {
    if (second != 50 && second != 100) second = 100;
    sendTraceControl(2, static_cast<uint16_t>(first),
                     static_cast<uint8_t>(second));
    return true;
  }
  if (sscanf(command.c_str(), "TRACE START %u", &first) == 1) {
    sendTraceControl(6, static_cast<uint16_t>(first));
    return true;
  }
  if (command == "TRACE STOP") {
    sendTraceControl(3, 0);
    return true;
  }
  if (command == "TRACE DUMP") {
    sendTraceControl(4, 0);
    return true;
  }
  if (command == "TRACE STATUS" || command == "TRACE") {
    sendTraceControl(5, 0);
    return true;
  }
  return false;
}

static void handleTcpCommandByte(uint8_t ch) {
  if (ch == '\r' || ch == '\n') {
    if (tcpCommandLen == 0) {
      return;
    }
    tcpCommandBuf[tcpCommandLen] = '\0';
    if (!forwardTraceCommand(tcpCommandBuf)) {
      DebugSerial.write(reinterpret_cast<const uint8_t *>(tcpCommandBuf),
                        tcpCommandLen);
      DebugSerial.write(reinterpret_cast<const uint8_t *>("\r\n"), 2);
      statDebugTx += tcpCommandLen + 2;
    }
    tcpCommandLen = 0;
    return;
  }
  if (ch >= 32 && ch <= 126 && tcpCommandLen + 1 < sizeof(tcpCommandBuf)) {
    tcpCommandBuf[tcpCommandLen++] = static_cast<char>(ch);
  } else if (tcpCommandLen + 1 >= sizeof(tcpCommandBuf)) {
    tcpCommandLen = 0;
  }
}

static void handleTcpDebugClient() {
  if (!networkServicesStarted) {
    return;
  }
  WiFiClient next = tcpDebugServer.accept();
  if (next) {
    tcpDebugClient.stop();
    tcpDebugClient = next;
    tcpDebugClient.setNoDelay(true);
    debugTcpTxHead = 0;
    debugTcpTxTail = 0;
    debugTcpTxCount = 0;
    debugTcpLastProgressMs = millis();
    Serial.printf("[tcp] PC connected from %s (replaced old client)\n",
                  tcpDebugClient.remoteIP().toString().c_str());
  }
  if (!tcpDebugClient || !tcpDebugClient.connected()) {
    return;
  }

  while (tcpDebugClient.available() > 0) {
    int value = tcpDebugClient.read();
    if (value < 0) break;
    handleTcpCommandByte(static_cast<uint8_t>(value));
  }
}

static void queueTcpDebug(const uint8_t *data, size_t len) {
  if (!tcpDebugClient || !tcpDebugClient.connected()) {
    return;
  }
  for (size_t i = 0; i < len; ++i) {
    if (debugTcpTxCount >= DEBUG_TCP_TX_CAPACITY) {
      statDebugDrops += static_cast<uint32_t>(len - i);
      return;
    }
    debugTcpTxBuf[debugTcpTxHead] = data[i];
    debugTcpTxHead = (debugTcpTxHead + 1) % DEBUG_TCP_TX_CAPACITY;
    debugTcpTxCount++;
  }
}

static void handleDebugUart() {
  uint8_t batch[256];
  while (DebugSerial.available() > 0) {
    size_t count = 0;
    while (count < sizeof(batch) && DebugSerial.available() > 0) {
      batch[count++] = static_cast<uint8_t>(DebugSerial.read());
    }
    statDebugRx += count;
    queueTcpDebug(batch, count);
  }
}

static void serviceTcpDebugTx() {
  if (!tcpDebugClient || !tcpDebugClient.connected() ||
      debugTcpTxCount == 0) {
    return;
  }
  size_t chunk = debugTcpTxCount;
  size_t contiguous = DEBUG_TCP_TX_CAPACITY - debugTcpTxTail;
  if (chunk > contiguous) chunk = contiguous;
  if (chunk > 512) chunk = 512;

  size_t written = tcpDebugClient.write(debugTcpTxBuf + debugTcpTxTail,
                                        chunk);
  if (written == 0) {
    if (debugTcpTxCount > 0 &&
        millis() - debugTcpLastProgressMs > 3000) {
      tcpDebugClient.stop();
      debugTcpTxHead = 0;
      debugTcpTxTail = 0;
      debugTcpTxCount = 0;
    }
    return;
  }
  debugTcpLastProgressMs = millis();
  debugTcpTxTail = (debugTcpTxTail + written) % DEBUG_TCP_TX_CAPACITY;
  debugTcpTxCount -= written;
}

static void printStats() {
  static uint32_t lastPrintMs = 0;
  uint32_t now = millis();
  if (now - lastPrintMs < 1000) {
    return;
  }
  lastPrintMs = now;
  Serial.printf("[link] wifi=%d ip=%s maix=%s age=%lums vision=%lu "
                "cmd=%lu gaps=%lu traceCtl=%lu dbgRx/Tx=%lu/%lu dbgDrop=%lu "
                "loopMax=%luus heap=%lu\n",
                WiFi.status() == WL_CONNECTED,
                WiFi.localIP().toString().c_str(), maixIp.toString().c_str(),
                maixPort ? now - lastMaixPacketMs : 0, statUdpVision,
                statUartCmd, statSeqGaps, statTraceControl,
                statDebugRx, statDebugTx,
                statDebugDrops, loopMaxUs,
                ESP.getFreeHeap());
}

void setup() {
  Serial.begin(115200);
  delay(100);
  bootId = esp_random();

  VisionSerial.begin(VISION_UART_BAUD, SERIAL_8N1,
                     VISION_UART_RX_PIN, VISION_UART_TX_PIN);
  DebugSerial.setRxBufferSize(16384);
  DebugSerial.begin(DEBUG_UART_BAUD, SERIAL_8N1,
                    DEBUG_UART_RX_PIN, DEBUG_UART_TX_PIN);

  WiFi.mode(WIFI_STA);
  WiFi.setSleep(false);
  WiFi.setAutoReconnect(true);
  WiFi.begin(WIFI_SSID, WIFI_PASSWORD);

  Serial.printf("[boot] connecting to hotspot %s\n", WIFI_SSID);
  uint32_t startMs = millis();
  while (WiFi.status() != WL_CONNECTED &&
         millis() - startMs < WIFI_CONNECT_TIMEOUT_MS) {
    delay(20);
  }
  if (WiFi.status() == WL_CONNECTED) {
    startNetworkServices();
  } else {
    Serial.println("[boot] hotspot unavailable; background retry enabled");
  }
  Serial.printf("[boot] vision UART %lu debug UART %lu boot=%08lX\n",
                VISION_UART_BAUD, DEBUG_UART_BAUD, bootId);
}

void loop() {
  uint32_t loopStartUs = micros();
  serviceWifi();
  handleUdpPackets();
  handleVisionUart();
  handleTcpDebugClient();
  handleDebugUart();
  serviceTcpDebugTx();
  sendEspDiscovery();
  sendStatusTelemetry();
  printStats();

  uint32_t elapsedUs = micros() - loopStartUs;
  if (elapsedUs > loopMaxUs) {
    loopMaxUs = elapsedUs;
  }
  delay(0);
}
