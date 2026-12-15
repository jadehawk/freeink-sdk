#pragma once

// Shared by AudioManager and Microphone. Only include in Metalio audio paths.
// Lifecycle calls belong to one hardware/control task. One reader and one
// writer may stream concurrently; end/powerDown must not race their own I/O.
#include <BoardConfig.h>
#include <HardwareSerial.h>
#include <driver/i2s_std.h>
#include <detail/MetalioPcm.h>
#if FREEINK_DEVICE_METALIO_EINK4_PLUS
#include <cstring>
#include <atomic>
#include <cstdio>
#include <MetalioEInk4PlusBoard.h>
#endif

namespace freeink { namespace metalio {
constexpr uint32_t AUDIO_RATE = 16000;

#if FREEINK_DEVICE_METALIO_EINK4_PLUS
inline bool ensureBooted() { return metalioplus::ensureBooted(); }
#endif

struct AudioBus {
  i2s_chan_handle_t tx = nullptr;
  i2s_chan_handle_t rx = nullptr;
  const void* speaker = nullptr;
  const void* microphone = nullptr;
  bool txEnabled = false;
  bool rxEnabled = false;
  HardwareSerial uart{FREEINK_DEVICE_METALIO_EINK4_PLUS ? 1 : 2};
#if FREEINK_DEVICE_METALIO_EINK4_PLUS
  // The module remains powered when I2S and UART are released.
  bool modeReady = false;
  bool headphones = false;
  std::atomic<bool> headphoneModeReady{false};
  char headphoneVersion[64]{};
  bool headphoneUartOpen = false;
  std::atomic<bool> headphoneConnected{false};
  char headphoneLine[512]{};
  unsigned headphoneRxBytes = 0;
  unsigned headphoneRxLines = 0;
  unsigned headphoneDroppedLines = 0;
  size_t headphoneLineUsed = 0;
  bool headphoneLineOverflow = false;
  bool railRecoveryAttempted = false;
  unsigned long lastRailRecovery = 0;
#endif
};

inline AudioBus& audioBus() {
  static AudioBus bus;
  return bus;
}

#if FREEINK_DEVICE_METALIO_EINK4_PLUS
// Only the control task configures the mode. The playback worker may invalidate
// it before publishing playing=false; callers join that worker before reuse.
inline bool setAmplifier(bool enabled) {
  return metalioplus::setOutput(metalioplus::PIN_AMP_ENABLE, enabled && !audioBus().headphones);
}
inline void invalidateAudioMode() {
  auto& b = audioBus();
  b.modeReady = false;
  if (b.headphones) { b.headphoneConnected = false; b.headphoneModeReady = false; }
}

// Bounded, escaped diagnostic output; never print raw terminal control bytes.
inline void traceHeadphoneLine(const char* stage, const char* line, size_t length = size_t(-1)) {
  if (length == size_t(-1)) length = strlen(line);
  char printable[257]{};
  size_t used = 0;
  for (size_t i = 0; i < length && used + 4 < sizeof(printable); ++i) {
    const unsigned char c = static_cast<unsigned char>(line[i]);
    if (c >= 32 && c <= 126) printable[used++] = static_cast<char>(c);
    else {
      snprintf(printable + used, sizeof(printable) - used, "\\x%02X", static_cast<unsigned>(c));
      used += 4;
    }
  }
  printf("AUDIO BT %s RX: %s\n", stage, printable);
}
inline bool waitForModeAck(HardwareSerial& uart, size_t& received, const char* expected = "SET MODE 1",
                           unsigned timeoutMs = 1000, bool trace = false) {
  char reply[96]{};
  size_t used = 0;
  received = 0;
  bool overflow = false;
  const auto started = millis();
  unsigned traced = 0;
  while (millis() - started < timeoutMs) {
    while (uart.available() && millis() - started < timeoutMs) {
      const int c = uart.read();
      if (c < 0) break;
      ++received;
      if (c == '\r' || c == '\n') {
        reply[used] = 0;
        if (trace && used && traced++ < 16) traceHeadphoneLine(overflow ? "MODE truncated" : "MODE", reply);
        if (!overflow) {
          if (strstr(reply, "ERROR") || strstr(reply, "FAIL")) {
            log_e("Metalio Plus audio: module rejected %s", expected);
            return false;
          }
          const char* mode = strstr(reply, expected);
          const size_t len = strlen(expected);
          if (mode && (mode[len] == 0 || mode[len] == ' ')) return true;
        }
        used = 0;
        overflow = false;
      } else if (used + 1 < sizeof(reply)) {
        reply[used++] = static_cast<char>(c);
      } else {
        overflow = true;
      }
    }
    delay(10);
  }
  if (trace && used) { reply[used] = 0; traceHeadphoneLine("MODE partial", reply); }
  log_e("Metalio Plus audio: no %s acknowledgement (%u UART bytes)", expected, static_cast<unsigned>(received));
  return false;
}

// Shared by both routes. The display driver checks TPS standby and owns
// the rail lock; a caller must release UART and stop I2S before asking.
inline bool recoverPlusAudioRail(const char* reason, unsigned detail = 0) {
  auto& b = audioBus();
  const auto recover = metalioplus::audioRailRecovery();
  if (!recover || b.txEnabled || b.rxEnabled || b.headphoneUartOpen ||
      (b.railRecoveryAttempted && millis() - b.lastRailRecovery < 30000)) {
    metalioplus::reportAudioDiagnostic("Shared-rail recovery unavailable or cooling down");
    return false;
  }
  b.railRecoveryAttempted = true;
  b.lastRailRecovery = millis();
  b.modeReady = false; b.headphoneModeReady = false; b.headphoneConnected = false;
  metalioplus::reportAudioDiagnostic(reason, detail);
  if (!recover()) {
    log_e("Metalio Plus audio: shared-rail recovery refused or failed");
    return false;
  }
  delay(700);
  return true;
}

inline bool configurePlusAudioMode() {
  auto& b = audioBus();
  if (b.headphones) return b.headphoneModeReady && b.headphoneConnected.load();
  if (b.modeReady) return true;
  // P0.6 is pulled low (Bluetooth module, not cellular codec).
  // The display driver alone can authorize a coordinated shared-rail reset.
  b.uart.begin(115200, SERIAL_8N1, 38, 39);
  constexpr int MAX_ATTEMPTS = 4;
  bool allSilent = true;
  auto attemptMode = [&](int attempt) {
    size_t received = 0;
    // Discard a bounded amount of stale data before each transaction.
    for (int i = 0; i < 256 && b.uart.available(); ++i) b.uart.read();
    bool sent = b.uart.print("AT+RX=2\r\n") == 9;
    if (sent) {
      b.uart.flush();
      delay(700);
      sent = b.uart.print("AT+MODE=1\r\n") == 11;
      if (sent) {
        b.uart.flush();
        if (waitForModeAck(b.uart, received)) {
          b.modeReady = true;
          metalioplus::reportAudioDiagnostic("Mode 1 confirmed", static_cast<unsigned>(attempt));
          return true;
        }
      }
    }
    allSilent = allSilent && sent && received == 0;
    log_e("Metalio Plus audio: mode setup failed (attempt %d, sent=%d)", attempt, sent);
    return false;
  };
  for (int attempt = 1; attempt <= MAX_ATTEMPTS; ++attempt) {
    if (attemptMode(attempt)) break;
    if (attempt < MAX_ATTEMPTS) delay(200);
  }
  b.uart.end();
  // Never reset for explicit errors, wrong-mode replies or failed UART writes.
  // A silent powered module after CPU reset is the observed recovery case.
  if (!b.modeReady && allSilent &&
      recoverPlusAudioRail("Silent UART; requesting guarded shared-rail recovery", MAX_ATTEMPTS)) {
    b.uart.begin(115200, SERIAL_8N1, 38, 39);
    for (int attempt = 1; attempt <= MAX_ATTEMPTS; ++attempt) {
      if (attemptMode(MAX_ATTEMPTS + attempt)) break;
      if (attempt < MAX_ATTEMPTS) delay(200);
    }
    b.uart.end();
  }
  return b.modeReady;
}

// Bluetooth transmitter uses the same external I2S module, not ESP Bluetooth.
// All control methods are called on the application task with playback stopped.
struct HeadphoneDevice { char address[13]{}; char name[64]{}; };
inline bool headphoneSelected() { return audioBus().headphones; }
inline bool headphoneConnected() { return audioBus().headphoneConnected.load(); }
inline bool headphoneReady() { return audioBus().headphones && audioBus().headphoneModeReady.load() && audioBus().headphoneUartOpen; }
inline const char* headphoneFirmwareVersion() { return audioBus().headphoneVersion; }
inline bool validHeadphoneAddress(const char* address) {
  if (!address || strlen(address) != 12) return false;
  for (size_t i = 0; i < 12; ++i) {
    const char c = address[i];
    if (!((c >= '0' && c <= '9') || (c >= 'a' && c <= 'f') || (c >= 'A' && c <= 'F'))) return false;
  }
  return true;
}
inline bool parseHeadphoneDevice(const char* line, HeadphoneDevice& result, size_t length = size_t(-1)) {
  if (length == size_t(-1)) length = strlen(line);
  const char* end = line + length;
  while (line < end && (*line == ' ' || *line == '\t')) ++line;
  if (end - line < 6 || memcmp(line, "AT+BT:", 6)) return false;
  const char* payload = line + 6;
  while (payload < end && (*payload == ' ' || *payload == '\t')) ++payload;
  if (end - payload < 12) return false;
  memcpy(result.address, payload, 12);
  result.address[12] = 0;
  if (!validHeadphoneAddress(result.address)) return false;
  for (char& c : result.address) if (c >= 'a' && c <= 'f') c -= 'a' - 'A';
  // As in the manufacturer's parser, the address determines whether the
  // device is accepted. Name bytes never invalidate discovery. Only make
  // the display label safe for the text renderer, preserving UTF-8 bytes.
  const char* name = payload + 12;
  while (name < end && (*name == ' ' || *name == '\t')) ++name;
  size_t n = 0;
  while (name < end && *name && n + 1 < sizeof(result.name)) {
    const unsigned char c = static_cast<unsigned char>(*name++);
    result.name[n++] = (c < 32 || c == 127) ? ' ' : static_cast<char>(c);
  }
  while (n && result.name[n-1] == ' ') --n;
  result.name[n] = 0;
  if (!n) snprintf(result.name, sizeof(result.name), "%s", result.address);
  return true;
}
inline void resetHeadphoneLine() {
  auto& b = audioBus();
  b.headphoneLineUsed = 0; b.headphoneLineOverflow = false;
}
inline bool readHeadphoneLine(char* line, size_t capacity, size_t* length = nullptr) {
  auto& b = audioBus();
  if (length) *length = 0;
  if (!b.headphoneUartOpen || capacity < sizeof(b.headphoneLine)) return false;
  // Match the manufacturer's newline framing: receive arbitrary bytes,
  // including embedded NULs, then trim the CR at the end of a line.
  // Only an actual capacity overflow discards a response.
  for (unsigned budget = 0; budget < 256 && b.uart.available(); ++budget) {
    const int c = b.uart.read();
    if (c < 0) break;
    ++b.headphoneRxBytes;
    if (c == '\n') {
      if (b.headphoneLineUsed && !b.headphoneLineOverflow) {
        size_t n = b.headphoneLineUsed;
        while (n && (b.headphoneLine[n-1] == '\r' || b.headphoneLine[n-1] == ' ')) --n;
        memcpy(line, b.headphoneLine, n);
        line[n] = 0;
        if (length) *length = n;
        ++b.headphoneRxLines;
        resetHeadphoneLine(); return true;
      }
      if (b.headphoneLineOverflow) {
        ++b.headphoneDroppedLines;
        if (b.headphoneDroppedLines <= 8)
          traceHeadphoneLine("discarded", b.headphoneLine, b.headphoneLineUsed);
      }
      resetHeadphoneLine();
    } else if (b.headphoneLineUsed + 1 < sizeof(b.headphoneLine)) {
      b.headphoneLine[b.headphoneLineUsed++] = static_cast<char>(c);
    } else b.headphoneLineOverflow = true;
  }
  return false;
}
inline void pollHeadphones() {
  auto& b = audioBus();
  if (!b.headphones || !b.headphoneUartOpen) return;
  char line[sizeof(b.headphoneLine)];
  for (unsigned i = 0; i < 8 && readHeadphoneLine(line, sizeof(line)); ++i) {
    // Do not infer a connection from a send acknowledgement or stale reply.
    if (strstr(line, "DISCONNECT") || strstr(line, "CONNECT TIMEOUT") || strstr(line, "LINK LOSS") ||
        strstr(line, "CONNECT FAIL")) {
      b.headphoneConnected = false;
      metalioplus::reportAudioDiagnostic("Headphones disconnected");
    }
  }
}
inline bool headphoneSend(const char* command) {
  auto& b = audioBus();
  if (b.uart.print(command) != strlen(command)) return false;
  b.uart.flush(); return true;
}
inline void drainHeadphoneInput() {
  auto& b = audioBus();
  for (unsigned i = 0; i < 1024 && b.uart.available(); ++i) b.uart.read();
  resetHeadphoneLine();
}
inline void closeHeadphoneUart() {
  auto& b = audioBus();
  if (b.headphoneUartOpen) b.uart.end();
  b.headphoneUartOpen = false;
  resetHeadphoneLine();
}
inline bool openHeadphoneUart() {
  auto& b = audioBus();
  const size_t rx = b.uart.setRxBufferSize(1024);
  printf("AUDIO BT UART RX buffer: %u bytes\n", static_cast<unsigned>(rx));
  if (rx < 1024) {
    metalioplus::reportAudioDiagnostic("Headphone UART buffer setup failed");
    return false;
  }
  b.uart.begin(115200, SERIAL_8N1, 38, 39);
  b.headphoneUartOpen = true;
  return true;
}
inline bool queryHeadphoneVersion() {
  auto& b = audioBus();
  b.headphoneVersion[0] = 0;
  drainHeadphoneInput();
  printf("AUDIO BT TX: AT+GVER=1\n");
  if (!headphoneSend("AT+GVER=1\r\n")) return false;
  const auto started = millis();
  char line[sizeof(b.headphoneLine)];
  unsigned traced = 0;
  while (millis() - started < 2500) {
    if (!readHeadphoneLine(line, sizeof(line))) { delay(10); continue; }
    if (traced++ < 16) traceHeadphoneLine("VERSION", line);
    const char* p = line;
    while (*p == ' ' || *p == '\t') ++p;
    if (strncmp(p, "AT+GVER=V", 9)) continue;
    p += 8;
    size_t n = strlen(p);
    while (n && (p[n-1] == ' ' || p[n-1] == '\t')) --n;
    if (n < 2 || n >= sizeof(b.headphoneVersion)) continue;
    bool valid = true;
    for (size_t i = 0; i < n; ++i) if (p[i] < 32 || p[i] > 126) valid = false;
    if (!valid) continue;
    memcpy(b.headphoneVersion, p, n);
    b.headphoneVersion[n] = 0;
    metalioplus::reportAudioDiagnostic("Bluetooth module firmware identified");
    return true;
  }
  metalioplus::reportAudioDiagnostic("Bluetooth firmware version not reported");
  return false;
}
inline bool prepareHeadphoneMode(bool restart = false) {
  auto& b = audioBus();
  if (b.speaker || b.microphone || b.txEnabled || b.rxEnabled || !ensureBooted() || !setAmplifier(false)) return false;
  if (!restart && headphoneReady()) return true;
  // Explicit headphone selection is retained across every failure. Never
  // silently fall back to the speaker or trust a cached Mode 1 acknowledgement.
  b.headphones = true; b.modeReady = false;
  b.headphoneConnected = false; b.headphoneModeReady = false;
  b.headphoneVersion[0] = 0;
  closeHeadphoneUart();
  if (restart && !recoverPlusAudioRail("Manual Bluetooth audio restart")) return false;
  bool allSilent = true;
  auto initialize = [&](unsigned firstAttempt) {
    if (!openHeadphoneUart()) { allSilent = false; return false; }
    for (unsigned attempt = firstAttempt; attempt < firstAttempt + 2; ++attempt) {
      drainHeadphoneInput();
      printf("AUDIO BT TX: AT+TX=1 (attempt %u)\n", attempt);
      bool sent = headphoneSend("AT+TX=1\r\n");
      size_t received = 0;
      if (sent) {
        delay(700);
        printf("AUDIO BT TX: AT+MODE=2 (attempt %u)\n", attempt);
        sent = headphoneSend("AT+MODE=2\r\n");
        if (sent && waitForModeAck(b.uart, received, "SET MODE 2", 2500, true)) {
          delay(1200);
          // Mode acknowledgement proves communication; older modules may
          // not report a version. Do not pretend a missing version is known.
          queryHeadphoneVersion();
          b.headphoneModeReady = true;
          metalioplus::reportAudioDiagnostic("Mode 2 confirmed", attempt);
          return true;
        }
      }
      allSilent = allSilent && sent && received == 0;
      if (!sent) break;
    }
    closeHeadphoneUart();
    return false;
  };
  if (initialize(1)) return true;
  // A mode rejection is not evidence of a hung radio. Only a fully silent
  // transaction permits automatic recovery; the same cooldown as Mode 1 applies.
  if (!restart && allSilent &&
      recoverPlusAudioRail("Silent Bluetooth UART; requesting guarded shared-rail recovery", 2) &&
      initialize(3)) return true;
  metalioplus::reportAudioDiagnostic("Headphone mode failed");
  return false;
}
inline int scanHeadphones(HeadphoneDevice* devices, size_t capacity) {
  auto& b = audioBus();
  if (!devices || !capacity || !headphoneReady() || b.speaker || b.microphone || b.headphoneConnected.load()) return -1;
  drainHeadphoneInput();
  b.headphoneRxBytes = b.headphoneRxLines = b.headphoneDroppedLines = 0;
  printf("AUDIO BT TX: AT+INQUIRING\n");
  if (!headphoneSend("AT+INQUIRING\r\n")) return -1;
  size_t count = 0;
  unsigned rejected = 0;
  bool started = false;
  const auto start = millis();
  char line[sizeof(b.headphoneLine)];
  auto report = [&](const char* result) {
    printf("AUDIO BT scan %s: devices=%u bytes=%u lines=%u dropped=%u rejected=%u started=%u elapsed=%lu ms\n",
           result, static_cast<unsigned>(count), b.headphoneRxBytes, b.headphoneRxLines,
           b.headphoneDroppedLines, rejected, static_cast<unsigned>(started), millis() - start);
  };
  while (millis() - start < 30000) {
    size_t length = 0;
    if (readHeadphoneLine(line, sizeof(line), &length)) {
      if (b.headphoneRxLines <= 128) traceHeadphoneLine("SCAN", line, length);
      HeadphoneDevice device{};
      if (parseHeadphoneDevice(line, device, length)) {
        size_t i = 0;
        for (; i < count; ++i) if (!strcmp(devices[i].address, device.address)) break;
        if (i < capacity) { devices[i] = device; if (i == count) ++count; }
      } else if (strstr(line, "INQUIRING START")) {
        started = true;
      } else if (strstr(line, "INQ COMPLETE")) {
        report("complete");
        metalioplus::reportAudioDiagnostic("Headphone scan completed", static_cast<unsigned>(count));
        return static_cast<int>(count);
      } else if (strstr(line, "AT+BT:")) {
        ++rejected;
      }
    } else delay(10);
  }
  if (b.headphoneLineUsed) {
    b.headphoneLine[b.headphoneLineUsed] = 0;
    traceHeadphoneLine("SCAN partial", b.headphoneLine, b.headphoneLineUsed);
  }
  report("timeout");
  metalioplus::reportAudioDiagnostic("Headphone scan timed out", static_cast<unsigned>(count));
  // Do not connect while an inquiry may still be running.
  b.headphoneModeReady = false;
  return -1;
}
inline bool connectHeadphones(const char* address) {
  auto& b = audioBus();
  if (!validHeadphoneAddress(address) || b.speaker || b.microphone || !b.headphones ||
      !b.headphoneModeReady || !b.headphoneUartOpen) return false;
  b.headphoneConnected = false;
  drainHeadphoneInput();
  char command[32];
  snprintf(command, sizeof(command), "AT+CONNECT=%s\r\n", address);
  printf("AUDIO BT TX: %s", command);
  if (!headphoneSend(command)) return false;
  unsigned traced = 0;
  const auto start = millis();
  char line[sizeof(b.headphoneLine)];
  while (millis() - start < 20000) {
    if (readHeadphoneLine(line, sizeof(line))) {
      if (traced++ < 32) traceHeadphoneLine("CONNECT", line);
      if (strstr(line, "CONNECT TIMEOUT") || strstr(line, "CONNECT FAIL") || strstr(line, "DISCONNECT")) break;
      if (strstr(line, "CONNECT SUCCESS")) {
        // Manufacturer's music (non-SCO) sequence.
        if (!headphoneSend("AT+BTSCO=0\r\n")) break;
        delay(200);
        if (!headphoneSend("AT+PP=1\r\n")) break;
        b.headphoneConnected = true;
        metalioplus::reportAudioDiagnostic("Headphones connected; music requested");
        pollHeadphones();
        return b.headphoneConnected.load();
      }
    } else delay(10);
  }
  metalioplus::reportAudioDiagnostic("Headphone connection failed");
  return false;
}
inline bool selectLocalSpeaker(bool initialize = true) {
  auto& b = audioBus();
  if (b.speaker || b.microphone || b.txEnabled || b.rxEnabled) return false;
  if (!b.headphones) return true;
  if (!setAmplifier(false)) return false;
  closeHeadphoneUart();
  b.headphoneModeReady = false;
  b.headphoneVersion[0] = 0;
  b.headphoneConnected = false; b.headphones = false; b.modeReady = false;
  // Never enable the amplifier until mode 1 is acknowledged on the next play.
  return !initialize || configurePlusAudioMode();
}
#endif

inline void destroyAudioBus() {
  auto& b = audioBus();
  if (b.txEnabled) i2s_channel_disable(b.tx);
  if (b.rxEnabled) i2s_channel_disable(b.rx);
  b.txEnabled = b.rxEnabled = false;
  if (b.tx) i2s_del_channel(b.tx);
  if (b.rx) i2s_del_channel(b.rx);
  b.tx = b.rx = nullptr;
#if !FREEINK_DEVICE_METALIO_EINK4_PLUS
  b.uart.end();
#endif
}

inline bool acquireAudio(const void* owner, bool input) {
  auto& b = audioBus();
  const void*& slot = input ? b.microphone : b.speaker;
  if (slot) return slot == owner;
  if (!b.tx) {
    if (!ensureBooted() || !setAmplifier(false)) return false;
    // CloudZao board config: mode 1 supplies the 16 kHz I2S clocks.
#if FREEINK_DEVICE_METALIO_EINK4_PLUS
    if (!configurePlusAudioMode()) return false;
#else
    b.uart.begin(115200, SERIAL_8N1, 47, 48);
    if (b.uart.print("AT+RX=2\r\n") != 9) { b.uart.end(); return false; }
    b.uart.flush();
    delay(700);
    if (b.uart.print("AT+MODE=1\r\n") != 11) { b.uart.end(); return false; }
    b.uart.flush();
#endif

    i2s_chan_config_t chan = I2S_CHANNEL_DEFAULT_CONFIG(I2S_NUM_0, I2S_ROLE_SLAVE);
    chan.auto_clear = true;
    if (i2s_new_channel(&chan, &b.tx, &b.rx) != ESP_OK) {
      destroyAudioBus();
      return false;
    }
    i2s_std_config_t cfg = {};
    cfg.clk_cfg = I2S_STD_CLK_DEFAULT_CONFIG(AUDIO_RATE);
    cfg.slot_cfg = I2S_STD_PHILIPS_SLOT_DEFAULT_CONFIG(I2S_DATA_BIT_WIDTH_32BIT, I2S_SLOT_MODE_STEREO);
    cfg.gpio_cfg.mclk = I2S_GPIO_UNUSED;
    cfg.gpio_cfg.bclk = static_cast<gpio_num_t>(BoardConfig::ACTIVE.audio.bclk);
    cfg.gpio_cfg.ws = static_cast<gpio_num_t>(BoardConfig::ACTIVE.audio.lrclk);
    cfg.gpio_cfg.dout = static_cast<gpio_num_t>(BoardConfig::ACTIVE.audio.dout);
    cfg.gpio_cfg.din = static_cast<gpio_num_t>(FREEINK_DEVICE_METALIO_EINK4_PLUS ? 45 : BoardConfig::ACTIVE.mic.data);
    if (i2s_channel_init_std_mode(b.tx, &cfg) != ESP_OK ||
        i2s_channel_init_std_mode(b.rx, &cfg) != ESP_OK) {
      destroyAudioBus();
      return false;
    }
  }
  slot = owner;
  return true;
}

inline bool startAudio(const void* owner, bool input) {
  auto& b = audioBus();
  if ((input ? b.microphone : b.speaker) != owner) return false;
  bool& enabled = input ? b.rxEnabled : b.txEnabled;
  if (enabled) return true;
#if FREEINK_DEVICE_METALIO_EINK4_PLUS
  if (!configurePlusAudioMode()) return false;
#endif
  if (i2s_channel_enable(input ? b.rx : b.tx) != ESP_OK) return false;
  enabled = true;
  return true;
}

inline void stopAudio(const void* owner, bool input) {
  auto& b = audioBus();
  if ((input ? b.microphone : b.speaker) != owner) return;
  bool& enabled = input ? b.rxEnabled : b.txEnabled;
  if (enabled) i2s_channel_disable(input ? b.rx : b.tx);
  enabled = false;
}

inline void releaseAudio(const void* owner, bool input) {
  auto& b = audioBus();
  const void*& slot = input ? b.microphone : b.speaker;
  if (slot != owner) return;
  stopAudio(owner, input);
  slot = nullptr;
  if (!b.speaker && !b.microphone) destroyAudioBus();
}
} }  // namespace freeink::metalio
