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
  char headphoneAutoName[64]{};
  char headphonePeerAddress[13]{};
  bool headphoneLinkUp = false;
  bool headphoneMusicPrepared = false;
  bool headphoneSco = false;
  int headphoneTxReported = -1;
  bool headphoneUartOpen = false;
  std::atomic<bool> headphoneConnected{false};
  // UART liveness is independent of the last reported Bluetooth link.
  std::atomic<bool> headphoneUnresponsive{false};
  bool headphoneProbePending = false;
  unsigned headphoneProbeMisses = 0;
  uint32_t headphoneProbeAt = 0;
  uint32_t headphoneProbeSequence = 0;
  unsigned headphoneProbeRxStart = 0;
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

inline unsigned audioRecoveryCooldownSeconds() {
  const auto& b=audioBus();
  const uint32_t elapsed=static_cast<uint32_t>(millis()-b.lastRailRecovery);
  return b.railRecoveryAttempted && elapsed<30000 ? (30000-elapsed+999)/1000 : 0;
}

// Shared by both routes. The display driver checks TPS standby and owns
// the rail lock; a caller must release UART and stop I2S before asking.
using AudioRailRecoveryPermission = bool (*)();
inline AudioRailRecoveryPermission& audioRailRecoveryPermission() {
  static AudioRailRecoveryPermission permission = nullptr;
  return permission;
}
inline bool recoverPlusAudioRail(const char* reason, unsigned detail = 0) {
  const auto permission = audioRailRecoveryPermission();
  if (permission && !permission()) {
    metalioplus::reportAudioDiagnostic("Shared-rail recovery deferred while Wi-Fi is active");
    return false;
  }
  auto& b = audioBus();
  const auto recover = metalioplus::audioRailRecovery();
  if (!recover || b.txEnabled || b.rxEnabled || b.headphoneUartOpen ||
      audioRecoveryCooldownSeconds()) {
    metalioplus::reportAudioDiagnostic("Shared-rail recovery unavailable or cooling down");
    return false;
  }
  metalioplus::audioRailCutAttempted() = false;
  b.modeReady = false; b.headphoneModeReady = false; b.headphoneConnected = false;
  metalioplus::reportAudioDiagnostic(reason, detail);
  const bool recovered = recover();
  if (recovered || metalioplus::audioRailCutAttempted()) {
    b.railRecoveryAttempted = true;
    b.lastRailRecovery = millis();
  }
  if (!recovered) {
    log_e("Metalio Plus audio: shared-rail recovery refused or failed");
    if (!metalioplus::audioRailCutAttempted())
      metalioplus::reportAudioDiagnostic("No rail cut; recovery cooldown unchanged");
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
// Control-task snapshot only: a reported link is not proof of audible A2DP.
inline bool headphoneLinkReported() { return audioBus().headphoneLinkUp; }
inline bool headphoneUnresponsive() { return audioBus().headphoneUnresponsive.load(); }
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
inline bool headphoneDisconnectEvent(const char* line) {
  return strstr(line, "REMOTE DISCON") || strstr(line, "LOCAL DISCON") ||
         strstr(line, "DISCONNECT") || strstr(line, "CONNECT TIMEOUT") ||
         strstr(line, "LINK LOSS") || strstr(line, "CONNECT FAIL");
}
// Accept only the documented, bounded version response, not arbitrary UART
// activity, command echo, or a Bluetooth connection notification.
inline bool parseHeadphoneVersion(const char* line, char* version, size_t capacity) {
  while (*line == ' ' || *line == '\t') ++line;
  if (strncmp(line, "AT+GVER=V", 9)) return false;
  line += 8;
  size_t n = strlen(line);
  while (n && (line[n-1] == ' ' || line[n-1] == '\t')) --n;
  if (n < 2 || n >= capacity) return false;
  for (size_t i=0; i<n; ++i)
    if (static_cast<unsigned char>(line[i]) < 32 || static_cast<unsigned char>(line[i]) > 126) return false;
  memcpy(version,line,n);version[n]=0;
  return true;
}
inline void scheduleHeadphoneProbe() {
  auto& b=audioBus();
  b.headphoneProbePending=false;
  b.headphoneProbeMisses=0;
  b.headphoneProbeAt=static_cast<uint32_t>(millis());
}
inline void observeHeadphoneEvent(const char* line) {
  auto& b = audioBus();
  const char* prefix=line;while (*prefix==' ' || *prefix=='\t') ++prefix;
  if (!strncmp(prefix, "AT+BT:", 6)) return; // Device labels are not protocol events.
  constexpr char reconnect[] = "RECONNECT DEVICE NAME:";
  if (const char* name = strstr(line, reconnect)) {
    name += sizeof(reconnect) - 1;
    size_t n = 0;
    while (name[n] && static_cast<unsigned char>(name[n]) >= 32 && n+1 < sizeof(b.headphoneAutoName)) ++n;
    memcpy(b.headphoneAutoName, name, n); b.headphoneAutoName[n] = 0;
    return; // The name itself is not a connection-status message.
  }
  if (headphoneDisconnectEvent(line)) {
    b.headphoneLinkUp = false; b.headphoneMusicPrepared = false; b.headphoneSco = false;
    b.headphoneAutoName[0] = b.headphonePeerAddress[0] = 0;
    b.headphoneConnected = false;
    metalioplus::reportAudioDiagnostic("Headphones disconnected");
  } else if (strstr(line, "SLC CONNECT SUCCESS")) {
    // The call-control profile may arrive after the music request. Refresh
    // music mode before the next stream rather than treating SLC as A2DP.
    b.headphoneMusicPrepared = false;
  } else if (strstr(line, "CONNECT SUCCESS")) {
    // A link event alone is not permission to play to an unselected peer.
    b.headphoneLinkUp = true;
  } else if (strstr(line, "SETUP SCO")) {
    b.headphoneSco = true; b.headphoneMusicPrepared = false;
    if (b.txEnabled) {
      b.headphoneConnected = false;
      metalioplus::reportAudioDiagnostic("Bluetooth entered SCO during music; pausing");
    }
  } else if (strstr(line, "DISC SCO")) {
    b.headphoneSco = false;
    metalioplus::reportAudioDiagnostic("Bluetooth SCO released");
  }
  if (const char* tx = strstr(line, "AT+TX=")) {
    if (tx[6] == '0' || tx[6] == '1') {
      b.headphoneTxReported = tx[6] - '0';
      // Both values have appeared on working hardware. The vendor does not
      // document the reply semantics; Mode 2 and connection events are decisive.
      metalioplus::reportAudioDiagnostic("Bluetooth TX reply", b.headphoneTxReported);
    }
  }
}
inline void pollHeadphones() {
  auto& b = audioBus();
  if (!b.headphones || !b.headphoneUartOpen) return;
  char line[sizeof(b.headphoneLine)];
  size_t length=0;
  for (unsigned i = 0; i < 8 && readHeadphoneLine(line, sizeof(line), &length); ++i) {
    traceHeadphoneLine("EVENT", line, length);
    if (b.headphoneProbePending && strlen(line)==length &&
        parseHeadphoneVersion(line,b.headphoneVersion,sizeof(b.headphoneVersion))) {
      const uint32_t elapsed=static_cast<uint32_t>(millis())-b.headphoneProbeAt;
      printf("AUDIO BT HEALTH: reply seq=%lu elapsed=%lu ms misses=%u\n",
             static_cast<unsigned long>(b.headphoneProbeSequence),static_cast<unsigned long>(elapsed),
             b.headphoneProbeMisses);
      scheduleHeadphoneProbe();
    }
    observeHeadphoneEvent(line);
  }
}
inline void resetHeadphoneConnection() {
  auto& b = audioBus();
  b.headphoneConnected = false;
  b.headphoneLinkUp = false; b.headphoneMusicPrepared = false; b.headphoneSco = false;
  b.headphoneAutoName[0] = b.headphonePeerAddress[0] = 0; b.headphoneTxReported = -1;
  b.headphoneUnresponsive=false;
  scheduleHeadphoneProbe();
}
// Called ONLY on the application/control task from its normal idle loop.
// No delays, flush, synchronous query, rail reset or playback-worker UART IO.
inline void serviceHeadphoneHealth(bool sendProbes = true) {
  auto& b=audioBus();
  pollHeadphones();
  if (!headphoneReady() || b.headphoneUnresponsive.load()) {
    b.headphoneProbePending=false;
    return;
  }
  // Diagnostic only: keep receiving events, but cancel active probing and
  // restart its interval after playback resumes normal health monitoring.
  if (!sendProbes) {
    scheduleHeadphoneProbe();
    return;
  }
  constexpr uint32_t intervalMs=10000,timeoutMs=2500,retryMs=1000;
  const uint32_t now=static_cast<uint32_t>(millis());
  const uint32_t elapsed=now-b.headphoneProbeAt;
  if (b.headphoneProbePending) {
    if (elapsed<timeoutMs) return;
    b.headphoneProbePending=false;
    ++b.headphoneProbeMisses;
    printf("AUDIO BT HEALTH: timeout seq=%lu misses=%u rx_bytes=%u\n",
           static_cast<unsigned long>(b.headphoneProbeSequence),b.headphoneProbeMisses,
           b.headphoneRxBytes-b.headphoneProbeRxStart);
    b.headphoneProbeAt=now;
    if (b.headphoneProbeMisses>=2) {
      // Invalidate only our local assumptions; the remote link is unknown.
      // The worker observes headphoneConnected=false before its next write.
      // Leave UART open for diagnostic events; reinitialize on explicit retry.
      b.headphoneConnected=false;
      b.headphoneModeReady=false;
      b.headphoneLinkUp=false;b.headphoneMusicPrepared=false;b.headphoneSco=false;
      b.headphoneAutoName[0]=b.headphonePeerAddress[0]=0;
      b.headphoneUnresponsive=true;
      metalioplus::reportAudioDiagnostic("Bluetooth UART unresponsive; playback suspended",b.headphoneProbeMisses);
    }
    return;
  }
  if (elapsed<(b.headphoneProbeMisses?retryMs:intervalMs)) return;
  constexpr char command[]="AT+GVER=1\r\n";
  ++b.headphoneProbeSequence;
  b.headphoneProbeRxStart=b.headphoneRxBytes;
  b.headphoneProbeAt=now;
  b.headphoneProbePending=true;
  const bool sent=b.uart.print(command)==sizeof(command)-1;
  printf("AUDIO BT HEALTH: query seq=%lu sent=%d misses=%u\n",
         static_cast<unsigned long>(b.headphoneProbeSequence),sent,b.headphoneProbeMisses);
  // A short write follows the same bounded timeout/retry path.
}
inline bool headphoneSend(const char* command) {
  auto& b = audioBus();
  if (b.uart.print(command) != strlen(command)) return false;
  b.uart.flush(); return true;
}
// Manufacturer's non-SCO music sequence. The module may not acknowledge PP;
// report the request, never claim end-to-end audio delivery from a UART write.
inline bool requestHeadphoneMusic() {
  auto& b = audioBus();
  if (!b.headphoneLinkUp || !b.headphoneModeReady || !b.headphoneUartOpen) return false;
  scheduleHeadphoneProbe(); // Do not overlap a health transaction with music setup.
  b.headphoneMusicPrepared = false;
  printf("AUDIO BT TX: AT+BTSCO=0\n");
  if (!headphoneSend("AT+BTSCO=0\r\n")) return false;
  delay(200);
  pollHeadphones();
  if (!b.headphoneLinkUp) return false;
  printf("AUDIO BT TX: AT+PP=1\n");
  if (!headphoneSend("AT+PP=1\r\n")) return false;
  // Allow asynchronous disconnect/SCO replies to arrive before starting I2S.
  const auto started = millis();
  while (millis() - started < 500) {
    pollHeadphones();
    if (!b.headphoneLinkUp) return false;
    delay(10);
  }
  if (b.headphoneSco) {
    metalioplus::reportAudioDiagnostic("Bluetooth remains in SCO; music not ready");
    return false;
  }
  scheduleHeadphoneProbe();
  b.headphoneMusicPrepared = true;
  metalioplus::reportAudioDiagnostic("Bluetooth music sequence sent");
  return true;
}
inline bool ensureHeadphoneMusicForPlayback() {
  auto& b = audioBus();
  if (!b.headphones) return true;
  pollHeadphones();
  if (!b.headphoneConnected || !b.headphoneLinkUp) return false;
  if (!b.headphoneMusicPrepared && !requestHeadphoneMusic()) {
    b.headphoneConnected = false;
    return false;
  }
  b.headphoneMusicPrepared = false; // Reapply on the next playback session.
  return true;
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
  scheduleHeadphoneProbe();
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
  pollHeadphones();
  printf("AUDIO BT TX: AT+GVER=1\n");
  if (!headphoneSend("AT+GVER=1\r\n")) return false;
  const auto started = millis();
  char line[sizeof(b.headphoneLine)];
  unsigned traced = 0;
  while (millis() - started < 2500) {
    if (!readHeadphoneLine(line, sizeof(line))) { delay(10); continue; }
    if (traced++ < 16) traceHeadphoneLine("VERSION", line);
    observeHeadphoneEvent(line);
    if (!parseHeadphoneVersion(line,b.headphoneVersion,sizeof(b.headphoneVersion))) continue;
    metalioplus::reportAudioDiagnostic("Bluetooth module firmware identified");
    return true;
  }
  metalioplus::reportAudioDiagnostic("Bluetooth firmware version not reported");
  return false;
}
inline bool waitForHeadphoneMode(size_t& received) {
  auto& b = audioBus();
  const auto before = b.headphoneRxBytes;
  const auto start = millis();
  char line[sizeof(b.headphoneLine)];
  unsigned traced = 0;
  while (millis() - start < 2500) {
    if (!readHeadphoneLine(line, sizeof(line))) { delay(10); continue; }
    if (traced++ < 32) traceHeadphoneLine("MODE", line);
    observeHeadphoneEvent(line);
    const char* p = line;
    while (*p == ' ' || *p == '\t') ++p;
    if (!strcmp(p, "SET MODE 2")) { received = b.headphoneRxBytes - before; return true; }
    if (!strcmp(p, "ERROR") || !strcmp(p, "FAIL")) break;
  }
  received = b.headphoneRxBytes - before;
  log_e("Metalio Plus audio: no SET MODE 2 acknowledgement (%u UART bytes)", static_cast<unsigned>(received));
  return false;
}
inline bool prepareHeadphoneMode(bool restart = false) {
  auto& b = audioBus();
  if (b.speaker || b.microphone || b.txEnabled || b.rxEnabled || !ensureBooted() || !setAmplifier(false)) return false;
  if (!restart && headphoneReady()) return true;
  // Explicit headphone selection is retained across every failure. Never
  // silently fall back to the speaker or trust a cached Mode 1 acknowledgement.
  const bool wasUnresponsive=b.headphoneUnresponsive.load();
  b.headphones = true; b.modeReady = false;
  resetHeadphoneConnection(); b.headphoneModeReady = false;
  b.headphoneVersion[0] = 0;
  closeHeadphoneUart();
  bool allSilent = true;
  auto initialize = [&](unsigned firstAttempt) {
    if (!openHeadphoneUart()) { allSilent = false; return false; }
    for (unsigned attempt = firstAttempt; attempt < firstAttempt + 2; ++attempt) {
      const auto bytesBefore = b.headphoneRxBytes;
      pollHeadphones();
      printf("AUDIO BT TX: AT+TX=1 (attempt %u)\n", attempt);
      bool sent = headphoneSend("AT+TX=1\r\n");
      size_t received = 0;
      if (sent) {
        const auto settle = millis();
        while (millis() - settle < 700) { pollHeadphones(); delay(10); }
        printf("AUDIO BT TX: AT+MODE=2 (attempt %u)\n", attempt);
        sent = headphoneSend("AT+MODE=2\r\n");
        if (sent && waitForHeadphoneMode(received)) {
          const auto settle = millis();
          while (millis() - settle < 1200) { pollHeadphones(); delay(10); }
          // Mode acknowledgement proves communication; older modules may
          // not report a version. Do not pretend a missing version is known.
          queryHeadphoneVersion();
          scheduleHeadphoneProbe();
          b.headphoneModeReady = true;
          pollHeadphones();
          metalioplus::reportAudioDiagnostic("Mode 2 confirmed", attempt);
          return true;
        }
      }
      allSilent = allSilent && sent && received == 0 && b.headphoneRxBytes == bytesBefore;
      if (!sent) break;
    }
    closeHeadphoneUart();
    return false;
  };
  if (initialize(1)) return true;
  // A mode rejection is not evidence of a hung radio. Only a fully silent
  // transaction permits automatic recovery; the same cooldown as Mode 1 applies.
  if (allSilent &&
      recoverPlusAudioRail("Silent Bluetooth UART; requesting guarded shared-rail recovery", 2) &&
      initialize(3)) return true;
  // A failed silent retry must not turn a diagnosed UART failure into a
  // misleading normal disconnected state.
  if (wasUnresponsive && allSilent) b.headphoneUnresponsive=true;
  metalioplus::reportAudioDiagnostic("Headphone mode failed");
  return false;
}
inline int scanHeadphones(HeadphoneDevice* devices, size_t capacity, bool freshDiscovery = false) {
  auto& b = audioBus();
  if (!devices || !capacity || !headphoneReady() || b.speaker || b.microphone) return -1;
  pollHeadphones();
  // Re-pair may discover while the old link is still reported; do not
  // issue a conflicting CONNECT until a disconnect has been observed.
  if (b.headphoneConnected.load() && !freshDiscovery) return -1;
  scheduleHeadphoneProbe();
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
      observeHeadphoneEvent(line);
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
inline bool connectHeadphones(const char* address, const char* selectedName = nullptr, bool freshDiscovery = false) {
  auto& b = audioBus();
  if (!validHeadphoneAddress(address) || b.speaker || b.microphone || !b.headphones ||
      !b.headphoneModeReady || !b.headphoneUartOpen) return false;
  b.headphoneConnected = false; b.headphoneMusicPrepared = false;
  pollHeadphones();
  scheduleHeadphoneProbe();
  // The module may reconnect its previously bonded peer during Mode 2 setup.
  // Let a reported reconnection finish before sending a conflicting CONNECT.
  if (b.headphoneAutoName[0] && !b.headphoneLinkUp) {
    const auto started = millis();
    while (!b.headphoneLinkUp && b.headphoneAutoName[0] && millis() - started < 5000) {
      pollHeadphones(); delay(10);
    }
  }
  auto finishConnection = [&]() {
    snprintf(b.headphonePeerAddress, sizeof(b.headphonePeerAddress), "%s", address);
    if (!requestHeadphoneMusic()) return false;
    // Re-establish music immediately before PCM for reconnects, including
    // the case where SLC finishes after the initial music request.
    if (!freshDiscovery) b.headphoneMusicPrepared = false;
    b.headphoneConnected = true;
    metalioplus::reportAudioDiagnostic("Headphones connected; music requested");
    return true;
  };
  if (freshDiscovery && b.headphoneLinkUp) {
    metalioplus::reportAudioDiagnostic("Fresh pairing refused: existing automatic link; put headset in pairing mode");
    return false;
  }
  if (b.headphoneLinkUp) {
    if (!strcmp(address, b.headphonePeerAddress) ||
        (selectedName && b.headphoneAutoName[0] && !strcmp(selectedName, b.headphoneAutoName))) {
      metalioplus::reportAudioDiagnostic("Reusing module-reported automatic reconnection");
      return finishConnection();
    }
    metalioplus::reportAudioDiagnostic("Module already linked; selected peer not verified");
    return false;
  }
  b.headphoneAutoName[0] = b.headphonePeerAddress[0] = 0;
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
      observeHeadphoneEvent(line);
      if (headphoneDisconnectEvent(line)) break;
      if (b.headphoneLinkUp) {
        if (selectedName && b.headphoneAutoName[0] && strcmp(selectedName, b.headphoneAutoName)) break;
        return finishConnection();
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
  resetHeadphoneConnection(); b.headphones = false; b.modeReady = false;
  // Never enable the amplifier until mode 1 is acknowledged on the next play.
  if (!initialize || configurePlusAudioMode()) return true;
  // An explicit off/speaker request failed. Keep the requested Bluetooth
  // route recoverable and block playback; the physical mode is unknown.
  b.headphones=true;
  return false;
}
// Application-task-only automatic route recovery. Unlike the explicit setup
// menu, the retry never waits in a UART loop or attempts a shared rail reset.
enum class RouteRecoveryResult { Pending, Connected, Speaker, Failed };
struct RouteRecovery {
  enum Phase { Idle, TxSettle, Mode2Ack, Mode2Settle, AutoLink, Connect,
               ScoSettle, MusicSettle, RxSettle, Mode1Ack };
  Phase phase=Idle;
  uint32_t at=0;
  char address[13]{}, name[64]{};
};
inline RouteRecovery& routeRecovery() { static RouteRecovery r; return r; }
inline void recoveryPhase(RouteRecovery::Phase phase) {
  auto& r=routeRecovery(); r.phase=phase; r.at=millis();
}
inline void cancelRouteRecovery() {
  auto& r=routeRecovery();
  if (r.phase==RouteRecovery::Idle) return;
  r.phase=RouteRecovery::Idle;
  auto& b=audioBus();
  closeHeadphoneUart(); resetHeadphoneConnection();
  b.headphoneModeReady=false; b.modeReady=false;
}
inline RouteRecoveryResult failRouteRecovery() {
  cancelRouteRecovery();
  metalioplus::reportAudioDiagnostic("Automatic audio recovery failed; playback paused");
  return RouteRecoveryResult::Failed;
}
inline RouteRecoveryResult beginRecoverySpeaker() {
  auto& b=audioBus();
  recoveryPhase(RouteRecovery::RxSettle);
  closeHeadphoneUart();resetHeadphoneConnection();
  b.headphoneModeReady=false;b.modeReady=false;
  if (!setAmplifier(false) || !openHeadphoneUart() ||
      !headphoneSend("AT+RX=2\r\n")) return failRouteRecovery();
  return RouteRecoveryResult::Pending;
}
inline RouteRecoveryResult beginRouteRecovery(const char* address,const char* name,bool reconnect) {
  auto& b=audioBus();auto& r=routeRecovery();
  if (!b.headphones || b.speaker || b.microphone || b.txEnabled || b.rxEnabled)
    return RouteRecoveryResult::Failed;
  snprintf(r.address,sizeof(r.address),"%s",address?address:"");
  snprintf(r.name,sizeof(r.name),"%s",name?name:"");
  if (!reconnect || !validHeadphoneAddress(r.address)) return beginRecoverySpeaker();
  metalioplus::reportAudioDiagnostic("Automatic headset reconnect");
  if (!headphoneReady()) {
    closeHeadphoneUart();resetHeadphoneConnection();b.headphoneModeReady=false;
    if (!openHeadphoneUart() || !headphoneSend("AT+TX=1\r\n")) return beginRecoverySpeaker();
    recoveryPhase(RouteRecovery::TxSettle);
  } else {
    scheduleHeadphoneProbe();recoveryPhase(RouteRecovery::AutoLink);
  }
  return RouteRecoveryResult::Pending;
}
inline RouteRecoveryResult serviceRouteRecovery() {
  auto& r=routeRecovery();auto& b=audioBus();
  if (r.phase==RouteRecovery::Idle) return RouteRecoveryResult::Failed;
  const uint32_t elapsed=millis()-r.at;
  bool mode2=false,mode1=false,error=false,disconnected=false;
  char line[sizeof(b.headphoneLine)];
  for (unsigned i=0;i<8 && readHeadphoneLine(line,sizeof(line));++i) {
    traceHeadphoneLine("RECOVERY",line);observeHeadphoneEvent(line);
    const char* p=line;while (*p==' ' || *p=='\t') ++p;
    mode2|=!strcmp(p,"SET MODE 2");mode1|=!strcmp(p,"SET MODE 1");
    error|=!strcmp(p,"ERROR")||!strcmp(p,"FAIL");
    disconnected|=headphoneDisconnectEvent(line);
  }
  switch(r.phase) {
    case RouteRecovery::TxSettle:
      if (elapsed>=700) {
        if (!headphoneSend("AT+MODE=2\r\n")) return beginRecoverySpeaker();
        recoveryPhase(RouteRecovery::Mode2Ack);
      }
      break;
    case RouteRecovery::Mode2Ack:
      if (mode2) {b.headphoneModeReady=true;recoveryPhase(RouteRecovery::Mode2Settle);}
      else if (error || elapsed>=2500) return beginRecoverySpeaker();
      break;
    case RouteRecovery::Mode2Settle:
      if (elapsed>=1200) recoveryPhase(RouteRecovery::AutoLink);
      break;
    case RouteRecovery::AutoLink:
      if (b.headphoneLinkUp) {
        if (strcmp(r.address,b.headphonePeerAddress) &&
            (!r.name[0] || strcmp(r.name,b.headphoneAutoName))) return beginRecoverySpeaker();
      } else {
        if (b.headphoneAutoName[0] && elapsed<5000) break;
        b.headphoneAutoName[0]=b.headphonePeerAddress[0]=0;
        char command[32];snprintf(command,sizeof(command),"AT+CONNECT=%s\r\n",r.address);
        if (!headphoneSend(command)) return beginRecoverySpeaker();
        recoveryPhase(RouteRecovery::Connect);break;
      }
      if (!headphoneSend("AT+BTSCO=0\r\n")) return beginRecoverySpeaker();
      recoveryPhase(RouteRecovery::ScoSettle);break;
    case RouteRecovery::Connect:
      if (disconnected || error || elapsed>=20000) return beginRecoverySpeaker();
      if (b.headphoneLinkUp) {
        if (b.headphoneAutoName[0] && strcmp(r.name,b.headphoneAutoName)) return beginRecoverySpeaker();
        if (!headphoneSend("AT+BTSCO=0\r\n")) return beginRecoverySpeaker();
        recoveryPhase(RouteRecovery::ScoSettle);
      }
      break;
    case RouteRecovery::ScoSettle:
      if (!b.headphoneLinkUp) return beginRecoverySpeaker();
      if (elapsed>=200) {
        if (!headphoneSend("AT+PP=1\r\n")) return beginRecoverySpeaker();
        recoveryPhase(RouteRecovery::MusicSettle);
      }
      break;
    case RouteRecovery::MusicSettle:
      if (!b.headphoneLinkUp) return beginRecoverySpeaker();
      if (elapsed>=500) {
        if (b.headphoneSco) return beginRecoverySpeaker();
        snprintf(b.headphonePeerAddress,sizeof(b.headphonePeerAddress),"%s",r.address);
        b.headphoneMusicPrepared=true;b.headphoneConnected=true;
        scheduleHeadphoneProbe();r.phase=RouteRecovery::Idle;
        metalioplus::reportAudioDiagnostic("Automatic headset reconnect succeeded");
        return RouteRecoveryResult::Connected;
      }
      break;
    case RouteRecovery::RxSettle:
      if (elapsed>=700) {
        if (!headphoneSend("AT+MODE=1\r\n")) return failRouteRecovery();
        recoveryPhase(RouteRecovery::Mode1Ack);
      }
      break;
    case RouteRecovery::Mode1Ack:
      if (mode1) {
        closeHeadphoneUart();resetHeadphoneConnection();
        b.headphoneModeReady=false;b.headphones=false;b.modeReady=true;
        b.headphoneVersion[0]=0;r.phase=RouteRecovery::Idle;
        metalioplus::reportAudioDiagnostic("Automatic speaker fallback confirmed");
        return RouteRecoveryResult::Speaker;
      }
      if (error || elapsed>=2500) return failRouteRecovery();
      break;
    default:return failRouteRecovery();
  }
  return RouteRecoveryResult::Pending;
}
// Idle speaker preparation: no I2S allocation, no amplifier, no Bluetooth
// commands or shared-rail resets. Never disrupt the display or networking
// just to prepare idle audio; on-demand playback can recover if permitted.
enum class SpeakerWarmupResult { Pending, Ready, Failed };
struct SpeakerWarmup {
  enum Phase { Idle, RxSettle, ModeAck, RetryWait };
  Phase phase=Idle;
  uint32_t at=0;
  unsigned attempts=0;
};
inline SpeakerWarmup& speakerWarmup() { static SpeakerWarmup w; return w; }
inline void cancelSpeakerWarmup() {
  auto& w=speakerWarmup();
  if(w.phase==SpeakerWarmup::Idle)return;
  w.phase=SpeakerWarmup::Idle;
  closeHeadphoneUart();audioBus().modeReady=false;
}
inline SpeakerWarmupResult endSpeakerWarmup(bool ready) {
  closeHeadphoneUart();speakerWarmup().phase=SpeakerWarmup::Idle;
  audioBus().modeReady=ready;
  metalioplus::reportAudioDiagnostic(ready?"Speaker boot preparation ready":"Speaker boot preparation failed; will retry on playback");
  return ready?SpeakerWarmupResult::Ready:SpeakerWarmupResult::Failed;
}
inline SpeakerWarmupResult sendWarmupRx() {
  auto& w=speakerWarmup();
  drainHeadphoneInput();
  ++w.attempts;
  if(!headphoneSend("AT+RX=2\r\n"))return endSpeakerWarmup(false);
  w.phase=SpeakerWarmup::RxSettle;w.at=millis();
  return SpeakerWarmupResult::Pending;
}
inline SpeakerWarmupResult beginSpeakerWarmup() {
  auto& b=audioBus();auto& w=speakerWarmup();
  if(b.headphones||b.speaker||b.microphone||b.txEnabled||b.rxEnabled||
     routeRecovery().phase!=RouteRecovery::Idle)return SpeakerWarmupResult::Failed;
  if(b.modeReady)return SpeakerWarmupResult::Ready;
  if(w.phase!=SpeakerWarmup::Idle)return SpeakerWarmupResult::Pending;
  if(!ensureBooted()||!setAmplifier(false)||!openHeadphoneUart())return SpeakerWarmupResult::Failed;
  w=SpeakerWarmup{};
  metalioplus::reportAudioDiagnostic("Preparing speaker mode in background");
  return sendWarmupRx();
}
inline SpeakerWarmupResult serviceSpeakerWarmup() {
  auto& w=speakerWarmup();auto& b=audioBus();
  if(w.phase==SpeakerWarmup::Idle)return b.modeReady?SpeakerWarmupResult::Ready:SpeakerWarmupResult::Failed;
  const uint32_t elapsed=millis()-w.at;
  char line[sizeof(b.headphoneLine)];size_t length=0;
  bool ack=false,error=false;
  for(unsigned i=0;i<8&&readHeadphoneLine(line,sizeof(line),&length);++i){
    traceHeadphoneLine("WARMUP",line,length);
    if(strlen(line)!=length)continue;
    const char* p=line;while(*p==' '||*p=='\t')++p;
    ack|=!strcmp(p,"SET MODE 1");
    error|=!strcmp(p,"ERROR")||!strcmp(p,"FAIL");
  }
  if(w.phase==SpeakerWarmup::RxSettle&&elapsed>=700){
    if(!headphoneSend("AT+MODE=1\r\n"))return endSpeakerWarmup(false);
    w.phase=SpeakerWarmup::ModeAck;w.at=millis();
  }else if(w.phase==SpeakerWarmup::ModeAck){
    if(ack)return endSpeakerWarmup(true);
    if(error||elapsed>=1000){
      if(w.attempts<2){w.phase=SpeakerWarmup::RetryWait;w.at=millis();}
      else return endSpeakerWarmup(false);
    }
  }else if(w.phase==SpeakerWarmup::RetryWait&&elapsed>=200)return sendWarmupRx();
  return SpeakerWarmupResult::Pending;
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
    cancelSpeakerWarmup();
    if (!configurePlusAudioMode() || (!input && !ensureHeadphoneMusicForPlayback())) return false;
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
