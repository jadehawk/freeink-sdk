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
#include <MetalioEInk4PlusBoard.h>
#endif

namespace freeink { namespace metalio {
constexpr uint32_t AUDIO_RATE = 16000;

#if FREEINK_DEVICE_METALIO_EINK4_PLUS
inline bool ensureBooted() { return metalioplus::ensureBooted(); }
inline bool setAmplifier(bool enabled) {
  return metalioplus::setOutput(metalioplus::PIN_AMP_ENABLE, enabled);
}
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
inline void invalidateAudioMode() { audioBus().modeReady = false; }

inline bool waitForModeAck(HardwareSerial& uart, size_t& received) {
  char reply[96]{};
  size_t used = 0;
  received = 0;
  bool overflow = false;
  const auto started = millis();
  while (millis() - started < 1000) {
    while (uart.available() && millis() - started < 1000) {
      const int c = uart.read();
      if (c < 0) break;
      ++received;
      if (c == '\r' || c == '\n') {
        reply[used] = 0;
        if (!overflow) {
          if (strstr(reply, "ERROR") || strstr(reply, "FAIL")) {
            log_e("Metalio Plus audio: module rejected local mode");
            return false;
          }
          const char* mode = strstr(reply, "SET MODE 1");
          if (mode && (mode[10] == 0 || mode[10] == ' ')) return true;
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
  log_e("Metalio Plus audio: no mode 1 acknowledgement (%u UART bytes)", static_cast<unsigned>(received));
  return false;
}

inline bool configurePlusAudioMode() {
  auto& b = audioBus();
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
  const auto recover = metalioplus::audioRailRecovery();
  if (!b.modeReady && allSilent && recover && !b.txEnabled && !b.rxEnabled &&
      (!b.railRecoveryAttempted || millis() - b.lastRailRecovery >= 30000)) {
    b.railRecoveryAttempted = true;
    b.lastRailRecovery = millis();
    metalioplus::reportAudioDiagnostic("Silent UART; requesting guarded shared-rail recovery", MAX_ATTEMPTS);
    if (recover()) {
      delay(700);
      b.uart.begin(115200, SERIAL_8N1, 38, 39);
      for (int attempt = 1; attempt <= MAX_ATTEMPTS; ++attempt) {
        if (attemptMode(MAX_ATTEMPTS + attempt)) break;
        if (attempt < MAX_ATTEMPTS) delay(200);
      }
      b.uart.end();
    } else {
      log_e("Metalio Plus audio: shared-rail recovery refused or failed");
    }
  }
  return b.modeReady;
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
