#include <MetalioAudio.h>
#include <cassert>
#include <climits>
#include <cstdio>
using namespace freeink::metalio;
int main() {
  static_assert(FREEINK_CAP_AUDIO && FREEINK_CAP_IMU);
#if FREEINK_DEVICE_METALIO_EINK4_PLUS
  static_assert(!FREEINK_CAP_MIC);
  uartReply.clear();
  int owner = 0;
  const auto beforeTimeout = millis();
  assert(!acquireAudio(&owner, false));
  assert(millis() - beforeTimeout <= 8000);
  assert(uartCommands == "AT+RX=2\r\nAT+MODE=1\r\nAT+RX=2\r\nAT+MODE=1\r\nAT+RX=2\r\nAT+MODE=1\r\nAT+RX=2\r\nAT+MODE=1\r\n");
  assert(!audioBus().modeReady);
  assert(!audioBus().tx && !audioBus().speaker);
  uartReply = "ERROR\r\n";
  assert(!acquireAudio(&owner, false));
  uartReply = "SET MODE 10\r\n";
  assert(!acquireAudio(&owner, false));
  uartReply = "SET MODE 1\r\n";
  uartMissedReplies = 1;
  uartCommands.clear();
  assert(acquireAudio(&owner, false));
  assert(uartCommands == "AT+RX=2\r\nAT+MODE=1\r\nAT+RX=2\r\nAT+MODE=1\r\n");
  assert(audioBus().modeReady);
  const auto latch = freeink::metalioplus::outputLatch();
  assert(setAmplifier(true));
  assert(freeink::metalioplus::outputLatch() == (latch | (1u << freeink::metalioplus::PIN_AMP_ENABLE)));
  assert(setAmplifier(false));
  assert(freeink::metalioplus::outputLatch() == latch);
  releaseAudio(&owner, false);
  assert(freeink::metalioplus::outputLatch() & (1u << freeink::metalioplus::PIN_RADIO_POWER));
  const int opens = uartBegins;
  uartReply.clear(); // Already configured: a silent UART must not prevent playback.
  for (int i = 0; i < 10; ++i) {
    assert(acquireAudio(&owner, false) && startAudio(&owner, false));
    releaseAudio(&owner, false);
    assert(txFake.deleted && rxFake.deleted);
  }
  assert(uartBegins == opens && audioBus().modeReady);
  invalidateAudioMode();
  uartReply = "SET MODE 1\r\n";
#else
  static_assert(FREEINK_CAP_MIC);
#endif
  assert(outputSample(INT16_MIN, 100) == INT32_MIN);
  assert(outputSample(INT16_MAX, 100) == 2147418112);
  assert(outputSample(12345, 0) == 0);
  assert(outputSample(-1000, 50) == -16384000);
  assert(outputSample(1000, 255) == outputSample(1000, 100));
  assert(inputSample(INT32_MIN) == INT16_MIN);
  assert(inputSample(INT32_MAX) == INT16_MAX);
  assert(inputSample(-4096) == -1 && inputSample(4096) == 1);
  int speaker = 0, microphone = 0, other = 0;
  uartFail = true;
  assert(!acquireAudio(&speaker, false));
  assert(!audioBus().speaker && !audioBus().tx);
  uartFail = false;
  failAllocation = true;
  assert(!acquireAudio(&speaker, false));
  assert(!audioBus().speaker && !audioBus().tx);
  failAllocation = false;
  for (int failedChannel = 1; failedChannel <= 2; ++failedChannel) {
    failInitAt = initCalls + failedChannel;
    assert(!acquireAudio(&speaker, false));
    assert(txFake.deleted && rxFake.deleted && !audioBus().tx && !audioBus().rx);
  }
  failInitAt = 0;
  uartCommands.clear();
  assert(acquireAudio(&microphone, true));
#if FREEINK_DEVICE_METALIO_EINK4_PLUS
  assert(uartCommands.empty()); // A successful setup survives I2S allocation failures.
#else
  assert(uartCommands == "AT+RX=2\r\nAT+MODE=1\r\n");
#endif
  assert(acquireAudio(&microphone, true));
  assert(!acquireAudio(&other, true));
  failEnable = true;
  assert(!startAudio(&microphone, true));
  failEnable = false;
  assert(startAudio(&microphone, true));
  const int before = allocations;
  assert(acquireAudio(&speaker, false) && allocations == before);
  assert(startAudio(&speaker, false));
  assert(rxFake.enabled && txFake.enabled);
  releaseAudio(&other, false); // A non-owner cannot stop another stream.
  assert(txFake.enabled);
  releaseAudio(&speaker, false);
  assert(rxFake.enabled && !txFake.enabled && !txFake.deleted);
  assert(acquireAudio(&speaker, false) && startAudio(&speaker, false));
  releaseAudio(&microphone, true);
  assert(txFake.enabled && !rxFake.enabled);
  releaseAudio(&speaker, false);
  assert(txFake.deleted && rxFake.deleted && !audioBus().tx && !audioBus().rx);
  // Regular Metalio reconfigures on reopen; Plus retains its acknowledged mode.
  assert(acquireAudio(&speaker, false));
  releaseAudio(&speaker, false);
  assert(txFake.deleted && rxFake.deleted);
#if FREEINK_DEVICE_METALIO_EINK4_PLUS
  using namespace freeink::metalioplus;
  // The real board guard refuses a power cycle with panel controls or PG high.
  Wire.expander[0] &= ~(1u << PIN_TPS_PWR_GOOD);
  assert(setOutput(PIN_TPS_WAKEUP, true));
  auto writesBefore = Wire.writes.size();
  assert(!resetAudioRailWithPanelOff() && Wire.writes.size() == writesBefore);
  assert(setOutput(PIN_TPS_WAKEUP, false));
  Wire.expander[0] |= 1u << PIN_TPS_PWR_GOOD;
  writesBefore = Wire.writes.size();
  const auto stuckSince = millis();
  assert(!resetAudioRailWithPanelOff() && Wire.writes.size() == writesBefore + 2);
  assert(millis() - stuckSince >= 670 && millis() - stuckSince <= 700);
  assert((outputLatch() & (PANEL_RAILS | AUDIO_RAIL)) == AUDIO_RAIL);
  Wire.expander[0] &= ~(1u << PIN_TPS_PWR_GOOD);
  Wire.failExpander = true;
  assert(!resetAudioRailWithPanelOff());
  Wire.failExpander = false;
  // After a real power-off, PG can stay high briefly and reads can fail.
  // Both must recover while the TPS is awake in standby.
  Wire.expander[0] |= 1u << PIN_TPS_PWR_GOOD;
  Wire.pgFallsAt = millis() + 250;
  Wire.failInputReads = 3;
  const auto settlingSince = millis();
  assert(resetAudioRailWithPanelOff());
  assert(millis() - settlingSince >= 250 + 120 + 3000 + 80);
  assert(!Wire.failInputReads && !Wire.pgFallsAt);
  assert(outputLatch() & AUDIO_RAIL);
  Wire.pgFloatsHighInSleep = true;
  // A false high in sleep must not block recovery after verified standby.
  assert(resetAudioRailWithPanelOff());
  // An active rail, failed PMIC read or enabled rail is still a hard refusal.
  for (int failure = 0; failure < 3; ++failure) {
    Wire.tpsPg = failure == 0 ? 0x02 : 0;
    Wire.tpsEnable = failure == 1 ? 0x01 : 0;
    Wire.failTps = failure == 2;
    writesBefore = Wire.writes.size();
    assert(!resetAudioRailWithPanelOff());
    assert(Wire.writes.size() == writesBefore + 2);
    assert((outputLatch() & (PANEL_RAILS | AUDIO_RAIL)) == AUDIO_RAIL);
  }
  Wire.tpsPg = Wire.tpsEnable = 0;
  Wire.failTps = false;

  // Explicit rejection must not request hardware recovery.
  audioRailRecovery() = []() -> bool {
    assert(!audioBus().txEnabled && !audioBus().rxEnabled);
    const auto began = millis();
    const auto before = Wire.writes.size();
    if (!resetAudioRailWithPanelOff()) return false;
    assert(millis() - began >= 3080);
    assert(Wire.writes.size() == before + 7);
    assert((Wire.writes[before][1] & PANEL_RAILS) == (1u << PIN_TPS_WAKEUP));
    assert(!(Wire.writes[before + 1][1] & PANEL_RAILS));
    assert(!(Wire.writes[before + 3][2] & (1u << (PIN_RADIO_POWER - 8))));
    assert(Wire.writes[before + 4][1] & (1u << PIN_MOTOR));
    assert(!(Wire.writes[before + 5][1] & (1u << PIN_MOTOR)));
    assert(Wire.writes[before + 6][2] & (1u << (PIN_RADIO_POWER - 8)));
    uartReply = "SET MODE 1\r\n";
    uartMissedReplies = 2;
    return true;
  };
  invalidateAudioMode();
  uartReply = "ERROR\r\n";
  writesBefore = Wire.writes.size();
  assert(!acquireAudio(&owner, false));
  assert(!audioBus().railRecoveryAttempted && Wire.writes.size() == writesBefore);
  // Warm reset: UART is entirely silent until the coordinated power cycle.
  uartReply.clear();
  const auto beforeRecovery = outputLatch();
  assert(acquireAudio(&owner, false) && audioBus().modeReady);
  assert(audioBus().railRecoveryAttempted);
  assert(outputLatch() == beforeRecovery && !audioRailUncertain());
  releaseAudio(&owner, false);
  invalidateAudioMode();
  uartReply.clear();
  writesBefore = Wire.writes.size();
  assert(!acquireAudio(&owner, false)); // No second reset during cooldown.
  assert(Wire.writes.size() == writesBefore);

  // If a rail restoration was unverified, prohibit panel start until the
  // actual latch can be read and the shared supply restored.
  assert(setOutput(PIN_RADIO_POWER, false));
  audioRailUncertain() = true;
  Wire.failExpander = true;
  assert(!ensureAudioRailForPanel() && audioRailUncertain());
  Wire.failExpander = false;
  assert(ensureAudioRailForPanel() && !audioRailUncertain());
  assert(outputLatch() & AUDIO_RAIL);
  puts("Metalio Plus guarded rail reset, recovery cooldown, panel-on refusal and restoration passed");
#endif
  puts("Metalio audio format, ownership, duplex lifecycle, cleanup and retries passed");
}
