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

  // Transmitter mode must be acknowledged, and connection must be confirmed.
  uartReply = "SET MODE 1\r\n";
  uartMode2Reply = "SET MODE 20\r\n";
  HeadphoneDevice devices[2]{};
  uartCommands.clear();
  assert(scanHeadphones(devices, 2) == -1 && uartCommands.empty()); // Explicit enable required.
  assert(!prepareHeadphoneMode());
  assert(headphoneSelected() && !headphoneConnected() && !headphoneReady());
  assert(!acquireAudio(&owner, false));
  assert(selectLocalSpeaker() && !headphoneSelected());
  uartMode2Reply = "SET MODE 2\r\n";
  uartScanReply = "INQUIRING START\r\nAT+BT:001122334455Headphones\r\n"
                  "AT+BT:INVALID00000bad\r\nAT+BT:001122334455Updated name\r\n"
                  "AT+BT:AABBCCDDEEFFSecond\r\nAT+BT:112233445566Overflow\r\nINQ COMPLETE\r\n";
  assert(prepareHeadphoneMode() && headphoneReady());
  assert(!strcmp(headphoneFirmwareVersion(), "V1.2.3"));
  assert(scanHeadphones(devices, 2) == 2);
  assert(uartRxBufferSize == 1024);
  assert(!strcmp(devices[0].address, "001122334455") && !strcmp(devices[0].name, "Updated name"));
  assert(!strcmp(devices[1].address, "AABBCCDDEEFF"));

  // Repeated inquiry reuses the confirmed mode. Empty results are valid,
  // while fragmentation, leading whitespace and malformed rows are bounded.
  uartCommands.clear();
  uartScanReply = "INQUIRING START\r\nINQ COMPLETE\r\n";
  assert(scanHeadphones(devices, 2) == 0);
  assert(uartCommands == "AT+INQUIRING\r\n");
  uartCommands.clear();
  uartFragmentEvery = 7; uartLastPause = size_t(-1);
  uartScanReply = "INQUIRING START\r\n \tAT+BT: 001122334455 Headphones  \r\n"
                  " AT+BT:aabbccddeeff Second\r\nAT+BT:invalid12345 Bad\r\n" +
                  std::string(600, 'X') + "\r\nINQ COMPLETE\r\n";
  assert(scanHeadphones(devices, 2) == 2);
  assert(uartCommands == "AT+INQUIRING\r\n");
  assert(!strcmp(devices[0].name, "Headphones"));
  assert(!strcmp(devices[1].address, "AABBCCDDEEFF"));
  assert(audioBus().headphoneDroppedLines == 1);
  uartFragmentEvery = 0;
  // Hardware log 25: a complete address and name were discarded because
  // an extra non-printable byte accompanied the result. Exercise NUL,
  // control bytes, and UTF-8, not just printable mock responses.
  uartScanReply = "INQUIRING START\r\nAT+BT:844615e02c1cSineAudio DS6301+";
  uartScanReply.push_back('\0');
  uartScanReply += "\r\nAT+BT:001122334455Head";
  uartScanReply.push_back('\x01');
  uartScanReply += "phones\r\nINQ COMPLETE\r\n";
  assert(scanHeadphones(devices, 2) == 2);
  assert(!strcmp(devices[0].address, "844615E02C1C"));
  assert(!strcmp(devices[0].name, "SineAudio DS6301+"));
  assert(!strcmp(devices[1].name, "Head phones"));
  assert(audioBus().headphoneDroppedLines == 0);

  // All types of discovered devices, including unnamed and UTF-8 names,
  // are listed up to the manufacturer's 64-device limit.
  HeadphoneDevice many[64]{};
  uartScanReply = "INQUIRING START\r\n";
  for (unsigned i = 0; i < 64; ++i) {
    char item[96];
    snprintf(item, sizeof(item), "AT+BT:AA000000%04X%s\r\n", i,
             i == 0 ? "" : i == 1 ? "Speaker \xE2\x99\xAB" : "Device");
    uartScanReply += item;
  }
  uartScanReply += "INQ COMPLETE\r\n";
  assert(scanHeadphones(many, 64) == 64);
  assert(!strcmp(many[0].name, many[0].address));
  assert(!strcmp(many[1].name, "Speaker \xE2\x99\xAB"));
  assert(audioBus().headphoneDroppedLines == 0);
  assert(!connectHeadphones("00112233445\r"));
  assert(!acquireAudio(&owner, false));
  uartConnectReply = "CONNECT TIMEOUT\r\n";
  assert(!connectHeadphones(devices[0].address) && !headphoneConnected());
  uartConnectReply = "CONNECT SUCCESS\r\n";
  uartCommands.clear();
  assert(connectHeadphones(devices[0].address) && headphoneConnected());
  assert(uartCommands == "AT+CONNECT=844615E02C1C\r\nAT+BTSCO=0\r\nAT+PP=1\r\n");
  uartCommands.clear();
  assert(acquireAudio(&owner, false) && startAudio(&owner, false));
  assert(!selectLocalSpeaker()); // No route changes with active I2S.
  assert(setAmplifier(true));
  assert(!(outputLatch() & (1u << PIN_AMP_ENABLE)));
  assert(uartCommands.empty()); // No implicit mode 1 while streaming to headphones.
  uartActiveReply = "DISCONNECTED\r\n"; uartReplyPos = 0; uartReplyActive = true;
  pollHeadphones();
  assert(!headphoneConnected() && headphoneSelected());
  releaseAudio(&owner, false);
  assert(!acquireAudio(&owner, false)); // No automatic speaker fallback.
  assert(selectLocalSpeaker() && !headphoneSelected());
  assert(acquireAudio(&owner, false) && startAudio(&owner, false));
  assert(setAmplifier(true) && (outputLatch() & (1u << PIN_AMP_ENABLE)));
  assert(setAmplifier(false));
  releaseAudio(&owner, false);
  // A scan without a complete response must time out, not enable playback.
  uartScanReply = "INQUIRING START\r\n";
  assert(prepareHeadphoneMode());
  const auto scanStart = millis();
  assert(scanHeadphones(devices, 2) == -1);
  assert(millis() - scanStart >= 30000 && millis() - scanStart < 34000);
  assert(!connectHeadphones("001122334455") && !acquireAudio(&owner, false));
  assert(selectLocalSpeaker(false));
  assert(!audioBus().headphoneUartOpen && !audioBus().modeReady);
  puts("Metalio Plus Bluetooth scan, pairing, mute, disconnect and local restoration passed");

  // Recover the exact failure seen on hardware: Mode 2 UART silent on
  // repeated enables, even though Mode 1 had previously been cached.
  delay(30000);
  audioRailRecovery() = []() -> bool {
    assert(!audioBus().headphoneUartOpen && !audioBus().txEnabled && !audioBus().rxEnabled);
    if (!resetAudioRailWithPanelOff()) return false;
    uartMode2Reply = "SET MODE 2\r\n";
    return true;
  };
  audioBus().modeReady = true;
  uartMode2Reply.clear();
  uartVersionReply = "AT+GVER=V9.8.7\r\n";
  uartCommands.clear();
  assert(prepareHeadphoneMode() && headphoneReady());
  assert(!strcmp(headphoneFirmwareVersion(), "V9.8.7"));
  assert(uartCommands.find("AT+MODE=1") == std::string::npos);
  assert(uartCommands.find("AT+GVER=1") != std::string::npos);
  // Explicit restart also respects the common guarded reset cooldown.
  assert(!prepareHeadphoneMode(true) && !headphoneReady() && headphoneSelected());
  assert(!acquireAudio(&owner, false));
  delay(30000);
  assert(prepareHeadphoneMode(true) && headphoneReady());
  assert(!strcmp(headphoneFirmwareVersion(), "V9.8.7"));
  assert(selectLocalSpeaker(false));

  // Non-silent errors never trigger automatic shared-rail cycling.
  delay(30000);
  uartMode2Reply = "ERROR\r\n";
  auto lastRecovery = audioBus().lastRailRecovery;
  assert(!prepareHeadphoneMode() && headphoneSelected() && !headphoneReady());
  assert(audioBus().lastRailRecovery == lastRecovery);
  uartMode2Reply = "SET MODE 2\r\n";
  uartVersionReply.clear();
  assert(prepareHeadphoneMode() && headphoneReady() && !headphoneFirmwareVersion()[0]);
  assert(selectLocalSpeaker(false));
  puts("Metalio Plus explicit enable, firmware identification, silent UART recovery and restart cooldown passed");
#endif
  puts("Metalio audio format, ownership, duplex lifecycle, cleanup and retries passed");
}
