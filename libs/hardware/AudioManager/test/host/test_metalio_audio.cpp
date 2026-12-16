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
  AudiobookLimiter limiter;
  int32_t quiet[] = {outputSample(1000, 100), outputSample(-1000, 100)};
  limiter.apply(quiet, 2);
  assert(quiet[0] == 130762000 && quiet[1] == -quiet[0]);
  int32_t peaks[] = {INT32_MAX, INT32_MIN, outputSample(1000, 100), 0};
  limiter.apply(peaks, 4);
  assert(peaks[0] <= 2104533974 && peaks[1] >= -2104533974);
  assert(peaks[0] > 2000000000 && peaks[1] < -2000000000 && peaks[3] == 0);
  int32_t release[] = {outputSample(1000, 100)};
  limiter.apply(release, 1);
  assert(release[0] > peaks[2] && release[0] < 130762000);
  for (int i = 0; i < 200; ++i) {
    release[0] = outputSample(1000, 100); limiter.apply(release, 1);
  }
  assert(release[0] > 130500000 && release[0] <= 130762000);
  // Fixed gain is built into the same 0-100 curve, including mute.
  for (uint8_t v : {uint8_t(0),uint8_t(25),uint8_t(50),uint8_t(75),uint8_t(100)}) {
    AudiobookLimiter level;
    int32_t sample=outputSample(1000,v);
    const int32_t expected=static_cast<int32_t>(int64_t(sample)*AudiobookLimiter::GainQ16/65536);
    level.apply(&sample,1);assert(sample==expected);
  }
  int32_t muted[] = {0,0}; limiter.apply(muted, 2);
  assert(!muted[0] && !muted[1]);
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
  // A retained ENABLE bit with PG off is explicitly cleared and read back.
  Wire.tpsEnable=0x20;
  const auto clearBefore=Wire.tpsClearWrites;
  assert(resetAudioRailWithPanelOff() && Wire.tpsEnable==0 && Wire.tpsClearWrites==clearBefore+1);
  // An active rail, failed PMIC read or stuck enabled rail is a hard refusal.
  for (int failure = 0; failure < 3; ++failure) {
    Wire.tpsPg = failure == 0 ? 0x02 : 0;
    Wire.tpsEnable = failure == 1 ? 0x01 : 0;
    Wire.tpsEnableStuck = failure == 1;
    Wire.failTps = failure == 2;
    writesBefore = Wire.writes.size();
    assert(!resetAudioRailWithPanelOff());
    assert(Wire.writes.size() == writesBefore + 2);
    assert((outputLatch() & (PANEL_RAILS | AUDIO_RAIL)) == AUDIO_RAIL);
  }
  Wire.tpsPg = Wire.tpsEnable = 0;
  Wire.tpsEnableStuck = false;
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
  assert(uartCommands=="AT+BTSCO=0\r\nAT+PP=1\r\n"); // Refresh music, never switch to mode 1.
  uartActiveReply = "REMOTE DISCON\r\n"; uartReplyPos = 0; uartReplyActive = true;
  pollHeadphones();
  assert(!headphoneConnected() && headphoneSelected());
  releaseAudio(&owner, false);
  assert(!acquireAudio(&owner, false)); // No automatic speaker fallback.
  assert(selectLocalSpeaker() && !headphoneSelected());
  assert(acquireAudio(&owner, false) && startAudio(&owner, false));
  assert(setAmplifier(true) && (outputLatch() & (1u << PIN_AMP_ENABLE)));
  assert(setAmplifier(false));
  releaseAudio(&owner, false);
  // A remembered address can reconnect without a new inquiry.
  uartCommands.clear();
  assert(prepareHeadphoneMode());
  assert(connectHeadphones("844615E02C1C") && headphoneConnected());
  assert(uartCommands.find("AT+INQUIRING") == std::string::npos);
  assert(selectLocalSpeaker(false));
  puts("Metalio Plus saved-address direct reconnection passed");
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
  // A responsive software restart is allowed even during rail cooldown.
  const auto lastCut=audioBus().lastRailRecovery;
  assert(audioRecoveryCooldownSeconds()>0);
  assert(prepareHeadphoneMode(true) && headphoneReady());
  assert(audioBus().lastRailRecovery==lastCut);
  // A silent restart still respects the common guarded reset cooldown.
  uartMode2Reply.clear();
  assert(!prepareHeadphoneMode(true) && !headphoneReady() && headphoneSelected());
  assert(!acquireAudio(&owner, false));
  delay(30000);
  Wire.tpsEnable=0x20;Wire.tpsEnableStuck=true;
  const auto previousRecovery=audioBus().lastRailRecovery;
  assert(!prepareHeadphoneMode(true) && !headphoneReady());
  assert(!audioRailCutAttempted() && audioBus().lastRailRecovery==previousRecovery);
  Wire.tpsEnableStuck=false;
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

  // Recovered-module event ordering observed on hardware.
  uartMode2Reply = "AT+TX=0\r\nRECONNECT DEVICE NAME:Test Headphones\r\n"
                   "CONNECT SUCCESS\r\nSLC CONNECT SUCCESS\r\nSET MODE 2\r\n";
  uartVersionReply = "AT+GVER=V1.00\r\n";
  assert(prepareHeadphoneMode() && headphoneReady());
  assert(audioBus().headphoneTxReported==0 && audioBus().headphoneLinkUp && !headphoneConnected());
  uartCommands.clear();
  assert(!connectHeadphones("AABBCCDDEEFF", "Another device"));
  assert(!connectHeadphones("001122334455", "Test Headphones", true));
  assert(uartCommands.empty());
  assert(connectHeadphones("001122334455","Test Headphones"));
  assert(uartCommands=="AT+BTSCO=0\r\nAT+PP=1\r\n");
  assert(acquireAudio(&owner,false) && startAudio(&owner,false));
  releaseAudio(&owner,false);
  uartCommands.clear();
  assert(acquireAudio(&owner,false) && startAudio(&owner,false));
  assert(uartCommands=="AT+BTSCO=0\r\nAT+PP=1\r\n");
  uartActiveReply="SETUP SCO\r\n";uartReplyPos=0;uartReplyActive=true;
  pollHeadphones();
  assert(!headphoneConnected() && audioBus().headphoneLinkUp);
  releaseAudio(&owner,false);
  assert(selectLocalSpeaker(false));

  uartMode2Reply="SET MODE 2\r\n";
  assert(prepareHeadphoneMode());
  uartConnectReply="SLC CONNECT SUCCESS\r\n";
  assert(!connectHeadphones("001122334455") && !headphoneConnected());
  uartConnectReply="CONNECT SUCCESS\r\nREMOTE DISCON\r\n";
  assert(!connectHeadphones("001122334455") && !headphoneConnected());
  uartConnectReply="CONNECT SUCCESS\r\nSETUP SCO\r\n";
  assert(!connectHeadphones("001122334455") && !headphoneConnected());
  uartActiveReply="DISC SCO\r\n";uartReplyPos=0;uartReplyActive=true;
  assert(connectHeadphones("001122334455") && headphoneConnected());
  assert(selectLocalSpeaker(false));
  puts("Metalio Plus auto-reconnection, remote disconnect, SCO rejection and resume music sequence passed");
  // Pairing from a fresh scan must not reuse the module's stale auto link.
  assert(prepareHeadphoneMode());
  uartScanReply="INQUIRING START\r\nAT+BT:001122334455Test Headphones\r\nINQ COMPLETE\r\n";
  assert(scanHeadphones(devices,2)==1);
  uartConnectReply="CONNECT SUCCESS\r\n";
  uartCommands.clear();
  assert(connectHeadphones(devices[0].address,devices[0].name,true));
  assert(uartCommands=="AT+CONNECT=001122334455\r\nAT+BTSCO=0\r\nAT+PP=1\r\n");
  uartActiveReply="SLC CONNECT SUCCESS\r\n";uartReplyPos=0;uartReplyActive=true;
  uartCommands.clear();
  assert(acquireAudio(&owner,false)&&startAudio(&owner,false));
  assert(uartCommands=="AT+BTSCO=0\r\nAT+PP=1\r\n");
  releaseAudio(&owner,false);
  assert(selectLocalSpeaker(false));
  puts("Metalio Plus fresh discovery pairing and late SLC music refresh passed");

  // Re-pair without changing modes or cycling the shared rail. A still
  // connected peer can be discovered, but CONNECT must wait for disconnection.
  assert(prepareHeadphoneMode());
  assert(connectHeadphones("001122334455","Test Headphones"));
  const auto beforePairRail=audioBus().lastRailRecovery;
  const auto beforePairOpens=uartBegins;
  uartCommands.clear();
  assert(scanHeadphones(devices,2)==-1 && uartCommands.empty());
  uartScanReply="INQUIRING START\r\nREMOTE DISCON\r\nAT+BT:001122334455Test Headphones\r\nINQ COMPLETE\r\n";
  assert(scanHeadphones(devices,2,true)==1 && !headphoneConnected());
  assert(connectHeadphones(devices[0].address,devices[0].name,true));
  assert(headphoneConnected() && headphoneReady());
  assert(uartCommands.find("AT+MODE=")==std::string::npos);
  assert(uartBegins==beforePairOpens && audioBus().lastRailRecovery==beforePairRail);
  assert(selectLocalSpeaker(false));
  puts("Metalio Plus re-pair within existing transmitter mode passed");

  // A live UART is distinct from a connected peer. Health probes never wait
  // on the control task and never initiate shared-rail recovery.
  assert(prepareHeadphoneMode());
  assert(connectHeadphones("001122334455","Test Headphones"));
  assert(acquireAudio(&owner,false)&&startAudio(&owner,false));
  uartCommands.clear();
  delay(9999);
  serviceHeadphoneHealth();
  assert(uartCommands.empty());
  delay(1);
  const auto queryAt=millis();
  serviceHeadphoneHealth();
  assert(millis()==queryAt && audioBus().headphoneProbePending);
  assert(uartCommands=="AT+GVER=1\r\n");
  serviceHeadphoneHealth();
  assert(millis()==queryAt && !audioBus().headphoneProbePending);
  assert(headphoneConnected() && !headphoneUnresponsive());
  assert(!audioBus().headphoneProbeMisses);

  // The diagnostic mode suppresses only active queries, even if a query
  // was pending when the mode changed. Re-enable starts a fresh interval.
  uartVersionReply.clear();
  delay(10000);serviceHeadphoneHealth();
  assert(audioBus().headphoneProbePending);
  uartCommands.clear();
  delay(3000);serviceHeadphoneHealth(false);
  assert(!audioBus().headphoneProbePending && !audioBus().headphoneProbeMisses);
  delay(60000);serviceHeadphoneHealth(false);
  assert(uartCommands.empty() && headphoneConnected() && !headphoneUnresponsive());
  assert(!audioBus().headphoneProbePending);
  uartVersionReply="AT+GVER=V1.00\r\n";
  delay(9999);serviceHeadphoneHealth();
  assert(uartCommands.empty());
  delay(1);serviceHeadphoneHealth();serviceHeadphoneHealth();
  assert(uartCommands=="AT+GVER=1\r\n" && headphoneConnected());
  assert(!audioBus().headphoneProbePending && !audioBus().headphoneProbeMisses);

  // One dropped reply is tolerated. An unrelated event or command echo
  // is not accepted as a liveness acknowledgement.
  uartVersionReply="AT+GVER=1\r\nDISC SCO\r\n";
  delay(10000);serviceHeadphoneHealth();serviceHeadphoneHealth();
  assert(audioBus().headphoneProbePending);
  delay(2499);serviceHeadphoneHealth();
  assert(headphoneConnected() && !audioBus().headphoneProbeMisses);
  delay(1);serviceHeadphoneHealth();
  assert(headphoneConnected() && audioBus().headphoneProbeMisses==1);
  delay(1000);
  uartVersionReply="AT+GVER=V1.00\r\n";
  serviceHeadphoneHealth();serviceHeadphoneHealth();
  assert(headphoneConnected() && !audioBus().headphoneProbeMisses);

  // A genuinely silent module invalidates the cached link after two misses.
  uartVersionReply.clear();
  const auto priorRailRecovery=audioBus().lastRailRecovery;
  delay(10000);serviceHeadphoneHealth();
  delay(2500);serviceHeadphoneHealth();
  assert(headphoneConnected() && !headphoneUnresponsive());
  delay(1000);serviceHeadphoneHealth();
  delay(2500);serviceHeadphoneHealth();
  assert(!headphoneConnected() && headphoneUnresponsive() && !headphoneReady());
  assert(audioBus().lastRailRecovery==priorRailRecovery);
  // Late replies cannot resurrect an unverified connection.
  uartActiveReply="AT+GVER=V1.00\r\n";uartReplyPos=0;uartReplyActive=true;
  serviceHeadphoneHealth();
  assert(!headphoneConnected() && headphoneUnresponsive());
  releaseAudio(&owner,false);
  assert(!acquireAudio(&owner,false));
  // Recovery must not falsely clear a known UART failure if the module
  // remains silent and a recent rail reset prohibits another cut.
  audioBus().railRecoveryAttempted=true;
  audioBus().lastRailRecovery=millis();
  const auto recoveryBeforeRetry=audioBus().lastRailRecovery;
  uartMode2Reply.clear();
  assert(!prepareHeadphoneMode(true));
  assert(headphoneSelected() && headphoneUnresponsive() && !headphoneReady());
  assert(audioBus().lastRailRecovery==recoveryBeforeRetry);
  // A responsive software retry is allowed during the cooldown.
  uartMode2Reply="SET MODE 2\r\n";
  uartVersionReply="AT+GVER=V1.00\r\n";
  assert(prepareHeadphoneMode(true));
  assert(headphoneSelected() && headphoneReady() && !headphoneUnresponsive());
  assert(connectHeadphones("001122334455","Test Headphones"));
  assert(audioBus().lastRailRecovery==recoveryBeforeRetry);
  assert(selectLocalSpeaker(false) && !headphoneUnresponsive());
  uartCommands.clear();
  delay(20000);serviceHeadphoneHealth();
  assert(uartCommands.empty());

  // A responsive radio with an explicitly disconnected peer stays disconnected.
  uartVersionReply="AT+GVER=V1.00\r\n";
  assert(prepareHeadphoneMode() && !headphoneUnresponsive());
  assert(connectHeadphones("001122334455","Test Headphones"));
  uartActiveReply="REMOTE DISCON\r\n";uartReplyPos=0;uartReplyActive=true;
  uartCommands.clear();
  serviceHeadphoneHealth(false);
  assert(!headphoneConnected() && uartCommands.empty());
  delay(10000);serviceHeadphoneHealth();serviceHeadphoneHealth();
  assert(!headphoneConnected() && !headphoneUnresponsive() && headphoneReady());
  assert(headphoneSelected() && !headphoneLinkReported());
  const auto opensBeforeReconnect=uartBegins;
  const auto railBeforeReconnect=audioBus().lastRailRecovery;
  uartCommands.clear();
  assert(connectHeadphones("001122334455","Test Headphones"));
  assert(headphoneConnected() && headphoneLinkReported() && headphoneReady());
  assert(uartBegins==opensBeforeReconnect && audioBus().lastRailRecovery==railBeforeReconnect);
  assert(uartCommands.find("AT+MODE=")==std::string::npos);
  // Failed explicit speaker/off request must not permit accidental playback.
  uartFail=true;
  assert(!selectLocalSpeaker());
  assert(headphoneSelected() && !headphoneConnected() && !headphoneReady());
  assert(!acquireAudio(&owner,false));
  uartFail=false;
  assert(prepareHeadphoneMode());
  assert(headphoneReady() && headphoneSelected());
  assert(selectLocalSpeaker(false));
  // The automatic route state machine never advances the clock on a service
  // call. Simulate a lost I2S mode, a successful retry, a timeout and fallback.
  uartReply="SET MODE 1\r\n";uartConnectReply="CONNECT SUCCESS\r\n";
  assert(prepareHeadphoneMode() && connectHeadphones("001122334455","Test Headphones"));
  invalidateAudioMode();
  using Result=RouteRecoveryResult;
  auto runRecovery=[&](){
    Result result=Result::Pending;
    for(unsigned i=0;i<3500&&result==Result::Pending;++i){
      const auto before=millis();result=serviceRouteRecovery();assert(millis()==before);
      delay(10);
    }
    return result;
  };
  assert(beginRouteRecovery("001122334455","Test Headphones",true)==Result::Pending);
  assert(runRecovery()==Result::Connected && headphoneConnected());
  observeHeadphoneEvent("REMOTE DISCON");
  uartCommands.clear();uartConnectReply.clear();
  assert(beginRouteRecovery("001122334455","Test Headphones",true)==Result::Pending);
  assert(runRecovery()==Result::Speaker && !headphoneSelected() && audioBus().modeReady);
  assert(uartCommands.find("AT+CONNECT=001122334455\r\n")!=std::string::npos);
  assert(uartCommands.find("AT+CONNECT=",uartCommands.find("AT+CONNECT=")+1)==std::string::npos);
  assert(uartCommands.find("AT+MODE=1\r\n")!=std::string::npos);
  assert(prepareHeadphoneMode());
  uartReply="ERROR\r\n";
  assert(beginRouteRecovery("","",false)==Result::Pending);
  assert(runRecovery()==Result::Failed && headphoneSelected() && !headphoneConnected());
  assert(!acquireAudio(&owner,false));
  assert(prepareHeadphoneMode());
  assert(beginRouteRecovery("","",false)==Result::Pending);
  cancelRouteRecovery();
  assert(!audioBus().headphoneUartOpen && !headphoneConnected());
  assert(selectLocalSpeaker(false));
  // Boot preparation configures only Mode 1. It does not open I2S, turn on
  // the amplifier or issue transmitter/connection commands.
  using Warm=SpeakerWarmupResult;
  uartReply="SET MODE 1\r\n";uartCommands.clear();
  auto runWarm=[&](){
    Warm result=Warm::Pending;
    for(unsigned i=0;i<3500&&result==Warm::Pending;++i){
      const auto before=millis();result=serviceSpeakerWarmup();
      assert(millis()==before);
      delay(10);
    }
    return result;
  };
  assert(beginSpeakerWarmup()==Warm::Pending);
  assert(runWarm()==Warm::Ready&&!headphoneSelected()&&audioBus().modeReady);
  assert(!audioBus().tx&&!audioBus().rx&&!audioBus().headphoneUartOpen);
  assert(!(outputLatch()&(1u<<PIN_AMP_ENABLE)));
  assert(uartCommands=="AT+RX=2\r\nAT+MODE=1\r\n");
  uartCommands.clear();assert(acquireAudio(&owner,false));releaseAudio(&owner,false);
  assert(uartCommands.empty()); // already initialized
  invalidateAudioMode();assert(beginSpeakerWarmup()==Warm::Pending);
  cancelSpeakerWarmup();assert(!audioBus().headphoneUartOpen&&!audioBus().modeReady);
  // A wrong-mode/explicit error must not cause a rail cut.
  uartReply="ERROR\r\n";const auto beforeWarmRail=audioBus().lastRailRecovery;
  assert(beginSpeakerWarmup()==Warm::Pending);assert(runWarm()==Warm::Failed);
  assert(audioBus().lastRailRecovery==beforeWarmRail&&!audioBus().modeReady);
  // Fully silent UART must not cycle the shared rail in the background.
  delay(31000);uartReply.clear();
  audioRailRecovery()=[]()->bool {uartReply="SET MODE 1\r\n";return true;};
  assert(beginSpeakerWarmup()==Warm::Pending);assert(runWarm()==Warm::Failed);
  assert(!audioBus().modeReady&&!headphoneSelected()&&audioBus().lastRailRecovery==beforeWarmRail);
  // Explicit recovery is also prohibited while networking owns the rail.
  audioRailRecoveryPermission()=[](){return false;};
  assert(!recoverPlusAudioRail("test network guard"));
  assert(audioBus().lastRailRecovery==beforeWarmRail);
  audioRailRecoveryPermission()=nullptr;
  assert(recoverPlusAudioRail("test explicit recovery"));
  assert(audioBus().lastRailRecovery!=beforeWarmRail);
  puts("Metalio Plus non-disruptive boot preparation and network rail guard passed");
  puts("Metalio Plus automatic reconnect, timeout, confirmed fallback and cancellation passed");
  puts("Metalio Plus nonblocking UART health, retry, timeout, stale reply and disconnect tests passed");
  puts("Metalio Plus disconnect preserves transmitter, recovery and failed-off safeguards passed");
#endif
  puts("Metalio audio format, ownership, duplex lifecycle, cleanup and retries passed");
}
