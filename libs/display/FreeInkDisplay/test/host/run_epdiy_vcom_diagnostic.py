#!/usr/bin/env python3
"""Exercise production VCOM sampling, apply/reset and SD restore with fake hardware."""
from pathlib import Path
import subprocess
import tempfile

source = (Path(__file__).resolve().parents[2] / "src/driver/EpdiyDriver.cpp").read_text()
a = source.index("constexpr int kDefaultVcom")
b = source.index("EpdiyHighlevelState g_hl;", a)
c = source.index("int EpdiyDriver::measuredVcomMv()")
d = source.index("void EpdiyDriver::requestResync", c)
code = r'''
#include <algorithm>
#include <cassert>
#include <cstdint>
#include <cstdio>
#define LOG_INF(...) do {} while(0)
#define LOG_ERR(...) do {} while(0)
static bool g_started = true, g_powered = false, g_resyncPending, g_glassMatchesFront = true;
static int g_powerLock = 1, g_powerOffTimer = 1;
static constexpr int portMAX_DELAY = 0, ESP_OK = 0;
static bool locked = false, applyFault = false;
static int powerOns, powerOffs, draws, polls, sample, failAt, failMode, delayMs, feedCount;
static int selectedMv = 1200;
static bool sdPresent = false, saveFault = false;
static int sdActive, sdMeasured, sdEligible;
static uint32_t sdCheck;
static bool loadTrial(int& a, int& m, int& e, uint32_t& c) {
    if (!sdPresent) return false;
    a = sdActive; m = sdMeasured; e = sdEligible; c = sdCheck; return true;
}
static bool saveTrial(int a, int m, int e, uint32_t c) {
    if (saveFault) { sdPresent = false; return false; }
    sdPresent = true; sdActive = a; sdMeasured = m; sdEligible = e; sdCheck = c; return true;
}
static int readings[] = {1190, 1180, 1180, 1190, 1180};
static int64_t clockUs;
static int esp_task_wdt_status(void*) { return ESP_OK; }
static void esp_task_wdt_reset() { ++feedCount; }
static int pdMS_TO_TICKS(int ms) { return ms; }
static void vTaskDelay(int ms) { assert(locked && !g_powered); delayMs += ms; }
static void epd_set_vcom(int mv) { assert(!g_powered); selectedMv = mv; }
static void xSemaphoreTake(int, int) { assert(!locked); locked = true; }
static void xSemaphoreGive(int) { assert(locked); locked = false; }
static void powerOffLocked() { assert(locked); if (g_powered) ++powerOffs; g_powered = false; }
static void epd_poweron() { assert(locked && !g_powered); ++powerOns; sample = powerOns; }
static int64_t esp_timer_get_time() { clockUs += 100000; return clockUs; }
struct EpdRect {};
struct EpdWaveform {};
static EpdWaveform epdiy_NULL;
struct { uint8_t* front_fb; } g_hl;
enum EpdDrawMode { MODE_DU = 1, MODE_PACKING_2PPB = 128, PREVIOUSLY_WHITE = 512 };
static constexpr int EPD_DRAW_SUCCESS = 0;
static int epd_clear_once_checked() { assert(locked && g_powered); return EPD_DRAW_SUCCESS; }
static EpdRect epd_full_screen() { return {}; }
static int epd_draw_base(EpdRect, const uint8_t*, EpdRect, EpdDrawMode mode, int,
                         const bool* lines, const uint8_t* columns, const EpdWaveform* waveform) {
    assert(locked && g_powered && !lines && !columns && waveform == &epdiy_NULL);
    assert(mode == (MODE_DU | MODE_PACKING_2PPB | PREVIOUSLY_WHITE));
    ++draws;
    return sample == failAt && failMode == 2 ? 1 : 0;
}
namespace metalioplus {
constexpr int DEFAULT_VCOM_MV = 1200;
int activeVcomMv() { return selectedMv; }
bool panelPowerGood() { return !applyFault && !(sample == failAt && failMode == 1); }
bool prepareVcomKickback() { return true; }
bool startVcomKickback() { return true; }
int pollVcomKickback(int& mv) {
    ++polls;
    if (sample == failAt && failMode == 3) return -1;
    if (sample == failAt && failMode == 4) return 0;
    assert(sample >= 1 && sample <= 5);
    mv = readings[sample - 1];
    return 1;
}
}
struct EpdiyDriver {
    int measureVcomKickback();
    int measuredVcomMv() const;
    int activeVcomMv() const;
    bool canApplyMeasuredVcom() const;
    bool setExperimentalVcom(bool);
    void configureVcomTrialStorage(bool (*)(int&, int&, int&, uint32_t&), bool (*)(int, int, int, uint32_t));
    bool vcomTrialSaved() const;
};
''' + source[a:b] + source[c:d] + r'''
static void counters() { powerOns = powerOffs = draws = polls = delayMs = 0; }
int main() {
    EpdiyDriver d;
    d.configureVcomTrialStorage(loadTrial, saveTrial);
    restoreVcomTrial();
    assert(d.activeVcomMv() == 1200 && d.measuredVcomMv() == -1 && !d.canApplyMeasuredVcom());
    assert(!d.setExperimentalVcom(true));
    assert(d.measureVcomKickback() == 1180 && d.canApplyMeasuredVcom());
    assert(powerOns == 5 && powerOffs == 5 && draws == 10 && polls == 5 && delayMs == 8000);
    assert(!locked && !g_powered && g_resyncPending && !g_glassMatchesFront && feedCount > 80);
    assert(d.activeVcomMv() == 1200);
    assert(d.setExperimentalVcom(true) && d.activeVcomMv() == 1180);
    assert(d.vcomTrialSaved() && sdPresent && sdActive == 1180);
    selectedMv = 1200; restoreVcomTrial();
    assert(d.activeVcomMv() == 1180 && d.measuredVcomMv() == 1180);
    assert(d.setExperimentalVcom(false) && d.activeVcomMv() == 1200);
    restoreVcomTrial(); assert(d.activeVcomMv() == 1200 && d.canApplyMeasuredVcom());
    assert(d.setExperimentalVcom(true));
    sdPresent = false; restoreVcomTrial();
    assert(d.activeVcomMv() == 1200 && !d.canApplyMeasuredVcom());
    counters(); assert(d.measureVcomKickback() == 1180);
    assert(d.setExperimentalVcom(true));
    sdCheck ^= 1; restoreVcomTrial();
    assert(d.activeVcomMv() == 1200 && !d.canApplyMeasuredVcom());
    counters(); assert(d.measureVcomKickback() == 1180);
    saveFault = true;
    assert(!d.setExperimentalVcom(true) && d.activeVcomMv() == 1200 && !d.vcomTrialSaved());
    restoreVcomTrial(); assert(d.activeVcomMv() == 1200 && !d.canApplyMeasuredVcom());
    saveFault = false;
    counters(); assert(d.measureVcomKickback() == 1180);
    applyFault = true;
    assert(!d.setExperimentalVcom(true) && d.activeVcomMv() == 1200 && !d.canApplyMeasuredVcom());
    applyFault = false;
    counters(); readings[0] = 1170;
    assert(d.measureVcomKickback() == 1180 && !d.canApplyMeasuredVcom());
    readings[0] = 1200; counters();
    assert(d.measureVcomKickback() == 1180 && !d.canApplyMeasuredVcom());
    readings[0] = 1190;
    for (int mode = 1; mode <= 4; ++mode) {
        counters(); failAt = 2; failMode = mode;
        assert(d.measureVcomKickback() == -1 && !d.canApplyMeasuredVcom());
        assert(powerOns == 2 && powerOffs == 2 && delayMs == 2000 && !g_powered && !locked);
    }
    g_started = false;
    assert(d.measureVcomKickback() == -1);
    puts("Five spaced samples, bounds, apply/reset, SD restore, invalid checksum, missing file, save failure, timeout and power-off passed");
}
'''
with tempfile.TemporaryDirectory(prefix="epdiy-vcom-") as tmp:
    p = Path(tmp)
    (p / "test.cpp").write_text(code)
    subprocess.run(["c++", "-std=c++17", "-Wall", "-Wextra", "-Werror",
                    str(p / "test.cpp"), "-o", str(p / "test")], check=True)
    subprocess.run([str(p / "test")], check=True)
