#!/usr/bin/env python3
"""Run production diagnostic control flow against a fake panel/PMIC."""
from pathlib import Path
import subprocess
import tempfile

source = (Path(__file__).resolve().parents[2] / "src/driver/EpdiyDriver.cpp").read_text()
a = source.index("int EpdiyDriver::measureVcomKickback()")
b = source.index("void EpdiyDriver::requestResync", a)
code = r'''
#include <cassert>
#include <cstdint>
#include <cstdio>
static bool g_started = true, g_powered = false, g_resyncPending, g_glassMatchesFront = true;
static int g_powerLock = 1, g_powerOffTimer = 1;
static constexpr int portMAX_DELAY = 0;
static bool locked = false;
static int powerOns, powerOffs, draws, polls, sample, failAt, failMode;
static int64_t clockUs;
static constexpr char TAG[] = "test";
#define LOG_INF(...) do { std::printf(__VA_ARGS__); } while(0)
#define LOG_ERR(...) do { std::printf(__VA_ARGS__); } while(0)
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
bool panelPowerGood() { return !(sample == failAt && failMode == 1); }
bool prepareVcomKickback() { return true; }
bool startVcomKickback() { return true; }
int pollVcomKickback(int& mv) {
    ++polls;
    if (sample == failAt && failMode == 3) return -1;
    if (sample == failAt && failMode == 4) return 0;
    const int values[] = {390, 510, 420};
    mv = values[sample - 1];
    return 1;
}
}
struct EpdiyDriver { int measureVcomKickback(); };
'''.replace('std::printf(__VA_ARGS__)', '(void)TAG') + source[a:b] + r'''
int main() {
    EpdiyDriver d;
    assert(d.measureVcomKickback() == 420);
    assert(powerOns == 3 && powerOffs == 3 && draws == 6 && polls == 3);
    assert(!locked && !g_powered && g_resyncPending && !g_glassMatchesFront);
    for (int mode = 1; mode <= 4; ++mode) {
        powerOns = powerOffs = draws = polls = 0;
        failAt = 2; failMode = mode;
        assert(d.measureVcomKickback() == -1);
        assert(powerOns == 2 && powerOffs == 2 && !g_powered && !locked);
    }
    g_started = false;
    assert(d.measureVcomKickback() == -1);
    puts("VCOM diagnostic median, timeout, failure and power-off policy passed");
}
'''
with tempfile.TemporaryDirectory(prefix="epdiy-vcom-") as tmp:
    p = Path(tmp)
    (p / "test.cpp").write_text(code)
    subprocess.run(["c++", "-std=c++17", "-Wall", "-Wextra", "-Werror",
                    str(p / "test.cpp"), "-o", str(p / "test")], check=True)
    subprocess.run([str(p / "test")], check=True)
