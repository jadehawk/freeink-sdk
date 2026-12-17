#include "EpdiyDriver.h"

#include <BoardConfig.h>

#if FREEINK_DRIVER_EPDIY
#include <MetalioPlusEpdBoard.h>
#include <esp_heap_caps.h>
#include <esp_task_wdt.h>
#include <algorithm>
#include <esp_log.h>
#include <esp_timer.h>
#include <freertos/FreeRTOS.h>
#include <freertos/semphr.h>

// Use the firmware serial logger when available; IDF logs may use another console.
#if __has_include(<Logging.h>)
#include <Logging.h>
#else
#define LOG_INF ESP_LOGI
#define LOG_ERR ESP_LOGE
#endif

#include <cstring>

extern "C" {
#include <epd_display.h>
#include <epd_highlevel.h>
#include <epdiy.h>
#include <waveforms/my_waveform.h>
extern const EpdWaveform epdiy_NULL;
}
#endif

namespace freeink {

#if FREEINK_DRIVER_EPDIY
namespace {

constexpr const char* TAG = "epdiy_drv";

// Conservative trial bounds based on this unit's measurements, not a
// manufacturer's panel rating. Never write the PMIC PROG bit or flash.
constexpr int kDefaultVcom = metalioplus::DEFAULT_VCOM_MV;
constexpr int kVcomSamples = 5;
constexpr uint32_t kVcomMagic = 0x56434D32u;
struct VcomTrial { uint32_t magic; int active; int measured; int eligible; uint32_t check; };
bool (*g_loadTrial)(int&, int&, int&, uint32_t&) = nullptr;
bool (*g_saveTrial)(int, int, int, uint32_t) = nullptr;
bool g_trialSaved = false;
VcomTrial g_vcom{0, kDefaultVcom, -1, 0, 0};
bool trialVoltage(int mv) { return mv >= 1180 && mv <= kDefaultVcom && mv % 10 == 0; }
uint32_t trialCheck(const VcomTrial& s) {
  return kVcomMagic ^ static_cast<uint32_t>(s.active) ^ (static_cast<uint32_t>(s.measured) << 8) ^
         (static_cast<uint32_t>(s.eligible) << 24);
}
bool validTrial(const VcomTrial& s) {
  return s.magic == kVcomMagic && s.check == trialCheck(s) && trialVoltage(s.active) &&
         (s.measured == -1 || (s.measured > 0 && s.measured < 5110 && s.measured % 10 == 0)) &&
         (s.eligible == 0 || (s.eligible == 1 && trialVoltage(s.measured)));
}
bool persistVcomTrial() {
  g_vcom.magic = kVcomMagic;
  g_vcom.check = trialCheck(g_vcom);
  g_trialSaved = g_saveTrial && g_saveTrial(g_vcom.active, g_vcom.measured, g_vcom.eligible, g_vcom.check);
  if (!g_trialSaved) LOG_ERR(TAG, "VCOM trial SD save failed");
  return g_trialSaved;
}
void restoreVcomTrial() {
  VcomTrial saved{kVcomMagic, kDefaultVcom, -1, 0, 0};
  g_trialSaved = g_loadTrial && g_loadTrial(saved.active, saved.measured, saved.eligible, saved.check) && validTrial(saved);
  g_vcom = g_trialSaved ? saved : VcomTrial{0, kDefaultVcom, -1, 0, 0};
  epd_set_vcom(g_vcom.active);
  LOG_INF(TAG, "VCOM boot: active %d mV, measured %d mV, SD record %s", g_vcom.active, g_vcom.measured,
          g_trialSaved ? "valid" : "missing/invalid");
}
void vcomFeedWatchdog() {
  if (esp_task_wdt_status(nullptr) == ESP_OK) esp_task_wdt_reset();
}
void vcomSettle() {
  // The rails and VCOM are off throughout this interval.
  for (int i = 0; i < 20; ++i) {
    vcomFeedWatchdog();
    vTaskDelay(pdMS_TO_TICKS(100));
  }
}

EpdiyHighlevelState g_hl;
bool g_started = false;
bool g_resyncPending = false;
// The glass still holds whatever was on it before begin() (the sleep cover, or
// the last frame before a restart), and a differential frame never drives the
// pixels that stay white. So the first frame after begin() drives every pixel
// whatever the wake reason; skipInitialResync() does not cancel it.
bool g_firstFrameAllPixels = false;
// False after a failed draw: the glass then differs from the front buffer, so
// an unchanged next frame must still be drawn.
bool g_glassMatchesFront = false;
// A grayscale base staged by displayGrayscaleBase() and not drawn yet, and the
// refresh mode it asked for.
bool g_basePending = false;
RefreshMode g_baseMode = RefreshMode::Fast;

// The TPS65185 rails stay up this long after a frame, so frames in quick
// succession (typing, list scrolling) skip the ~85 ms power-up. EPDiy advises
// against holding VCOM on the glass, so the hold is kept short.
constexpr uint64_t kPowerHoldUs = 1000 * 1000;
bool g_powered = false;
esp_timer_handle_t g_powerOffTimer = nullptr;
SemaphoreHandle_t g_powerLock = nullptr;

void powerOffLocked() {
  if (g_powerOffTimer) esp_timer_stop(g_powerOffTimer);
  if (g_powered) epd_poweroff();
  g_powered = false;
}

bool recoverAudioRail() {
  if (!g_started || !g_powerLock) return false;
  // Same mutex as waveforms, VCOM diagnostics and the deferred power-off timer.
  if (xSemaphoreTake(g_powerLock, pdMS_TO_TICKS(2000)) != pdTRUE) return false;
  powerOffLocked();
  const bool recovered = metalioplus::resetAudioRailWithPanelOff();
  xSemaphoreGive(g_powerLock);
  LOG_INF(TAG, "Audio shared rail recovery: %s", recovered ? "restored" : "failed or unsafe");
  return recovered;
}

void powerOffTimerFired(void*) {
  // A frame in progress holds the lock and re-arms the timer when it ends.
  if (xSemaphoreTake(g_powerLock, 0) != pdTRUE) return;
  powerOffLocked();
  xSemaphoreGive(g_powerLock);
}

// One 1-bpp byte (MSB = leftmost pixel, set = white) as four 4-bpp bytes.
// EPDiy stores the even pixel in the low nibble.
uint32_t g_expand[256];

void buildExpandTable() {
  for (int b = 0; b < 256; ++b) {
    uint32_t out = 0;
    for (int pair = 0; pair < 4; ++pair) {
      const uint8_t even = (b & (0x80 >> (2 * pair))) ? 0x0F : 0x00;
      const uint8_t odd = (b & (0x40 >> (2 * pair))) ? 0xF0 : 0x00;
      out |= static_cast<uint32_t>(even | odd) << (8 * pair);
    }
    g_expand[b] = out;
  }
}

// Returns how many 8-pixel groups differ from the frame EPDiy last drew. The
// front buffer still holds that frame until it is overwritten here.
uint32_t expandFrame(const uint8_t* fb) {
  const PanelGeometry geom = epdiyDriver().geometry();
  auto* front = reinterpret_cast<uint32_t*>(epd_hl_get_framebuffer(&g_hl));
  const uint32_t total = geom.bufferSize;
  uint32_t changed = 0;
  for (uint32_t i = 0; i < total; ++i) {
    const uint32_t next = g_expand[fb[i]];
    changed += front[i] != next;
    front[i] = next;
  }
  return changed;
}

// Overlay grey levels on EPDiy's 0 (black) .. 15 (white) scale, and the two
// 1-bpp selector planes the facade sends (PSRAM, allocated on first use).
// A flatbed scan of a 16-level ramp drawn with MY_WAVEFORM's GC16 put level 3
// at about 22% of the way from black to the paper, 5 at 40%, 7 at 62% and 10 at
// 86%. With 0x5/0xA the light grey nearly matched the paper and text looked
// aliased. 3 and 5 are slightly bold; 4 and 7 would split the range evenly, but
// the difference needs a magnifier.
constexpr uint8_t kGrayDark = 0x3;
constexpr uint8_t kGrayLight = 0x5;
uint8_t* g_lsb = nullptr;
uint8_t* g_msb = nullptr;

uint8_t* planeBuffer(GrayPlane plane) {
  uint8_t*& buf = plane == GrayPlane::Lsb ? g_lsb : g_msb;
  if (!buf) {
    buf = static_cast<uint8_t*>(heap_caps_calloc(epdiyDriver().geometry().bufferSize, 1, MALLOC_CAP_SPIRAM));
    if (!buf) LOG_ERR(TAG, "grey plane allocation failed");
  }
  return buf;
}

// Paint the planes' grey pixels over the B/W base the last display() left in
// the front buffer. The facade's framebuffer holds the last plane by now, not
// the page (see LgfxEpdDriver's overlayCanvasGray), so it is not used.
// Returns false when the planes select no pixel.
bool overlayGray() {
  if (!g_lsb || !g_msb) return false;
  bool any = false;
  uint8_t* front = epd_hl_get_framebuffer(&g_hl);
  const uint32_t total = epdiyDriver().geometry().bufferSize;
  for (uint32_t i = 0; i < total; ++i) {
    const uint8_t l = g_lsb[i];
    const uint8_t m = g_msb[i];
    if ((l | m) == 0) continue;
    any = true;
    uint8_t* px = front + i * 4;
    for (uint8_t bit = 0; bit < 8; ++bit) {
      const uint8_t mask = 0x80 >> bit;
      if (((l | m) & mask) == 0) continue;
      const uint8_t level = (m & mask) && !(l & mask) ? kGrayLight : kGrayDark;
      uint8_t& pair = px[bit / 2];
      pair = (bit & 1) ? static_cast<uint8_t>((pair & 0x0F) | (level << 4)) : static_cast<uint8_t>((pair & 0xF0) | level);
    }
  }
  return any;
}

// A 16-level image's ink (0 white .. 15 darkest, even steps) to the waveform
// level that shows it, interpolated from the ramp scan above (levels 3/5/7/10
// at 22/40/62/86% of the way from black to the paper).
constexpr uint8_t kInkLevel[16] = {15, 13, 10, 9, 8, 8, 7, 6, 6, 5, 4, 4, 3, 2, 1, 0};

// 16-level images are drawn with the calibration table (setGray16Levels),
// built from these numbers.
bool g_tuned = false;
uint8_t g_tunedPaths[16][3] = {};
// The glass holds ink from an every-pixel pass of the built-in table. It is
// driven deeper than the calibration table's clearing reaches, so the next
// calibrated frame starts from a clear.
bool g_deepInk = false;
// The glass holds a frame of a built-in table (every pixel or changed pixels);
// its ink is deeper than the calibration table's clearing reaches.
bool g_builtinInk = false;

// How a frame reaches the glass.
enum class Draw : uint8_t {
  Gc16Reinforced,  // trimmed transitions with gentle black/white same-color reinforcement
  Gc16All,      // every pixel, unchanged ones included: each is driven through black and back
  Gc16Clean,    // white pass, then draw from white
  Tuned,        // calibration table: changed pixels cleared to white, then driven to their level
  TunedClean,   // one black/white clear cycle, then every pixel from white with the calibration table
  TunedCleanFromFront,  // one black/white clear cycle, then every pixel from white, except that a pixel
                        // turning white is cleared from its recorded level
};

// Preserve the pending frame while driving the unknown pre-boot glass to white.
EpdDrawError whitePass(const EpdWaveform* waveform, int temperature) {
  const uint32_t n = static_cast<uint32_t>(epd_width()) * epd_height() / 2;
  auto* frame = static_cast<uint8_t*>(heap_caps_malloc(n, MALLOC_CAP_SPIRAM));
  if (!frame) return EPD_DRAW_FAILED_ALLOC;
  memcpy(frame, g_hl.front_fb, n);
  memset(g_hl.front_fb, 0xFF, n);
  epd_hl_waveform(&g_hl, &MY_WAVEFORM);
  const auto err = epd_hl_update_screen_from_white(&g_hl, MODE_GC16, temperature);
  epd_hl_waveform(&g_hl, waveform);
  memcpy(g_hl.front_fb, frame, n);
  heap_caps_free(frame);
  return err;
}

void drawFront(Draw how) {
  xSemaphoreTake(g_powerLock, portMAX_DELAY);
  const int64_t startUs = esp_timer_get_time();
  esp_timer_stop(g_powerOffTimer);
  if (!g_powered) {
    epd_poweron();
    g_powered = true;
  }
  if (!metalioplus::panelPowerGood() && metalioplus::activeVcomMv() != kDefaultVcom) {
    LOG_ERR(TAG, "Trial VCOM power/readback failed; restoring default");
    powerOffLocked();
    epd_set_vcom(kDefaultVcom);
    g_vcom.active = kDefaultVcom;
    g_vcom.eligible = 0;
    persistVcomTrial();
    epd_poweron();
    g_powered = true;
  }
  const int64_t poweredUs = esp_timer_get_time();
  if (!metalioplus::panelPowerGood()) {
    LOG_ERR(TAG, "panel power failed; frame not drawn");
    powerOffLocked();
    g_glassMatchesFront = false;
    xSemaphoreGive(g_powerLock);
    return;
  }
  const int temperature = static_cast<int>(epd_ambient_temperature());
  // The trimmed table reinforces same-color endpoints; cleanup keeps the full erase/redraw table.
  const EpdWaveform* fast = my_waveform_fast();
  const EpdWaveform* waveform = how == Draw::Gc16Reinforced && fast ? fast : &MY_WAVEFORM;
#ifdef MY_WAVEFORM_HAS_TUNED
  if ((how == Draw::Tuned || how == Draw::TunedClean || how == Draw::TunedCleanFromFront) && my_waveform_tuned())
    waveform = my_waveform_tuned();
#endif
  epd_hl_waveform(&g_hl, waveform);
  const auto run = [&]() -> enum EpdDrawError {
    switch (how) {
      case Draw::Tuned:
        return epd_hl_update_screen_full(&g_hl, MODE_GC16, temperature);
      case Draw::TunedClean: {
        if (g_firstFrameAllPixels) {
          const auto err = whitePass(waveform, temperature);
          if (err != EPD_DRAW_SUCCESS) return err;
        }
        const enum EpdDrawError cleared = epd_clear_once_checked();
        return cleared == EPD_DRAW_SUCCESS ? epd_hl_update_screen_from_white(&g_hl, MODE_GC16, temperature) : cleared;
      }
      case Draw::TunedCleanFromFront: {
        const enum EpdDrawError cleared = epd_clear_once_checked();
        if (cleared != EPD_DRAW_SUCCESS) return cleared;
        // The clear cycle left the glass near white, so a pixel with ink to
        // show is drawn from white; one turning white keeps its recorded level
        // as the start, so old ink gets the table's clearing frames as well.
        const uint8_t* fr = g_hl.front_fb;
        uint8_t* bk = g_hl.back_fb;
        const uint32_t n = static_cast<uint32_t>(epd_width()) * epd_height() / 2;
        for (uint32_t i = 0; i < n; ++i) {
          const uint8_t keepLow = (fr[i] & 0x0F) == 0x0F ? (bk[i] & 0x0F) : 0x0F;
          const uint8_t keepHigh = (fr[i] & 0xF0) == 0xF0 ? (bk[i] & 0xF0) : 0xF0;
          bk[i] = keepHigh | keepLow;
        }
        return epd_hl_update_screen_full(&g_hl, MODE_GC16, temperature);
      }
      case Draw::Gc16Reinforced:
        // Only the trimmed table has gentle diagonals; retain differential fallback on allocation failure.
        return fast ? epd_hl_update_screen_full(&g_hl, MODE_GC16, temperature)
                    : epd_hl_update_screen(&g_hl, MODE_GC16, temperature);
      case Draw::Gc16All:
        return epd_hl_update_screen_full(&g_hl, MODE_GC16, temperature);
      case Draw::Gc16Clean: {
        const auto err = whitePass(waveform, temperature);
        return err == EPD_DRAW_SUCCESS ? epd_hl_update_screen_from_white(&g_hl, MODE_GC16, temperature) : err;
      }
    }
    return EPD_DRAW_SUCCESS;
  };
  enum EpdDrawError err = run();
  const int64_t drawnUs = esp_timer_get_time();
  if (err & EPD_DRAW_EMPTY_LINE_QUEUE) {
    // A line-stream fault aborts the waveform partway, leaving pixels half
    // driven. EPDiy only records a frame as drawn when it succeeds, so running
    // it again drives the same pixels from their recorded level to the target.
    LOG_ERR(TAG, "line stream fault; redrawing frame");
    err = run();
    // Still failing: drive every pixel on the next frame.
    if (err != EPD_DRAW_SUCCESS) g_resyncPending = true;
  }
  // The rails drop kPowerHoldUs after the last frame (see kPowerHoldUs).
  if (!g_powerOffTimer || esp_timer_start_once(g_powerOffTimer, kPowerHoldUs) != ESP_OK) powerOffLocked();
  static const char* const kDrawNames[] = {"GC16 reinforced", "GC16 all", "GC16 clean", "tuned", "tuned clean",
                                           "tuned clean from front"};
  const int64_t endUs = esp_timer_get_time();
  LOG_INF(TAG, "%s frame: %lld ms (power on %lld, waveform %lld) waveform=%s skipped=%d+%d result=0x%x",
          kDrawNames[static_cast<uint8_t>(how)], static_cast<long long>((endUs - startUs) / 1000),
          static_cast<long long>((poweredUs - startUs) / 1000), static_cast<long long>((drawnUs - poweredUs) / 1000),
          how == Draw::Gc16Reinforced && fast ? "trimmed" : "full", epd_last_leading_skip(), epd_last_trailing_skip(),
          static_cast<unsigned>(err));
  g_glassMatchesFront = err == EPD_DRAW_SUCCESS;
  if (err == EPD_DRAW_SUCCESS) {
    g_firstFrameAllPixels = false;
    g_deepInk = how == Draw::Gc16All || how == Draw::Gc16Clean;
    g_builtinInk = g_deepInk || how == Draw::Gc16Reinforced;
  }
  if (err != EPD_DRAW_SUCCESS) LOG_ERR(TAG, "EPDiy update failed: 0x%x", static_cast<unsigned>(err));
  xSemaphoreGive(g_powerLock);
}

}  // namespace

PanelGeometry EpdiyDriver::geometry() const {
  const uint16_t w = BoardConfig::ACTIVE.displayWidth;
  const uint16_t h = BoardConfig::ACTIVE.displayHeight;
  const uint16_t wb = w / 8;
  return {w, h, wb, static_cast<uint32_t>(wb) * h};
}

void EpdiyDriver::begin(EpdBus& bus) {
  (void)bus;
  if (g_started) return;
  g_started = true;
  buildExpandTable();
  g_powerLock = xSemaphoreCreateMutex();
  const esp_timer_create_args_t timerArgs = {.callback = powerOffTimerFired, .name = "epd_power_off"};
  esp_timer_create(&timerArgs, &g_powerOffTimer);
  // EPD_LUT_64K selects the S31 pixel-pair lookup; the 1K lookup underruns the
  // LCD stream on this panel (see libs/display/Epdiy/NOTICE.md).
  epd_init(&metalioplus::epdBoard(), &E0470A14_AF, EPD_LUT_64K);
  restoreVcomTrial();
  epd_set_rotation(EPD_ROT_LANDSCAPE);
  my_waveform_init();
  g_hl = epd_hl_init(&MY_WAVEFORM);
  // Skip leading phases only when none of the selected transitions drive a pixel.
  epd_set_leading_skip(true);
  // The first refresh clears the unknown glass before drawing the new frame.
  epd_hl_set_all_white(&g_hl);
  g_firstFrameAllPixels = true;
  metalioplus::audioRailRecovery() = recoverAudioRail;
  metalioplus::audioDiagnostic() = [](const char* event, unsigned detail) {
    LOG_INF("AUDIO", "%s (detail=%u)", event, detail);
  };
}

int EpdiyDriver::measuredVcomMv() const { return g_vcom.measured; }
int EpdiyDriver::activeVcomMv() const { return metalioplus::activeVcomMv(); }
void EpdiyDriver::configureVcomTrialStorage(bool (*load)(int&, int&, int&, uint32_t&),
                                               bool (*save)(int, int, int, uint32_t)) {
  g_loadTrial = load;
  g_saveTrial = save;
}
bool EpdiyDriver::vcomTrialSaved() const { return g_trialSaved; }
bool EpdiyDriver::canApplyMeasuredVcom() const { return g_vcom.eligible && trialVoltage(g_vcom.measured); }

bool EpdiyDriver::setExperimentalVcom(bool apply) {
  if (!g_started || !g_powerLock || (apply && !canApplyMeasuredVcom())) return false;
  xSemaphoreTake(g_powerLock, portMAX_DELAY);
  const int wanted = apply ? g_vcom.measured : kDefaultVcom;
  powerOffLocked();
  epd_set_vcom(wanted);
  epd_poweron();
  g_powered = true;
  const bool ok = metalioplus::panelPowerGood();
  powerOffLocked();
  if (!ok) {
    epd_set_vcom(kDefaultVcom);
    g_vcom.eligible = 0;
  }
  g_vcom.active = metalioplus::activeVcomMv();
  const bool saved = persistVcomTrial();
  if (!saved && apply) {
    epd_set_vcom(kDefaultVcom);
    g_vcom.active = kDefaultVcom;
    persistVcomTrial();
  }
  g_resyncPending = true;
  g_glassMatchesFront = false;
  LOG_INF(TAG, "VCOM trial: requested %d mV, active %d mV, power verification %d", wanted, g_vcom.active, ok);
  xSemaphoreGive(g_powerLock);
  return ok && saved;
}

int EpdiyDriver::measureVcomKickback() {
  if (!g_started || !g_powerLock || !g_powerOffTimer) return -1;
  xSemaphoreTake(g_powerLock, portMAX_DELAY);
  powerOffLocked();
  int readings[kVcomSamples] = {};
  bool ok = true;
  // The EPDiy NULL LUT drives no pixel transitions. Full-screen, no diff
  // masks or phase trimming: even unchanged pixels must be clocked.
  const auto nullFrame = []() {
    return epd_draw_base(epd_full_screen(), g_hl.front_fb, epd_full_screen(),
                         static_cast<EpdDrawMode>(MODE_DU | MODE_PACKING_2PPB | PREVIOUSLY_WHITE),
                         25, nullptr, nullptr, &epdiy_NULL) == EPD_DRAW_SUCCESS;
  };
  for (int i = 0; i < kVcomSamples && ok; ++i) {
    if (i) vcomSettle();
    vcomFeedWatchdog();
    epd_poweron();
    g_powered = true;
    // Start each acquisition from a white panel for comparability. Clear
    // with normal VCOM before floating the common electrode.
    ok = metalioplus::panelPowerGood() && epd_clear_once_checked() == EPD_DRAW_SUCCESS &&
         metalioplus::prepareVcomKickback() && nullFrame() && metalioplus::startVcomKickback();
    const int64_t started = esp_timer_get_time();
    int result = 0;
    while (ok && result == 0 && esp_timer_get_time() - started < 3000000) {
      vcomFeedWatchdog();
      ok = nullFrame();
      if (ok) result = metalioplus::pollVcomKickback(readings[i]);
      if (result < 0) ok = false;
    }
    ok = ok && result == 1;
    powerOffLocked();  // includes HiZ/register cleanup on every exit
    if (ok) LOG_INF(TAG, "VCOM diagnostic raw kickback %d/%d: %d mV", i + 1, kVcomSamples, readings[i]);
  }
  // The glass may have changed during measurement; next paint must resync.
  g_resyncPending = true;
  g_glassMatchesFront = false;
  if (!ok) {
    g_vcom.measured = -1;
    g_vcom.eligible = 0;
    persistVcomTrial();
    xSemaphoreGive(g_powerLock);
    LOG_ERR(TAG, "VCOM diagnostic failed; operating VCOM remains %d mV", metalioplus::activeVcomMv());
    return -1;
  }
  std::sort(readings, readings + kVcomSamples);
  const int median = readings[kVcomSamples / 2];
  g_vcom.measured = median;
  g_vcom.eligible = trialVoltage(readings[0]) && trialVoltage(readings[kVcomSamples-1]) &&
                    readings[kVcomSamples-1] - readings[0] <= 10;
  persistVcomTrial();
  xSemaphoreGive(g_powerLock);
  LOG_INF(TAG, "VCOM raw kickback median %d mV (not applied); operating VCOM %d mV; spread %d mV; eligible %d", median,
          metalioplus::activeVcomMv(), readings[kVcomSamples-1]-readings[0], g_vcom.eligible);
  return median;
}

void EpdiyDriver::requestResync(uint8_t settlePasses) {
  // One full GC16 pass already drives every pixel to its target here.
  (void)settlePasses;
  g_resyncPending = true;
}

void EpdiyDriver::skipInitialResync() { g_resyncPending = false; }

void EpdiyDriver::deepSleep(EpdBus& bus) {
  (void)bus;
  // Redraw the completed sleep image on every pixel, unless it already was.
  if (g_started && g_glassMatchesFront && !g_deepInk) drawFront(Draw::Gc16All);
  if (!g_started) return;
  xSemaphoreTake(g_powerLock, portMAX_DELAY);
  powerOffLocked();
  xSemaphoreGive(g_powerLock);
}

void EpdiyDriver::display(EpdBus& bus, const uint8_t* fb, const uint8_t* prev, RefreshMode mode, bool turnOff) {
  (void)bus;
  (void)prev;
  (void)turnOff;  // the rails are always dropped below
  if (!g_started || !fb) return;
  const uint32_t changed = expandFrame(fb);
  g_basePending = false;  // a plain frame replaces any staged grayscale base
  // Full and Half drive every pixel; driving only the changed ones left traces
  // of earlier frames.
  Draw how = mode == RefreshMode::Fast ? Draw::Gc16Reinforced : Draw::Gc16All;
  if (g_firstFrameAllPixels || g_resyncPending) {
    how = g_firstFrameAllPixels ? Draw::Gc16Clean : Draw::Gc16All;
  } else if (mode == RefreshMode::Fast && changed == 0 && g_glassMatchesFront) {
    return;  // nothing to drive; skip the TPS65185 power-up
  }
  g_resyncPending = false;

  drawFront(how);
}

void EpdiyDriver::copyGrayscaleLsb(EpdBus& bus, const uint8_t* lsb) {
  (void)bus;
  uint8_t* dst = planeBuffer(GrayPlane::Lsb);
  if (dst && lsb) memcpy(dst, lsb, geometry().bufferSize);
}

void EpdiyDriver::copyGrayscaleMsb(EpdBus& bus, const uint8_t* msb) {
  (void)bus;
  uint8_t* dst = planeBuffer(GrayPlane::Msb);
  if (dst && msb) memcpy(dst, msb, geometry().bufferSize);
}

void EpdiyDriver::writeGrayscalePlaneStrip(EpdBus& bus, GrayPlane plane, const uint8_t* rows, uint16_t yStart,
                                           uint16_t numRows) {
  (void)bus;
  uint8_t* dst = planeBuffer(plane);
  if (!dst || !rows) return;
  const PanelGeometry geom = geometry();
  memcpy(dst + static_cast<uint32_t>(yStart) * geom.widthBytes, rows, static_cast<size_t>(numRows) * geom.widthBytes);
}

void EpdiyDriver::displayGray(EpdBus& bus, const uint8_t* fb, bool turnOff, const unsigned char* lut,
                              bool factoryMode) {
  (void)bus;
  (void)fb;
  (void)turnOff;
  (void)lut;
  (void)factoryMode;
  if (!g_started) return;
  const bool grey = overlayGray();
  if (!grey && !g_basePending) return;
  // One waveform for the staged base and grey pixels, using the base refresh mode.
  Draw how = Draw::Gc16Reinforced;
  if (g_basePending) {
    if (g_baseMode != RefreshMode::Fast || g_resyncPending) how = Draw::Gc16All;
    g_resyncPending = false;
    g_basePending = false;
  }
  if (g_firstFrameAllPixels) how = Draw::Gc16Clean;
  drawFront(how);
}

void EpdiyDriver::displayGrayscaleBase(EpdBus& bus, const uint8_t* fb, RefreshMode fallback, bool turnOff) {
  (void)bus;
  (void)turnOff;
  if (!g_started || !fb) return;
  expandFrame(fb);
  g_basePending = true;
  g_baseMode = fallback;
  // Until displayGray() draws it, the glass no longer matches the front buffer.
  g_glassMatchesFront = false;
}

bool EpdiyDriver::setGray16Levels(EpdBus& bus, const uint8_t (*paths)[3]) {
  (void)bus;
#ifdef MY_WAVEFORM_HAS_TUNED
  if (!g_started) return false;
  if (!paths) {
    g_tuned = false;
    return true;
  }
  // The image's level l is EPDiy level 15 - l.
  my_tuned_level_t levels[16];
  for (int ink = 0; ink < 16; ++ink) levels[15 - ink] = {paths[ink][0], paths[ink][1], paths[ink][2]};
  if (my_waveform_tuned_set(levels) == 0) return false;
  memcpy(g_tunedPaths, paths, sizeof(g_tunedPaths));
  g_tuned = true;
  return true;
#else
  (void)paths;
  return false;
#endif
}

bool EpdiyDriver::getGray16Levels(uint8_t (*paths)[3]) const {
#ifdef MY_WAVEFORM_HAS_TUNED
  if (!g_started || !paths) return false;
  if (!g_tuned) {
    my_tuned_level_t levels[16];
    my_waveform_tuned_defaults(levels);
    for (int ink = 0; ink < 16; ++ink) {
      paths[ink][0] = levels[15 - ink].black;
      paths[ink][1] = levels[15 - ink].pull;
      paths[ink][2] = levels[15 - ink].clear;
    }
    return true;
  }
  memcpy(paths, g_tunedPaths, sizeof(g_tunedPaths));
  return true;
#else
  (void)paths;
  return false;
#endif
}

bool EpdiyDriver::displayGray16Image(EpdBus& bus, const uint8_t* levels, bool turnOff, bool fast) {
  (void)bus;
  (void)turnOff;  // the rails are always dropped after a frame
  if (!g_started || !levels) return false;
  // The image has the left pixel in the high nibble; EPDiy in the low one.
  uint8_t* front = epd_hl_get_framebuffer(&g_hl);
  const uint32_t total = geometry().bufferSize * 4;
  uint32_t changed = 0;
  if (g_tuned) {
    // Level 15 - ink with the nibbles swapped is ~byte with the nibbles
    // swapped, four bytes at a time.
    uint32_t* frontWords = reinterpret_cast<uint32_t*>(front);
    for (uint32_t i = 0; i < total / 4; ++i) {
      uint32_t word;
      memcpy(&word, levels + i * 4, 4);
      word = ~word;
      const uint32_t next = ((word >> 4) & 0x0F0F0F0Fu) | ((word << 4) & 0xF0F0F0F0u);
      changed |= frontWords[i] ^ next;
      frontWords[i] = next;
    }
  }
  for (uint32_t i = g_tuned ? total : 0; i < total; ++i) {
    // The calibration table defines every level itself: ink i is level 15 - i.
    const uint8_t left = levels[i] >> 4, right = levels[i] & 0x0F;
    const uint8_t next = g_tuned ? static_cast<uint8_t>((15 - left) | ((15 - right) << 4))
                                 : static_cast<uint8_t>(kInkLevel[left] | (kInkLevel[right] << 4));
    changed += front[i] != next;
    front[i] = next;
  }
  g_basePending = false;  // the image replaces any staged grayscale base
  // With the calibration table a clean (not fast) image is drawn from a
  // cleared screen, so its levels are the table's own.
  Draw how = g_tuned ? (fast ? Draw::Tuned : Draw::TunedClean) : (fast ? Draw::Gc16Reinforced : Draw::Gc16All);
  if (g_firstFrameAllPixels) {
    how = g_tuned ? Draw::TunedClean : Draw::Gc16Clean;
    g_resyncPending = false;
  } else if (g_resyncPending) {
    how = Draw::Gc16All;
    g_resyncPending = false;
  } else if (g_tuned && g_builtinInk) {
    // The glass holds a frame of a built-in table (boot splash, book page,
    // sleep image), exactly as recorded. Its ink is deeper than the
    // calibration table's clearing reaches, so this frame, fast or clean, runs
    // one clear cycle and then clears the old ink from its recorded level (a
    // plain redraw from white left a book page's text behind; the calibrated
    // change without the cycle left it darker still).
    how = g_glassMatchesFront ? Draw::TunedCleanFromFront : Draw::TunedClean;
  } else if (fast && changed == 0 && g_glassMatchesFront) {
    return true;  // already on the glass
  }
  drawFront(how);
  return g_glassMatchesFront;
}

PanelDriver& epdiyDriver() {
  static EpdiyDriver instance;
  return instance;
}

#endif  // FREEINK_DRIVER_EPDIY

}  // namespace freeink
