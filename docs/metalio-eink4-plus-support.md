# Metalio E-Ink4-Plus

Select `-DFREEINK_DEVICE_METALIO_EINK4_PLUS=1`, or copy the `metalio_eink4_plus`
environment from [platformio.sample.ini](../platformio.sample.ini).
The board uses an ESP32-S31 with 16 MB flash and 16 MB octal PSRAM, and needs
pioarduino's ESP-IDF 6.1 platform (61.04.00-RC1 or later). Pins follow the
vendor's `config.h` for board rev 1.3/1.4 in
[CloudZao/Metalio-E-INK4-Plus](https://github.com/CloudZao/Metalio-E-INK4-Plus).
The peripherals below were checked on a physical unit with CrossPoint, except
where [Verification](#verification) says otherwise.

## Supported peripherals

| Peripheral | SDK support |
|---|---|
| E0470A14-AF, 1216×684, no on-glass controller | `EpdiyDriver`: full, half and fast B/W refresh, grayscale overlay (anti-aliasing and images) |
| TPS65185 panel PMIC, 0x68 | Rails and VCOM through the EPDiy board glue (`MetalioPlusBoard`) |
| FT6336U touch, 0x38 | Tap, swipe, hold, two-contact gestures (pinch, rotate, two-finger swipe) and the HOME/PREV/NEXT bezel keys |
| TCA9555, 0x20 | Rails, touch reset, volume and power keys, vibration motor, power-off pulse |
| microSD | Native 4-bit SDMMC through SDCardManager |
| BQ27220, 0x55 | Battery percentage, voltage and charge direction via BatteryMonitor |
| CX25601N charger, 0x6B | Charging state and USB-input presence (read only) |
| PCF8563, 0x51 | Rtc |
| SC7A20H, 0x19 | [Imu](metalio-accelerometer.md): XYZ acceleration; accelerometer only, no gyroscope |
| Warm/cool frontlight | FrontlightManager: two 10-bit LEDC channels, full duty range and vendor warm/cool mix |
| Motor on TCA9555 P0.3 | [HapticManager](haptics.md): three software PWM drive levels, pulses and patterns |

Touch, RTC, haptics, IMU, frontlight, the battery gauge and SDMMC enable
automatically. Set `USE_BLOCK_DEVICE_INTERFACE=1` for SdFat's SDMMC
block-device interface and `BOARD_HAS_PSRAM`; the panel buffers live in PSRAM.

USB mass storage (`UsbMassStorage`) is opt-in with `FREEINK_CAP_USB_MSC=1`. The
S31's OTG controller has its own high-speed UTMI PHY, separate from USB
Serial/JTAG, so no PHY handoff is needed: while the drive is up, GPIO36 (the
ANA_SW analog switch) is driven low to route the USB-C port to the OTG PHY, and
high again afterwards, as the vendor does.

Experimental local speaker playback is supported via AudioManager (16 kHz, 16-bit PCM).
Tone, SD WAV, MP3 and AAC-LC audiobook playback and guarded warm-reset recovery have
been verified on Metalio Plus hardware. The experimental headphone path uses the
external module's transmitter mode, not the ESP Bluetooth stack; its UART protocol
and speaker isolation have host coverage. Physical headphone playback has
been verified, but silent reconnect/resume remains a hardware regression target.
Microphone capture, the 4G modem and the camera connector are not supported yet.
The charger is left as the hardware configures it.

## Pins

| Function | Wiring |
|---|---|
| EPD data | D0–D7 = GPIO8–15 (8-bit bus on the LCD peripheral) |
| EPD control | XCL16, XLE17, XOE18, XSTL4, MODE19, SPV35, CKV40, BORDER37 |
| TPS65185 control | Expander P0.0 VCOM_CTRL, P0.1 PWRUP, P0.2 WAKEUP, P0.7 PWR_GOOD (input) |
| Shared I²C | SDA0, SCL1, 400 kHz: expander, touch, TPS65185, gauge, charger, RTC, IMU |
| Touch | 0x38, INT GPIO5, reset on expander P1.2 |
| SDMMC | CLK24, CMD25, D0–D3 = GPIO20–23; 4-bit |
| Keys | BOOT GPIO61 → confirm; expander P1.0 volume up, P1.1 volume down, P1.7 power (all active low) |
| Frontlight | Cool GPIO6, warm GPIO7 |
| Expander outputs | P0.3 motor, P0.4 amplifier, P0.5 screen power, P1.3 power-switch pulse, P1.4 radio rail |

Expander pin names such as P1.2 mean bit 10, not ESP GPIO numbers. The panel
power line on P0.5 is shared with the camera, and touch reset on P1.2 with the
4G modem.

## Startup and power

`BoardConfig::holdPowerRails()`, the EPDiy board glue, InputManager,
HapticManager and Imu call the idempotent `metalioplus::ensureBooted()`. It
enables the I²C bus lock, powers the screen rail (P0.5) and the radio rail
(P1.4), leaves the TPS65185 asleep and gives the FT6336U a clean reset, then
waits the 300 ms the touch controller needs. The radio rail must stay on during panel use:
besides the 4G modem, Bluetooth audio module and amplifier, it supplies the
TPS65185, which stops answering at 0x68 when the rail is low. Audio shutdown
releases I2S/UART and disables the amplifier without dropping this rail.
The confirmed audio mode is cached until reboot or an I2S write failure;
UART initialization is bounded to four attempts and is not repeated between
successful playback sessions. If all four writes receive zero UART bytes, the
EPDiy driver may authorize one guarded recovery (30-second cooldown). It
locks waveform/VCOM work, powers the panel off, enters TPS standby with only
WAKEUP asserted, verifies PWR_GOOD and the ENABLE/PG registers are clear,
then returns to sleep and waits 120 ms. Only then does it cut P1.4 with the
vendor's three-second motor discharge, restore and verify the shared rail,
and retry mode initialization up to four times. Failed
restoration prevents panel power-on until the shared supply is verified.
Physical warm-reset recovery has been verified. The idle modem on it costs about 11 mA.

For experimental headphone output, stop playback before changing modes. The
module receives TX=1 and MODE=2, then an inquiry and a selected 12-hex-digit
address. Connection is accepted only after a success reply; music mode uses
the vendor's BTSCO=0 / PP=1 sequence. The local amplifier stays disabled in
transmitter mode. A reported disconnect or I2S failure stops playback without
falling back to the speaker. Selecting speaker explicitly restores mode 1;
leaving the player closes the transmitter UART and defers mode 1 setup to the
next local playback. The transmitter UART uses a 1024-byte receive buffer.
Bluetooth audio is explicitly enabled independently of page-turner BLE.
Mode 2 is acknowledged and allowed to settle, and firmware version is queried
before inquiry; idle confirmed mode is reused across scans. Silent Mode 2
initialization uses the same guarded shared-rail recovery as Mode 1. Manual
restart tries software Mode 2 reinitialization first; only a fully silent
UART permits guarded recovery. The shared 30-second cooldown applies only
when a rail cut was attempted. The Bluetooth UI displays the remaining cooldown. If GPIO power-good and PMIC PG confirm inactive rails,
retained ENABLE bits are explicitly cleared in standby and re-read before
any cut. UART events are preserved across mode initialization and version
query; a selected saved device can reuse the module-reported automatic link
when its name matches. Remote disconnect and SCO events stop unsafe playback;
the vendor music sequence is reissued on subsequent playback sessions, and
PCM submission/peak diagnostics distinguish decoder output from radio delivery.
Saved-device reconnection refreshes music mode again before starting PCM;
a late SLC (call-control) success also invalidates cached music preparation.
Explicit re-pair keeps the current Mode 2 UART and uses a fresh inquiry; it
refuses to issue a conflicting connection while the old link is still reported.
The UI asks the user to disconnect on the headset and enter pairing mode;
it does not erase undocumented module bond records. Forget removes only the
selected SD record.
The headset-disconnect guide waits for a module-reported loss of link while
keeping Mode 2 initialized. The vendor does not expose a documented independent
music-headset disconnect command: the user disconnects on the headset itself.
Recover Bluetooth tries software Mode 2 first and reconnects the saved peer
when available; it does not change to Mode 1 or erase saved records. Explicit
speaker/off actions alone request Mode 1. A failed off request keeps playback
blocked with the Bluetooth route recoverable.
The control-task UART watchdog sends the documented GVER query every 10 s,
with a 2.5 s reply deadline and one retry after 1 s. Two missed replies
invalidate the locally cached link and pause playback; no rail reset runs
from the watchdog. A valid reply proves only module responsiveness, not
A2DP delivery or headset connectivity. Explicit reconnect reinitializes the
module. The module does not document an end-to-end music acknowledgement. The version can
be unreported even after a confirmed mode acknowledgement. Scan has a bounded 30-second response window,
connect 20 seconds. Diagnostic UART lines are escaped and bounded, and scan
logs summarize bytes, parsed lines and discarded responses. Discovery uses
vendor-style raw UART reception and newline framing, accepts all valid
12-hex-digit device addresses without filtering device types or names, and
lists up to 64 unique devices. Name control characters are handled only
when producing a display label; embedded NULs terminate the name, not the
response. The local line buffer remains bounded at 512 bytes. The audiobook UI saves the five most recently connected device addresses
and labels on the SD card. Selecting a saved device initializes Mode 2 if
needed and attempts direct connection; no scan or automatic reconnect is
required. The external module owns actual Bluetooth bond information.
Audiobook PCM uses the normal 0–100 squared volume curve with fixed +6 dB
gain and a shared-channel block peak limiter, on both output routes. WAV and
tone playback retain their original gain. The parent firmware saves the last
selected audio output and offers speaker, automatic reconnect, or ask-on-last-
Bluetooth startup modes (ask is the default). The last book restores paused,
never automatically playing, and volume is adjusted live through the existing
control-center slider row; the watchdog and progress saves continue under
that sheet. The dedicated player
uses a bounded metadata parser for ordinary ID3 and MP4 tags, and caches
up to 400x400 dithered cover pixels in PSRAM (20 KiB maximum). Image conversion
is performed before playback via the existing JPEG/PNG converters; temporary
SD files are removed. The player offers tap/drag seeking, chapter selection,
transport controls; speed and sleep timer remain future work.

To sleep, finish display and storage work, call `display.deepSleep()`, then
`metalioplus::powerOff()`. `deepSleep()` redraws the sleep image with GC16 on
every pixel unless it was already drawn that way (a Full or Half frame, or a
16-level image drawn with `fast` false and no calibration table). As in the
vendor firmware, `powerOff()` toggles the power-switch line until the switch chip cuts power, with USB connected too; a
power-key press then cold-boots the board, so after a successful cut every wake
is a power-on reset. Plugging USB in does not turn it back on.

If `powerOff()` returns, the switch did not respond. The fallback is a deep
sleep woken by the expander's INT line (GPIO2, shared with the SC7A20H INT1):
`metalioplus::prepareKeyWake()` waits for the power key to be released, reads
the input port to release INT and reports whether INT idles high; then arm
`PowerManager::armWakeOnPins(1ULL << EXPANDER_INT_GPIO, true)` (which keeps the
pull-up powered) and call `PowerManager::deepSleep()`. If INT is held low, stay
awake with `metalioplus::waitForPowerKeyThenRestart()`. Any expander input can
pull INT, so early after a deep-sleep wake, check `metalioplus::powerKeyHeld()`
and sleep again if it is not the power key (CrossPoint does this at the top of
`setup()`).

Light sleep is not usable yet: on the ESP-IDF 6.1 snapshot in pioarduino
61.04.00-RC1 the panel's PSRAM frame buffers come back corrupted. The vendor
firmware backports S31 fixes for this (PSRAM clock handoff to XTAL before
sleep, MPLL recalibration on wake). Measured with the gauge: awake idle about
59 mA at 80 MHz with the light off; light sleep about 19 mA, measured on a
test build in which that corruption occurred, so not an available mode.

## Display

The panel has no controller. EPDiy (the `libs/display/epdiy` submodule,
LGPL-3.0; see its `FREEINK.md`) clocks a 4-bit-per-pixel frame out
of the S31 LCD peripheral, and `EpdiyDriver` expands FreeInk's 1-bit frames
into it. The driver uses the bus itself (`usesExternalBus()`), so `EpdBus` is
never brought up.

Fetch the submodule before building: `git submodule update --init
libs/display/epdiy`.

| Mode | Waveform |
|---|---|
| Full | GC16 on every pixel, unchanged ones included; the table drives a pixel that stays white or black through the other color and back, so no separate clear runs |
| Half | Same as Full |
| Fast | DU on changed pixels; a change over a quarter of the screen runs GC16 on the changed pixels, because DU leaves a ghost |
| Grayscale overlay | Two extra grey levels (EPDiy levels 3 and 5) written into the front buffer, drawn with GC16 on the changed pixels |
| 16-level image | `displayGray16Image()`: GC16 on every pixel, or on the changed pixels when `fast` |

`begin()` does not touch the glass. The first frame after it drives every pixel
whatever the consumer requests: a differential first frame never drives pixels
that stay white, which left a ghost of the sleep image. A Fast
frame that changes nothing is skipped without powering the panel. The TPS65185
rails are dropped after every frame. Consumers should request Half when leaving
grey content (a book page): a changed-pixels update left a ghost of the book in
Home's grey areas.

Grayscale reports `OverlayMasks` with strip uploads. The base must be displayed
first; the planes are then applied to the front buffer the base left behind,
since the facade's framebuffer holds the last plane by then. The panel's GC16
greys are not linear. A flatbed scan of a 16-level ramp put level 3 at about
22% of the way from black to the paper, level 5 at 40%, level 7 at 62% and level
10 at 86%. With levels 5 and 10 the light grey nearly matched the paper and text
looked aliased. Levels 3 and 5 give slightly bold anti-aliasing; 4 and 7 would
split the range evenly, but the difference needs a magnifier to see. VCOM at
1200 and 1700 mV gave the same ramp within a few percent.

`supportsGray16Image()` is true. `displayGray16Image()` takes a 4-bpp image
(0 = white .. 15 = darkest in even steps, left pixel in the high nibble) and
maps each level to a waveform level through a table interpolated from the ramp
scan above (`kInkLevel` in `EpdiyDriver.cpp`). A fast turn to the image already
on the glass draws nothing. 16-level images have not been checked on a physical
unit.

### Calibrating the 16 levels

`setGray16Levels()` replaces the table 16-level images are drawn with by one
built from three numbers per level (level 0 = white .. 15 = darkest):

| Number | Meaning |
|---|---|
| first | frames pushed toward black, starting from white |
| second | frames pushed back toward white after those |
| third | frames pushed toward white to clear a pixel at this level |

Level 0 (white) holds the top-up for unchanged pixels instead: its first number
is the black frames a pixel that stays black gets on every update, its second
the white frames one that stays white gets, and its third the timing: 0 draws
new ink only after old ink has cleared, nonzero draws a pixel that was white
while the others clear, the two ending together. Freshly driven white is brighter
than white left alone, so without a top-up the areas a screen change clears
stand out against the rest. With the table in use a changed pixel is cleared
to white and then driven to its level and unchanged grays are not driven, so each level's
appearance depends on its own numbers alone. With nonzero timing, a gray turning
black (level 15) is the exception: it is driven black directly, ending with the
clearing like a pixel that was white, so it skips the clear and the redraw. On the
Metalio E-Ink4-Plus, black reached this way from either edge level measured within
a point of black drawn from white. A clean (not fast) image is drawn
from white after one black/white clear cycle. The first image after an every-pixel frame of
the built-in table (a Full or Half B/W frame, such as a boot splash, a book page or the
sleep image) is drawn from that frame as recorded instead, because its ink is driven
deeper than the table's clearing alone reaches: a fast image as an ordinary calibrated
change from it, a clean image as one clear cycle after which a pixel with ink to show is
drawn from white and a pixel turning white is cleared from its recorded level (drawing the
whole change from the record after the clear left pixels whose level matched the old frame
undrawn, which burned a book page's text into a dithered cover). Measured on the
Metalio E-Ink4-Plus against a ghost-free photo of the same screen, a redraw from white
after the clear cycle left a splash's large black areas about 2.5% lighter than its white
ones and a book page's text faintly darker; the calibrated change cut the splash ghost to
about 1%, and the clear cycle followed by the change left no visible text. If the last
frame failed, the glass may not match the record and the image is drawn from white after
the clear cycle. A table longer than 64 frames is refused.
`getGray16Levels()` returns the numbers in use, or, before any are set, the
ones read out of the balanced GC table: its pushes from white to each level and
the white pushes of its transition back to white (that table also pushes toward
black before clearing, which this one does not). `setGray16Levels(nullptr)` returns to the built-in table. The
tuned table does not return each pixel's net drive, so it is a calibration aid
until its numbers have been checked on the glass.

Three things the S31 needs:

- **CPU at 320 MHz while drawing.** Arduino boots the S31 at 240 MHz, where the
  two EPDiy line producers cannot keep the LCD stream fed. Consumers raise the
  clock before drawing (CrossPoint does it in its power manager).
- **The pixel-pair lookup.** The driver passes `EPD_LUT_64K`, which selects an
  S31 lookup in `output_common/lut.c`. EPDiy's 1K lookup needs about 37 µs per
  row here, more than the 34 µs each producer has.
- **Internal RAM.** The line queues are 104 rows per producer instead of the
  vendor's 128 (the 192-row prefill needs 96 each); the ~14.6 KB saved pays for
  the ESP-IDF sleep code (~11 KB of IRAM) the power-off fallback links in.

The bootloader must be built by the same ESP-IDF as the application. With a
mismatched bootloader core 0 runs about 170 times slower and the panel stream
fails.

## Touch and keys

The FT6336U sends the same 0x02 point frame as the CST816S, so it runs that
driver's poll path in polling mode (register 0xA4 = 0, as the vendor). The
digitizer is portrait (684×1216 raw) and maps onto the landscape panel as
`x = rawY`, `y = 683 - rawX`. The second contact (registers 0x09–0x0C, ID in
YH[7:4]) feeds the shared multi-touch tracker, so `supportsMultiTouch()` is
true and its pinch, rotate and two-finger swipe classifiers run on this board
(pinch was checked on the device).

Periodic reads recover from missed interrupts and failed first reads.
`touchContactPending()` also reports the initial IRQ and held contacts so idle
loops can keep sampling promptly. The first valid sample accepts a screen
contact, including taps reported in only one sample. The vendor firmware
uses a separate touch task; synchronous consumers can still miss taps during
long main-loop stalls, even when rendering runs on another task.

The bezel keys below the glass report at raw y ≈ 1600:

- HOME (x ≈ 100) emits `wasHomeKeyPressed()`, `wasHomeKeyTapped()` and
  `wasHomeKeyLongPressed()`.
- PREV (x ≈ 200) emits `BTN_UP`; NEXT (x ≈ 300) emits `BTN_DOWN`.
- The volume keys also emit `BTN_UP`/`BTN_DOWN`; the power key is `BTN_POWER`.

## Battery and charger

The BQ27220 gauge reports percentage, voltage and charge direction. The
CX25601N charger is only read. CHG_STAT in register 0x1E bits [4:3] gives the
charging state (01 constant current, 10 constant voltage, 11 top-off). Its
VBUS_STAT field (0x1E bits [2:0]) reads 0 with USB connected, because the vendor
setup turns off D+/D- detection, so USB presence comes from register 0x1F
bit 7, which is set exactly while the cable is out. No charger datasheet is
public: the CHG_STAT and VBUS_STAT layout comes from the vendor's driver, and
the 0x1F bit was found by logging the registers across an unplug.

## Frontlight

Two LEDC channels drive the warm and cool strings at the vendor's 20 kHz,
10-bit PWM settings, over the full duty range. The percent slider follows the SDK's perceptual
curve. At neutral warmth, 0% turns both strings off, 1% requests one PWM count
per string, and 100% requests all 1023 counts per string. Moving toward warm
or cool fades the opposite string. Minimum visible output and sustained
full-brightness operation need hardware verification.
`FREEINK_FRONTLIGHT_LS` is not supported here
yet: the S31's LEDC has no RC_FAST source, and light sleep is not usable.

## Wi-Fi

At the radio's default transmit power the access point dropped the board for
missing acknowledgements (802.11 reason 34) seconds after it joined, although
it received the AP at about −40 dBm, and NTP replies went missing. The profile
caps transmit power at 15 dBm (`wifiMaxTxPower = 60`). CrossPoint also turns
modem sleep off from station start and limits the station to 802.11b/g/n;
consumers should do the same until the S31's ESP-IDF Wi-Fi driver is final.

## Verification

Checked on a physical unit with CrossPoint: panel quality and grey levels,
grayscale anti-aliasing and images, ghost-free wake, all touch corners,
two-finger pinch, bezel, volume, confirm and power keys, SD access, battery
percentage, charging state and USB presence across unplug and replug, RTC and
NTP, frontlight steps and colour (and restore after wake), vibration,
power-off and wake on battery and on USB (no boot screen on wake), auto-sleep,
a ghost-free Home after leaving a book, and Wi-Fi file transfer.

Not yet checked: the power-off fallback (`prepareKeyWake()`, the INT wake and
the `powerKeyHeld()` re-sleep), which runs only if the switch fails to cut
power; GPIO2's idle level with the accelerometer present; current while powered
off; accelerometer readings and axis orientation (CrossPoint does not use an
accelerometer without a gyroscope); the rotate and two-finger swipe gestures.
FreeInk's existing host suites pass with these changes; no host tests exist yet
for this board.

## Touch capture during UI stalls

After `begin()`, Metalio consumers can call `beginBufferedTouch()` and keep
calling `update()` and the existing gesture queries on their main thread.
The SDK task polls the controller every 10 ms through the shared I2C lock;
only the main thread decodes gestures. Capture timestamps, rather than replay
time, determine tap/hold/swipe duration. Downstream gesture timers (such as
HOME double-tap classification) must use `touchFrameTime()` rather than
`millis()`. Idle reports do not count as pending touch activity. This mode is
mutually exclusive with
`beginAsync()`, whose task owns the whole input state and exposes gesture queues.

The bounded queue holds 256 reports in PSRAM (5,120 bytes), covering at least
2.56 seconds at the nominal sample rate. The queue control structure, task
bookkeeping and 4,096-byte task stack stay in internal RAM. Only enabled
Metalio consumers allocate them. Failure returns `false` and leaves synchronous
polling available; unavailable PSRAM does not consume internal RAM as a fallback.
Overflow cancels
pending input and waits for release rather than delivering a partial gesture.

Call `discardBufferedTouch()` when changing screen ownership: queued input and
in-flight old reports are discarded, and a held contact must release before
it can act on the new screen. Regular `suppressTouchContact()` still suppresses
only the current gesture. Stop with `endBufferedTouch()` before changing the
active board or reinitializing its bus. `prepareForDeepSleep()` and destruction
also stop the sampler, allowing its last I2C transfer to finish before cleanup.

Validate short taps during a full refresh, long presses, swipes, two-contact
gestures where supported, HOME/page keys and screen transitions on hardware.
Check all four orientations, free internal heap/largest block, and task stack
headroom during repeated refreshes. Hardware bus/scheduler delays can still
miss a contact that begins and ends between successful reads.
