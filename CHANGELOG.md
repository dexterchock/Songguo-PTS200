# Changelog

## v5.4.0

### Safety & Hardware Protection
* **Immediate Heater Cutoff (`ledc_stop`):** Replaced `ledcWrite(0)` with `ledc_stop(LEDC_LOW_SPEED_MODE, CONTROL_CHANNEL, HEATER_IDLE_LEVEL)` so the MOSFET turns off immediately instead of waiting up to `4.4 ms` for the next 200 Hz timer overflow, ensuring a full `5 ms` OpAmp settle window.
* **Shorted Sensor & Two Tier Thermal Runaway Protection:** Detects dead zero ADC readings below `8.0 mV` (`SHORT`) and adds a two tier thermal runaway latch (`12 s` cold below `120`°C, `30 s` hot for heavy copper loads) plus a hard `480`°C overtemp cutoff (`OVERTEMP`) inside `Thermostat()`.
* **Non Blocking LEDC Buzzer & OLED I2C Guard:** Moved the piezo buzzer onto a separate LEDC timer (`Channel 0`, `Timer 0`, `4 kHz`) so it never disturbs heater PWM (`Channel 2`, `Timer 1`, `200 Hz`), added a `0x3C` ACK probe and frame timing check in `flushOled()`, and added a `150 ms` cadence fail safe cutoff in `loop()`.
* **Overvoltage Power Cap & Safe `getVIN()` Clamp:** Clamps `getVIN()` in `uint32_t` before narrowing to `uint16_t` and drops duty cap to `POWER_LIMIT_20_2` (`120`) if measured `Vin` exceeds `17 V` while configured for `15 V` or lower.
* **Hardened `Update FW` USB MSC Flow:** Unsubscribes `loopTask` from TWDT while flashing, checks `MSC_Update.begin()`, blocks button exit during active writes, and exits via clean `ESP.restart()` instead of unsynchronized teardown.

### Control, IMU & Power Improvements
* **Direct Duty PI Controller & Calibrated ADC:** Dropped `PID_v1` and `ESP32AnalogRead` in favor of a fixed `50 ms` direct duty clamped PI loop (with decoupled fast control and calm display smoothing) and one time `esp_adc_cal_characterize()` calibration (`6.25x` faster tip reads, `2.1x` faster `Vin` reads).
* **Unified 50 Hz LIS2DH12 & Bench Calibrated Level HUD:** Reads the IMU once per cycle at `50 Hz`, locks the Spirit Level HUD to the measured tip down PCB shaft axis (`-X`) with normalized `atan2` roll/pitch math (consistent for both `hand_side` settings), shows `NO IMU` when missing, and replaces the variance buffer with an LPF delta detector using a wrap safe active pulse plus `500 ms` post beep blanking window so Sleep never self wakes during or after tones.
* **Glitch Free PD & Class B QC3.0 Negotiation:** Pre loads `PD_CFG` output latches before enabling output mode, switches CH224K to `5 V` when `QC3.0` is enabled, and calls `QC.begin(true)` so `20 V` QC3.0 requests work.
* **Calibrated 5 V Open Circuit Threshold:** Raised the 5 V open circuit cutoff from `280` to `340` (measured open circuit `369` on `5 V` USB) so `260 + 50`°C Boost no longer triggers false `ERROR`.

### Architecture, UI & EEPROM
* **Single `IronMode` State Machine & Pure Sensor Loop:** Replaced conflicting mode booleans with `IronMode` (`Lock`, `Off`, `Sleep`, `Active`, `Boost`, `Calibrate`, `Fault`), capped `Sleep` target temperature to `min(SetTemp, SleepTemp)` with `OLED_SLEEP_CONTRAST = 20` so low target temperatures never heat up on sleep, kept `SENSORCheck()` free of modal popups (`tipChangePending` handled in `loop()`), preserved `Sleep`/`Off` across `Setup`, and ensured the first tap on a dark OLED only wakes the screen.
* **Non Blocking Double Click & Dirty Checked Modals:** Non blocking buzzer eliminates swallowed fast double clicks, modal screens sleep `10 ms` and redraw only on changes, `setRotary(..., wrap)` stops timer wrap bugs while preserving physical `+`/`-` barrel direction, and early OLED init displays fatal boot/EEPROM errors on screen.
* **CRC32 `struct Config` with `v500` Auto Migration:** Migrates existing `v500` EEPROM settings and tip calibrations seamlessly into a CRC32 protected `Config` struct (`VERSION_NUM = 540`) with `memcmp` dirty checking and staged commits.
* **Safer Calibration Flow:** Regulates `ControlRaw` directly to `{200, 280, 360}`, waits for settled reading before confirming, supports hold to cancel, clamps chip temperature, and commits EEPROM only on `Yes`.

## v5.3.0

### Safety & Hardware Protection
* **Unblocked Heater Control During Level Exit:** Center button press to exit the 90° Spirit Level HUD returns to `loop()` immediately instead of blocking ADC temperature sampling and MOSFET regulation.
* **Auto Off Enforced in Level Mode:** Enforces the `time2off` cutoff when left idle in Spirit Level mode while continuing to skip `time2sleep` during active heat set alignment.
* **Clean Reboot on `Reset Config` and `QC3.0` Toggle:** Restoring factory defaults or toggling `QC3.0` now commits to EEPROM and reboots via `ESP.restart()` so USB PD voltage negotiation, power duty limits, and screen orientation match hardware state.
* **Calibration Return Screen Wakeup:** Exiting `Calibration` from `Off` mode keeps the OLED awake inside `Tip` setup and resets timers cleanly.
* **Fixed Zero Sensitivity Motion Lockout:** Setting `Sensitivity` to `0` (`Deactivated`) disables accelerometer wake checks cleanly instead of letting sensor baseline noise block sleep and auto off timers.
* **Safe PWM Clamp Guard for N MOSFET Builds:** Clamps output duty limits per MOSFET polarity in `Thermostat()`.

### Display, USB MSC & State Transitions
* **Safe USB MSC Event Handling:** Registers `MSC_Update.onEvent()` once, stores only volatile status codes in the ESP IDF event task, and renders `Update FW` screen updates safely from `loopTask`.
* **Smaller Binary via ASCII Unifont:** Switched OLED small text from `u8g2_font_unifont_t_chinese3` to `u8g2_font_unifont_tr` for English firmware builds while keeping identical ASCII glyphs.
* **Smoothed Level Reticle with Lock Hysteresis:** Added light EMA filtering (`alpha = 0.35`) and vertical lock hysteresis (`420` lock / `520` unlock) to remove 30 Hz boundary flicker.
* **Lock Screen Burn In Protection & Wake Refresh:** Powers off the OLED after `time2off` minutes idle in `Lock` mode (waking on any button), prevents blind temperature changes while the OLED is powered off, and refreshes timers in `wakeDisplay()`.
* **Consistent Sleep, Wake & Boost Transitions:** Short clicking in `Sleep` mode wakes cleanly instead of toggling `Boost` with a double beep, and entering `Off` or `Sleep` clears conflicting active states.
* **Fixed Tip Unplugged Setpoint Display:** Shows configured `SetTemp` instead of `Set: 0` when no tip is installed while unlocked.

### Sensing, Inputs & Release Automation
* **Clean Tip Re Insertion & Calibration Guard:** Handles tip re insertion prior to `SMOOTHIE` ADC filtering so initial readings are not blended with `1000.0`, unifies the `openCircuitThreshold` comparison, and guards `ChangeTipScreen()` during active calibration.
* **Early USB CDC Serial Startup:** Initializes `Serial` before `init_EEPROM()` so early boot error paths cannot stall USB CDC.
* **Deterministic Input & Menu Cleanup:** Converted button hold auto repeat to `millis()` timing (`400 ms` delay, `80 ms` interval), preserved existing characters and cursor column alignment in tip naming, dynamically centered tip temperature text in `MainScreen()`, and replaced byte shifted menu sizes with `ARRAY_COUNT()`.
* **Automated Tag Version Check & Dynamic Release Notes:** Verifies `config.h` matches the pushed release tag and extracts release notes directly from `CHANGELOG.md`.

## v5.2.0

* **Staged 500 ms Setup Cue:** Holding the center button sounds a single `beep()` and displays `Release: Setup` once `500 ms` is reached so users do not overshoot Setup into Spirit Level mode.
* **Live Hold Progress Bar:** Shows a `Hold: 90 Level` bar from `500 ms` to `2500 ms` while keeping sensing and heater control active until `2500 ms` double beeps into Level HUD.
* **Clean Audio Distinction:** Removed duplicate Setup entry beep (`1` beep for Setup at `500 ms`, `2` beeps for Spirit Level at `2500 ms`).

## v5.1.0

* **Screen & I2C Optimizations:** Cached `MainScreen()` telemetry to skip redundant OLED I2C transfers, capped Level HUD at ~30 Hz, set explicit `u8g2.setBusClock(400000)`, rate limited chip temperature reads to `250 ms` with `accelPresent` guarding, and added `Wire.setTimeOut(50)` recovery.
* **Lower Handle Power & Hardware Watchdog:** Lowered CPU clock to `80 MHz`, overlapped IMU/Vin work inside the `5 ms` OpAmp settle window on a `50 ms` cadence, dimmed OLED contrast in sleep, extended screen power save timing to manual `Off` mode, and enabled a `5s` `esp_task_wdt` watchdog.
* **Level Entry Non Blocking & Clean Dependencies:** Removed blocking release wait after `2500 ms` Spirit Level activation, removed unused `Button2`, and pinned `espressif32@~6.3.2`.

## v5.0.0

* **EEPROM Flash Wear & Auto Repair (`Eddddddddy` #19):** Removed EEPROM writes on temperature clicks and added boot validation/repair on stored configs (`VERSION_NUM = 500`).
* **Unified Power Limiting & USB PD Stability:** Added `getPowerLimit()`, `200 Hz` PWM, `15V` (`POWER_LIMIT_15 = 225`) bang bang heater control, and `ESP.restart()` on voltage switch.
* **Sensing & Sleep Fixes (`Eddddddddy` #8, #30):** Unified `5 ms` settle window, continuous `fmap` interpolation, `500`°C display fault cutoff, adaptive open circuit threshold, Off mode motion immunity, and `300 ms` post beep IMU blanking.
* **90° Vertical Spirit Level HUD & USB MSC Fix:** Added the live LIS2DH12 heat set alignment reticle and fixed `FirmwareMSC` tight loop registration.
