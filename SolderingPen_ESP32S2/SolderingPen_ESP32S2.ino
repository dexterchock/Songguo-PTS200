#include "config.h"

#include <Arduino.h>
#include <Wire.h>
#include <EEPROM.h>
#include <math.h>
#include <esp_task_wdt.h>
#include <driver/ledc.h>
#include <driver/adc.h>
#include <esp_adc_cal.h>

#include <QC3Control.h>
#include <U8g2lib.h>
#include "SparkFun_LIS2DH12.h"

#include "FirmwareMSC.h"
#include "USB.h"
#include "Languages.h"
#include "PTS200_16.h"
#include "UtilsEEPROM.h"

#define ARRAY_COUNT(x) (sizeof(x) / sizeof((x)[0]))

// ---------------------------------------------------------------------------
// Hardware Objects
// ---------------------------------------------------------------------------
QC3Control QC(14, 13);
U8G2_SH1107_64X128_F_HW_I2C u8g2(U8G2_R1, 7);
SPARKFUN_LIS2DH12 accel;
FirmwareMSC MSC_Update;
static esp_adc_cal_characteristics_t adcChars;

// ---------------------------------------------------------------------------
// State Machine & Faults
// ---------------------------------------------------------------------------
enum class IronMode : uint8_t { Lock, Off, Sleep, Active, Boost, Calibrate, Fault };
enum class FaultCode : uint8_t { None, OverTemp, SensorShort, Runaway };

enum MscDisplayState : uint8_t {
  MSC_UI_READY = 0,
  MSC_UI_START,
  MSC_UI_WRITING,
  MSC_UI_END,
  MSC_UI_ERROR,
  MSC_UI_POWER
};

static IronMode ironMode = IronMode::Lock;
static FaultCode faultCode = FaultCode::None;
static bool levelHud = false;
static bool TipIsPresent = true;
static bool isWorky = false;
static bool beepIfWorky = false;
static bool tipChangePending = false;
static bool oledPowerSaved = false;
static bool oledError = false;
static bool forceScreenRedraw = true;
static bool wdtEnabled = false;
static bool ledcReady = false;
static bool accelPresent = false;
static bool mscEventRegistered = false;
static volatile uint8_t mscDisplayState = MSC_UI_READY;

// ---------------------------------------------------------------------------
// Temperature, Power & Control Variables
// ---------------------------------------------------------------------------
static uint16_t SetTemp = TEMP_DEFAULT;
static uint16_t ShowTemp = 0;
static uint16_t Vin = 5000;
static float ControlRaw = 25.0f;
static float DisplayRaw = 25.0f;
static float ControlTemp = 25.0f;
static float DisplayTemp = 25.0f;
static float calTargetRaw = 200.0f;
static float piIntegral = 0.0f;
static float lastDuty = 0.0f;
static float chipTempFilt = TEMPCHP;

static uint8_t openCount = 0;
static uint8_t reinsertCount = 0;
static uint8_t shortCount = 0;
static uint8_t vinCounter = 0;
static uint32_t tipRemovedMs = 0;

// Two-tier thermal runaway tracking
static bool runawayActive = false;
static bool runawayHotTier = false;
static uint32_t runawayStartMs = 0;
static float runawayStartMeas = 0.0f;

// ---------------------------------------------------------------------------
// Unified IMU & LPF Motion Detector State (Phase 0 Bench Calibrated)
// ---------------------------------------------------------------------------
static int16_t imuAx = 0, imuAy = 0, imuAz = 0;
static bool imuValid = false;
static float imuLpfX = 0, imuLpfY = 0, imuLpfZ = 0;
static bool imuLpfInit = false;
static uint8_t motionHitCount = 0;
static bool accelBlanking = false;
static uint32_t accelBlankStartMs = 0;
static bool handleMoved = false;

static float levelRollFilt = 0.0f;
static float levelPitchFilt = 0.0f;
static bool levelFiltInit = false;
static bool levelLocked = false;

// ---------------------------------------------------------------------------
// Non-Blocking LEDC Buzzer State (Channel 0 / Timer 0)
// ---------------------------------------------------------------------------
static uint8_t beepRemaining = 0;
static bool buzzerOn = false;
static uint32_t buzzerStateMs = 0;

// ---------------------------------------------------------------------------
// Timers
// ---------------------------------------------------------------------------
static uint32_t sleepMillis = 0;
static uint32_t offMillis = 0;
static uint32_t lockMillis = 0;
static uint32_t boostMillis = 0;
static uint32_t lastSensorMs = 0;
static uint32_t lastChipTempMs = 0;
static uint32_t lastLevelMs = 0;

// ---------------------------------------------------------------------------
// Rotary / Button Input State (Physical '+' / '-' Barrel Mapping Preserved)
// ---------------------------------------------------------------------------
static uint8_t a0 = 1, b0 = 1, c0 = 1;
static int count = 0, countMin = 0, countMax = 0, countStep = 1;
static bool rotaryWrap = false;
static bool btnNWaitRelease = false;
static bool btnPWaitRelease = false;
static uint32_t btnNPressMs = 0, btnNLastStepMs = 0;
static uint32_t btnPPressMs = 0, btnPLastStepMs = 0;
static constexpr uint32_t BUTTON_REPEAT_DELAY_MS = 400;
static constexpr uint32_t BUTTON_REPEAT_RATE_MS = 80;

// ---------------------------------------------------------------------------
// Forward Declarations
// ---------------------------------------------------------------------------
static void MainScreen();
static void LevelScreen();
static void SetupScreen();
static void TipScreen();
static void TempScreen();
static void TimerScreen();
static void InfoScreen();
static void ChangeTipScreen();
static void CalibrationScreen();
static void InputNameScreen();
static void DeleteTipScreen();
static void AddTipScreen();
static void SENSORCheck();
static void Thermostat();
static uint8_t MenuScreen(const char *const items[], uint8_t itemCount, uint8_t selected);
static void MessageScreen(const char *const items[], uint8_t itemCount);
static uint16_t InputScreen(const char *const items[]);

// ---------------------------------------------------------------------------
// Utility & Hardware Safety Helpers
// ---------------------------------------------------------------------------
static inline float fmap(float x, float inMin, float inMax, float outMin, float outMax) {
  return (x - inMin) * (outMax - outMin) / (inMax - inMin) + outMin;
}

static inline bool isHeatingMode(IronMode m) {
  return m == IronMode::Active || m == IronMode::Boost || m == IronMode::Sleep || m == IronMode::Calibrate;
}

static inline void feedWatchdog() {
  if (wdtEnabled) esp_task_wdt_reset();
}

// Immediate hardware heater cutoff (avoids ESP32-S2 200 Hz next-cycle LEDC latch)
static void heaterOffNow() {
  lastDuty = 0.0f;
  if (ledcReady) {
    ledc_stop(LEDC_LOW_SPEED_MODE, static_cast<ledc_channel_t>(CONTROL_CHANNEL), HEATER_IDLE_LEVEL);
  } else {
    digitalWrite(CONTROL_PIN, HEATER_OFF);
  }
}

static void queueBeep(uint8_t n = 1) {
  if (!cfg.beepEnable || n == 0) return;
  uint32_t total = static_cast<uint32_t>(beepRemaining) + n;
  beepRemaining = (total > 5) ? 5 : static_cast<uint8_t>(total);
  accelBlanking = true;
  accelBlankStartMs = millis();
  imuLpfInit = false;
  motionHitCount = 0;
}

static void updateBuzzer() {
  uint32_t now = millis();
  if (buzzerOn) {
    if ((uint32_t)(now - buzzerStateMs) >= 64) {
      ledcWrite(BUZZER_CHANNEL, 0);
      buzzerOn = false;
      buzzerStateMs = now;
      if (beepRemaining == 0) {
        accelBlanking = true;
        accelBlankStartMs = now;
        imuLpfInit = false;
        motionHitCount = 0;
      }
    }
  } else if (beepRemaining > 0) {
    if (buzzerStateMs == 0 || (uint32_t)(now - buzzerStateMs) >= 70) {
      beepRemaining--;
      ledcWrite(BUZZER_CHANNEL, 128);
      buzzerOn = true;
      buzzerStateMs = now;
    }
  }
}

static bool oledProbeOk() {
  Wire.beginTransmission(OLED_I2C_ADDR);
  return Wire.endTransmission() == 0;
}

// Pre-flush ACK probe + timed sendBuffer() prevents blind heater-ON during I2C stalls
static bool flushOled() {
  if (!oledProbeOk()) {
    heaterOffNow();
    oledError = true;
    return false;
  }
  uint32_t t0 = millis();
  u8g2.sendBuffer();
  uint32_t dt = millis() - t0;
  oledError = false;
  if (dt > 120) {
    heaterOffNow();
  }
  return true;
}

static void wakeDisplay() {
  if (oledPowerSaved) {
    u8g2.setPowerSave(0);
    oledPowerSaved = false;
  }
  uint32_t now = millis();
  offMillis = now;
  lockMillis = now;
  u8g2.setContrast(255);
  forceScreenRedraw = true;
}

static void sleepDisplay() {
  heaterOffNow();
  if (!oledPowerSaved) {
    u8g2.setPowerSave(1);
    oledPowerSaved = true;
  }
}

static uint16_t activeSetpoint() {
  switch (ironMode) {
    case IronMode::Sleep:
      return (SetTemp < cfg.sleepTemp) ? SetTemp : cfg.sleepTemp;
    case IronMode::Boost: {
      uint32_t b = static_cast<uint32_t>(SetTemp) + cfg.boostTemp;
      return (b > TEMP_MAX) ? TEMP_MAX : static_cast<uint16_t>(b);
    }
    case IronMode::Active:
      return SetTemp;
    default:
      return 0;
  }
}

static void setMode(IronMode next) {
  IronMode prev = ironMode;
  uint32_t now = millis();
  uint16_t prevSp = activeSetpoint();

  ironMode = next;
  forceScreenRedraw = true;

  if (!isHeatingMode(next)) {
    heaterOffNow();
    piIntegral = 0.0f;
    runawayActive = false;
    isWorky = false;
    beepIfWorky = false;
  } else {
    uint16_t newSp = activeSetpoint();
    if (next == IronMode::Sleep) {
      beepIfWorky = false;
    } else if (next != prev && next != IronMode::Calibrate && newSp > prevSp + 5) {
      beepIfWorky = true;
    }
  }

  switch (next) {
    case IronMode::Lock:
      lockMillis = now;
      levelHud = false;
      break;
    case IronMode::Off:
      offMillis = now;
      levelHud = false;
      break;
    case IronMode::Sleep:
      u8g2.setContrast(OLED_SLEEP_CONTRAST);
      break;
    case IronMode::Active:
      sleepMillis = now;
      if (prev == IronMode::Sleep || prev == IronMode::Off || prev == IronMode::Lock) {
        wakeDisplay();
      }
      break;
    case IronMode::Boost:
      boostMillis = now;
      sleepMillis = now;
      break;
    case IronMode::Calibrate:
      levelHud = false;
      piIntegral = 0.0f;
      runawayActive = false;
      sleepMillis = now;
      wakeDisplay();
      break;
    case IronMode::Fault:
      levelHud = false;
      wakeDisplay();
      break;
  }
}

static void triggerFault(FaultCode code) {
  heaterOffNow();
  if (ironMode == IronMode::Fault && faultCode == code) return;
  faultCode = code;
  setMode(IronMode::Fault);
  queueBeep(3);
  Serial.printf("FAULT latched: %u (ControlTemp=%.1f adcLow=%u Vin=%u)\n",
                static_cast<unsigned>(code), ControlTemp, shortCount, Vin);
}

static const char *statusLabel() {
  if (ironMode == IronMode::Fault) {
    switch (faultCode) {
      case FaultCode::OverTemp:    return TXT_OVERTEMP;
      case FaultCode::SensorShort: return TXT_SHORT;
      case FaultCode::Runaway:     return TXT_RUNAWAY;
      default:                     return TXT_FAULT;
    }
  }
  if (!TipIsPresent || ShowTemp > 500) return TXT_ERROR;
  if (ironMode == IronMode::Off || ironMode == IronMode::Lock) return TXT_OFF;
  if (ironMode == IronMode::Sleep) return TXT_SLEEP;
  if (ironMode == IronMode::Boost) return TXT_BOOST;
  if (isWorky) return TXT_WORKY;
  if (ControlTemp < static_cast<float>(activeSetpoint()) && lastDuty >= 15.0f) return TXT_ON;
  return TXT_HOLD;
}

static void resetButtonRepeat() {
  uint32_t now = millis();
  btnNPressMs = now;
  btnNLastStepMs = now;
  btnPPressMs = now;
  btnPLastStepMs = now;
}

static void setRotary(int rmin, int rmax, int rstep, int rvalue, bool wrap = false) {
  countMin = rmin;
  countMax = rmax;
  countStep = rstep;
  count = constrain(rvalue, rmin, rmax);
  rotaryWrap = wrap;
}

static void Button_loop() {
  uint32_t now = millis();

  // Physical '-' button (Pin 2): preserves v5.x barrel behavior (+ countStep)
  bool nLow = (digitalRead(BUTTON_N_PIN) == LOW);
  if (btnNWaitRelease) {
    if (!nLow) {
      btnNWaitRelease = false;
      a0 = 1;
      btnNPressMs = btnNLastStepMs = now;
    }
  } else if (nLow && a0 == 1) {
    delay(BUTTON_DELAY);
    if (digitalRead(BUTTON_N_PIN) == LOW) {
      int next = count + countStep;
      if (next > countMax) count = rotaryWrap ? countMin : countMax;
      else count = next;
      a0 = 0;
      now = millis();
      btnNPressMs = btnNLastStepMs = now;
    }
  } else if (nLow && a0 == 0) {
    if (((uint32_t)(now - btnNPressMs) >= BUTTON_REPEAT_DELAY_MS) &&
        ((uint32_t)(now - btnNLastStepMs) >= BUTTON_REPEAT_RATE_MS)) {
      count = constrain(count + countStep, countMin, countMax);
      btnNLastStepMs = now;
    }
  } else {
    a0 = 1;
    btnNPressMs = btnNLastStepMs = now;
  }

  // Physical '+' button (Pin 4): preserves v5.x barrel behavior (- countStep)
  bool pLow = (digitalRead(BUTTON_P_PIN) == LOW);
  if (btnPWaitRelease) {
    if (!pLow) {
      btnPWaitRelease = false;
      b0 = 1;
      btnPPressMs = btnPLastStepMs = now;
    }
  } else if (pLow && b0 == 1) {
    delay(BUTTON_DELAY);
    if (digitalRead(BUTTON_P_PIN) == LOW) {
      int next = count - countStep;
      if (next < countMin) count = rotaryWrap ? countMax : countMin;
      else count = next;
      b0 = 0;
      now = millis();
      btnPPressMs = btnPLastStepMs = now;
    }
  } else if (pLow && b0 == 0) {
    if (((uint32_t)(now - btnPPressMs) >= BUTTON_REPEAT_DELAY_MS) &&
        ((uint32_t)(now - btnPLastStepMs) >= BUTTON_REPEAT_RATE_MS)) {
      count = constrain(count - countStep, countMin, countMax);
      btnPLastStepMs = now;
    }
  } else {
    b0 = 1;
    btnPPressMs = btnPLastStepMs = now;
  }
}

static int getRotary() {
  Button_loop();
  return count;
}

// ---------------------------------------------------------------------------
// ADC & Power Negotiation (Cached esp_adc_cal + Glitch-Free CH224K Init)
// ---------------------------------------------------------------------------
static uint32_t readAdcMv(uint8_t pin) {
  return esp_adc_cal_raw_to_voltage(analogRead(pin), &adcChars);
}

static float readDenoiseSensorMv() {
  uint32_t samples[8];
  for (uint8_t i = 0; i < 8; i++) {
    samples[i] = readAdcMv(SENSOR_PIN);
  }
  for (uint8_t i = 0; i < 8; i++) {
    for (uint8_t j = i + 1; j < 8; j++) {
      if (samples[i] > samples[j]) {
        uint32_t tmp = samples[i];
        samples[i] = samples[j];
        samples[j] = tmp;
      }
    }
  }
  uint32_t sum = 0;
  for (uint8_t i = 2; i < 6; i++) sum += samples[i];
  return static_cast<float>(sum) / 4.0f;
}

static uint16_t getVIN() {
  uint32_t sum = 0;
  for (uint8_t i = 0; i < 4; i++) sum += readAdcMv(VIN_PIN);
  uint32_t mv = static_cast<uint32_t>(lroundf((static_cast<float>(sum) / 4.0f) * 31.3f));
  return (mv > 65535UL) ? 65535U : static_cast<uint16_t>(mv);
}

static uint8_t getPowerLimit() {
  uint8_t cap;
  if (cfg.voltageValue < 3) cap = POWER_LIMIT_15;
  else if (cfg.voltageValue == 3) cap = POWER_LIMIT_20_2;
  else cap = POWER_LIMIT_20;

  // Guard against over-voltage rail mismatch (e.g. 20V supply while configured <= 15V)
  if (cfg.voltageValue < 3 && Vin > 17000 && Vin < 30000) {
    if (cap > POWER_LIMIT_20_2) cap = POWER_LIMIT_20_2;
  }
  return cap;
}

static void applyPowerNegotiation() {
  uint8_t c0Val = LOW, c1Val = HIGH, c2Val = HIGH;
  if (cfg.qcEnable) {
    // CH224K truth table: 5V = (CFG1=1, X, X) to reduce PD/QC contention
    c0Val = HIGH; c1Val = LOW; c2Val = LOW;
  } else {
    switch (cfg.voltageValue) {
      case 0: c0Val = LOW; c1Val = LOW;  c2Val = LOW;  break; // 9V
      case 1: c0Val = LOW; c1Val = LOW;  c2Val = HIGH; break; // 12V
      case 2: c0Val = LOW; c1Val = HIGH; c2Val = HIGH; break; // 15V
      case 3: c0Val = LOW; c1Val = HIGH; c2Val = LOW;  break; // 20V (3A)
      case 4: c0Val = LOW; c1Val = HIGH; c2Val = LOW;  break; // 20V (5A)
      default: break;
    }
  }

  // Pre-load output latches before enabling OUTPUT mode (prevents 010/20V glitch)
  digitalWrite(PD_CFG_0, c0Val);
  digitalWrite(PD_CFG_1, c1Val);
  digitalWrite(PD_CFG_2, c2Val);
  pinMode(PD_CFG_0, OUTPUT);
  pinMode(PD_CFG_1, OUTPUT);
  pinMode(PD_CFG_2, OUTPUT);

  if (cfg.qcEnable) {
    QC.begin(true); // Class B enables 20V QC3.0 negotiation
    delay(50);
    switch (cfg.voltageValue) {
      case 0: QC.set9V();  break;
      case 1:
      case 2: QC.set12V(); break;
      case 3:
      case 4: QC.set20V(); break;
      default: break;
    }
  }
}

static float rawToTemp(float raw) {
  const uint16_t *cal = cfg.calTemp[cfg.currentTip];
  if (raw < 200.0f) return fmap(raw, 0.0f, 200.0f, 15.0f, static_cast<float>(cal[0]));
  if (raw < 280.0f) return fmap(raw, 200.0f, 280.0f, static_cast<float>(cal[0]), static_cast<float>(cal[1]));
  return fmap(raw, 280.0f, 360.0f, static_cast<float>(cal[1]), static_cast<float>(cal[2]));
}

// ---------------------------------------------------------------------------
// Unified Non-Blocking LIS2DH12 Polling & Motion Detection
// ---------------------------------------------------------------------------
static void pollImu() {
  if (!accelPresent || !accel.available()) return;

  imuAx = accel.getRawX();
  imuAy = accel.getRawY();
  imuAz = accel.getRawZ();
  imuValid = true;

  if (cfg.wakeupThreshold == 0) {
    imuLpfInit = false;
    motionHitCount = 0;
    return;
  }

  if (buzzerOn || beepRemaining > 0) {
    accelBlanking = true;
    accelBlankStartMs = millis();
    imuLpfInit = false;
    motionHitCount = 0;
    return;
  }

  uint32_t now = millis();
  if (accelBlanking) {
    if ((uint32_t)(now - accelBlankStartMs) >= ACCEL_BLANK_MS) {
      accelBlanking = false;
      imuLpfInit = false;
      motionHitCount = 0;
    } else {
      return;
    }
  }

  float fx = static_cast<float>(imuAx);
  float fy = static_cast<float>(imuAy);
  float fz = static_cast<float>(imuAz);
  if (!imuLpfInit) {
    imuLpfX = fx;
    imuLpfY = fy;
    imuLpfZ = fz;
    imuLpfInit = true;
    motionHitCount = 0;
    return;
  }

  float dx = fabsf(fx - imuLpfX);
  float dy = fabsf(fy - imuLpfY);
  float dz = fabsf(fz - imuLpfZ);
  float delta = fmaxf(dx, fmaxf(dy, dz));

  imuLpfX += 0.125f * (fx - imuLpfX);
  imuLpfY += 0.125f * (fy - imuLpfY);
  imuLpfZ += 0.125f * (fz - imuLpfZ);

  float thresh = 250.0f + static_cast<float>(cfg.wakeupThreshold) * 45.0f;
  if (delta >= (thresh * 2.0f)) {
    handleMoved = true;
    motionHitCount = 0;
  } else if (delta >= thresh) {
    motionHitCount++;
    if (motionHitCount >= 2) {
      handleMoved = true;
      motionHitCount = 0;
    }
  } else {
    motionHitCount = 0;
  }
}

// ---------------------------------------------------------------------------
// Sensor Sampling & Fixed-dt Direct-Duty PI Control (20 Hz / 50 ms)
// ---------------------------------------------------------------------------
static void Thermostat() {
  if (!TipIsPresent || !isHeatingMode(ironMode) || openCount > 0) {
    heaterOffNow();
    piIntegral = 0.0f;
    runawayActive = false;
    return;
  }

  if (ControlTemp >= MAX_SAFE_TEMP) {
    triggerFault(FaultCode::OverTemp);
    return;
  }

  float err;
  float runawayMeas;
  if (ironMode == IronMode::Calibrate) {
    err = (calTargetRaw - ControlRaw) * 1.25f;
    runawayMeas = ControlRaw;
  } else {
    err = static_cast<float>(activeSetpoint()) - ControlTemp;
    runawayMeas = ControlTemp;
  }

  uint8_t lim = getPowerLimit();
  float pTerm = PI_KP * err;
  if (err < 0.0f) {
    piIntegral = constrain(piIntegral + PI_KI * 0.05f * err, 0.0f, static_cast<float>(lim));
  } else if (err < 25.0f && (pTerm + piIntegral) < static_cast<float>(lim)) {
    piIntegral = constrain(piIntegral + PI_KI * 0.05f * err, 0.0f, static_cast<float>(lim));
  }

  float duty = constrain(pTerm + piIntegral, 0.0f, static_cast<float>(lim));

  // Two-tier thermal runaway protection (allows heavy ground-plane load when hot)
  if (Vin >= 7000 && ironMode != IronMode::Sleep) {
    bool isHot = (ironMode != IronMode::Calibrate) && (ControlTemp >= 120.0f);
    float dutyGate = (isHot ? 0.80f : 0.60f) * lim;
    float errGate = isHot ? 30.0f : 25.0f;
    uint32_t timeoutMs = isHot ? 30000UL : 12000UL;
    float minRise = isHot ? 4.0f : 5.0f;

    if (duty >= dutyGate && err > errGate) {
      uint32_t now = millis();
      if (!runawayActive || runawayHotTier != isHot) {
        runawayActive = true;
        runawayHotTier = isHot;
        runawayStartMs = now;
        runawayStartMeas = runawayMeas;
      } else if ((runawayMeas - runawayStartMeas) >= minRise) {
        runawayStartMs = now;
        runawayStartMeas = runawayMeas;
      } else if ((uint32_t)(now - runawayStartMs) >= timeoutMs) {
        triggerFault(FaultCode::Runaway);
        return;
      }
    } else {
      runawayActive = false;
    }
  } else {
    runawayActive = false;
  }

  if (duty < 1.0f) {
    heaterOffNow();
  } else {
    uint8_t d = static_cast<uint8_t>(lroundf(duty));
    lastDuty = d;
#if defined(P_MOSFET)
    ledcWrite(CONTROL_CHANNEL, d);
#elif defined(N_MOSFET)
    ledcWrite(CONTROL_CHANNEL, 255 - d);
#endif
  }
}

static void SENSORCheck() {
  // Force immediate MOSFET OFF before OpAmp settle window
  heaterOffNow();
  uint32_t settleStart = micros();

  // Overlap IMU + periodic Vin read with the 5 ms discharge window
  pollImu();
  if (++vinCounter >= 10) {
    vinCounter = 0;
    Vin = getVIN();
  }

  uint32_t elapsed = micros() - settleStart;
  if (elapsed < TIME2SETTLE) {
    delayMicroseconds(TIME2SETTLE - elapsed);
  }

  float adcMv = readDenoiseSensorMv();
  float rawSample = constrain(0.5378f * adcMv + 6.3959f, 20.0f, 1000.0f);
  float openThresh = (Vin < 7000) ? OPEN_THRESH_5V : OPEN_THRESH_PD;

  if (rawSample >= openThresh) {
    heaterOffNow();
    reinsertCount = 0;
    shortCount = 0;
    if (openCount < 4) openCount++;
    if (openCount >= 4 && TipIsPresent) {
      TipIsPresent = false;
      tipRemovedMs = millis();
      ControlRaw = DisplayRaw = rawSample;
      ControlTemp = DisplayTemp = 999.0f;
      ShowTemp = 999;
      isWorky = false;
      forceScreenRedraw = true;
    }
  } else if (!TipIsPresent) {
    openCount = 0;
    if (++reinsertCount >= 2) {
      TipIsPresent = true;
      reinsertCount = 0;
      shortCount = 0;
      ControlRaw = DisplayRaw = rawSample;
      ControlTemp = DisplayTemp = rawToTemp(rawSample);
      ShowTemp = static_cast<uint16_t>(lroundf(fmaxf(0.0f, DisplayTemp)));
      forceScreenRedraw = true;
      if (ironMode != IronMode::Calibrate && (uint32_t)(millis() - tipRemovedMs) >= 500) {
        tipChangePending = true;
      }
    }
  } else {
    openCount = 0;
    reinsertCount = 0;

    if (adcMv < SHORT_ADC_MV) {
      if (++shortCount >= 10) {
        triggerFault(FaultCode::SensorShort);
        return;
      }
    } else {
      shortCount = 0;
    }

    ControlRaw += (rawSample - ControlRaw) * CONTROL_SMOOTH;
    ControlTemp = rawToTemp(ControlRaw);

    DisplayRaw += (rawSample - DisplayRaw) * DISPLAY_SMOOTH;
    DisplayTemp = rawToTemp(DisplayRaw);

    uint16_t sp = activeSetpoint();
    int dispInt = static_cast<int>(lroundf(fmaxf(0.0f, DisplayTemp)));
    if ((ShowTemp != sp) || (abs(static_cast<int>(ShowTemp) - dispInt) > 5)) {
      ShowTemp = static_cast<uint16_t>(dispInt);
    }
    if (isHeatingMode(ironMode) && ironMode != IronMode::Calibrate && abs(static_cast<int>(ShowTemp) - static_cast<int>(sp)) <= 1) {
      ShowTemp = sp;
    }
  }

  // Evaluate ready state strictly in heating modes (with hysteresis to stop flicker)
  if (TipIsPresent && openCount == 0 &&
      (ironMode == IronMode::Active || ironMode == IronMode::Boost || ironMode == IronMode::Sleep)) {
    float gap = fabsf(static_cast<float>(activeSetpoint()) - ControlTemp);
    if (!isWorky && gap <= 4.0f) {
      if (beepIfWorky && ironMode != IronMode::Sleep) queueBeep(1);
      isWorky = true;
      beepIfWorky = false;
    } else if (isWorky && gap >= 7.0f) {
      isWorky = false;
    }
  } else {
    isWorky = false;
  }

  Thermostat();
}

static void updateSensorScheduled() {
  uint32_t now = millis();
  uint32_t gap = (uint32_t)(now - lastSensorMs);
  if (gap >= 50) {
    lastSensorMs = now;
    SENSORCheck();
  }
}

// ---------------------------------------------------------------------------
// Rendering Helpers (Shared Header & Buffered Flush)
// ---------------------------------------------------------------------------
static void drawHeader(uint16_t dispSet, const char *statusStr) {
  u8g2.setFont(PTS200_16);
  u8g2.setFontPosTop();
  u8g2.drawUTF8(0, 0 + SCREEN_OFFSET, TXT_SET_TEMP);
  u8g2.setCursor(40, 0 + SCREEN_OFFSET);
  u8g2.setFont(u8g2_font_unifont_tr);
  u8g2.print(dispSet);

  u8g2.setFont(PTS200_16);
  uint16_t sw = u8g2.getUTF8Width(statusStr);
  u8g2.setCursor(128 - sw, 0 + SCREEN_OFFSET);
  u8g2.print(statusStr);
}

static void drawHoldPrompt(uint32_t heldMs) {
  uint32_t elapsed = (heldMs > 500) ? (heldMs - 500) : 0;
  uint8_t fillWidth = constrain(static_cast<int>((elapsed * 104UL) / 2000UL), 0, 104);

  u8g2.clearBuffer();
  u8g2.setFont(PTS200_16);
  u8g2.setFontPosTop();
  const char *title = "Release: Setup";
  u8g2.drawUTF8((128 - u8g2.getUTF8Width(title)) / 2, 4 + SCREEN_OFFSET, title);

  u8g2.setFont(u8g2_font_ncenB08_tr);
  const char *sub = "Hold: 90 Level";
  u8g2.drawStr((128 - u8g2.getUTF8Width(sub)) / 2, 26 + SCREEN_OFFSET, sub);

  u8g2.drawFrame(10, 42 + SCREEN_OFFSET, 108, 12);
  if (fillWidth > 0) {
    u8g2.drawBox(12, 44 + SCREEN_OFFSET, fillWidth, 8);
  }
  flushOled();
  forceScreenRedraw = true;
}

static void MainScreen() {
  uint32_t now = millis();
  if (cfg.mainScrType && accelPresent && ((uint32_t)(now - lastChipTempMs) >= 250)) {
    lastChipTempMs = now;
    if (accel.temperatureAvailable()) {
      chipTempFilt += 0.1f * (accel.getTemperature() - chipTempFilt);
    }
  }

  uint16_t dispSet = (ironMode == IronMode::Sleep || ironMode == IronMode::Boost)
                         ? activeSetpoint()
                         : SetTemp;
  uint16_t dispTemp = (!TipIsPresent || ShowTemp > 500) ? 999 : ShowTemp;
  const char *statusStr = statusLabel();

  float fVin = static_cast<float>(Vin) / 1000.0f;
  int16_t chipTenths = cfg.mainScrType ? static_cast<int16_t>(lroundf(chipTempFilt * 10.0f)) : 0;
  int16_t vinTenths = cfg.mainScrType ? static_cast<int16_t>(lroundf(fVin * 10.0f)) : 0;

  static bool cacheValid = false;
  static uint16_t cSet = 0xFFFF, cTemp = 0xFFFF;
  static const char *cStatus = nullptr;
  static uint8_t cScr = 0xFF;
  static int16_t cChip = -32768, cVin = -32768;

  if (!forceScreenRedraw && cacheValid &&
      cSet == dispSet && cTemp == dispTemp && cStatus == statusStr &&
      cScr == cfg.mainScrType && cChip == chipTenths && cVin == vinTenths) {
    return;
  }

  cacheValid = true;
  forceScreenRedraw = false;
  cSet = dispSet; cTemp = dispTemp; cStatus = statusStr;
  cScr = cfg.mainScrType; cChip = chipTenths; cVin = vinTenths;

  char tempBuf[8];
  if (dispTemp == 999) snprintf(tempBuf, sizeof(tempBuf), "---");
  else snprintf(tempBuf, sizeof(tempBuf), "%03d", dispTemp);

  u8g2.clearBuffer();
  drawHeader(dispSet, statusStr);

  u8g2.setFont(u8g2_font_unifont_tr);
  if (cfg.mainScrType) {
    u8g2.setCursor(0, 50);
    u8g2.print(chipTempFilt, 1);
    u8g2.print(F("C"));
    u8g2.setCursor(83, 50);
    u8g2.print(fVin, 1);
    u8g2.print(F("V"));

    u8g2.setFont(u8g2_font_freedoomr25_tn);
    u8g2.setFontPosTop();
    u8g2.setCursor((128 - static_cast<int16_t>(u8g2.getStrWidth(tempBuf))) / 2, 18);
    u8g2.print(tempBuf);
  } else {
    u8g2.setFont(u8g2_font_fub42_tn);
    u8g2.setFontPosTop();
    u8g2.setCursor((128 - static_cast<int16_t>(u8g2.getStrWidth(tempBuf))) / 2, 20);
    u8g2.print(tempBuf);
  }
  if (!flushOled()) cacheValid = false;
}

// 90-degree Spirit Level HUD (Phase 0 verified fixed shaft axis: tip-down = -X)
static void LevelScreen() {
  uint16_t dispSet = (ironMode == IronMode::Sleep || ironMode == IronMode::Boost)
                         ? activeSetpoint()
                         : SetTemp;
  const char *statusStr = statusLabel();

  u8g2.clearBuffer();
  drawHeader(dispSet, statusStr);

  if (!accelPresent || !imuValid) {
    u8g2.setFont(PTS200_16);
    u8g2.setFontPosTop();
    u8g2.drawUTF8((128 - u8g2.getUTF8Width(TXT_NO_IMU)) / 2, 26 + SCREEN_OFFSET, TXT_NO_IMU);
    flushOled();
    return;
  }

  // Float math avoids int16_t(-32768) UB; -X points toward gravity when tip is down
  float shaft = -static_cast<float>(imuAx);
  float rollDeg = 0.0f;
  float pitchDeg = 0.0f;
  bool tipDown = (shaft > 4000.0f);

  if (tipDown) {
    // U8G2_R1 <-> U8G2_R3 is a 180 deg rotation around Z, preserving slope & +Z normal
    rollDeg  = atan2f(-static_cast<float>(imuAy), shaft) * 57.29578f;
    pitchDeg = atan2f(-static_cast<float>(imuAz), shaft) * 57.29578f;
  } else {
    rollDeg = 9.0f;
    pitchDeg = 0.0f;
  }

  if (!levelFiltInit) {
    levelRollFilt = rollDeg;
    levelPitchFilt = pitchDeg;
    levelFiltInit = true;
  } else {
    levelRollFilt  += 0.35f * (rollDeg - levelRollFilt);
    levelPitchFilt += 0.35f * (pitchDeg - levelPitchFilt);
  }

  // Hysteresis: lock within 1.5 deg (shaft > 0.56g), unlock past 1.9 deg (shaft < 0.50g)
  if (levelLocked) {
    if (!tipDown || shaft < 8200.0f || fabsf(levelRollFilt) > 1.9f || fabsf(levelPitchFilt) > 1.9f) {
      levelLocked = false;
    }
  } else {
    if (tipDown && shaft > 9000.0f && fabsf(levelRollFilt) < 1.5f && fabsf(levelPitchFilt) < 1.5f) {
      levelLocked = true;
    }
  }

  const int8_t baseY = 32 + SCREEN_OFFSET;
  u8g2.drawHLine(0, baseY, 43);
  u8g2.drawHLine(0, baseY + 1, 43);
  u8g2.drawHLine(86, baseY, 42);
  u8g2.drawHLine(86, baseY + 1, 42);

  if (levelLocked) {
    u8g2.drawHLine(0, baseY, 128);
    u8g2.drawHLine(0, baseY + 1, 128);
  } else {
    int8_t rollPx = tipDown ? constrain(static_cast<int>(lroundf(levelRollFilt * 1.4f)), -9, 9) : 0;
    int8_t yL = baseY - rollPx;
    int8_t yR = baseY + rollPx;

    if (!tipDown) {
      for (int8_t x = 46; x <= 82; x += 4) u8g2.drawPixel(x, baseY);
    } else if (levelPitchFilt < -4.0f) {
      for (int8_t x = 46; x <= 82; x += 3) {
        int8_t y = yL + static_cast<int16_t>(yR - yL) * (x - 46) / 36;
        u8g2.drawPixel(x, y);
      }
    } else if (levelPitchFilt < -1.5f) {
      u8g2.drawLine(46, yL, 82, yR);
    } else if (levelPitchFilt <= 1.5f) {
      u8g2.drawLine(46, yL, 82, yR);
      u8g2.drawLine(46, yL + 1, 82, yR + 1);
    } else if (levelPitchFilt <= 4.2f) {
      u8g2.drawLine(46, yL - 1, 82, yR - 1);
      u8g2.drawLine(46, yL,     82, yR);
      u8g2.drawLine(46, yL + 1, 82, yR + 1);
    } else {
      for (int8_t t = -2; t <= 2; t++) u8g2.drawLine(46, yL + t, 82, yR + t);
    }
  }

  u8g2.setFont(u8g2_font_unifont_tr);
  u8g2.setFontPosTop();
  char tempBuf[12];
  if (!TipIsPresent || ShowTemp > 500) snprintf(tempBuf, sizeof(tempBuf), "---C");
  else snprintf(tempBuf, sizeof(tempBuf), "%03dC", ShowTemp);
  u8g2.setCursor(128 - u8g2.getUTF8Width(tempBuf), 48 + SCREEN_OFFSET);
  u8g2.print(tempBuf);

  flushOled();
}

// ---------------------------------------------------------------------------
// Input Gestures & Sleep / Auto-Off Policy
// ---------------------------------------------------------------------------
static void ROTARYCheck() {
  bool pLow = (digitalRead(BUTTON_P_PIN) == LOW);
  bool nLow = (digitalRead(BUTTON_N_PIN) == LOW);
  uint8_t c = digitalRead(BUTTON_PIN);

  // First button press while OLED is powered off wakes the display ONLY
  if (oledPowerSaved) {
    if (pLow || nLow || (!c && c0)) {
      wakeDisplay();
      btnNWaitRelease = nLow;
      btnPWaitRelease = pLow;
      c0 = c;
      resetButtonRepeat();
      return;
    }
    c0 = c;
    return;
  }

  uint16_t newSetTemp = static_cast<uint16_t>(getRotary());
  if (newSetTemp != SetTemp) {
    uint16_t prevSp = activeSetpoint();
    SetTemp = newSetTemp;
    uint32_t now = millis();
    if (ironMode == IronMode::Lock) {
      lockMillis = now;
    } else if (ironMode == IronMode::Off || ironMode == IronMode::Fault) {
      offMillis = now;
    } else {
      sleepMillis = now;
      handleMoved = true;
      if (isHeatingMode(ironMode) && activeSetpoint() > prevSp + 5) {
        beepIfWorky = true;
      }
    }
  }

  if (!c && c0) {
    delay(10);
    if (digitalRead(BUTTON_PIN) == LOW) {
      uint32_t pressStart = millis();

      // Immediate non-blocking exit from Spirit Level HUD
      if (levelHud) {
        levelHud = false;
        handleMoved = true;
        wakeDisplay();
        queueBeep(1);
        c0 = digitalRead(BUTTON_PIN);
        return;
      }

      bool settingsCued = false;
      uint32_t lastHoldDrawMs = 0;
      while (digitalRead(BUTTON_PIN) == LOW) {
        feedWatchdog();
        updateBuzzer();
        updateSensorScheduled();

        uint32_t heldMs = millis() - pressStart;
        if (heldMs >= 2500) {
          levelHud = true;
          lastLevelMs = 0;
          levelFiltInit = false;
          levelLocked = false;
          if (ironMode == IronMode::Sleep) {
            setMode(IronMode::Active);
          }
          sleepMillis = millis();
          handleMoved = false;
          wakeDisplay();
          queueBeep(2);
          c0 = digitalRead(BUTTON_PIN);
          return;
        }

        if (heldMs >= 500) {
          if (!settingsCued) {
            settingsCued = true;
            wakeDisplay();
            queueBeep(1);
            drawHoldPrompt(heldMs);
            lastHoldDrawMs = millis();
          } else if ((uint32_t)(millis() - lastHoldDrawMs) >= 80) {
            lastHoldDrawMs = millis();
            drawHoldPrompt(heldMs);
          }
        }
        delay(5);
      }

      uint32_t pressDur = millis() - pressStart;
      if (settingsCued || pressDur >= 500) {
        if (!settingsCued) queueBeep(1);
        SetupScreen();
        c0 = digitalRead(BUTTON_PIN);
        return;
      }

      // Short press (< 500 ms): detect double-click before queuing beep (non-blocking)
      if (ironMode == IronMode::Fault) {
        faultCode = FaultCode::None;
        shortCount = 0;
        setMode(IronMode::Lock);
        wakeDisplay();
        queueBeep(1);
      } else if (ironMode == IronMode::Lock) {
        setMode(IronMode::Active);
        queueBeep(1);
      } else {
        uint32_t waitStart = millis();
        bool secondClick = false;
        while ((uint32_t)(millis() - waitStart) < 220) {
          feedWatchdog();
          updateBuzzer();
          updateSensorScheduled();
          if (digitalRead(BUTTON_PIN) == LOW) {
            delay(10);
            if (digitalRead(BUTTON_PIN) == LOW) {
              secondClick = true;
              break;
            }
          }
          delay(5);
        }

        if (secondClick) {
          setMode(IronMode::Off);
          wakeDisplay();
          queueBeep(1);
          c0 = LOW;
          return;
        }

        if (ironMode == IronMode::Off || ironMode == IronMode::Sleep) {
          setMode(IronMode::Active);
        } else if (ironMode == IronMode::Boost) {
          setMode(IronMode::Active);
        } else {
          setMode(IronMode::Boost);
        }
        queueBeep(1);
      }
    }
  }
  c0 = digitalRead(BUTTON_PIN);

  if (ironMode == IronMode::Boost && cfg.timeOfBoost > 0) {
    if (((millis() - boostMillis) / 1000UL) >= cfg.timeOfBoost) {
      setMode(IronMode::Active);
      beepIfWorky = true;
      queueBeep(1);
    }
  }
}

static void SLEEPCheck() {
  uint32_t now = millis();

  if (levelHud) {
    if (handleMoved) {
      handleMoved = false;
      sleepMillis = offMillis = lockMillis = now;
    }
    if ((ironMode == IronMode::Active || ironMode == IronMode::Boost || ironMode == IronMode::Sleep) &&
        cfg.time2off > 0 && (((now - sleepMillis) / 60000UL) >= cfg.time2off)) {
      setMode(IronMode::Off);
      sleepDisplay();
      queueBeep(1);
    } else if (ironMode == IronMode::Lock && !oledPowerSaved &&
               cfg.time2off > 0 && (((now - lockMillis) / 60000UL) >= cfg.time2off)) {
      levelHud = false;
      sleepDisplay();
    } else if ((ironMode == IronMode::Off || ironMode == IronMode::Fault) && !oledPowerSaved &&
               cfg.time2off > 0 && (((now - offMillis) / 60000UL) >= cfg.time2off)) {
      levelHud = false;
      sleepDisplay();
    }
    return;
  }

  if (ironMode == IronMode::Lock) {
    handleMoved = false;
    if (!oledPowerSaved && cfg.time2off > 0 && (((now - lockMillis) / 60000UL) >= cfg.time2off)) {
      sleepDisplay();
    }
    return;
  }

  if (ironMode == IronMode::Off || ironMode == IronMode::Fault) {
    handleMoved = false;
    if (!oledPowerSaved && cfg.time2off > 0 && (((now - offMillis) / 60000UL) >= cfg.time2off)) {
      sleepDisplay();
    }
    return;
  }

  if (handleMoved) {
    handleMoved = false;
    sleepMillis = now;
    if (ironMode == IronMode::Sleep) {
      setMode(IronMode::Active);
      wakeDisplay();
      queueBeep(1);
    } else if (oledPowerSaved) {
      wakeDisplay();
    }
  }

  uint32_t idleSec = (now - sleepMillis) / 1000UL;
  uint16_t sleepLimit = cfg.time2sleep;
  if (ironMode != IronMode::Sleep && sleepLimit > 0 && idleSec >= sleepLimit) {
    setMode(IronMode::Sleep);
    queueBeep(1);
  } else if (cfg.time2off > 0 && (idleSec / 60UL) >= cfg.time2off) {
    setMode(IronMode::Off);
    sleepDisplay();
    queueBeep(1);
  }
}

// ---------------------------------------------------------------------------
// Dirty-Checked Modal Screens
// ---------------------------------------------------------------------------
static void showBriefMessage(const char *msg, uint32_t ms = 900) {
  u8g2.clearBuffer();
  u8g2.setFont(PTS200_16);
  u8g2.setFontPosTop();
  u8g2.drawUTF8(0, 24 + SCREEN_OFFSET, msg);
  flushOled();
  uint32_t t0 = millis();
  while ((uint32_t)(millis() - t0) < ms) {
    feedWatchdog();
    updateBuzzer();
    delay(10);
  }
}

static uint8_t MenuScreen(const char *const items[], uint8_t itemCount, uint8_t selected) {
  bool isTipScreen = (strcmp(items[0], "Tip") == 0);
  if (selected > itemCount - 2) selected = 0;
  uint8_t lastSelected = selected;
  int8_t arrow = (selected > 0) ? 1 : 0;
  bool dirty = true;

  setRotary(0, itemCount - 2, 1, selected, true);
  bool lastButton = (digitalRead(BUTTON_PIN) == LOW);

  do {
    feedWatchdog();
    updateBuzzer();
    uint8_t cur = static_cast<uint8_t>(getRotary());
    if (cur != lastSelected) {
      arrow = constrain(arrow + static_cast<int8_t>(cur) - static_cast<int8_t>(lastSelected), 0, 2);
      lastSelected = cur;
      selected = cur;
      dirty = true;
    }

    if (dirty) {
      dirty = false;
      u8g2.clearBuffer();
      u8g2.setFont(PTS200_16);
      u8g2.setFontPosTop();
      u8g2.drawUTF8(0, 0 + SCREEN_OFFSET, items[0]);
      if (isTipScreen) u8g2.drawUTF8(54, 0 + SCREEN_OFFSET, cfg.tipName[cfg.currentTip]);
      u8g2.drawUTF8(0, 16 * (arrow + 1) + SCREEN_OFFSET, ">");
      for (uint8_t i = 0; i < 3; i++) {
        uint8_t idx = selected + i + 1 - arrow;
        if (idx < itemCount) u8g2.drawUTF8(12, 16 * (i + 1) + SCREEN_OFFSET, items[idx]);
      }
      flushOled();
    }

    delay(10);
    if (lastButton && digitalRead(BUTTON_PIN) == HIGH) {
      delay(10);
      lastButton = false;
    }
  } while (digitalRead(BUTTON_PIN) == HIGH || lastButton);

  queueBeep(1);
  return selected;
}

static void MessageScreen(const char *const items[], uint8_t itemCount) {
  u8g2.clearBuffer();
  u8g2.setFont(PTS200_16);
  u8g2.setFontPosTop();
  for (uint8_t i = 0; i < itemCount; i++) {
    u8g2.drawUTF8(0, i * 16 + SCREEN_OFFSET, items[i]);
  }
  flushOled();

  bool lastButton = (digitalRead(BUTTON_PIN) == LOW);
  do {
    feedWatchdog();
    updateBuzzer();
    delay(10);
    if (lastButton && digitalRead(BUTTON_PIN) == HIGH) {
      delay(10);
      lastButton = false;
    }
  } while (digitalRead(BUTTON_PIN) == HIGH || lastButton);

  queueBeep(1);
}

static uint16_t InputScreen(const char *const items[]) {
  uint16_t value = static_cast<uint16_t>(count);
  uint16_t lastValue = 0xFFFF;
  bool lastButton = (digitalRead(BUTTON_PIN) == LOW);

  do {
    feedWatchdog();
    updateBuzzer();
    value = static_cast<uint16_t>(getRotary());
    if (value != lastValue) {
      lastValue = value;
      u8g2.clearBuffer();
      u8g2.setFont(PTS200_16);
      u8g2.setFontPosTop();
      u8g2.drawUTF8(0, 0 + SCREEN_OFFSET, items[0]);
      u8g2.setCursor(0, 32);
      u8g2.print(">");
      u8g2.setCursor(10, 32);
      if (value == 0) {
        u8g2.print(TXT_DEACTIVATED);
      } else {
        u8g2.print(value);
        u8g2.print(" ");
        u8g2.print(items[1]);
      }
      flushOled();
    }
    delay(10);
    if (lastButton && digitalRead(BUTTON_PIN) == HIGH) {
      delay(10);
      lastButton = false;
    }
  } while (digitalRead(BUTTON_PIN) == HIGH || lastButton);

  queueBeep(1);
  return value;
}

static void InfoScreen() {
  bool lastButton = (digitalRead(BUTTON_PIN) == LOW);
  uint32_t lastDrawMs = 0;
  bool first = true;

  do {
    feedWatchdog();
    updateBuzzer();
    uint32_t now = millis();
    if (first || (uint32_t)(now - lastDrawMs) >= 250) {
      first = false;
      lastDrawMs = now;
      Vin = getVIN();
      float fVin = static_cast<float>(Vin) / 1000.0f;
      if (accelPresent && accel.temperatureAvailable()) {
        chipTempFilt = accel.getTemperature();
      }
      u8g2.clearBuffer();
      u8g2.setFont(PTS200_16);
      u8g2.setFontPosTop();
      u8g2.setCursor(0, 0 + SCREEN_OFFSET);
      u8g2.print(TXT_TEMP);
      u8g2.print(chipTempFilt, 1);
      u8g2.print(F(" C"));
      u8g2.setCursor(0, 16 + SCREEN_OFFSET);
      u8g2.print(TXT_VOLTAGE);
      u8g2.print(fVin, 1);
      u8g2.print(F(" V"));
      u8g2.setCursor(0, 32 + SCREEN_OFFSET);
      u8g2.print(TXT_VERSION);
      u8g2.print(VERSION);
      flushOled();
    }
    delay(10);
    if (lastButton && digitalRead(BUTTON_PIN) == HIGH) {
      delay(10);
      lastButton = false;
    }
  } while (digitalRead(BUTTON_PIN) == HIGH || lastButton);

  queueBeep(1);
}

static void ChangeTipScreen() {
  uint8_t selected = cfg.currentTip;
  uint8_t lastSelected = selected;
  int8_t arrow = (selected > 0) ? 1 : 0;
  bool dirty = true;

  setRotary(0, cfg.numberOfTips - 1, 1, selected, true);
  bool lastButton = (digitalRead(BUTTON_PIN) == LOW);

  do {
    feedWatchdog();
    updateBuzzer();
    uint8_t cur = static_cast<uint8_t>(getRotary());
    if (cur != lastSelected) {
      arrow = constrain(arrow + static_cast<int8_t>(cur) - static_cast<int8_t>(lastSelected), 0, 2);
      lastSelected = cur;
      selected = cur;
      dirty = true;
    }
    if (dirty) {
      dirty = false;
      u8g2.clearBuffer();
      u8g2.setFont(PTS200_16);
      u8g2.setFontPosTop();
      u8g2.drawUTF8(0, 0 + SCREEN_OFFSET, TXT_SELECT_TIP);
      u8g2.drawUTF8(0, 16 * (arrow + 1) + SCREEN_OFFSET, ">");
      for (uint8_t i = 0; i < 3; i++) {
        uint8_t idx = selected + i - arrow;
        if (idx < cfg.numberOfTips) u8g2.drawUTF8(12, 16 * (i + 1) + SCREEN_OFFSET, cfg.tipName[idx]);
      }
      flushOled();
    }
    delay(10);
    if (lastButton && digitalRead(BUTTON_PIN) == HIGH) {
      delay(10);
      lastButton = false;
    }
  } while (digitalRead(BUTTON_PIN) == HIGH || lastButton);

  queueBeep(1);
  cfg.currentTip = selected;
  if (!saveConfig(cfg)) showBriefMessage(TXT_SAVE_FAILED);
}

static void InputNameScreen() {
  char buf[TIPNAMELENGTH];
  memcpy(buf, cfg.tipName[cfg.currentTip], TIPNAMELENGTH);
  buf[TIPNAMELENGTH - 1] = '\0';

  for (uint8_t digit = 0; digit < (TIPNAMELENGTH - 1); digit++) {
    uint8_t initChar = static_cast<uint8_t>(buf[digit]);
    if (initChar < 32 || initChar > 95) initChar = 65; // 'A'
    setRotary(31, 96, 1, initChar, false);
    uint8_t lastVal = 0xFF;
    bool lastButton = (digitalRead(BUTTON_PIN) == LOW);

    do {
      feedWatchdog();
      updateBuzzer();
      uint8_t value = static_cast<uint8_t>(getRotary());
      if (value == 31) { value = 95; setRotary(31, 96, 1, 95, false); }
      if (value == 96) { value = 32; setRotary(31, 96, 1, 32, false); }
      if (value != lastVal) {
        lastVal = value;
        u8g2.clearBuffer();
        u8g2.setFont(PTS200_16);
        u8g2.setFontPosTop();
        u8g2.drawUTF8(0, 0 + SCREEN_OFFSET, TXT_ENTER_TIP_NAME);
        u8g2.setCursor(12 * digit, 48 + SCREEN_OFFSET);
        u8g2.print('^');
        for (uint8_t i = 0; i < digit; i++) {
          u8g2.setCursor(12 * i, 32 + SCREEN_OFFSET);
          u8g2.print(buf[i]);
        }
        u8g2.setCursor(12 * digit, 32 + SCREEN_OFFSET);
        u8g2.print(static_cast<char>(value));
        flushOled();
      }
      delay(10);
      if (lastButton && digitalRead(BUTTON_PIN) == HIGH) {
        delay(10);
        lastButton = false;
      }
    } while (digitalRead(BUTTON_PIN) == HIGH || lastButton);

    buf[digit] = static_cast<char>(lastVal);
    queueBeep(1);
    delay(10);
  }
  buf[TIPNAMELENGTH - 1] = '\0';
  memcpy(cfg.tipName[cfg.currentTip], buf, TIPNAMELENGTH);
}

static void CalibrationScreen() {
  IronMode prevMode = ironMode;
  if (prevMode == IronMode::Boost || prevMode == IronMode::Calibrate) prevMode = IronMode::Active;
  uint16_t savedSetTemp = SetTemp;
  const float calTargets[3] = {200.0f, 280.0f, 360.0f};
  uint16_t calNew[CALNUM] = {TEMP200, TEMP280, TEMP360, TEMPCHP};

  setMode(IronMode::Calibrate);
  bool aborted = false;

  for (uint8_t step = 0; step < 3; step++) {
    calTargetRaw = calTargets[step];
    piIntegral = 0.0f;
    runawayActive = false;
    setRotary(100, 500, 1, cfg.calTemp[cfg.currentTip][step], false);

    uint32_t settledSinceMs = 0;
    bool isSettled = false;
    bool beepedSettled = false;
    uint32_t lastDrawMs = 0;
    uint16_t lastShownVal = 0xFFFF;
    bool lastButton = (digitalRead(BUTTON_PIN) == LOW);
    bool confirmed = false;

    while (!confirmed) {
      feedWatchdog();
      updateBuzzer();
      updateSensorScheduled();

      if (!TipIsPresent || ironMode == IronMode::Fault) {
        aborted = true;
        break;
      }

      uint32_t now = millis();
      if (fabsf(ControlRaw - calTargetRaw) < 3.0f) {
        if (settledSinceMs == 0) settledSinceMs = now;
        if ((uint32_t)(now - settledSinceMs) >= 1500) {
          isSettled = true;
          if (!beepedSettled) {
            beepedSettled = true;
            queueBeep(1);
          }
        }
      } else {
        settledSinceMs = 0;
        isSettled = false;
      }

      uint16_t curVal = static_cast<uint16_t>(getRotary());
      if (curVal != lastShownVal || (uint32_t)(now - lastDrawMs) >= 120) {
        lastShownVal = curVal;
        lastDrawMs = now;
        u8g2.clearBuffer();
        u8g2.setFont(PTS200_16);
        u8g2.setFontPosTop();
        u8g2.drawUTF8(0, 0 + SCREEN_OFFSET, TXT_CALIBRATE);
        u8g2.setCursor(0, 16 + SCREEN_OFFSET);
        u8g2.print(TXT_STEP);
        u8g2.print(step + 1);
        u8g2.print(" of 3");
        if (isSettled) {
          u8g2.setCursor(0, 32 + SCREEN_OFFSET);
          u8g2.print(TXT_SET_MEASURED);
          u8g2.setCursor(0, 48 + SCREEN_OFFSET);
          u8g2.print(TXT_S_TEMP);
          u8g2.print(curVal);
        } else {
          u8g2.setCursor(0, 32 + SCREEN_OFFSET);
          u8g2.print(TXT_RAW_ADC);
          u8g2.print(static_cast<uint16_t>(lroundf(ControlRaw)));
          u8g2.setCursor(0, 48 + SCREEN_OFFSET);
          u8g2.print(TXT_WAIT_PLS);
        }
        flushOled();
      }

      if (lastButton && digitalRead(BUTTON_PIN) == HIGH) {
        delay(10);
        lastButton = false;
      } else if (!lastButton && digitalRead(BUTTON_PIN) == LOW) {
        uint32_t pressStart = millis();
        while (digitalRead(BUTTON_PIN) == LOW) {
          feedWatchdog();
          updateBuzzer();
          updateSensorScheduled();
          if ((uint32_t)(millis() - pressStart) >= 1500) {
            aborted = true;
            break;
          }
          delay(10);
        }
        if (aborted) break;
        if (isSettled) {
          calNew[step] = static_cast<uint16_t>(getRotary());
          queueBeep(1);
          confirmed = true;
        }
      }
      delay(10);
    }

    if (aborted) break;
  }

  heaterOffNow();

  if (!aborted && (calNew[0] + 10 < calNew[1]) && (calNew[1] + 10 < calNew[2])) {
    float ct = (accelPresent && accel.temperatureAvailable()) ? accel.getTemperature() : chipTempFilt;
    calNew[3] = static_cast<uint16_t>(constrain(static_cast<int>(lroundf(ct)), 0, 100));
    if (MenuScreen(StoreItems, ARRAY_COUNT(StoreItems), 0) == 1) {
      for (uint8_t i = 0; i < CALNUM; i++) cfg.calTemp[cfg.currentTip][i] = calNew[i];
      if (!saveConfig(cfg)) showBriefMessage(TXT_SAVE_FAILED);
    }
  }

  SetTemp = savedSetTemp;
  if (ironMode != IronMode::Fault) {
    setMode(prevMode);
  }
  wakeDisplay();
}

static void DeleteTipScreen() {
  if (cfg.numberOfTips == 1) {
    MessageScreen(DeleteMessage, ARRAY_COUNT(DeleteMessage));
  } else if (MenuScreen(SureItems, ARRAY_COUNT(SureItems), 0) == 1) {
    if (cfg.currentTip == (cfg.numberOfTips - 1)) {
      cfg.currentTip--;
    } else {
      for (uint8_t i = cfg.currentTip; i < (cfg.numberOfTips - 1); i++) {
        memcpy(cfg.tipName[i], cfg.tipName[i + 1], TIPNAMELENGTH);
        memcpy(cfg.calTemp[i], cfg.calTemp[i + 1], sizeof(cfg.calTemp[0]));
      }
    }
    cfg.numberOfTips--;
  }
}

static void AddTipScreen() {
  if (cfg.numberOfTips < TIPMAX) {
    cfg.currentTip = cfg.numberOfTips++;
    strncpy(cfg.tipName[cfg.currentTip], TIPNAME, TIPNAMELENGTH - 1);
    cfg.tipName[cfg.currentTip][TIPNAMELENGTH - 1] = '\0';
    InputNameScreen();
    cfg.calTemp[cfg.currentTip][0] = TEMP200;
    cfg.calTemp[cfg.currentTip][1] = TEMP280;
    cfg.calTemp[cfg.currentTip][2] = TEMP360;
    cfg.calTemp[cfg.currentTip][3] = TEMPCHP;
  } else {
    MessageScreen(MaxTipMessage, ARRAY_COUNT(MaxTipMessage));
  }
}

static void TipScreen() {
  uint8_t selection = 0;
  bool repeat = true;
  while (repeat) {
    selection = MenuScreen(TipItems, ARRAY_COUNT(TipItems), selection);
    switch (selection) {
      case 0: ChangeTipScreen(); break;
      case 1: CalibrationScreen(); break;
      case 2: InputNameScreen(); break;
      case 3: DeleteTipScreen(); break;
      case 4: AddTipScreen(); break;
      default: repeat = false; break;
    }
  }
}

static void TempScreen() {
  uint8_t selection = 0;
  bool repeat = true;
  while (repeat) {
    selection = MenuScreen(TempItems, ARRAY_COUNT(TempItems), selection);
    switch (selection) {
      case 0:
        setRotary(TEMP_MIN, TEMP_MAX, TEMP_STEP, cfg.defaultTemp, false);
        cfg.defaultTemp = InputScreen(DefaultTempItems);
        break;
      case 1:
        setRotary(50, TEMP_MAX, TEMP_STEP, cfg.sleepTemp, false);
        cfg.sleepTemp = InputScreen(SleepTempItems);
        break;
      case 2:
        setRotary(10, 100, TEMP_STEP, cfg.boostTemp, false);
        cfg.boostTemp = static_cast<uint8_t>(InputScreen(BoostTempItems));
        break;
      default: repeat = false; break;
    }
  }
}

static void TimerScreen() {
  uint8_t selection = 0;
  bool repeat = true;
  while (repeat) {
    selection = MenuScreen(TimerItems, ARRAY_COUNT(TimerItems), selection);
    switch (selection) {
      case 0:
        setRotary(0, 600, 10, cfg.time2sleep, false);
        cfg.time2sleep = InputScreen(SleepTimerItems);
        break;
      case 1:
        setRotary(0, 60, 1, cfg.time2off, false);
        cfg.time2off = static_cast<uint8_t>(InputScreen(OffTimerItems));
        break;
      case 2:
        setRotary(0, 180, 10, cfg.timeOfBoost, false);
        cfg.timeOfBoost = static_cast<uint8_t>(InputScreen(BoostTimerItems));
        break;
      case 3:
        setRotary(0, 50, 5, cfg.wakeupThreshold, false);
        cfg.wakeupThreshold = static_cast<uint8_t>(InputScreen(WAKEUPthresholdItems));
        break;
      default: repeat = false; break;
    }
  }
}

static void usbEventCallback(void *arg, esp_event_base_t event_base, int32_t event_id, void *event_data) {
  if (event_base == ARDUINO_FIRMWARE_MSC_EVENTS) {
    switch (event_id) {
      case ARDUINO_FIRMWARE_MSC_START_EVENT: mscDisplayState = MSC_UI_START;   break;
      case ARDUINO_FIRMWARE_MSC_WRITE_EVENT: mscDisplayState = MSC_UI_WRITING; break;
      case ARDUINO_FIRMWARE_MSC_END_EVENT:   mscDisplayState = MSC_UI_END;     break;
      case ARDUINO_FIRMWARE_MSC_ERROR_EVENT: mscDisplayState = MSC_UI_ERROR;   break;
      case ARDUINO_FIRMWARE_MSC_POWER_EVENT: mscDisplayState = MSC_UI_POWER;   break;
      default: break;
    }
  }
}

static void runMscUpdate() {
  heaterOffNow();
  if (wdtEnabled) esp_task_wdt_delete(NULL);

  bool lastButton = (digitalRead(BUTTON_PIN) == LOW);
  mscDisplayState = MSC_UI_READY;
  uint8_t lastDrawn = MSC_UI_READY;

  u8g2.clearBuffer();
  u8g2.setFont(u8g2_font_ncenB08_tr);
  u8g2.drawStr(0, 10, "MSC Update");
  u8g2.drawStr(0, 28, "Click O to reboot");
  flushOled();
  delay(400);

  if (!mscEventRegistered) {
    MSC_Update.onEvent(usbEventCallback);
    mscEventRegistered = true;
  }

  if (!MSC_Update.begin()) {
    showBriefMessage("MSC Init Fail", 1500);
    if (wdtEnabled) esp_task_wdt_add(NULL);
    return;
  }

  while (true) {
    updateBuzzer();
    uint8_t cur = mscDisplayState;
    if (cur != lastDrawn) {
      lastDrawn = cur;
      const char *msg = "MSC Update";
      const char *sub = "Click O to reboot";
      switch (cur) {
        case MSC_UI_START:   msg = "MSC Start";    sub = "Do not unplug"; break;
        case MSC_UI_WRITING: msg = "MSC Updating"; sub = "Writing flash..."; break;
        case MSC_UI_END:     msg = "MSC End";      sub = "Rebooting..."; break;
        case MSC_UI_ERROR:   msg = "MSC ERROR!";   sub = "Click O to reboot"; break;
        case MSC_UI_POWER:   msg = "MSC Power";    sub = "Click O to reboot"; break;
        default: break;
      }
      u8g2.clearBuffer();
      u8g2.setFont(u8g2_font_ncenB08_tr);
      u8g2.drawStr(0, 10, msg);
      u8g2.drawStr(0, 28, sub);
      flushOled();
    }

    if (lastButton && digitalRead(BUTTON_PIN) == HIGH) {
      delay(10);
      lastButton = false;
    } else if (!lastButton && digitalRead(BUTTON_PIN) == LOW) {
      if (cur != MSC_UI_START && cur != MSC_UI_WRITING) {
        showBriefMessage(TXT_REBOOTING, 300);
        ESP.restart();
      }
    }
    delay(10);
  }
}

static void SetupScreen() {
  heaterOffNow();
  wakeDisplay();

  IronMode savedMode = ironMode;
  uint16_t savedSetTemp = SetTemp;
  uint32_t savedSleepMillis = sleepMillis;
  uint8_t selection = 0;
  bool repeat = true;

  while (repeat) {
    selection = MenuScreen(SetupItems, ARRAY_COUNT(SetupItems), selection);
    switch (selection) {
      case 0: TipScreen(); break;
      case 1: TempScreen(); break;
      case 2: TimerScreen(); break;
      case 3: cfg.mainScrType = MenuScreen(MainScreenItems, ARRAY_COUNT(MainScreenItems), cfg.mainScrType); break;
      case 4: InfoScreen(); break;
      case 5: {
        uint8_t oldVolt = cfg.voltageValue;
        cfg.voltageValue = MenuScreen(VoltageItems, ARRAY_COUNT(VoltageItems), cfg.voltageValue);
        if (oldVolt != cfg.voltageValue) {
          if (saveConfig(cfg)) {
            showBriefMessage("Switching...", 400);
            ESP.restart();
          } else {
            cfg.voltageValue = oldVolt;
            showBriefMessage(TXT_SAVE_FAILED, 1200);
          }
        }
      } break;
      case 6: {
        uint8_t oldQc = cfg.qcEnable;
        cfg.qcEnable = MenuScreen(QCItems, ARRAY_COUNT(QCItems), cfg.qcEnable);
        if (oldQc != cfg.qcEnable) {
          if (saveConfig(cfg)) {
            showBriefMessage("Switching...", 400);
            ESP.restart();
          } else {
            cfg.qcEnable = oldQc;
            showBriefMessage(TXT_SAVE_FAILED, 1200);
          }
        }
      } break;
      case 7: cfg.beepEnable = MenuScreen(BuzzerItems, ARRAY_COUNT(BuzzerItems), cfg.beepEnable); break;
      case 8:
        if (MenuScreen(DefaultItems, ARRAY_COUNT(DefaultItems), 0) == 1) {
          if (resetDefaultConfig()) {
            showBriefMessage(TXT_RESETTING, 400);
            ESP.restart();
          } else {
            showBriefMessage(TXT_SAVE_FAILED, 1200);
          }
        }
        break;
      case 9: runMscUpdate(); break;
      case 10:
        cfg.handSide = (cfg.handSide == 0) ? 1 : 0;
        u8g2.setDisplayRotation(cfg.handSide ? U8G2_R3 : U8G2_R1);
        break;
      default: repeat = false; break;
    }
  }

  if (!saveConfig(cfg)) {
    showBriefMessage(TXT_SAVE_FAILED, 1000);
  }

  // Preserve Sleep / Off / Lock / Fault across Setup; enforce expired time2off
  SetTemp = savedSetTemp;
  setRotary(TEMP_MIN, TEMP_MAX, TEMP_STEP, SetTemp, false);
  sleepMillis = savedSleepMillis;
  if (ironMode != IronMode::Fault) {
    if (savedMode == IronMode::Active || savedMode == IronMode::Boost || savedMode == IronMode::Sleep) {
      if (cfg.time2off > 0 && (((millis() - sleepMillis) / 60000UL) >= cfg.time2off)) {
        setMode(IronMode::Off);
      } else {
        setMode(savedMode);
      }
    } else {
      setMode(savedMode);
    }
  }
  wakeDisplay();
  handleMoved = false;
  if (ironMode == IronMode::Sleep) u8g2.setContrast(OLED_SLEEP_CONTRAST);
  forceScreenRedraw = true;
}

// ---------------------------------------------------------------------------
// Arduino Entry Points
// ---------------------------------------------------------------------------
void setup() {
  // 1. Immediate heater cutoff before any peripheral init
  pinMode(CONTROL_PIN, OUTPUT);
  digitalWrite(CONTROL_PIN, HEATER_OFF);

  pinMode(BUTTON_PIN, INPUT_PULLUP);
  pinMode(BUTTON_P_PIN, INPUT_PULLUP);
  pinMode(BUTTON_N_PIN, INPUT_PULLUP);

  Serial.begin(115200);
  Serial.setTxTimeoutMs(0);

  // 2. Separate LEDC timers: Ch 0 (Timer 0, 4 kHz) buzzer, Ch 2 (Timer 1, 200 Hz) heater
  ledcSetup(BUZZER_CHANNEL, BUZZER_FREQ, 8);
  ledcAttachPin(BUZZER_PIN, BUZZER_CHANNEL);
  ledcWrite(BUZZER_CHANNEL, 0);

  ledcSetup(CONTROL_CHANNEL, CONTROL_FREQ, CONTROL_RES);
  ledcAttachPin(CONTROL_PIN, CONTROL_CHANNEL);
  ledcReady = true;
  heaterOffNow();

  // 3. Bring up OLED early so boot/EEPROM errors are visible
  Wire.begin();
  Wire.setClock(400000);
  Wire.setTimeOut(50);
  u8g2.setBusClock(400000);
  u8g2.begin();
  u8g2.sendF("ca", 0xa8, 0x3f);
  u8g2.setContrast(255);
  u8g2.enableUTF8Print();
  u8g2.setDisplayRotation(DEFAULT_HAND_SIDE ? U8G2_R3 : U8G2_R1);

  // 4. Load / auto-migrate EEPROM (v500 -> v540 CRC32 Config)
  if (!init_EEPROM()) {
    showBriefMessage("EEPROM Fail!", 0);
    while (true) { delay(1000); }
  }

  bool bootResetHeld = (digitalRead(BUTTON_P_PIN) == LOW &&
                        digitalRead(BUTTON_N_PIN) == LOW &&
                        digitalRead(BUTTON_PIN) == HIGH);
  if (bootResetHeld) {
    if (!resetDefaultConfig()) {
      showBriefMessage("Reset Fail!", 0);
      while (true) { delay(1000); }
    }
    btnNWaitRelease = true;
    btnPWaitRelease = true;
  }

  if (!loadConfig()) {
    showBriefMessage("Config Fail!", 0);
    while (true) { delay(1000); }
  }

  // 5. Apply saved OLED orientation and draw minimal DEXTER splash
  u8g2.setDisplayRotation(cfg.handSide ? U8G2_R3 : U8G2_R1);
  u8g2.clearBuffer();
  u8g2.setFont(u8g2_font_logisoso24_tr);
  u8g2.setFontPosCenter();
  u8g2.drawUTF8((128 - u8g2.getUTF8Width("DEXTER")) / 2, 32 + SCREEN_OFFSET, "DEXTER");
  flushOled();

  // 6. One-time ADC calibration (6x faster than ESP32AnalogRead)
  analogReadResolution(13);
  analogSetAttenuation(ADC_11db);
  esp_adc_cal_characterize(ADC_UNIT_1, ADC_ATTEN_DB_11, ADC_WIDTH_BIT_13, 1100, &adcChars);

  // 7. Glitch-free USB-PD / QC3.0 handshake
  applyPowerNegotiation();

  // 8. Initialize LIS2DH12 at 50 Hz (matches 20 Hz sensor loop + smooth Level HUD)
  accelPresent = accel.begin();
  if (accelPresent) {
    accel.setDataRate(LIS2DH12_ODR_50Hz);
    if (accel.temperatureAvailable()) chipTempFilt = accel.getTemperature();
  } else {
    Serial.println("Accelerometer not detected.");
  }

  // 9. Hold splash while supply rails settle
  uint32_t tSplash = millis();
  while ((uint32_t)(millis() - tSplash) < 600) {
    updateBuzzer();
    delay(10);
  }

  // 10. Initial settled supply voltage & tip detection (unified >= threshold)
  Vin = getVIN();
  SetTemp = cfg.defaultTemp;
  float initAdcMv = readDenoiseSensorMv();
  float initRaw = constrain(0.5378f * initAdcMv + 6.3959f, 20.0f, 1000.0f);
  float bootThresh = (Vin < 7000) ? OPEN_THRESH_5V : OPEN_THRESH_PD;

  ControlRaw = DisplayRaw = initRaw;
  if (initRaw >= bootThresh) {
    TipIsPresent = false;
    ControlTemp = DisplayTemp = 999.0f;
    ShowTemp = 999;
  } else {
    TipIsPresent = true;
    ControlTemp = DisplayTemp = rawToTemp(initRaw);
    ShowTemp = static_cast<uint16_t>(lroundf(fmaxf(0.0f, DisplayTemp)));
  }

  a0 = digitalRead(BUTTON_N_PIN);
  b0 = digitalRead(BUTTON_P_PIN);
  c0 = digitalRead(BUTTON_PIN);
  resetButtonRepeat();
  setRotary(TEMP_MIN, TEMP_MAX, TEMP_STEP, SetTemp, false);

  uint32_t now = millis();
  sleepMillis = offMillis = lockMillis = lastSensorMs = lastChipTempMs = now;

  setMode(IronMode::Lock);
  MainScreen();
  queueBeep(2);

  if (esp_task_wdt_init(5, true) == ESP_OK && esp_task_wdt_add(NULL) == ESP_OK) {
    wdtEnabled = true;
  }

  Serial.printf("PTS200 %s Ready | cfg=v%u Vin=%umV adc=%.1fmV raw=%.1f tip=%d imu=%d hand=%u volt=%u tips=%u cur=%u\n",
                VERSION, VERSION_NUM, Vin, initAdcMv, initRaw,
                TipIsPresent ? 1 : 0, accelPresent ? 1 : 0,
                cfg.handSide, cfg.voltageValue, cfg.numberOfTips, cfg.currentTip);
}

void loop() {
  feedWatchdog();
  updateBuzzer();

  // Fail-safe heater cutoff if control cadence ever stalls > 150 ms
  if (isHeatingMode(ironMode) && (uint32_t)(millis() - lastSensorMs) > 150) {
    heaterOffNow();
  }

  ROTARYCheck();
  SLEEPCheck();
  updateSensorScheduled();

  if (tipChangePending) {
    tipChangePending = false;
    heaterOffNow();
    queueBeep(1);
    wakeDisplay();
    ChangeTipScreen();
    handleMoved = true;
    forceScreenRedraw = true;
    c0 = digitalRead(BUTTON_PIN);
    setRotary(TEMP_MIN, TEMP_MAX, TEMP_STEP, SetTemp, false);
  }

  if (!oledPowerSaved) {
    if (levelHud) {
      uint32_t now = millis();
      if ((uint32_t)(now - lastLevelMs) >= 50) {
        lastLevelMs = now;
        LevelScreen();
      }
    } else {
      MainScreen();
    }
  }
  delay(1);
}
