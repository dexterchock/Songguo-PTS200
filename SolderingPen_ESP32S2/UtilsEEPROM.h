#ifndef UTILS_EEPROM_H
#define UTILS_EEPROM_H

#include <Arduino.h>
#include <EEPROM.h>
#include <stddef.h>
#include <string.h>

#pragma pack(push, 1)
struct Config {
  uint32_t magic;
  uint16_t defaultTemp;
  uint16_t sleepTemp;
  uint8_t  boostTemp;
  uint16_t time2sleep;
  uint8_t  time2off;
  uint8_t  timeOfBoost;
  uint8_t  mainScrType;
  uint8_t  beepEnable;
  uint8_t  voltageValue;
  uint8_t  qcEnable;
  uint8_t  wakeupThreshold;
  uint8_t  currentTip;
  uint8_t  numberOfTips;
  uint8_t  handSide;
  char     tipName[TIPMAX][TIPNAMELENGTH];
  uint16_t calTemp[TIPMAX][CALNUM];
  uint32_t crc32;
};
#pragma pack(pop)

// Legacy v500 byte layout offsets for automatic upgrade migration
namespace LegacyV500 {
  constexpr size_t ADDR_INIT_FLAG        = 0;
  constexpr size_t ADDR_DEFAULT_TEMP     = 4;
  constexpr size_t ADDR_SLEEP_TEMP       = 6;
  constexpr size_t ADDR_BOOST_TEMP       = 8;
  constexpr size_t ADDR_TIME_2_SLEEP     = 9;
  constexpr size_t ADDR_TIME_2_OFF       = 11;
  constexpr size_t ADDR_TIME_OF_BOOST    = 12;
  constexpr size_t ADDR_MAIN_SCREEN      = 13;
  constexpr size_t ADDR_BEEP_ENABLE      = 15;
  constexpr size_t ADDR_VOLTAGE_VALUE    = 16;
  constexpr size_t ADDR_QC_ENABLE        = 17;
  constexpr size_t ADDR_WAKEUP_THRESHOLD = 18;
  constexpr size_t ADDR_CURRENT_TIP      = 19;
  constexpr size_t ADDR_NUMBER_OF_TIPS   = 20;
  constexpr size_t ADDR_TIP_NAME         = 21;
  constexpr size_t ADDR_CAL_TEMP         = 21 + (TIPNAMELENGTH * TIPMAX);
  constexpr size_t ADDR_HAND_SIDE        = ADDR_CAL_TEMP + (2 * CALNUM * TIPMAX) + 1;
  constexpr size_t MIN_SIZE              = ADDR_HAND_SIDE + 1;
}

static Config cfg;
static Config savedCfg;
static bool savedCfgValid = false;

static uint32_t computeConfigCrc(const Config &c) {
  const uint8_t *bytes = reinterpret_cast<const uint8_t *>(&c);
  const size_t len = offsetof(Config, crc32);
  uint32_t crc = 0xFFFFFFFFUL;
  for (size_t i = 0; i < len; i++) {
    crc ^= bytes[i];
    for (uint8_t b = 0; b < 8; b++) {
      crc = (crc & 1UL) ? ((crc >> 1) ^ 0xEDB88320UL) : (crc >> 1);
    }
  }
  return ~crc;
}

static void fillDefaultConfig(Config &c) {
  memset(&c, 0, sizeof(c));
  c.magic           = VERSION_NUM;
  c.defaultTemp     = TEMP_DEFAULT;
  c.sleepTemp       = TEMP_SLEEP;
  c.boostTemp       = TEMP_BOOST;
  c.time2sleep      = TIME2SLEEP;
  c.time2off        = TIME2OFF;
  c.timeOfBoost     = TIMEOFBOOST;
  c.mainScrType     = MAINSCREEN;
  c.beepEnable      = BEEP_ENABLE ? 1 : 0;
  c.voltageValue    = VOLTAGE_VALUE;
  c.qcEnable        = QC_ENABLE ? 1 : 0;
  c.wakeupThreshold = WAKEUP_THRESHOLD;
  c.currentTip      = 0;
  c.numberOfTips    = 1;
  c.handSide        = DEFAULT_HAND_SIDE;
  for (uint8_t i = 0; i < TIPMAX; i++) {
    strncpy(c.tipName[i], TIPNAME, TIPNAMELENGTH - 1);
    c.tipName[i][TIPNAMELENGTH - 1] = '\0';
    c.calTemp[i][0] = TEMP200;
    c.calTemp[i][1] = TEMP280;
    c.calTemp[i][2] = TEMP360;
    c.calTemp[i][3] = TEMPCHP;
  }
  c.crc32 = computeConfigCrc(c);
}

static bool sanitizeConfig(Config &c) {
  bool repaired = false;

  if (c.defaultTemp < TEMP_MIN || c.defaultTemp > TEMP_MAX) { c.defaultTemp = TEMP_DEFAULT; repaired = true; }
  if (c.sleepTemp < 50 || c.sleepTemp > TEMP_MAX)           { c.sleepTemp = TEMP_SLEEP; repaired = true; }
  if (c.boostTemp < 10 || c.boostTemp > 100)                { c.boostTemp = TEMP_BOOST; repaired = true; }
  if (c.time2sleep > 600)                                   { c.time2sleep = TIME2SLEEP; repaired = true; }
  if (c.time2off > 60)                                      { c.time2off = TIME2OFF; repaired = true; }
  if (c.timeOfBoost > 180)                                  { c.timeOfBoost = TIMEOFBOOST; repaired = true; }
  if (c.mainScrType > 1)                                    { c.mainScrType = MAINSCREEN; repaired = true; }
  if (c.beepEnable > 1)                                     { c.beepEnable = BEEP_ENABLE ? 1 : 0; repaired = true; }
  if (c.voltageValue > 4)                                   { c.voltageValue = VOLTAGE_VALUE; repaired = true; }
  if (c.qcEnable > 1)                                       { c.qcEnable = QC_ENABLE ? 1 : 0; repaired = true; }
  if (c.wakeupThreshold > 50)                               { c.wakeupThreshold = WAKEUP_THRESHOLD; repaired = true; }
  if (c.numberOfTips == 0 || c.numberOfTips > TIPMAX)       { c.numberOfTips = 1; repaired = true; }
  if (c.currentTip >= c.numberOfTips)                       { c.currentTip = 0; repaired = true; }
  if (c.handSide > 1)                                       { c.handSide = DEFAULT_HAND_SIDE; repaired = true; }

  for (uint8_t i = 0; i < TIPMAX; i++) {
    if (c.tipName[i][TIPNAMELENGTH - 1] != '\0') {
      c.tipName[i][TIPNAMELENGTH - 1] = '\0';
      repaired = true;
    }
    if (i < c.numberOfTips) {
      for (uint8_t j = 0; j < TIPNAMELENGTH - 1; j++) {
        uint8_t ch = static_cast<uint8_t>(c.tipName[i][j]);
        if (ch != 0 && (ch < 32 || ch > 95)) {
          c.tipName[i][j] = ' ';
          repaired = true;
        }
      }
      if (c.calTemp[i][0] < 100 || c.calTemp[i][0] > 500 ||
          c.calTemp[i][1] < 100 || c.calTemp[i][1] > 500 ||
          c.calTemp[i][2] < 100 || c.calTemp[i][2] > 500 ||
          c.calTemp[i][0] + 10 >= c.calTemp[i][1] ||
          c.calTemp[i][1] + 10 >= c.calTemp[i][2]) {
        c.calTemp[i][0] = TEMP200;
        c.calTemp[i][1] = TEMP280;
        c.calTemp[i][2] = TEMP360;
        c.calTemp[i][3] = TEMPCHP;
        repaired = true;
      }
      if (c.calTemp[i][3] > 100) {
        c.calTemp[i][3] = TEMPCHP;
        repaired = true;
      }
    }
  }
  return repaired;
}

static bool init_EEPROM() {
  const size_t size = (sizeof(Config) > LegacyV500::MIN_SIZE) ? sizeof(Config) : LegacyV500::MIN_SIZE;
  if (!EEPROM.begin(size)) {
    Serial.println("EEPROM begin failed");
    return false;
  }
  return true;
}

static bool saveConfig(const Config &next) {
  Config staged = next;
  staged.magic = VERSION_NUM;
  staged.crc32 = computeConfigCrc(staged);

  if (savedCfgValid && memcmp(&staged, &savedCfg, sizeof(Config)) == 0) {
    cfg = staged;
    return true;
  }

  EEPROM.put(0, staged);
  if (!EEPROM.commit()) {
    Serial.println("EEPROM commit failed");
    return false;
  }

  cfg = staged;
  savedCfg = staged;
  savedCfgValid = true;
  Serial.println("EEPROM saved");
  return true;
}

static bool resetDefaultConfig() {
  Config def;
  fillDefaultConfig(def);
  savedCfgValid = false;
  return saveConfig(def);
}

static bool loadConfig() {
  uint32_t head = EEPROM.readUInt(LegacyV500::ADDR_INIT_FLAG);

  if (head == VERSION_NUM) {
    Config tmp;
    EEPROM.get(0, tmp);
    if (tmp.crc32 == computeConfigCrc(tmp)) {
      bool repaired = sanitizeConfig(tmp);
      cfg = tmp;
      savedCfg = tmp;
      savedCfgValid = true;
      if (repaired) {
        Serial.println("EEPROM sanitized and repaired");
        return saveConfig(cfg);
      }
      Serial.println("EEPROM v540 OK");
      return true;
    }
    Serial.println("EEPROM CRC mismatch; resetting to defaults");
    return resetDefaultConfig();
  }

  if (head == LEGACY_VERSION_NUM) {
    Config mig;
    fillDefaultConfig(mig);
    mig.defaultTemp     = EEPROM.readUShort(LegacyV500::ADDR_DEFAULT_TEMP);
    mig.sleepTemp       = EEPROM.readUShort(LegacyV500::ADDR_SLEEP_TEMP);
    mig.boostTemp       = EEPROM.readUChar(LegacyV500::ADDR_BOOST_TEMP);
    mig.time2sleep      = EEPROM.readUShort(LegacyV500::ADDR_TIME_2_SLEEP);
    mig.time2off        = EEPROM.readUChar(LegacyV500::ADDR_TIME_2_OFF);
    mig.timeOfBoost     = EEPROM.readUChar(LegacyV500::ADDR_TIME_OF_BOOST);
    mig.mainScrType     = EEPROM.readUChar(LegacyV500::ADDR_MAIN_SCREEN);
    mig.beepEnable      = EEPROM.readUChar(LegacyV500::ADDR_BEEP_ENABLE);
    mig.voltageValue    = EEPROM.readUChar(LegacyV500::ADDR_VOLTAGE_VALUE);
    mig.qcEnable        = EEPROM.readUChar(LegacyV500::ADDR_QC_ENABLE);
    mig.wakeupThreshold = EEPROM.readUChar(LegacyV500::ADDR_WAKEUP_THRESHOLD);
    mig.currentTip      = EEPROM.readUChar(LegacyV500::ADDR_CURRENT_TIP);
    mig.numberOfTips    = EEPROM.readUChar(LegacyV500::ADDR_NUMBER_OF_TIPS);
    mig.handSide        = EEPROM.readUChar(LegacyV500::ADDR_HAND_SIDE);

    uint8_t count = (mig.numberOfTips >= 1 && mig.numberOfTips <= TIPMAX) ? mig.numberOfTips : 1;
    for (uint8_t i = 0; i < count; i++) {
      memset(mig.tipName[i], 0, TIPNAMELENGTH);
      EEPROM.readBytes(LegacyV500::ADDR_TIP_NAME + i * TIPNAMELENGTH, mig.tipName[i], TIPNAMELENGTH);
      mig.tipName[i][TIPNAMELENGTH - 1] = '\0';
      for (uint8_t j = 0; j < CALNUM; j++) {
        mig.calTemp[i][j] = EEPROM.readUShort(LegacyV500::ADDR_CAL_TEMP + i * 2 * CALNUM + j * 2);
      }
    }

    sanitizeConfig(mig);
    savedCfgValid = false;
    if (saveConfig(mig)) {
      Serial.println("Migrated v500 EEPROM to v540");
      return true;
    }
    Serial.println("Failed migrating v500 EEPROM");
    return false;
  }

  Serial.println("EEPROM uninitialized; writing defaults");
  return resetDefaultConfig();
}

#endif // UTILS_EEPROM_H
