#ifndef LANGUAGES_H
#define LANGUAGES_H

#include <Arduino.h>

const char *const SetupItems[] = {
  "Setup",
  "Tip",
  "Temp",
  "Timer",
  "Display",
  "Info",
  "Voltage",
  "QC3.0",
  "Buzzer",
  "Reset Config",
  "Update FW",
  "L/R Hand",
  "Back"
};

const char *const TipItems[] = {
  "Tip",
  "Select Tip",
  "Calibrate",
  "Edit Name",
  "Delete Tip",
  "Add Tip",
  "Back"
};

const char *const TempItems[] = {
  "Temp",
  "Default Temp",
  "Sleep Temp",
  "Boost Temp",
  "Back"
};

const char *const TimerItems[] = {
  "Timer",
  "Sleep Timer",
  "Off Timer",
  "Boost Timer",
  "Sensitivity",
  "Back"
};

const char *const MainScreenItems[] = {
  "Display",
  "Simple",
  "Detailed"
};

const char *const StoreItems[] = {
  "Save Cal?",
  "No",
  "Yes"
};

const char *const DefaultItems[] = {
  "Reset Config?",
  "No",
  "Yes"
};

const char *const SureItems[] = {
  "Are you sure?",
  "No",
  "Yes"
};

const char *const VoltageItems[] = {
  "Voltage",
  "9V",
  "12V",
  "15V",
  "20V (3A)",
  "20V (5A)"
};

const char *const QCItems[] = {
  "QC3.0",
  "Disable",
  "Enable"
};

const char *const BuzzerItems[] = {
  "Buzzer",
  "Disable",
  "Enable"
};

const char *const DefaultTempItems[] = {"Default Temp", "C"};
const char *const SleepTempItems[]   = {"Sleep Temp", "C"};
const char *const BoostTempItems[]   = {"Boost Temp", "C"};
const char *const SleepTimerItems[]  = {"Sleep Timer", "s"};
const char *const WAKEUPthresholdItems[] = {"Sensitivity", " "};
const char *const OffTimerItems[]    = {"Off Timer", "m"};
const char *const BoostTimerItems[]  = {"Boost Timer", "s"};

const char *const DeleteMessage[] = {
  "Cannot delete!",
  "At least 1 tip",
  "must exist."
};

const char *const MaxTipMessage[] = {
  "Cannot add!",
  "Max tip count",
  "reached."
};

static constexpr const char *TXT_SET_TEMP       = "Set:";
static constexpr const char *TXT_ERROR          = "ERROR";
static constexpr const char *TXT_OFF            = "OFF";
static constexpr const char *TXT_SLEEP          = "SLEEP";
static constexpr const char *TXT_BOOST          = "BOOST";
static constexpr const char *TXT_WORKY          = "READY";
static constexpr const char *TXT_ON             = "HEATING";
static constexpr const char *TXT_HOLD           = "HOLD";
static constexpr const char *TXT_FAULT          = "FAULT";
static constexpr const char *TXT_SHORT          = "SHORT";
static constexpr const char *TXT_RUNAWAY        = "RUNAWAY";
static constexpr const char *TXT_OVERTEMP       = "OVERTEMP";
static constexpr const char *TXT_I2C_ERR        = "I2C ERR";
static constexpr const char *TXT_NO_IMU         = "NO IMU";
static constexpr const char *TXT_DEACTIVATED    = "Disabled";
static constexpr const char *TXT_TEMP           = "Temp: ";
static constexpr const char *TXT_VOLTAGE        = "Voltage: ";
static constexpr const char *TXT_VERSION        = "Ver: ";
static constexpr const char *TXT_SELECT_TIP     = "Select Tip:";
static constexpr const char *TXT_CALIBRATE      = "Calibrate:";
static constexpr const char *TXT_STEP           = "Step ";
static constexpr const char *TXT_SET_MEASURED   = "Set Measured:";
static constexpr const char *TXT_S_TEMP         = "Temp: ";
static constexpr const char *TXT_RAW_ADC        = "ADC: ";
static constexpr const char *TXT_WAIT_PLS       = "Please wait...";
static constexpr const char *TXT_ENTER_TIP_NAME = "Enter Name:";
static constexpr const char *TXT_SAVE_FAILED    = "Save Failed";
static constexpr const char *TXT_REBOOTING      = "Rebooting...";
static constexpr const char *TXT_RESETTING      = "Resetting...";

#endif // LANGUAGES_H
