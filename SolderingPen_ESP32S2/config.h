#ifndef CONFIG_H
#define CONFIG_H

// Firmware version
#define VERSION             "v5.4.0"
#define VERSION_NUM         540
#define LEGACY_VERSION_NUM  500

// Accelerometer / IMU Type (PTS200 uses LIS2DH12)
#define LIS

// Type of MOSFET
#define P_MOSFET // P_MOSFET or N_MOSFET

// Type of OLED Controller (SH1107 64x128 rotated to 128x64)
#define SH1107
#define OLED_I2C_ADDR       0x3C
#define SCREEN_OFFSET       2
#define OLED_SLEEP_CONTRAST 20

// Button timing
#define BUTTON_DELAY        5

// Pins
#define SENSOR_PIN          1     // tip temperature sense (ADC1_CH0)
#define VIN_PIN             6     // input voltage sense (ADC1_CH5)
#define BUZZER_PIN          3     // piezo buzzer
#define BUZZER_CHANNEL      0     // LEDC Timer 0 (separate from heater Ch 2 / Timer 1)
#define BUZZER_FREQ         4000  // 4 kHz piezo tone
#define BUTTON_PIN          0     // center button
#define BUTTON_P_PIN        4     // physical '+' button
#define BUTTON_N_PIN        2     // physical '-' button
#define CONTROL_PIN         5     // heater MOSFET PWM control
#define CONTROL_CHANNEL     2     // LEDC Timer 1
#define CONTROL_FREQ        200   // 200 Hz PWM
#define CONTROL_RES         8     // 8-bit PWM resolution

#define PD_CFG_0            16
#define PD_CFG_1            17
#define PD_CFG_2            18

// Temperature Controls (C)
#define TEMP_MIN            50
#define TEMP_MAX            450
#define TEMP_DEFAULT        260
#define TEMP_SLEEP          150
#define TEMP_BOOST          50
#define TEMP_STEP           10
#define MAX_SAFE_TEMP       480.0f

// Power Limits (duty cycle caps out of 255)
#define POWER_LIMIT_15      225   // ~88% duty (~50W on 15V, 4 ohm tip)
#define POWER_LIMIT_20      220   // Safety cap for 20V 5A
#define POWER_LIMIT_20_2    120   // Safety cap for 20V 3A (and over-voltage mismatch guard)

// Default Tip Calibration Points
#define TEMP200             200
#define TEMP280             280
#define TEMP360             360
#define TEMPCHP             35
#define CALNUM              4
#define TIPMAX              8
#define TIPNAMELENGTH       6
#define TIPNAME             "PTS  "

// Default Timers (0 = disabled)
#define TIME2SLEEP          60    // seconds to sleep
#define TIME2OFF            5     // minutes to heater cutoff
#define TIMEOFBOOST         60    // boost duration in seconds
#define WAKEUP_THRESHOLD    10    // motion sensitivity (0 = disabled)

// Measured Control, Sensing & IMU Constants (Phase 0 bench verified)
#define TIME2SETTLE         5000  // 5 ms post-ledc_stop OpAmp filter discharge
#define SHORT_ADC_MV        8.0f  // Dead-short ADC fault threshold (cold tip ~37 mV)
#define OPEN_THRESH_5V      340.0f // 5V USB open-circuit (~369 measured, allows 260+50 Boost)
#define OPEN_THRESH_PD      470.0f // Fast-charger open-circuit threshold
#define ACCEL_BLANK_MS      500   // Post-beep blanking (ringing settles <= 204 by 500 ms)
#define CONTROL_SMOOTH      0.40f // Fast control EMA at 20 Hz
#define DISPLAY_SMOOTH      0.15f // Calm display EMA at 20 Hz
#define PI_KP               8.0f  // Direct-duty PI proportional gain
#define PI_KI               1.2f  // Direct-duty PI integral gain (dt = 0.05 s)

#define BEEP_ENABLE         true
#define VOLTAGE_VALUE       2     // Default: 15V
#define QC_ENABLE           false
#define MAINSCREEN          1     // 0: Simple, 1: Detailed

// MOSFET Control Definitions
#if defined(P_MOSFET)
#define HEATER_ON           255
#define HEATER_OFF          0
#define HEATER_IDLE_LEVEL   0
#elif defined(N_MOSFET)
#define HEATER_ON           0
#define HEATER_OFF          255
#define HEATER_IDLE_LEVEL   1
#else
#error Wrong MOSFET type!
#endif

// System Defaults
#define DEFAULT_HAND_SIDE   1

#endif // CONFIG_H
