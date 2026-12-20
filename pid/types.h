//------------------------------------------------------------------
// Types shared between the sketch files
//------------------------------------------------------------------
#pragma once
#include <Arduino.h>

enum OperatingState : uint8_t {
  SPLASH, NAV, RUN, SETP, COOK_TIMER, TUNE_P, TUNE_I, TUNE_D, AUTO,
  CYCLE_TIME, DIRECTION, DRY_RUN, TEMP_LIMIT, CALIBRATE, CAL_POINT, PROFILE, SAVE_PROGRAM, MESSAGE, FAULT
};

enum FaultReason : uint8_t { FAULT_SENSOR, FAULT_OVERTEMP, FAULT_UNDERTEMP, FAULT_NO_EFFECT, FAULT_WATCHDOG };

enum AutotuneResult : uint8_t { ATUNE_OK, ATUNE_TIMEOUT, ATUNE_RUNAWAY, ATUNE_INVALID };

enum CalibrationResult : uint8_t { CAL_OK, CAL_TOO_CLOSE, CAL_BAD_GAIN, CAL_BAD_REF };

enum CustomChar : uint8_t { CHAR_DEGREE = 0, CHAR_HEART, CHAR_ARROW, CHAR_HEAT, CHAR_COOL, CHAR_COUNT };

// Two point calibration: for each point the raw sensor reading and the true (reference) temperature.
// With one point the reading is shifted (offset), with two points offset and gain are corrected:
//   Input = rawTemperature * calGain + calOffset
const uint8_t CAL_LOW = 1;
const uint8_t CAL_HIGH = 2;

struct Calibration {
  uint8_t points;  // CAL_LOW | CAL_HIGH: which points are set
  float lowRaw;
  float lowRef;
  float highRaw;
  float highRef;
};

// prototypes the Arduino IDE does not reliably generate (function pointer / reference parameters)
void showMessage(void (*draw)(), OperatingState next, unsigned long timeoutMs);
CalibrationResult computeCalibration(const Calibration &c, double *gain, double *offset);

// One program slot: everything that belongs to a setup (pot, fridge, ...), not the target temperature
// and not the cook timer.
// PID values are in % output per °C (Ki per second, Kd in seconds).
struct Profile {
  float kp;
  float ki;
  float kd;
  uint8_t direction;      // DIRECT = heating, REVERSE = cooling
  uint8_t sensorType;     // reserved for future probes, 0 = DS18B20
  Calibration cal;
  uint16_t noEffectMinutes;  // dry run check: time window, 0 = off
  float noEffectMinChange;   // dry run check: minimum temperature change in that time
  float tempLimit;           // relative to the setpoint: > 0 upper limit, < 0 lower limit, 0 = off
  uint16_t cycleTenths;      // relay cycle time in 0.1 s
};

// layout version 5 (before the cycle time), migrated on the first start
struct ProfileV5 {
  float kp;
  float ki;
  float kd;
  uint8_t direction;
  uint8_t sensorType;
  Calibration cal;
  uint16_t noEffectMinutes;
  float noEffectMinChange;
  float tempLimit;
};

bool profileStored(const Profile &p);
