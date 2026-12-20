//------------------------------------------------------------------
// Settings - everything that may need adjusting for your hardware
//------------------------------------------------------------------
#pragma once

// ************************************************
// Pins
// ************************************************
#define PIN_RELAY     10
#define PIN_ENCODER1  2   // must be an interrupt pin
#define PIN_ENCODER2  3   // must be an interrupt pin
#define PIN_BUTTON    4   // encoder push button, HIGH when not pressed
#define PIN_ONE_WIRE  8   // DS18B20, exactly one sensor on the bus

#define LCD_ADDRESS   0x27  // see jumpers on the I2C backpack

// program slots in EEPROM ("Load program" / "Save program"), at most 20 fit.
// A program holds all settings except the target temperature and the cook timer.
const uint8_t numProfiles = 10;

// ************************************************
// Serial log
// ************************************************
// CSV every logIntervalMs: temperature, output %, setpoint
// 0 saves about 1.5 KB flash and 180 bytes RAM
#define ENABLE_SERIAL_LOG 1
const unsigned long logIntervalMs = 10000;

// ************************************************
// Output (time proportional relay control)
// ************************************************
// The PID output 0..100 % is turned into an on time per cycle: 40 % of a 10 s cycle = 4 s on, 6 s off.
// The cycle time is set per program in the menu ("Cycle time"):
//   short (1-2 s) for fast setups with an SSR, e.g. a small water bath
//   long (30 s and more) for slow setups, e.g. a fan heater for a big room, or a mechanical relay
// In tenths of a second: 0.1 s steps up to 2 s, 0.5 s steps up to 10 s, 5 s steps up to 1 min, then 15 s steps.
const uint16_t defaultCycleTenths = 20;     // 2.0 s, for new programs
const uint16_t minCycleTenths = 5;          // 0.5 s
const uint16_t maxCycleTenths = 3000;       // 5 min
// Shorter pulses are skipped: at least one mains period (20 ms) for the SSR, and at least 1 % of the cycle,
// so a long cycle doesn't click a relay for a few milliseconds.
const unsigned int minPulseMs = 20;

// ************************************************
// PID
// ************************************************
const unsigned int pidSampleTimeMs = 1000;
// 1 = "proportional on measurement": hardly any overshoot when heating up (recommended)
// 0 = classic "proportional on error"
#ifndef PID_PROPORTIONAL_ON_MEASUREMENT
#define PID_PROPORTIONAL_ON_MEASUREMENT 1
#endif

// ************************************************
// Temperature sensor
// ************************************************
// Exponential moving average to smooth noisy readings.
// 1.0 = no filtering, smaller = smoother but slower. A new reading arrives every 760 ms.
const float filterAlpha = 0.3;
const unsigned long sensorConversionMs = 760;  // 12 bit conversion takes up to 750 ms
const unsigned long sensorTimeoutMs = 3000;    // no valid reading for this long => sensor error

// ************************************************
// Safety
// ************************************************
// Dry run check ("no temperature change"): the output runs at more than noEffectPowerPercent for
// the set time, but the temperature changed less than the set minimum => relay off.
// Catches a probe lying outside the water or a broken heater.
// Time and minimum change are set per profile in the menu ("Dry run check", time 0 = off),
// these are the defaults for new profiles.
const float noEffectPowerPercent = 80;
const uint16_t defaultNoEffectMinutes = 10;
const float defaultNoEffectMinChange = 1.0;
const uint16_t noEffectStepMinutes = 5;
const uint16_t noEffectMaxMinutes = 600;   // 10 hours
const float noEffectMaxChange = 10;

// Temperature limit, set per profile in the menu ("Temp. limit"), relative to the setpoint:
//   positive, e.g. +10: relay off when the temperature is more than 10 °C ABOVE the setpoint (heating)
//   negative, e.g. -3:  relay off when the temperature is more than 3 °C BELOW the setpoint (cooling)
//   0: off
// Does NOT protect against a shorted SSR - use a thermal fuse or a thermostat in series to the heater for that.
const float defaultTempLimit = 10;   // for new profiles
const float tempLimitIncrement = 0.5;
const float tempLimitMax = 50;

// ************************************************
// Autotune (relay method)
// ************************************************
// The output is switched fully on/off around the setpoint, the oscillation gives the PID values.
const float aTuneHysteresis = 0.2;                                   // °C around the setpoint
const uint8_t aTuneMinCycles = 3;                                    // oscillations needed for a result
const uint8_t aTuneMaxCycles = 10;                                   // stop and use the last ones after this many
const unsigned long aTuneTimeoutMs = 3UL * 60UL * 60UL * 1000UL;    // give up after 3 hours
const float aTuneMaxDeviation = 10;                                  // °C away from the setpoint => abort
// tuning rule: 0 Ziegler-Nichols PID, 1 Tyreus-Luyben PI, 2 Tyreus-Luyben PID,
//              3 Ziegler-Nichols "no overshoot" PID, 4 Ziegler-Nichols PI
// In simulations of three different water baths, 4 together with proportional on measurement was best:
// no overshoot, fastest heat up, smallest error. The D part only amplifies the sensor noise.
#ifndef ATUNE_RULE
#define ATUNE_RULE 4
#endif

// ************************************************
// Sensor calibration
// ************************************************
const float calMaxDeviation = 5;        // °C between reading and reference, the DS18B20 is specified to +/- 2 °C
const float calMinDistance = 20;        // °C between the two points, closer points give an inaccurate gain
const float calMaxGainError = 0.05;     // the DS18B20 gain error is tiny, more than 5 % means a wrong reference value
const float calStableBand = 0.1;        // °C
const unsigned long calStableMs = 30000; // reading must stay within the band this long to count as stable

// ************************************************
// Cook timer
// ************************************************
const float timerStartBand = 0.5;       // the timer starts when the temperature is this close to the setpoint
const uint16_t timerStepMinutes = 5;
const uint16_t timerMaxMinutes = 99 * 60 + 55;
