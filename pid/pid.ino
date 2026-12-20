//-------------------------------------------------------------------
// Sous Vide Controller
// Bill Earl - for Adafruit Industries
// Norman Heck - for the lulz
//
// Based on the Arduino PID Library by Brett Beauregard
//
// Files (tabs in the Arduino IDE):
//   config.h        settings: pins, timings, safety limits
//   types.h         shared types
//   pid.ino         global variables, setup, loop, state machine
//   autotune.ino    relay autotune
//   calibration.ino two point sensor calibration
//   display.ino     lcd helpers, messages, error screen
//   encoder.ino     rotary encoder and button
//   menu.ino        main menu and settings screens
//   output.ino      relay, run mode, cook timer
//   profiles.ino    program slots in EEPROM
//   safety.ino      dry run check and temperature limit
//   sensor.ino      DS18B20
//------------------------------------------------------------------

/* TODO IMPROVEMENTS
 * add socket for different sensor probes (e.g. PT1000) and sensor selection menu or auto detection
 *   (the profiles already reserve a sensorType field for this)
 * match speed of control loop to frequency of main power, use optocoupler to detect zero crossing
 *   (not needed with a zero crossing SSR)
 * second, mechanical relay in series with the SSR, opened on every error
 * buzzer for the end of the cook timer and for errors
 */

// ************************************************
// Libraries
// ************************************************

#include <Arduino.h>
#include <avr/pgmspace.h>
#include <avr/wdt.h>
#include <util/atomic.h>

#include <PID_v1.h>            // https://github.com/br3ttb/Arduino-PID-Library
#include <LiquidCrystal_I2C.h> // "LiquidCrystal I2C" 1.1.2 in the library manager
#include <OneWire.h>           // https://github.com/PaulStoffregen/OneWire
#include <RotaryEncoder.h>     // http://www.mathertel.de/Arduino/RotaryEncoderLibrary.aspx
#include <EEPROM.h>

#include "config.h"
#include "types.h"

// ************************************************
// Hardware objects
// ************************************************

LiquidCrystal_I2C lcd(LCD_ADDRESS, 16, 2);
OneWire oneWire(PIN_ONE_WIRE);
// use FOUR3 mode when PIN_ENCODER1, PIN_ENCODER2 signals are always HIGH in latch position.
// use FOUR0 mode when PIN_ENCODER1, PIN_ENCODER2 signals are always LOW in latch position.
// use TWO03 mode when PIN_ENCODER1, PIN_ENCODER2 signals are both LOW or HIGH in latch position.
RotaryEncoder encoder(PIN_ENCODER1, PIN_ENCODER2, RotaryEncoder::LatchMode::TWO03);

// ************************************************
// Measurement
// ************************************************

double rawTemperature = 0;  // filtered sensor reading without calibration
double Input = 0;           // calibrated temperature, input of the PID
volatile bool sensorError = false;

Calibration cal;
double calGain = 1;         // derived from cal
double calOffset = 0;       // derived from cal

// ************************************************
// Control
// ************************************************

double Setpoint;            // target temperature
double Output = 0;          // 0..100 %
double Kp, Ki, Kd;
int controllerDirection = DIRECT; // DIRECT = heating, REVERSE = cooling
uint16_t cookMinutes = 0;   // cook timer, 0 = off
uint16_t noEffectMinutes = defaultNoEffectMinutes;    // dry run check, 0 = off
float noEffectMinChange = defaultNoEffectMinChange;
float tempLimit = defaultTempLimit;  // relative to the setpoint, > 0 upper, < 0 lower limit, 0 = off
uint16_t cycleTenths = defaultCycleTenths;  // relay cycle time in 0.1 s

#if PID_PROPORTIONAL_ON_MEASUREMENT
const int pidProportionalMode = P_ON_M;
#else
const int pidProportionalMode = P_ON_E;
#endif

PID myPID(&Input, &Output, &Setpoint, 0, 0, 0, pidProportionalMode, DIRECT);

// read by the timer interrupt
volatile bool outputEnabled = false;  // the ISR only drives the relay when this is true
volatile bool relayOn = false;
volatile unsigned long windowSizeMs = defaultCycleTenths * 100UL;  // set from cycleTenths by setCycleTime()
volatile unsigned long minOnMs = minPulseMs;
volatile unsigned long onTimeMs = 0;
volatile unsigned long windowStartTime = 0;
volatile bool windowPending = false;  // output started, waiting for the first output value
volatile bool pulseEnded = false;     // the relay went off in this cycle and stays off until the next

uint8_t activeProfile = 0;

// ************************************************
// State machine
// ************************************************

OperatingState opState = SPLASH;
unsigned long stateEnteredAt = 0;
bool screenRedraw = true;
unsigned long lastDrawAt = 0;

bool watchdogReset = false;  // the last reset was caused by the watchdog
FaultReason faultReason = FAULT_SENSOR;

// MESSAGE state: drawn by a function, ends with a click or after a timeout (0 = click only)
void (*messageDraw)() = nullptr;
OperatingState messageNext = NAV;
unsigned long messageTimeoutMs = 0;

// values edited in the settings screens
int menuIndex = 0;
int calMenuIndex = 0;
int editProfile = 0;
int editDirection = DIRECT;
uint8_t editField = 0;      // screens with two values
bool calEditHigh = false;
double calEditRef = 0;

// ************************************************
// Setup
// ************************************************

void setup() {
  // the watchdog stays active after a watchdog reset, switch it off first
  uint8_t resetFlags = MCUSR;
  MCUSR = 0;
  wdt_disable();
  watchdogReset = resetFlags & _BV(WDRF);

  pinMode(PIN_RELAY, OUTPUT);
  digitalWrite(PIN_RELAY, LOW);  // make sure relay is off

#if ENABLE_SERIAL_LOG
  Serial.begin(57600);
#endif

  initLcd();
  initEncoder();
  loadParameters();
  initSensor();
  initOutput();

  changeState(SPLASH);

  // reset the controller (relay off) if the program hangs for 2 seconds
  wdt_enable(WDTO_2S);
}

// ************************************************
// Loop - every state does one short step and returns
// ************************************************

void loop() {
  wdt_reset();

  readTemperature();

  if (sensorError && opState != FAULT && opState != SPLASH) {
    enterFault(FAULT_SENSOR);
  }
  safetyCheck();

  switch (opState) {
    case SPLASH:     splashStep();         break;
    case NAV:        navigationStep();     break;
    case RUN:        runStep();            break;
    case SETP:       setpointStep();       break;
    case COOK_TIMER: cookTimerStep();      break;
    case TUNE_P:     tunePStep();          break;
    case TUNE_I:     tuneIStep();          break;
    case TUNE_D:     tuneDStep();          break;
    case AUTO:       autotuneStep();       break;
    case CYCLE_TIME: cycleTimeStep();      break;
    case DIRECTION:  directionStep();      break;
    case DRY_RUN:    dryRunStep();         break;
    case TEMP_LIMIT: tempLimitStep();      break;
    case CALIBRATE:  calibrationMenuStep(); break;
    case CAL_POINT:  calibrationPointStep(); break;
    case PROFILE:    profileStep();        break;
    case SAVE_PROGRAM: saveProgramStep();  break;
    case MESSAGE:    messageStep();        break;
    case FAULT:      faultStep();          break;
  }

  logToSerial();
}

// Switch to another state. Only RUN and AUTO drive the relay.
void changeState(OperatingState state) {
  if (state != RUN && state != AUTO) {
    stopOutput();
    myPID.SetMode(MANUAL);
  }

  opState = state;
  stateEnteredAt = millis();
  screenRedraw = true;
  lcd.clear();

  if (state == RUN) runEnter();
  else if (state == AUTO) autotuneEnter();
}

// ************************************************
// Log CSV to Serial: temperature, output, setpoint
// ************************************************

void logToSerial() {
#if ENABLE_SERIAL_LOG
  static unsigned long lastLogTime = 0;
  if (millis() - lastLogTime >= logIntervalMs) {
    lastLogTime = millis();
    char buf[12];
    Serial.print(dtostrf(Input, 1, 2, buf));
    Serial.print(',');
    Serial.print(dtostrf(Output, 1, 1, buf));
    Serial.print(',');
    Serial.println(dtostrf(Setpoint, 1, 2, buf));
  }
#endif
}
