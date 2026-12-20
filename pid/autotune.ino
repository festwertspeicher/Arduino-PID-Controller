// ************************************************
// Autotune, relay method (Astrom-Hagglund)
//
// 1. Ramp: full power until the setpoint is reached.
// 2. Relay: switch the output fully on below setpoint - hysteresis and fully off above
//    setpoint + hysteresis. The process oscillates; from its amplitude a and period Pu follow
//    the ultimate gain Ku = 4 d / (pi * sqrt(a^2 - h^2)) (d = relay amplitude 50 %, h = hysteresis)
//    and from Ku and Pu the PID values (see autotuneCalculate).
// Click cancels.
// ************************************************

enum AutotunePhase : uint8_t { AT_RAMP, AT_RELAY };

AutotunePhase atPhase = AT_RAMP;
unsigned long atStartedAt = 0;
bool atOn = false;               // relay state of the tuner
bool atCycleStarted = false;
unsigned long atLastSwitchOn = 0;
double atMax = 0, atMin = 0;      // extremes of the running cycle
uint8_t atCycles = 0;
float atAmplitudes[3];           // last three cycles, [0] = newest
float atPeriods[3];              // seconds
AutotuneResult atResult = ATUNE_OK;

void autotuneEnter() {
  atPhase = AT_RAMP;
  atStartedAt = millis();
  atCycles = 0;
  Output = 100;
  startOutput();
}

void autotuneStep() {
  if (getEncoderClick()) {  // cancel
    changeState(NAV);
    return;
  }
  if (millis() - atStartedAt > aTuneTimeoutMs) {
    autotuneFinish(ATUNE_TIMEOUT);
    return;
  }

  // work on "y" so heating and cooling are the same: y rises when the relay is on
  bool reverse = (controllerDirection == REVERSE);
  double y = reverse ? -Input : Input;
  double target = reverse ? -Setpoint : Setpoint;

  if (atPhase == AT_RAMP) {
    atOn = true;
    if (y >= target) {  // setpoint reached, start oscillating around it
      atPhase = AT_RELAY;
      atOn = false;
      atCycleStarted = false;
      screenRedraw = true;
    }
  }
  else {
    if (fabs(y - target) > aTuneMaxDeviation) {
      autotuneFinish(ATUNE_RUNAWAY);
      return;
    }

    if (atCycleStarted) {
      if (y > atMax) atMax = y;
      if (y < atMin) atMin = y;
    }

    if (atOn && y > target + aTuneHysteresis) {
      atOn = false;
    }
    else if (!atOn && y < target - aTuneHysteresis) {
      atOn = true;
      unsigned long now = millis();
      if (atCycleStarted) {  // one full cycle since the last switch on
        for (uint8_t i = 2; i > 0; i--) {
          atAmplitudes[i] = atAmplitudes[i - 1];
          atPeriods[i] = atPeriods[i - 1];
        }
        atAmplitudes[0] = (atMax - atMin) / 2;
        atPeriods[0] = (now - atLastSwitchOn) / 1000.0;
        atCycles++;
        screenRedraw = true;

        if ((atCycles >= aTuneMinCycles && autotuneConverged()) || atCycles >= aTuneMaxCycles) {
          autotuneCalculate();
          return;
        }
      }
      atCycleStarted = true;
      atLastSwitchOn = now;
      atMax = y;
      atMin = y;
    }
  }

  Output = atOn ? 100 : 0;
  setOutputPercent(Output);

  if (displayDue()) {
    lcd.setCursor(0, 0);
    if (atPhase == AT_RAMP) {
      lcdLine(0, F("Autotune ramp"));
    }
    else {
      lcd.print(F("Autotune tune "));
      lcdPad(14 + lcd.print(atCycles));
    }
    lcd.setCursor(0, 1);
    lcd.print('A');
    lcdTemperature(Input);
    lcd.print(' ');
    if (relayOn) lcdChar(reverse ? CHAR_COOL : CHAR_HEAT);
    else lcd.print(' ');
  }
}

// the last three cycles agree within 10 % in amplitude and period
bool autotuneConverged() {
  float aMin = atAmplitudes[0], aMax = aMin, pMin = atPeriods[0], pMax = pMin;
  for (uint8_t i = 1; i < 3; i++) {
    aMin = min(aMin, atAmplitudes[i]);
    aMax = max(aMax, atAmplitudes[i]);
    pMin = min(pMin, atPeriods[i]);
    pMax = max(pMax, atPeriods[i]);
  }
  return (aMax - aMin) < 0.1 * aMax && (pMax - pMin) < 0.1 * pMax;
}

void autotuneCalculate() {
  double a = (atAmplitudes[0] + atAmplitudes[1] + atAmplitudes[2]) / 3;
  double pu = (atPeriods[0] + atPeriods[1] + atPeriods[2]) / 3;

  double aEffective2 = a * a - aTuneHysteresis * aTuneHysteresis;
  if (aEffective2 <= 0 || pu <= 0) {
    autotuneFinish(ATUNE_INVALID);
    return;
  }
  double ku = 4 * 50 / (PI * sqrt(aEffective2));

  // tuning rule: Kp and the integral / derivative times as fractions of Ku and Pu
#if ATUNE_RULE == 0      // Ziegler-Nichols PID (aggressive, overshoots)
  double kp = 0.6 * ku, ti = pu / 2, td = pu / 8;
#elif ATUNE_RULE == 1    // Tyreus-Luyben PI
  double kp = ku / 3.2, ti = 2.2 * pu, td = 0;
#elif ATUNE_RULE == 2    // Tyreus-Luyben PID
  double kp = ku / 2.2, ti = 2.2 * pu, td = pu / 6.3;
#elif ATUNE_RULE == 3    // Ziegler-Nichols "no overshoot" PID
  double kp = 0.2 * ku, ti = pu / 2, td = pu / 3;
#else                    // Ziegler-Nichols PI
  double kp = 0.45 * ku, ti = pu / 1.2, td = 0;
#endif

  double ki = kp / ti;
  double kd = kp * td;

#if ENABLE_SERIAL_LOG
  char buf[12];
  Serial.print(F("Autotune a="));
  Serial.print(dtostrf(a, 1, 3, buf));
  Serial.print(F(" Pu="));
  Serial.println(dtostrf(pu, 1, 1, buf));
#endif

  if (!isfinite(kp) || !isfinite(ki) || !isfinite(kd) || kp <= 0) {
    autotuneFinish(ATUNE_INVALID);
    return;
  }

  Kp = kp;
  Ki = ki;
  Kd = kd;
  applyTunings();
  saveParameters();
  autotuneFinish(ATUNE_OK);
}

void autotuneFinish(AutotuneResult result) {
  atResult = result;
  showMessage(drawAutotuneResult, NAV, 0); // switches the relay off, wait for a click
}

void drawAutotuneResult() {
  if (atResult == ATUNE_OK) {
    // "P24.15 I0.1170" / "D1245      Click"
    lcd.setCursor(0, 0);
    lcd.print('P');
    lcdNumber(Kp, 1);
    lcd.print(F(" I"));
    lcdNumber(Ki, 1);
    lcd.setCursor(0, 1);
    lcd.print('D');
    lcdNumber(Kd, 1);
    lcd.setCursor(11, 1);
    lcd.print(F("Click"));
  }
  else {
    lcdLine(0, F("Autotune failed"));
    if (atResult == ATUNE_TIMEOUT)      lcdLine(1, F("Timeout"));
    else if (atResult == ATUNE_RUNAWAY) lcdLine(1, F("Temp. runaway"));
    else                                lcdLine(1, F("Invalid result"));
  }
}
