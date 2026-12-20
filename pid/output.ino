// ************************************************
// Relay output, run mode and cook timer
// ************************************************

enum TimerState : uint8_t { TIMER_OFF, TIMER_WAITING, TIMER_COUNTING, TIMER_DONE };
TimerState timerState = TIMER_OFF;
unsigned long timerStartedAt = 0;

void initOutput() {
  stopOutput();

  myPID.SetSampleTime(pidSampleTimeMs);
  myPID.SetOutputLimits(0, 100);  // %
  myPID.SetMode(MANUAL);          // MANUAL = PID does not compute, AUTOMATIC = PID computes the Output

  // Run timer2 overflow interrupt every ~16 ms (prescaler 1024)
  TCCR2A = 0;
  TCCR2B = 1<<CS22 | 1<<CS21 | 1<<CS20;
  TIMSK2 |= 1<<TOIE2;
}

// Timer2 overflow, every ~16 ms: time proportional relay control.
// At most one pulse per cycle, starting at the beginning of the cycle: once the relay went off it stays off
// until the next cycle, even if the PID output rises in between. With long cycles (a fan heater, a mechanical
// relay) this keeps the switching to the minimum; a rising output takes effect with the next cycle.
SIGNAL(TIMER2_OVF_vect)
{
  bool on = false;

  if (outputEnabled && !sensorError && !windowPending) {
    unsigned long now = millis();
    if (now - windowStartTime >= windowSizeMs) { // time to shift the relay window
      windowStartTime += windowSizeMs;
      if (now - windowStartTime >= windowSizeMs) windowStartTime = now; // fell behind, restart
      pulseEnded = false;
    }
    if (!pulseEnded) {
      if (onTimeMs >= minOnMs && now - windowStartTime < onTimeMs) {
        on = true;
      }
      else {
        pulseEnded = true;
      }
    }
  }

  digitalWrite(PIN_RELAY, on ? HIGH : LOW);
  relayOn = on;
}

// Output in %. For cooling (REVERSE) the PID already inverts, the relay always means "full effect".
void setOutputPercent(double percent) {
  percent = constrain(percent, 0, 100);
  unsigned long ms = (unsigned long)(percent * windowSizeMs / 100.0);
  ATOMIC_BLOCK(ATOMIC_RESTORESTATE) {
    onTimeMs = ms;
    if (windowPending) {  // the first output after a start begins the first cycle
      windowStartTime = millis();
      pulseEnded = false;
      windowPending = false;
    }
  }
}

// relay cycle time in 0.1 s; takes effect with the next start of the output
void setCycleTime(uint16_t tenths) {
  unsigned long ms = tenths * 100UL;
  ATOMIC_BLOCK(ATOMIC_RESTORESTATE) {
    windowSizeMs = ms;
    minOnMs = max((unsigned long)minPulseMs, ms / 100);
  }
}

// start driving the relay; the first cycle begins with the first output value
void startOutput() {
  ATOMIC_BLOCK(ATOMIC_RESTORESTATE) {
    onTimeMs = 0;
    windowPending = true;
  }
  safetyReset();
  outputEnabled = true;
}

// relay off, nothing driven anymore
void stopOutput() {
  outputEnabled = false;
  Output = 0;
  setOutputPercent(0);
  digitalWrite(PIN_RELAY, LOW);
  relayOn = false;
}

// ************************************************
// Run mode
// ************************************************

void runEnter() {
  Output = 0;
  myPID.SetMode(AUTOMATIC); // turn the PID on
  startOutput();
  timerState = (cookMinutes > 0) ? TIMER_WAITING : TIMER_OFF;
}

void runStep() {
  myPID.Compute();
  setOutputPercent(Output);

  updateCookTimer();

  if (displayDue()) {
    drawRunScreen();
  }

  if (getEncoderClick()) {
    changeState(NAV);
  }
}

// The cook timer starts when the setpoint is reached. When it ends, the temperature is held
// (safer for food than cooling down) and the screen shows "Done!" and the time since then.
void updateCookTimer() {
  if (timerState == TIMER_WAITING && fabs(Input - Setpoint) <= timerStartBand) {
    timerState = TIMER_COUNTING;
    timerStartedAt = millis();
  }
  if (timerState == TIMER_COUNTING && millis() - timerStartedAt >= (unsigned long)cookMinutes * 60000UL) {
    timerState = TIMER_DONE;
#if ENABLE_SERIAL_LOG
    Serial.println(F("Timer done"));
#endif
  }
}

// "T 60.00°C   1:30"   target and timer
// "A 59.87°C ~  87%"   actual, relay symbol, output
void drawRunScreen() {
  bool blink = (millis() / 1000) % 2;
  unsigned long elapsedMinutes = (millis() - timerStartedAt) / 60000UL;

  lcd.setCursor(0, 0);
  lcd.print('T');
  lcdTemperature(Setpoint);
  lcd.print(F("  "));
  switch (timerState) {
    case TIMER_OFF:
      lcd.print(F("     "));
      break;
    case TIMER_WAITING:  // set time, waiting for the setpoint
      lcdDuration(cookMinutes, ':');
      break;
    case TIMER_COUNTING: // remaining time, rounded up, blinking colon
      lcdDuration(cookMinutes - elapsedMinutes, blink ? ':' : ' ');
      break;
    case TIMER_DONE:     // alternating "Done!" and the time since the timer ended
      if (blink) lcd.print(F("Done!"));
      else {
        lcd.print('+');
        uint16_t over = elapsedMinutes - cookMinutes;
        lcd.print(over / 60);
        lcd.print(':');
        if (over % 60 < 10) lcd.print('0');
        lcd.print(over % 60);
      }
      break;
  }

  lcd.setCursor(0, 1);
  lcd.print('A');
  lcdTemperature(Input);
  lcd.print(' ');
  if (relayOn) lcdChar(controllerDirection == DIRECT ? CHAR_HEAT : CHAR_COOL);
  else lcd.print(' ');
  lcdFixed(Output, 4, 0);
  lcd.print('%');
}
