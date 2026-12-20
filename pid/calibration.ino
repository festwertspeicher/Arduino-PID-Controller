// ************************************************
// Two point sensor calibration
// ************************************************

const char calMenuLow[]   PROGMEM = "Low point";
const char calMenuHigh[]  PROGMEM = "High point";
const char calMenuReset[] PROGMEM = "Reset";
const char calMenuBack[]  PROGMEM = "Back";
const char* const calMenuLabels[] PROGMEM = { calMenuLow, calMenuHigh, calMenuReset, calMenuBack };
const int calMenuItems = 4;

double calStableReference = 0;
unsigned long calStableSince = 0;
CalibrationResult calLastResult = CAL_OK;

void calibrationMenuStep() {
  if (menuSelect(&calMenuIndex, calMenuItems)) {
    screenRedraw = true;
  }
  if (displayDue()) {
    drawMenu(calMenuLabels, calMenuItems, calMenuIndex);
  }

  if (getEncoderClick()) {
    switch (calMenuIndex) {
      case 0:   // Low point
      case 1: { // High point
        calEditHigh = (calMenuIndex == 1);
        uint8_t bit = calEditHigh ? CAL_HIGH : CAL_LOW;
        if (cal.points & bit) {
          calEditRef = calEditHigh ? cal.highRef : cal.lowRef; // edit the existing point
        }
        else {
          calEditRef = calEditHigh ? 100.0 : 0.0; // boiling water / ice water
        }
        calStableReference = rawTemperature;
        calStableSince = millis();
        changeState(CAL_POINT);
        break;
      }

      case 2: // Reset
        cal.points = 0;
        computeCalibration(cal, &calGain, &calOffset);
        saveParameters();
        showMessage(drawCalibrationReset, CALIBRATE, 1500);
        break;

      default: // Back
        changeState(NAV);
        break;
    }
  }
}

void drawCalibrationReset() {
  lcdLine(0, F("Calibration"));
  lcdLine(1, F("reset"));
}

// Calibrate one point: put the probe in ice water / boiling water (or next to a reference thermometer),
// wait until the * shows a stable reading, set the true temperature and click.
void calibrationPointStep() {
  float steps = getEncoderSteps();
  if (steps != 0) {
    calEditRef += steps / 20.0; // 0.05 °C steps
    calEditRef = round(calEditRef * 20.0) / 20.0;
    calEditRef = constrain(calEditRef, -50, 125);
    screenRedraw = true;
  }

  // the raw reading counts as stable when it stays within calStableBand for calStableMs
  if (fabs(rawTemperature - calStableReference) > calStableBand) {
    calStableReference = rawTemperature;
    calStableSince = millis();
  }
  bool stable = (millis() - calStableSince > calStableMs);

  if (displayDue()) {
    lcd.setCursor(0, 0);
    lcd.print(F("Raw: "));
    lcd.print(stable ? '*' : ' ');
    lcd.print(F("  "));
    lcdTemperature(rawTemperature);

    lcd.setCursor(0, 1);
    lcd.print(F("Ref:    "));
    lcdTemperature(calEditRef);
  }

  if (getEncoderClick()) {
    Calibration c = cal;
    if (calEditHigh) {
      c.highRaw = rawTemperature;
      c.highRef = calEditRef;
      c.points |= CAL_HIGH;
    }
    else {
      c.lowRaw = rawTemperature;
      c.lowRef = calEditRef;
      c.points |= CAL_LOW;
    }

    double gain, offset;
    calLastResult = computeCalibration(c, &gain, &offset);
    if (calLastResult == CAL_OK) {
      cal = c;
      calGain = gain;
      calOffset = offset;
      saveParameters();
    }
    showMessage(drawCalibrationResult, CALIBRATE, 3000);
  }
}

void drawCalibrationResult() {
  if (calLastResult == CAL_OK) {
    lcd.setCursor(0, 0);
    lcd.print(F("Gain:   "));
    lcdFixed(calGain, 8, 4);
    lcd.setCursor(0, 1);
    lcd.print(F("Offset: "));
    lcdTemperature(calOffset);
  }
  else {
    lcdLine(0, F("Not saved:"));
    if (calLastResult == CAL_TOO_CLOSE)     lcdLine(1, F("Points too close"));
    else if (calLastResult == CAL_BAD_GAIN) lcdLine(1, F("Gain implausible"));
    else                                    lcdLine(1, F("Ref. implausible"));
  }
}

// Calculate gain and offset from the calibration points, returns CAL_OK if they are plausible.
//   no point:   gain 1, offset 0
//   one point:  gain 1, offset shifts the reading onto the reference
//   two points: straight line through both points
CalibrationResult computeCalibration(const Calibration &c, double *gain, double *offset) {
  *gain = 1;
  *offset = 0;

  bool low = c.points & CAL_LOW;
  bool high = c.points & CAL_HIGH;

  if ((low && !(isfinite(c.lowRaw) && isfinite(c.lowRef))) ||
      (high && !(isfinite(c.highRaw) && isfinite(c.highRef)))) {
    return CAL_BAD_REF; // corrupt EEPROM
  }

  if ((low && fabs(c.lowRef - c.lowRaw) > calMaxDeviation) ||
      (high && fabs(c.highRef - c.highRaw) > calMaxDeviation)) {
    return CAL_BAD_REF;
  }

  if (low && high) {
    double rawSpan = c.highRaw - c.lowRaw;
    if (fabs(rawSpan) < calMinDistance) {
      return CAL_TOO_CLOSE;
    }
    double g = (c.highRef - c.lowRef) / rawSpan;
    if (fabs(g - 1) > calMaxGainError) {
      return CAL_BAD_GAIN;
    }
    *gain = g;
    *offset = c.lowRef - c.lowRaw * g;
  }
  else if (low) {
    *offset = c.lowRef - c.lowRaw;
  }
  else if (high) {
    *offset = c.highRef - c.highRaw;
  }
  return CAL_OK;
}
