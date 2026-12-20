// ************************************************
// Main menu and settings screens
// ************************************************

// main menu: label (max. 15 chars) and the state it leads to
const char menuRun[]       PROGMEM = "Run ControlLoop";
const char menuSetpoint[]  PROGMEM = "Setpoint";
const char menuTimer[]     PROGMEM = "Cook timer";
const char menuAutotune[]  PROGMEM = "Autotune PID";
const char menuTuneP[]     PROGMEM = "Tune P";
const char menuTuneI[]     PROGMEM = "Tune I";
const char menuTuneD[]     PROGMEM = "Tune D";
const char menuCycle[]     PROGMEM = "Cycle time";
const char menuDirection[] PROGMEM = "Direction";
const char menuDryRun[]    PROGMEM = "Dry run check";
const char menuTempLimit[] PROGMEM = "Temp. limit";
const char menuCalibrate[] PROGMEM = "Calibrate";
const char menuProfile[]   PROGMEM = "Load program";
const char menuSave[]      PROGMEM = "Save program";

const char* const menuLabels[] PROGMEM = {
  menuRun, menuSetpoint, menuTimer, menuAutotune, menuTuneP, menuTuneI, menuTuneD,
  menuCycle, menuDirection, menuDryRun, menuTempLimit, menuCalibrate, menuProfile, menuSave
};
const OperatingState menuTargets[] = {
  RUN, SETP, COOK_TIMER, AUTO, TUNE_P, TUNE_I, TUNE_D, CYCLE_TIME, DIRECTION, DRY_RUN, TEMP_LIMIT, CALIBRATE, PROFILE, SAVE_PROGRAM
};
const int menuItems = sizeof(menuTargets) / sizeof(menuTargets[0]);

// move a menu selection with the encoder, true if it changed
bool menuSelect(int *index, int count) {
  int rotation = getEncoderRotation();
  if (rotation == 0) {
    return false;
  }
  *index = constrain(*index + rotation, 0, count - 1);
  return true;
}

// draw a menu with two items per page, the selected one marked with an arrow
void drawMenu(const char* const labels[], int count, int selected) {
  int first = selected - (selected % 2);
  for (int row = 0; row < 2; row++) {
    int item = first + row;
    lcd.setCursor(0, row);
    int len = 0;
    if (item < count) {
      if (item == selected) lcdChar(CHAR_ARROW);
      else lcd.print(' ');
      len = 1 + lcd.print((const __FlashStringHelper *)pgm_read_word(&labels[item]));
    }
    lcdPad(len);
  }
}

// main menu (initial state)
void navigationStep() {
  if (menuSelect(&menuIndex, menuItems)) {
    screenRedraw = true;
  }
  if (displayDue()) {
    drawMenu(menuLabels, menuItems, menuIndex);
  }

  if (getEncoderClick()) {
    // prepare the settings screens with the current values
    editProfile = activeProfile;
    editDirection = controllerDirection;
    calMenuIndex = 0;
    editField = 0;

    changeState(menuTargets[menuIndex]);
  }
}

// back to the menu after a settings screen, storing the changes
void saveAndReturn() {
  applyTunings();
  saveParameters();
  changeState(NAV);
}

void setpointStep() {
  float steps = getEncoderSteps();
  if (steps != 0) {
    Setpoint += steps / 10.0; // tenth of a degree
    Setpoint = round(Setpoint * 10.0) / 10.0;
    Setpoint = constrain(Setpoint, -50, 125); // DS18B20 range
    screenRedraw = true;
  }

  if (displayDue()) {
    lcdLine(0, F("Setpoint:"));
    lcd.setCursor(0, 1);
    lcdTemperature(Setpoint);
  }

  if (getEncoderClick()) {
    saveAndReturn();
  }
}

// cook time in timerStepMinutes steps, 0 = off. Starts in run mode when the setpoint is reached.
void cookTimerStep() {
  float steps = getEncoderSteps();
  if (steps != 0) {
    long minutes = (long)cookMinutes + (long)steps * timerStepMinutes;
    minutes = constrain(minutes, 0, (long)timerMaxMinutes);
    cookMinutes = minutes - minutes % timerStepMinutes;
    screenRedraw = true;
  }

  if (displayDue()) {
    lcdLine(0, F("Cook timer:"));
    lcd.setCursor(0, 1);
    if (cookMinutes == 0) {
      lcdLine(1, F("Off"));
    }
    else {
      lcdDuration(cookMinutes, ':');
      lcd.print(F(" h"));
      lcdPad(7);
    }
  }

  if (getEncoderClick()) {
    saveAndReturn();
  }
}

// change a PID value in 1 % steps of its current value (at least minStep, so it can leave 0)
void tuneValueStep(double *value, double minStep, const __FlashStringHelper *label) {
  float steps = getEncoderSteps();
  if (steps != 0) {
    double step = fabs(*value) * 0.01;
    if (step < minStep) step = minStep;
    *value += steps * step;
    if (*value < 0) *value = 0;
    screenRedraw = true;
  }

  if (displayDue()) {
    lcdLine(0, label);
    lcd.setCursor(0, 1);
    lcdNumber(*value, 10);
  }

  if (getEncoderClick()) {
    saveAndReturn();
  }
}

void tunePStep() { tuneValueStep(&Kp, 0.01, F("Tune Proportion:")); }
void tuneIStep() { tuneValueStep(&Ki, 0.0001, F("Tune Integral:")); }
void tuneDStep() { tuneValueStep(&Kd, 0.1, F("Tune Derivative:")); }

// Relay cycle time in 0.1 s: 0.1 s steps up to 2 s, 0.5 s up to 10 s, 5 s up to 1 min, then 15 s.
// Fast turns are accelerated like the other values.
uint16_t cycleStep(uint16_t tenths, int direction) {
  uint16_t t = (direction > 0) ? tenths : tenths - 1;  // going down, use the step of the range below
  return t < 20 ? 1 : t < 100 ? 5 : t < 600 ? 50 : 150;
}

void cycleTimeStep() {
  float steps = getEncoderSteps();
  if (steps != 0) {
    int direction = steps > 0 ? 1 : -1;
    for (int i = (int)fabs(steps); i > 0; i--) {
      long next = (long)cycleTenths + direction * (long)cycleStep(cycleTenths, direction);
      cycleTenths = constrain(next, (long)minCycleTenths, (long)maxCycleTenths);
    }
    screenRedraw = true;
  }

  if (displayDue()) {
    // "  1.5 s" / " 45 s" / "300 s (5:00)"
    lcdLine(0, F("Cycle time:"));
    lcd.setCursor(0, 1);
    int len = 5;
    lcdFixed(cycleTenths / 10.0, 5, cycleTenths < 100 ? 1 : 0);
    len += lcd.print(F(" s"));
    if (cycleTenths >= 600) {  // also as m:ss
      uint16_t seconds = cycleTenths / 10;
      len += lcd.print(F(" ("));
      len += lcd.print(seconds / 60);
      len += lcd.print(':');
      if (seconds % 60 < 10) len += lcd.print('0');
      len += lcd.print(seconds % 60);
      len += lcd.print(')');
    }
    lcdPad(len);
  }

  if (getEncoderClick()) {
    setCycleTime(cycleTenths);
    saveAndReturn();
  }
}

// heating (DIRECT) or cooling (REVERSE)
void directionStep() {
  if (getEncoderRotation() != 0) {
    editDirection = (editDirection == DIRECT) ? REVERSE : DIRECT;
    screenRedraw = true;
  }

  if (displayDue()) {
    lcdLine(0, F("Direction:"));
    lcdLine(1, editDirection == DIRECT ? F("Heat (direct)") : F("Cool (reverse)"));
  }

  if (getEncoderClick()) {
    controllerDirection = editDirection;
    saveAndReturn();
  }
}

// Dry run check: time window (0 = off) and the minimum temperature change in it.
// First click: from the time to the change, second click: save.
void dryRunStep() {
  float steps = getEncoderSteps();
  if (steps != 0) {
    if (editField == 0) {
      long minutes = (long)noEffectMinutes + (long)steps * noEffectStepMinutes;
      minutes = constrain(minutes, 0, (long)noEffectMaxMinutes);
      noEffectMinutes = minutes - minutes % noEffectStepMinutes;
    }
    else {
      noEffectMinChange = round((noEffectMinChange + steps / 10.0) * 10.0) / 10.0;
      noEffectMinChange = constrain(noEffectMinChange, 0.1, noEffectMaxChange);
    }
    screenRedraw = true;
  }

  if (displayDue()) {
    lcdLine(0, F("Dry run check:"));
    if (noEffectMinutes == 0) {
      lcdLine(1, F(" Off"));
      lcd.setCursor(0, 1);
      lcdChar(CHAR_ARROW);
    }
    else {
      // ">600 min > 1.0°C"
      lcd.setCursor(0, 1);
      if (editField == 0) lcdChar(CHAR_ARROW); else lcd.print(' ');
      if (noEffectMinutes < 100) lcd.print(' ');
      if (noEffectMinutes < 10) lcd.print(' ');
      lcd.print(noEffectMinutes);
      lcd.print(F(" min "));
      if (editField == 1) lcdChar(CHAR_ARROW); else lcd.print(' ');
      lcdFixed(noEffectMinChange, 4, 1);
      lcdChar(CHAR_DEGREE);
      lcd.print('C');
    }
  }

  if (getEncoderClick()) {
    if (editField == 0 && noEffectMinutes != 0) {
      editField = 1;
      screenRedraw = true;
    }
    else {
      saveAndReturn();
    }
  }
}

// Temperature limit relative to the setpoint: positive = maximum (heating), negative = minimum (cooling), 0 = off
void tempLimitStep() {
  float steps = getEncoderSteps();
  if (steps != 0) {
    tempLimit = round((tempLimit + steps * tempLimitIncrement) / tempLimitIncrement) * tempLimitIncrement;
    tempLimit = constrain(tempLimit, -tempLimitMax, tempLimitMax);
    screenRedraw = true;
  }

  if (displayDue()) {
    lcdLine(0, F("Temp. limit:"));
    if (tempLimit == 0) {
      lcdLine(1, F("Off"));
    }
    else {
      // "max +10.0  70.0°C" / "min -3.0   57.0°C": relative limit and the resulting absolute temperature
      lcd.setCursor(0, 1);
      char buf[8];
      dtostrf(fabs(tempLimit), 1, 1, buf);
      int len = lcd.print(tempLimit > 0 ? F("max +") : F("min -"));
      len += lcd.print(buf);
      while (len++ < 9) lcd.print(' ');
      lcdFixed(Setpoint + tempLimit, 5, 1);
      lcdChar(CHAR_DEGREE);
      lcd.print('C');
    }
  }

  if (getEncoderClick()) {
    saveAndReturn();
  }
}

// "Load program  3*" / "P   36.95   Heat": slot number (* = active), its Kp and direction
void drawProgramSlot(const __FlashStringHelper *title, uint8_t slot) {
  lcd.setCursor(0, 0);
  int len = lcd.print(title);
  lcd.print(slot + 1 < 10 ? F("  ") : F(" "));
  lcd.print(slot + 1);
  lcd.print(slot == activeProfile ? '*' : ' ');
  lcdPad(len + 4);

  Profile p = readProfile(slot);
  if (!profileStored(p)) {
    lcdLine(1, F("empty"));
  }
  else {
    lcd.setCursor(0, 1);
    lcd.print('P');
    lcdNumber(p.kp, 8);
    lcd.print(p.direction == DIRECT ? F("   Heat") : F("   Cool"));
  }
}

// load the settings of one of the program slots
void profileStep() {
  if (menuSelect(&editProfile, numProfiles)) {
    screenRedraw = true;
  }

  if (displayDue()) {
    drawProgramSlot(F("Load program"), editProfile);
  }

  if (getEncoderClick()) {
    selectProfile(editProfile);
    changeState(NAV);
  }
}

// store all current values except setpoint and timer in a program slot; that slot becomes the active one
void saveProgramStep() {
  if (menuSelect(&editProfile, numProfiles)) {
    screenRedraw = true;
  }

  if (displayDue()) {
    drawProgramSlot(F("Save program"), editProfile);
  }

  if (getEncoderClick()) {
    saveToProgram(editProfile);
    showMessage(drawProgramSaved, NAV, 1500);
  }
}

void drawProgramSaved() {
  lcdLine(0, F("Saved to"));
  lcd.setCursor(0, 1);
  lcdPad(lcd.print(F("program ")) + lcd.print(activeProfile + 1));
}
