// ************************************************
// LCD helpers, splash, messages and error screen
// ************************************************

// custom characters for the lcd, index = CustomChar
const uint8_t customChars[CHAR_COUNT][8] PROGMEM = {
  {0x06, 0x09, 0x09, 0x06, 0x00, 0x00, 0x00, 0x00}, // CHAR_DEGREE
  {0x00, 0x0A, 0x1F, 0x1F, 0x0E, 0x04, 0x00, 0x00}, // CHAR_HEART
  {0x10, 0x18, 0x1C, 0x1E, 0x1C, 0x18, 0x10, 0x00}, // CHAR_ARROW
  {0x04, 0x04, 0x0A, 0x0A, 0x11, 0x15, 0x0E, 0x00}, // CHAR_HEAT (flame)
  {0x00, 0x15, 0x0E, 0x1F, 0x0E, 0x15, 0x00, 0x00}  // CHAR_COOL (snowflake)
};

const unsigned long displayRefreshMs = 250;

void initLcd() {
  lcd.init();
  lcd.backlight(); //lcd.noBacklight();

  // create symbols from the bitmaps
  for (uint8_t i = 0; i < CHAR_COUNT; i++) {
    uint8_t bitmap[8];
    memcpy_P(bitmap, customChars[i], sizeof(bitmap));
    lcd.createChar(i, bitmap);
  }

  lcd.home();
}

// true when the screen should be drawn: right after a change (screenRedraw) or every displayRefreshMs
bool displayDue() {
  if (screenRedraw || millis() - lastDrawAt >= displayRefreshMs) {
    screenRedraw = false;
    lastDrawAt = millis();
    return true;
  }
  return false;
}

void lcdChar(uint8_t c) {
  lcd.write(c);
}

// fill the rest of the line with spaces, len = chars already printed on this line
void lcdPad(int len) {
  while (len++ < 16) lcd.print(' ');
}

// print a flash string padded with spaces to the end of the line
void lcdLine(uint8_t row, const __FlashStringHelper *text) {
  lcd.setCursor(0, row);
  lcdPad(lcd.print(text));
}

// print a number right aligned with a fixed width and number of decimals, e.g. " 60.00"
void lcdFixed(double value, int width, int decimals) {
  char buf[16];
  dtostrf(value, width, decimals, buf);
  lcd.print(buf);
}

// print a number with 4 significant digits, e.g. "24.15", "0.1170", "1245"
void lcdNumber(double value, int width) {
  double a = fabs(value);
  int decimals = a >= 1000 ? 0 : a >= 100 ? 1 : a >= 10 ? 2 : a >= 1 ? 3 : 4;
  lcdFixed(value, width, decimals);
}

// print a temperature like " 60.00°C" (8 chars)
void lcdTemperature(double value) {
  lcdFixed(value, 6, 2);
  lcdChar(CHAR_DEGREE);
  lcd.print('C');
}

// print a duration as "h:mm" right aligned in 5 chars
void lcdDuration(uint16_t minutes, char separator) {
  uint16_t hours = minutes / 60;
  uint8_t mins = minutes % 60;
  if (hours < 10) lcd.print(' ');
  lcd.print(hours);
  lcd.print(separator);
  if (mins < 10) lcd.print('0');
  lcd.print(mins);
}

// ************************************************
// Splash
// ************************************************

void splashStep() {
  if (screenRedraw) {
    screenRedraw = false;
    lcd.setCursor(0, 0);
    lcd.print(F("Klabautermann"));
    lcd.setCursor(0, 1);
    lcd.print(F("PID-Controller "));
    lcdChar(CHAR_HEART);
  }

  if (millis() - stateEnteredAt >= 2000) {
    if (watchdogReset) {
      watchdogReset = false;
      enterFault(FAULT_WATCHDOG); // tell the user the program hung
    }
    else {
      changeState(NAV);
    }
  }
}

// ************************************************
// Messages: drawn by a function, closed by a click or after a timeout (0 = click only)
// ************************************************

void showMessage(void (*draw)(), OperatingState next, unsigned long timeoutMs) {
  messageDraw = draw;
  messageNext = next;
  messageTimeoutMs = timeoutMs;
  changeState(MESSAGE);
}

void messageStep() {
  if (displayDue() && messageDraw != nullptr) {
    messageDraw();
  }

  bool timedOut = messageTimeoutMs != 0 && millis() - stateEnteredAt >= messageTimeoutMs;
  if (getEncoderClick() || timedOut) {
    changeState(messageNext);
  }
}

// ************************************************
// Error screen: relay off until the user confirms
// ************************************************

void enterFault(FaultReason reason) {
  faultReason = reason;
  changeState(FAULT); // switches the relay off
#if ENABLE_SERIAL_LOG
  Serial.print(F("Error "));
  Serial.println(reason);
#endif
}

void faultStep() {
  if (displayDue()) {
    lcdLine(0, F("Error, relay off"));
    switch (faultReason) {
      case FAULT_SENSOR:    lcdLine(1, F("Sensor error")); break;
      case FAULT_OVERTEMP:  lcdLine(1, F("Overtemperature")); break;
      case FAULT_UNDERTEMP: lcdLine(1, F("Undertemperature")); break;
      case FAULT_NO_EFFECT: lcdLine(1, F("No temp. change")); break;
      case FAULT_WATCHDOG:  lcdLine(1, F("Watchdog reset")); break;
    }
  }

  // a sensor error can only be confirmed once the sensor works again
  if (getEncoderClick() && !sensorError) {
    changeState(NAV);
  }
}
