// ************************************************
// Rotary encoder and push button
// ************************************************

bool encoderDirection[] = {false, false}; // the last two turns of the encoder, to check if there was a direction change. anti-clockwise => false; clockwise => true
int encoderRepeatsMultiplier = 0;

// Button debouncing
const unsigned long buttonDebounceMs = 30;
bool buttonState = true;            // debounced button state, not clicked => true
unsigned long buttonLastChange = 0;

// This interrupt routine will be called on any change of one of the input signals coming from the encoder
void checkPosition() {
  encoder.tick(); // just call tick() to check the state.
}

void initEncoder() {
  // the encoder object already set both pins to INPUT_PULLUP (common ground)
  attachInterrupt(digitalPinToInterrupt(PIN_ENCODER1), checkPosition, CHANGE);
  attachInterrupt(digitalPinToInterrupt(PIN_ENCODER2), checkPosition, CHANGE);
  pinMode(PIN_BUTTON, INPUT);
}

// steps turned since the last call, positive = clockwise
int getEncoderRotation() {
  encoder.tick(); // check the encoder state
  int newPos = encoder.getPosition();

  if (newPos != 0) {
    //save new direction of rotation in array, move the last direction in the array
    encoderDirection[0] = encoderDirection[1];
    encoderDirection[1] = (newPos > 0);

    encoder.setPosition(0); // reset encoder position
  }
  return newPos;
}

// true once when the button is released after a press (debounced)
bool getEncoderClick() {
  bool reading = digitalRead(PIN_BUTTON);
  unsigned long now = millis();

  if (reading != buttonState && now - buttonLastChange > buttonDebounceMs) {
    buttonLastChange = now;
    buttonState = reading;
    return buttonState == true; // not clicked => true, so this is the release
  }
  return false;
}

/**
 * Read the encoder with acceleration for fast turns.
 *
 * @param maxAcceleration    maximum Acceleration.
 * @param longCutoff         Time Between Encoder Ticks for Normal Acceleration (factor 1)
 * @param shortCutoff        Time Between Encoder Ticks for Maximum Acceleration (factor maxAcceleration)
 * @param maxEncoderRepeatsMultiplier  how many fast repeats increase the acceleration
 */
float getEncoderRotationAccelerated(float maxAcceleration, float longCutoff, float shortCutoff, int maxEncoderRepeatsMultiplier) {
  int newPos = getEncoderRotation();

  if (newPos != 0) {
    unsigned long ms = encoder.getMillisBetweenRotations();

    if (ms < longCutoff) {
      // limit to maximum acceleration
      if (ms < shortCutoff) {
        ms = shortCutoff;
      }

      encoderRepeatsMultiplier++; // add one repeat

      if (encoderDirection[0] != encoderDirection[1]) { // reset multiplier if direction changes
        encoderRepeatsMultiplier = 0;
      }

      if (encoderRepeatsMultiplier >= maxEncoderRepeatsMultiplier) { // don't let repeats multiplier get bigger than max setting
        encoderRepeatsMultiplier = maxEncoderRepeatsMultiplier;
      }

      float pitch = -1 / (longCutoff - shortCutoff);
      float b = -1 * pitch * longCutoff;
      float speedMultiplier = pitch * ms + b;

      // detected tick + speed multiplier * how many time the encoder was repeated accelerated * max Acceleration * detected tick
      return newPos + speedMultiplier * (encoderRepeatsMultiplier + 1) * maxAcceleration * newPos;
    }
    else {
      encoderRepeatsMultiplier = 0; // reset repeats multiplier
    }
  }
  return newPos;
}

// the acceleration settings used by all value screens
float getEncoderSteps() {
  return getEncoderRotationAccelerated(2, 50, 20, 4);
}
