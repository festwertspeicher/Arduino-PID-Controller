// ************************************************
// Safety monitoring while the relay is driven
// (the watchdog is set up in setup(), sensor errors are handled in loop())
// ************************************************

// dry run check: the temperature change and the average output over each time window
unsigned long noEffectWindowStart = 0;
double noEffectStartTemperature = 0;
double noEffectOutputSum = 0;
unsigned long noEffectSamples = 0;
unsigned long noEffectLastSample = 0;

bool limitArmed = false;  // set once the temperature was inside the limit, so a hot (or cold) start is no error

void startNoEffectWindow() {
  noEffectWindowStart = millis();
  noEffectLastSample = noEffectWindowStart;
  noEffectStartTemperature = Input;
  noEffectOutputSum = 0;
  noEffectSamples = 0;
}

// called when the output starts
void safetyReset() {
  startNoEffectWindow();
  limitArmed = false;
}

void safetyCheck() {
  if (!outputEnabled) {
    return;
  }

  // Dry run check: high average output over the whole window (short dips from the D part don't matter),
  // but the temperature hardly changed: probe outside the water, heater broken or unplugged
  if (noEffectMinutes != 0) {
    if (millis() - noEffectLastSample >= 1000) {  // sample the output once per second
      noEffectLastSample += 1000;
      noEffectOutputSum += Output;
      noEffectSamples++;
    }
    if (millis() - noEffectWindowStart >= (unsigned long)noEffectMinutes * 60000UL) {
      double averageOutput = noEffectSamples ? noEffectOutputSum / noEffectSamples : 0;
      double change = (controllerDirection == DIRECT) ? Input - noEffectStartTemperature
                                                      : noEffectStartTemperature - Input;
      if (averageOutput >= noEffectPowerPercent && change < noEffectMinChange) {
        enterFault(FAULT_NO_EFFECT);
        return;
      }
      startNoEffectWindow(); // fine, check the next window
    }
  }

  // Temperature limit relative to the setpoint: > 0 upper limit, < 0 lower limit, 0 = off
  if (tempLimit != 0) {
    double limit = Setpoint + tempLimit;
    bool outside = (tempLimit > 0) ? (Input > limit) : (Input < limit);
    if (!outside) {
      limitArmed = true;
    }
    else if (limitArmed) {
      enterFault(tempLimit > 0 ? FAULT_OVERTEMP : FAULT_UNDERTEMP);
    }
  }
}
