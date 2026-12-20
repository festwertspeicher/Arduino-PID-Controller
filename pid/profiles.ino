// ************************************************
// Profiles in EEPROM
// ************************************************

// EEPROM layout. Addresses 0..31 hold the settings of the old firmware (before programs). Its setpoint is
// taken over on the first start; its PID values are not: they were tuned for "proportional on error" and
// heat far too slowly with "proportional on measurement".
const int oldSpAddress = 0;

const int eeSetpointAddress = 32;  // target temperature, the same for all programs
const float defaultSetpoint = 60;
const int eeTimerAddress = 36;     // cook timer in minutes, the same for all programs
const int eeMagicAddress = 64;
const uint16_t eeMagic = 0x5037;   // "P7": profile layout version 7 (cycle time per program in 0.1 s)
const uint16_t eeMagicV6 = 0x5036; // "P6": cycle time in whole seconds, converted on the first start
const uint16_t eeMagicV5 = 0x5035; // "P5": without cycle time, migrated on the first start
const int eeActiveProfileAddress = 66;
const int eeProfilesAddress = 68;
static_assert(eeProfilesAddress + numProfiles * sizeof(Profile) <= 1024, "too many program slots for the EEPROM");

int profileAddress(uint8_t index) {
  return eeProfilesAddress + index * sizeof(Profile);
}

Profile defaultProfile() {
  Profile p;
  // a usable start without autotune, determined for a 2 l water bath with a 700 W heater; run autotune for your setup
  p.kp = 28;
  p.ki = 0.17;
  p.kd = 0;
  p.direction = DIRECT;
  p.sensorType = 0;
  p.noEffectMinutes = defaultNoEffectMinutes;
  p.noEffectMinChange = defaultNoEffectMinChange;
  p.tempLimit = defaultTempLimit;
  p.cycleTenths = defaultCycleTenths;
  p.cal.points = 0;
  p.cal.lowRaw = 0;
  p.cal.lowRef = 0;
  p.cal.highRaw = 100;
  p.cal.highRef = 100;
  return p;
}

float readOldValue(int address, float fallback, float scale) {
  float value;
  EEPROM.get(address, value);
  return isfinite(value) ? value / scale : fallback;
}

// first start with this firmware: create all profiles, take over the setpoint of the old firmware
void initProfiles() {
  Profile p = defaultProfile();
  for (uint8_t i = 1; i < numProfiles; i++) {
    EEPROM.put(profileAddress(i), p);
  }

  EEPROM.put(profileAddress(0), p);

  EEPROM.put(eeSetpointAddress, readOldValue(oldSpAddress, defaultSetpoint, 1));
  EEPROM.put(eeTimerAddress, (uint16_t)0);
  EEPROM.update(eeActiveProfileAddress, 0);
  EEPROM.put(eeMagicAddress, eeMagic);
}

// programs of layout version 5 had no cycle time: they get the default (the former fixed 2 s)
void migrateProfilesV5() {
  // the new programs are bigger: go from the last to the first so no old program is overwritten before it is read
  for (int i = numProfiles - 1; i >= 0; i--) {
    ProfileV5 old;
    EEPROM.get(eeProfilesAddress + i * sizeof(ProfileV5), old);
    Profile p;
    p.kp = old.kp;
    p.ki = old.ki;
    p.kd = old.kd;
    p.direction = old.direction;
    p.sensorType = old.sensorType;
    p.cal = old.cal;
    p.noEffectMinutes = old.noEffectMinutes;
    p.noEffectMinChange = old.noEffectMinChange;
    p.tempLimit = old.tempLimit;
    p.cycleTenths = defaultCycleTenths;  // an empty slot stays empty: its kp is still NaN
    EEPROM.put(profileAddress(i), p);
  }
  EEPROM.put(eeMagicAddress, eeMagic);
}

// layout version 6 stored the cycle time in seconds, the layout is the same
void migrateProfilesV6() {
  for (uint8_t i = 0; i < numProfiles; i++) {
    Profile p = readProfile(i);
    if (p.cycleTenths <= maxCycleTenths / 10) {
      p.cycleTenths *= 10;
      EEPROM.put(profileAddress(i), p);
    }
  }
  EEPROM.put(eeMagicAddress, eeMagic);
}

Profile readProfile(uint8_t index) {
  Profile p;
  EEPROM.get(profileAddress(index), p);
  return p;
}

// a slot that was never written holds 0xFF bytes, its Kp reads as NaN
bool profileStored(const Profile &p) {
  return isfinite(p.kp);
}

// all current values except setpoint and timer as a profile (the reserved fields of the active slot are kept)
Profile currentProfile() {
  Profile p = readProfile(activeProfile);
  if (!profileStored(p)) p = defaultProfile();
  p.kp = Kp;
  p.ki = Ki;
  p.kd = Kd;
  p.direction = controllerDirection;
  p.noEffectMinutes = noEffectMinutes;
  p.noEffectMinChange = noEffectMinChange;
  p.tempLimit = tempLimit;
  p.cycleTenths = cycleTenths;
  p.cal = cal;
  return p;
}

// ************************************************
// Save any parameter changes to the active profile
// ************************************************
void saveParameters() {
  EEPROM.put(profileAddress(activeProfile), currentProfile()); // only writes bytes that changed
  EEPROM.put(eeSetpointAddress, (float)Setpoint);
  EEPROM.put(eeTimerAddress, cookMinutes);
}

// store the current values (except setpoint and timer) in another slot and make it the active one
void saveToProgram(uint8_t index) {
  EEPROM.put(profileAddress(index), currentProfile());
  activeProfile = index;
  EEPROM.update(eeActiveProfileAddress, activeProfile);
}

// apply direction and PID values to the controller
void applyTunings() {
  myPID.SetControllerDirection(controllerDirection);
  myPID.SetTunings(Kp, Ki, Kd, pidProportionalMode);
}

// make another profile the active one and load it, setpoint and timer stay
void selectProfile(uint8_t index) {
  activeProfile = index;
  EEPROM.update(eeActiveProfileAddress, activeProfile);
  loadParameters();
}

// ************************************************
// Load the active profile from EEPROM
// ************************************************
void loadParameters() {
  uint16_t magic;
  EEPROM.get(eeMagicAddress, magic);
  if (magic == eeMagicV5) {
    migrateProfilesV5();
  }
  else if (magic == eeMagicV6) {
    migrateProfilesV6();
  }
  else if (magic != eeMagic) {
    initProfiles();
  }

  activeProfile = EEPROM.read(eeActiveProfileAddress);
  if (activeProfile >= numProfiles) {
    activeProfile = 0;
  }

  Profile p = readProfile(activeProfile);
  Profile d = defaultProfile();

  // Use defaults if EEPROM values are invalid
  float sp;
  EEPROM.get(eeSetpointAddress, sp);
  Setpoint = (isfinite(sp) && sp >= -50 && sp <= 125) ? sp : defaultSetpoint;
  Kp = (isfinite(p.kp) && p.kp >= 0) ? p.kp : d.kp;
  Ki = (isfinite(p.ki) && p.ki >= 0) ? p.ki : d.ki;
  Kd = (isfinite(p.kd) && p.kd >= 0) ? p.kd : d.kd;
  controllerDirection = (p.direction == REVERSE) ? REVERSE : DIRECT;
  uint16_t minutes;
  EEPROM.get(eeTimerAddress, minutes);
  cookMinutes = (minutes <= timerMaxMinutes) ? minutes : 0;
  noEffectMinutes = (p.noEffectMinutes <= noEffectMaxMinutes) ? p.noEffectMinutes : d.noEffectMinutes;
  noEffectMinChange = (isfinite(p.noEffectMinChange) && p.noEffectMinChange >= 0.1 && p.noEffectMinChange <= noEffectMaxChange)
                      ? p.noEffectMinChange : d.noEffectMinChange;
  tempLimit = (isfinite(p.tempLimit) && fabs(p.tempLimit) <= tempLimitMax) ? p.tempLimit : d.tempLimit;
  cycleTenths = (p.cycleTenths >= minCycleTenths && p.cycleTenths <= maxCycleTenths) ? p.cycleTenths : d.cycleTenths;
  setCycleTime(cycleTenths);

  cal = p.cal;
  if (computeCalibration(cal, &calGain, &calOffset) != CAL_OK) {
    cal = d.cal; // corrupt calibration: fall back to uncalibrated
    computeCalibration(cal, &calGain, &calOffset);
  }

  applyTunings();
  Input = rawTemperature * calGain + calOffset;
}
