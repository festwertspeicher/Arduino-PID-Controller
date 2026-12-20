// ************************************************
// DS18B20 temperature sensor (exactly one sensor on the bus)
// Small own driver instead of the DallasTemperature library: saves flash and never blocks.
// ************************************************

const uint8_t DS_SKIP_ROM = 0xCC;
const uint8_t DS_CONVERT = 0x44;
const uint8_t DS_READ_SCRATCHPAD = 0xBE;
const uint8_t DS_WRITE_SCRATCHPAD = 0x4E;
const uint8_t DS_RESOLUTION_12BIT = 0x7F;

unsigned long conversionStartedAt = 0;
bool conversionRunning = false;
bool filterInitialized = false;
unsigned long lastValidReading = 0;

// reset pulse, then address the (only) sensor. false if no sensor answers.
bool sensorCommand(uint8_t command) {
  if (!oneWire.reset()) {
    return false;
  }
  oneWire.write(DS_SKIP_ROM);
  oneWire.write(command);
  return true;
}

void initSensor() {
  // 12 bit = 0.0625 °C, the maximum of the DS18B20 (also the factory default)
  if (sensorCommand(DS_WRITE_SCRATCHPAD)) {
    oneWire.write(0);  // TH alarm, unused
    oneWire.write(0);  // TL alarm, unused
    oneWire.write(DS_RESOLUTION_12BIT);
  }
  lastValidReading = millis();
  startConversion();
}

void startConversion() {
  conversionRunning = sensorCommand(DS_CONVERT);
  conversionStartedAt = millis();
}

// Dallas/Maxim CRC8 (polynomial x^8 + x^5 + x^4 + 1)
uint8_t crc8(const uint8_t *data, uint8_t len) {
  uint8_t crc = 0;
  while (len--) {
    uint8_t b = *data++;
    for (uint8_t i = 0; i < 8; i++) {
      uint8_t mix = (crc ^ b) & 0x01;
      crc >>= 1;
      if (mix) crc ^= 0x8C;
      b >>= 1;
    }
  }
  return crc;
}

// read the result of the last conversion, false on any transmission error
bool readScratchpad(double *temperature) {
  if (!sensorCommand(DS_READ_SCRATCHPAD)) {
    return false;
  }
  uint8_t data[9];
  for (uint8_t i = 0; i < 9; i++) {
    data[i] = oneWire.read();
  }
  if (crc8(data, 8) != data[8]) {
    return false;
  }
  int16_t raw = (int16_t)((data[1] << 8) | data[0]);
  *temperature = raw / 16.0;
  return true;
}

// Non-blocking: picks up a finished conversion, filters it and starts the next one.
void readTemperature() {
  if (millis() - conversionStartedAt >= sensorConversionMs) {
    double reading;
    if (conversionRunning && readScratchpad(&reading)) {
      // the DS18B20 reports 85 °C after a power glitch, ignore that if it's an implausible jump
      bool powerOnReset = (reading == 85.0) && filterInitialized && (fabs(reading - rawTemperature) > 5);

      if (!powerOnReset) {
        if (!filterInitialized) {
          rawTemperature = reading;
          filterInitialized = true;
        }
        else {
          rawTemperature += filterAlpha * (reading - rawTemperature);
        }
        lastValidReading = millis();
        sensorError = false;
      }
    }
    startConversion();
  }

  if (millis() - lastValidReading > sensorTimeoutMs) {
    sensorError = true;
    filterInitialized = false;
  }

  Input = rawTemperature * calGain + calOffset;
}
