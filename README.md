Arduino-PID-Controller
============
A temperature controller for sous vide, water baths, fermentation fridges or room heating: an Arduino Nano switches a heater (or a cooler) through a solid state relay and keeps the temperature to a few hundredths of a degree.

It started from the [Adafruit Sous-Vide controller](https://github.com/adafruit/Sous_Viduino) by Bill Earl and has since been largely rewritten:

* cheap 1602 LCD with I²C backpack instead of the Adafruit RGB LCD Shield
* rotary encoder with push button instead of a keypad
* robust hardware with Schuko socket (not described in this repo yet)
* autotune that finds the PID values by itself, with error messages
* PI control with "proportional on measurement": hardly any overshoot when heating up
* heating or cooling
* relay cycle time per setup, from 0.5 s for a fast water bath to 5 min for a fan heater
* cook timer that starts when the setpoint is reached
* 10 programs for different setups; target temperature and cook timer are set independently
* two point sensor calibration and filtered readings
* safety: watchdog, relay off on sensor errors, dry run check, upper or lower temperature limit

## Pictures

![Front](/photos/front.jpg)
![Back](/photos/back.jpg)
![Electronics](/photos/electronic.jpg)

## Quick start

1. Install the [libraries](#libraries), open `pid/pid.ino` in the Arduino IDE and upload it (see [Flashing](#flashing)).
2. Put the probe and the heater in the water you will use, set the *Setpoint* and start *Autotune PID*. It takes about 20–30 minutes for a small water bath.
3. Start *Run ControlLoop*. From now on just set temperature and timer.

For another setup (a bigger pot, a fridge, a room) run autotune again and keep the result in its own program with *Save program*.

## Menu

Turn the encoder to choose, click to open. In a setting, turn to change the value and click to save it and go back. Fast turns change values faster.

| Item | Function |
|------|----------|
| Run ControlLoop | start the control, click to stop |
| Setpoint | target temperature in 0.1 °C steps |
| Cook timer | 5 minute steps up to 99:55, turn below 0:05 for *Off* |
| Autotune PID | finds P, I and D, see [Autotune](#autotune) |
| Tune P / I / D | set the PID values by hand, each step changes the value by 1 % |
| Cycle time | relay cycle time, 0.5 s to 5 min, see [Cycle time](#cycle-time) |
| Direction | Heat (direct) or Cool (reverse) |
| Dry run check | time window and minimum temperature change, see [Safety](#safety) |
| Temp. limit | maximum (+) or minimum (−) relative to the setpoint, 0 = off, see [Safety](#safety) |
| Calibrate | two point sensor calibration, see [Sensor calibration](#sensor-calibration) |
| Load program | load one of the 10 programs; setpoint and cook timer stay |
| Save program | store all current settings except setpoint and cook timer in a program |

## Run screen

```
T 60.00°C   1:30     target temperature, cook timer
A 59.87°C ~  87%     actual temperature, relay symbol, output
```

The **output** in % is the power the controller asks for. While heating up it is 100 %, near the setpoint it drops and settles at what is needed to make up for the heat losses, often 10–20 % for a water bath. The **flame** (a snowflake when cooling) shows when the relay is on.

The **cook timer** shows the set time until the temperature is within 0.5 °C of the setpoint, then the remaining time with a blinking colon. When it has run out, the display alternates between *Done!* and the time since then. **The temperature is still held**: letting food cool down slowly would be the bigger risk. Click to stop.

## Cycle time

The relay can only be on or off, so the output is turned into an on time per cycle: 40 % of a 10 s cycle is 4 s on and 6 s off. The cycle time is set per program, in steps of 0.1 s up to 2 s, 0.5 s up to 10 s, 5 s up to 1 min and 15 s up to 5 min.

| Setup | Cycle time |
|-------|-----------|
| small, fast water bath with an SSR | 1–2 s (default 2 s) |
| big pot, fermentation fridge | 10–30 s |
| fan heater for a big room, mechanical relay | 60–120 s |

A long cycle switches less often, which spares fans, compressors and relay contacts. Below about 1 s there is nothing to gain: the relay is switched in 16 ms steps, so a 0.5 s cycle can only set the power in steps of about 3 %. In simulations a 2 l water bath deviated from the setpoint by 0.03 °C on average at 2 s and by 0.06 °C at 0.5 s; a room with a 2000 W fan heater stayed within 0.03 °C at 60 s and within 0.06 °C at 120 s.

There is at most one pulse per cycle, always at its start; a higher output takes effect with the next cycle. Pulses shorter than 20 ms or 1 % of the cycle are skipped, so a relay never clicks for a few milliseconds. Run autotune again after a big change of the cycle time.

## Autotune

Autotune heats (or cools) to the setpoint with full power, then switches the relay fully on below and fully off above the setpoint (± 0.2 °C). From the size and length of the resulting swings it calculates the PID values (Ziegler-Nichols PI rule, D = 0). The display shows *ramp* while heating up and *tune* with the number of swings counted so far. Click cancels.

How long it takes depends on the setup: about 20–30 minutes for a 2 l water bath, about 2.5 hours for a big room. Autotune gives up after 3 hours (`aTuneTimeoutMs` in `config.h`).

Error messages: *Timeout*, *Temp. runaway* (temperature more than 10 °C away from the setpoint), *Invalid result*.

PID values are in % output per °C (I per second, D in seconds). Without autotune a new program starts with P 28, I 0.17, D 0, found for a 2 l water bath with a 700 W heater. **Run autotune once for every new setup.**

## Programs

A program holds everything that belongs to one setup: P, I, D, cycle time, direction, dry run check, temperature limit and sensor calibration. **Setpoint and cook timer are not part of a program**: they stay when you load another program and are kept over a restart on their own.

One program is always active (marked `*` behind its number), and every change is saved to it.

* **Load program:** turn to a program; the second line shows its P value and direction, or *empty*. Click to load it.
* **Save program:** turn to a program and click. All current settings except setpoint and cook timer are stored there, and that program becomes the active one.

Example: run autotune with the water bath and save it as program 1, then with the big pot and save it as program 2. From then on load the program for the pot you use and just set temperature and timer.

An empty program starts with the default values. The number of programs is set in `config.h` (at most 20 fit into the EEPROM). Programs of the previous version of this firmware are taken over when the new one starts; of the original firmware only the setpoint.

## Safety

On any of these errors the relay is switched off and the error is shown until it is confirmed with a click:

| Error | Cause |
|-------|-------|
| Sensor error | no valid reading for 3 s: probe unplugged, cable broken, transmission errors. Can only be confirmed when the sensor works again |
| No temp. change | dry run check: the average output was above 80 % for the set time, but the temperature changed less than the set minimum. Probe lying outside the water, heater broken or unplugged |
| Overtemperature | the temperature rose further above the setpoint than a positive temperature limit allows |
| Undertemperature | the temperature fell further below the setpoint than a negative temperature limit allows |
| Watchdog reset | the program hung and was restarted |

**Dry run check:** set per program: the time window (5 minutes to 10 hours) and the minimum change (0.1–10 °C), or turn the time to *Off*. Default: 1.0 °C in 10 minutes. For big or slow setups (a big pot, a weak heater, a fridge, a room) use a longer time or a smaller change, or switch it off. The first click moves from the time to the change, the second saves.

**Temperature limit:** set per program relative to the setpoint, in 0.5 °C steps from −50 to +50 °C. A positive value is a maximum for heating (default +10 °C), a negative value a minimum for cooling, for example −3 °C as frost protection for a fermentation fridge at 12 °C. The screen also shows the resulting absolute temperature; 0 switches the limit off. It only becomes active once the temperature has been inside it, so starting with a bath that is too hot (or a fridge that is too cold) is no error.

**Watchdog:** if the program hangs for 2 seconds, the controller restarts with the relay off and reports it. The old bootloader of many Nano clones cannot handle this and keeps restarting until the power is switched off. The relay stays off, so it is safe, but burning Optiboot fixes it (see [Flashing](#flashing)).

**None of this protects against a solid state relay that fails shorted**, the most common way SSRs fail: it then conducts permanently, whatever the Arduino does. For unattended use put a thermal fuse or a thermostat in series with the heater.

## Sensor calibration

The DS18B20 linearizes internally; its remaining error is mostly an offset and a small gain error. *Calibrate* corrects both with two points:

1. **Low point:** put the probe in ice water (lots of crushed ice, little water, stir). Wait until the `*` behind *Raw* appears (reading stable for 30 s). The reference is preset to 0.00 °C. Click.
2. **High point:** put the probe in boiling water and wait for the `*`. The reference is preset to 100.00 °C, but water boils at 100 °C only at sea level: subtract about 1 °C per 300 m altitude. Set the reference and click.

With one point the reading is shifted (offset); with both points it is corrected along the straight line through them: `Actual = Raw × Gain + Offset`. Gain and offset are shown after each point. Any reference thermometer works instead of ice and boiling water, as long as the points are at least 20 °C apart.

A point is rejected if it is more than 5 °C away from the reading, if the points are less than 20 °C apart or if the gain is off by more than 5 %. *Reset* removes both points. The calibration is stored per program.

## Hardware

| Part | Nano pin |
|------|----------|
| SSR (control input) | D10 |
| Rotary encoder A / B | D2 / D3 |
| Encoder push button (HIGH when not pressed) | D4 |
| DS18B20 data (4.7 kΩ pull-up to 5 V) | D8 |
| LCD 1602 with I²C backpack, address 0x27 | A4 (SDA) / A5 (SCL) |

Pins, LCD address and all other hardware settings are in [`pid/config.h`](pid/config.h).

## Flashing

Board **Arduino Nano**. Most Nano clones have the old bootloader: choose processor **ATmega328P (Old Bootloader)**. If the upload ends with `programmer is not responding` / `not in sync`, the processor setting does not match the bootloader.

**Optiboot** (recommended) fixes the restart loop after a watchdog reset and leaves 1.5 KB more flash, which this firmware can use (it needs about 28 of the 30 KB the old bootloader leaves). You need an ISP programmer: a second Arduino with the ArduinoISP sketch, or a USBasp.

1. Upload *File → Examples → 11.ArduinoISP → ArduinoISP* to the second Arduino.
2. Connect its D10 to RST of the controller's Nano, D11, D12 and D13 to the same pins, and 5 V and GND. Put a 10 µF capacitor between RESET (+) and GND (−) of the *programming* Arduino. Disconnect the controller from mains.
3. Choose board **Arduino Uno**, programmer **Arduino as ISP**, and *Tools → Burn Bootloader*.
4. From then on, upload to the controller directly over USB with board **Arduino Uno**. The Nano has the same chip; the Uno setting reserves only 0.5 KB for the bootloader instead of 2 KB.

`ENABLE_SERIAL_LOG 0` in `config.h` switches the serial log (CSV every 10 s: temperature, output, setpoint, 57600 baud) off and saves another 1.5 KB.

## Code

The sketch is split into tabs: `pid.ino` (globals, setup, loop and state machine), `autotune`, `calibration`, `display`, `encoder`, `menu`, `output` (relay, run mode, cook timer), `profiles` (programs in EEPROM), `safety` and `sensor` (own DS18B20 driver), plus `config.h` and `types.h`. Every state does one short step and returns to `loop()`; nothing blocks, so the watchdog can watch the whole program.

## Todo

- [ ] socket for other probes (e.g. PT1000 with a MAX31865 board) and a sensor selection menu or auto detection; programs already reserve a sensor type field. The DS18B20 already runs at its maximum of 12 bit / 0.0625 °C, higher resolution needs a different sensor
- [ ] panel socket for the probe (M12, 4 pin, A coded)
- [ ] second, mechanical relay in series with the SSR, opened by the Arduino on every error (SSRs usually fail shorted)
- [ ] buzzer for the end of the cook timer and for errors (needs another timer than Timer2, which drives the relay)
- [ ] Neutrik panel mount USB socket (NAUSB series) to flash the firmware and read the log without opening the case
- [ ] burn the Optiboot bootloader
- [ ] add the schematic of the hardware to this repo
- [ ] zero crossing detection with an optocoupler (not needed with a zero crossing SSR)
- [x] sensor calibration (two point)
- [x] programs for different setups
- [x] error messages when autotune fails
- [x] filtered temperature readings
- [x] aligned display with trailing zeros
- [x] special LCD characters as an array

## Libraries

Install these in the Arduino library manager:

* [PID](https://github.com/br3ttb/Arduino-PID-Library) by Brett Beauregard, version 1.2 or newer
* [LiquidCrystal I2C](https://github.com/johnrickman/LiquidCrystal_I2C) 1.1.2 (the code uses `lcd.init()`)
* [OneWire](https://github.com/PaulStoffregen/OneWire)
* [RotaryEncoder](https://github.com/mathertel/RotaryEncoder) by Matthias Hertel

The PID AutoTune and DallasTemperature libraries of earlier versions are no longer needed.
