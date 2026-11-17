# HotplateCore

Shared heater control for ESP32 reflow hotplates, used by the DIY Modified Reflow Hot Plate and the OpenHotplate.

The library owns the heater, the thermocouple and the buzzer. It draws nothing: each board's sketch keeps its own screens, buttons, menu and extras, and talks to the library through one `HotplateCore` object.

## What's in it
- MAX31855 thermocouple, read every 250 ms
- Safety: sensor fault, over-temperature, "not heating" (thermocouple off the plate), "heater stuck on", loop watchdog
- PID with feedforward, driving an SSR (time-proportional window) or a MOSFET (PWM)
- Relay autotune for the PID gains and the feedforward model, with time estimates
- Reflow profiles: lookahead, waiting at the peak, warm start, cooldown alert; saved to flash
- Serial commands: `upload`, `pid`, `autotune`, `ff`, `stop`, `help`
- Non-blocking buzzer with distinct alert patterns (passive or active buzzer)

## Install
Clone into the Arduino libraries folder:

```
cd Documents/Arduino/libraries
git clone https://github.com/loic-daigle/HotplateCore.git
```

Requires the ESP32 Arduino core 3.x and the "Adafruit MAX31855 library".

## Use
```cpp
#include <HotplateCore.h>
HotplateCore hotplate;

void setup() {
  HotplateCore::forceHeaterOff(HEATER_PIN); // first line
  // ... screens, menu ...
  HotplateConfig cfg;
  cfg.heaterPin = HEATER_PIN;
  cfg.heaterDrive = HeaterDrive::SsrWindow; // or HeaterDrive::Pwm
  cfg.thermoClk = 18; cfg.thermoCs = 13; cfg.thermoDo = 37;
  cfg.buzzerPin = 7; cfg.buzzerToneHz = 4500; // 0 for an active buzzer
  hotplate.begin(cfg);
  hotplate.onEvent(onHotplateEvent);
  hotplate.enableWatchdog(); // last line
}

void loop() {
  hotplate.update(); // first: temperature, safety, heater, buzzer
  // ... screens read hotplate.temp(), hotplate.mode(), hotplate.phase() ...
  // ... and call hotplate.startReflow(i), startHeat(t), startAutotune(t), stop(), silence() ...
}
```

The full API, with comments, is in `src/HotplateCore.h`.

Nothing in `loop()` may block: the heater is only controlled inside `update()`, and the watchdog resets the chip if `loop()` stalls for 5 s.

## Changes
See [CHANGELOG.md](CHANGELOG.md). A change here affects every board that uses the library, so compile and test each one.
