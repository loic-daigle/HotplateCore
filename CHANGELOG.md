# HotplateCore changelog

Every board that uses this library gets these changes on its next compile.
After a change, compile and test each board.

Boards using it:
- DIY Modified Reflow Hot Plate: `Diy-ESP32-Hotplate/Code/Hotplate_Code`
  (ESP32-S3, mains heater on an SSR, passive buzzer, 320x172, 3 buttons, latchFaults = false)
- OpenHotplate: `OpenHotplate/firmware/Hotplate`
  (ESP32, DC heater on a MOSFET with PWM, active buzzer, 160x80, 2 buttons, latchFaults = true)

## 1.2.0 (2026-11-30)
Default profiles 2 and 3 are now real solder pastes instead of "Test 1" and "Test 2":
- Profile 2, `Sn63Pb37` (leaded): soak ~150 C, peak 220 C at 225 s, ~75 s above 183 C, ends at 315 s
- Profile 3, `SAC305` (lead-free): soak ~165 C, peak 245 C at 250 s, ~65 s above 217 C, ends at 335 s

Profile names always come from the defaults, but steps saved with the `upload` serial command
are loaded from flash in their place. A board that had custom steps uploaded to slot 2 or 3 keeps
those steps under the new name. Upload the steps again, or erase flash, to get the new curves.

## 1.1.0 (2026-11-11)
Sounds, told apart by rhythm (works on passive and active buzzers):
- Fault alarm: 3 rapid beeps every 1.2 s while the fault is present, for any fault, even when idle,
  until `silence()`. A stuck-on heater can't be silenced. Replaces 5 beeps once (during a run only).
- Remove the board (cooldown): 3 x 300 ms, repeated every 5 s, 4 times or until `silence()`. Was 2 short beeps once.
- Heat mode: 2 short beeps and a "Temperature reached" message when the setpoint is reached. Was silent.
- Peak not reached in time: 2 short beeps. Was silent.
- Reflow done and autotune done: 1 long 1.5 s beep. Was 3 x 1 s and 3 short.
- New: `beep()` takes optional repeat groups; `alarmActive()`, `silence()`.
Sketches should call `hotplate.silence()` when a button is pressed while `hotplate.buzzerBusy()` or `hotplate.alarmActive()`.

## 1.0.0 (2026-11-11)
Extracted from the DIY hotplate sketch (`Hotplate_Code`), behaviour unchanged:
- Thermocouple read every 250 ms with light filtering; sensor, over-temp, not-heating and stuck-on faults
- PID once per sample, derivative on measurement over ~2 s, conditional integration
- Feedforward (heat loss + ramp) learned by autotune
- Relay autotune (Tyreus-Luyben), with time estimates that learn from each run
- Reflow: 10 s lookahead, waits at the peak, starts partway in on a warm plate, cooldown beep
- Serial commands: upload, pid, autotune, ff, stop, help
- Non-blocking buzzer (passive with tone, or active)

New compared with the sketch:
- `HeaterDrive::Pwm` for DC heaters on a MOSFET (not used yet)
- `latchFaults` option
- Settings stored in their own flash namespace, `hpcore` (the old sketch used `OpenHotplate`)
