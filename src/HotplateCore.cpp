// Core: setup, temperature sampling, safety checks, runs, buzzer, logging
#include "HotplateCore.h"
#include "HotplateConstants.h"
#include <Adafruit_MAX31855.h>

using namespace hpc;

// -------------------- Setup --------------------
void HotplateCore::forceHeaterOff(int pin, bool activeHigh)
{
  if (pin < 0)
    return;
  digitalWrite(pin, activeHigh ? LOW : HIGH); // Set the level first so the pin never glitches on
  pinMode(pin, OUTPUT);
  digitalWrite(pin, activeHigh ? LOW : HIGH);
}

bool HotplateCore::begin(const HotplateConfig &config)
{
  cfg = config;
  forceHeaterOff(cfg.heaterPin, cfg.heaterActiveHigh);
  if (cfg.heaterDrive == HeaterDrive::Pwm && cfg.heaterPin >= 0)
  {
    pwmMax = (1UL << cfg.pwmResolutionBits) - 1;
    ledcAttach(cfg.heaterPin, cfg.pwmFrequency, cfg.pwmResolutionBits);
  }
  heaterWrite(false);

  if (cfg.buzzerPin >= 0)
  {
    pinMode(cfg.buzzerPin, OUTPUT);
    digitalWrite(cfg.buzzerPin, LOW);
  }

  Serial.println("HotplateCore " HOTPLATECORE_VERSION);

  // Flash storage. Keep going without it: control still works, settings just aren't saved.
  prefsOk = prefs.begin(cfg.prefsNamespace, false);
  if (!prefsOk)
    Serial.println("HotplateCore: ERROR, can't open flash storage. Settings won't be saved.");

  loadDefaultProfiles();
  if (prefsOk)
  {
    Kp = prefs.getDouble("kp", Kp);
    Ki = prefs.getDouble("ki", Ki);
    Kd = prefs.getDouble("kd", Kd);
    ffEnabled = prefs.getBool("ff_on", false);
    ffLossPerC = prefs.getFloat("ff_loss", 0);
    ffSecPerC = prefs.getFloat("ff_secpc", 0);
    ffAmbient = prefs.getFloat("ff_amb", 25);
    if (ffLossPerC <= 0)
      ffEnabled = false;
    atEstRate = constrain(prefs.getFloat("at_rate", atEstRate), 0.02f, 5.0f);
    atEstPeriodS = constrain(prefs.getFloat("at_period", atEstPeriodS), 10.0f, 1800.0f);
    loadProfiles();
  }

  // Thermocouple
  bool ok = true;
  thermocouple = new Adafruit_MAX31855(cfg.thermoClk, cfg.thermoCs, cfg.thermoDo);
  if (!thermocouple->begin())
  {
    Serial.println("HotplateCore: ERROR, MAX31855 setup failed.");
    ok = false;
  }
  double testTemp = thermocouple->readCelsius();
  if (isnan(testTemp))
  {
    Serial.println("HotplateCore: thermocouple fault at boot:");
    uint8_t e = thermocouple->readError();
    if (e & MAX31855_FAULT_OPEN)
      Serial.println("  open - no connection");
    if (e & MAX31855_FAULT_SHORT_GND)
      Serial.println("  shorted to GND");
    if (e & MAX31855_FAULT_SHORT_VCC)
      Serial.println("  shorted to VCC");
    ok = false;
  }
  else
  {
    Serial.println("Thermocouple " + String(testTemp, 2) + " C, cold junction " + String(thermocouple->readInternal(), 2) + " C");
  }

  resetPid();
  Serial.println("PID " + String(Kp, 3) + "," + String(Ki, 4) + "," + String(Kd, 3));
  printFeedforward();
  return ok;
}

void HotplateCore::enableWatchdog()
{
  // The heater pin goes back to its reset state (input, pulled by the board) on a reset
  enableLoopWDT();
}

void HotplateCore::update()
{
  sampleTemperature();
  controlTick();

  // Fault alarm: 3 rapid beeps every 1.2 s while a fault is present, until silenced
  unsigned long now = millis();
  if (alarmActive() && !buzzerBusy() && now - lastAlarmBurstMs >= 1200)
  {
    beep(3, 80, 80);
    lastAlarmBurstMs = now;
  }
  serviceBuzzer();

  logTemperature();
}

void HotplateCore::emit(HotplateEvent event, const char *text)
{
  if (eventCallback)
    eventCallback(event, text);
}

// -------------------- Temperature and safety --------------------
const char *HotplateCore::faultText(HeaterFault fault)
{
  switch (fault)
  {
  case HeaterFault::Sensor:
    return "Sensor fault";
  case HeaterFault::OverTemp:
    return "Over temp";
  case HeaterFault::NoRise:
    return "Not heating";
  case HeaterFault::StuckOn:
    return "Heater stuck ON";
  default:
    return "";
  }
}

// Reads the thermocouple every TEMP_SAMPLE_MS and runs the safety checks
void HotplateCore::sampleTemperature()
{
  unsigned long now = millis();
  if (now - lastTempSampleMs < TEMP_SAMPLE_MS)
    return;
  lastTempSampleMs = now;

  double reading = thermocouple->readCelsius();
  if (isnan(reading))
  {
    heaterDuty = 0; // Off until the PID runs again on a good reading
    heaterWrite(false);
    sensorFaultCount++;
    if (sensorFaultCount == SENSOR_FAULT_LIMIT)
    {
      uint8_t e = thermocouple->readError();
      if (e & MAX31855_FAULT_OPEN)
        Serial.println("FAULT: Thermocouple is open - no connections.");
      if (e & MAX31855_FAULT_SHORT_GND)
        Serial.println("FAULT: Thermocouple is short-circuited to GND.");
      if (e & MAX31855_FAULT_SHORT_VCC)
        Serial.println("FAULT: Thermocouple is short-circuited to VCC.");
      tempOk = false;
      raiseFault(HeaterFault::Sensor);
    }
    return;
  }

  sensorFaultCount = 0;
  if (heaterFault == HeaterFault::Sensor && !cfg.latchFaults)
  {
    heaterFault = HeaterFault::None;
    Serial.println("Thermocouple readings are back.");
  }

  // Over-temperature uses the raw reading so the filter can't delay it
  if (reading >= cfg.maxTemp)
    raiseFault(HeaterFault::OverTemp);
  else if (heaterFault == HeaterFault::OverTemp && !cfg.latchFaults && reading < cfg.maxTemp - 10)
    heaterFault = HeaterFault::None;

  if (!tempOk)
    currentTemp = reading;
  else
    currentTemp += 0.5f * (float(reading) - currentTemp);
  tempOk = true;
  tempSampleCount++;

  checkHeaterHealth(now);
}

void HotplateCore::checkHeaterHealth(unsigned long now)
{
  // Driven hard but not warming: thermocouple off the plate, heater or SSR open
  if (isRunning() && heaterDuty >= RUNAWAY_DUTY)
  {
    if (highDutySinceMs == 0 || currentTemp >= highDutyStartTemp + RUNAWAY_MIN_RISE_C)
    {
      highDutySinceMs = now;
      highDutyStartTemp = currentTemp;
    }
    else if (now - highDutySinceMs >= RUNAWAY_WINDOW_MS)
    {
      raiseFault(HeaterFault::NoRise);
      highDutySinceMs = 0;
    }
    else
    {
      // A heavy plate keeps cooling for a while after the heater turns on,
      // so the rise is counted from the lowest point
      highDutyStartTemp = min(highDutyStartTemp, currentTemp);
    }
  }
  else
  {
    highDutySinceMs = 0;
  }

  // Heater off but the plate keeps getting hotter: SSR/MOSFET shorted
  if (heating)
  {
    heaterOffSinceMs = 0;
    heaterOffTracking = false;
  }
  else
  {
    if (heaterOffSinceMs == 0)
      heaterOffSinceMs = now;
    if (now - heaterOffSinceMs >= STUCK_ON_SETTLE_MS)
    {
      if (!heaterOffTracking)
      {
        heaterOffTracking = true;
        heaterOffMinTemp = currentTemp;
      }
      heaterOffMinTemp = min(heaterOffMinTemp, currentTemp);
      if (currentTemp >= heaterOffMinTemp + STUCK_ON_RISE_C)
        raiseFault(HeaterFault::StuckOn);
    }
  }
}

// Turns the heater off, records the fault and stops any run
void HotplateCore::raiseFault(HeaterFault fault)
{
  heaterWrite(false);
  heaterDuty = 0;
  if (heaterFault == fault || heaterFault == HeaterFault::StuckOn)
    return; // Already reported, or a stuck-on heater, which nothing else should hide
  heaterFault = fault;
  Serial.print("FAULT: ");
  Serial.println(faultText(fault));

  if (runMode == RunMode::Autotune)
  {
    Serial.println("Autotune aborted, gains unchanged.");
    setAutotuneResult(AutotuneResult::Failed, "Safety stop: " + String(faultText(fault)));
  }
  if (isRunning())
    stopRun();

  // Start the alarm right away, cutting off whatever was playing
  alarmSilenced = false;
  beep(0, 0, 0);
  lastAlarmBurstMs = millis() - 1200;
  emit(HotplateEvent::Fault, faultText(fault));
}

// -------------------- Runs --------------------
bool HotplateCore::canStartRun(String *error)
{
  if (isRunning())
  {
    if (error)
      *error = "Stop the current run first";
    return false;
  }
  if (heaterFault == HeaterFault::NoRise && !cfg.latchFaults)
    heaterFault = HeaterFault::None; // The user has seen it; let them try again
  if (heaterFault != HeaterFault::None)
  {
    if (error)
      *error = "Fault: " + String(faultText(heaterFault));
    beep(1, 100, 0);
    return false;
  }
  if (!tempOk)
  {
    if (error)
      *error = "No temperature reading";
    beep(1, 100, 0);
    return false;
  }
  highDutySinceMs = 0;
  return true;
}

void HotplateCore::stopRun()
{
  runMode = RunMode::Idle;
  heaterWrite(false);
  resetPid();
}

void HotplateCore::stop()
{
  stopRun();
}

unsigned long HotplateCore::runElapsedSec() const
{
  return isRunning() ? (millis() - runStartMs) / 1000 : 0;
}

void HotplateCore::setHeatSetpoint(int setpoint)
{
  int newTarget = constrain(setpoint, 0, cfg.maxSetpoint);
  if (newTarget != heatTarget)
    heatReachedNotified = false; // Beep again when the new setpoint is reached
  heatTarget = newTarget;
}

bool HotplateCore::startHeat(int setpoint, String *error)
{
  if (!canStartRun(error))
    return false;
  setHeatSetpoint(setpoint);
  heatReachedNotified = false;
  resetPid();
  runMode = RunMode::Heat;
  runStartMs = millis();
  Serial.println("Heat started at " + String(heatTarget) + " C");
  return true;
}

// Runs every update(), whatever screen is shown
void HotplateCore::controlTick()
{
  switch (runMode)
  {
  case RunMode::Reflow:
    reflowTick();
    break;
  case RunMode::Heat:
    updateHeaterControl(heatTarget, 0);
    if (!heatReachedNotified && tempOk && fabs(currentTemp - heatTarget) <= 3)
    {
      heatReachedNotified = true;
      beep(2, 150, 150);
      emit(HotplateEvent::Message, "Temperature reached");
    }
    break;
  case RunMode::Autotune:
    autotuneTick();
    break;
  default:
    heaterDuty = 0;
    heaterWrite(false);
    break;
  }
}

// -------------------- Buzzer --------------------
// Rings `count` times: on for onMs, then off for offMs. With groups > 1 the whole
// group repeats after groupGapMs. beep(0, 0, 0) just stops whatever is playing.
void HotplateCore::beep(int count, unsigned long onMs, unsigned long offMs, int groups, unsigned long groupGapMs)
{
  if (cfg.buzzerPin < 0)
    return;
  if (buzzerSounding)
  {
    if (cfg.buzzerToneHz > 0)
      noTone(cfg.buzzerPin);
    else
      digitalWrite(cfg.buzzerPin, LOW);
  }
  buzzerRemaining = count;
  buzzerOnMs = onMs;
  buzzerOffMs = offMs;
  buzzerGroupCount = count;
  buzzerGroupsLeft = (count > 0 && groups > 1) ? groups - 1 : 0;
  buzzerGroupGapMs = groupGapMs;
  buzzerSounding = false;
  buzzerNextMs = millis();
}

void HotplateCore::silence()
{
  alarmSilenced = true;
  beep(0, 0, 0);
}

void HotplateCore::serviceBuzzer()
{
  if (cfg.buzzerPin < 0 || !buzzerBusy())
    return;
  unsigned long now = millis();
  if ((long)(now - buzzerNextMs) < 0)
    return;

  // Group finished: start the next one after the gap
  if (buzzerRemaining <= 0 && !buzzerSounding)
  {
    buzzerGroupsLeft--;
    buzzerRemaining = buzzerGroupCount;
    buzzerNextMs = now + buzzerGroupGapMs;
    return;
  }

  if (buzzerSounding)
  {
    if (cfg.buzzerToneHz > 0)
      noTone(cfg.buzzerPin);
    else
      digitalWrite(cfg.buzzerPin, LOW);
    buzzerSounding = false;
    buzzerRemaining--;
    buzzerNextMs = now + buzzerOffMs;
  }
  else if (buzzerRemaining > 0)
  {
    if (cfg.buzzerToneHz > 0)
      tone(cfg.buzzerPin, cfg.buzzerToneHz);
    else
      digitalWrite(cfg.buzzerPin, HIGH);
    buzzerSounding = true;
    buzzerNextMs = now + buzzerOnMs;
  }
}

// -------------------- Logging and formatting --------------------
// One line per second for the Serial Plotter
void HotplateCore::logTemperature()
{
  if (!cfg.serialPlot)
    return;
  unsigned long now = millis();
  if (now - lastLogMs < 1000)
    return;
  lastLogMs = now;

  int target = 0;
  if (runMode == RunMode::Reflow)
    target = reflowDisplayTarget;
  else if (runMode == RunMode::Heat)
    target = heatTarget;
  else if (runMode == RunMode::Autotune)
    target = int(atSetpoint);

  Serial.print("temp:");
  Serial.print(currentTemp, 1);
  Serial.print(",target:");
  Serial.print(target);
  Serial.print(",duty:");
  Serial.println(heaterDuty * 100.0f, 0);
}

String HotplateCore::formatMinutes(unsigned long sec)
{
  if (sec < 60)
    return "<1 min";
  return String((sec + 30) / 60) + " min";
}

String HotplateCore::formatClock(unsigned long sec)
{
  unsigned long minutes = sec / 60;
  unsigned long seconds = sec % 60;
  return String(minutes) + ":" + (seconds < 10 ? "0" : "") + String(seconds);
}
