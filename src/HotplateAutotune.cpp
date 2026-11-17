// Relay autotune: heats to the setpoint at full power, then switches the heater fully on
// below setpoint - AT_HYST and fully off above setpoint + AT_HYST. The swing and period
// give the PID gains (Tyreus-Luyben rules); the average duty and the heat-up rate give
// the feedforward model.
#include "HotplateCore.h"
#include "HotplateConstants.h"
#include <Adafruit_MAX31855.h>

using namespace hpc;

void HotplateCore::setAutotuneResult(AutotuneResult result, const String &text)
{
  atResult = result;
  atResultText = text;
}

// Rough full-run time from `fromTemp`: heat-up, the overshoot cool-down, then every relay cycle.
// The rate is taken 15% slower because a plate heats more slowly as it gets hotter.
unsigned long HotplateCore::autotuneEstimateSec(int setpoint, float fromTemp) const
{
  float heatS = max(0.0f, setpoint + AT_HYST - fromTemp) / atEstRate * 1.15f;
  return (unsigned long)(heatS + (AT_DISCARD_CYCLES + AT_MEASURE_CYCLES + 1) * atEstPeriodS);
}

// Time left in the running autotune, refined with what has been measured so far
unsigned long HotplateCore::autotuneRemainingSec()
{
  if (runMode != RunMode::Autotune)
    return 0;
  unsigned long now = millis();
  const int totalCycles = AT_DISCARD_CYCLES + AT_MEASURE_CYCLES;
  float period = (atClosedCycles > 0) ? atAllPeriodSum / atClosedCycles : atEstPeriodS;

  if (atStage == AutotuneStage::HeatUp)
  {
    // Use the rate seen so far once there's enough of it
    float elapsedS = (now - atStartMs) / 1000.0f;
    float rate = atEstRate;
    if (elapsedS > 30 && currentTemp > atStartTemp + 3)
      rate = (currentTemp - atStartTemp) / elapsedS;
    float heatS = max(0.0f, atSetpoint + AT_HYST - currentTemp) / max(rate, 0.01f);
    return (unsigned long)(heatS + (totalCycles + 1) * period);
  }
  if (atCycle < 0)
    return (unsigned long)((totalCycles + 0.5f) * period); // Cooling from the heat-up overshoot

  float intoCycleS = (now - atCycleStartMs) / 1000.0f;
  int cyclesAfterThis = totalCycles - (atCycle + 1);
  return (unsigned long)(max(0.0f, period - intoCycleS) + cyclesAfterThis * period);
}

AutotuneStatus HotplateCore::autotuneStatus()
{
  AutotuneStatus s;
  s.running = runMode == RunMode::Autotune;
  s.stage = atStage;
  s.setpoint = int(atSetpoint);
  s.cycle = atCycle;
  s.totalCycles = AT_DISCARD_CYCLES + AT_MEASURE_CYCLES;
  s.warmupCycles = AT_DISCARD_CYCLES;
  s.heaterOn = s.running && (atStage == AutotuneStage::HeatUp || atHeaterOn);
  s.elapsedSec = s.running ? (millis() - atStartMs) / 1000 : 0;
  s.remainingSec = autotuneRemainingSec();
  s.result = atResult;
  s.resultText = atResultText;
  s.rateMeasured = atRateValid;
  s.heatRateCPerS = atMaxRate;
  s.holdDutyAtSetpoint = holdingDutyAt(atSetpoint);
  return s;
}

bool HotplateCore::startAutotune(int setpoint, String *error)
{
  if (!canStartRun(error))
    return false;
  if (setpoint < AUTOTUNE_MIN_SETPOINT || setpoint > AUTOTUNE_MAX_SETPOINT)
  {
    if (error)
      *error = "Setpoint must be " + String(AUTOTUNE_MIN_SETPOINT) + " to " + String(AUTOTUNE_MAX_SETPOINT) + " C";
    return false;
  }
  if (currentTemp > setpoint - 10)
  {
    if (error)
      *error = "Plate too warm, wait below " + String(setpoint - 10) + " C";
    return false;
  }

  unsigned long now = millis();
  resetPid();
  runMode = RunMode::Autotune;
  atStage = AutotuneStage::HeatUp;
  atSetpoint = setpoint;
  atStartMs = now;
  runStartMs = now;
  atStartTemp = currentTemp;
  setAutotuneResult(AutotuneResult::None, "");

  // Ambient for the heat-loss model: the plate itself if it's cold, else the board
  double internal = thermocouple->readInternal();
  atAmbient = (isnan(internal) || currentTemp < internal + 5) ? currentTemp : float(internal);
  atAmbient = constrain(atAmbient, 5.0f, 45.0f);

  // Heat-up rate is measured from 10 C above the start to 15 C below the setpoint
  atRateT1 = currentTemp + 10;
  atRateT2 = setpoint - 15;
  atRateT1Ms = 0;
  atRateValid = false;
  atMaxRate = 0;

  atCycle = -1;
  atMeasured = 0;
  atSumAmp = 0;
  atSumPeriodS = 0;
  atSumDuty = 0;
  atAllPeriodSum = 0;
  atClosedCycles = 0;

  Serial.println("=== AUTOTUNE at " + String(setpoint) + " C ===");
  Serial.println("Previous gains (to go back): pid:" + String(Kp, 3) + "," + String(Ki, 4) + "," + String(Kd, 3));
  Serial.println("Ambient taken as " + String(atAmbient, 1) + " C. Heating at full power...");
  if (atRateT2 - atRateT1 < 30)
    Serial.println("Plate is too warm to measure the heat-up rate; the ramp part of feedforward keeps its old value.");
  Serial.println("Type 'stop' or press any button to abort.");
  return true;
}

void HotplateCore::abortAutotune(const char *reason)
{
  if (runMode != RunMode::Autotune)
    return;
  stopRun();
  setAutotuneResult(AutotuneResult::Aborted, reason);
  Serial.println("Autotune aborted (" + String(reason) + "), gains unchanged.");
  emit(HotplateEvent::AutotuneAborted, reason);
}

void HotplateCore::failAutotune(const String &reason)
{
  Serial.println("Autotune FAILED: " + reason + ". Gains unchanged.");
  setAutotuneResult(AutotuneResult::Failed, reason);
  stopRun();
  beep(2, 800, 300);
  emit(HotplateEvent::AutotuneFailed, reason.c_str());
}

void HotplateCore::finishAutotune()
{
  float amp = atSumAmp / atMeasured;        // Half of the peak-to-peak swing, C
  float periodS = atSumPeriodS / atMeasured; // Oscillation period, s
  float avgDuty = atSumDuty / atMeasured;    // Duty that holds the setpoint
  Serial.println("Average: swing +/-" + String(amp, 2) + " C, period " + String(periodS, 1) + " s, duty " + String(avgDuty * 100, 1) + "%");

  if (amp <= AT_HYST + 0.1f)
  {
    failAutotune("swing too small to measure");
    return;
  }
  if (avgDuty <= 0.01f || avgDuty >= 0.99f)
  {
    failAutotune("duty pinned at " + String(avgDuty * 100, 0) + "%, the heater can't hold this setpoint");
    return;
  }

  // Relay switches between 0 and full output, so its amplitude is half the output range.
  // The hysteresis correction comes from the describing function of a relay with hysteresis.
  const double relayAmp = 0.5 * PID_OUTPUT_SCALE;
  double ku = 4.0 * relayAmp / (PI * sqrt(amp * amp - AT_HYST * AT_HYST));
  // Tyreus-Luyben: less overshoot than Ziegler-Nichols on slow, laggy plants
  double newKp = ku / 2.2;
  double ti = 2.2 * periodS;
  double td = periodS / 6.3;
  Kp = newKp;
  Ki = newKp / ti;
  Kd = newKp * td;
  savePidGains();
  Serial.println("Ultimate gain " + String(ku, 2) + ", period " + String(periodS, 1) + " s");
  Serial.println("New gains: pid:" + String(Kp, 3) + "," + String(Ki, 4) + "," + String(Kd, 3));

  // Feedforward: heat loss from the holding duty, heat capacity from the heat-up rate
  ffLossPerC = avgDuty / (atSetpoint - atAmbient);
  ffAmbient = atAmbient;
  if (atRateValid)
  {
    float midTemp = (atRateT1 + atRateT2) / 2;
    float spareDuty = 1.0f - ffLossPerC * (midTemp - atAmbient); // Duty left for heating after losses
    if (spareDuty > 0.05f)
      ffSecPerC = spareDuty / atMaxRate;
    else
      Serial.println("Heat-up rate didn't fit the loss model; ramp feedforward left at its old value.");
  }
  ffEnabled = true;
  saveFeedforward();
  printFeedforward();

  // Remember this plate's timing for the next estimate
  atEstPeriodS = periodS;
  if (atRateValid)
    atEstRate = atMaxRate;
  if (prefsOk)
  {
    prefs.putFloat("at_period", atEstPeriodS);
    prefs.putFloat("at_rate", atEstRate);
  }

  setAutotuneResult(AutotuneResult::Done, "");
  Serial.println("=== AUTOTUNE DONE ===");
  stopRun();
  beep(1, 1500, 0);
  emit(HotplateEvent::AutotuneDone, "Autotune done");
}

void HotplateCore::closeAutotuneCycle(unsigned long now)
{
  unsigned long periodMs = now - atCycleStartMs;
  float periodS = periodMs / 1000.0f;
  float amp = (atCycleMax - atCycleMin) / 2;
  float duty = periodMs > 0 ? float(atCycleOnMs) / periodMs : 0;
  bool counted = atCycle >= AT_DISCARD_CYCLES;
  atAllPeriodSum += periodS;
  atClosedCycles++;
  Serial.println("Cycle " + String(atCycle + 1) + ": max " + String(atCycleMax, 1) + " C, min " + String(atCycleMin, 1) +
                 " C, period " + String(periodS, 1) + " s, duty " + String(duty * 100, 1) + "%" + (counted ? "" : " (warm-up, not counted)"));
  if (counted)
  {
    atSumAmp += amp;
    atSumPeriodS += periodS;
    atSumDuty += duty;
    atMeasured++;
  }
}

void HotplateCore::autotuneTick()
{
  unsigned long now = millis();
  if (now - atStartMs > AT_MAX_MS)
  {
    failAutotune("took longer than " + String(AT_MAX_MS / 60000) + " min");
    return;
  }

  if (atStage == AutotuneStage::HeatUp)
  {
    applyDuty(1.0f);
    if (atRateT1Ms == 0 && currentTemp >= atRateT1)
      atRateT1Ms = now;
    if (atRateT1Ms != 0 && !atRateValid && atRateT2 - atRateT1 >= 30 && currentTemp >= atRateT2)
    {
      atMaxRate = (atRateT2 - atRateT1) / ((now - atRateT1Ms) / 1000.0f);
      atRateValid = atMaxRate > 0;
      Serial.println("Heat-up rate at full power: " + String(atMaxRate, 3) + " C/s (" + String(atMaxRate * 60, 1) + " C/min)");
    }
    if (currentTemp >= atSetpoint + AT_HYST)
    {
      atStage = AutotuneStage::Relay;
      atHeaterOn = false;
      atLastSwitchMs = now;
      Serial.println("Reached setpoint after " + String((now - atStartMs) / 1000) + " s. Relay test: " +
                     String(AT_DISCARD_CYCLES + AT_MEASURE_CYCLES) + " cycles...");
    }
    return;
  }

  // Relay stage
  if (atHeaterOn && currentTemp >= atSetpoint + AT_HYST)
  {
    atHeaterOn = false;
    atCycleOnMs += now - atLastSwitchMs;
    atLastSwitchMs = now;
  }
  else if (!atHeaterOn && currentTemp <= atSetpoint - AT_HYST)
  {
    // A cycle ends, and the next begins, each time the heater switches on
    if (atCycle >= 0)
      closeAutotuneCycle(now);
    atCycle++;
    if (atMeasured >= AT_MEASURE_CYCLES)
    {
      finishAutotune();
      return;
    }
    atHeaterOn = true;
    atLastSwitchMs = now;
    atCycleStartMs = now;
    atCycleOnMs = 0;
    atCycleMax = currentTemp;
    atCycleMin = currentTemp;
  }
  else if (now - atLastSwitchMs > AT_HALF_CYCLE_MAX_MS)
  {
    failAutotune(String("heater stayed ") + (atHeaterOn ? "on" : "off") + " for over " + String(AT_HALF_CYCLE_MAX_MS / 60000) + " min");
    return;
  }

  if (atCycle >= 0)
  {
    atCycleMax = max(atCycleMax, currentTemp);
    atCycleMin = min(atCycleMin, currentTemp);
  }
  applyDuty(atHeaterOn ? 1.0f : 0.0f);
}
