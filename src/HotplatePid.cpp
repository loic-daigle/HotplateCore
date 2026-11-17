// Heater output (SSR window or PWM), PID and feedforward
#include "HotplateCore.h"
#include "HotplateConstants.h"

using namespace hpc;

void HotplateCore::heaterWrite(bool on)
{
  heating = on;
  if (cfg.heaterPin < 0)
    return;
  if (cfg.heaterDrive == HeaterDrive::Pwm)
  {
    uint32_t level = on ? pwmMax : 0;
    ledcWrite(cfg.heaterPin, cfg.heaterActiveHigh ? level : pwmMax - level);
  }
  else
  {
    digitalWrite(cfg.heaterPin, (on == cfg.heaterActiveHigh) ? HIGH : LOW);
  }
}

// Drives the heater at `duty` (0..1)
void HotplateCore::applyDuty(float duty)
{
  heaterDuty = constrain(duty, 0.0f, 1.0f);

  if (cfg.heaterDrive == HeaterDrive::Pwm)
  {
    if (cfg.heaterPin < 0)
      return;
    uint32_t level = (uint32_t)lroundf(heaterDuty * pwmMax);
    ledcWrite(cfg.heaterPin, cfg.heaterActiveHigh ? level : pwmMax - level);
    heating = level > 0;
    return;
  }

  // SSR: on for heaterDuty of each window
  unsigned long now = millis();
  if (now - pidWindowStart >= cfg.ssrWindowMs)
    pidWindowStart = now - ((now - pidWindowStart) % cfg.ssrWindowMs);
  unsigned long onTime = (unsigned long)(heaterDuty * cfg.ssrWindowMs);
  heaterWrite(now - pidWindowStart < onTime);
}

void HotplateCore::resetPid()
{
  pidIntegral = 0.0;
  pidDTerm = 0.0;
  dHistCount = 0;
  dHistHead = 0;
  pidLastSampleMs = lastTempSampleMs;
  pidLastSampleCount = tempSampleCount; // First update waits for a fresh sample
  pidWindowStart = millis();
  heaterDuty = 0;
}

// Duty the model says the target needs, before any PID correction
float HotplateCore::feedforwardDuty(float targetCelsius, float targetRate) const
{
  if (!ffEnabled)
    return 0;
  float ff = ffLossPerC * (targetCelsius - ffAmbient) + ffSecPerC * targetRate;
  return constrain(ff, 0.0f, 1.0f);
}

float HotplateCore::holdingDutyAt(float celsius) const
{
  if (ffLossPerC <= 0)
    return 0;
  return constrain(ffLossPerC * (celsius - ffAmbient), 0.0f, 1.0f);
}

// targetRate is how fast the target is moving (C/s), for the feedforward; 0 for a fixed
// setpoint. The PID runs once per new temperature sample; the output on every call.
void HotplateCore::updateHeaterControl(float targetCelsius, float targetRate)
{
  if (heaterFault != HeaterFault::None || !tempOk)
  {
    heaterDuty = 0;
    heaterWrite(false);
    return;
  }

  if (tempSampleCount != pidLastSampleCount)
  {
    double dt = (lastTempSampleMs - pidLastSampleMs) / 1000.0;
    if (dt <= 0 || dt > 5)
      dt = TEMP_SAMPLE_MS / 1000.0;
    pidLastSampleMs = lastTempSampleMs;
    pidLastSampleCount = tempSampleCount;

    double error = targetCelsius - currentTemp;

    // Derivative on the measurement (no kick when the target steps), taken across
    // the last D_WINDOW samples, then low-pass filtered
    dHistTemp[dHistHead] = currentTemp;
    dHistMs[dHistHead] = lastTempSampleMs;
    dHistHead = (dHistHead + 1) % D_WINDOW;
    if (dHistCount < D_WINDOW)
      dHistCount++;
    double dTemp = 0;
    if (dHistCount >= 2)
    {
      int newest = (dHistHead + D_WINDOW - 1) % D_WINDOW;
      int oldest = (dHistHead + D_WINDOW - dHistCount) % D_WINDOW;
      unsigned long spanMs = dHistMs[newest] - dHistMs[oldest];
      if (spanMs > 0)
        dTemp = (dHistTemp[newest] - dHistTemp[oldest]) * 1000.0 / spanMs;
    }
    pidDTerm += PID_D_FILTER * (dTemp - pidDTerm);

    double ff = feedforwardDuty(targetCelsius, targetRate) * PID_OUTPUT_SCALE;

    // Only integrate while the output isn't saturated in the direction of the error.
    // The integral may go negative to take back feedforward that overestimates.
    double output = ff + Kp * error + Ki * pidIntegral - Kd * pidDTerm;
    bool saturatedHigh = output >= PID_OUTPUT_SCALE && error > 0;
    bool saturatedLow = output <= 0 && error < 0;
    if (!saturatedHigh && !saturatedLow)
      pidIntegral += error * dt;
    if (Ki > 0)
      pidIntegral = constrain(pidIntegral, -PID_OUTPUT_SCALE / Ki, PID_OUTPUT_SCALE / Ki);
    else
      pidIntegral = 0;

    output = ff + Kp * error + Ki * pidIntegral - Kd * pidDTerm;
    heaterDuty = constrain(output / PID_OUTPUT_SCALE, 0.0, 1.0);
  }

  applyDuty(heaterDuty);
}

void HotplateCore::savePidGains()
{
  if (!prefsOk)
    return;
  prefs.putDouble("kp", Kp);
  prefs.putDouble("ki", Ki);
  prefs.putDouble("kd", Kd);
}

void HotplateCore::saveFeedforward()
{
  if (!prefsOk)
    return;
  prefs.putBool("ff_on", ffEnabled);
  prefs.putFloat("ff_loss", ffLossPerC);
  prefs.putFloat("ff_secpc", ffSecPerC);
  prefs.putFloat("ff_amb", ffAmbient);
}
