// Reflow profiles: defaults, analysis, interpolation, phases, storage, and the reflow run
#include "HotplateCore.h"
#include "HotplateConstants.h"

using namespace hpc;

// {time s, temp C}. Typical values for each alloy, not one manufacturer's curve:
// check your paste's datasheet. Soak steps are kept nearly flat (under
// SOAK_SLOPE_THRESHOLD) so analyzeProfile() reports a Soak phase.
static const ReflowProfile DEFAULT_PROFILES[HOTPLATE_PROFILE_COUNT] = {
    // Low-temp bismuth paste: melts at 138 C, peak 180 C
    {"Sn42Bi57Ag1",
     {{0, 25}, {30, 50}, {60, 80}, {90, 110}, {120, 125}, {150, 145}, {180, 180}, {210, 165}, {240, 95}, {270, 25}}},
    // Leaded paste: melts at 183 C, soak ~150 C, peak 220 C, ~75 s above 183 C
    {"Sn63Pb37",
     {{0, 25}, {30, 75}, {75, 150}, {150, 153}, {180, 183}, {210, 215}, {225, 220}, {255, 183}, {285, 120}, {315, 25}}},
    // Lead-free paste: melts at 217 C, soak ~165 C, peak 245 C, ~65 s above 217 C
    {"SAC305",
     {{0, 25}, {30, 75}, {80, 165}, {160, 168}, {210, 217}, {235, 240}, {250, 245}, {275, 217}, {305, 150}, {335, 25}}}};

void HotplateCore::loadDefaultProfiles()
{
  for (int i = 0; i < HOTPLATE_PROFILE_COUNT; i++)
  {
    profiles[i] = DEFAULT_PROFILES[i];
    profileAnalysis[i] = ProfileAnalysis();
  }
}

const ReflowProfile &HotplateCore::profile(int index) const
{
  return profiles[constrain(index, 0, HOTPLATE_PROFILE_COUNT - 1)];
}

int HotplateCore::profilePeakTemp(int index)
{
  index = constrain(index, 0, HOTPLATE_PROFILE_COUNT - 1);
  analyzeProfile(index);
  return profileAnalysis[index].peakTemp;
}

int HotplateCore::profileEndTime(int index)
{
  index = constrain(index, 0, HOTPLATE_PROFILE_COUNT - 1);
  analyzeProfile(index);
  return profileAnalysis[index].endTime;
}

void HotplateCore::analyzeProfile(int index)
{
  ProfileAnalysis &pa = profileAnalysis[index];
  if (pa.computed)
    return;

  // Peak (max temp) and end time
  int maxIdx = 0;
  int maxT = stepTemp(index, 0);
  for (int i = 1; i < HOTPLATE_PROFILE_STEPS; i++)
  {
    int t = stepTemp(index, i);
    if (t > maxT)
    {
      maxT = t;
      maxIdx = i;
    }
  }
  pa.peakTime = stepTime(index, maxIdx);
  pa.peakTemp = maxT;
  pa.endTime = stepTime(index, HOTPLATE_PROFILE_STEPS - 1);

  // First plateau (soak) before the peak
  int plateauStartTime = -1;
  int plateauAccum = 0;
  for (int i = 0; i < maxIdx; i++)
  {
    int t0 = stepTime(index, i);
    int t1 = stepTime(index, i + 1);
    int dt = max(1, t1 - t0);
    float slope = float(stepTemp(index, i + 1) - stepTemp(index, i)) / float(dt);
    if (fabs(slope) <= SOAK_SLOPE_THRESHOLD)
    {
      if (plateauStartTime < 0)
        plateauStartTime = t0;
      plateauAccum += dt;
    }
    else
    {
      if (plateauStartTime >= 0 && plateauAccum >= MIN_SOAK_DURATION)
      {
        pa.hasSoak = true;
        pa.soakStartTime = plateauStartTime;
        pa.soakEndTime = plateauStartTime + plateauAccum;
        break;
      }
      plateauStartTime = -1;
      plateauAccum = 0;
    }
  }
  if (!pa.hasSoak && plateauStartTime >= 0 && plateauAccum >= MIN_SOAK_DURATION)
  {
    pa.hasSoak = true;
    pa.soakStartTime = plateauStartTime;
    pa.soakEndTime = plateauStartTime + plateauAccum;
  }

  pa.computed = true;
}

// Profile temperature at a (fractional) time in seconds
float HotplateCore::profileTempAt(int index, float t) const
{
  const int last = HOTPLATE_PROFILE_STEPS - 1;
  if (t <= stepTime(index, 0))
    return stepTemp(index, 0);
  if (t >= stepTime(index, last))
    return stepTemp(index, last);

  for (int i = 0; i < last; i++)
  {
    int t0 = stepTime(index, i);
    int t1 = stepTime(index, i + 1);
    if (t >= t0 && t <= t1)
    {
      int y0 = stepTemp(index, i);
      int y1 = stepTemp(index, i + 1);
      float alpha = (t - t0) / float(max(1, t1 - t0));
      return y0 + alpha * (y1 - y0);
    }
  }
  return stepTemp(index, last);
}

// Where on the rising part of the profile the plate already is, so a warm plate
// doesn't wait for the profile to catch up with it
float HotplateCore::profileStartTimeFor(int index, float temp)
{
  analyzeProfile(index);
  const int peakTime = profileAnalysis[index].peakTime;
  for (int i = 0; i < HOTPLATE_PROFILE_STEPS - 1 && stepTime(index, i) < peakTime; i++)
  {
    int y0 = stepTemp(index, i);
    int y1 = stepTemp(index, i + 1);
    if (y1 > y0 && temp >= y0 && temp < y1)
    {
      int t0 = stepTime(index, i);
      int t1 = stepTime(index, i + 1);
      return t0 + (temp - y0) / float(y1 - y0) * (t1 - t0);
    }
  }
  return 0;
}

ProfilePhase HotplateCore::getProfilePhase(int index, int elapsedSec)
{
  analyzeProfile(index);
  const ProfileAnalysis &pa = profileAnalysis[index];
  if (elapsedSec >= pa.endTime)
    return ProfilePhase::Done;
  if (pa.hasSoak && elapsedSec < pa.soakStartTime)
    return ProfilePhase::Preheat;
  if (pa.hasSoak && elapsedSec < pa.soakEndTime)
    return ProfilePhase::Soak;
  if (elapsedSec < pa.peakTime)
    return ProfilePhase::Reflow;
  return ProfilePhase::Cooldown;
}

const char *HotplateCore::phaseName(ProfilePhase phase)
{
  switch (phase)
  {
  case ProfilePhase::Preheat:
    return "Preheat";
  case ProfilePhase::Soak:
    return "Soak";
  case ProfilePhase::Reflow:
    return "Reflow";
  case ProfilePhase::Cooldown:
    return "Cooldown: remove board";
  case ProfilePhase::Done:
    return "Done";
  }
  return "";
}

float HotplateCore::reflowProgress()
{
  int endTime = profileEndTime(reflowIdx);
  return endTime > 0 ? constrain(profileClockS / endTime, 0.0f, 1.0f) : 0.0f;
}

// -------------------- Validation and storage --------------------
// Times must start at 0 or more and strictly increase; temperatures must be settable
bool HotplateCore::validateProfileSteps(const int steps[][2], String *error) const
{
  if (steps[0][0] < 0)
  {
    if (error)
      *error = "Times can't be negative";
    return false;
  }
  for (int i = 0; i < HOTPLATE_PROFILE_STEPS; i++)
  {
    if (steps[i][1] < 0 || steps[i][1] > cfg.maxSetpoint)
    {
      if (error)
        *error = "Temperatures must be 0 to " + String(cfg.maxSetpoint) + " C";
      return false;
    }
    if (i > 0 && steps[i][0] <= steps[i - 1][0])
    {
      if (error)
        *error = "Times must increase";
      return false;
    }
  }
  return true;
}

bool HotplateCore::setProfileSteps(int index, const int steps[][2], String *error)
{
  if (index < 0 || index >= HOTPLATE_PROFILE_COUNT)
  {
    if (error)
      *error = "Invalid profile number (0 to " + String(HOTPLATE_PROFILE_COUNT - 1) + ")";
    return false;
  }
  if (runMode == RunMode::Reflow && index == reflowIdx)
  {
    if (error)
      *error = "That profile is running. Stop the reflow first.";
    return false;
  }
  if (!validateProfileSteps(steps, error))
    return false;

  memcpy(profiles[index].steps, steps, sizeof(profiles[index].steps));
  profileAnalysis[index] = ProfileAnalysis(); // Recompute with the new steps
  saveProfile(index);
  return true;
}

void HotplateCore::saveProfile(int index)
{
  if (!prefsOk)
    return;
  String key = "profile" + String(index);
  prefs.putBytes(key.c_str(), profiles[index].steps, sizeof(profiles[index].steps));
}

void HotplateCore::loadProfiles()
{
  for (int i = 0; i < HOTPLATE_PROFILE_COUNT; i++)
  {
    String key = "profile" + String(i);
    if (prefs.getBytesLength(key.c_str()) != sizeof(profiles[i].steps))
      continue;
    int steps[HOTPLATE_PROFILE_STEPS][2];
    prefs.getBytes(key.c_str(), steps, sizeof(steps));
    if (validateProfileSteps(steps, nullptr))
    {
      memcpy(profiles[i].steps, steps, sizeof(steps));
      profileAnalysis[i] = ProfileAnalysis();
    }
  }
}

// -------------------- Reflow run --------------------
bool HotplateCore::startReflow(int profileIndex, String *error)
{
  if (profileIndex < 0 || profileIndex >= HOTPLATE_PROFILE_COUNT)
  {
    if (error)
      *error = "Invalid profile";
    return false;
  }
  if (!canStartRun(error))
    return false;

  analyzeProfile(profileIndex);
  if (currentTemp >= profileAnalysis[profileIndex].peakTemp - PEAK_TOLERANCE_C)
  {
    if (error)
      *error = "Plate too hot";
    beep(1, 100, 0);
    return false;
  }

  reflowIdx = profileIndex;
  profileClockS = profileStartTimeFor(profileIndex, currentTemp);
  lastProfileTickMs = millis();
  peakHoldMs = 0;
  peakReached = false;
  currentPhase = getProfilePhase(profileIndex, int(profileClockS));
  reflowDisplayTarget = lroundf(profileTempAt(profileIndex, profileClockS));
  resetPid();
  runMode = RunMode::Reflow;
  runStartMs = millis();
  Serial.println("Reflow started at " + String(profileClockS, 0) + " s into " + profiles[profileIndex].name);
  return true;
}

void HotplateCore::reflowTick()
{
  const int p = reflowIdx;
  analyzeProfile(p);
  const ProfileAnalysis &pa = profileAnalysis[p];

  unsigned long now = millis();
  unsigned long dtMs = now - lastProfileTickMs;
  lastProfileTickMs = now;

  if (!peakReached && tempOk && currentTemp >= pa.peakTemp - PEAK_TOLERANCE_C)
    peakReached = true;

  bool holdingAtPeak = !peakReached && profileClockS >= pa.peakTime;
  if (holdingAtPeak)
  {
    // Wait at the peak until the plate gets there
    profileClockS = pa.peakTime;
    peakHoldMs += dtMs;
    if (peakHoldMs >= PEAK_HOLD_MAX_MS)
    {
      peakReached = true;
      Serial.println("Peak not reached in time, continuing the profile");
      beep(2, 150, 150);
      emit(HotplateEvent::Message, "Peak not reached");
    }
  }
  else
  {
    profileClockS += dtMs / 1000.0f;
  }

  float nowTarget = profileTempAt(p, profileClockS);
  float aheadTarget = profileTempAt(p, profileClockS + REFLOW_LOOKAHEAD_S);
  // Until the peak is reached, never aim lower than the current profile point
  bool useAhead = peakReached || aheadTarget >= nowTarget;
  float pidTarget = useAhead ? aheadTarget : nowTarget;
  // Slope of the profile where the target was taken, for the feedforward ramp term
  float rateAt = useAhead ? profileClockS + REFLOW_LOOKAHEAD_S : profileClockS;
  float pidRate = holdingAtPeak ? 0 : (profileTempAt(p, rateAt + 1) - profileTempAt(p, rateAt - 1)) / 2;
  reflowDisplayTarget = lroundf(nowTarget);
  updateHeaterControl(pidTarget, pidRate);

  ProfilePhase phase = holdingAtPeak ? ProfilePhase::Reflow : getProfilePhase(p, int(profileClockS));
  if (phase != currentPhase)
  {
    currentPhase = phase;
    Serial.print("Phase: ");
    Serial.println(phaseName(phase));
    if (phase == ProfilePhase::Cooldown)
    {
      // Time to take the board off: 3 beeps, repeated every 5 s, 4 times or until a button
      beep(3, 300, 200, 4, 5000);
      emit(HotplateEvent::Cooldown, phaseName(phase));
    }
  }

  if (phase == ProfilePhase::Done)
  {
    stopRun();
    beep(1, 1500, 0);
    emit(HotplateEvent::Done, "Done");
  }
}
