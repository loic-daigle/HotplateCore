// HotplateCore: shared heater control for the reflow hotplates.
//
// This library owns the heater, the thermocouple and the buzzer. It never draws
// anything: each board's sketch keeps its own screens, buttons and extras, and
// talks to the library through the HotplateCore object below.
//
// Typical sketch use:
//
//   HotplateCore hotplate;
//
//   void setup() {
//     HotplateCore::forceHeaterOff(HEATER_PIN);  // first line of setup()
//     ...
//     HotplateConfig cfg;  cfg.heaterPin = ...;  hotplate.begin(cfg);
//     hotplate.onEvent(onHotplateEvent);
//     ...
//     hotplate.enableWatchdog();                 // last line of setup()
//   }
//
//   void loop() {
//     hotplate.update();                         // first thing in loop()
//     ...
//   }
//
// Rule: nothing in loop() may block. The heater is only controlled inside
// update(), and the watchdog resets the chip if loop() stalls for 5 s.
//
// Changing this library changes every board that uses it: compile and test each one.
// See CHANGELOG.md.

#pragma once

#include <Arduino.h>
#include <Preferences.h>

class Adafruit_MAX31855;

#define HOTPLATECORE_VERSION "1.1.0"

// How the heater is switched
enum class HeaterDrive : uint8_t
{
  SsrWindow, // Mains heater through an SSR: on for part of each window (default 1 s)
  Pwm        // DC heater through a MOSFET: fast PWM
};

enum class HeaterFault : uint8_t
{
  None,
  Sensor,   // Thermocouple open/shorted. Clears when readings come back (unless latchFaults).
  OverTemp, // Plate at or above maxTemp. Clears 10 C below it (unless latchFaults).
  NoRise,   // Heater driven hard but the plate isn't warming. Cleared by starting again (unless latchFaults).
  StuckOn   // Heater off but the plate keeps heating (shorted SSR/MOSFET). Cleared by a reboot.
};

enum class RunMode : uint8_t
{
  Idle,
  Heat,
  Reflow,
  Autotune
};

enum class ProfilePhase : uint8_t
{
  Preheat,
  Soak,
  Reflow,
  Cooldown,
  Done
};

enum class AutotuneStage : uint8_t
{
  HeatUp,
  Relay
};

enum class AutotuneResult : uint8_t
{
  None,
  Done,
  Failed,
  Aborted
};

// Things the library tells the sketch about, through onEvent().
// The library already beeps for these; the sketch decides what to show.
enum class HotplateEvent : uint8_t
{
  Fault,          // text = fault name
  Done,           // Reflow finished
  Cooldown,       // Reflow reached cooldown: time to take the board off
  Message,        // Informational, e.g. "Peak not reached"
  AutotuneDone,
  AutotuneFailed, // text = reason
  AutotuneAborted // text = reason
};

typedef void (*HotplateEventCallback)(HotplateEvent event, const char *text);

struct HotplateConfig
{
  // Heater
  int heaterPin = -1;
  bool heaterActiveHigh = true;
  HeaterDrive heaterDrive = HeaterDrive::SsrWindow;
  unsigned long ssrWindowMs = 1000;  // SsrWindow only
  uint32_t pwmFrequency = 1000;      // Pwm only
  uint8_t pwmResolutionBits = 10;    // Pwm only

  // MAX31855 thermocouple (software SPI)
  int thermoClk = -1;
  int thermoCs = -1;
  int thermoDo = -1;

  // Buzzer: toneHz > 0 for a passive buzzer, 0 for an active one (plain on/off)
  int buzzerPin = -1;
  unsigned int buzzerToneHz = 0;

  // Limits
  int maxTemp = 300;     // Heater locked out at or above this
  int maxSetpoint = 280; // Highest target the user or a profile may ask for

  // true: sensor, over-temp and not-heating faults stay until a reboot
  bool latchFaults = false;

  // Flash storage namespace for the library's own settings (PID, feedforward, profiles)
  const char *prefsNamespace = "hpcore";

  // Prints "temp:,target:,duty:" once a second for the Serial Plotter
  bool serialPlot = true;
};

const int HOTPLATE_PROFILE_COUNT = 3;
const int HOTPLATE_PROFILE_STEPS = 10;

struct ReflowProfile
{
  const char *name;
  int steps[HOTPLATE_PROFILE_STEPS][2]; // {time s, temp C}
};

// Snapshot of the autotune for the screens
struct AutotuneStatus
{
  bool running = false;
  AutotuneStage stage = AutotuneStage::HeatUp;
  int setpoint = 0;
  int cycle = -1;      // 0-based relay cycle, -1 while heating up or cooling from the overshoot
  int totalCycles = 0;
  int warmupCycles = 0; // The first cycles, which aren't counted
  bool heaterOn = false;
  unsigned long elapsedSec = 0;
  unsigned long remainingSec = 0;

  AutotuneResult result = AutotuneResult::None; // Of the last run
  String resultText;                            // Reason, for Failed/Aborted
  bool rateMeasured = false;
  float heatRateCPerS = 0;      // Full-power heat-up rate, if measured
  float holdDutyAtSetpoint = 0; // 0..1, from the feedforward model
};

class HotplateCore
{
public:
  static constexpr int AUTOTUNE_MIN_SETPOINT = 80;
  static constexpr int AUTOTUNE_MAX_SETPOINT = 250;

  // Drive the heater pin to "off". Call as the very first line of setup().
  static void forceHeaterOff(int pin, bool activeHigh = true);

  // Sets up pins, thermocouple, flash storage, and loads the saved settings
  bool begin(const HotplateConfig &config);

  // Call at the start of every loop(): temperature, safety, heater control, buzzer
  void update();

  // Resets the chip if loop() stalls for 5 s. Call as the last line of setup().
  void enableWatchdog();

  void onEvent(HotplateEventCallback callback) { eventCallback = callback; }

  // ---- Runs. A start returns false and fills *error (if given) when it can't start.
  bool startHeat(int setpoint, String *error = nullptr);
  bool startReflow(int profileIndex, String *error = nullptr);
  bool startAutotune(int setpoint, String *error = nullptr);
  void stop();
  void abortAutotune(const char *reason); // Stops and records the run as aborted
  void setHeatSetpoint(int setpoint);     // Takes effect immediately while heating

  RunMode mode() const { return runMode; }
  bool isRunning() const { return runMode != RunMode::Idle; }
  unsigned long runElapsedSec() const;
  int heatSetpoint() const { return heatTarget; }
  int maxSetpoint() const { return cfg.maxSetpoint; }

  // ---- Temperature and heater
  float temp() const { return currentTemp; }
  bool tempValid() const { return tempOk; }
  float duty() const { return heaterDuty; } // 0..1
  bool heaterOn() const { return heating; }
  HeaterFault fault() const { return heaterFault; }
  const char *faultText() const { return faultText(heaterFault); }
  static const char *faultText(HeaterFault fault);

  // ---- Reflow
  int reflowProfile() const { return reflowIdx; }
  int reflowTarget() const { return reflowDisplayTarget; } // Profile target right now
  ProfilePhase phase() const { return currentPhase; }
  float reflowProgress(); // 0..1 through the last/current profile
  static const char *phaseName(ProfilePhase phase);

  // ---- Profiles
  int profileCount() const { return HOTPLATE_PROFILE_COUNT; }
  const ReflowProfile &profile(int index) const;
  int profilePeakTemp(int index);
  int profileEndTime(int index);
  bool setProfileSteps(int index, const int steps[][2], String *error = nullptr); // Validates and saves

  // ---- Autotune and tuning
  AutotuneStatus autotuneStatus();
  unsigned long autotuneEstimateSec(int setpoint, float fromTemp) const;
  double kp() const { return Kp; }
  double ki() const { return Ki; }
  double kd() const { return Kd; }
  bool feedforwardEnabled() const { return ffEnabled; }
  float holdingDutyAt(float celsius) const; // Feedforward's predicted holding duty, 0..1

  // ---- Serial commands: returns true if the line was one of the library's commands
  bool handleCommand(const String &line);
  void printHelp();
  void printFeedforward();

  // ---- Buzzer
  // Sounds, told apart by rhythm so they also work on an active buzzer:
  //   Refused (can't start)       1 short                    100 ms
  //   Notice (setpoint reached,   2 short                    150 / 150 ms
  //     peak not reached)
  //   Remove the board (cooldown) 3 medium, every 5 s, x4    300 / 200 ms, until a button
  //   Finished (reflow, autotune) 1 long                     1.5 s
  //   Autotune failed             2 long                     800 / 300 ms
  //   FAULT ALARM                 3 rapid, every 1.2 s       80 / 80 ms, until a button
  //                               (heater stuck on: can't be silenced)
  // Plays `count` beeps; with groups > 1 the whole group repeats after groupGapMs.
  // A new beep() replaces whatever is playing.
  void beep(int count, unsigned long onMs, unsigned long offMs, int groups = 1, unsigned long groupGapMs = 0);
  bool buzzerBusy() const { return buzzerRemaining > 0 || buzzerSounding || buzzerGroupsLeft > 0; }

  // Fault alarm: repeats while a fault is present, until silence() (a stuck-on heater can't be silenced)
  bool alarmActive() const
  {
    return heaterFault != HeaterFault::None && (!alarmSilenced || heaterFault == HeaterFault::StuckOn);
  }
  // Stops the current sound and silences the fault alarm. Call it when the user presses a button.
  void silence();

  // ---- Formatting helpers for the screens
  static String formatMinutes(unsigned long sec); // "<1 min", "12 min"
  static String formatClock(unsigned long sec);   // "3:07"

private:
  struct ProfileAnalysis
  {
    int soakStartTime = 0;
    int soakEndTime = 0;
    int peakTime = 0;
    int peakTemp = 0;
    int endTime = 0;
    bool hasSoak = false;
    bool computed = false;
  };

  static constexpr int D_WINDOW = 9; // Samples the derivative is taken across (~2 s)

  HotplateConfig cfg;
  Adafruit_MAX31855 *thermocouple = nullptr;
  Preferences prefs;
  bool prefsOk = false;
  HotplateEventCallback eventCallback = nullptr;

  // Heater and safety
  bool heating = false;
  float heaterDuty = 0;
  uint32_t pwmMax = 0;
  HeaterFault heaterFault = HeaterFault::None;
  int sensorFaultCount = 0;
  unsigned long highDutySinceMs = 0;
  float highDutyStartTemp = 0;
  unsigned long heaterOffSinceMs = 0;
  bool heaterOffTracking = false;
  float heaterOffMinTemp = 0;

  // Temperature
  float currentTemp = 0;
  bool tempOk = false;
  unsigned long lastTempSampleMs = 0;
  unsigned long tempSampleCount = 0;

  // PID
  double Kp = 5.0;
  double Ki = 0.03;
  double Kd = 20.0;
  double pidIntegral = 0;
  double pidDTerm = 0;
  unsigned long pidLastSampleMs = 0;
  unsigned long pidLastSampleCount = 0;
  unsigned long pidWindowStart = 0;
  float dHistTemp[D_WINDOW];
  unsigned long dHistMs[D_WINDOW];
  int dHistCount = 0;
  int dHistHead = 0;

  // Feedforward
  bool ffEnabled = false;
  float ffLossPerC = 0;
  float ffSecPerC = 0;
  float ffAmbient = 25;

  // Runs
  RunMode runMode = RunMode::Idle;
  unsigned long runStartMs = 0;
  int heatTarget = 100;

  // Reflow
  ReflowProfile profiles[HOTPLATE_PROFILE_COUNT];
  ProfileAnalysis profileAnalysis[HOTPLATE_PROFILE_COUNT];
  int reflowIdx = 0;
  int reflowDisplayTarget = 0;
  float profileClockS = 0;
  unsigned long lastProfileTickMs = 0;
  unsigned long peakHoldMs = 0;
  bool peakReached = false;
  ProfilePhase currentPhase = ProfilePhase::Preheat;

  // Autotune
  AutotuneStage atStage = AutotuneStage::HeatUp;
  float atSetpoint = 0;
  unsigned long atStartMs = 0;
  float atStartTemp = 0;
  float atAmbient = 25;
  float atRateT1 = 0, atRateT2 = 0;
  unsigned long atRateT1Ms = 0;
  float atMaxRate = 0;
  bool atRateValid = false;
  bool atHeaterOn = false;
  unsigned long atLastSwitchMs = 0;
  int atCycle = -1;
  unsigned long atCycleStartMs = 0;
  unsigned long atCycleOnMs = 0;
  float atCycleMax = 0, atCycleMin = 0;
  float atSumAmp = 0, atSumPeriodS = 0, atSumDuty = 0;
  int atMeasured = 0;
  float atAllPeriodSum = 0;
  int atClosedCycles = 0;
  float atEstRate = 0.5f;
  float atEstPeriodS = 150;
  AutotuneResult atResult = AutotuneResult::None;
  String atResultText;

  // Buzzer
  int buzzerRemaining = 0;
  unsigned long buzzerOnMs = 0;
  unsigned long buzzerOffMs = 0;
  unsigned long buzzerNextMs = 0;
  bool buzzerSounding = false;
  int buzzerGroupCount = 0;
  int buzzerGroupsLeft = 0;
  unsigned long buzzerGroupGapMs = 0;
  bool alarmSilenced = false;
  unsigned long lastAlarmBurstMs = 0;
  bool heatReachedNotified = false;

  unsigned long lastLogMs = 0;

  // HotplateCore.cpp
  void emit(HotplateEvent event, const char *text);
  void sampleTemperature();
  void checkHeaterHealth(unsigned long now);
  void raiseFault(HeaterFault fault);
  bool canStartRun(String *error);
  void stopRun();
  void controlTick();
  void serviceBuzzer();
  void logTemperature();

  // HotplatePid.cpp
  void heaterWrite(bool on);
  void applyDuty(float duty);
  void resetPid();
  float feedforwardDuty(float targetCelsius, float targetRate) const;
  void updateHeaterControl(float targetCelsius, float targetRate);
  void savePidGains();
  void saveFeedforward();

  // HotplateProfiles.cpp
  void loadDefaultProfiles();
  void analyzeProfile(int index);
  int stepTime(int index, int i) const { return profiles[index].steps[i][0]; }
  int stepTemp(int index, int i) const { return profiles[index].steps[i][1]; }
  float profileTempAt(int index, float t) const;
  float profileStartTimeFor(int index, float temp);
  ProfilePhase getProfilePhase(int index, int elapsedSec);
  bool validateProfileSteps(const int steps[][2], String *error) const;
  void saveProfile(int index);
  void loadProfiles();
  void reflowTick();

  // HotplateAutotune.cpp
  void setAutotuneResult(AutotuneResult result, const String &text);
  unsigned long autotuneRemainingSec();
  void failAutotune(const String &reason);
  void finishAutotune();
  void closeAutotuneCycle(unsigned long now);
  void autotuneTick();

  // HotplateSerial.cpp
  void handleUploadCommand(const String &command);
  void handlePidCommand(const String &command);
  void handleFeedforwardCommand(const String &command);
  void handleAutotuneCommand(const String &command);
  static bool parseKeyValuePair(const String &input, char separator, String &key, String &value);
  static bool isInteger(const String &s);
  bool parseProfileSteps(const String &data, int out[][2]);
};
