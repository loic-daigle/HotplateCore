// Tuning constants shared by the library's .cpp files. Not part of the public API.
#pragma once

namespace hpc
{
// Temperature
constexpr unsigned long TEMP_SAMPLE_MS = 250; // The MAX31855 converts in about 100 ms
constexpr int SENSOR_FAULT_LIMIT = 3;         // Consecutive bad reads before it counts as a fault

// "Not heating": duty above RUNAWAY_DUTY for RUNAWAY_WINDOW_MS with less than RUNAWAY_MIN_RISE_C
// of rise, counted from the lowest point. Catches a thermocouple that fell off the plate.
constexpr float RUNAWAY_DUTY = 0.8f;
constexpr unsigned long RUNAWAY_WINDOW_MS = 90000;
constexpr float RUNAWAY_MIN_RISE_C = 5.0f;

// "Stuck on": once the heater has been off STUCK_ON_SETTLE_MS (the plate's own overshoot is over),
// the plate rising STUCK_ON_RISE_C above its lowest point means the SSR/MOSFET is shorted
constexpr unsigned long STUCK_ON_SETTLE_MS = 60000;
constexpr float STUCK_ON_RISE_C = 15.0f;

// PID. Output units: PID_OUTPUT_SCALE = 100% duty.
constexpr double PID_OUTPUT_SCALE = 300.0;
constexpr double PID_D_FILTER = 0.3; // Low-pass on the derivative, 0..1 (lower = smoother)

// Reflow: the PID aims REFLOW_LOOKAHEAD_S ahead on the profile; at the peak the profile
// clock waits until the plate is within PEAK_TOLERANCE_C, for up to PEAK_HOLD_MAX_MS
constexpr float REFLOW_LOOKAHEAD_S = 10.0f;
constexpr float PEAK_TOLERANCE_C = 5.0f;
constexpr unsigned long PEAK_HOLD_MAX_MS = 120000;

// Soak detection in a profile
constexpr float SOAK_SLOPE_THRESHOLD = 0.05f; // C/s considered flat
constexpr int MIN_SOAK_DURATION = 30;         // s

// Autotune (relay test)
constexpr float AT_HYST = 2.0f;
constexpr int AT_DISCARD_CYCLES = 1; // The first cycle still carries the heat-up overshoot
constexpr int AT_MEASURE_CYCLES = 4;
constexpr unsigned long AT_MAX_MS = 60UL * 60000;
constexpr unsigned long AT_HALF_CYCLE_MAX_MS = 15UL * 60000;
} // namespace hpc
