/**
 * @file TelemetryMacros.h
 * @brief Preprocessor macros for zero-overhead performance instrumentation across build configurations.
 */

#pragma once

#include "Telemetry/TelemeteryViewer/TelemetryTimer.h"

// Profiling scopes are always compiled in: recording is opt-in at
// runtime (Start Profiler button), and TelemetryTimer is a no-op
// while recording is off. Gating on _DEBUG made Start Profiler
// record zero samples in Release builds.
#define SIM_ENABLE_PROFILING 1

#if SIM_ENABLE_PROFILING
 /**
  * @def SIM_PROFILE_SCOPE(name)
  * @brief Measures execution duration for the enclosing code block under a custom label.
  */
#define SIM_PROFILE_SCOPE(name) ::FRCBananaSim::Telemetry::TelemetryTimer timer##__LINE__(name)

  /**
   * @def SIM_PROFILE_FUNCTION()
   * @brief Measures execution duration for the enclosing function using compiler function metadata.
   */
#define SIM_PROFILE_FUNCTION() SIM_PROFILE_SCOPE(__FUNCTION__)
#else
#define SIM_PROFILE_SCOPE(name)
#define SIM_PROFILE_FUNCTION()
#endif

