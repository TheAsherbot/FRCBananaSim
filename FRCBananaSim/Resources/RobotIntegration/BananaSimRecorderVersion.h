/**
 * @file BananaSimRecorderVersion.h
 * @brief Season detection and 2027-alpha switches for BananaSimRecorder.
 *
 * Supported: WPILib / Phoenix 6 / REVLib 2026, plus (from Phase 1.5) the
 * 2027 alphas. Anything older than the 2026 season is a hard compile error.
 *
 * Phase 1 ships against the 2026 APIs only. This header exists so the seams
 * are in one place before any alpha API is chased:
 *
 *   BANANASIM_WPILIB_SEASON    detected/overridable season year (2026, 2027, ...)
 *   BANANASIM_WPILIB_2027_ALPHA  1 when building against the WPILib 2027 alpha
 *   BANANASIM_PHOENIX_2027_ALPHA 1 when building against the Phoenix 6 2027 alpha
 *   BANANASIM_REVLIB_2027_ALPHA  1 when building against the REVLib 2027 alpha
 *
 * Detection today is deliberately conservative: well-known version macros are
 * honored when the toolchain provides them, a project may force a value by
 * defining any of the macros above before including the recorder headers
 * (e.g. -DBANANASIM_WPILIB_SEASON=2027), and otherwise the 2026 season is
 * assumed. Wiring detection to the real 2027-alpha version macros is Phase 1.5
 * work; every API touch point that must be rechecked then carries a searchable
 * alpha marker comment and is listed in Docs/2027AlphaCompatibility.md
 * (mirrored in 2027_ALPHA_NOTES.md next to this header).
 */

#pragma once

// ---------------------------------------------------------------------------
// WPILib season
// ---------------------------------------------------------------------------
// BANANASIM-2027-ALPHA: wpilib-version-detection — wire season detection to the real WPILib 2027 alpha version macros when they exist; P1 honors project overrides and known macros, else assumes 2026.
#ifndef BANANASIM_WPILIB_SEASON
#  if defined(WPILIB_VERSION_MAJOR)
#    define BANANASIM_WPILIB_SEASON WPILIB_VERSION_MAJOR
#  elif defined(WPILIB_YEAR)
#    define BANANASIM_WPILIB_SEASON WPILIB_YEAR
#  else
#    define BANANASIM_WPILIB_SEASON 2026
#  endif
#endif

#if BANANASIM_WPILIB_SEASON < 2026
#  error "BananaSimRecorder requires WPILib 2026 or newer (2026 season or the 2027 alpha). Older WPILib is not supported."
#endif

#ifndef BANANASIM_WPILIB_2027_ALPHA
#  if BANANASIM_WPILIB_SEASON >= 2027
#    define BANANASIM_WPILIB_2027_ALPHA 1
#  else
#    define BANANASIM_WPILIB_2027_ALPHA 0
#  endif
#endif

// ---------------------------------------------------------------------------
// CTRE Phoenix 6 season (only meaningful when BananaSimRecorderCTRE.h is used)
// ---------------------------------------------------------------------------
// BANANASIM-2027-ALPHA: phoenix-version-detection — wire season detection to the real Phoenix 6 2027 alpha version macros when they exist; P1 honors project overrides, else assumes 2026.
#ifndef BANANASIM_PHOENIX_SEASON
#  if defined(CTRE_PHOENIX_VERSION_MAJOR)
#    define BANANASIM_PHOENIX_SEASON CTRE_PHOENIX_VERSION_MAJOR
#  else
#    define BANANASIM_PHOENIX_SEASON 2026
#  endif
#endif

#if BANANASIM_PHOENIX_SEASON < 2026
#  error "BananaSimRecorderCTRE requires Phoenix 6 2026 or newer (2026 season or the 2027 alpha). Older Phoenix is not supported."
#endif

#ifndef BANANASIM_PHOENIX_2027_ALPHA
#  if BANANASIM_PHOENIX_SEASON >= 2027
#    define BANANASIM_PHOENIX_2027_ALPHA 1
#  else
#    define BANANASIM_PHOENIX_2027_ALPHA 0
#  endif
#endif

// ---------------------------------------------------------------------------
// REVLib season (only meaningful when BananaSimRecorderREV.h is used)
// ---------------------------------------------------------------------------
// BANANASIM-2027-ALPHA: revlib-version-detection — wire season detection to the real REVLib 2027 alpha version macros when they exist; P1 honors project overrides, else assumes 2026.
#ifndef BANANASIM_REVLIB_SEASON
#  if defined(REVLIB_VERSION_MAJOR)
#    define BANANASIM_REVLIB_SEASON REVLIB_VERSION_MAJOR
#  else
#    define BANANASIM_REVLIB_SEASON 2026
#  endif
#endif

#if BANANASIM_REVLIB_SEASON < 2026
#  error "BananaSimRecorderREV requires REVLib 2026 or newer (2026 season or the 2027 alpha). Older REVLib is not supported."
#endif

#ifndef BANANASIM_REVLIB_2027_ALPHA
#  if BANANASIM_REVLIB_SEASON >= 2027
#    define BANANASIM_REVLIB_2027_ALPHA 1
#  else
#    define BANANASIM_REVLIB_2027_ALPHA 0
#  endif
#endif
