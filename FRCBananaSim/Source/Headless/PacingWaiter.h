/**
 * @file PacingWaiter.h
 * @brief Accurate sub-15 ms pacing waits for lockstep slices.
 *
 * Why this exists: at 20x speed a 20 ms robot-loop slice has a
 * 1 ms wall-clock budget. std::this_thread::sleep_until on
 * Windows wakes on the default ~15.625 ms timer tick unless the
 * process raised timer resolution, so every slice overslept to
 * ~15 ms and achieved speed collapsed to ~1.3x regardless of the
 * requested speed (LockstepEndToEndTest on Windows, 2026-12-20).
 * Engine::Run masks this in Main via timeBeginPeriod(1); the
 * headless runner and tests never did.
 *
 * On Windows this uses a high-resolution waitable timer
 * (CREATE_WAITABLE_TIMER_HIGH_RESOLUTION, Windows 10 1803+),
 * which waits accurately without raising the system-wide timer
 * period or burning a core spinning — important when a fleet of
 * up to 50 workers paces concurrently. Older Windows falls back
 * to a plain waitable timer plus a scoped timeBeginPeriod(1).
 * Other platforms use sleep_until, whose granularity is already
 * far below 1 ms.
 */
#pragma once

#include <chrono>

namespace FRCBananaSim::Headless
{
    class PacingWaiter
    {
    public:
        PacingWaiter();
        ~PacingWaiter();
        PacingWaiter(const PacingWaiter&) = delete;
        PacingWaiter& operator=(const PacingWaiter&) = delete;

        /// Block until deadline; returns immediately if already past.
        void WaitUntil(std::chrono::steady_clock::time_point deadline);

    private:
        void* timer_ = nullptr;   ///< Win32 waitable timer HANDLE.
        bool raisedPeriod_ = false; ///< Scoped timeBeginPeriod(1) active.
    };
}
