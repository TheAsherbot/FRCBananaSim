/**
 * @file PacingWaiter.cpp
 * @brief See PacingWaiter.h — accurate pacing waits on Windows.
 */
#include "Headless/PacingWaiter.h"

#include <thread>

#if defined(_WIN32)
#ifndef NOMINMAX
#define NOMINMAX
#endif
#ifndef WIN32_LEAN_AND_MEAN
#define WIN32_LEAN_AND_MEAN
#endif
#include <windows.h>
#include <timeapi.h>
#pragma comment(lib, "winmm.lib")
#endif

namespace FRCBananaSim::Headless
{
    PacingWaiter::PacingWaiter()
    {
#if defined(_WIN32)
        timer_ = CreateWaitableTimerExW(
            nullptr, nullptr, CREATE_WAITABLE_TIMER_HIGH_RESOLUTION,
            TIMER_ALL_ACCESS);
        if (!timer_)
        {
            // Pre-1803 Windows: plain timer + scoped 1 ms period so
            // the wait still lands near the deadline instead of the
            // default ~15.625 ms tick.
            timer_ = CreateWaitableTimerExW(nullptr, nullptr, 0,
                                            TIMER_ALL_ACCESS);
            if (timer_ && timeBeginPeriod(1) == TIMERR_NOERROR)
                raisedPeriod_ = true;
        }
#endif
    }

    PacingWaiter::~PacingWaiter()
    {
#if defined(_WIN32)
        if (timer_)
            CloseHandle(static_cast<HANDLE>(timer_));
        if (raisedPeriod_)
            timeEndPeriod(1);
#endif
    }

    void PacingWaiter::WaitUntil(
        std::chrono::steady_clock::time_point deadline)
    {
#if defined(_WIN32)
        if (timer_)
        {
            for (;;)
            {
                const auto remaining =
                    deadline - std::chrono::steady_clock::now();
                if (remaining.count() <= 0)
                    return;
                // Relative due time in 100 ns units, negative.
                const auto remainingNs =
                    std::chrono::duration_cast<std::chrono::nanoseconds>(
                        remaining).count();
                LARGE_INTEGER due;
                due.QuadPart = -(remainingNs / 100);
                if (due.QuadPart == 0)
                    due.QuadPart = -1;
                if (!SetWaitableTimer(static_cast<HANDLE>(timer_), &due,
                                      0, nullptr, nullptr, FALSE) ||
                    WaitForSingleObject(static_cast<HANDLE>(timer_),
                                        INFINITE) != WAIT_OBJECT_0)
                {
                    break; // Fall through to sleep_until below.
                }
                // Loop: re-check against steady_clock so an early
                // wake never releases the slice ahead of schedule.
            }
        }
#endif
        std::this_thread::sleep_until(deadline);
    }
}
