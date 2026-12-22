// SPDX-License-Identifier: GPL-3.0-only
#pragma once

#include "mesh/Throttle.h"
#include <cstdint>

namespace lr2021power
{
// Share one deadline with the healthy pack check, including when the radio has been quiet for a full interval.
constexpr int32_t idleBatteryMs = 5 * 60 * 1000;
constexpr int32_t awakeLimitMs = 30 * 1000;

constexpr uint32_t cappedIdleMs(uint32_t nextDeadlineMs)
{
    return nextDeadlineMs < idleBatteryMs ? nextDeadlineMs : idleBatteryMs;
}

// Boot and physical presses open the pairing window. A radio IRQ never extends it.
class WakeWindow
{
  public:
    void open(uint32_t now, uint32_t duration)
    {
        end = now + duration;
        armed = true;
    }

    bool wantSleep(uint32_t now, bool enabled, bool powered, bool connected)
    {
        if (armed && Throttle::deadlinePassedAt(now, end))
            armed = false;
        return enabled && !armed && !powered && !connected;
    }

  private:
    uint32_t end = 0;
    bool armed = false;
};

#ifdef LR2021_SLEEP_OFFLOAD
bool enabled();
bool quiet();
void buttonEdge();
void powerEdge();
void recordSleep(uint64_t before, uint64_t after, bool timer);
void update();
bool idle(long delayMs);
#endif
} // namespace lr2021power
