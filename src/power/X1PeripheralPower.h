// SPDX-License-Identifier: GPL-3.0-only
#pragma once

#include <cstddef>

class ScanI2C;

namespace x1power
{
void finishScan(const ScanI2C &scan);
void acquireHaptic();
void releaseHaptic();
void shutdown();
void appendStatus(char *message, size_t size);

class SensorUse
{
  public:
    SensorUse();
    ~SensorUse();
    SensorUse(const SensorUse &) = delete;
    SensorUse &operator=(const SensorUse &) = delete;
};
} // namespace x1power
