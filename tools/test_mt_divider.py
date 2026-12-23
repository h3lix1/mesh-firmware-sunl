# SPDX-License-Identifier: GPL-3.0-only
"""Run the X1 initVariant and Power.cpp battery code with a simulated ADC.

Guard against enabling the divider at boot, sampling before it settles, or
leaving it on between checks, including when the five-second cache is used.
"""

import os
import subprocess
import tempfile
import unittest
from pathlib import Path

ROOT = Path(os.getenv("MESH_FIRMWARE", Path(__file__).resolve().parents[1]))
X1 = ROOT / "variants/nrf52840/seeed_mesh_tracker_X1"

STUBS = r"""
#include <algorithm>
#include <cassert>
#include <cmath>
#include <cstdint>
#include <string>
#include "variant.h"
using std::clamp;
constexpr int LOW=0, HIGH=1, OUTPUT=2, INPUT_PULLDOWN=3, EXT_PWR_DETECT_VALUE=1;
constexpr int NUM_CELLS=1, NUM_OCV_POINTS=11;
static_assert(PIN_BAT_ADC_EN==38 && BATTERY_PIN==2);
static std::string events;
static uint32_t ms=100;
static int rawSample=2786;
uint32_t millis() { return ms; }
void pinMode(int pin, int mode) {
    if (pin==38) { assert(mode==OUTPUT); events+='O'; }
}
void digitalWrite(int pin, int value) {
    if (pin==38) events+=value ? 'H' : 'L';
}
int digitalRead(int) { return LOW; }
void delay(unsigned duration) { assert(duration==10); ms+=duration; events+='D'; }
int analogRead(int pin) { assert(pin==2); events+='A'; return rawSample; }
namespace concurrency {
    int nrf52SaadcLock;
    struct LockGuard { explicit LockGuard(int) {} };
}
namespace Throttle {
    bool isWithinTimespanMs(uint32_t last, uint32_t interval) { return ms-last < interval; }
}
struct { struct { float adc_multiplier_override=0; } power; } config;
#include "variant.cpp"
"""

TESTS = r"""
int main() {
    initVariant();
    assert(events=="LO"); // The nRF52 core preloads the output latch high.
    const auto cycle = "OHD" + std::string(15, 'A') + "L";
    events.clear();
    assert(analogLevel.getBattVoltage()==4081 && events==cycle);
    events.clear();
    rawSample=2600;
    ms=5099;
    assert(analogLevel.getBattVoltage()==4081 && events.empty());
    ms=5100;
    assert(analogLevel.getBattVoltage()==3944 && events==cycle);
}
"""


class X1Divider(unittest.TestCase):
    def test_divider_only_on_for_fresh_samples(self):
        power = (ROOT / "src/Power.cpp").read_text()
        start = power.index("class HasBatteryLevel")
        base = power[start : power.index("\n};", start) + 3]
        end = "static AnalogBatteryLevel analogLevel;"
        adc = power[
            power.index("#ifdef BATTERY_PIN", start) : power.index(end) + len(end)
        ]
        with tempfile.TemporaryDirectory() as folder:
            path = Path(folder)
            for name in (
                "WVariant",
                "DebugConfiguration",
                "nrf",
                "wiring_constants",
                "wiring_digital",
            ):
                (path / f"{name}.h").touch()
            (path / "divider.cpp").write_text("\n".join((STUBS, base, adc, TESTS)))
            subprocess.run(
                [
                    os.environ.get("CXX", "c++"),
                    "-std=c++20",
                    "-Wall",
                    "-Werror",
                    "-DARCH_NRF52",
                    "-DMESH_TRACKER_X1",
                    "-DLR2021_SLEEP_OFFLOAD",
                    "-I.",
                    "-I",
                    str(X1),
                    "divider.cpp",
                    "-o",
                    "divider",
                ],
                cwd=path,
                check=True,
            )
            subprocess.run([str(path / "divider")], cwd=path, check=True, timeout=5)


if __name__ == "__main__":
    unittest.main()
