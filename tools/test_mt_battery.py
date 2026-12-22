# SPDX-License-Identifier: GPL-3.0-only
"""Exercise the LR2021 battery scheduler with a simulated 32-bit clock.

MESH_FIRMWARE defaults to the repository root. No hardware is needed.
"""

import os
import subprocess
import tempfile
import unittest
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
SRC = Path(os.getenv("MESH_FIRMWARE", ROOT)) / "src"

STUBS = r"""
#include <cassert>
#include <cstdint>
#include "Throttle.h"
#include "power/LR2021Power.h"

static uint32_t ms;
namespace Time { uint32_t getMillis() { return ms; } }
namespace lr2021power {
    bool parked = true;
    bool quiet() { return parked; }
}
namespace lr2021offload {
    bool armed = true;
    bool active() { return armed; }
}
struct OSThread {
    bool enabled = true;
    uint32_t interval = 0, _cached_next_run = 0;
    void setIntervalFromNow(uint32_t delay) {
        interval = delay;
        _cached_next_run = ms + delay;
    }
    virtual long tillRun(unsigned long time) {
        // Match ArduinoThread's 32-bit unsigned subtraction and signed result on both MCUs.
        return enabled ? int32_t(_cached_next_run - uint32_t(time)) : INT32_MAX;
    }
};
struct PowerStatus {
    bool initialized = true, hasBattery = true, charging = false, usb = false;
    uint8_t pct = 60;
#ifdef MESH_TRACKER_X1
    int mv = 3798;
#else
    int mv = 7440;
#endif
    bool isInitialized() const { return initialized; }
    bool getHasBattery() const { return hasBattery; }
    bool getHasUSB() const { return usb; }
    bool getIsCharging() const { return charging; }
    int getBatteryVoltageMv() const { return mv; }
    uint8_t getBatteryChargePercent() const { return pct; }
};
struct { struct { unsigned device_battery_ina_address = 0; } power; } config;
struct AnalogBatteryLevel {
    bool aboveReserve = true;
    void sample(float scaled);
} analogLevel, alternate, *batteryLevel = &analogLevel;
struct Power : OSThread {
    PowerStatus status, *statusHandler = &status;
    uint8_t low_voltage_counter = 0;
    unsigned reads = 0;
    bool lowSample = false, edgeDuringRead = false;
    void readPowerStatus() {
        ++reads;
        if (lowSample) ++low_voltage_counter;
        if (edgeDuringRead) setIntervalFromNow(0);
    }
    long tillRun(unsigned long time) override;
    void refreshForTelemetry();
};
"""

TESTS = r"""
int main() {
    Power p;
    assert(p.tillRun(ms) == 0); // startup
    ms = UINT32_MAX - 14999;
    p.setIntervalFromNow(20000);
    assert(p.tillRun(ms) == 300000);
    assert(lr2021power::cappedIdleMs(p.tillRun(ms)) == 300000);
    ms += 15000; // wrap to zero
    assert(p.tillRun(ms) == 285000);
    ms += 284999;
    assert(p.tillRun(ms) == 1);
    ++ms;
    assert(p.tillRun(ms) == 0);

    // A healthy, quiet node should reach every battery deadline in a single application wait.
    for (unsigned i = 0; i < 288; ++i) {
        p.setIntervalFromNow(normalBatteryMs);
        const uint32_t wait = lr2021power::cappedIdleMs(p.tillRun(ms));
        assert(wait == 300000);
        ms += wait;
        assert(p.tillRun(ms) == 0);
    }

    p.setIntervalFromNow(20000);
    p.enabled = false;
    assert(p.tillRun(ms) == INT32_MAX);
    p.enabled = true;
    p.statusHandler = nullptr;
    assert(p.tillRun(ms) == 20000);
    p.statusHandler = &p.status;
    p.status.initialized = false;
    assert(p.tillRun(ms) == 20000);
    p.status.initialized = true;
    p.status.hasBattery = false;
    assert(p.tillRun(ms) == 20000);
    p.status.hasBattery = true;
    p.status.pct = 101;
    assert(p.tillRun(ms) == 20000);
    p.status.pct = 20;
    assert(p.tillRun(ms) == 20000);
    p.status.pct = 21;
    assert(p.tillRun(ms) == 300000);

    // A real voltage dip beats a healthy filtered percentage.
    analogLevel.sample(OCV[8]);
    assert(p.tillRun(ms) == 20000);
    analogLevel.sample(OCV[8] + 1);
    assert(p.tillRun(ms) == 300000);
    p.low_voltage_counter = 1;
    assert(p.tillRun(ms) == 20000);
    p.low_voltage_counter = 0;
    batteryLevel = &alternate;
    assert(p.tillRun(ms) == 20000);
    batteryLevel = &analogLevel;
    config.power.device_battery_ina_address = 0x40;
    assert(p.tillRun(ms) == 20000);
    config.power.device_battery_ina_address = 0;

    p.status.pct = 100;
    p.status.usb = true;
#ifdef MESH_TRACKER_X1
    assert(p.tillRun(ms) == 20000);
    p.status.usb = false;
    p.status.charging = true;
    assert(p.tillRun(ms) == 20000);
#else
    // A full 1W2 pack can set both inferred flags with no USB host.
    p.status.mv = 8100;
    p.status.charging = true;
    analogLevel.sample(p.status.mv);
    assert(p.tillRun(ms) == 300000);
#endif
    p.status = {};

    lr2021offload::armed = false;
    assert(p.tillRun(ms) == 20000);
    lr2021offload::armed = true;
    lr2021power::parked = false;
    assert(p.tillRun(ms) == 20000);
    lr2021power::parked = true;
    ms += 30000;
    assert(p.tillRun(ms) == 270000);
    lr2021power::parked = false;
    assert(p.tillRun(ms) <= 0); // pairing, power or offload disabled
    p.refreshForTelemetry();
    assert(p.reads == 0);
    lr2021power::parked = true;
    lr2021offload::armed = false;
    assert(p.tillRun(ms) <= 0); // radio fallback
    lr2021offload::armed = true;

    p.setIntervalFromNow(0); // GPIO/charger interrupt wins
    p.refreshForTelemetry();
    assert(p.reads == 0 && p.tillRun(ms) == 0);
    p.setIntervalFromNow(250);
    assert(p.tillRun(ms) == 250);

    ms = UINT32_MAX - 9999;
    p.setIntervalFromNow(20000);
    ms += 19999;
    p.refreshForTelemetry();
    assert(p.reads == 0);
    ++ms;
    p.enabled = false;
    p.refreshForTelemetry();
    assert(p.reads == 0);
    p.enabled = true;
    p.refreshForTelemetry();
    assert(p.reads == 1 && p.tillRun(ms) == 300000);
    p.refreshForTelemetry();
    assert(p.reads == 1);
    ms += 60000;
    p.lowSample = true;
    p.refreshForTelemetry();
    assert(p.reads == 2 && p.low_voltage_counter == 1 && p.tillRun(ms) == 20000);
    ms += 20000;
    p.refreshForTelemetry();
    assert(p.reads == 2 && p.low_voltage_counter == 1 && p.tillRun(ms) == 0);
    p.low_voltage_counter = 0;
    p.lowSample = false;
    p.edgeDuringRead = true;
    p.refreshForTelemetry();
    assert(p.reads == 3 && p.tillRun(ms) == 0);
}
"""


class BatteryDeadlines(unittest.TestCase):
    def test_battery_schedule(self):
        power = (SRC / "Power.cpp").read_text()
        start = power.index("static constexpr int32_t normalBatteryMs")
        methods = power[start : power.index("int32_t Power::runOnce(", start)]
        reserve = next(
            line for line in power.splitlines() if "aboveReserve = scaled" in line
        )
        telemetry = (SRC / "modules/Telemetry/DeviceTelemetry.cpp").read_text()
        self.assertIn("power->refreshForTelemetry();", telemetry)
        for variant, flags in (
            ("nrf52840/seeed_mesh_tracker_X1", ["-DARCH_NRF52", "-DMESH_TRACKER_X1"]),
            ("esp32s3/t-beam-1w", ["-DARCH_ESP32", "-DT_BEAM_1W"]),
        ):
            with self.subTest(variant=variant), tempfile.TemporaryDirectory() as folder:
                path = Path(folder)
                header = (SRC.parent / "variants" / variant / "variant.h").read_text()
                curve = next(
                    line
                    for line in header.splitlines()
                    if line.startswith("#define OCV_ARRAY ")
                )
                sample = f"""
{curve}
constexpr int NUM_CELLS = 1, NUM_OCV_POINTS = 11;
constexpr int OCV[] = {{OCV_ARRAY}};
void AnalogBatteryLevel::sample(float scaled) {{
{reserve}
}}
"""
                (path / "battery.cpp").write_text(STUBS + sample + methods + TESTS)
                subprocess.run(
                    [
                        os.environ.get("CXX", "c++"),
                        "-std=c++20",
                        "-Wall",
                        "-Werror",
                        "-DLR2021_SLEEP_OFFLOAD",
                        *flags,
                        "-I",
                        str(SRC / "mesh"),
                        "-I",
                        str(SRC),
                        "battery.cpp",
                        "-o",
                        "check",
                    ],
                    cwd=path,
                    check=True,
                )
                subprocess.run([str(path / "check")], cwd=path, check=True, timeout=5)


if __name__ == "__main__":
    unittest.main()
