# SPDX-License-Identifier: GPL-3.0-only
"""Exercise the LR2021 handoff in src/airtime.cpp using simulated host uptime.

The rolling channel window must age while the host sleeps, and a relay must
remain charged against the TX budget. Treating a whole session as recent,
discarding local traffic, or summing a radio bucket twice breaks those gates.
"""

import os
import shutil
import subprocess
import tempfile
import unittest
from pathlib import Path

ROOT = Path(os.getenv("MESH_FIRMWARE", Path(__file__).resolve().parents[1]))

HARNESS = r"""
#include <cassert>
#include <cmath>
#include <cstddef>
#include <cstdint>
#define LOG_WARN(...) ((void)0)
#define LOG_DEBUG(...) ((void)0)
static uint32_t secs;
namespace Time { uint32_t getUptimeSecs() { return secs; } }
float getEffectiveDutyCycle() { return 1.0f; }
struct { struct {bool override_duty_cycle = false;} lora; } config;
namespace concurrency {
struct Lock {};
struct LockGuard { explicit LockGuard(Lock *) {} };
struct OSThread {
    static inline OSThread *task;
    bool canSleep = false;
    explicit OSThread(const char *) {task = this;}
    virtual int32_t runOnce() = 0;
};
}
#include "airtime.cpp"

void near(float got, float expected) {
    assert(std::fabs(got - expected) < 0.0001f);
}

int main() {
    AirTime a;
    a.setOffloadQuiet(true);
    near(a.meanChannelUtilizationPercent(), 0);
    secs = 20;
    a.logAirtime(TX_LOG, 3600);
    a.logAirtime(RX_LOG, 1000);
    a.logAirtime(RX_ALL_LOG, 400);
    near(a.meanChannelUtilizationPercent(), 25);

    // Only the latest six buckets are fresh after an extended sleep.
    secs = 309;
    a.mergeOffload({309, {1000, 2000, 3000, 4000, 5000, 6000}, 22000, 5000, 1800, {1000, 800}});
    near(a.channelUtilizationPercent(), 35);
    assert(a.isTxAllowedChannelUtil() && !a.isTxAllowedChannelUtil(true));
    near(a.utilizationTXPercent(), 0.15f);
    near(a.meanChannelUtilizationPercent(), 33800 / 3090.0f);
    assert(concurrency::OSThread::task->canSleep);

    // An addressed mailbox packet is accounted on the host. The next session can share a slot.
    a.logAirtime(RX_LOG, 3000);
    near(a.channelUtilizationPercent(), 40);
    assert(!a.isTxAllowedChannelUtil());
    a.mergeOffload({309, {600}, 600, 0, 0});
    near(a.channelUtilizationPercent(), 41);
    secs = 310;
    near(a.channelUtilizationPercent(), 31);
    secs = 350;
    near(a.channelUtilizationPercent(), 4600 / 600.0f);
    secs = 360;
    near(a.channelUtilizationPercent(), 0);
    near(a.meanChannelUtilizationPercent(), 37400 / 3600.0f);

    // A handoff crosses a minute and hour boundary before the lock can be taken.
    AirTime b;
    secs = 3600;
    b.mergeOffload({3599, {2000, 2000, 2000, 2000, 2000, 2000}, 8000, 3000, 18000, {18000}});
    near(b.channelUtilizationPercent(), 10000 / 600.0f);
    assert(!b.isTxAllowedAirUtil());
    uint32_t hours[PERIODS_TO_LOG] = {};
    for (auto type : {TX_LOG, RX_LOG, RX_ALL_LOG}) {
        assert(b.airtimeReport(type, hours, PERIODS_TO_LOG));
        assert(!hours[0] && hours[1] == (type == TX_LOG ? 18000U : type == RX_LOG ? 8000U : 3000U));
    }
    secs = 7139;
    assert(!b.isTxAllowedAirUtil());
    secs = 7140;
    assert(b.isTxAllowedAirUtil());
    near(b.utilizationTXPercent(), 0);
    near(b.channelUtilizationPercent(), 0);
    near(b.meanChannelUtilizationPercent(), 29000 / 71400.0f);

    // Expired history cannot reappear in a reused slot. Reject future timestamps.
    secs = 36000;
    b.mergeOffload({3599, {5000}, 10000, 2000, 18000, {18000}});
    b.mergeOffload({36001, {9000}, 20000, 2000, 30000, {30000}});
    near(b.meanChannelUtilizationPercent(), 59000 / 360000.0f);
    near(b.channelUtilizationPercent(), 0);
    near(b.utilizationTXPercent(), 0);
    assert(b.airtimeReport(TX_LOG, hours, PERIODS_TO_LOG));
    for (auto entry : hours) assert(!entry);

    // Three hours offloaded, ending in minute 182. Only minutes 182, 179 and 124 have recent TX.
    AirTime router;
    secs = 182 * 60 + 5;
    AirTime::OffloadAirtime session{secs, {1800}, 2000, 0, 108000, {1800, 3600}};
    session.relayMs[12] = 5400;
    router.mergeOffload(session);
    router.logAirtime(TX_LOG, 360);
    near(router.utilizationTXPercent(), 0.31f);
    near(router.meanChannelUtilizationPercent(), 110360 / (10.0f * secs));
    assert(router.airtimeReport(TX_LOG, hours, PERIODS_TO_LOG) && hours[0] == 108360);
    secs = 184 * 60 - 1;
    near(router.utilizationTXPercent(), 0.31f);
    ++secs;
    near(router.utilizationTXPercent(), 0.16f);
    AirTime delayed;
    delayed.mergeOffload(session);
    near(delayed.utilizationTXPercent(), 0.15f);
    secs = 239 * 60;
    near(router.utilizationTXPercent(), 0.06f);
    secs = 242 * 60;
    near(router.utilizationTXPercent(), 0);

    // Long-term busy time exceeds 32-bit milliseconds on a busy network.
    AirTime c;
    for (secs = 300; secs <= 6000000; secs += 300) {
        c.mergeOffload({secs, {0, 8000, 8000, 8000, 8000, 8000}, 240000, 0, 0});
        near(c.meanChannelUtilizationPercent(), 80);
    }
}
"""


class RadioAirtime(unittest.TestCase):
    def test_offload_windows(self):
        with tempfile.TemporaryDirectory() as folder:
            path = Path(folder)
            for name in ("airtime.cpp", "airtime.h"):
                shutil.copyfile(ROOT / "src" / name, path / name)
            for stub in (
                "Arduino",
                "MeshRadio",
                "NodeDB",
                "UptimeClock",
                "configuration",
                "concurrency/Lock",
                "concurrency/LockGuard",
                "concurrency/OSThread",
            ):
                header = path / (stub + ".h")
                header.parent.mkdir(exist_ok=True, parents=True)
                header.touch()
            (path / "airtime_test.cpp").write_text(HARNESS)
            subprocess.run(
                [
                    os.environ.get("CXX", "c++"),
                    "-std=c++20",
                    "-Wall",
                    "-Werror",
                    "-DPIO_UNIT_TESTING",
                    "-DLR2021_SLEEP_OFFLOAD",
                    "-I.",
                    "airtime_test.cpp",
                    "-o",
                    "test",
                ],
                cwd=path,
                check=True,
            )
            subprocess.run([str(path / "test")], cwd=path, check=True, timeout=10)


if __name__ == "__main__":
    unittest.main()
