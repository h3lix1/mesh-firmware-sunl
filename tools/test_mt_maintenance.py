# SPDX-License-Identifier: GPL-3.0-only
"""Check the patched airtime and LED tasks using simulated time and pins.

Set MESH_FIRMWARE to test a checkout other than this one.
"""

import os
import shutil
import subprocess
import tempfile
import unittest
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
SRC = Path(os.getenv("MESH_FIRMWARE", ROOT)) / "src"

DRIVER = r"""
#include <cassert>
#include <cstdint>
#include <cstddef>
#define PIO_UNIT_TESTING 1
#define MESHTASTIC_EXCLUDE_INPUTBROKER 1
#define LED_STATE_ON 1
#define LED_STATE_OFF 0
#define LED_POWER 1
#ifdef ARCH_NRF52
#define LED_POWER_CRITICAL 2

#endif
#define LOG_WARN(...) ((void)0)
#define LOG_DEBUG(...) ((void)0)
static uint32_t clockMs;
static bool pins[4];
static bool parked;
uint32_t millis(){return clockMs;}
namespace Time {uint32_t getUptimeSecs(){return clockMs/1000;}}
namespace lr2021power {bool quiet(){return parked;}}
void digitalWrite(int pin,bool high) { pins[pin]=high; }
float getEffectiveDutyCycle(){return 1.0f;}
struct {
    struct {bool led_heartbeat_disabled;} device;
    struct {bool is_power_saving;} power;
    struct {bool override_duty_cycle;} lora;
} config;
namespace concurrency {
struct Lock {};
struct LockGuard { explicit LockGuard(Lock *) {} };
struct OSThread {
    static inline OSThread *last;
    bool canSleep = false;
    unsigned interval = 999;
    explicit OSThread(const char *) {last=this;}
    void setIntervalFromNow(unsigned t) {interval=t;}
    virtual int32_t runOnce()=0;
};
}
enum {STATUS_TYPE_POWER,STATUS_TYPE_BLUETOOTH};
namespace meshtastic {
struct Status { int getStatusType()const {return STATUS_TYPE_POWER;} };
struct BluetoothStatus {
    enum class ConnectionState {DISCONNECTED,CONNECTED,PAIRING};
    ConnectionState getConnectionState(){return ConnectionState::DISCONNECTED;}
    int onNewStatus;
};
}
meshtastic::BluetoothStatus bt,*bluetoothStatus=&bt;
struct Power {
    int onNewStatus;
    bool usb = false;
    int charge = 99;
    bool getHasUSB(){return usb;}
    bool getIsCharging(){return usb;}
    int getBatteryChargePercent(){return charge;}
} battery,*powerStatus=&battery;
template<class C,class V> struct CallbackObserver {
    CallbackObserver(C*, int(C::*)(V)) {}
    void observe(int*) {}
};
#include "mesh/Throttle.h"
bool Throttle::isWithinTimespanMs(uint32_t since, uint32_t span) {return clockMs-since<span;}
uint32_t Throttle::remainingMs(uint32_t since,uint32_t span) {
    return clockMs-since<span?span-(clockMs-since):0;
}
#include "airtime.cpp"
#include "StatusLEDModule.cpp"

int main() {
    AirTime a;
    auto *at=concurrency::OSThread::last;
    StatusLEDModule led;
    auto *lt=concurrency::OSThread::last;
    assert(at->runOnce()==1000 && !at->canSleep);
    assert(lt->runOnce()==1 && !lt->canSleep && pins[LED_POWER]);
    clockMs=1;
    assert(lt->runOnce()==999 && !pins[LED_POWER]);
#ifdef LR2021_SLEEP_OFFLOAD
    // End an active pulse immediately instead of sleeping with the LED lit.
    clockMs=1000;
    assert(lt->runOnce()==1 && pins[LED_POWER]);
    parked=true;
    a.setOffloadQuiet(true);
    led.refreshForOffload();
    assert(lt->interval==0 && !lt->canSleep);
    assert(lt->runOnce()==1000 && lt->canSleep && !pins[LED_POWER]);
    a.logAirtime(TX_LOG,36000);
    assert(at->canSleep && !a.isTxAllowedAirUtil());
    clockMs=61000;
    assert(a.channelUtilizationPercent()==0 && a.utilizationTXPercent()>0);
    clockMs=3601000;
    assert(a.isTxAllowedAirUtil() && a.utilizationTXPercent()==0);
    assert(at->runOnce()==1000 && at->canSleep);
    // Keep warning pulses timed, and sleep through the gap between bursts.
    meshtastic::Status update;
    battery.charge=4;
    led.handleStatusUpdate(&update);
    assert(!lt->canSleep && lt->interval==0);
    assert(lt->runOnce()==250 && !lt->canSleep);
#ifdef ARCH_NRF52
    assert(pins[LED_POWER_CRITICAL] && !pins[LED_POWER]);
#else
    assert(pins[LED_POWER]);
#endif
    clockMs+=2000;
    assert(lt->runOnce()==28000 && !lt->canSleep && !pins[1] && !pins[2]);
    battery.charge=60;
    led.handleStatusUpdate(&update);
    assert(lt->runOnce()==1000 && lt->canSleep);
    // Stale charging state after cable removal must not force the LED on.
    battery.usb=true;
    led.handleStatusUpdate(&update);
    assert(lt->runOnce()==1000 && lt->canSleep && !pins[1]);
    parked=false;
    a.setOffloadQuiet(false);
    led.refreshForOffload();
    assert(!at->canSleep && lt->interval==0);
    assert(lt->runOnce()==1000 && pins[1] && !lt->canSleep);
    battery.usb=false;
    led.handleStatusUpdate(&update);
    config.device.led_heartbeat_disabled=true;
    assert(lt->runOnce()==1000 && !pins[1]);
#ifdef MESH_TRACKER_X1
    // Only the sleep hook may change green in diagnostic mode. Red remains a battery warning.
    config.power.is_power_saving=true;
    config.device.led_heartbeat_disabled=false;
    battery.usb=true;
    led.handleStatusUpdate(&update);
    pins[LED_POWER]=true;
    assert(lt->runOnce()==1000 && pins[LED_POWER]);
    assert(lt->runOnce()==1000 && pins[LED_POWER]);
    battery.usb=false;
    battery.charge=80;
    led.handleStatusUpdate(&update);
    assert(lt->runOnce()==1000 && pins[LED_POWER]);
    parked=true;
    assert(lt->runOnce()==1000 && lt->canSleep && pins[LED_POWER]);
    battery.charge=4;
    clockMs+=31000;
    led.handleStatusUpdate(&update);
    assert(lt->runOnce()==250 && pins[LED_POWER_CRITICAL] && pins[LED_POWER]);
    led.setPowerLED(false);
    assert(!pins[LED_POWER]);
#endif
#endif
}
"""


class Maintenance(unittest.TestCase):
    def test_parked_and_awake(self):
        with tempfile.TemporaryDirectory() as folder:
            base = Path(folder)
            for name in (
                "modules/StatusLEDModule.cpp",
                "modules/StatusLEDModule.h",
                "airtime.cpp",
                "airtime.h",
            ):
                shutil.copyfile(SRC / name, base / Path(name).name)
            (base / "driver.cpp").write_text(DRIVER)
            for stub in (
                "BluetoothStatus",
                "MeshModule",
                "PowerStatus",
                "concurrency/OSThread",
                "configuration",
                "main",
                "Arduino",
                "MeshService",
                "mesh/RadioInterface",
                "power/LR2021Power",
                "MeshRadio",
                "concurrency/Lock",
                "concurrency/LockGuard",
                "NodeDB",
                "UptimeClock",
            ):
                path = base / (stub + ".h")
                path.parent.mkdir(exist_ok=True, parents=True)
                path.write_text("#pragma once\n")
            shutil.copyfile(SRC / "mesh/Throttle.h", base / "mesh/Throttle.h")
            for flags in (
                [],
                ["-DLR2021_SLEEP_OFFLOAD", "-DARCH_NRF52", "-DMESH_TRACKER_X1"],
                ["-DLR2021_SLEEP_OFFLOAD", "-DARCH_ESP32"],
            ):
                with self.subTest(flags=flags):
                    subprocess.run(
                        [
                            os.environ.get("CXX", "c++"),
                            "-std=c++20",
                            "-Wall",
                            "-Werror",
                            "-Wno-unused-private-field",
                            "-I.",
                            *flags,
                            "driver.cpp",
                            "-o",
                            "check",
                        ],
                        cwd=base,
                        check=True,
                    )
                    subprocess.run(
                        [str(base / "check")], cwd=base, check=True, timeout=8
                    )


if __name__ == "__main__":
    unittest.main()
