# SPDX-License-Identifier: GPL-3.0-only
"""Run the Meshtastic LR2021 CPU wake policy on mocked nRF52 and ESP32 hardware.

MESH_FIRMWARE defaults to the repository root. No board or PlatformIO required.
Only the hardware APIs, clock and offload driver are simulated.
"""

import os
import subprocess
import tempfile
import unittest
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
TREE = Path(os.environ.get("MESH_FIRMWARE", ROOT)).resolve()
SRC = TREE / "src"

CONFIG = r"""
#pragma once
#include <cassert>
#include <cstdint>
#include <initializer_list>
#include <string>
#include <cstring>
#include "mesh/Throttle.h"
#define LR2021_SLEEP_OFFLOAD 1
#include "mesh/LR2021Offload.h"

constexpr int LOW = 0, HIGH = 1, LR2021_IRQ_PIN = 1, NUM_DIGITAL_PINS = 48;
constexpr int default_min_wake_secs = 10;
enum { meshtastic_Config_DeviceConfig_Role_CLIENT,
       meshtastic_Config_DeviceConfig_Role_CLIENT_MUTE,
       meshtastic_Config_DeviceConfig_Role_ROUTER, OTHER };
#define IS_ONE_OF(x,a,b,c) ((x)==(a)||(x)==(b)||(x)==(c))
#ifdef ARCH_NRF52
#define BUTTON_ACTIVE_LOW false
#define MESH_TRACKER_X1 1
#define LOG_INFO(...) ((void)0)
constexpr int LED_POWER=24, LED_STATE_ON=1, LED_STATE_OFF=0;
bool awakePin=false;
unsigned edges=0;
void digitalWrite(int pin,int value){
    assert(pin==LED_POWER && awakePin!=bool(value));
    awakePin=value;
    ++edges;
}
#else
#define HAS_WIFI 1
#define T_BEAM_1W 1
#endif

bool held, irq, usbPowered, connectedNow, bleEnabled, armed, wifi, fix;
bool allowPark=true, capable=true, allowPreflight=true;
unsigned lastSleep, sleepCount, pauses, lastDelay;
uint32_t rebootAtMsec, shutdownAtMsec, ms, timeLastPowered;
struct Led {unsigned updates=0; void refreshForOffload(){++updates;}} led,*statusLEDModule=&led;
struct AirTime {bool deferred=false; void setOffloadQuiet(bool b){deferred=b;}} air,*airTime=&air;
uint64_t us=0;
namespace Time {
    uint32_t getMillis(){ return ms; }
    uint64_t getMicrosMonotonic(){return us;}
}
namespace concurrency {
    struct T { std::string ThreadName="Power"; } current;
    struct Controller {T *nextThread=&current;} mainController;
}
namespace Default { uint32_t getConfiguredOrDefaultMs(uint32_t x,uint32_t y=0){return 1000*(x?x:y);} }
uint32_t Throttle::remainingMs(uint32_t x,uint32_t y){return ms-x<y ? y-(ms-x) : 0;}
bool Throttle::isWithinTimespanMs(uint32_t x,uint32_t y=0){return ms-x<y;}
constexpr int meshtastic_PowerMon_State_BT_On=1, meshtastic_PowerMon_State_CPU_LightSleep=2;
struct Power { void setState(int){} void clearState(int){} } powerObj,*powerMon=&powerObj;
struct Config {
  struct {bool is_power_saving=true; uint32_t min_wake_secs=0,on_battery_shutdown_after_secs=0;} power;
  struct {int role=0; bool led_heartbeat_disabled=false;} device;
} config;
struct ModuleConfig { bool has_paxcounter=false; struct {bool enabled=false;} paxcounter; } moduleConfig;
struct Display { bool lit=true; void setOn(bool on){lit=on;} } display,*screen=&display;
struct GPS {bool acquiringFix(){return fix;}} gnss,*gps=&gnss;
bool usbConsoleHostAttached(){return usbPowered;}
bool powerHAL_isVBUSConnected(){return usbPowered;}
bool isWifiAvailable(){return wifi;}
void setBluetoothEnable(bool on){bleEnabled=on;}
int getResolvedButtonPin(){return 6;}
bool doPreflightSleep(){return allowPreflight;}
void sleepFor(unsigned duration){
    assert(duration>0 && duration<=300000 && armed && !bleEnabled);
#ifdef MESH_TRACKER_X1
    assert(!awakePin);
#endif
    lastSleep=duration;
    ++sleepCount;
}
#ifdef ARCH_ESP32
namespace lr2021power {void recordSleep(uint64_t a,uint64_t b,bool timer);}
void doLightSleep(unsigned duration){
    sleepFor(duration);
    uint64_t before=us;
    us+=duration*1000;
    lr2021power::recordSleep(before,us,true);
}
#endif
namespace concurrency {struct Delay {bool delay(unsigned duration){
    lastDelay=duration;
#ifndef ARCH_ESP32
    sleepFor(duration);
#endif
    us+=duration*1000;
    return true;
}} mainDelay;}
bool digitalRead(int pin){
    assert(pin==6 || pin==LR2021_IRQ_PIN);
#ifdef ARCH_NRF52
    return pin==6 ? held : irq;
#else
    return pin==6 ? !held : irq;
#endif
}
struct Bluetooth {
    bool isConnected(){return connectedNow;}
    bool pause(){
        assert(!connectedNow);
        ++pauses;
        if (allowPark) bleEnabled=false;
        return allowPark;
    }
#ifdef ARCH_NRF52
    bool pauseAdvertising(){return pause();}
} bt,*nrf52Bluetooth=&bt;
#else
    bool pauseForOffload(){return pause();}
} bt,*nimbleBluetooth=&bt;
#endif
namespace lr2021offload {
    bool supported(){return capable;}
    bool active(){return armed;}
    void setRequested(bool value){armed=value;}
}
"""

SCENARIOS = r"""
#include "power/LR2021Power.cpp"

void expect(bool sleeping){
    const bool change=lr2021power::quiet()!=sleeping;
    const unsigned updates=led.updates;
    lr2021power::update();
    assert(led.updates==updates+change && air.deferred==sleeping);
    assert(armed==sleeping && lr2021power::quiet()==sleeping);
    assert(bleEnabled!=sleeping && screen->lit!=sleeping);
#ifdef MESH_TRACKER_X1
    assert(awakePin==(config.power.is_power_saving && !config.device.led_heartbeat_disabled));
#endif
}

// A battery deadline exactly at the idle limit must be one battery wake, not a separate watchdog wake.
void expectTimedWake(long deadline,unsigned duration,const char *reason){
    auto &history=lr2021wake::history;
    history={};
    unsigned count=sleepCount;
    uint64_t before=us;
    assert(lr2021power::idle(deadline));
    assert(sleepCount==count+1 && lastSleep==duration && us-before==duration*1000ULL);
    history.finish(us);
    char line[384]={};
    assert(history.page(0,us,line,sizeof(line)) && strstr(line,"wakes=1 "));
    assert(history.page(32,us,line,sizeof(line)) && strstr(line,reason));
}

int main(){
    using namespace lr2021power;
    // A BLE connection crossing the minimum boot window must keep the MCU awake.
    expect(false);
    ms=9999; expect(false);
    ms=10000; connectedNow=true; expect(false);
    assert(!pauses);
    ms=18000; connectedNow=false; allowPark=false; expect(false);
    allowPark=true; expect(true);
    assert(!idle(0));
    assert(idle(123) && lastSleep==123);
    assert(idle(10000) && lastSleep==10000);
    assert(idle(20000) && lastSleep==20000);
    assert(idle(INT32_MAX) && lastSleep==300000);
    config.power.on_battery_shutdown_after_secs=19;
    assert(idle(20000) && lastSleep==1000);
    config.power.on_battery_shutdown_after_secs=0;
    // A mailbox IRQ may arrive between the power update and the sleep call.
    irq=true;
    assert(idle(300000) && sleepCount==5);
    irq=false;
    held=true;
    assert(idle(INT32_MAX) && sleepCount==5);
    held=false;
#ifdef MESH_TRACKER_X1
    // Boot plus five full waits. No blip for zero-delay or already-pending events.
    assert(edges==11 && awakePin);
    config.device.led_heartbeat_disabled=true;
    expect(true);
    assert(idle(20000) && !awakePin && edges==12);
    config.device.led_heartbeat_disabled=false;
    expect(true);
    assert(awakePin && edges==13);
    assert(idle(1) && awakePin && edges==15 && lastSleep==1);
#endif
    expect(true);
    assert(pauses==2);

    expectTimedWake(299999,299999,"reason=battery sleep_us=299999000 ");
    expectTimedWake(300000,300000,"reason=battery sleep_us=300000000 ");
    expectTimedWake(300001,300000,"reason=watchdog sleep_us=300000000 ");
    expectTimedWake(INT32_MAX,300000,"reason=watchdog sleep_us=300000000 ");
    config.power.on_battery_shutdown_after_secs=19;
    expectTimedWake(300000,1000,"reason=shutdown sleep_us=1000000 ");
    config.power.on_battery_shutdown_after_secs=0;

    // Physical user input alone starts a new pairing window.
    config.power.min_wake_secs=4;
    held=true; expect(false);
    ms=19000; expect(false);
    held=false; ms=22999; expect(false);
    ms=23000; expect(true);
    usbPowered=true; expect(false);
    usbPowered=false; expect(true);
    config.power.is_power_saving=false; expect(false);
    config.power.is_power_saving=true;
    for (int role : {0,1,2}) { config.device.role=role; expect(true); }
    config.device.role=OTHER; expect(false);
    config.device.role=0; capable=false; expect(false);
    capable=true;
#ifdef ARCH_ESP32
    wifi=true; expect(false);
    wifi=false; fix=true; expect(true);
    const unsigned beforeFix=sleepCount;
    assert(idle(50) && lastDelay==50);
    assert(idle(INT32_MAX) && lastDelay==30000 && sleepCount==beforeFix);
    fix=false; allowPreflight=false;
    assert(idle(50) && lastDelay==10);
    allowPreflight=true;
    ms=30000;
    assert(idle(20000) && lastSleep==20000); // no periodic USB discovery window
    ms=30400;
    assert(idle(50) && lastSleep==50);
#endif
    // A tap may be over by the time the main loop runs.
    ms=32000; buttonEdge(); expect(false);
    ms=35999; expect(false);
    ms=36000; expect(true);
    ms=UINT32_MAX-3999;
    held=true; expect(false);
    ms=UINT32_MAX; held=false; expect(false);
    ms=0; expect(true);
    // Simulate real sleep intervals and distinguish an IRQ from a timer or a stale semaphore.
    auto &stats = lr2021wake::history;
    stats = {};
    us=5000000;
    char line[384]={};
    assert(idle(20000));
    assert(stats.page(0,us,line,sizeof(line)) && strstr(line,"wakes=0 "));
    us+=4321;
    buttonEdge();
    recordSleep(us,us+12000,false);
    us+=12000;
    assert(stats.page(32,us,line,sizeof(line)) && strstr(line,"reason=battery sleep_us=20000000 awake_us=4321"));
    expect(false);
    us+=4060000; ms+=4060;
    expect(true);
    irq=true;
    recordSleep(us,us+100000,false);
    us+=100000;
    irq=false;
    stats.radioResult(true,false);
    assert(stats.page(32,us,line,sizeof(line)) && strstr(line,"reason=button") && strstr(line,"awake_us=4060000"));
    us+=375;
    powerEdge();
    recordSleep(us,us+300,true);
    us+=300;
    assert(stats.page(32,us,line,sizeof(line)) && strstr(line,"reason=direct") && strstr(line,"awake_us=375"));
    expect(true);
    us+=10;
    recordSleep(us,us+20,false);
    us+=100;
    usbPowered=true;
    recordSleep(us,us+40000,false);
    us+=40000;
    expect(false);
    assert(stats.page(32,us,line,sizeof(line)) && strstr(line,"reason=usb"));
    assert(stats.page(33,us,line,sizeof(line)) && strstr(line,"reason=charger"));
    us+=1000000000;
    expect(false);
    assert(stats.page(0,us,line,sizeof(line)) && strstr(line,"wakes=5 ") && strstr(line,"awake_us=4064806 "));
    usbPowered=false;
    expect(true);
    shutdownAtMsec=1; update();
    assert(!armed && !bleEnabled);
    using lr2021wake::Cause;
    stats={};
    assert(lr2021wake::deadline("GPS")==Cause::GPS && lr2021wake::deadline("NodeInfo")==Cause::NodeInfo);
    assert(lr2021wake::deadline("EnvironmentTelemetry")==Cause::Environment);
    assert(lr2021wake::deadline("DeviceTelemetry")==Cause::Telemetry && lr2021wake::deadline("Position")==Cause::Position);
    assert(lr2021wake::deadline(nullptr)==Cause::Timer);
    assert(!stats.page(32,us,line,sizeof(line)));
    for (uint64_t seq=1; seq<=40; ++seq) {
        uint64_t at=seq*10000000000ULL;
        stats.wake(at-1000,at,Cause::Radio);
        stats.radioResult(true,seq==40);
        stats.finish(at+seq);
    }
    assert(stats.page(0,us,line,sizeof(line)) && strstr(line,"wakes=40 sleep_us=40000 awake_us=820 max_us=40"));
    assert(strstr(line,"recent=32 "));
    assert(stats.page(1,us,line,sizeof(line)) && strstr(line,"reason=direct count=39 awake_us=780 max_us=39"));
    assert(stats.page(2,us,line,sizeof(line)) && strstr(line,"reason=radio_fault count=1"));
    assert(stats.page(32,us,line,sizeof(line)) && strstr(line,"seq=40 at_us=400000000000 reason=radio_fault"));
    assert(stats.page(63,us,line,sizeof(line)) && strstr(line,"seq=9 "));
    assert(!stats.page(64,us,line,sizeof(line)) && !stats.page(0,us,line,4));
    stats.wake(500000000000ULL,501000000000ULL,Cause::Button);
    stats.finish(511000000000ULL);
    assert(stats.page(0,us,line,sizeof(line)) && strstr(line,"awake_us=10000000820 max_us=10000000000"));
}
"""


class PowerIntegration(unittest.TestCase):
    def test_wake_policy(self):
        with tempfile.TemporaryDirectory() as folder:
            path = Path(folder)
            if not (SRC / "mesh/Throttle.h").is_file():
                (path / "mesh").mkdir()
                (path / "mesh/Throttle.h").write_text("""#pragma once
#include <cstdint>
struct Throttle {
    static uint32_t remainingMs(uint32_t start,uint32_t duration);
    static bool isWithinTimespanMs(uint32_t start,uint32_t duration);
    static bool hasElapsed(uint32_t start,uint32_t duration) {return !isWithinTimespanMs(start,duration);}
    static bool deadlinePassedAt(uint32_t now,uint32_t end) {return uint32_t(now-end)<0x80000000u;}
};
""")
            (path / "configuration.h").write_text(CONFIG)
            (path / "power_test.cpp").write_text(SCENARIOS)
            for header in (
                "airtime",
                "modules/StatusLEDModule",
                "Default",
                "NodeDB",
                "PowerMon",
                "UptimeClock",
                "concurrency/OSThread",
                "graphics/Screen",
                "input/ButtonHelper",
                "main",
                "power/PowerHAL",
                "sleep",
                "target_specific",
                "GPS",
                "mesh/wifi/WiFiAPClient",
            ):
                stub = path / (header + ".h")
                stub.parent.mkdir(parents=True, exist_ok=True)
                stub.write_text("#pragma once\n")
            for arch in ("ARCH_NRF52", "ARCH_ESP32"):
                with self.subTest(arch=arch):
                    subprocess.run(
                        [
                            os.environ.get("CXX", "c++"),
                            "-std=c++20",
                            "-O2",
                            "-Wall",
                            "-Werror",
                            "-I.",
                            "-I",
                            str(SRC),
                            "-D" + arch,
                            "power_test.cpp",
                            "-o",
                            "test_power",
                        ],
                        cwd=path,
                        check=True,
                    )
                    subprocess.run(
                        [str(path / "test_power")], cwd=path, check=True, timeout=8
                    )


if __name__ == "__main__":
    unittest.main()
