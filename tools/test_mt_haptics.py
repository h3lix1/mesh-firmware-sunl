# SPDX-License-Identifier: GPL-3.0-only
"""Run X1 notification paths against a mock DRV2605 and shared sensor supply.

Unrelated alerts and startup must never enable the motor. Each real pulse
must release both enables, even after cancellation, a failed I2C probe, or a
stuck GO bit. Compile the same code without the X1 target to guard isolation.
"""

import os
import subprocess
import tempfile
import unittest
from pathlib import Path

ROOT = Path(os.getenv("MESH_FIRMWARE", Path(__file__).resolve().parents[1]))
SRC = ROOT / "src"

STUBS = r"""
#include <cassert>
#include <cstdint>
#include "Throttle.h"
#define HAS_DRV2605 1
#define MESHTASTIC_EXCLUDE_RTTTL 1
#define LOG_INFO(...) ((void)0)
#define LOG_DEBUG(...) ((void)0)
#define EXT_NOTIFICATION_MODULE_OUTPUT_MS 1000
#define PIN_DRV_EN 37
enum { LOW, HIGH, DRV2605_MODE_INTTRIG, DRV2605_REG_FEEDBACK, DRV2605_REG_GO };
uint32_t ms=3000;
uint32_t millis(){return ms;}
bool Throttle::isWithinTimespanMs(uint32_t a,uint32_t b){return ms-a<b;}
bool Throttle::deadlinePassed(uint32_t a){return deadlinePassedAt(ms,a);}
uint32_t Throttle::remainingMs(uint32_t a, uint32_t b){return ms-a<b?b-(ms-a):0;}
bool bus=false,enable=false,probeOK=true,playing=false;
unsigned acquired=0,released=0,starts=0;
namespace x1power {
void acquireHaptic(){assert(!bus && !enable);bus=true;++acquired;}
void releaseHaptic(){assert(bus && !enable);bus=false;++released;}
}
void digitalWrite(unsigned pin,bool on) {assert(pin==PIN_DRV_EN && bus && on!=enable);enable=on;}
void delay(unsigned duration){assert(enable && bus && duration==10);ms+=duration;}
struct {
    bool begin(){assert(enable && bus);return probeOK;}
    void writeRegister8(int r,int value){assert(enable && r==DRV2605_REG_FEEDBACK && value==0xB6);}
    void selectLibrary(int n){assert(enable && n==1);}
    void setMode(int n){assert(enable && n==DRV2605_MODE_INTTRIG);}
    void setWaveform(int slot,int value){assert(value==(slot%2?0:16));}
    void go(){playing=true;++starts;}
    void stop(){playing=false;}
    int readRegister8(int r){assert(enable && bus && r==DRV2605_REG_GO);return playing;}
} drv;
namespace rtttl { bool sound=false; bool isPlaying(){return sound;} void stop(){sound=false;} }
struct {
    struct {
        bool enabled=true, alert_message_vibra=true, alert_bell_vibra=false, active=false, use_pwm=true;
        uint32_t output_vibra=0, output_buzzer=0, output_ms=2000,nag_timeout=15;
    } external_notification;
} moduleConfig;
class ExternalNotificationModule {
public:
    bool isNagging=false,isSilenced=false,buzzerShouldAlert=false;
    uint32_t nagCycleCutoff=0,output=0;
    void setIntervalFromNow(uint32_t){}
    void triggerVibraOutput();
    void setExternalState(uint8_t index,bool on);
    bool getExternal(uint8_t index);
    void stopNow();
    void armNagCycle();
    int32_t runOnce();
"""

TESTS = r"""
int main(){
    ExternalNotificationModule n;
    n.stopNow();
    assert(!bus && !enable && !acquired);
    n.armNagCycle();
    n.runOnce();
#ifdef MESH_TRACKER_X1
    assert(!bus && !acquired && !starts); // Generic nag, even with vibration enabled.
    n.triggerVibraOutput();
    assert(bus && enable && starts==1 && n.runOnce()==50);
    playing=false;
    ms+=50;
    assert(n.runOnce()==1940 && !enable && !bus && released==1);
    ms+=1940; n.runOnce(); // Off phase
    ms+=2000; n.runOnce(); // Next pulse
    assert(enable && bus && starts==2);
    n.setMute(true);
    assert(!enable && !bus && !n.isNagging);
    n.setMute(false);
    probeOK=false;
    n.armNagCycle(); n.triggerVibraOutput(); n.runOnce();
    assert(!bus && !enable && starts==2);
    probeOK=true;
    ms=UINT32_MAX-500;
    n.armNagCycle(); n.triggerVibraOutput();
    ms+=1000; n.runOnce(); // No automatic GO completion across wrap.
    assert(!enable && !bus);
    n.triggerVibraOutput(); n.stopNow(); n.stopNow();
    assert(!enable && !bus);
    n.armNagCycle(); n.triggerVibraOutput();
    moduleConfig.external_notification.enabled=false;
    assert(n.runOnce()==INT32_MAX && !enable && !bus);
    moduleConfig.external_notification.enabled=true;
    n.armNagCycle(); n.triggerVibraOutput();
    rtttl::sound=true;
    ms=n.nagCycleCutoff;
    n.runOnce(); // Vibration must still expire while the ringtone finishes.
    assert(!enable && !bus && acquired==released);
    rtttl::sound=false;
    assert(n.runOnce()==INT32_MAX);
#else
    n.triggerVibraOutput();
    assert(starts>0 && !acquired);
#endif
}
"""


def method(src, signature):
    start = src.index(signature)
    return src[start : src.index("\n}", start) + 2] + "\n"


class HapticPower(unittest.TestCase):
    def test_vibration_power(self):
        src = (SRC / "modules/ExternalNotificationModule.cpp").read_text()
        hdr = (SRC / "modules/ExternalNotificationModule.h").read_text()
        mute = hdr[hdr.index("void setMute(") : hdr.index("bool getMute(")]
        start = src.index("#if defined(MESH_TRACKER_X1)")
        code = STUBS + mute + "};\n" + src[start : src.index("\n#endif", start) + 7]
        code += (
            "\n"
            + src[
                src.index("bool externalCurrentState") : src.index(
                    "int32_t ExternalNotificationModule::runOnce"
                )
            ]
        )
        for name in (
            "runOnce",
            "setExternalState",
            "getExternal",
            "stopNow",
            "triggerVibraOutput",
            "armNagCycle",
        ):
            code += method(
                src,
                "\n"
                + (
                    "int32_t"
                    if name == "runOnce"
                    else "bool" if name == "getExternal" else "void"
                )
                + " ExternalNotificationModule::"
                + name
                + "(",
            )
        with tempfile.TemporaryDirectory() as folder:
            out = Path(folder)
            (out / "power").mkdir()
            (out / "power/X1PeripheralPower.h").touch()
            (out / "check.cpp").write_text(code + TESTS)
            for flags in (["-DMESH_TRACKER_X1", "-DLR2021_SLEEP_OFFLOAD"], []):
                with self.subTest(flags=flags):
                    subprocess.run(
                        [
                            os.getenv("CXX", "c++"),
                            "-std=c++20",
                            "-Wall",
                            "-Werror",
                            *flags,
                            "-I",
                            str(SRC / "mesh"),
                            "check.cpp",
                            "-o",
                            "check",
                        ],
                        cwd=out,
                        check=True,
                    )
                    subprocess.run([str(out / "check")], cwd=out, check=True, timeout=5)


if __name__ == "__main__":
    unittest.main()
