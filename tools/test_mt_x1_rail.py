# SPDX-License-Identifier: GPL-3.0-only
"""Exercise finishScan, SensorUse and the haptic lease in X1PeripheralPower.cpp.

The X1 must remove I2C pull-ups before cutting sensor power, keep the bus
alive for overlapping users, and preserve clients that can access it later.
A disabled TWIM would otherwise block an unguarded Wire transaction.
"""

import os
import subprocess
import tempfile
import unittest
from pathlib import Path

ROOT = Path(os.getenv("MESH_FIRMWARE", Path(__file__).resolve().parents[1]))

HARNESS = r"""
#include <cassert>
#include <cstdio>
#include <cstring>
#include <string>
#include "variant.h"
constexpr int LOW=0, HIGH=1;
struct { struct { unsigned device_battery_ina_address=0; } power; } config;
struct { struct { bool air_quality_enabled=false; } telemetry; } moduleConfig;
class ScanI2C {
public:
    enum DeviceType { SPA06=1, DRV2605=2, BMM350=4 };
    unsigned devices, count;
    bool exists(DeviceType type) const { return devices & type; }
    size_t countDevices() const { return count; }
};

struct Peripheral { unsigned ENABLE; } uart{0}, twim{6};
#define NRF_UARTE0 (&uart)
#define NRF_TWIM0 (&twim)
bool pin[48]={};
std::string events;
unsigned nrf_gpio_pin_out_read(unsigned p){return pin[p];}
void digitalWrite(unsigned p,bool value){
    assert(p==PIN_3V3_EN || p==PIN_DRV_EN);
    if(p==PIN_3V3_EN){
        assert(value!=pin[p] && !twim.ENABLE && !pin[PIN_DRV_EN]);
        events+=value?'H':'L';
    }
    pin[p]=value;
}
void delay(unsigned ms){assert(ms==12 && pin[PIN_3V3_EN] && !twim.ENABLE);events+='D';}
struct {
    void begin(){assert(pin[PIN_3V3_EN] && !twim.ENABLE);twim.ENABLE=6;events+='B';}
    void end(){assert(pin[PIN_3V3_EN] && twim.ENABLE);twim.ENABLE=0;events+='E';}
} Wire;
void nrf_gpio_cfg_default(unsigned p){
    assert(!twim.ENABLE && pin[PIN_3V3_EN] && (p==PIN_WIRE_SDA || p==PIN_WIRE_SCL));
    events+=p==PIN_WIRE_SDA?'a':'c';
}
#include "power/X1PeripheralPower.cpp"

int main(int argc,char **argv){
    assert(argc==3);
    using namespace x1power;
    const std::string scenario=argv[1];
    const bool keep=std::string(argv[2])=="keep";
    pin[PIN_3V3_EN]=pin[GPS_VRTC_EN]=true;
    ScanI2C scan{0,0};
    if(scenario=="spa") scan={ScanI2C::SPA06,1};
    if(scenario=="shared") scan={ScanI2C::SPA06|ScanI2C::DRV2605,2};
    if(scenario=="other") scan={ScanI2C::SPA06,2};
    if(scenario=="mag") scan={ScanI2C::BMM350,1};
    if(scenario=="ina") config.power.device_battery_ina_address=0x40;
    if(scenario=="aq") moduleConfig.telemetry.air_quality_enabled=true;

    {SensorUse duringScan;}
    assert(events.empty());
    finishScan(scan);
    assert(events==(keep?"":"EacL"));
    char status[160]="X1";
    appendStatus(status,sizeof(status));
    assert(!strcmp(status,keep ? "X1 gps_uart=0 gps_en=0 gps_vrtc=1 drv_en=0 sensors=1 twim=1 continuous=1"
                               : "X1 gps_uart=0 gps_en=0 gps_vrtc=1 drv_en=0 sensors=0 twim=0 continuous=0"));

    events.clear();
    {
        SensorUse one;
        {SensorUse nested;}
        assert(pin[PIN_3V3_EN] && twim.ENABLE);
        acquireHaptic();
    }
    assert(events==(keep?"":"HDB"));
    releaseHaptic();
    assert(events==(keep?"":"HDBEacL"));
    events.clear();
    acquireHaptic();
    {
        SensorUse one;
        releaseHaptic();
        assert(pin[PIN_3V3_EN] && twim.ENABLE);
    }
    assert(events==(keep?"":"HDBEacL"));

    acquireHaptic();
    uart.ENABLE=8;
    pin[PIN_DRV_EN]=pin[PIN_GPS_EN]=true;
    pin[GPS_VRTC_EN]=false;
    char active[160]="";
    appendStatus(active,sizeof(active));
    assert(strstr(active," gps_uart=1 gps_en=1 gps_vrtc=0 drv_en=1 sensors=1 twim=1 "));
    char shortBuffer[8]="ok";
    shortBuffer[7]='!';
    appendStatus(shortBuffer,7);
    assert(shortBuffer[6]=='\0' && shortBuffer[7]=='!');
    shutdown();
    assert(!pin[PIN_DRV_EN] && !pin[PIN_3V3_EN] && !twim.ENABLE);
}
"""


class X1Rail(unittest.TestCase):
    def test_scan_and_shared_bus(self):
        with tempfile.TemporaryDirectory() as d:
            temp = Path(d)
            (temp / "detect").mkdir()
            for name in (
                "configuration",
                "WVariant",
                "NodeDB",
                "detect/ScanI2C",
                "Wire",
                "nrf_gpio",
                "DFRobot_BMM350",
            ):
                (temp / f"{name}.h").touch()
            (temp / "rail.cpp").write_text(HARNESS)
            for flags, cases in (
                (
                    [],
                    {
                        "empty": False,
                        "spa": False,
                        "shared": False,
                        "other": True,
                        "mag": True,
                        "ina": True,
                        "aq": True,
                    },
                ),
                (
                    [
                        "-DMESHTASTIC_EXCLUDE_MAGNETOMETER=1",
                        "-DMESHTASTIC_EXCLUDE_AIR_QUALITY_SENSOR=1",
                    ],
                    {"mag": False, "aq": False},
                ),
                (["-DAIR_QUALITY_TELEMETRY_MODULE_ENABLE=1"], {"empty": True}),
            ):
                subprocess.run(
                    [
                        os.getenv("CXX", "c++"),
                        "-std=c++20",
                        "-Wall",
                        "-Werror",
                        "-DMESH_TRACKER_X1",
                        "-DLR2021_SLEEP_OFFLOAD",
                        *flags,
                        "-I.",
                        "-I",
                        str(ROOT / "variants/nrf52840/seeed_mesh_tracker_X1"),
                        "-I",
                        str(ROOT / "src"),
                        "rail.cpp",
                        "-o",
                        "test_rail",
                    ],
                    cwd=temp,
                    check=True,
                )
                for name, keep in cases.items():
                    with self.subTest(flags=flags, scenario=name):
                        subprocess.run(
                            ["./test_rail", name, "keep" if keep else "cycle"],
                            cwd=temp,
                            check=True,
                            timeout=5,
                        )


if __name__ == "__main__":
    unittest.main()
