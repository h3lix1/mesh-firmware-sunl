# SPDX-License-Identifier: GPL-3.0-only
"""Exercise GPS::createGps and GPS::setPowerState in src/gps/GPS.cpp.

The X1 must never close an unopened Adafruit UART or drive the receiver
while its rail is off. Check both disabled boot and repeated sleep/wake
cycles so a cached fix cannot leave the UART permanently stopped.
"""

import os
import subprocess
import tempfile
import unittest
from pathlib import Path

ROOT = Path(os.getenv("MESH_FIRMWARE", Path(__file__).resolve().parents[1]))

STUBS = r"""
#include <cassert>
#include <cstdint>
#include <memory>
#include <string>
#define ARCH_NRF52 1
#define HAS_AIROHA_SLEEP 1
#define HAS_AIROHA_SOFT_RTC 1
#define TINYGPS_OPTION_NO_CUSTOM_FIELDS 1
#define LOG_INFO(...) ((void)0)
#define LOG_DEBUG(...) ((void)0)
#define LOG_DEBUG_GPS(...) ((void)0)
#define IS_ONE_OF(x,a,b) ((x)==(a)||(x)==(b))
#define GPS_RX_PIN 14
#define GPS_TX_PIN 13
#define PIN_GPS_EN 43
constexpr int NUM_DIGITAL_PINS=48, GPS_EN_ACTIVE=1, HIGH=1, INPUT=0, OUTPUT=1;
constexpr int GPS_BAUDRATE=115200, GPS_THREAD_INTERVAL=200;
constexpr int HW_VENDOR=128, meshtastic_HardwareModel_RAK4631=1, meshtastic_HardwareModel_WISMESH_TAP=2;
constexpr int GNSS_MODEL_AG3335=1, GNSS_MODEL_AG3352=2, meshtastic_PowerMon_State_GPS_Active=1;
bool rotaryEncoderInterruptImpl1=false, upDownInterruptImpl1=false;
struct {struct {int rx_gpio=0, tx_gpio=0, gps_en_gpio=0; bool disabled=true;} position;} config;
enum GPSPowerState {GPS_ACTIVE, GPS_IDLE, GPS_SOFTSLEEP, GPS_HARDSLEEP, GPS_OFF};
std::string events;
bool powered=false;
int g_ADigitalPinMap[48]={};
void nrf_gpio_cfg_default(int pin){
    assert(pin==14 || pin==13);
    events+=pin==14?'r':'t';
}
void digitalWrite(int pin,int level){assert(powered && pin==13 && level==HIGH);}
void pinMode(int pin,int mode){assert(powered && ((pin==13 && mode==OUTPUT)||(pin==14 && mode==INPUT)));}
void delay(int t){assert(t==10 && powered); events+='D';}
struct Port {
    bool open=false;
    int speed=0;
    operator bool()const{return open;}
    void setPins(int rx,int tx){assert(powered && !open && rx==14 && tx==13);}
    void begin(int baud){assert(powered && !open); open=true; speed=baud; events+='B';}
    void flush(){assert(powered && open); events+='F';}
    void end(){assert(powered && open); open=false; events+='E';}
} port;
void airohaPulseRtcInt(){assert(powered && port.open); events+='W';}
struct GpioVirtPin { void set(bool on){powered=on; events+=on?'+':'-';} };
struct GpioPin {};
struct GpioHwPin:GpioPin {GpioHwPin(int pin){assert(pin==43);}};
struct GpioUnaryTransformer {GpioUnaryTransformer(GpioVirtPin*,GpioPin*){}};
using GpioNotTransformer=GpioUnaryTransformer;
struct {void setState(int){} void clearState(int){}} monitor, *powerMon=&monitor;
struct {void reset(){} void informSearching(){}} scheduling;
struct GPS {
    static inline Port *_serial_gps=&port;
    bool enabled=true, gotTime=false;
    int rx_gpio=0, tx_gpio=0, currentStep=0, detectedBaud=GPS_BAUDRATE, gnssModel=0;
    GPSPowerState powerState=GPS_OFF;
    GpioVirtPin *enablePin=nullptr;
    struct {void reset(){}} nmeaTime;
    bool isPowerSaving(){return config.position.disabled;}
    void setPowerPMU(bool){} void writePinRFEN(bool){} void writePinStandby(bool){}
    void setPowerUBLOX(bool,int=0){} void setInterval(int){} void clearBuffer(){}
    void airohaEnterSleep(){assert(port.open && powered); events+='A';}
    static std::unique_ptr<GPS> createGps();
    void setPowerState(GPSPowerState,uint32_t=0);
    void writePinEN(bool);
    void up();
    void enable();
    int32_t disable();
};
"""
TESTS = r"""
int main(){
    g_ADigitalPinMap[13]=13;
    g_ADigitalPinMap[14]=14;
    auto g=GPS::createGps();
#ifdef MESH_TRACKER_X1
    assert(g && !g->enabled && !powered && !port.open && events=="rt-");
    g->disable();
    g->enable(); // A fixed-position change must respect the disabled setting.
    assert(!port.open && !powered);
    config.position.disabled=false;
    events.clear();
    g->enable();
    assert(g->enabled && events=="+DB" && port.speed==115200);
    g->currentStep=3;
    g->disable();
    assert(g->currentStep==0 && !port.open && !powered);
    events.clear();
    g=GPS::createGps();
    assert(events=="+DB" && g->enabled);
    g->gnssModel=GNSS_MODEL_AG3335;
    g->detectedBaud=9600;
    for(int i=0;i<2;i++){
        events.clear();
        g->setPowerState(GPS_HARDSLEEP,600000);
        assert(events=="AFErt-" && !port.open && !powered);
        events.clear();
        g->up();
        assert(events=="+DBW" && port.speed==9600);
    }
    g->setPowerState(GPS_IDLE);
    assert(port.open && powered);
    g->disable();
    g->disable();
    assert(!port.open && !powered);
    config.position.rx_gpio=99;
    assert(!GPS::createGps());
#else
    assert(g && g->enabled && powered && port.open && events=="+B");
    g->disable();
    assert(!powered && port.open);
#endif
}
"""


class GpsUart(unittest.TestCase):
    def test_x1_and_standard_nrf(self):
        source = (ROOT / "src/gps/GPS.cpp").read_text()
        actual = ""
        for name in (
            "createGps",
            "writePinEN",
            "setPowerState",
            "up",
            "enable",
            "disable",
        ):
            i = source.index(f"GPS::{name}(")
            actual += (
                source[source.rindex("\n", 0, i) : source.index("\n}", i) + 2] + "\n"
            )
        with tempfile.TemporaryDirectory() as folder:
            p = Path(folder)
            (p / "gps.cpp").write_text(STUBS + actual + TESTS)
            for flags in (["-DMESH_TRACKER_X1"], []):
                with self.subTest(flags=flags):
                    subprocess.run(
                        [
                            os.environ.get("CXX", "c++"),
                            "-std=c++20",
                            "-Wall",
                            "-Werror",
                            "-Wno-unused-const-variable",
                            *flags,
                            "gps.cpp",
                            "-o",
                            "gps",
                        ],
                        cwd=p,
                        check=True,
                    )
                    subprocess.run([str(p / "gps")], cwd=p, check=True, timeout=5)


if __name__ == "__main__":
    unittest.main()
