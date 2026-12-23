# SPDX-License-Identifier: GPL-3.0-only
"""Exercise SPA06Sensor.cpp after power cycling, including failed conversions.

Each X1 reading needs fresh temperature compensation, a complete pair of
signed samples and balanced power use. A failed transfer must unwind without
reporting stale data, while other boards keep using their continuous sensor.
"""

import os
import shutil
import subprocess
import tempfile
import unittest
from pathlib import Path

ROOT = Path(os.getenv("MESH_FIRMWARE", Path(__file__).resolve().parents[1]))

STUBS = r"""
#pragma once
#include <cassert>
#include <cmath>
#include <cstdint>
#include <string>
#define LOG_INFO(...) ((void)0)
#define LOG_DEBUG(...) ((void)0)
constexpr int meshtastic_TelemetrySensorType_SPA06=1;
constexpr int SPA06_003_MEAS_IDLE=0, SPA06_003_MEAS_PRESSURE=1, SPA06_003_MEAS_TEMPERATURE=2,
    SPA06_003_MEAS_CONTINUOUS_BOTH=7, SPA06_003_REG_MEAS_CFG=8, SPA06_003_REG_PSR_B2=0,
    SPA06_003_OVERSAMPLE_8=3, SPA06_003_RATE_1=0;
struct ScanI2C { struct FoundDevice { struct { int address=0x77,port=1; } address; }; };
struct sensors_event_t { float temperature,pressure; };
struct meshtastic_Telemetry {
    struct { struct { bool has_temperature=false,has_barometric_pressure=false;
                      float temperature=0,barometric_pressure=0; } environment_metrics; } variant;
};
enum Fault { OK, NACK, SHORT, CONFIG, STARTUP, TEMP, PRESS };
Fault fault;
int mode, waits;
std::string trace;
bool on;
namespace x1power {
struct SensorUse {
    SensorUse(){ assert(!on); on=true; mode=0; trace+='+'; }
    ~SensorUse(){ assert(on); on=false; trace+='-'; }
};
}
void delay(unsigned ms){ assert(ms==2 && ++waits<=32); }
struct TwoWire {
    int reg=0, pos=0;
    void beginTransmission(int addr){ assert(on && addr==0x77); }
    void write(int value){reg=value;}
    int endTransmission(bool=true){return fault==NACK;}
    int requestFrom(int addr,int size){
        assert(addr==0x77);
        if(reg==SPA06_003_REG_MEAS_CFG){ assert(size==1); return 1; }
        assert(reg==SPA06_003_REG_PSR_B2 && size==6 && mode==1);
        trace+='B'; pos=0;
        return fault==SHORT ? 5 : 6;
    }
    int read(){
        if(reg==SPA06_003_REG_MEAS_CFG) {
            if(mode==0) return fault==STARTUP ? 0x40 : 0xc0;
            if(mode==2) return fault==TEMP ? 0x10 : 0x20;
            assert(mode==1);return fault==PRESS ? 0x20 : 0x10;
        }
        const uint8_t bytes[]={0x81,0x23,0x45,0xfe,0xdc,0xba};
        assert(pos<6); return bytes[pos++];
    }
};
struct TelemetrySensor {
    bool status=false;
    int _address=0,_port=0;
    TwoWire *_bus=nullptr;
    TelemetrySensor(int,const char *){}
    virtual bool getMetrics(meshtastic_Telemetry*)=0;
    virtual bool initDevice(TwoWire*,ScanI2C::FoundDevice*)=0;
    void initI2CSensor(){}
};
struct Adafruit_Sensor {
    bool getEvent(sensors_event_t *e){ trace+='E'; e->temperature=23; e->pressure=998; return true; }
} component;
struct Adafruit_SPA06_003 {
    bool begin(int,TwoWire*){return true;}
    bool setMeasurementMode(int m){mode=m;trace+="IPT....C"[m];return true;}
    bool setTemperatureOversampling(int n){assert(n==3);trace+='t';return fault!=CONFIG;}
    bool setPressureOversampling(int n){assert(n==3);trace+='p';return true;}
    void setTemperatureMeasureRate(int){}
    void setPressureMeasureRate(int){}
    Adafruit_Sensor *getTemperatureSensor(){return &component;}
    Adafruit_Sensor *getPressureSensor(){return &component;}
    float calculateTemperature(uint32_t raw){assert(on && raw==0xfffedcba);return 23;}
    float calculatePressure(uint32_t raw,uint32_t t){assert(on && raw==0xff812345 && t==0xfffedcba);return 998;}
};
"""

TESTS = r"""
#include "Sensor/SPA06Sensor.cpp"
int main(){
    SPA06Sensor sensor;
    TwoWire wire;
    ScanI2C::FoundDevice dev;
    assert(sensor.initDevice(&wire,&dev));
#ifdef MESH_TRACKER_X1
    assert(trace=="I");
    for(Fault f:{NACK,SHORT,CONFIG,STARTUP,TEMP,PRESS}){
        trace.clear(); waits=0; fault=f;
        meshtastic_Telemetry m{};
        assert(!sensor.getMetrics(&m) && !on && trace.front()=='+' && trace.back()=='-');
        assert(!m.variant.environment_metrics.has_temperature && !m.variant.environment_metrics.has_barometric_pressure);
        if(f>=STARTUP) assert(waits==32);
    }
#else
    assert(mode==SPA06_003_MEAS_CONTINUOUS_BOTH);
#endif
    fault=OK;
    for(int i=0;i<2;++i){
        trace.clear(); waits=0;
        meshtastic_Telemetry m{};
        assert(sensor.getMetrics(&m));
        auto &e=m.variant.environment_metrics;
        assert(e.has_temperature && e.has_barometric_pressure && e.temperature==23 && e.barometric_pressure==998);
#ifdef MESH_TRACKER_X1
        assert(!on && trace=="+tpTPB-");
#else
        assert(trace=="EE");
#endif
    }
}
"""


class Spa06Power(unittest.TestCase):
    def test_conversions_and_cleanup(self):
        with tempfile.TemporaryDirectory() as folder:
            out = Path(folder)
            for filename in (
                "Wire.h",
                "Adafruit_SPA06_003.h",
                "power/X1PeripheralPower.h",
                "Sensor/TelemetrySensor.h",
                "mesh/generated/meshtastic/telemetry.pb.h",
            ):
                dest = out / filename
                dest.parent.mkdir(parents=True, exist_ok=True)
                dest.touch()
            for ext in ("cpp", "h"):
                shutil.copy(
                    ROOT / "src/modules/Telemetry/Sensor" / f"SPA06Sensor.{ext}",
                    out / "Sensor",
                )
            (out / "configuration.h").write_text(STUBS)
            (out / "check.cpp").write_text(TESTS)
            for flags in (["-DMESH_TRACKER_X1", "-DLR2021_SLEEP_OFFLOAD"], []):
                with self.subTest(flags=flags):
                    subprocess.run(
                        [
                            os.getenv("CXX", "c++"),
                            "-std=c++20",
                            "-Wall",
                            "-Werror",
                            "-I.",
                            *flags,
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
