# SPDX-License-Identifier: GPL-3.0-only
"""Exercise the parked Meshtastic GPS, position, and telemetry timers.

MESH_FIRMWARE defaults to the repository root.
The production methods are compiled here with a fake clock and local observations.
"""

import os
import subprocess
import tempfile
import unittest
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
SRC = Path(os.getenv("MESH_FIRMWARE", ROOT)) / "src"

MODULES = {
    "HopScalingModule": "modules/HopScalingModule",
    "TrafficManagementModule": "modules/TrafficManagementModule",
    "StatusMessageModule": "modules/StatusMessageModule",
    "MeshBeaconBroadcastModule": "modules/MeshBeaconModule",
    "GPS": "gps/GPS",
    "PositionModule": "modules/PositionModule",
    "DeviceTelemetryModule": "modules/Telemetry/DeviceTelemetry",
    "EnvironmentTelemetryModule": "modules/Telemetry/EnvironmentTelemetry",
}

STUBS = r"""
#include <algorithm>
#include <cassert>
#include <cstdint>
using std::min;
static uint32_t ms;
namespace lr2021power { bool parked=true; bool quiet(){return parked;} }
namespace Time {
uint32_t getMillis(){return ms;}
uint32_t stampMillis(){return ms?ms:1;}
uint32_t skipZero(uint32_t x){return x?x:1;}
}
#include "Throttle.h"
struct OSThread {
    bool enabled=true, sleepOnNextExecution=false, canSleep=false;
    uint32_t last_run=0;
    long poll=0;
    virtual long tillRun(unsigned long){return enabled ? poll : INT32_MAX;}
};
struct {
    struct {bool fixed_position=false, position_broadcast_smart_enabled=true;
            uint32_t position_broadcast_secs=600;} position;
} config;
struct {
    bool has_statusmessage=false;
    struct {char node_status[2]={};} statusmessage;
    struct {unsigned flags=0;} mesh_beacon;
    struct {bool device_telemetry_enabled=true; uint32_t device_update_interval=300;} telemetry;
} moduleConfig;
static constexpr unsigned numOnlineNodes=1, default_broadcast_interval_secs=900,
    default_telemetry_broadcast_interval_secs=1800, default_position_stationary_broadcast_secs=43200,
    TX_HISTORY_KEY_DEVICE_TELEMETRY=0x8001, meshtastic_PortNum_POSITION_APP=3;
enum class TrafficType {POSITION, TELEMETRY};
namespace Default {
uint32_t getConfiguredOrDefaultMsScaled(uint32_t secs,uint32_t def,unsigned,TrafficType){return (secs?secs:def)*1000;}
}
struct History {
    uint32_t sent=0;
    uint32_t getLastSentToMeshMillis(unsigned){return sent;}
    void setLastSentToMesh(unsigned){}
} history,*transmitHistory=&history;
enum {GPS_ACTIVE,GPS_SOFTSLEEP,GPS_HARDSLEEP,GPS_OFF};
struct GPS : OSThread {
    bool GPSInitFinished=true;
    int powerState=GPS_ACTIVE;
    struct {uint32_t wait=0; uint32_t msUntilNextSearch(){return wait;}} scheduling;
    long tillRun(unsigned long) override;
};
struct meshtastic_NodeInfoLite {unsigned num=123;};
struct meshtastic_PositionLite {int32_t latitude_i=100,longitude_i=200;};
struct NodeDB {
    bool valid=true;
    meshtastic_PositionLite pos;
    meshtastic_NodeInfoLite self;
    const meshtastic_NodeInfoLite *getMeshNode(unsigned) {return &self;}
    unsigned getNodeNum(){return self.num;}
    bool hasValidPosition(const meshtastic_NodeInfoLite *) {return valid;}
    bool copyNodePosition(unsigned,meshtastic_PositionLite &p){p=pos;return valid;}
} db,*nodeDB=&db;
struct Service {const meshtastic_NodeInfoLite *refreshLocalMeshNode(){return &db.self;}} svc,*service=&svc;
struct PositionModule : OSThread {
    bool share=true;
    uint32_t lastGpsSend=0, minimumTimeThreshold=30000, sends=0;
    int32_t lastGpsLatitude=0, lastGpsLongitude=0;
    bool positionSharingEnabled(bool){return share;}
    bool positionUnchangedSinceLastSend(meshtastic_PositionLite p,bool){
        return lastGpsLatitude==p.latitude_i && lastGpsLongitude==p.longitude_i;
    }
    struct Smart {bool hasTraveledOverThreshold;};
    Smart getDistanceTraveledSinceLastSend(meshtastic_PositionLite p){
        return {lastGpsLatitude!=p.latitude_i};
    }
    bool sendOurPosition(){++sends;return true;}
    void handleNewPosition();
    void trySmartBroadcast(const meshtastic_PositionLite &,uint32_t);
    static uint32_t effectiveBroadcastIntervalMs(uint32_t,bool,uint32_t);
    long tillRun(unsigned long) override;
};
constexpr unsigned MESH_BEACON_FLAG_BROADCAST_ENABLED=1;
struct HopScalingModule : OSThread {long tillRun(unsigned long) override;};
struct TrafficManagementModule : OSThread {long tillRun(unsigned long) override;};
struct StatusMessageModule : OSThread {long tillRun(unsigned long) override;};
struct MeshBeaconBroadcastModule : OSThread {long tillRun(unsigned long) override;};
struct DeviceTelemetryModule : OSThread {long tillRun(unsigned long) override;};
struct EnvironmentTelemetryModule : OSThread {
    bool immediateSendRequested=false;
    uint32_t nextSensorDelay=0,reportWait=0;
    uint32_t msUntilNextSend(){return reportWait;}
    long tillRun(unsigned long) override;
};
#define LOG_DEBUG(...) ((void)0)
#define LOG_DEBUG_GPS(...) ((void)0)
"""

TESTS = r"""
int main(){
    HopScalingModule hops;
    TrafficManagementModule traffic;
    StatusMessageModule status;
    MeshBeaconBroadcastModule beacon;
    OSThread *background[] = {&hops,&traffic,&status,&beacon};
    for (auto *thread : background) {
        thread->poll=500;
        assert(thread->tillRun(ms)==500 && thread->canSleep);
    }
    moduleConfig.has_statusmessage=true;
    moduleConfig.statusmessage.node_status[0]='X';
    moduleConfig.mesh_beacon.flags=MESH_BEACON_FLAG_BROADCAST_ENABLED;
    assert(status.tillRun(ms)==500 && !status.canSleep);
    assert(beacon.tillRun(ms)==500 && !beacon.canSleep);
    lr2021power::parked=false;
    for (auto *thread : background)
        assert(thread->tillRun(ms)==500 && !thread->canSleep);
    lr2021power::parked=true;
    GPS gps;
    gps.poll=205;
    gps.scheduling.wait=90000;
    assert(gps.tillRun(ms)==205);
    gps.poll=5000;
    for (auto state:{GPS_SOFTSLEEP,GPS_HARDSLEEP}) {
        gps.powerState=state;
        assert(gps.tillRun(ms)==90000);
        gps.scheduling.wait=0;
        assert(gps.tillRun(ms)==0);
        gps.scheduling.wait=90000;
        config.position.fixed_position=true;
        assert(gps.tillRun(ms)==INT32_MAX);
        config.position.fixed_position=false;
    }
    gps.enabled=false;
    assert(gps.tillRun(ms)==INT32_MAX);
    gps.enabled=true;
    PositionModule position;
    db.valid=false;
    position.handleNewPosition();
    assert(!position.sends && position.tillRun(ms)==INT32_MAX);
    db.valid=true;
    position.share=false;
    assert(position.tillRun(ms)==INT32_MAX);
    position.share=true;
    ms=50000;
    position.poll=-100;
    assert(position.tillRun(ms)<=0);
    position.handleNewPosition();
    assert(position.sends==1 && position.tillRun(ms)==43200000);
    ms+=12000;
    db.pos.latitude_i+=100;
    position.handleNewPosition();
    assert(position.sends==1 && position.tillRun(ms)==18000);
    ms+=18000;
    assert(position.tillRun(ms)<=0);
    position.handleNewPosition();
    assert(position.sends==2);
    ms+=35000;
    db.pos.latitude_i+=100;
    position.handleNewPosition();
    assert(position.sends==3 && position.tillRun(ms)==43200000);
    config.position.position_broadcast_smart_enabled=false;
    db.pos.latitude_i+=100;
    assert(position.tillRun(ms)==600000);
    config.position.position_broadcast_secs=180;
    assert(position.tillRun(ms)==180000);
    DeviceTelemetryModule device;
    device.poll=60000;
    assert(device.tillRun(ms)==60000);
    history.sent=ms;
    assert(device.tillRun(ms)==300000);
    moduleConfig.telemetry.device_telemetry_enabled=false;
    assert(device.tillRun(ms)==INT32_MAX);
    moduleConfig.telemetry.device_telemetry_enabled=true;
    moduleConfig.telemetry.device_update_interval=3600;
    assert(device.tillRun(ms)==3600000);
    history.sent=UINT32_MAX-499;
    ms=500;
    assert(device.tillRun(ms)==3599000);
    device.poll=-100;
    ms+=3599000;
    assert(device.tillRun(ms)<=0);
    EnvironmentTelemetryModule env;
    env.poll=200;
    env.reportWait=600000;
    assert(env.tillRun(ms)==200); // setup
    env.nextSensorDelay=INT32_MAX;
    assert(env.tillRun(ms)==600000);
    env.last_run=ms;
    env.nextSensorDelay=400;
    assert(env.tillRun(ms)==400);
    env.immediateSendRequested=true;
    assert(env.tillRun(ms)==200);
    lr2021power::parked=false;
    env.immediateSendRequested=false;
    assert(gps.tillRun(ms)==5000 && device.tillRun(ms)==-100 && position.tillRun(ms)==-100 && env.tillRun(ms)==200);
}
"""


def method(path, signature):
    code = (SRC / (path + ".cpp")).read_text()
    start = code.index(signature)
    end = code.index("\n}", start)
    return code[start : end + 2] + "\n"


class ReportDeadlines(unittest.TestCase):
    def test_parked_reports(self):
        actual = method("mesh/Throttle", "uint32_t Throttle::remainingMs(")
        actual += method("mesh/Throttle", "bool Throttle::isWithinTimespanMs(")
        for cls, path in MODULES.items():
            self.assertIn(
                "long tillRun(unsigned long time) override",
                (SRC / (path + ".h")).read_text(),
            )
            actual += method(path, f"long {cls}::tillRun(")
        for signature in (
            "uint32_t PositionModule::effectiveBroadcastIntervalMs(",
            "void PositionModule::trySmartBroadcast(",
            "void PositionModule::handleNewPosition(",
        ):
            actual += method(MODULES["PositionModule"], signature)
        with tempfile.TemporaryDirectory() as d:
            path = Path(d)
            (path / "deadlines.cpp").write_text(STUBS + actual + TESTS)
            subprocess.run(
                [
                    os.environ.get("CXX", "c++"),
                    "-std=c++20",
                    "-O2",
                    "-Wall",
                    "-Werror",
                    "-Wno-unused-variable",
                    "-I",
                    str(SRC / "mesh"),
                    "deadlines.cpp",
                    "-o",
                    "deadlines",
                ],
                cwd=path,
                check=True,
            )
            subprocess.run([str(path / "deadlines")], cwd=path, check=True, timeout=5)


if __name__ == "__main__":
    unittest.main()
