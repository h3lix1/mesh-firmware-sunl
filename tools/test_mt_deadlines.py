# SPDX-License-Identifier: GPL-3.0-only
"""Exercise the parked Meshtastic GPS, position, and telemetry timers.

MESH_FIRMWARE defaults to the repository root.
The production methods are compiled here with a fake clock and local observations.
A due broadcast must recover radio airtime before it checks congestion. A
phone refresh, a sensor conversion, or a deadline query must not stop offload.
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
#include <vector>
#define LR2021_SLEEP_OFFLOAD 1
#define MESHTASTIC_EXCLUDE_ENVIRONMENTAL_SENSOR_EXTERNAL 1
#define ENVIRONMENTAL_TELEMETRY_MODULE_ENABLE 0
#define LOG_INFO(...) ((void)0)
#define IS_ONE_OF(v,a,b) ((v)==(a)||(v)==(b))
enum {meshtastic_Config_DeviceConfig_Role_CLIENT, meshtastic_Config_DeviceConfig_Role_CLIENT_HIDDEN,
      meshtastic_Config_DeviceConfig_Role_TRACKER, meshtastic_Config_DeviceConfig_Role_TAK_TRACKER,
      meshtastic_Config_DeviceConfig_Role_LOST_AND_FOUND, meshtastic_Config_DeviceConfig_Role_SENSOR};
static uint32_t rebootAtMsec,shutdownAtMsec;
static bool radioArmed;
static unsigned handoffs;
namespace lr2021offload {
bool active(){return radioArmed;}
void setRequested(bool on){assert(radioArmed && !on); ++handoffs; radioArmed=false;}
}
struct Gates {
    bool allow=true, expectFresh=false;
    unsigned checks=0;
    bool check(){if(expectFresh) assert(!radioArmed); ++checks; return allow;}
    bool isTxAllowedChannelUtil(bool){return check();}
    bool isTxAllowedAirUtil(){return check();}
} gates,*airTime=&gates;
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
    bool enabled=true, sleepOnNextExecution=false, canSleep=false, deferBusyRetry=false;
    void setIntervalFromNow(uint32_t delay){poll=delay;}
    uint32_t last_run=0;
    long poll=0;
    int32_t disable(){enabled=false;return INT32_MAX;}
    virtual long tillRun(unsigned long){return enabled ? poll : INT32_MAX;}
};
struct {
    struct {int role=0; uint32_t node_info_broadcast_secs=10800;} device;
    struct {bool tx_enabled=true, transparent_mode=false;} lora;
    struct {bool fixed_position=false, position_broadcast_smart_enabled=true;
            uint32_t position_broadcast_secs=600;} position;
} config;
struct {
    bool has_statusmessage=false;
    struct {char node_status[2]={};} statusmessage;
    struct {unsigned flags=0;} mesh_beacon;
    struct {bool device_telemetry_enabled=true; uint32_t device_update_interval=300;
            bool environment_measurement_enabled=true,environment_screen_enabled=false;
            uint32_t environment_update_interval=600;} telemetry;
} moduleConfig;
static constexpr unsigned numOnlineNodes=1, default_broadcast_interval_secs=900,
    default_telemetry_broadcast_interval_secs=1800, default_position_stationary_broadcast_secs=43200,
    TX_HISTORY_KEY_DEVICE_TELEMETRY=0x8001, meshtastic_PortNum_POSITION_APP=3,
    TX_HISTORY_KEY_ENVIRONMENT_TELEMETRY=0x8002, default_node_info_broadcast_secs=10800,
    NODENUM_BROADCAST=~0U,meshtastic_PortNum_NODEINFO_APP=4, RUNONCE_INTERVAL=5000,
    PREFLIGHT_SLEEP_RETRY_MS=100,FIVE_SECONDS_MS=5000,DEFAULT_SENSOR_MINIMUM_WAIT_TIME_BETWEEN_READS=1000,
    IMMEDIATE_SEND_MAX_STALENESS_MS=60000;
struct {bool is_licensed=false;} owner;
struct NodeStatus {unsigned getNumOnline(){return numOnlineNodes;}} ns,*nodeStatus=&ns;
bool shouldDeferDeepSleep(){return false;}
void doDeepSleep(uint32_t,bool,bool){assert(false);}
enum class TrafficType {POSITION, TELEMETRY};
namespace Default {
uint32_t getConfiguredOrDefaultMs(uint32_t secs,uint32_t def=0){return (secs?secs:def)*1000;}
uint32_t getConfiguredOrDefaultMsScaled(uint32_t secs,uint32_t def,unsigned,TrafficType=TrafficType::POSITION){return (secs?secs:def)*1000;}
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
    bool valid=true,fresh=true;
    bool hasLocalPositionSinceBoot(){return fresh;}
    meshtastic_PositionLite pos;
    meshtastic_NodeInfoLite self;
    const meshtastic_NodeInfoLite *getMeshNode(unsigned) {return &self;}
    unsigned getNodeNum(){return self.num;}
    bool hasValidPosition(const meshtastic_NodeInfoLite *) {return valid;}
    bool copyNodePosition(unsigned,meshtastic_PositionLite &p){p=pos;return valid;}
} db,*nodeDB=&db;
struct Service {
    const meshtastic_NodeInfoLite *refreshLocalMeshNode(){return &db.self;}
    bool hasToPhoneRoomForTelemetry(){return false;}
    bool isToPhoneQueueEmpty(){return false;}
} svc,*service=&svc;
struct PositionModule : OSThread {
    bool share=true,hasSentPositionToPhone=false,sleepHeldOff=false;
    uint32_t lastPhoneSendMs=0,sendToPhoneIntervalMs=60000;
    bool recentInputHoldsOffSleep(){return false;}
    void announceSleep(){}
    bool shouldSendPositionToPhone(bool,bool,bool,uint32_t,uint32_t,uint32_t){return false;}
    bool sendOurPositionToPhone(){return false;}
    void sendLostAndFoundText(){}
    int32_t runOnce();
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
struct NodeInfoModule {
    unsigned currentGeneration=0,radioGeneration=1,sends=0;
    bool sendOurNodeInfo(unsigned,bool){++sends; return true;}
    int32_t runOnce();
};
struct Report : OSThread {
    uint32_t sendToPhoneIntervalMs=60000,sends=0;
    void sendTelemetry(unsigned=0,bool=false){++sends;}
};
struct DeviceTelemetryModule : Report {
    uint32_t lastSentStatsToPhone=0,sendStatsToPhoneIntervalMs=900000;
    bool isSensorOrRouterRole(){return false;}
    void sendLocalStatsToPhone(){}
    long tillRun(unsigned long) override;
    int32_t runOnce();
};
struct TelemetrySensor {uint32_t runOnce(){return 200;}};
struct EnvironmentTelemetryModule : Report {
    uint32_t immediateSendRequestedAtMs=0,lastSentToPhone=0;
    bool firstTime=false;
    bool readyForSharedSleep(uint32_t,uint32_t){return true;}
    bool isPowerSavingSensor(){return false;}
    int32_t setStartDelay(){return 30000;}
    void registerForSharedSleep(){}
    void refreshDisplayedMeasurement(){}
    TelemetrySensor sensor;
    std::vector<TelemetrySensor*> sensors{&sensor};
    int32_t runOnce();
    bool immediateSendRequested=false;
    uint32_t nextSensorDelay=0,reportWait=0;
    uint32_t msUntilNextSend(){return reportWait;}
    long tillRun(unsigned long) override;
};
#include "modules/LR2021Broadcast.h"
#define LOG_DEBUG(...) ((void)0)
#define LOG_DEBUG_GPS(...) ((void)0)
"""

TESTS = r"""
int main(){
    HopScalingModule hops;
    // No handoff from any deadline calculation. The import happens only when a report is really due.
    radioArmed=true;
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
    assert(!handoffs && radioArmed);
    ms=50000;
    position.poll=-100;
    assert(position.tillRun(ms)<=0);
    position.handleNewPosition();
    assert(position.sends==1 && position.tillRun(ms)==43200000 && handoffs==1);
    radioArmed=true;
    ms+=12000;
    db.pos.latitude_i+=100;
    position.handleNewPosition();
    assert(position.sends==1 && position.tillRun(ms)==18000 && handoffs==1 && radioArmed);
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
    radioArmed=true;
    handoffs=0;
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
    assert(radioArmed && handoffs==0);
    lr2021power::parked=true;

    history.sent=ms;
    assert(device.runOnce()==60000 && device.sends==0);
    assert(env.runOnce()==200 && env.sends==0); // a conversion only
    NodeInfoModule info;
    info.runOnce(); // RTC check inside the NodeInfo throttle
    assert(handoffs==0 && radioArmed);
    history.sent=0;
    config.device.role=meshtastic_Config_DeviceConfig_Role_CLIENT_HIDDEN;
    device.runOnce();
    info.runOnce();
    config.device.role=meshtastic_Config_DeviceConfig_Role_CLIENT;
    moduleConfig.telemetry.device_telemetry_enabled=false;
    device.runOnce();
    moduleConfig.telemetry.device_telemetry_enabled=true;
    assert(handoffs==0 && !device.sends);
    config.lora.tx_enabled=false;
    assert(!lr2021offload::prepareBroadcast());
    config.lora.tx_enabled=true; config.lora.transparent_mode=true;
    assert(!lr2021offload::prepareBroadcast());
    config.lora.transparent_mode=false;
    rebootAtMsec=1; assert(!lr2021offload::prepareBroadcast());
    rebootAtMsec=0; shutdownAtMsec=1; assert(!lr2021offload::prepareBroadcast());
    shutdownAtMsec=0;

    gates.expectFresh=true; gates.allow=false;
    assert(device.runOnce()==60000 && !device.sends && handoffs==1); // imported first, then busy gate denied
    assert(!device.canSleep); // immediately loop to restore offload
    device.poll=60000;
    assert(device.tillRun(ms)==60000 && device.canSleep);
    device.poll=1;
    assert(device.tillRun(ms)==1 && device.canSleep);
    device.poll=-1; // existing independent wake after the cooldown
    assert(device.tillRun(ms)<=0 && !device.canSleep);
    gates.allow=true;
    device.runOnce();
    device.poll=60000;
    assert(device.tillRun(ms)==60000 && !device.canSleep);
    assert(device.sends==1 && handoffs==1); // already reclaimed
    radioArmed=true;
    info.runOnce();
    assert(handoffs==2);
    radioArmed=true;
    env.immediateSendRequested=true; env.immediateSendRequestedAtMs=ms;
    env.runOnce();
    assert(env.sends==1 && handoffs==3);
    radioArmed=true;
    env.reportWait=0;
    env.runOnce();
    assert(env.sends==2 && handoffs==4);
    radioArmed=true;
    position.runOnce();
    assert(position.sends==4 && handoffs==5);
    radioArmed=true;
    gates.expectFresh=false;
    position.runOnce();
    assert(radioArmed && handoffs==5 && position.sends==4); // stationary floor
    gates.expectFresh=true;
    gates.allow=false;
    db.pos.latitude_i+=100;
    ms+=30001;
    position.handleNewPosition();
    assert(position.sends==4 && handoffs==6); // smart fix denied by busy gate
    radioArmed=true;
    config.position.position_broadcast_smart_enabled=true;
    assert(position.tillRun(ms)==5000 && position.canSleep);
    position.handleNewPosition();
    assert(radioArmed && handoffs==6); // the same fix cannot force a handoff on every pass
    position.poll=0; ms+=6000;
    assert(position.tillRun(ms)<=0 && !position.canSleep);
    assert(position.runOnce()==5000 && handoffs==7 && !position.canSleep);
    position.poll=5000;
    assert(position.tillRun(ms)==5000 && position.canSleep);
    gates.expectFresh=false;
    radioArmed=true;
    db.fresh=false;
    position.runOnce();
    assert(handoffs==7);

    // Failed reports must not hide real sensor deadlines or schedule one-minute retries on an idle radio.
    assert(env.runOnce()==200 && env.deferBusyRetry && handoffs==8);
    env.last_run=ms;
    env.poll=200;
    assert(env.tillRun(ms)==200 && !env.canSleep);
    env.nextSensorDelay=120000;
    env.poll=60000;
    assert(env.tillRun(ms)==120000 && !env.canSleep);
    env.nextSensorDelay=INT32_MAX;
    assert(env.tillRun(ms)==60000 && env.canSleep);
    env.poll=0;
    assert(env.tillRun(ms)==0 && !env.canSleep);
    env.immediateSendRequested=true;
    env.immediateSendRequestedAtMs=ms;
    env.poll=60000;
    assert(env.tillRun(ms)==60000 && env.canSleep);
    device.runOnce();
    assert(device.tillRun(ms)==60000 && device.canSleep);
    lr2021power::parked=false;
    assert(env.tillRun(ms)==60000 && !env.canSleep && !env.deferBusyRetry);
    assert(device.tillRun(ms)==60000 && !device.canSleep && !device.deferBusyRetry);
    assert(position.tillRun(ms)==5000 && !position.canSleep && !position.deferBusyRetry);
    device.runOnce();
    assert(!device.deferBusyRetry); // congestion while awake keeps ordinary polling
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
        actual += method(
            "modules/NodeInfoModule", "static uint32_t minimumNodeInfoIntervalMs("
        )
        actual += method("modules/NodeInfoModule", "int32_t NodeInfoModule::runOnce(")
        for cls in (
            "DeviceTelemetryModule",
            "EnvironmentTelemetryModule",
            "PositionModule",
        ):
            actual += method(MODULES[cls], f"int32_t {cls}::runOnce(")
        with tempfile.TemporaryDirectory() as d:
            path = Path(d)
            for header in ("configuration.h", "NodeDB.h", "main.h"):
                (path / header).touch()
            (path / "deadlines.cpp").write_text(STUBS + actual + TESTS)
            subprocess.run(
                [
                    os.environ.get("CXX", "c++"),
                    "-std=c++20",
                    "-O2",
                    "-Wall",
                    "-Werror",
                    "-Wno-unused-variable",
                    "-I.",
                    "-I",
                    str(SRC),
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
