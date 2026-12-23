# SPDX-License-Identifier: GPL-3.0-only
"""Run Meshtastic's real LR2021Offload.cpp against mt_sleep.c and simulated hardware.

MESH_FIRMWARE defaults to the repository root. Uses host CC and CXX
only. No board, radio, PlatformIO, credentials, or network access required.
"""

import os
import re
import shutil
import struct
import subprocess
import tempfile
import unittest
from pathlib import Path

try:
    from .mt_sleep_header import header
    from .test_mt_sleep import MARK, MOCK, PRAM
except ImportError:
    from mt_sleep_header import header
    from test_mt_sleep import MARK, MOCK, PRAM


ROOT = Path(__file__).resolve().parents[1]
TREE = Path(os.environ.get("MESH_FIRMWARE", ROOT))
MESH = TREE / "src/mesh"

# Expose only the SPI-visible RAM, PRAM command dispatcher and simulated events.
# Keep RAM across resets so stale mail / leftover key errors are observable.
BRIDGE = r"""
u8 *sim_memory(u32 address) {
  assert(address >= 0x807800 && address < 0x808000);
  if (address >= 0x807e00 && address < 0x807f00)
    return (u8 *)&radio + (address - 0x807e00);
  return (u8 *)ram + address - 0x807800;
}
u32 sim_irq(void) { return irq; }
void sim_clear(u32 flags) { irq &= ~flags; }
void sim_reset(void) {
  fake_slot = irq = ticks = gate = fail = pads = 0;
}
int sim_command(const u8 *p, u32 n, u8 *out, u32 bytes) {
  assert(n && p[0] == 1 && bytes == 48);
  struct resp r = {0, out};
  return mt_cmd(n - 1, p + 1, &r) == 3 && r.len == bytes ? 0 : -1;
}
static void sim_event(u32 elapsed, u32 bits) {
  ticks += elapsed;
  irq |= bits;
  assert(fake_slot == (u32)mt_state);
  mt_state(0);
}
void sim_packet(const u8 *frame, u32 len) {
  assert(len <= 255 && radio.count.state == S_RX);
  memcpy(raw, frame, len);
  current_length = len;
  sim_event(10, IRQ_RX_DONE | IRQ_HDR);
}
void sim_due(void) {
  sim_event(last_wait, IRQ_TIMEOUT);
  assert(radio.count.state == S_TX);
}
void sim_complete(void) {
  assert(radio.count.state == S_TX);
  sim_event(1000, IRQ_TX_DONE);
}
void sim_fault(u32 mask) { irq |= mask; }
"""

CONFIG = r"""
#pragma once
#include <algorithm>
#include <array>
#include <cassert>
#include <cstdint>
#include <cstring>
#include <initializer_list>
#include "LR2021SleepProtocol.h"
#include "LR2021SleepImage.h"

extern "C" {
  uint8_t *sim_memory(uint32_t);
  uint32_t sim_irq();
  void sim_clear(uint32_t);
  void sim_reset();
  int sim_command(const uint8_t *, uint32_t, uint8_t *, uint32_t);
  void sim_packet(const uint8_t *, uint32_t);
  void sim_due();
  void sim_complete();
  void sim_fault(uint32_t);
}
#define LR2021_SLEEP_OFFLOAD 1
#define LR2021_HAS_DCDC 1
#define INTERRUPT_ATTR
#define LOG_DEBUG_RADIO(...) ((void)0)
#define LOG_ERROR(...) ((void)0)
#define LOG_INFO(...) ((void)0)
#define LOG_WARN(...) ((void)0)
constexpr uint32_t RADIOLIB_LR2021_IRQ_PA_OCP_OVP = 1u<<11,
                   RADIOLIB_LR2021_IRQ_ERROR = 1u<<16,
                   RADIOLIB_LR2021_IRQ_CAD_DONE = 1u<<20;
constexpr int RADIOLIB_LR2021_CMD_ACTIVATE_PRAM = 0x012d,
              RADIOLIB_LR2021_CMD_GET_STATUS = 0x0100, RADIOLIB_LR2021_STANDBY_RC = 0;
constexpr int meshtastic_Config_DeviceConfig_Role_CLIENT = 0,
              meshtastic_Config_DeviceConfig_Role_CLIENT_MUTE = 1,
              meshtastic_Config_DeviceConfig_Role_ROUTER = 2,
              meshtastic_Config_DeviceConfig_RebroadcastMode_ALL = 0,
              meshtastic_Config_DeviceConfig_RebroadcastMode_ALL_SKIP_DECODING = 1,
              meshtastic_Config_DeviceConfig_RebroadcastMode_NONE = 3,
              meshtastic_Config_SecurityConfig_PacketSignaturePolicy_PACKET_SIGNATURE_POLICY_STRICT = 2,
              meshtastic_Config_LoRaConfig_RegionCode_UNSET = 0;

constexpr int LORA_CS=0, LORA_MISO=1, LORA_MOSI=2, LORA_SCK=3,
              LR2021_NRESET_PIN=4, LR2021_IRQ_PIN=5, LR2021_BUSY_PIN=6, SDCARD_CS=7,
              LOW=0, HIGH=1, INPUT=0, OUTPUT=1;
static int levels[8] = {1,0,0,0,1}, mode[8] = {1,0,1,1};
static bool stuckBusy;
static uint32_t mask;
static uint32_t elapsed = UINT32_MAX - 8;
static unsigned isrSignals, softSignals;
static void (*isr)();
using BaseType_t = int;
constexpr BaseType_t pdFALSE=0;
namespace Time {
uint32_t getMillis() { return elapsed; }
uint64_t getMillisMonotonic() { return elapsed; }
uint32_t getUptimeSecs() { return elapsed/1000; }
}
struct AirTime {
    struct OffloadAirtime {
      uint32_t endSecs, busyMs[6], rxMs, badMs, txMs, relayMs[13];
    } last={};
    unsigned imports=0;
    void mergeOffload(const OffloadAirtime &s){last=s; imports++;}
} air, *airTime=&air;
namespace Throttle {
bool hasElapsed(uint32_t since, uint32_t timeout) { return uint32_t(elapsed-since) >= timeout; }
}
namespace concurrency {
struct {
  void interrupt() { softSignals++; }
  void interruptFromISR(int *) { isrSignals++; }
} mainDelay;
}
void delay(unsigned n) { elapsed += n; }
int digitalRead(int p) {
  if (p==LR2021_IRQ_PIN) return !!(sim_irq() & mask);
  if (p==LR2021_BUSY_PIN) return stuckBusy;
  return levels[p];
}
void digitalWrite(int p, int v) { levels[p] = v; }
void pinMode(int p, int m) { mode[p] = m; }
#ifdef ARCH_NRF52
static const int g_ADigitalPinMap[] = {0,1,2,3,4,5,6,7};
void nrf_gpio_cfg_default(int p) { mode[p] = INPUT; }
#endif
struct {
  bool on=true;
  void end() { assert(on); on=false; }
  void setPins(int m, int c, int d) { assert(m==1 && c==3 && d==2); }
  void begin() { assert(!on && !isr && levels[0] && mode[0]); on=true; }
  bool begin(int c, int m, int d, int s) { setPins(m,c,d); assert(s==0); begin(); return true; }
} SPI;
struct {void restart() { assert(false); }} ESP;

static struct {
  struct { int role=0, rebroadcast_mode=0; } device;
  struct {
    int region=1;
    bool tx_enabled=true, ignore_mqtt=false;
    unsigned ignore_incoming_count=0;
    uint32_t ignore_incoming[3]={};
  } lora;
  struct { bool is_power_saving=true; } power;
  struct { int packet_signature_policy=0; } security;
} config;
static struct { bool is_licensed=false; } owner;
struct Router { bool pending=false; bool hasPendingAck() const { return pending; } };
Router *router=nullptr;
static float duty=100;
float getEffectiveDutyCycle() { return duty; }
struct Nodes {
  uint32_t me=0x12340042;
  uint32_t getNodeNum() const { return me; }
} db, *nodeDB=&db;

struct CryptoKey { uint8_t bytes[32]; int8_t length; };
static struct {
  int idx=1, len=16, hash=0x81;
  bool aead=false;
  unsigned reads=0;
  unsigned getPrimaryIndex() { return idx; }
  unsigned getNumChannels() { return 2; }
  bool isAEADEnabled(int i) { assert(i==idx); return aead; }
  int getHash(int i) { assert(i==idx); return hash; }
  CryptoKey getKey(int i) {
    assert(i==idx); reads++;
    CryptoKey k={};
    k.length=len;
    for (int n=0;n<len && n<32;n++) k.bytes[n]=n;
    return k;
  }
} channels;

struct PacketHeader { uint32_t to, from, id; uint8_t flags, channel, nextHop, relayNode; };
struct RadioBuffer { PacketHeader header; uint8_t payload[240]; };
class RadioLibInterface {
public:
  struct CapturedRxInfo { size_t len=0; int rssi=0; float snr=0; int state=0; };
};

class LR2021 {
public:
  uint32_t image[1024]={};
  bool activated=false, badImage=false, badMail=false, badVersion=false, badUsage=false;
  unsigned stops=0, waits=0, reads=0;
  uint32_t corruptReadAt=0;
  uint8_t op[14]={};
  int standby(int) { assert(SPI.on); return 0; }
  int getVersion(uint8_t *major,uint8_t *minor) { *major=1; *minor=badVersion ? 25:24; return 0; }
  int clearIrqFlags(uint32_t v) { assert(SPI.on); sim_clear(v); return 0; }
  int setIrqFlags(uint32_t v) { assert(SPI.on); mask=v; return 0; }
  uint32_t getIrqFlags() { assert(SPI.on); return sim_irq(); }
  int writeRegMem32(uint32_t a, const uint32_t *p,size_t n) {
    assert(SPI.on && !(a%4) && n && n<=32);
    if (a>=0x801000 && a<0x802000) {
      assert(!activated && a+n*4<=0x802000);
      memcpy(image+(a-0x801000)/4,p,n*4);
    } else {
      assert(a>=0x807c00 && a+n*4<=0x807e00);
      memcpy(sim_memory(a),p,n*4);
    }
    return 0;
  }
  int readRegMem32(uint32_t a,uint32_t *p,size_t n) {
    assert(SPI.on && !(a%4) && n && n<=32);
    if (a>=0x101000 && a<0x102000) {
      assert(activated && a+n*4<=0x102000);
      memcpy(p,image+(a-0x101000)/4,n*4);
      if (badImage) p[0]^=1;
    } else {
      if (a>=0x807e00) {
        assert(!sim_memory(0x807e00)[0]); // no polling SPI while offloaded
        assert((a==0x807e30 && n==9) || (a==0x807e54 && n==13));
        if (badUsage && n==13) return -1;
      } else {
        assert(a>=0x807c00 && a+n*4<=0x807e00);
        if (badMail && a>=0x807d00) return -1;
        if (a>=0x807d00) reads++;
      }
      memcpy(p,sim_memory(a),n*4);
      if (a == corruptReadAt) {
        p[0] ^= 1;
        corruptReadAt=0;
      }
    }
    return 0;
  }
  int SPIcommand(uint16_t cmd,bool write,uint8_t *data,size_t n,const uint8_t *args=nullptr,size_t alen=0) {
    assert(SPI.on);
    if (cmd==0x100) return 0;
    assert(cmd==0x12d);
    if (write) {
      assert(n==1 && !data[0] && !activated && !memcmp(image,mtSleepImage,sizeof(mtSleepImage)));
      activated=true;
      return 0;
    }
    assert(activated);
    if (alen==1 && args[0]==2) { assert(n==4); memcpy(data,"MTS3",4); return 0; }
    if (alen==14) {
      assert(args[0]==1 && args[1]==1);
      memcpy(op,args,alen);
    } else {
      assert(alen==2 && args[0]==1 && !args[1]);
      if (waits && ++stops==waits) sim_complete();
    }
    return sim_command(args,alen,data,n);
  }
};

template<class Chip> class LR20x0Interface : public RadioLibInterface {
public:
  Chip lora;
  bool disabled=false, queued=false, sending=false, incoming=false, isReceiving=true, rxOffline=false;
  uint32_t cadHandoffRxStart=0, txGood=0, txRelay=0, rxGood=0, rxBad=0;
  uint16_t preambleLength=16;
  int power=16;
  unsigned slotTimeMsec=44, airtime=3500, resets=0, receives=0;
  struct Rate {struct {uint8_t spreadingFactor=9; float bandwidth=250; uint8_t codingRate=5;} lora;} rate;
  struct Packet {struct {bool ldrOptimize=false;} lora;} packet;
  Rate getDataRate() {return rate;}
  Packet getPacketConfig() {return packet;}
  float freq=906.875f;
  RadioBuffer radioBuffer={};
  CapturedRxInfo last={};
  bool isSending() { return sending; }
  bool hasQueuedTx() { return queued; }
  bool isActivelyReceiving() { return incoming; }
  float getFreq() { return freq; }
  unsigned getPacketTime(unsigned n,bool rxTiming) {
    // LR20x0 TX timing would sample the chip on a detached SPI bus.
    assert(n==255 && rxTiming);
    return airtime;
  }
  int trySetStandby() { assert(SPI.on); isReceiving=false; return 0; }
  int readChipMode() { assert(SPI.on); return 4; }
  void enableInterrupt(void (*fn)()) { isr=fn; }
  void disableInterrupt() { isr=nullptr; }
  bool fullBegin(float f) {
    assert(SPI.on && !isr && f==freq);
    sim_reset();
    lora.activated=false;
    mask=0;
    resets++;
    return true;
  }
  void startReceive() { assert(SPI.on); isReceiving=true; }
  void handleReceiveInterrupt(const CapturedRxInfo *p) {
    assert(SPI.on && isReceiving && !p->state && p->len>16 && p->len<=255);
    last=*p; rxGood++; receives++;
  }
};
"""

TESTS = r"""
#include "LR2021Offload.cpp"

static LR20x0Interface<LR2021> dev;
constexpr uint32_t sender=0x11223344;
static void boot() {
    assert(!active());
    attach(&dev);
    assert(supported() && useDcdc());
}
static void arm(Role expected) {
    assert(!active() && SPI.on && !isr);
    setRequested(true);
    assert(active() && !SPI.on && isr);
    for (unsigned i=0; i<4; i++) assert(mode[i]==INPUT);
    assert(mask==(0x100000|0x10800));
    auto &op=dev.lora.op;
    assert(op[0]==1 && op[1]==1 && !memcmp(op+2, &db.me, 4));
    assert(op[6]==16 && op[7]==(uint8_t(expected) | (config.lora.ignore_mqtt ? 128 : 0)));
    const uint32_t ticks=1442; // 44ms
    assert(!memcmp(op+8,&ticks,4));
    if (expected==TextRouter)
        assert(op[12]==channels.hash && op[13]==(channels.len==32 ? 14 : channels.len==16 ? 10 : 0));
    else assert(!op[12] && !op[13]);
}
static void asleep() {
    for (int i=0; i<32; ++i) {
        assert(supported() && !SPI.on);
        checkTx();
        setRequested(true);
    }
    assert(active() && !SPI.on && !digitalRead(LR2021_IRQ_PIN));
}
static void leave(bool request=false) {
    setRequested(request);
    assert(!active() && SPI.on && !isr && dev.isReceiving);
}
static RadioBuffer frame(uint32_t to) {
    RadioBuffer packet={{to,sender,0x55667788,0x63,0x81,0,0x44},{}};
    for (unsigned n=0;n<sizeof(packet.payload);n++) packet.payload[n]=n;
    return packet;
}
static void rx(const RadioBuffer &p, unsigned len=255) {
    sim_packet(reinterpret_cast<const uint8_t *>(&p),len);
    if (digitalRead(LR2021_IRQ_PIN)) isr();
}
static void cleanKey() {
    for (unsigned i=0; i<240; i++) assert(!sim_memory(keyAddr)[i]);
}

static void lifecycle() {
    config.lora.ignore_mqtt=true;
    config.lora.ignore_incoming_count=1;
    config.lora.ignore_incoming[0]=sender+1;
    config.lora.ignore_incoming[1]=sender; // stale tail must be ignored
    arm(lr2021offload::Client);
    RadioBuffer packet=frame(db.me);
    packet.header.from++;
    rx(packet); asleep();
    packet.header.from--;
    packet.header.flags|=0x10;
    rx(packet); asleep();
    packet.header.flags=0;
    packet.header.channel=0;
    packet.header.id=0;
    rx(packet);
    assert(isrSignals==1);
    leave(true);
    assert(dev.receives==1 && dev.rxGood==3 && dev.last.len==255);
    assert(air.imports==1 && air.last.rxMs==2*641 && air.last.busyMs[0]==2*641 && !air.last.txMs);
    assert(dev.last.snr==-9.25f && dev.last.rssi==-96);
    assert(!memcmp(&packet,&dev.radioBuffer,255));
    assert(dev.lora.reads>=4 && dev.resets==1);
    assert(!channels.reads);

    // A timer or an outgoing frame must not redeliver the previous mailbox.
    arm(lr2021offload::Client);
    dev.queued=true;
    leave(true);
    setRequested(true);
    assert(!active() && dev.receives==1);
    assert(air.imports==1); // empty session does not replay previously imported time
    dev.queued=false;
    arm(lr2021offload::Client);
    rx(packet);
    db.me ^= 0x100; // same low byte, stale full destination
    leave(true);
    assert(dev.receives==1);
    arm(lr2021offload::Client);
    rx(packet); asleep();
    packet.header.to=db.me;
    rx(packet,21);
    leave(true);
    assert(dev.receives==2 && dev.last.len==21 && !memcmp(&packet,&dev.radioBuffer,21));

    arm(lr2021offload::Client);
    rx(packet);
    *sim_memory(mailbox+3)^=0x40; // simulated wrong destination on readback
    leave(true);
    assert(dev.receives==2);
    arm(lr2021offload::Client);
    rx(packet);
    dev.lora.badMail=true;
    leave(true);
    assert(dev.receives==2);
}

static void profiles() {
    config.device.role=meshtastic_Config_DeviceConfig_Role_CLIENT_MUTE;
    arm(Mute);
    rx(frame(UINT32_MAX)); asleep();
    config.device.role=meshtastic_Config_DeviceConfig_Role_ROUTER;
    leave(true);
    assert(textOnly() && !channels.reads);
    for (int n : {16,32,0}) {
        channels.len=n;
        arm(TextRouter);
        for (int i=0;i<n;i++) assert(sim_memory(keyAddr)[i]==i);
        RadioBuffer p=frame(UINT32_MAX);
        static const uint8_t text[]={8,1,18,3,'a','b','c'};
        static const uint8_t ctr128[]={0x1b,0x22,0x4f,0xb3,0x9e,0xf5,0x84};
        static const uint8_t ctr256[]={0xda,0xb3,0x92,0xdd,0x64,0x6d,0xd8};
        for (unsigned i=0; i<7; i++)
            p.payload[i]=text[i] ^ (n==16?ctr128[i]:n==32?ctr256[i]:0);
        p.payload[1]^=1^4; // NodeInfo
        rx(p,23); asleep();
        p.payload[1]^=1^4;
        rx(p,23); asleep();
        sim_due();
        sim_complete();
        channelsChanged();
        leave(true);
        cleanKey();
    }
    assert(channels.reads==3 && dev.txRelay==3 && dev.txGood==3 && !dev.receives);
    assert(air.last.rxMs==2*119 && air.last.txMs==119 && air.last.relayMs[0]==119 && air.last.busyMs[0]==3*119);
    assert(lr2021wake::history.relays==3);
    channels.aead=true;
    arm(Mute); leave();
    channels.aead=false;
    config.lora.tx_enabled=false;
    arm(Mute); leave();
    config.lora.tx_enabled=true;
    duty=1; arm(Mute); leave();
    duty=100;
    config.security.packet_signature_policy=meshtastic_Config_SecurityConfig_PacketSignaturePolicy_PACKET_SIGNATURE_POLICY_STRICT;
    arm(Mute); leave();
    assert(channels.reads==3);
}

static void faultAndMail() {
    arm(lr2021offload::Client);
    auto p=frame(db.me);
    rx(p,67);
    sim_fault(paFault);
    leave(true);
    assert(!useDcdc() && dev.receives==1 && dev.last.len==67);
    arm(lr2021offload::Client);
    sim_fault(chipFault);
    leave(true);
    arm(Mute);
    rx(frame(UINT32_MAX)); asleep();
    rx(p);
    leave(true);
    assert(dev.receives==2 && dev.txGood==0);
    assert(lr2021wake::history.sessions==3 && lr2021wake::history.errors==2);
}

static void backpressure() {
    config.power.is_power_saving=false;
    setRequested(true);
    assert(!active());
    config.power.is_power_saving=true;
    dev.airtime=9001;
    assert(!supported());
    dev.airtime=0;
    assert(!supported());
    dev.airtime=3500;
    config.lora.region=0;
    assert(!supported());
    config.lora.region=1;
    Router pending;
    router=&pending;
    pending.pending=true; setRequested(true); assert(!active());
    pending.pending=false;
    dev.sending=true; setRequested(true); assert(!active()); dev.sending=false;
    dev.incoming=true; setRequested(true); assert(!active()); dev.incoming=false;
    dev.cadHandoffRxStart=1; setRequested(true); assert(!active()); dev.cadHandoffRxStart=0;
    arm(lr2021offload::Client);
    rx(frame(UINT32_MAX),23);
    sim_due();
    dev.lora.waits=3; // completion only after two stop retries
    dev.queued=true;
    leave(true);
    assert(dev.lora.stops==3 && dev.txRelay==1 && dev.txGood==1 && supported());
    dev.queued=false;
    sim_fault(paFault);
    checkTx(); setRequested(false);
    assert(!useDcdc() && dev.resets==2 && !active());
    router=nullptr;
}

static void accounting() {
    config.device.role=meshtastic_Config_DeviceConfig_Role_CLIENT_MUTE;
    elapsed=25000;
    arm(Mute);
    rx(frame(UINT32_MAX),23);
    asleep();
    assert(air.imports==0 && !isrSignals);
    leave();
    assert(air.imports==1 && air.last.rxMs==119 && air.last.endSecs==25 && !lr2021wake::history.airErrors);
    dev.rate.lora.bandwidth=125;
    arm(Mute);
    rx(frame(UINT32_MAX),23);
    leave();
    assert(air.imports==2 && air.last.rxMs==238);
    assert(lr2021wake::history.offloadMs==357);
    for (bool broken : {false,true}) {
        dev.lora.badUsage=broken;
        arm(Mute);
        rx(frame(UINT32_MAX),23);
        if (!broken) memset(sim_memory(usageAddr),0xff,4);
        rx(frame(db.me),64);
        leave(true);
        assert(air.imports==2 && dev.receives==unsigned(1+broken));
        assert(lr2021wake::history.offloadMs==357);
        assert(lr2021wake::history.airErrors==unsigned(1+broken) && !lr2021wake::history.errors && useDcdc());
    }
}

int main(int argc, char **argv) {
    assert(argc==2);
    boot();
    if (!strcmp(argv[1],"lifecycle")) lifecycle();
    else if (!strcmp(argv[1],"accounting")) accounting();
    else if (!strcmp(argv[1],"profiles")) profiles();
    else if (!strcmp(argv[1],"fault")) faultAndMail();
    else if (!strcmp(argv[1],"backpressure")) backpressure();
    else if (!strcmp(argv[1],"bad_image") || !strcmp(argv[1],"bad_version")) {
        dev.lora.badImage=!strcmp(argv[1],"bad_image");
        dev.lora.badVersion=!dev.lora.badImage;
        setRequested(true);
        assert(!active() && !supported() && !useDcdc() && dev.isReceiving);
        assert(!channels.reads && !dev.receives);
    } else if (!strcmp(argv[1],"bad_key") || !strcmp(argv[1],"bad_ignore")) {
        const bool key=!strcmp(argv[1],"bad_key");
        config.device.role=meshtastic_Config_DeviceConfig_Role_ROUTER;
        dev.lora.corruptReadAt=key ? keyAddr : mailbox;
        setRequested(true);
        assert(!active() && !supported() && !useDcdc() && dev.isReceiving);
        assert(!dev.lora.corruptReadAt && channels.reads==unsigned(key));
        cleanKey();
    } else if (!strcmp(argv[1],"stuck")) {
        config.device.role=meshtastic_Config_DeviceConfig_Role_ROUTER;
        arm(TextRouter);
        stuckBusy=true;
        leave();
        assert(!supported() && !useDcdc() && !dev.receives && dev.resets==1);
        cleanKey();
    } else assert(false);
}
"""


class OffloadIntegration(unittest.TestCase):
    def test_driver(self):
        with tempfile.TemporaryDirectory() as folder:
            tmp = Path(folder)
            for src in (
                "LR2021Offload.cpp",
                "LR2021Offload.h",
                "LR2021SleepProtocol.h",
            ):
                shutil.copyfile(MESH / src, tmp / src)
            (tmp / "power").mkdir()
            shutil.copyfile(TREE / "src/power/LR2021Wake.h", tmp / "power/LR2021Wake.h")
            # A source-only overlay can omit the generated file. If provided, reject stale builds.
            image = MESH / "LR2021SleepImage.h"
            blob = (PRAM / "mt_sleep.bin").read_bytes()
            code = image.read_text() if image.is_file() else header(blob)
            words = re.findall(r"0x[0-9a-fA-F]{8}", code)
            self.assertEqual(
                b"".join(struct.pack("<I", int(i, 16)) for i in words), blob
            )
            (tmp / image.name).write_text(code)
            (tmp / "configuration.h").write_text(CONFIG)
            for hdr in (
                "airtime",
                "Channels",
                "LR20x0Interface",
                "MeshRadio",
                "Router",
                "Throttle",
                "UptimeClock",
                "concurrency/OSThread",
                "SPI",
            ):
                path = tmp / (hdr + ".h")
                path.parent.mkdir(parents=True, exist_ok=True)
                path.write_text("#pragma once\n")
            (tmp / "driver.cpp").write_text(TESTS)
            src = (PRAM / "mt_sleep.c").read_text()
            src = src.replace("IRQ = IRQ_ALL;", "IRQ &= ~IRQ_ALL;")
            src = src.replace("IRQ = IRQ_MAIL;", "IRQ &= ~IRQ_MAIL;")
            (tmp / "radio.c").write_text(src.replace(MARK, MOCK + MARK) + BRIDGE)
            subprocess.run(
                [
                    os.environ.get("CC", "cc"),
                    "-std=c11",
                    "-O2",
                    "-Wall",
                    "-Werror",
                    "-Wno-int-to-pointer-cast",
                    "-Wno-pointer-to-int-cast",
                    "-c",
                    "radio.c",
                    "-o",
                    "radio.o",
                ],
                cwd=tmp,
                check=True,
            )
            for arch in ("ARCH_NRF52", "ARCH_ESP32"):
                flags = ["-D" + arch]
                if arch == "ARCH_ESP32":
                    flags.append("-DT_BEAM_1W")
                subprocess.run(
                    [
                        os.environ.get("CXX", "c++"),
                        "-std=c++17",
                        "-O2",
                        "-Wall",
                        "-Werror",
                        "-I.",
                        *flags,
                        "driver.cpp",
                        "radio.o",
                        "-o",
                        "driver",
                    ],
                    cwd=tmp,
                    check=True,
                )
                for case in (
                    "accounting",
                    "lifecycle",
                    "profiles",
                    "fault",
                    "backpressure",
                    "bad_image",
                    "bad_version",
                    "bad_key",
                    "bad_ignore",
                    "stuck",
                ):
                    with self.subTest(arch=arch, case=case):
                        subprocess.run(
                            [str(tmp / "driver"), case], cwd=tmp, check=True, timeout=8
                        )


if __name__ == "__main__":
    unittest.main()
