// SPDX-License-Identifier: GPL-3.0-only
#include "configuration.h"
#ifdef LR2021_SLEEP_OFFLOAD

#include "Channels.h"
#include "LR2021Offload.h"
#include "LR2021SleepImage.h"
#include "LR2021SleepProtocol.h"
#include "LR20x0Interface.h"
#include "MeshRadio.h"
#include "Router.h"
#include "Throttle.h"
#include "UptimeClock.h"
#include "airtime.h"
#include "concurrency/OSThread.h"
#include "power/LR2021Wake.h"
#include <SPI.h>

#ifdef MESHTASTIC_RX_READOUT_TASK
#error "MTS3 needs exclusive access to the radio bus"
#endif

using namespace lr2021offload;

namespace
{
using Driver = LR20x0Interface<LR2021>;
Driver *radio;
bool offloaded, unavailable, ldo, txFault, configDirty, restoreNeeded, keyStaged;
uint32_t armedNode;
uint8_t armedRole;
constexpr uint32_t faultMask = paFault | chipFault;
constexpr uint32_t wakeMask = RADIOLIB_LR2021_IRQ_CAD_DONE | faultMask;
constexpr uint16_t pram = RADIOLIB_LR2021_CMD_ACTIVATE_PRAM;
static_assert(sizeof(PacketHeader) == 16 && sizeof(RadioBuffer) >= 256);
static_assert(paFault == RADIOLIB_LR2021_IRQ_PA_OCP_OVP && chipFault == RADIOLIB_LR2021_IRQ_ERROR);

void INTERRUPT_ATTR mailboxISR()
{
    BaseType_t woken = pdFALSE;
    concurrency::mainDelay.interruptFromISR(&woken);
}

// Leave all four SPI pads free for the radio's own WriteTxFifo transaction.
void detachBus()
{
    SPI.end();
    for (auto pin : {LORA_SCK, LORA_MISO, LORA_MOSI, LORA_CS}) {
#ifdef ARCH_NRF52
        nrf_gpio_cfg_default(g_ADigitalPinMap[pin]);
#else
        pinMode(pin, INPUT);
#endif
    }
}

bool reclaimBus()
{
    pinMode(LORA_CS, INPUT);
    const auto since = Time::getMillis();
    while (!digitalRead(LORA_CS) || digitalRead(LR2021_BUSY_PIN)) {
        if (Throttle::hasElapsed(since, 80))
            break;
        delay(1);
    }
    bool idle = digitalRead(LORA_CS) && !digitalRead(LR2021_BUSY_PIN);
    if (!idle) {
        pinMode(LR2021_NRESET_PIN, OUTPUT);
        digitalWrite(LR2021_NRESET_PIN, LOW);
    }
    digitalWrite(LORA_CS, HIGH);
    pinMode(LORA_CS, OUTPUT);
    digitalWrite(LORA_CS, HIGH);
    // A racing self-write uses weak pulls. Hold NSS high through its last possible bit.
    delay(8);
#ifdef ARCH_NRF52
    SPI.setPins(LORA_MISO, LORA_SCK, LORA_MOSI);
    SPI.begin();
#else
    if (!SPI.begin(LORA_SCK, LORA_MISO, LORA_MOSI, LORA_CS)) {
        // A detached ESP32 SPI bus cannot safely be probed by RadioLib.
        digitalWrite(LR2021_NRESET_PIN, LOW);
        LOG_ERROR("MTS3 lost SPI bus, restarting");
        ESP.restart();
        return false;
    }
#endif
    return idle;
}

void wipe(void *buf, size_t len)
{
    auto *p = static_cast<volatile uint8_t *>(buf);
    while (len--)
        *p++ = 0;
}

Role relayRole()
{
    const auto role = config.device.role;
    const auto rebroadcast = config.device.rebroadcast_mode;
    if (role == meshtastic_Config_DeviceConfig_Role_CLIENT_MUTE || !config.lora.tx_enabled || txFault ||
        rebroadcast == meshtastic_Config_DeviceConfig_RebroadcastMode_NONE)
        return Mute;
#ifdef LORA_DISABLE_SENDING
    return Mute;
#endif
    if (owner.is_licensed || getEffectiveDutyCycle() < 100.0f ||
        (rebroadcast != meshtastic_Config_DeviceConfig_RebroadcastMode_ALL &&
         rebroadcast != meshtastic_Config_DeviceConfig_RebroadcastMode_ALL_SKIP_DECODING) ||
        config.security.packet_signature_policy ==
            meshtastic_Config_SecurityConfig_PacketSignaturePolicy_PACKET_SIGNATURE_POLICY_STRICT)
        return Mute;
#if USERPREFS_BLOCK_POSITION_ON_EVENT_CHANNEL || USERPREFS_EVENT_MODE
    return Mute;
#endif
    if (role == meshtastic_Config_DeviceConfig_Role_CLIENT)
        return lr2021offload::Client;
    if (role == meshtastic_Config_DeviceConfig_Role_ROUTER && channels.getPrimaryIndex() < channels.getNumChannels() &&
        !channels.isAEADEnabled(channels.getPrimaryIndex()))
        return TextRouter;
    return Mute;
}
} // namespace

class LR2021Sleep
{
    static bool copyWords(uint32_t addr, const uint32_t *words, size_t count)
    {
        auto &chip = radio->lora;
        while (count) {
            const size_t n = count > 16 ? 16 : count;
            if (chip.writeRegMem32(addr, words, n))
                return false;
            addr += 4 * n;
            words += n;
            count -= n;
        }
        return true;
    }

    static bool stage(uint32_t addr, const uint32_t *words, size_t count)
    {
        uint32_t check[8] = {};
        const bool ok = count <= 8 && copyWords(addr, words, count) && !radio->lora.readRegMem32(addr, check, count) &&
                        memcmp(check, words, count * 4) == 0;
        wipe(check, sizeof(check));
        return ok;
    }

    static bool install()
    {
        auto &chip = radio->lora;
        if (chip.standby(RADIOLIB_LR2021_STANDBY_RC))
            return false;
        uint8_t major = 0, minor = 0;
        if (chip.getVersion(&major, &minor) || major != 1 || minor != 24) {
            LOG_WARN("MTS3 needs LR2021 ROM 1.24, found %u.%u", major, minor);
            return false;
        }
        if (chip.clearIrqFlags(0xffffffff) || chip.setIrqFlags(wakeMask) ||
            !copyWords(0x801000, mtSleepImage, sizeof(mtSleepImage) / 4))
            return false;

        uint8_t activate = 0, hello = 2, id[4] = {};
        if (chip.SPIcommand(pram, true, &activate, 1) || chip.SPIcommand(pram, false, id, sizeof(id), &hello, 1) ||
            memcmp(id, "MTS3", 4))
            return false;
        for (size_t off = 0; off < sizeof(mtSleepImage) / 4;) {
            uint32_t check[16];
            size_t left = sizeof(mtSleepImage) / 4 - off;
            size_t n = left > 16 ? 16 : left;
            if (chip.readRegMem32(0x101000 + off * 4, check, n) || memcmp(check, mtSleepImage + off, n * 4))
                return false;
            off += n;
        }
        return true;
    }

    static bool start()
    {
        Start op;
        const auto mode = relayRole();
        const auto idx = channels.getPrimaryIndex();
        uint32_t setup[8] = {};
        for (unsigned i = 0; i < 3 && i < config.lora.ignore_incoming_count; i++)
            setup[i] = config.lora.ignore_incoming[i];
        armedNode = nodeDB->getNodeNum();
        armedRole = config.device.role;
        configDirty = false;
        const auto dr = radio->getDataRate().lora;
        if (!encodeTiming(setup, dr.spreadingFactor, dr.bandwidth, dr.codingRate, radio->preambleLength,
                          radio->getPacketConfig().lora.ldrOptimize, Time::getMillisMonotonic()) ||
            !stage(mailbox, setup, 8))
            return false;
        // Only the primary channel's symmetric key is needed. Never copy a node identity key over SPI.
        CryptoKey key = {};
        int16_t hash = 0;
        if (mode == TextRouter) {
            hash = channels.getHash(idx);
            key = channels.getKey(idx);
        }
        bool ok =
            op.encode(armedNode, radio->preambleLength, radio->slotTimeMsec, mode, config.lora.ignore_mqtt, hash, key.length);
        if (ok && key.length) {
            uint32_t words[8] = {};
            memcpy(words, key.bytes, key.length);
            keyStaged = true;
            ok = stage(keyAddr, words, key.length / 4);
            wipe(words, sizeof(words));
        }
        wipe(&key, sizeof(key));
        Status reply = {};
        if (!ok ||
            radio->lora.SPIcommand(pram, false, reinterpret_cast<uint8_t *>(&reply), sizeof(reply), op.bytes, sizeof(op)) ||
            reply.state != 1 || reply.fail || (reply.irq & faultMask))
            return false;
        delay(5);
        const auto state = radio->readChipMode();
        return state == 4 || state == 5;
    }

    static bool stop(Status &reply)
    {
        auto &chip = radio->lora;
        // Flush the radio's last self-SPI status. Never interrupt a relay already on air.
        uint8_t scratch[2] = {};
        chip.SPIcommand(RADIOLIB_LR2021_CMD_GET_STATUS, false, scratch, 2);
        const uint8_t cmd[] = {1, 0};
        const auto since = Time::getMillis();
        do {
            reply.state = UINT32_MAX;
            if (chip.SPIcommand(pram, false, reinterpret_cast<uint8_t *>(&reply), sizeof(reply), cmd, sizeof(cmd)))
                return false;
            if (reply.state != 2)
                return reply.state == 0 && reply.len <= 255;
            delay(20);
        } while (!Throttle::hasElapsed(since, 10500));
        return false;
    }

    static bool readMail(const Status &s)
    {
        if (!s.validMail() || !nodeDB || armedNode != nodeDB->getNodeNum())
            return false;
        uint32_t words[64] = {};
        const unsigned count = (s.len + 3) / 4;
        for (unsigned i = 0; i < count; i += 16)
            if (radio->lora.readRegMem32(mailbox + 4 * i, words + i, count - i > 16 ? 16 : count - i))
                return false;
        if (words[0] != armedNode || !words[1] || words[1] == armedNode || words[1] == UINT32_MAX)
            return false;
        memcpy(&radio->radioBuffer, words, s.len);
        return true;
    }

    static void restore()
    {
        restoreNeeded = false;
        radio->isReceiving = false;
        if (!radio->fullBegin(radio->getFreq())) {
            unavailable = true;
            radio->rxOffline = true;
            LOG_ERROR("MTS3 restore failed, handing recovery to radio maintenance");
            return;
        }
        if (keyStaged) {
            // On a failed startup or lost stop reply the chip may still hold channel material.
            uint32_t zero[8] = {};
            for (unsigned off = 0; off < 240; off += 32) {
                if (!stage(keyAddr + off, zero, off == 224 ? 4 : 8)) {
                    LOG_ERROR("MTS3 key cleanup failed");
                    unavailable = true;
                    break;
                }
            }
            keyStaged = false;
        }
        radio->startReceive();
    }

    static void fail(const char *what)
    {
        unavailable = true;
        regulatorFailure();
        lr2021wake::history.errors++;
        LOG_WARN("MTS3 %s failed, using ordinary Meshtastic for this boot", what);
    }

    static bool importAirtime(const Status &s, uint32_t endSecs)
    {
        if (!airTime || (!s.rx && !s.crc && !s.tx))
            return true;
        AirTime::OffloadAirtime report = {};
        static_assert(sizeof(report.busyMs) == 24 && sizeof(report.relayMs) == 52);
        uint32_t words[22];
        if (radio->lora.readRegMem32(usageAddr, words, 9) || radio->lora.readRegMem32(usageAddr + 36, words + 9, 13))
            return false;
        report.endSecs = endSecs;
        memcpy(report.busyMs, words, sizeof(report.busyMs));
        report.rxMs = words[6];
        report.badMs = words[7];
        report.txMs = words[8];
        memcpy(report.relayMs, words + 9, sizeof(report.relayMs));

        // Ignore a damaged snapshot instead of blocking local transmissions or counting a partial read twice.
        uint64_t recent = 0, relayed = 0;
        for (auto ms : report.busyMs) {
            if (ms > 30000) // One bucket plus a full frame crossing its boundary and clock tolerance.
                return false;
            recent += ms;
        }
        for (auto ms : report.relayMs) {
            if (ms > 320000)
                return false;
            relayed += ms;
        }
        if (report.rxMs > uint64_t(s.rx) * 9000 || report.badMs > uint64_t(s.crc) * 9000 || report.txMs > uint64_t(s.tx) * 9000 ||
            recent > uint64_t(report.rxMs) + report.badMs + report.txMs || relayed > report.txMs)
            return false;
        airTime->mergeOffload(report);
        lr2021wake::history.offloadMs += uint64_t(report.rxMs) + report.badMs + report.txMs;
        return true;
    }

    static void leave()
    {
        radio->disableInterrupt();
        Status s = {};
        const bool stopped = reclaimBus() && stop(s);
        offloaded = false;
        if (stopped)
            keyStaged = false; // stop wiped all round keys before sending the reply
        const uint32_t endSecs = Time::getUptimeSecs();
        const bool mail = stopped && readMail(s);
        if (stopped && !importAirtime(s, endSecs)) {
            ++lr2021wake::history.airErrors;
            LOG_WARN("Skipped invalid LR2021 airtime snapshot");
        }
        lr2021wake::history.radioResult(mail, !stopped || (s.irq & faultMask) || s.fail);
        if (!stopped)
            fail("handoff");
        else {
            if ((s.irq & faultMask) || s.fail)
                noteFault(s.irq);
            if (s.len && !mail)
                LOG_WARN("MTS3 invalid mailbox len=%u", unsigned(s.len));
            lr2021wake::history.relays += s.tx;
            radio->txGood += s.tx;
            radio->txRelay += s.tx;
            radio->rxGood += s.rx - (mail && s.rx ? 1 : 0);
            radio->rxBad += s.crc;
            LOG_INFO("MTS3 rx=%u relay=%u cancel=%u mail=%u missed=%u fail=%u irq=0x%x", unsigned(s.rx), unsigned(s.tx),
                     unsigned(s.cancelled), unsigned(s.mailed), unsigned(s.missed), unsigned(s.fail), unsigned(s.irq));
        }
        restore();
        if (mail) {
            // Same receive path as the stock readout task, including authentication, deduplication and ACKs.
            RadioLibInterface::CapturedRxInfo packet = {};
            packet.len = s.len;
            packet.rssi = -int32_t((s.rssi + 1) / 2);
            packet.snr = s.snr * 0.25f;
            radio->handleReceiveInterrupt(&packet);
        }
    }

  public:
    static void noteFault(uint32_t irq)
    {
        lr2021wake::history.errors++;
        LOG_WARN("MTS3 radio protection irq=0x%x, recovering", unsigned(irq));
        if (!useDcdc())
            txFault = true;
        regulatorFailure();
        restoreNeeded = true;
    }

    static void inspectTx()
    {
        if (radio && !offloaded) {
            const uint32_t irq = radio->lora.getIrqFlags();
            if (irq & faultMask)
                noteFault(irq);
        }
    }

    static void request(bool enable)
    {
        if (!radio)
            return;
        if (offloaded) {
            if (!enable || configDirty || armedRole != config.device.role || !nodeDB || armedNode != nodeDB->getNodeNum() ||
                digitalRead(LR2021_IRQ_PIN) || radio->hasQueuedTx() || radio->disabled)
                leave();
            return;
        }
        if (restoreNeeded && !radio->isSending()) {
            radio->disableInterrupt();
            restore();
            return;
        }
        if (!enable || !supported() || !config.power.is_power_saving || (router && router->hasPendingAck()) || !nodeDB ||
            radio->disabled || radio->rxOffline || !radio->isReceiving || radio->isSending() || radio->hasQueuedTx() ||
            radio->cadHandoffRxStart || digitalRead(LR2021_IRQ_PIN) || radio->isActivelyReceiving())
            return;
        if (radio->trySetStandby() || !install() || !start()) {
            fail("start");
            restore();
            return;
        }
        radio->enableInterrupt(mailboxISR);
        offloaded = true;
        lr2021wake::history.sessions++;
        detachBus();
        if (digitalRead(LR2021_IRQ_PIN))
            concurrency::mainDelay.interrupt();
        LOG_DEBUG_RADIO("MTS3 armed id=0x%08x role=%u drive=%d SIMO=%d", unsigned(armedNode), armedRole, radio->power, useDcdc());
    }

    static bool eligible()
    {
        if (!radio || unavailable || radio->disabled || !nodeDB ||
            config.lora.region == meshtastic_Config_LoRaConfig_RegionCode_UNSET || radio->getFreq() < 863.0f ||
            radio->getFreq() > 928.0f || !radio->preambleLength || radio->preambleLength > 255)
            return false;
        // The LR20x0 receive-timing path uses configured modem settings without a chip read.
        const auto airtime = radio->getPacketTime(255, true);
        return airtime && airtime <= 9000;
    }
};

namespace lr2021offload
{
void attach(Driver *driver)
{
    radio = driver;
#ifdef T_BEAM_1W
    pinMode(SDCARD_CS, OUTPUT);
    digitalWrite(SDCARD_CS, HIGH);
#endif
}

bool supported()
{
    return LR2021Sleep::eligible();
}
bool active()
{
    return offloaded;
}
bool useDcdc()
{
    return LR2021_HAS_DCDC && !ldo;
}
void regulatorFailure()
{
    ldo = true;
}
void channelsChanged()
{
    configDirty = true;
}
void checkTx()
{
    LR2021Sleep::inspectTx();
}
bool textOnly()
{
    return radio && config.power.is_power_saving && config.device.role == meshtastic_Config_DeviceConfig_Role_ROUTER;
}

void setRequested(bool enabled)
{
    LR2021Sleep::request(enabled);
}
} // namespace lr2021offload
#endif
