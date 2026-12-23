// SPDX-License-Identifier: GPL-3.0-only
#pragma once
#include <stdint.h>
#include <string.h>

// Wire ABI for mt_sleep.c. The SPI memory commands convert each word. The PRAM command returns LE bytes.
namespace lr2021offload
{
enum Role : uint8_t { Mute, Client, TextRouter };
constexpr uint32_t keyAddr = 0x807c00, mailbox = 0x807d00;
constexpr uint32_t usageAddr = 0x807e30; // struct rs::air, stable after the final stop reply
constexpr uint32_t paFault = 1UL << 11, chipFault = 1UL << 16;

struct Status {
    uint32_t state, rx, crc, mailed, missed, tx, cancelled, fail, irq, len, rssi;
    int32_t snr;

    bool validMail() const { return !state && len > 16 && len <= 255 && mailed && rssi <= 511 && snr >= -128 && snr <= 127; }
};

// The first three staged words are ignore_incoming. The other five encode the same explicit-header
// LoRa symbol count as RadioLib's LRxxxx::calculateTimeOnAir(), with the numerator divided by four.
inline bool encodeTiming(uint32_t *words, uint8_t sf, float bandwidth, uint8_t cr, uint16_t preamble, bool ldro,
                         uint64_t uptimeMs)
{
    if (sf < 5 || sf > 12 || !(bandwidth >= 7.0f && bandwidth <= 1000.0f) || cr < 4 || cr > 8)
        return false;
    const uint32_t symbolUs = uint32_t((10000u << sf) / (bandwidth * 10));
    const uint32_t divisor = sf - (ldro ? 2 : 0);
    const uint32_t bias = (sf < 7 ? 9 : 11) + divisor - sf - 1;
    words[3] = symbolUs * (4 * (preamble + 8) + (sf < 7 ? 25 : 17));
    words[4] = symbolUs * 4 * cr;
    words[5] = bias | (uint32_t(uptimeMs / 10000 % 30) << 8);
    words[6] = divisor;
    words[7] = uint32_t(uptimeMs % 10000) * 32768 / 1000;
    return true;
}

struct Start {
    uint8_t bytes[14] = {1, 1};
    bool encode(uint32_t id, uint16_t preamble, uint32_t slotMs, Role role, bool ignoreMqtt, int16_t hash, int8_t keyBytes)
    {
        if (id < 2 || id == UINT32_MAX || !preamble || preamble > 255 || !slotMs || slotMs > 1000 || role > TextRouter)
            return false;
        if (role == TextRouter && (hash < 0 || hash > 255 || (keyBytes != 0 && keyBytes != 16 && keyBytes != 32)))
            return false;
        memcpy(bytes + 2, &id, 4);
        bytes[6] = preamble;
        bytes[7] = uint8_t(role) | (ignoreMqtt ? 0x80 : 0);
        const uint32_t ticks = (slotMs * 32768 + 500) / 1000;
        memcpy(bytes + 8, &ticks, 4);
        bytes[12] = role == TextRouter ? hash : 0;
        bytes[13] = role == TextRouter ? (keyBytes == 32 ? 14 : keyBytes == 16 ? 10 : 0) : 0;
        return true;
    }
};

static_assert(__BYTE_ORDER__ == __ORDER_LITTLE_ENDIAN__, "MTS3 requires a little-endian MCU");
static_assert(sizeof(Start) == 14 && sizeof(Status) == 48, "MTS3 command layout changed");
} // namespace lr2021offload
