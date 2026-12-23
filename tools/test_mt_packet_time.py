# SPDX-License-Identifier: GPL-3.0-only
"""Match the radio's account() to Meshtastic's configured LoRa time on air.

Check the real MCU coefficient packing and LR2021 arithmetic against the
explicit-header, CRC-enabled branch of RadioLib LRxxxx::calculateTimeOnAir.
An off-by-one symbol or rounding change would bias every idle channel report.
"""

import os
import subprocess
import tempfile
import unittest
from pathlib import Path

ROOT = Path(os.getenv("MESH_FIRMWARE", Path(__file__).resolve().parents[1]))

DRIVER = r"""
#include "mesh/LR2021SleepProtocol.h"
#include <cassert>
#include <initializer_list>
using u32 = uint32_t;
using u8 = uint8_t;
struct rs {
    u32 base, step, phase;
    u8 bias, divisor, tx_len, slice;
    struct { u32 busy[6]; } air;
};
@ACCOUNT@

// LR11x0/LR_common.cpp: keep bit counts and quarter-symbols until the final conversion.
u32 reference(int sf, float bw, int cr, int preamble, bool ldro, int len) {
    const u32 symbolUs = (10000u << sf) / (bw * 10);
    const bool shortSF = sf == 5 || sf == 6;
    const int divisor = 4 * (ldro ? sf-2 : sf);
    int bits = 8 * len + 16 - 4 * sf + (shortSF ? 0 : 8) + 20;
    if (bits < 0) bits = 0;
    const u32 groups = (bits + divisor - 1) / divisor;
    const u32 quarters = (preamble + 8) * 4 + (shortSF ? 25 : 17) + groups * cr * 4;
    assert(uint64_t(symbolUs) * quarters <= UINT32_MAX);
    return (symbolUs * quarters / 4) / 1000;
}

int main() {
    // Include narrow profiles and both sides of the 16 ms automatic LDRO boundary.
    for (float bw : {7.8f, 10.4f, 15.6f, 20.8f, 31.25f, 41.7f, 62.5f, 63.99f, 64.f, 64.01f,
                     83.3f, 101.5625f, 125.f, 203.125f, 250.f, 406.25f, 500.f, 812.5f, 1000.f})
    for (int sf = 5; sf <= 12; ++sf)
    for (int cr = 4; cr <= 8; ++cr)
    for (int preamble = 1; preamble <= 255; ++preamble) {
        const bool automatic = (1 << sf) / bw >= 16.f;
        for (bool ldro : {automatic, !automatic}) {
            u32 words[8] = {7, 11, 13};
            const uint64_t ms = 0x100000000ULL + preamble * 10001;
            assert(lr2021offload::encodeTiming(words, sf, bw, cr, preamble, ldro, ms));
            assert(words[0] == 7 && words[1] == 11 && words[2] == 13);
            rs radio = {};
            rs *b = &radio;
            const u32 *IGNORE = words;
            @UNPACK@
            assert(b->slice == ms / 10000 % 30 && b->phase == ms % 10000 * 32768 / 1000);
            u32 sum = 0;
            for (int len = 0; len <= 255; ++len)
                assert(account(b, len, &sum) == reference(sf, bw, cr, preamble, ldro, len));
            assert(sum && sum == b->air.busy[0]);
        }
    }
}
"""


class PacketTime(unittest.TestCase):
    def test_radio_matches_host(self):
        code = (ROOT / "firmware/pram/meshtastic/mt_sleep.c").read_text()
        start = code.index("static u32 account(")
        account = code[start : code.index("\n}", start) + 2]
        unpack = code[code.index("b->base = IGNORE[3]") : code.index("if (!b->divisor")]
        with tempfile.TemporaryDirectory() as folder:
            test = Path(folder, "packet_time.cpp")
            test.write_text(
                DRIVER.replace("@ACCOUNT@", account).replace("@UNPACK@", unpack)
            )
            subprocess.run(
                [
                    os.environ.get("CXX", "c++"),
                    "-std=c++20",
                    "-O2",
                    "-Wall",
                    "-Werror",
                    "-I",
                    str(ROOT / "src"),
                    test.name,
                    "-o",
                    "check",
                ],
                cwd=folder,
                check=True,
            )
            subprocess.run(["./check"], cwd=folder, check=True, timeout=15)


if __name__ == "__main__":
    unittest.main()
