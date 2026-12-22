# SPDX-License-Identifier: GPL-3.0-only
"""Compile the radio code on the host with RAM, ROM handlers and IRQ registers simulated."""

import os
import struct
import subprocess
import tempfile
import unittest
from pathlib import Path

PRAM = Path(__file__).resolve().parents[1] / "firmware/pram/meshtastic"
MARK = "u32 mt_state(u32 ev);"

MOCK = r"""
#include <assert.h>
#include <stdint.h>
#include <string.h>

static struct rs radio;
static u32 ram[512], irq, gate, rx_base, rx_size, ticks, fake_slot;
static u32 last_wait, sends, raises, pads, current_length, fail;
static u8 sent[255], raw[256];

// Leave the queue and key window contiguous so crossing a boundary is observable.
#undef QA
#undef KEYS
#undef SEEN
#undef RS
#undef MAIL
#undef IGNORE
#undef IRQ
#undef TICKS
#undef IRQ_GATE
#undef RXF_RAM
#undef RXF_BASE
#undef RXF_SIZE
#undef STATE_SLOT
#undef HOST_IRQ
#define QA ((u8 *)(ram + 0x108/4))
#define KEYS ((u8 *)(ram + 0x400/4))
#define MAIL ((u8 *)(ram + 0x500/4))
#define IGNORE (ram + 0x500/4)
#define SEEN (ram + 0x700/4)
#define RS (&radio)
#define IRQ irq
#define TICKS ticks
#define IRQ_GATE gate
#define RXF_RAM ((uintptr_t)raw)
#define RXF_BASE rx_base
#define RXF_SIZE rx_size
#define STATE_SLOT fake_slot
#define HOST_IRQ host_irq

static void host_irq(u32 mask) {
  assert(mask == IRQ_MAIL);
  assert(radio.count.len || radio.stop);
  if (radio.count.len) assert(!memcmp(MAIL, raw, radio.count.len));
  irq |= mask;
  raises++;
}
void pads_idle(u32 *state) { assert(!pads); pads = 1; }
void pads_restore(const u32 *state) { assert(pads); pads = 0; }
u32 fifo_write(const u8 *p, u32 n, u32 hb) {
  assert(pads && hb == 32 && n <= sizeof(sent));
  assert(!radio.count.len && !radio.stop && !(irq & IRQ_FAULT));
  memcpy(sent, p, n);
  return fail == 1 ? 0 : n;
}
static int tx(u32 n, const u8 *p, struct resp *r) {
  assert(n == 3 && ((p[0] << 16) | (p[1] << 8) | p[2]) == TX_LIMIT);
  if (fail == 2) return 1;
  sends++;
  return 2;
}
static int rx(u32 n, const u8 *p, struct resp *r) {
  assert(n == 3 && rx_size == 256);
  last_wait = (p[0] << 16) | (p[1] << 8) | p[2];
  assert(last_wait && last_wait <= RX_IDLE);
  return fail == 3 ? 0 : 2;
}
static int length(u32 n, const u8 *p, struct resp *r) {
  r->buf[0] = current_length >> 8;
  r->buf[1] = current_length;
  return fail == 4 ? 1 : 3;
}
static int pkt_status(u32 n, const u8 *p, struct resp *r) {
  r->buf[0] = fail == 6 ? 0 : 0x10;
  r->buf[1] = current_length + (fail == 7);
  r->buf[2] = (u8)-37;
  r->buf[3] = 95;
  r->buf[5] = 2;
  return fail == 5 ? 1 : 3;
}
static int pkt_params(u32 n, const u8 *p, struct resp *r) {
  assert(n == 4 && !p[0] && p[1] == 16 && p[3] == 2);
  return 2;
}
#undef H_SET_FS
#undef H_LORA_PKT
#undef H_CLR_RX
#undef H_CLR_TX
#undef H_SET_TX
#undef H_SET_RX
#undef H_STOP_TO_PRE
#undef H_PKT_STATUS
#undef H_PKT_LEN
#define H_SET_FS(...) 2
#define H_LORA_PKT pkt_params
#define H_CLR_TX(...) ((void)0)
#define H_CLR_RX(...) ((void)0)
#define H_STOP_TO_PRE(n,p,r) assert((n)==1 && (p)[0]==1)
#define H_SET_TX tx
#define H_SET_RX rx
#define H_PKT_STATUS pkt_status
#define H_PKT_LEN length
"""

TESTS = r"""
#define OUR 0x12340042u
#define PEER 0x11223344u
#define BCAST 0xffffffffu
#define MSGID 0x55667788u
#define CHAN 0x81u
static u32 words[12];

static void put(u8 *p, u32 v) { memcpy(p, &v, 4); }

static void host(u8 op, u32 state) {
  struct resp r = {0, (u8 *)words};
  assert(mt_cmd(1, &op, &r) == 3 && r.len == 48 && words[0] == state);
  assert(words[8] == irq);
}

static void start(u32 me, u8 role, u8 rounds) {
  memset(&radio, 0, sizeof radio);
  memset(ram, 0, sizeof ram);
  for (u32 i = 0; i < 32; i++) KEYS[i] = i;
  IGNORE[0] = 78; IGNORE[1] = 77; IGNORE[2] = 76;
  ticks = 0xffff00; // the next normal relay crosses the 24-bit timer wrap
  gate = 0xffff0880;
  fake_slot = irq = raises = sends = fail = pads = 0;
  u8 args[] = {1, 0,0,0,0, 16, role, 0x80,5,0,0, CHAN, rounds};
  put(args + 1, me);
  struct resp r = {0, (u8*)words};
  assert(mt_cmd(sizeof(args) - 1, args, &r) == 1 && !pads);
  assert(mt_cmd(sizeof(args), args, &r) == 3 && r.len == 48);
  assert(words[0] == 1 && last_wait == RX_IDLE && pads);
  assert(fake_slot == (u32)(uintptr_t)mt_state);
  assert(mt_cmd(sizeof(args), args, &r) == 1);
}
static void stop(void) {
  host(0, 0);
  assert(!radio.used && !pads && fake_slot == 0 && gate == 0xffff0880);
  for (u32 i = 0; i < 240; i++) assert(KEYS[i] == 0);
}
static void event(u32 bits, u32 dt) {
  irq |= bits;
  ticks = (ticks + dt) & 0xffffffu;
  assert(mt_state(13) == 13);
}
static void pkt(u32 dest, u32 id, u8 hops, u8 next) {
  memset(raw, 0, sizeof raw);
  put(raw, dest); put(raw+4, PEER); put(raw+8, id);
  raw[12] = hops; raw[13] = CHAN; raw[14] = next; raw[15] = 0x44;
  memcpy(raw+16, "\x08\x01\x12\x03" "abc", 7);
}
static void got(u32 len) { current_length = len; event(IRQ_RX_DONE | IRQ_HDR, 11); }
static void due(void) { event(IRQ_TIMEOUT, last_wait); }

static void direct(void) {
  for (u32 mode = 0; mode <= 2; mode++) {
    start(OUR, mode | 128, 0);
    pkt(OUR ^ 0x100, 0, 0, 42); got(23); // same low byte
    pkt(OUR, 0, 16, 0); got(23);        // ignored MQTT
    pkt(OUR, 0, 0, 0);
    for (u32 i = 76; i <= 78; i++) { put(raw+4, i); got(23); }
    put(raw+4, OUR); got(23);
    pkt(OUR, 0, 0, 0);
    got(16); got(256); event(IRQ_RX_DONE | IRQ_HDR | IRQ_CRC, 1);
    fail = 6; got(23); // CRC absent
    fail = 7; got(23); // disagreement on payload length
    fail = 0;
    event(IRQ_RX_DONE, 1); // no valid header
    event(IRQ_RX_DONE | IRQ_HDR | IRQ_HDR_ERR, 1);
    assert(!raises && !sends && !radio.used && radio.count.crc == 6);
    // Direct traffic on a different channel, id and hops zero, another next-hop.
    pkt(OUR, 0, 0, 0xab);
    raw[13] = 0;
    raw[254] = 0xad;
    got(255);
    host(2, 1);
    assert(raises == 1 && (irq & IRQ_MAIL) && words[3] == 1 && !words[4]);
    assert(words[9] == 255 && words[10] == 191 && (s32)words[11] == -37);
    raw[254] = 3;
    got(255);
    stop();
    assert(words[4] == 1 && words[9] == 255 && MAIL[254] == 0xad && !sends);
  }
}

static void client(void) {
  start(OUR, MUTE, 0);
  pkt(BCAST, MSGID, 0x63, 0); got(23);
  assert(!radio.used && !raises);
  stop();

  start(OUR, CLIENT | 128, 0);
  pkt(BCAST, MSGID, 0x73, 0); got(23); // ignore_mqtt
  pkt(BCAST, MSGID, 0x63, 0x99); got(23); // other next hop
  pkt(BCAST, MSGID, 0x60, 0); got(23);   // hop limit
  pkt(BCAST, 0, 0x63, 0); got(23);
  pkt(1, MSGID, 0x63, 0); got(23);
  assert(!radio.used && !sends);
  pkt(BCAST, MSGID, 0x63, 0); got(23);
  assert(radio.used && !raises && last_wait >= 16*1408);
  put(raw+4, PEER+1); got(23);
  assert(radio.used == 2 * size_for(23)); // same id, different sender
  raw[12] = 0x62;
  raw[15] = 0x48;
  got(23);
  assert(radio.used == size_for(23));
  put(raw+4, PEER); got(23);
  assert(!radio.used && radio.count.cancelled == 2 && last_wait == RX_IDLE);
  pkt(0xabcde, 123, 0x61, 0x42); got(255);
  raw[12] = 0x63; raw[14] = 0; got(255); // upgrade, replace the queued copy
  raw[12] = 0x62; got(255); // explicitly named us, don't cancel
  due();
  assert(sends == 1 && sent[12] == 0x62 && sent[14] == 0 && sent[15] == 0x42);
  assert(!memcmp(sent+16, raw+16, 239) && !radio.used);
  event(IRQ_TX_DONE, 30000);
  assert(radio.count.tx == 1 && !raises);
  got(255);
  assert(!radio.used); // no duplicate forwarding
  raw[12] = 0x63; got(255);
  assert(radio.used); // fresh originator retry
  pkt(OUR, MSGID, 0, 0); got(23);
  due();
  assert(raises == 1 && sends == 1);
  stop();
  assert(words[6] == 3 && words[5] == 1 && words[9] == 23);

  start(OUR & ~255u, CLIENT, 0);
  pkt(123, MSGID, 0x63, 255); got(23); due();
  assert(sends == 1 && sent[14] == 0 && sent[15] == 255);
  event(IRQ_TX_DONE, 100);
  stop();
}

// Independent AES-CTR known answers, keys 00..0f / 00..1f and
// IV 88776655000000004433221100000000 per CryptoEngine::initNonce.
// Cross-checked with Python cryptography's AES-CTR implementation.
static const u8 vector[2][16] = {
  {0x1b,0x22,0x4f,0xb3,0x9e,0xf5,0x84,0x04,0xcb,0xb2,0xe4,0x5c,0xec,0xa0,0x13,0x55},
  {0xda,0xb3,0x92,0xdd,0x64,0x6d,0xd8,0x75,0x48,0xcd,0xa6,0xc7,0x64,0x17,0xae,0xa6},
};
static void router(void) {
  for (int type = 0; type <= 2; type++) {
    start(OUR, ROUTER, type == 0 ? 0 : type == 1 ? 10 : 14);
    pkt(BCAST, MSGID, 0x63, 0);
    if (type) {
      u8 block[16];
      first_block(block, raw, radio.rounds);
      assert(!memcmp(block, vector[type-1], 16));
      for (int i = 0; i < 7; i++) raw[16+i] ^= vector[type-1][i];
    }
    // The primary broadcast hash and valid canonical nanopb prefix are mandatory.
    raw[13]++; got(23); raw[13]--;
    put(raw, OUR + 1); got(23); put(raw, BCAST);
    for (u32 port = 0; port < 128; port++) {
      raw[17] ^= 1 ^ port;
      assert(text(&radio, raw, 23) == (port == 1 || port == 7));
      if (port != 1 && port != 7) got(23);
      raw[17] ^= 1 ^ port;
    }
    raw[18] ^= 1; got(23); raw[18] ^= 1;
    got(22); // declared payload exceeds frame
    assert(!radio.used && !raises && !sends);
    got(23);
    if (!sends) due();
    assert(sends == 1 && sent[12] == 0x62 && sent[15] == 0x42);
    assert(!memcmp(raw+16, sent+16, 7)); // never expose decrypted text over RF
    event(IRQ_TX_DONE, 40000); stop();
  }
  start(OUR, ROUTER, 0);
  pkt(BCAST, MSGID, 0x63, 0);
  raw[19] = 234; raw[20] = 1; // maximum-length payload
  assert(text(&radio, raw, 255) && !text(&radio, raw, 254));
  raw[20] = 2; assert(!text(&radio, raw, 255));
  stop();
}

static void handoff(void) {
  start(OUR, CLIENT, 0);
  for (u32 i = 1; i < 5; i++) { pkt(BCAST, i, 0x63, 0); got(255); }
  assert(radio.used == 3*264 && radio.count.cancelled == 1 && !radio.count.fail);
  due();
  assert(sends == 1);
  host(0, 2);
  assert(words[6] == 3 && pads && radio.stop);
  event(IRQ_TX_DONE, 32000);
  assert(sends == 1 && !radio.used);
  stop();
  assert(words[5] == 1);
  for (u32 mask = 1u << 11; mask <= (1u << 16); mask <<= 5) {
    start(OUR, CLIENT, 0);
    pkt(BCAST, MSGID, 0x63, 0); got(23);
    irq |= mask;
    due();
    assert(radio.stop && !sends);
    stop();
    assert((words[8] & mask) == mask);
  }
  for (u32 error = 0; error <= 5; error++) {
    start(OUR, CLIENT, 0);
    fail = error;
    pkt(BCAST, MSGID, 0x63, 0); got(23);
    if (error < 3) due();
    if (!error) event(IRQ_TIMEOUT, TX_LIMIT);
    assert(radio.stop && raises == 1 && radio.count.fail == 1);
    stop();
    assert(!words[5]);
  }
}

int main(void) {
  direct();
  client();
  router();
  handoff();
}
"""


class SleepRadio(unittest.TestCase):
    def test_blob(self):
        data = (PRAM / "mt_sleep.bin").read_bytes()
        self.assertLessEqual(len(data), 4096)
        self.assertEqual(len(data) % 4, 0)
        magic, count, activate, command, hello, reserved = struct.unpack_from(
            "<6I", data
        )
        self.assertEqual((magic, count, reserved), (0x600DB002, 3, 0))
        for entry in activate, command, hello:
            self.assertTrue(0x101018 <= entry < 0x101000 + len(data) and not entry % 2)

    def test_events(self):
        source = (PRAM / "mt_sleep.c").read_text()
        # The hardware IRQ register is write-one-to-clear.
        source = source.replace("IRQ = IRQ_ALL;", "IRQ &= ~IRQ_ALL;")
        source = source.replace("IRQ = IRQ_MAIL;", "IRQ &= ~IRQ_MAIL;")
        source = source.replace(MARK, MOCK + MARK)
        with tempfile.TemporaryDirectory() as tmp:
            src = Path(tmp) / "mt.c"
            exe = Path(tmp) / "mt"
            src.write_text(source + TESTS)
            subprocess.run(
                [
                    os.environ.get("CC", "cc"),
                    "-std=c11",
                    "-O2",
                    "-Wall",
                    "-Werror",
                    "-Wno-int-to-pointer-cast",
                    "-Wno-pointer-to-int-cast",
                    str(src),
                    "-o",
                    str(exe),
                ],
                check=True,
            )
            subprocess.run([str(exe)], cwd=tmp, check=True, timeout=10)


if __name__ == "__main__":
    unittest.main()
