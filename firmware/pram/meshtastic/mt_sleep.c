// SPDX-License-Identifier: GPL-3.0-only
// Adapted from Alex Beal's LR2021 on-chip Meshtastic relay and self-SPI work:
// https://github.com/beala/lr2021-re/tree/2a59dc6e0695a4a837aaf8a736265512a3dca5fe/firmware/pram
// MTS3 adds host wake, role selection and text filtering for LR2021 ROM 1.24.
// The MCU owns configuration, local sends, routing responses and authentication.
// Start only with a freshly reset radio configured for explicit LoRa + CRC.
// See mt_cmd for the ABI. IRQ events call mt_state in the radio, not the MCU.
typedef unsigned int u32;
typedef int s32;
typedef unsigned char u8;

struct resp { u32 len; u8 *buf; };
typedef int (*handler_t)(u32 len, const u8 *p, struct resp *r);
u32 fifo_write(const u8 *d, u32 n, u32 hb);
void pads_idle(u32 *saved);
void pads_restore(const u32 *saved);

#define H_SET_RX      ((handler_t)0xFCFC)
#define H_SET_TX      ((handler_t)0x101C8)
#define H_SET_FS      ((handler_t)0xEB40)
#define H_LORA_PKT    ((handler_t)0xF274)
#define H_CLR_RX      ((handler_t)0x4034)
#define H_CLR_TX      ((handler_t)0x4054)
#define H_PKT_LEN     ((handler_t)0x5CA8)
#define H_PKT_STATUS  ((handler_t)0x57E8)
#define H_STOP_TO_PRE ((handler_t)0x1149C)
#define HOST_IRQ      ((void (*)(u32))0x6ADC)
#define IRQ           (*(volatile u32 *)0xF2A00C)
#define IRQ_GATE      (*(volatile u32 *)0x80060C)
#define RXF_BASE      (*(volatile u32 *)0xF30028)
#define RXF_SIZE      (*(volatile u32 *)0xF30030)
#define TICKS         (*(volatile u32 *)0xF11014)
#define STATE_SLOT    (*(volatile u32 *)0x806034)
#define IRQ_PRE       (1u << 5)
#define IRQ_HDR       (1u << 6)
#define IRQ_HDR_ERR   (1u << 9)
#define IRQ_RX_DONE   (1u << 18)
#define IRQ_TX_DONE   (1u << 19)
#define IRQ_MAIL      (1u << 20) // unused CAD_DONE, mapped to the MCU wake pin
#define IRQ_TIMEOUT   (1u << 21)
#define IRQ_CRC       (1u << 22)
#define IRQ_LENGTH    (1u << 23)
#define IRQ_ADDR      (1u << 24)
#define IRQ_BAD_RX    (IRQ_CRC | IRQ_HDR_ERR | IRQ_LENGTH | IRQ_ADDR)
#define IRQ_FAULT     ((1u << 11) | (1u << 16)) // PA OCP/OVP, chip error
#define IRQ_ALL       (IRQ_PRE | IRQ_HDR | IRQ_RX_DONE | IRQ_TX_DONE | IRQ_TIMEOUT | IRQ_BAD_RX)
#define RX_IDLE       (60u * 32768u)
#define TX_LIMIT      (10u * 32768u)

// Scratch RAM above the ROM stack. CLIENT can reuse the AES area for its queue.
#define RXF_RAM  0x807800u
#define QA       ((u8 *)0x807908)
#define KEYS     ((volatile u8 *)0x807C00)
#define MAIL     ((volatile u8 *)0x807D00)
#define IGNORE   ((const u32 *)0x807D00) // host stages ignores, packet timing and bucket phase here
#define RS       ((struct rs *)0x807E00)
#define SEEN     ((u32 *)0x807F00)
#define NSEEN    64
#define RUNNING  0x4D545333u

enum { S_OFF, S_RX, S_TX };
enum { MUTE, CLIENT, ROUTER };
struct counters {
  u32 state, rx, crc, mailed, missed, tx, cancelled, fail, irq;
  volatile u32 len;
  u32 rssi;
  s32 snr;
};
struct usage {
  u32 busy[6], rx, bad, tx;
  u32 relay[13]; // this five-minute interval and twelve preceding it
};
struct rs {
  struct counters count;
  struct usage air;
  u32 base, step, phase;
  u8 bias, divisor, tx_len, slice;
  u32 running, orig, gate, pads[3], stop;
  u32 me, relay_id, mode, slot, preamble, channel, rounds;
  u32 ignore[3], ignore_mqtt;
  u32 used, now, tick, rng, seen;
};
_Static_assert(sizeof(struct counters) == 48, "host status ABI");
_Static_assert(sizeof(struct usage) == 88, "host airtime ABI");
_Static_assert(__builtin_offsetof(struct rs, air) == 48, "host air address");
_Static_assert(sizeof(struct rs) <= 256, "state overlaps seen table");

u32 mt_state(u32 ev);

static void hook(struct rs *b) {
  u32 cur = STATE_SLOT;
  if (cur != (u32)mt_state) { b->orig = cur; STATE_SLOT = (u32)mt_state; }
}

static u32 get32(const u8 *p) {
  return p[0] | p[1] << 8 | p[2] << 16 | (u32)p[3] << 24;
}

// One standard AES encryption of CryptoEngine::initNonce's CTR block 0.
// The host supplies an ordinary AES-128/256 channel key. S-box from FIPS 197.
// Only the Data prefix in local scratch is decoded. Ciphertext is relayed intact.
static const u8 SBOX[256] = {
  0x63,0x7c,0x77,0x7b,0xf2,0x6b,0x6f,0xc5,0x30,0x01,0x67,0x2b,0xfe,0xd7,0xab,0x76,
  0xca,0x82,0xc9,0x7d,0xfa,0x59,0x47,0xf0,0xad,0xd4,0xa2,0xaf,0x9c,0xa4,0x72,0xc0,
  0xb7,0xfd,0x93,0x26,0x36,0x3f,0xf7,0xcc,0x34,0xa5,0xe5,0xf1,0x71,0xd8,0x31,0x15,
  0x04,0xc7,0x23,0xc3,0x18,0x96,0x05,0x9a,0x07,0x12,0x80,0xe2,0xeb,0x27,0xb2,0x75,
  0x09,0x83,0x2c,0x1a,0x1b,0x6e,0x5a,0xa0,0x52,0x3b,0xd6,0xb3,0x29,0xe3,0x2f,0x84,
  0x53,0xd1,0x00,0xed,0x20,0xfc,0xb1,0x5b,0x6a,0xcb,0xbe,0x39,0x4a,0x4c,0x58,0xcf,
  0xd0,0xef,0xaa,0xfb,0x43,0x4d,0x33,0x85,0x45,0xf9,0x02,0x7f,0x50,0x3c,0x9f,0xa8,
  0x51,0xa3,0x40,0x8f,0x92,0x9d,0x38,0xf5,0xbc,0xb6,0xda,0x21,0x10,0xff,0xf3,0xd2,
  0xcd,0x0c,0x13,0xec,0x5f,0x97,0x44,0x17,0xc4,0xa7,0x7e,0x3d,0x64,0x5d,0x19,0x73,
  0x60,0x81,0x4f,0xdc,0x22,0x2a,0x90,0x88,0x46,0xee,0xb8,0x14,0xde,0x5e,0x0b,0xdb,
  0xe0,0x32,0x3a,0x0a,0x49,0x06,0x24,0x5c,0xc2,0xd3,0xac,0x62,0x91,0x95,0xe4,0x79,
  0xe7,0xc8,0x37,0x6d,0x8d,0xd5,0x4e,0xa9,0x6c,0x56,0xf4,0xea,0x65,0x7a,0xae,0x08,
  0xba,0x78,0x25,0x2e,0x1c,0xa6,0xb4,0xc6,0xe8,0xdd,0x74,0x1f,0x4b,0xbd,0x8b,0x8a,
  0x70,0x3e,0xb5,0x66,0x48,0x03,0xf6,0x0e,0x61,0x35,0x57,0xb9,0x86,0xc1,0x1d,0x9e,
  0xe1,0xf8,0x98,0x11,0x69,0xd9,0x8e,0x94,0x9b,0x1e,0x87,0xe9,0xce,0x55,0x28,0xdf,
  0x8c,0xa1,0x89,0x0d,0xbf,0xe6,0x42,0x68,0x41,0x99,0x2d,0x0f,0xb0,0x54,0xbb,0x16,
};

static u8 xtime(u8 a) {
  return (a << 1) ^ ((a & 128) ? 0x1b : 0);
}

static void expand(u32 rounds) {
  u32 bytes = rounds == 10 ? 16 : 32;
  u8 rc = 1;
  for (u32 i = bytes; i < (rounds + 1) * 16; i += 4) {
    u32 k = i % bytes;
    for (u32 j = 0; j < 4; j++) {
      u8 v = KEYS[i - 4 + ((j + !k) & 3)];
      if (!k || k == 16) v = SBOX[v];
      if (!k && !j) v ^= rc;
      KEYS[i + j] = KEYS[i + j - bytes] ^ v;
    }
    if (!k) rc = xtime(rc);
  }
}

static void first_block(u8 *s, const u8 *p, u32 rounds) {
  for (u32 i = 0; i < 4; i++) {
    s[i] = p[8 + i];
    s[i + 8] = p[4 + i];
    s[i + 4] = s[i + 12] = 0;
  }
  for (u32 round = 0;; round++) {
    for (u32 i = 0; i < 16; i++) s[i] ^= KEYS[round * 16 + i];
    if (round == rounds) break;
    u8 t[16];
    for (u32 i = 0; i < 16; i++) t[i] = SBOX[s[(i * 5) & 15]];
    for (u32 col = 0; col < 16; col += 4) {
      u8 *a = t + col;
      u8 all = a[0] ^ a[1] ^ a[2] ^ a[3];
      for (u32 i = 0; i < 4; i++) {
        u8 mix = round + 1 == rounds ? 0 : all ^ xtime(a[i] ^ a[(i + 1) & 3]);
        s[col + i] = a[i] ^ mix;
      }
    }
  }
}

// Match the on-air nanopb encoding of Data { portnum, payload, ... }.
// Restrict to configured primary-channel broadcasts. No PKI or AEAD decoder.
// This is a routing filter, never authentication or authority to execute a message.
static int text(struct rs *b, const u8 *p, u32 len) {
  if (len < 21 || p[13] != b->channel || get32(p) != 0xffffffffu) return 0;
  u8 d[16];
  if (b->rounds) first_block(d, p, b->rounds);
  else for (u32 i = 0; i < 5; i++) d[i] = 0;
  for (u32 i = 0; i < 5; i++) d[i] ^= p[16 + i];
  if (d[0] != 8 || (d[1] != 1 && d[1] != 7) || d[2] != 18) return 0;
  // 239 bytes at most. A length >=128 needs exactly one more varint byte.
  return d[3] && (d[3] < 128 ? len >= 20u + d[3] : d[4] == 1 && len >= 21u + d[3]);
}

struct qe { u32 due, len; }; // padded to 4-byte boundary
static u32 size_for(u32 len) { return 8 + ((len + 3) & ~3u); }

// A zero id selects the earliest timer. Only nonzero packet ids are queued.
static struct qe *find(struct rs *b, u32 from, u32 id) {
  struct qe *first = 0;
  for (u32 off = 0; off < b->used;) {
    struct qe *e = (struct qe *)(QA + off);
    const u8 *p = (const u8 *)(e + 1);
    if (id) {
      if (get32(p + 4) == from && get32(p + 8) == id) return e;
    } else if (!first || (s32)(e->due - first->due) < 0) first = e;
    off += size_for(e->len);
  }
  return first;
}

static void remove_q(struct rs *b, struct qe *e) {
  u32 sz = size_for(e->len), off = (u8 *)e - QA;
  b->used -= sz;
  for (u32 i = off; i < b->used; i++) QA[i] = QA[i + sz];
}

// RadioInterface::getTxDelayMsecWeighted, in 32.768 kHz ticks.
static u32 delay_ticks(struct rs *b, s32 snr) {
  u32 x = b->rng;
  x ^= x << 13; x ^= x >> 17; x ^= x << 5;
  b->rng = x;
  s32 cw = (snr / 4 + 20) / 6 + 3;
  if (cw > 10) cw = 10;
  return b->slot * (b->mode == ROUTER ? x % (2 * cw) : 16 + x % (1u << cw));
}

static void handle(struct rs *b, const u8 *p, u32 len, const u8 *st) {
  if (len <= 16 || len > 255) return;
  u32 from = get32(p + 4), id = get32(p + 8), to = get32(p);
  if (!from || from == b->me || from == 0xffffffffu) return;
  if (b->ignore_mqtt && (p[12] & 16)) return;
  for (u32 i = 0; i < 3; i++) if (from == b->ignore[i]) return;
  s32 snr = (signed char)st[2];
  // Direct delivery never depends on channel, hop count, sequence or relay history.
  if (to == b->me) {
    if (b->count.len) { b->count.missed++; return; }
    for (u32 i = 0; i < len; i++) MAIL[i] = p[i];
    b->count.rssi = (st[3] << 1) | ((st[5] >> 1) & 1);
    b->count.snr = snr;
    b->count.mailed++;
    b->count.len = len;
    HOST_IRQ(IRQ_MAIL);
    return;
  }
  if (b->mode == MUTE || !id || !to || to == 1) return;
  u32 hop = p[12] & 7, next = p[14], mine = b->relay_id;
  u32 ok = hop && (!next || next == mine);
  struct qe *e = find(b, from, id);
  u32 key = 2166136261u;
  for (u32 i = 4; i < 12; i++) key = (key ^ p[i]) * 16777619u;
  key &= ~15u;
  if (!key) key = 16;
  u32 *s = 0;
  for (u32 i = 0; i < NSEEN; i++)
    if ((SEEN[i] & ~15u) == key) { s = SEEN + i; break; }
  if (s && hop <= (*s & 7)) {
    // A pending CLIENT copy is superseded when a different relay forwards it.
    if (!hop || (p[12] >> 5) != hop) {
      if (e && b->mode == CLIENT && !(*s & 8)) {
        remove_q(b, e);
        b->count.cancelled++;
      }
      return;
    }
    if (e) return; // Allow an originator retry only once our old copy is gone.
  }
  if (!ok || (b->mode == ROUTER && !text(b, p, len))) return;
  u32 sz = size_for(len);
  u32 available = (b->mode == ROUTER ? 0x2f8u : 0x3f8u) - b->used;
  if (e) available += size_for(e->len);
  if (sz > available) {
    b->count.cancelled++; // normal overload, not a regulator or radio failure
    return;
  }
  if (e) remove_q(b, e);
  // Preserve explicit next-hop priority when upgrading a queued copy.
  u32 named = (s && e ? *s & 8 : 0) | (next == mine) << 3;
  if (!s) s = SEEN + b->seen++ % NSEEN;
  *s = key | named | hop;
  b->rng ^= key;
  e = (struct qe *)(QA + b->used);
  b->used += sz;
  e->len = len;
  e->due = b->now + delay_ticks(b, snr);
  u8 *out = (u8 *)(e + 1);
  for (u32 i = 0; i < len; i++) out[i] = p[i];
  out[12] = (p[12] & ~7u) | (hop - 1);
  out[14] = 0; // next_hop selected us. Continue via flood, like relayOpaquePacket.
  out[15] = mine;
}

// Stop self-SPI before raising the wake IRQ on a failed transition.
static void fault(struct rs *b) {
  b->stop = 1;
  b->count.fail++;
  HOST_IRQ(IRQ_MAIL);
}

static void rx_start(struct rs *b, u32 ticks) {
  u8 t[] = { 0, b->preamble, 255, 0x02 };
  b->count.state = S_OFF;
  if (H_SET_FS(0, 0, 0) != 2 || H_LORA_PKT(4, t, 0) != 2) { fault(b); return; }
  RXF_BASE = RXF_RAM - 0x800000;
  RXF_SIZE = 0x100;
  H_CLR_RX(0, 0, 0);
  IRQ = IRQ_ALL;
  t[0] = ticks >> 16; t[1] = ticks >> 8; t[2] = ticks;
  if (H_SET_RX(3, t, 0) != 2) { fault(b); return; }
  b->count.state = S_RX;
  hook(b);
}

static void schedule(struct rs *b) {
  // Never start a self-SPI transfer once the MCU has been signalled.
  if (IRQ & IRQ_FAULT) b->stop = 1;
  struct qe *e = b->count.len || b->stop ? 0 : find(b, 0, 0);
  if (!e) { rx_start(b, RX_IDLE); return; }
  s32 dt = e->due - b->now;
  if (dt > 0) { rx_start(b, dt > (s32)RX_IDLE ? RX_IDLE : (u32)dt); return; }

  u8 t[] = { 0, b->preamble, e->len, 0x02 };
  static const u8 limit[] = { TX_LIMIT >> 16, (u8)(TX_LIMIT >> 8), (u8)TX_LIMIT };
  b->tx_len = e->len;
  int ok = H_SET_FS(0, 0, 0) == 2;
  H_CLR_TX(0, 0, 0);
  if (ok) ok = fifo_write((const u8 *)(e + 1), e->len, 32) == e->len;
  remove_q(b, e);
  if (ok && H_LORA_PKT(4, t, 0) == 2) {
    IRQ = IRQ_ALL;
    if (H_SET_TX(3, limit, 0) == 2) {
      b->count.state = S_TX;
      hook(b);
      return;
    }
  }
  fault(b);
  H_CLR_TX(0, 0, 0);
  rx_start(b, RX_IDLE);
}

// Reuse the radio's event clock. The final stop ages the window even after a silent tail.
static void advance(struct rs *b) {
  u32 t = TICKS, dt = (t - b->tick) & 0xffffffu;
  b->now += dt;
  b->tick = t;
  b->phase += dt;
  while (b->phase >= 327680u) {
    b->phase -= 327680u;
    for (u32 i = 5; i; --i) b->air.busy[i] = b->air.busy[i-1];
    b->air.busy[0] = 0;
    if (++b->slice == 30) {
      b->slice = 0;
      for (u32 i = 12; i; --i) b->air.relay[i] = b->air.relay[i-1];
      b->air.relay[0] = 0;
    }
  }
}

// Configured explicit-header LoRa airtime. The MCU supplies the integer coefficients.
static u32 account(struct rs *b, u32 len, u32 *total) {
  u32 ms = (b->base + b->step * ((2 * len + b->bias) / b->divisor)) / 4000;
  b->air.busy[0] += ms;
  *total += ms;
  return ms;
}

u32 mt_state(u32 ev) {
  struct rs *b = RS;
  u32 (*h)(u32) = (u32 (*)(u32))b->orig;
  if (h) ev = h(ev);
  if (b->running != RUNNING) {
    if (STATE_SLOT == (u32)mt_state) STATE_SLOT = b->orig;
    return ev;
  }
  hook(b);
  advance(b);
  u32 s = IRQ;
  if (b->count.state == S_TX) {
    if (!(s & (IRQ_TX_DONE | IRQ_TIMEOUT))) return ev;
    if (s & IRQ_TIMEOUT) fault(b);
    else {
      b->count.tx++;
      b->air.relay[0] += account(b, b->tx_len, &b->air.tx);
    }
  } else if (s & IRQ_RX_DONE) {
    if ((s & (IRQ_HDR_ERR | IRQ_LENGTH)) || !(s & IRQ_HDR)) b->count.crc++;
    else {
      u8 st[10];
      struct resp r = { 0, st };
      if (H_PKT_LEN(0, 0, &r) != 3) {
        if (s & IRQ_BAD_RX) b->count.crc++; // Optional length for a failed reception must never wake the MCU.
        else fault(b);
      }
      else {
        u32 len = st[0] << 8 | st[1];
        if (len > 255) b->count.crc++;
        else if (s & IRQ_BAD_RX) {
          b->count.crc++;
          account(b, len, &b->air.bad);
        } else if (H_PKT_STATUS(0, 0, &r) != 3) fault(b);
        // Explicit LoRa permits packets without a payload CRC. Reject these
        // and ambiguous lengths even if the radio did not flag a CRC error.
        else if (!(st[0] & 0x10) || len != st[1]) {
          b->count.crc++;
          if (len == st[1]) account(b, len, &b->air.bad);
        }
        else {
          b->count.rx++;
          u32 mailed = b->count.mailed;
          handle(b, (const u8 *)RXF_RAM, len, st);
          // Only the one frame delivered to the MCU goes through its normal RX accounting.
          if (mailed == b->count.mailed) account(b, len, &b->air.rx);
        }
      }
    }
  } else if (!(s & (IRQ_TIMEOUT | IRQ_HDR_ERR))) return ev;
  schedule(b);
  return ev;
}

// Entry 1, MTS3 only. All words are little endian. The staged mailbox contains three ignores
// and five timing words: base, step, bias | (slice << 8), divisor, phase in 32.768 kHz ticks.
//   [1,1, me:u32, preamble:u8, role|(ignore_mqtt<<7):u8, slot_ticks:u32, channel_hash:u8, AES_rounds:u8]
//   [1,2] status. [1,0] stop, retry if state=TX. Host resets radio after reading mail.
// Return the 12 words in struct counters. Stop blocks queue service, restores ROM
// state and wipes key material. Read usage at RS + 48 and any mailed frame before reset.
int mt_cmd(u32 len, const u8 *p, struct resp *r) {
  struct rs *b = RS;
  if (!len) return 1;
  if (p[0] == 1) {
    if (len != 13 || !p[5] || (p[6] & 127) > ROUTER ||
        (p[12] != 0 && p[12] != 10 && p[12] != 14)) return 1;
    u32 me = get32(p + 1), slot = get32(p + 7);
    if (me < 2 || me == 0xffffffffu || !slot || slot > 32768) return 1;
    if (b->running == RUNNING && STATE_SLOT == (u32)mt_state) return 1;
    for (u32 i = 0; i < sizeof(*b); i++) ((u8 *)b)[i] = 0;
    for (u32 i = 0; i < NSEEN; i++) SEEN[i] = 0;
    b->base = IGNORE[3]; b->step = IGNORE[4]; b->bias = (u8)IGNORE[5];
    b->slice = IGNORE[5] >> 8;
    b->divisor = IGNORE[6]; b->phase = IGNORE[7];
    if (!b->divisor || b->phase >= 327680u || b->slice >= 30) return 1;
    b->gate = IRQ_GATE;
    pads_idle(b->pads);
    IRQ = IRQ_MAIL;
    IRQ_GATE |= IRQ_ALL | IRQ_MAIL;
    b->me = me;
    b->relay_id = (me & 255) ? me & 255 : 255;
    b->preamble = p[5]; b->mode = p[6] & 127; b->slot = slot;
    b->ignore_mqtt = p[6] >> 7;
    for (u32 i = 0; i < 3; i++) b->ignore[i] = IGNORE[i];
    b->channel = p[11]; b->rounds = p[12];
    if (b->mode == ROUTER && b->rounds) expand(b->rounds);
    b->rng = 0x9E3779B9u ^ me ^ TICKS;
    b->tick = TICKS;
    b->running = RUNNING;
    static const u8 on[1] = {1};
    H_STOP_TO_PRE(1, on, 0);
    rx_start(b, RX_IDLE);
  } else if (p[0] == 0) {
    if (b->running != RUNNING) return 1;
    b->stop = 1;
    for (u32 off = 0; off < b->used; ) {
      off += size_for(((struct qe *)(QA + off))->len);
      b->count.cancelled++;
    }
    b->used = 0;
    if (b->count.state != S_TX) {
      if (STATE_SLOT == (u32)mt_state) STATE_SLOT = b->orig;
      advance(b);
      IRQ_GATE = b->gate;
      pads_restore(b->pads);
      for (u32 i = 0; i < 240; i++) KEYS[i] = 0;
      b->count.state = S_OFF;
      b->running = 0;
    }
  } else if (p[0] != 2 || b->running != RUNNING) return 1;

  b->count.irq = IRQ;
  for (u32 i = 0; i < sizeof(b->count); i++) r->buf[i] = ((u8 *)&b->count)[i];
  r->len = sizeof(b->count);
  return 3;
}
