<div align="center" markdown="1">

<img src=".github/meshtastic_logo.png" alt="Meshtastic Logo" width="80"/>
<h1>Meshtastic Firmware</h1>

![GitHub release downloads](https://img.shields.io/github/downloads/meshtastic/firmware/total)
[![CI](https://img.shields.io/github/actions/workflow/status/meshtastic/firmware/main_matrix.yml?branch=master&label=actions&logo=github&color=yellow)](https://github.com/meshtastic/firmware/actions/workflows/ci.yml)
[![CLA assistant](https://cla-assistant.io/readme/badge/meshtastic/firmware)](https://cla-assistant.io/meshtastic/firmware)
[![Fiscal Contributors](https://opencollective.com/meshtastic/tiers/badge.svg?label=Fiscal%20Contributors&color=deeppink)](https://opencollective.com/meshtastic/)
[![Vercel](https://img.shields.io/static/v1?label=Powered%20by&message=Vercel&style=flat&logo=vercel&color=000000)](https://vercel.com?utm_source=meshtastic&utm_campaign=oss)
[![MemBrowse](https://membrowse.com/badge.svg)](https://membrowse.com/public/meshtastic/firmware)

<a href="https://trendshift.io/repositories/5524" target="_blank"><img src="https://trendshift.io/api/badge/repositories/5524" alt="meshtastic%2Ffirmware | Trendshift" style="width: 250px; height: 55px;" width="250" height="55"/></a>

</div>

</div>

<div align="center">
	<a href="https://meshtastic.org">Website</a>
	-
	<a href="https://meshtastic.org/docs/">Documentation</a>
</div>

## LR2021 sleep offload and USB wake report

This experimental branch lets the LR2021 listen for directed packets and handle selected relays while the host MCU sleeps. It is based on [Meshtastic develop at 47d0fdd](https://github.com/meshtastic/firmware/commit/47d0fddd76c4ffe31c574ffbef4a4f8025e97032).

**Credit to [Alex Beal (@beala)](https://github.com/beala)** for demonstrating [how to run a node on the LR2021 itself](https://beala.substack.com/p/your-node-doesnt-need-a-microcontroller). His [custom PRAM work, ARC toolchain and self-SPI transmitter](https://github.com/beala/lr2021-re) and [original on-chip Meshtastic CLIENT implementation](https://github.com/beala/lr2021-re/commit/2a59dc6e0695a4a837aaf8a736265512a3dca5fe) made this possible. Beal credits [SAMS0N1TE](https://github.com/SAMS0N1TE/lr2021-sdr) for the earlier discovery of the hidden capture engine. The [adapted Meshtastic radio program](firmware/pram/meshtastic/mt_sleep.c) is GPL-3.0-only. Beal's [MIT notice](firmware/pram/LICENSE.MIT) accompanies the SPI and linker sources.

### Which devices use it?

Only the following two build environments define `LR2021_SLEEP_OFFLOAD`. **The MCU loads the custom LR2021 program only when `power.is_power_saving` is enabled and the device is ready to sleep.** Turning the setting off returns reception and forwarding to Meshtastic. The radio patch lives in volatile RAM. The MCU reloads it as needed.

| Hardware                                            | PlatformIO environment                                                     | Power behavior                                                                       |
| --------------------------------------------------- | -------------------------------------------------------------------------- | ------------------------------------------------------------------------------------ |
| Seeed SenseCAP MeshTracker X1, nRF52840             | [seeed_mesh_tracker_X1](variants/nrf52840/seeed_mesh_tracker_X1/variant.h) | Interruptible idle, USB VBUS wake, green awake indicator, up to +22 dBm chip drive   |
| LilyGO T-Beam 1W LR2021, ESP32-S3, XY16E3AXP33 only | [t-beam-1w](variants/esp32s3/t-beam-1w/variant.h)                          | Light sleep, PA switched by DIO8, +16 dBm chip-drive cap after board gain correction |

These are dedicated trial images. The T-Beam build reserves SPI for the radio, disables the SD slot and omits SX1262/LR1121 detection. Both builds disable the concurrent RX readout task. Both boards define `LR2021_HAS_DCDC` for SIMO by default, independently of power saving. Set it to 0 for a board without the required inductor. A detected PA or radio fault triggers recovery on LDO. Repeated faults on LDO inhibit autonomous relays. Keep the 1W2 below +16 dBm chip drive for margin. In an earlier short test +16 passed and +17 tripped PA protection. Meshtastic's requested TX power includes a board gain allowance. The chip setting alone cannot establish antenna output.

### Recommended first test

1. Select your local region and match the preset and channel on a second node. For a US Medium Fast mesh use `US`, `MEDIUM_FAST` and the automatic slot. Check the antenna connection before transmitting.
2. Start with `device.role = CLIENT_MUTE`, `power.is_power_saving = true`, Bluetooth enabled and `power.min_wake_secs = 60`.
3. For a battery baseline, disable GPS and unnecessary sensors. Enable device telemetry with a 10,800-second interval and set NodeInfo to 10,800 seconds. Leave Wi-Fi and the ESP32 packet counter off. Meshtastic may delay a scheduled transmission when the channel is busy.
4. Unplug USB, disconnect Bluetooth and let the pairing window expire. Try a directed request from the second node. Press the button to reopen the Bluetooth window. On the X1, green follows application wake time, including pairing and USB. Use `device.led_heartbeat_disabled = true` to switch off the diagnostic during current measurements.
5. Reconnect USB and read the report **before rebooting**. The battery-powered 1W2 can detect a USB data host only while awake. If the port does not appear, unplug USB, briefly press BOOT on battery and reconnect during the pairing window.

### Read wake statistics

Close other serial clients. Install Python dependencies once, then run the [USB reader](tools/lr2021_wakes.py) from this checkout. A single X1 can be detected automatically. For the 1W2, specify its serial port.

```sh
python3 -m pip install pyserial meshtastic
python3 tools/lr2021_wakes.py
python3 tools/lr2021_wakes.py --port /dev/ttyACM0 --json > wakes.json
```

The report shows count, wakes per hour, awake percentage, total and longest awake time, a breakdown by reason and the newest 32 events. Each event gives uptime at wake, preceding wait and awake duration. Totals accumulate in RAM across USB reads until reboot or power loss. The wake counters themselves cause no flash writes. Reading uses local, framed USB requests without broadcasting a packet or changing any settings.

Timing starts at the first successful offload wait. A wake ends at the next such wait or USB reconnection. Boot and time spent reading on USB are excluded. A button's pairing window and time with a connected phone on battery count as awake. These are application windows. Short RTOS interrupts that resume the same wait are invisible. A timer label identifies the selected scheduler deadline and does not prove a packet was sent. A direct wake means a frame addressed to the node reached the mailbox. Meshtastic still verifies it. The radio arm, error and relay counters help diagnose a trial with few or no wakes.

### How the handoff works

The [host driver](src/mesh/LR2021Offload.cpp) verifies ROM 1.24 and the 4,088-byte image, applies current radio settings and passes the node ID, role and filters to the LR2021. It releases the SPI lines so the radio can write its own TX FIFO. The full 32-bit destination is visible in the Meshtastic header. A match raises a mailbox IRQ and wakes the host. The MCU retrieves the original frame with signal metadata and returns it to the normal decode, authentication and ACK paths. Local telemetry, position and NodeInfo use the ordinary scheduler. Pending TX and reliable ACK work keep the host available. Role, node, channel and modem changes take effect on the next handoff.

| Role        | Forwarding during offload                                                                                                                                                                             |
| ----------- | ----------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------- |
| CLIENT_MUTE | No relays. Wake for direct traffic.                                                                                                                                                                   |
| CLIENT      | Header-based managed flooding with SNR backoff, hop and next-hop checks, duplicate cancellation and upgrades.                                                                                         |
| ROUTER      | Primary-channel text or compressed-text broadcasts only. Skip position, telemetry, NodeInfo and opaque traffic. The awake router also gates forwarding to decoded text while power saving is enabled. |

The port number is inside the payload. For ROUTER the radio temporarily holds the primary channel's symmetric key in RAM and reads the first AES-CTR block to recognize canonical text prefixes. The key crosses SPI and is wiped on stop. The private node identity stays on the MCU. Filtering cannot authenticate a payload. AEAD channels and other nodes' private DMs cannot be classified. Use CLIENT_MUTE if the extra exposure is unacceptable. Broadcast NodeInfo alone does not wake the host or refresh the NodeDB.

The trial covers 863-928 MHz and presets with full-frame airtime up to 9 seconds. Region duty limits below 100%, strict signatures, licensed mode, disabled TX and unsupported rebroadcast filters inhibit autonomous forwarding. The single-frame mailbox can miss closely spaced packets. Handoffs cancel unsent relays and reset the 64-entry duplicate history. This is a proof of concept, with no full on-chip airtime ledger, route history or per-transmission CAD.

[Power management](src/power/LR2021Power.cpp) defers idle LED, airtime and cache maintenance to existing wakes. During active offload, both boards check a healthy battery every five minutes. The standard 20-second interval returns when the host resumes, the battery reaches 20% or less, the raw voltage reaches the 20% point on its voltage curve, or a reading is unavailable. Power interrupts can request an immediate check. A telemetry transmission or reply refreshes a deferred reading once it is 20 seconds old. The idle limit and battery check share one five-minute deadline. The application watchdog remains at 90 seconds of active operation. The 1W2 limits waits to 30 seconds when it keeps the GPS UART awake. Actual reports, active GPS acquisition, alerts and button, USB or radio events can shorten that interval. Measure battery current with USB disconnected.

On the X1, disabling GPS leaves the receiver's backup supply on and releases the GPS UART. A vibration alert starts the driver on demand. The SPA06 measures temperature and pressure on request. Once the startup scan, sensor reads and vibration alerts finish, the board releases the I²C pins and turns off the sensor rail. A continuous bus client, configured INA battery monitor or an air-quality rescan can keep that rail on. The USB wake reader shows current peripheral enable states alongside the wake history.

### Channel utilization while asleep

The radio estimates busy time from packet lengths and the configured modem, including duplicate and ignored frames, failed receptions with a usable length, and completed relays. It rolls six 10-second buckets forward on existing radio events. The host imports the buckets and session totals once, after the radio stops, before a scheduled broadcast checks congestion. The direct frame in the mailbox follows the usual receive path and counts once. No new timer, MCU interrupt or telemetry packet is needed.

Standard device telemetry still carries the roughly one-minute channel estimate. The USB wake reader also shows channel utilization since boot, estimated TX utilization over the last hour and skipped airtime reports. The average includes ordinary host traffic and completed radio sessions. Relay TX is stored in five-minute groups and can expire up to four minutes late. Raw hourly histories charge session totals at handoff. A failed handoff, a frame without a trustworthy length, or a signal the radio cannot detect may be absent from the estimate. These are packet airtime estimates, not an RF energy survey.

### Battery trial and wake measurements

The X1 long run started on 23 December 2026 at 09:13 UTC. The node runs local build `2.8.4.7695caf` ([matching source](https://github.com/h3lix1/mesh-firmware-sunl/commit/b315b4bab97131143ea56995e7e9619d5646f9ad)) in `CLIENT_MUTE` on US Medium Fast with power saving, SIMO, +22 dBm chip drive, RX boost level 7, GPS disabled and three-hour device telemetry. The last reading on USB was 4.383 V. The first battery-powered MQTT reading establishes the voltage baseline. For comparisons, record elapsed time between the same resting voltages and flag gaps, restarts and charging. Long-run results are pending.

**A deferred NodeDB save took 1,603.730 ms of a 1,603.790 ms wake.** A wake label identifies what woke the node. The [main loop](src/main.cpp) also checks [pending node database writes](src/mesh/NodeDB.cpp) before scheduled tasks. A change made during the one-minute save cooldown can remain pending until the next wake. This can make a battery or USB wake look slow even when the battery measurement itself is quick.

| X1 wake                           | Application awake | Deferred NodeDB save | Divider and ADC |
| --------------------------------- | ----------------: | -------------------: | --------------: |
| First five-minute battery sample  |         10.803 ms |                    0 |       10.010 ms |
| Second five-minute battery sample |         10.712 ms |                    0 |       10.041 ms |
| USB reconnect, no save pending    |         10.498 ms |                    0 |       10.102 ms |
| USB reconnect, save pending       |      1,603.790 ms |         1,603.730 ms |               0 |

With no save pending, the X1 recorded two consecutive waits of approximately 300 seconds. A separate 0.244 ms scheduler return just before the second measurement performed no conversion. With a save pending, reconnecting after 103.5 seconds reproduced the long wake before the next battery deadline. The original 1.736 s battery wake predated the detailed timing build, so its exact breakdown is unknown. Elapsed time includes I/O waits and does not establish energy use.

The X1 build enables `X1_WAKE_TIMING`. Run the [USB reader](tools/lr2021_wakes.py) with `--json` before resetting. Each recent event records `db_us`, `db_attempts`, `db_saved`, `tasks_us`, `power_us` and `adc_us`. The scheduler total includes the power task, and a battery reading within that task also counts toward ADC time. Adding all three would count the same work more than once.

**Other bench results**

- The X1 imported 10.146 seconds of radio airtime over 382.665 seconds of tracked time in one offload session with no radio or import errors. The application slept for 99.54% of that interval.
- At idle on USB, X1 control registers showed GPS main power, GPS UART, haptics, the sensor rail and I²C off. GPS backup stayed on. Five loaded and unloaded ADC measurements gave an estimated 197 kΩ total divider resistance. At 4.08 V the divider alone would draw about 21 µA, or 0.50 mAh/day. This estimate assumes equal resistors and the nominal 13 kΩ internal pull-down. Whole-device savings remain unmeasured.
- On the 1W2, deferring idle UDP polling increased the median application wait from 20.1 ms to about 20 seconds. The 1W2 later received the five-minute battery sampling build. The combined idle deadline and airtime changes were tested offline only on that board. Detailed wake phase timing is specific to the X1.

### Build and test this branch

Use PlatformIO Core 6.2.0 or later and a C11/C++20 host compiler for the tests. The tested 1W2 has octal PSRAM. Use a clean build if switching between ESP32-S3 boards, and check that its linker map contains `esp_psram_impl_octal.c.o`. A stale quad-PSRAM build failed to boot on the 1W2.

```sh
git submodule update --init protobufs
pio run -e seeed_mesh_tracker_X1
pio run -e t-beam-1w
python3 -m unittest discover -s tools -p 'test_mt*.py' -v
python3 -m unittest tools.test_lr2021_reader -v
```

The MCU builds include the checked-in [radio image](src/mesh/LR2021SleepImage.h). Only changes to the radio program need the patched ARC compiler. Follow the pinned compiler recipe in [build_mt_sleep.sh](firmware/pram/meshtastic/build_mt_sleep.sh), run that script, then run `python3 tools/mt_sleep_header.py` from the repository root before rebuilding. The simulations exercise routing, wake policy and accounting. They cannot measure RF performance or battery life.

## Overview

This repository contains the official device firmware for Meshtastic, an open-source LoRa mesh networking project designed for long-range, low-power communication without relying on internet or cellular infrastructure. The firmware supports various hardware platforms, including ESP32, nRF52, RP2040/RP2350, and Linux-based devices.

Meshtastic enables text messaging, location sharing, and telemetry over a decentralized mesh network, making it ideal for outdoor adventures, emergency preparedness, and remote operations.

### Get Started

- 🔧 **[Building Instructions](https://meshtastic.org/docs/development/firmware/build)** - Learn how to compile the firmware from source.
- ⚡ **[Flashing Instructions](https://meshtastic.org/docs/getting-started/flashing-firmware/)** - Install or update the firmware on your device.

Join our community and help improve Meshtastic! 🚀

## Stats

![Alt](https://repobeats.axiom.co/api/embed/8025e56c482ec63541593cc5bd322c19d5c0bdcf.svg "Repobeats analytics image")
