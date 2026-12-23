#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-3.0-only
"""Read the LR2021 sleep firmware's application wake statistics over USB.

Install dependencies with python3 -m pip install pyserial meshtastic.
Close other serial clients first. This query uses local heartbeat frames only.
"""

import argparse
import json
import re
import sys
import time

try:
    import serial
    from google.protobuf.message import DecodeError
    from meshtastic.protobuf import mesh_pb2
    from serial.tools import list_ports
except ImportError:
    sys.exit(
        "Install the USB reader dependencies with python3 -m pip install pyserial meshtastic"
    )

SYNC = b"\x94\xc3"
PAGE_BASE = 0x4D545300
FIRST_RECENT = 32
MAX_RECENT = 32


class ReaderError(Exception):
    """The requested report could not be read safely."""


def select_port(requested, ports):
    """Return the port name and whether its TinyUSB CDC endpoint needs DTR."""
    if requested:
        return requested, any(
            p.device == requested and p.vid in (0x239A, 0x2886) for p in ports
        )

    # ESP32-S3 VID:PID 303a:1001 is shared by unrelated boards. Never guess which one is the 1W2.
    candidates = [
        p for p in ports if (p.vid, p.pid) in ((0x239A, 0x8029), (0x303A, 0x1001))
    ]
    if len(candidates) == 1:
        p = candidates[0]
        if p.vid == 0x239A and "X1-BOOT" in (p.description or ""):
            return p.device, True
    names = ", ".join(p.device for p in candidates) or "none"
    raise ReaderError(f"Choose the node with --port PORT. Candidate ports: {names}")


class MacUSBSerialJTAG(serial.Serial):
    """Keep the ESP32-S3 USB control lines untouched when opening from macOS."""

    # pyserial normally applies DTR then RTS. The intermediate state resets the ESP32-S3.
    def _update_dtr_state(self):
        pass

    def _update_rts_state(self):
        pass


def open_port(name, dtr):
    """Open the link without a reset or a bootloader request."""
    native = sys.platform == "darwin" and not dtr
    driver = MacUSBSerialJTAG if native else serial.Serial
    link = driver(
        port=None, baudrate=115200, timeout=0.05, write_timeout=1, exclusive=True
    )
    if not native:
        link.rts = False
        link.dtr = dtr  # nRF52 TinyUSB needs DTR.
    link.port = name
    link.open()
    if native:
        import termios

        try:
            attrs = termios.tcgetattr(link.fileno())
            attrs[2] &= ~termios.HUPCL
            termios.tcsetattr(link.fileno(), termios.TCSANOW, attrs)
        except termios.error as exc:
            link.close()
            raise ReaderError(f"Cannot set USB line flags on {name}") from exc
    return link


def frame_request(page):
    """Encode one local diagnostic query. Nonce 1 is a separate over-the-air NodeInfo command."""
    if not 0 <= page < FIRST_RECENT + MAX_RECENT:
        raise ValueError("Invalid wake report page")
    request = mesh_pb2.ToRadio()
    request.heartbeat.nonce = PAGE_BASE | page
    payload = request.SerializeToString()
    return SYNC + len(payload).to_bytes(2, "big") + payload


def frames(buffer):
    """Extract complete Meshtastic frames, retaining partial bytes for the next serial read."""
    while len(buffer) >= 4:
        start = buffer.find(SYNC)
        if start < 0:
            del buffer[:-1]
            return
        del buffer[:start]
        if len(buffer) < 4:
            return
        size = int.from_bytes(buffer[2:4], "big")
        if not 0 < size <= 512:
            del buffer[:2]
            continue
        if len(buffer) < 4 + size:
            return
        payload = bytes(buffer[4 : 4 + size])
        del buffer[: 4 + size]
        yield payload


def parse_page(payload, page):
    """Ignore unrelated traffic and reject malformed or incomplete diagnostic records."""
    response = mesh_pb2.FromRadio()
    try:
        response.ParseFromString(payload)
    except DecodeError:
        return None
    record = response.log_record
    tokens = record.message.split()
    if record.source != "MTS2" or tokens[:2] != ["MTS2", str(page)]:
        return None

    fields = {}
    for token in tokens[2:]:
        key, _, value = token.partition("=")
        if not key or key in fields:
            return None
        if key == "reason" and re.fullmatch(r"[A-Za-z0-9_.+-]+", value):
            fields[key] = value
        elif key != "reason" and re.fullmatch(r"[0-9]{1,20}", value):
            fields[key] = int(value)
        else:
            return None

    if page == 0:
        required = (
            "wakes",
            "sleep_us",
            "awake_us",
            "max_us",
            "causes",
            "recent",
            "uptime_us",
        )
    elif page == 31:
        required = ("uptime_us", "db_pending", "db_last_ms", "db_save_us", "db_saves")
    elif page < FIRST_RECENT:
        required = ("reason", "count", "awake_us", "max_us")
    else:
        required = ("seq", "at_us", "reason", "sleep_us", "awake_us")
    return fields if all(k in fields for k in required) else None


def read_page(link, page):
    packet = frame_request(page)
    for _ in range(3):
        if link.write(packet) != len(packet):
            raise ReaderError("Short write to the serial port")
        deadline = time.monotonic() + 1.5
        buffer = bytearray()
        while time.monotonic() < deadline:
            buffer.extend(link.read(max(1, min(link.in_waiting, 512))))
            for payload in frames(buffer):
                fields = parse_page(payload, page)
                if fields is not None:
                    return fields
    raise ReaderError(
        f"No valid response to page {page}. Check the wake-enabled firmware, serial access, "
        "and USB connection. On a sleeping 1W2, press the button once and retry."
    )


def read_report(link):
    summary = read_page(link, 0)
    if summary["causes"] >= FIRST_RECENT or summary["recent"] > MAX_RECENT:
        raise ReaderError("Unexpected page count in the wake report")
    causes = [read_page(link, i + 1) for i in range(summary["causes"])]
    recent = [read_page(link, FIRST_RECENT + i) for i in range(summary["recent"])]
    # Powered time before and after the experiment must not dilute its duty cycle.
    observed = summary["sleep_us"] + summary["awake_us"]
    return {
        "summary": summary,
        "wakes_per_hour": (
            summary["wakes"] * 3_600_000_000 / observed if observed else None
        ),
        "awake_percent": 100 * summary["awake_us"] / observed if observed else None,
        "causes": causes,
        "recent": recent,
    }


def duration(us):
    hours, rem = divmod(us, 3_600_000_000)
    minutes, rem = divmod(rem, 60_000_000)
    return f"{hours:d}:{minutes:02d}:{rem / 1e6:09.6f}"


def format_report(report):
    s = report["summary"]
    lines = [
        f"LR2021 application wakes since boot: {s['wakes']}     Uptime: {duration(s['uptime_us'])}",
        f"Sleep: {duration(s['sleep_us'])}     Awake: {duration(s['awake_us'])}     Longest wake: {s['max_us'] / 1000:,.3f} ms",
    ]
    if report["wakes_per_hour"] is None:
        lines.append("No measured sleep or wake intervals yet.")
    else:
        lines.append(
            f"Tracked intervals: {report['wakes_per_hour']:.2f} wakes/hour, {report['awake_percent']:.4f}% awake"
        )
    diagnostics = (
        ("sessions", "Radio arms"),
        ("relays", "Relays"),
        ("errors", "Errors"),
        ("air_errors", "Skipped airtime reports"),
        ("offload_ms", "Imported airtime ms"),
    )
    counters = [f"{label}: {s[key]}" for key, label in diagnostics if key in s]
    if counters:
        lines.append("     ".join(counters))
    if all(k in s for k in ("ch_ppm", "mean_ppm", "tx_ppm")):
        lines.append(
            f"Channel 60 s {s['ch_ppm']/10000:.4f}%     "
            f"Channel since boot {s['mean_ppm']/10000:.4f}%     "
            f"TX last hour {s['tx_ppm']/10000:.4f}%"
        )
    peripherals = (
        ("gps_uart", "GPS UART"),
        ("gps_en", "GPS main"),
        ("gps_vrtc", "GPS backup"),
        ("drv_en", "Haptics"),
        ("sensors", "Sensors"),
        ("twim", "I2C"),
    )
    state = [
        f"{name} {'on' if s[key] else 'off'}" for key, name in peripherals if key in s
    ]
    if state:
        lines.append("Current X1 state     " + "     ".join(state))
        if s.get("continuous"):
            lines.append("Another I2C client requires continuous power.")
    if report["causes"]:
        lines += [
            "",
            f"{'Reason':<22} {'Wakes':>8} {'Total ms':>14} {'Mean ms':>12} {'Max ms':>12}",
        ]
        for c in report["causes"]:
            total = c["awake_us"] / 1000
            mean = total / c["count"] if c["count"] else 0
            lines.append(
                f"{c['reason']:<22} {c['count']:8d} {total:14,.3f} {mean:12,.3f} {c['max_us'] / 1000:12,.3f}"
            )
    if report["recent"]:
        lines += [
            "",
            "Recent wakes, newest first",
            f"{'Seq':>8} {'Uptime at wake':>18}  {'Reason':<22} {'Prior sleep s':>14} {'Awake ms':>12}",
        ]
        for r in report["recent"]:
            lines.append(
                f"{r['seq']:8d} {duration(r['at_us']):>18}  {r['reason']:<22} {r['sleep_us'] / 1e6:14.6f} {r['awake_us'] / 1000:12,.3f}"
            )
            if all(
                k in r
                for k in (
                    "db_us",
                    "tasks_us",
                    "power_us",
                    "adc_us",
                    "radio_us",
                    "board_us",
                )
            ):
                lines.append(
                    f"         Deferred NodeDB {r['db_us']/1000:.3f} ms   Board {r['board_us']/1000:.3f} ms   "
                    f"Radio/power state {r['radio_us']/1000:.3f} ms   Tasks {r['tasks_us']/1000:.3f} ms"
                )
                lines.append(
                    f"         Within tasks    Power {r['power_us']/1000:.3f} ms   ADC {r['adc_us']/1000:.3f} ms"
                )
    return "\n".join(lines)


def main(argv=None):
    parser = argparse.ArgumentParser(
        description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter
    )
    parser.add_argument(
        "--port",
        help="Local serial port, e.g. /dev/cu.usbmodem101, /dev/ttyACM0 or COM4",
    )
    parser.add_argument(
        "--json",
        action="store_true",
        help="Preserve microsecond fields and include calculated rates",
    )
    args = parser.parse_args(argv)
    try:
        name, dtr = select_port(args.port, list_ports.comports())
        with open_port(name, dtr) as link:
            report = read_report(link)
    except (OSError, ReaderError, ValueError) as exc:
        parser.exit(1, f"Wake report failed: {exc}\n")
    print(json.dumps(report, indent=2) if args.json else format_report(report))


if __name__ == "__main__":
    main()
