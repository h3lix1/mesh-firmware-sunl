# SPDX-License-Identifier: GPL-3.0-only
"""Run with python3 -m unittest tools.test_lr2021_reader. Uses simulated serial traffic only."""

import contextlib
import io
import json
import unittest
from types import SimpleNamespace
from unittest.mock import patch

if __package__:
    from . import lr2021_wakes as reader
else:
    import lr2021_wakes as reader


def frame(page, data, source="MTS2"):
    msg = reader.mesh_pb2.FromRadio()
    msg.log_record.source = source
    msg.log_record.message = f"MTS2 {page} {data}"
    payload = msg.SerializeToString()
    return b"\x94\xc3" + len(payload).to_bytes(2, "big") + payload


SUMMARY = "wakes=2 sleep_us=3599998500 awake_us=1500 max_us=1000 causes=2 recent=2 uptime_us=9000000000"
REPORT = [
    frame(0, SUMMARY + " sessions=6 errors=1 relays=45 unknown=7"),
    frame(1, "reason=radio count=1 awake_us=1000 max_us=1000"),
    frame(2, "reason=timer count=1 awake_us=500 max_us=500"),
    frame(32, "seq=2 at_us=4500000000 reason=radio sleep_us=1599998500 awake_us=1000"),
    frame(33, "seq=1 at_us=2900000000 reason=timer sleep_us=2000000000 awake_us=500"),
]
X1 = SimpleNamespace(
    device="/dev/mockx1", vid=0x239A, pid=0x8029, description="X1-BOOT"
)
S3 = SimpleNamespace(
    device="/dev/mockesp",
    vid=0x303A,
    pid=0x1001,
    description="USB JTAG/serial debug unit",
)


class SerialStub:
    def __init__(self, responses):
        self.responses = iter(responses)
        self.buf = bytearray()
        self.pages = []

    def write(self, data):
        request = reader.mesh_pb2.ToRadio.FromString(data[4:])
        nonce = request.heartbeat.nonce
        assert request.WhichOneof("payload_variant") == "heartbeat"
        assert nonce != 1 and nonce >> 8 == 0x4D5453
        assert (
            data[:2] == b"\x94\xc3"
            and int.from_bytes(data[2:4], "big") == len(data) - 4
        )
        self.pages.append(nonce & 255)
        self.buf.extend(next(self.responses))
        return len(data)

    @property
    def in_waiting(self):
        return min(7, len(self.buf))

    def read(self, n):
        part = self.buf[:n]
        del self.buf[:n]
        return bytes(part)


class WakeReaderTests(unittest.TestCase):
    def test_heartbeat_only_and_metrics(self):
        link = SerialStub(REPORT)
        stats = reader.read_report(link)
        self.assertEqual(link.pages, [0, 1, 2, 32, 33])
        self.assertEqual(stats["wakes_per_hour"], 2.0)
        self.assertAlmostEqual(stats["awake_percent"], 1500 * 100 / 3_600_000_000)
        self.assertEqual(stats["summary"]["unknown"], 7)
        self.assertEqual(stats["recent"][0]["at_us"], 4_500_000_000)
        text = reader.format_report(stats)
        self.assertIn("Radio arms: 6", text)
        self.assertIn("Relays: 45", text)
        self.assertIn("Errors: 1", text)
        self.assertIn("0.500", text)
        self.assertNotIn("Channel since boot", text)
        stats["summary"].update(ch_ppm=105700, mean_ppm=42005, tx_ppm=10, air_errors=1)
        text = reader.format_report(stats)
        self.assertIn("Channel 60 s 10.5700%", text)
        self.assertIn("Channel since boot 4.2005%", text)
        self.assertIn("TX last hour 0.0010%", text)
        self.assertIn("Skipped airtime reports: 1", text)
        self.assertEqual(reader.frame_request(0).hex(), "94c300083a060880a6d1ea04")
        self.assertRaises(ValueError, reader.frame_request, 64)

    def test_x1_timing_fields(self):
        data = "uptime_us=60000000 db_pending=1 db_last_ms=50000 db_save_us=1234 db_saves=2"
        self.assertEqual(reader.parse_page(frame(31, data)[4:], 31)["db_pending"], 1)
        stats = reader.read_report(SerialStub(REPORT))
        stats["recent"][0].update(
            db_us=1712000,
            tasks_us=12110,
            power_us=11500,
            adc_us=10030,
            radio_us=32,
            board_us=85,
        )
        report = reader.format_report(stats)
        self.assertIn("Deferred NodeDB 1712.000 ms", report)
        self.assertIn("ADC 10.030 ms", report)

    def test_split_frames_resynchronize_after_invalid_or_unrelated_data(self):
        data = b"Boot\r\n\x94\xc3\xff\xff\x94\xc3\0\1\xff"
        data += frame(0, SUMMARY, "Other") + frame(1, SUMMARY)
        data += frame(0, SUMMARY + " wakes=42") + frame(0, "wakes=unavailable")
        self.assertEqual(
            reader.read_page(SerialStub([data + REPORT[0]]), 0)["wakes"], 2
        )

    def test_limits_and_empty_report(self):
        for malformed in (
            SUMMARY.replace("causes=2", "causes=32"),
            SUMMARY.replace("recent=2", "recent=33"),
        ):
            with self.assertRaises(reader.ReaderError):
                reader.read_report(SerialStub([frame(0, malformed)]))
        empty = frame(
            0, "wakes=0 sleep_us=0 awake_us=0 max_us=0 causes=0 recent=0 uptime_us=123"
        )
        stats = reader.read_report(SerialStub([empty]))
        self.assertIsNone(stats["wakes_per_hour"])
        self.assertIsNone(stats["awake_percent"])
        self.assertIn("No measured", reader.format_report(stats))

    def test_retries_and_timeout(self):
        with patch.object(reader.time, "monotonic", side_effect=range(1000)):
            link = SerialStub([b"", b"", b""])
            with self.assertRaises(reader.ReaderError):
                reader.read_page(link, 4)
            self.assertEqual(link.pages, [4, 4, 4])
        with patch.object(reader.time, "monotonic", side_effect=[0, 2] + [3] * 100):
            link = SerialStub([b"", REPORT[0]])
            self.assertEqual(reader.read_page(link, 0)["wakes"], 2)
            self.assertEqual(link.pages, [0, 0])

    def test_port_safety(self):
        self.assertEqual(reader.select_port(None, [X1]), (X1.device, True))
        self.assertEqual(reader.select_port(S3.device, [X1, S3]), (S3.device, False))
        for candidates in ([], [X1, S3], [S3]):
            with self.assertRaises(reader.ReaderError):
                reader.select_port(None, candidates)
        for board in (X1, S3):
            with patch.object(reader.sys, "platform", "linux"), patch.object(
                reader.serial, "Serial"
            ) as factory:
                link = factory.return_value
                before_open = []
                link.open.side_effect = lambda: before_open.append(
                    (link.port, link.rts, link.dtr)
                )
                reader.open_port(*reader.select_port(board.device, [board]))
                self.assertEqual(before_open, [(board.device, False, board is X1)])
                self.assertIsNone(factory.call_args.kwargs["port"])
                self.assertEqual(factory.call_args.kwargs["baudrate"], 115200)

    @unittest.skipUnless(reader.sys.platform == "darwin", "macOS native USB")
    def test_mac_read_avoids_reset(self):
        import termios

        attrs = [0, 0, termios.HUPCL | termios.CLOCAL, 0, 0, 0, []]
        with patch.object(reader, "MacUSBSerialJTAG") as driver, patch.object(
            termios, "tcgetattr", return_value=attrs
        ), patch.object(termios, "tcsetattr") as setattrs:
            link = reader.open_port(S3.device, False)
            self.assertEqual(link.port, S3.device)
            self.assertNotIn("rts", vars(link))
            self.assertNotIn("dtr", vars(link))
            self.assertEqual(attrs[2], termios.CLOCAL)
            setattrs.assert_called_once_with(link.fileno(), termios.TCSANOW, attrs)
        with patch.object(reader.serial, "Serial") as driver:
            self.assertIs(reader.open_port(X1.device, True), driver.return_value)
            self.assertTrue(driver.return_value.dtr)

    def test_json_cli(self):
        output = io.StringIO()
        with patch.object(
            reader.list_ports, "comports", return_value=[X1]
        ), patch.object(
            reader, "open_port", return_value=contextlib.nullcontext(SerialStub(REPORT))
        ), contextlib.redirect_stdout(
            output
        ):
            reader.main(["--json"])
        self.assertEqual(json.loads(output.getvalue())["summary"]["sessions"], 6)


if __name__ == "__main__":
    unittest.main()
