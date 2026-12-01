"""Tests for the host tool's parsing, fitting and links. No board, serial port
or Bluetooth needed, and no bleak: the links run over fake transports."""

import asyncio
import contextlib
import csv
import io
import os
import queue
import subprocess
import sys
import tempfile
import termios
import types
import unittest
from unittest import mock

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))

import tumbller  # noqa: E402


class ParseReport(unittest.TestCase):
    LINE = ("M=2 a=1 t=-153 t0=1725 w=87 s=92 y=-14 u=-1200,1350 p=-4012,3990 "
            "b=7612 f=0 e=0 us=1510 o=0 x=4 d=352 ir=6,0 le=3")

    def test_reads_every_field(self):
        report = tumbller.parse_report(self.LINE)
        self.assertEqual(report["mode"], 2)
        self.assertEqual(report["armed"], 1)
        self.assertEqual(report["tilt_cdeg"], -153)
        self.assertEqual(report["trim_cdeg"], 1725)
        self.assertEqual(report["wheel_crad_s"], 87)
        self.assertEqual(report["target_crad_s"], 92)
        self.assertEqual(report["yaw_crad_s"], -14)
        self.assertEqual((report["left_mv"], report["right_mv"]), (-1200, 1350))
        self.assertEqual((report["left_mrad"], report["right_mrad"]), (-4012, 3990))
        self.assertEqual(report["battery_mv"], 7612)
        self.assertEqual(report["loop_us"], 1510)
        self.assertEqual(report["wander"], 4)
        self.assertEqual(report["distance_mm"], 352)
        self.assertEqual((report["ir_left_hits"], report["ir_right_hits"]), (6, 0))
        self.assertEqual(report["rejected_lines"], 3)
        self.assertEqual(set(report), set(tumbller.FIELDS))

    def test_tolerates_line_endings(self):
        self.assertIsNotNone(tumbller.parse_report(self.LINE + "\r\n"))

    def test_ignores_other_lines(self):
        for line in ("ok", "err battery", "tumbller imu=ok", "", self.LINE[:40],
                     self.LINE + " extra", self.LINE.rsplit(" le=", 1)[0]):
            self.assertIsNone(tumbller.parse_report(line), line)


class WithChecksum(unittest.TestCase):
    """The checksum the firmware checks (core/line.h, sim/test_line.c)."""

    def test_known_lines(self):
        self.assertEqual(tumbller.with_checksum("h"), b"h*68\n")  # 'h' is 0x68
        self.assertEqual(tumbller.with_checksum("b 30"), b"b 30*41\n")
        self.assertEqual(tumbller.with_checksum("h 500"), b"h 500*7D\n")

    def test_is_the_xor_of_the_bytes_in_upper_case_hex(self):
        for command in ("s", "d -120 500 2000", "c 255 255 255", "v 6000", "p 0 -1500"):
            line = tumbller.with_checksum(command)
            body, _, tail = line.rstrip(b"\n").partition(b"*")
            self.assertEqual(body, command.encode())
            total = 0
            for byte in body:
                total ^= byte
            self.assertEqual(tail, b"%02X" % total)
            self.assertEqual(tail, tail.upper())

    def test_fits_the_firmware_line(self):
        # The firmware keeps 31 bytes of a line; its longest commands fit.
        for command in ("c 255 255 255", "d -460 -1000 5000", "k 5", "m -6000 -6000 3000"):
            self.assertLess(len(tumbller.with_checksum(command).rstrip(b"\n")), 32)


class CheckCommand(unittest.TestCase):
    def test_refuses_balance_without_a_limit(self):
        self.assertIsNotNone(tumbller.check_command("b"))
        self.assertIsNotNone(tumbller.check_command(" b "))

    def test_allows_everything_else(self):
        for command in ("b 15", "s", "m 1500 1500 1000", "v 6000", "p 1 1500"):
            self.assertIsNone(tumbller.check_command(command), command)


class MotorFit(unittest.TestCase):
    def test_recovers_constant_and_start_voltage(self):
        # A motor that starts at 0.4 V and needs 0.45 V per rad/s.
        steps = [(v, (v - 0.4) / 0.45) for v in (1.0, 2.0, 3.0, 4.0, 5.0)]
        volts_per_rad_s, start = tumbller.motor_fit(steps)
        self.assertAlmostEqual(volts_per_rad_s, 0.45, places=6)
        self.assertAlmostEqual(start, 0.4, places=6)

    def test_backward_steps_give_positive_values(self):
        steps = [(-v, -(v - 0.4) / 0.45) for v in (1.0, 2.0, 3.0, 4.0)]
        volts_per_rad_s, start = tumbller.motor_fit(steps)
        self.assertAlmostEqual(volts_per_rad_s, 0.45, places=6)
        self.assertAlmostEqual(start, 0.4, places=6)

    def test_ignores_steps_where_the_wheel_is_stalled(self):
        steps = [(0.2, 0.0), (0.4, 0.0)] + [(v, (v - 0.4) / 0.45) for v in (2.0, 3.0, 4.0)]
        volts_per_rad_s, start = tumbller.motor_fit(steps)
        self.assertAlmostEqual(start, 0.4, places=6)

    def test_needs_three_moving_steps(self):
        self.assertIsNone(tumbller.motor_fit([(0.2, 0.0), (2.0, 3.5), (3.0, 5.8)]))

    def test_line_fit_rejects_too_few_or_degenerate_points(self):
        for points in ([], [(1.0, 2.0)], [(1.0, 2.0), (1.0, 3.0)]):
            with self.assertRaises(ValueError):
                tumbller.fit_line(points)


class SweepTestDuration(unittest.TestCase):
    def test_outlives_the_step(self):
        self.assertEqual(tumbller.sweep_test_ms(1.0), 1500)
        self.assertEqual(tumbller.sweep_test_ms(2.5), tumbller.TEST_MAX_MS)

    def test_rejects_a_hold_the_firmware_would_refuse(self):
        for hold in (0, -1.0, 2.6, 10.0):
            with self.assertRaises(ValueError):
                tumbller.sweep_test_ms(hold)


class ParseRecord(unittest.TestCase):
    DUMP = ["rec end=4 n=3 hz=10", "ok",
            "rec i=0 t=150 w=460 y=0 u=3900 x=1 a=1 M=2",
            "M=0 a=0 t=0 w=0 s=0 y=0 u=0,0 p=0,0 b=7400 f=0 e=0 us=1100 o=0 x=0",
            "rec i=1 t=1250 w=10 y=-5 u=5950 x=1 a=1 M=2",
            "rec i=2 t=6350 w=-30 y=0 u=0 x=1 a=0 M=0\r",
            "rec end"]

    def test_reads_a_dump(self):
        end, hz, rows = tumbller.parse_record(self.DUMP)
        self.assertEqual((end, hz, len(rows)), ("fell", 10, 3))
        self.assertEqual([row["t_s"] for row in rows], [-0.2, -0.1, 0.0])
        self.assertEqual(rows[1]["tilt_cdeg"], 1250)
        self.assertEqual(rows[1]["drive_mv"], 5950)
        self.assertEqual((rows[2]["armed"], rows[2]["mode"]), (0, 0))
        self.assertEqual(set(rows[0]), {"t_s"} | set(tumbller.RECORD_FIELDS))

    def test_no_record(self):
        self.assertIsNone(tumbller.parse_record(["rec none"]))
        self.assertIsNone(tumbller.parse_record([]))

    def test_incomplete_dump(self):
        self.assertIsNone(tumbller.parse_record(self.DUMP[:3] + self.DUMP[5:]))

    def test_unknown_end(self):
        end, _, _ = tumbller.parse_record(["rec end=9 n=0 hz=10", "rec end"])
        self.assertEqual(end, "unknown (9)")


REPORT = ParseReport.LINE + "\r\n"


class FakeTransport:
    """A link that delivers `incoming` in `size`-byte fragments, one per read,
    as Bluetooth notifications do, leaving out those numbered in `drop`."""

    def __init__(self, incoming=b"", size=20, drop=(), resets_board=False):
        pieces = tumbller.chunks(incoming, size)
        self.fragments = [piece for i, piece in enumerate(pieces) if i not in drop]
        self.resets_board = resets_board
        self.written = []
        self.closed = False

    def read(self, timeout):
        return self.fragments.pop(0) if self.fragments else b""

    def write(self, data):
        self.written.append(data)

    def close(self):
        self.closed = True


class Clock:
    def __init__(self):
        self.now = 100.0

    def __call__(self):
        return self.now


def read_all(link):
    lines = []
    while link.transport.fragments:
        lines += link.lines()
    return lines


class Chunks(unittest.TestCase):
    def test_splits_and_keeps_every_byte(self):
        self.assertEqual(tumbller.chunks(b"abcdefg", 3), [b"abc", b"def", b"g"])
        self.assertEqual(tumbller.chunks(b"", 20), [])
        self.assertEqual(b"".join(tumbller.chunks(REPORT.encode() * 3, 20)), REPORT.encode() * 3)


class LinkOverFragments(unittest.TestCase):
    def test_reassembles_lines_from_fragments(self):
        incoming = (REPORT + "ok\r\n" + REPORT + "link lost, driving stopped\r\n").encode()
        for size in (1, 7, 20, 244):
            link = tumbller.Link(FakeTransport(incoming, size=size), clock=Clock())
            lines = read_all(link)
            self.assertEqual(lines, [ParseReport.LINE, "ok", ParseReport.LINE,
                                     "link lost, driving stopped"], size)
            self.assertEqual(link.broken, 0)

    def test_counts_lines_broken_by_a_lost_fragment(self):
        incoming = (REPORT * 5).encode()  # 95 bytes a line: 24 fragments
        link = tumbller.Link(FakeTransport(incoming, size=20, drop={7}), clock=Clock())
        lines = read_all(link)
        reports = [line for line in lines if tumbller.parse_report(line)]
        self.assertEqual(len(reports), 4)
        self.assertEqual(len(lines), 5)
        self.assertEqual(link.broken, 1)

    def test_a_lost_line_ending_merges_two_lines_into_one_broken(self):
        incoming = (REPORT * 3).encode()
        ending = REPORT.index("\n")  # with 1-byte fragments, the first line ending
        link = tumbller.Link(FakeTransport(incoming, size=1, drop={ending}), clock=Clock())
        lines = read_all(link)
        self.assertEqual(len(lines), 2)
        self.assertIsNone(tumbller.parse_report(lines[0]))
        self.assertIsNotNone(tumbller.parse_report(lines[1]))
        self.assertEqual(link.broken, 1)

    def test_counts_garbled_bytes(self):
        link = tumbller.Link(FakeTransport(b"o\xffk\r\nok\r\n"), clock=Clock())
        self.assertEqual(len(read_all(link)), 2)
        self.assertEqual(link.broken, 1)

    def test_record_samples_are_not_broken(self):
        dump = [line for line in ParseRecord.DUMP if line.startswith(("rec", "ok"))]
        incoming = "\r\n".join(dump).encode() + b"\r\n"
        link = tumbller.Link(FakeTransport(incoming), clock=Clock())
        lines = read_all(link)
        self.assertEqual(link.broken, 0)
        self.assertIsNotNone(tumbller.parse_record(lines))

    def test_throws_away_a_line_that_never_ends(self):
        link = tumbller.Link(FakeTransport(b"x" * (tumbller.LINE_MAX + 10) + b"\nok\n"),
                             clock=Clock())
        self.assertEqual(read_all(link), ["ok"])
        self.assertEqual(link.broken, 1)


class LinkSessions(unittest.TestCase):
    def test_serial_waits_for_boot_and_sends_no_heartbeat(self):
        clock = Clock()
        link = tumbller.Link(FakeTransport(resets_board=True), clock=clock)
        self.assertEqual(link.boot_s, tumbller.BOOT_SECONDS)
        clock.now += 5.0
        link.lines()
        self.assertEqual(link.transport.written, [])

    def test_bluetooth_turns_on_the_watchdog_and_feeds_it(self):
        clock = Clock()
        link = tumbller.Link(FakeTransport(), clock=clock)
        self.assertEqual(link.boot_s, 0.0)  # nothing resets: no boot to wait for
        self.assertEqual(link.transport.written,
                         [tumbller.with_checksum("h %d" % tumbller.LINK_TIMEOUT_MS)])

        clock.now += tumbller.HEARTBEAT_S * 0.5
        link.lines()
        self.assertEqual(len(link.transport.written), 1)
        clock.now += tumbller.HEARTBEAT_S * 0.6
        link.lines()
        self.assertEqual(link.transport.written[-1], b"h*68\n")  # checksummed

        # Any line feeds the watchdog, so a command postpones the heartbeat.
        clock.now += tumbller.HEARTBEAT_S * 0.9
        link.send("d 100 0")
        clock.now += tumbller.HEARTBEAT_S * 0.9
        link.lines()
        self.assertEqual(link.transport.written[-1], tumbller.with_checksum("d 100 0"))
        # The heartbeat is well inside the firmware's timeout.
        self.assertLess(tumbller.HEARTBEAT_S * 1000 * 3, tumbller.LINK_TIMEOUT_MS)

    def test_close_stops_the_robot(self):
        link = tumbller.Link(FakeTransport(), clock=Clock())
        link.close()
        self.assertEqual(link.transport.written[-1], tumbller.with_checksum("s"))
        self.assertTrue(link.transport.closed)

    def test_serial_lines_carry_the_checksum_too(self):
        link = tumbller.Link(FakeTransport(resets_board=True), clock=Clock())
        link.send("b 30")
        self.assertEqual(link.transport.written, [b"b 30*41\n"])

    def test_close_says_how_many_lines_the_firmware_rejected(self):
        link = tumbller.Link(FakeTransport(REPORT.encode()), clock=Clock())
        read_all(link)
        self.assertEqual(link.rejected, 3)
        with mock.patch("sys.stderr", new_callable=io.StringIO) as err:
            link.close()
        self.assertIn("rejected 3 lines", err.getvalue())

    def test_passive_link_sends_nothing(self):
        clock = Clock()
        link = tumbller.Link(FakeTransport(REPORT.encode()), passive=True, clock=clock)
        clock.now += 1.0
        self.assertEqual(read_all(link), [ParseReport.LINE])
        with self.assertRaises(RuntimeError):
            link.send("s")
        link.close()
        self.assertEqual(link.transport.written, [])
        self.assertTrue(link.transport.closed)


class BleTransportRead(unittest.TestCase):
    """read() alone, on a transport with no connection behind it."""

    def transport(self, *notified):
        transport = tumbller.BleTransport.__new__(tumbller.BleTransport)
        transport.queue = queue.Queue()
        for item in notified:
            transport.queue.put(item)
        return transport

    def test_nothing_notified(self):
        self.assertEqual(self.transport().read(0.01), b"")

    def test_joins_every_waiting_notification(self):
        self.assertEqual(self.transport(b"M=2 a=1", b" t=-153\r\n").read(0.01),
                         b"M=2 a=1 t=-153\r\n")

    def test_a_disconnect_is_an_error_after_what_came_before(self):
        transport = self.transport(b"ok", None)
        self.assertEqual(transport.read(0.01), b"ok")
        for _ in range(2):
            with self.assertRaises(tumbller.LinkLost):
                transport.read(0.01)


BOOT = "\r\ntumbller imu=ok link=%d\r\n"


class ParseBoot(unittest.TestCase):
    def test_reads_the_boot_line(self):
        self.assertEqual(tumbller.parse_boot("tumbller imu=ok link=9600\r"),
                         {"imu": "ok", "link": 9600})
        self.assertEqual(tumbller.parse_boot("tumbller imu=FAILED link=115200"),
                         {"imu": "FAILED", "link": 115200})

    def test_ignores_other_lines(self):
        for line in ("ok", "tumbller imu=ok", "tumbller imu=ok link=", ParseReport.LINE,
                     "x\xfftumbller imu=ok link=9600"):
            self.assertIsNone(tumbller.parse_boot(line), line)


class FakeSerial:
    """A serial port on a board whose firmware runs at `firmware_baud`. Opened
    at that rate it delivers a boot line, then `after`; at any other rate,
    garbage. Each open is a fresh reset. Reads that find nothing advance
    `clock` by their timeout."""

    GARBAGE = b"\x80\xf8x\x00\xfe\n\x86\xe0\r\n\x98\x1e"

    def __init__(self, clock, firmware_baud, after=b""):
        self.clock, self.firmware_baud, self.after = clock, firmware_baud, after
        self.opened = []  # (baud, transport) per open

    def __call__(self, port, baud):
        if self.firmware_baud is None:
            incoming = b""  # not this firmware: says nothing
        elif baud == self.firmware_baud:
            incoming = (BOOT % baud).encode() + self.after
        else:
            incoming = self.GARBAGE * 3
        transport = FakeTransport(incoming, size=7, resets_board=True)
        clock, read = self.clock, transport.read

        def timed_read(timeout):
            data = read(timeout)
            if not data:
                clock.now += timeout
            return data

        transport.read = timed_read
        self.opened.append((baud, transport))
        return transport


def serial_args(baud):
    return types.SimpleNamespace(ble=False, port="/dev/fake", baud=baud)


class SerialBaudFallback(unittest.TestCase):
    """open_link finds the firmware's link rate when --baud is wrong."""

    def open(self, baud, firmware_baud, after=b""):
        clock = Clock()
        serial = FakeSerial(clock, firmware_baud, after)
        stderr = io.StringIO()
        with contextlib.redirect_stderr(stderr):
            link = tumbller.open_link(serial_args(baud), serial=serial, clock=clock)
        return link, serial, stderr.getvalue()

    def test_right_rate_opens_once_and_keeps_the_boot_line(self):
        link, serial, said = self.open(115200, 115200, after=b"ok\r\n")
        self.assertEqual([baud for baud, _ in serial.opened], [115200])
        self.assertEqual(said, "")
        self.assertLess(link.elapsed(), 1.0)  # stops waiting at the boot line
        # The lines read while waiting still come out, for pump to print.
        self.assertEqual(link.lines() + read_all(link), ["tumbller imu=ok link=115200", "ok"])

    def test_wrong_rate_tries_the_other_and_says_which_answered(self):
        for baud, firmware in ((115200, 9600), (9600, 115200)):
            with self.subTest(baud=baud):
                link, serial, said = self.open(baud, firmware)
                (first, garbled), (second, used) = serial.opened
                self.assertEqual((first, second), (baud, firmware))
                self.assertTrue(garbled.closed)
                self.assertEqual(garbled.written, [])  # no stop sent at the wrong rate
                self.assertIs(link.transport, used)
                self.assertFalse(used.closed)
                self.assertIn("no boot line at %d baud" % baud, said)
                self.assertIn("trying %d" % firmware, said)
                self.assertIn("answered at %d baud" % firmware, said)
                self.assertEqual(link.lines(), ["tumbller imu=ok link=%d" % firmware])
                self.assertEqual(link.broken, 0)  # the garbage was on the other link

    def test_no_boot_line_at_any_rate_goes_on_at_the_given_one(self):
        link, serial, said = self.open(9600, None)
        self.assertEqual([baud for baud, _ in serial.opened], [9600, 115200, 9600])
        self.assertTrue(all(t.closed for _, t in serial.opened[:2]))
        self.assertIs(link.transport, serial.opened[-1][1])
        self.assertIn("going on at 9600", said)

    def test_bluetooth_does_not_wait_for_a_boot(self):
        args = types.SimpleNamespace(ble=True, ble_name="x", ble_char="ffe2")
        made = []
        with mock.patch.object(tumbller, "BleTransport",
                               lambda name, char: made.append(name) or FakeTransport()):
            link = tumbller.open_link(args, clock=Clock())
        self.assertEqual(made, ["x"])
        self.assertEqual(link.backlog, [])


class FakeBleak:
    """Stands in for the bleak module. `scans` are the results of successive
    scans (a device, None for not found, or an exception to raise); `connects` how successive
    connects go: "ok", "hang" or an exception to raise. `on_write`, if given,
    is called with the client and each line written to it."""

    def __init__(self, scans, connects, on_write=None):
        self.scans, self.connects = list(scans), list(connects)
        self.on_write = on_write
        self.clients = []
        fake = self

        class Scanner:
            @staticmethod
            async def find_device_by_name(name, timeout):
                found = fake.scans.pop(0)
                if isinstance(found, BaseException):
                    raise found
                return found

        class Client:
            def __init__(self, device, disconnected_callback):
                self.device, self.on_disconnect = device, disconnected_callback
                self.connected = self.disconnected = False
                char = types.SimpleNamespace(properties=["write-without-response"],
                                             max_write_without_response_size=20)
                self.services = types.SimpleNamespace(get_characteristic=lambda uuid: char)
                self.written = []
                fake.clients.append(self)

            async def connect(self):
                how = fake.connects.pop(0)
                if how == "hang":
                    await asyncio.sleep(3600)
                if isinstance(how, BaseException):
                    raise how
                self.connected = True

            async def start_notify(self, uuid, callback):
                self.notify = callback

            async def write_gatt_char(self, char, data, response):
                if self.disconnected:
                    # What bleak 3.1 raised on macOS in the robot check.
                    raise RuntimeError("Service Discovery has not been performed yet")
                self.written.append(bytes(data))
                if fake.on_write:
                    fake.on_write(self, bytes(data))

            async def disconnect(self):
                if self.disconnected:
                    raise RuntimeError("not connected")
                self.disconnected = True
                self.on_disconnect(self)

            def lose(self):
                """The link drops, as when the robot goes out of range."""
                self.disconnected = True
                self.on_disconnect(self)

        self.module = types.SimpleNamespace(BleakScanner=Scanner, BleakClient=Client)

    def connect(self):
        stderr = io.StringIO()
        with mock.patch.dict(sys.modules, {"bleak": self.module}), \
                mock.patch.object(tumbller, "BLE_CONNECT_S", 0.05), \
                contextlib.redirect_stderr(stderr):
            try:
                return tumbller.BleTransport("Robot"), stderr.getvalue()
            except SystemExit as error:
                return error, stderr.getvalue()


class BleRetries(unittest.TestCase):
    """Scans and connects are retried, saying so, before giving up."""

    DEVICE = object()

    def test_a_connect_that_hangs_is_retried(self):
        fake = FakeBleak([self.DEVICE, self.DEVICE], ["hang", "ok"])
        transport, said = fake.connect()
        try:
            self.assertIsInstance(transport, tumbller.BleTransport)
            hung, used = fake.clients
            self.assertIs(transport.client, used)
            self.assertTrue(hung.disconnected)  # cleaned up, and...
            self.assertEqual(transport.read(0.01), b"")  # ...its disconnect is not this link's
            self.assertIn("timed out", said)
            self.assertIn("trying again (2 of %d)" % tumbller.BLE_ATTEMPTS, said)
        finally:
            transport.close()

    def test_a_device_not_yet_advertising_is_scanned_for_again(self):
        fake = FakeBleak([None, self.DEVICE], ["ok"])
        transport, said = fake.connect()
        transport.close()
        self.assertIsInstance(transport, tumbller.BleTransport)
        self.assertIn("no Bluetooth device named 'Robot' found", said)
        self.assertEqual(said.count("trying again"), 1)

    def test_a_connect_error_is_retried(self):
        fake = FakeBleak([self.DEVICE, self.DEVICE], [OSError("busy"), "ok"])
        transport, said = fake.connect()
        transport.close()
        self.assertIsInstance(transport, tumbller.BleTransport)
        self.assertIn("failed: busy", said)

    def test_a_scan_error_is_retried(self):
        fake = FakeBleak([OSError("adapter busy"), self.DEVICE], ["ok"])
        transport, said = fake.connect()
        transport.close()
        self.assertIsInstance(transport, tumbller.BleTransport)
        self.assertIn("scanning for 'Robot' failed: adapter busy; trying again", said)

    def test_gives_up_after_the_last_attempt(self):
        attempts = tumbller.BLE_ATTEMPTS
        fake = FakeBleak([None] * (attempts - 1) + [self.DEVICE], ["hang"])
        error, said = fake.connect()
        self.assertIsInstance(error, SystemExit)
        self.assertIn("timed out", str(error))
        self.assertEqual(said.count("trying again"), attempts - 1)
        self.assertEqual(fake.scans, [])


class BleLostLink(unittest.TestCase):
    """A link lost during `run` ends it with one line, keeping the CSV."""

    def test_a_disconnect_during_run(self):
        def on_write(client, line):
            if line.startswith(b"b 20"):
                for _ in range(3):
                    client.notify(None, REPORT.encode())
                client.lose()

        fake = FakeBleak([object()], ["ok"], on_write)
        stdout, stderr = io.StringIO(), io.StringIO()
        with tempfile.TemporaryDirectory() as folder:
            path = os.path.join(folder, "run.csv")
            with mock.patch.dict(sys.modules, {"bleak": fake.module}), \
                    contextlib.redirect_stdout(stdout), contextlib.redirect_stderr(stderr):
                with self.assertRaises(SystemExit) as caught:
                    tumbller.main(["--ble", "run", "--seconds", "30", "--log", path, "0:b 20"])
            with open(path, newline="") as file:
                rows = list(csv.reader(file))
        message = str(caught.exception.code)
        self.assertRegex(message, r"^the Bluetooth link was lost at \d+\.\d s; "
                                  r"the robot's watchdog stops a drive after 0\.5 s$")
        self.assertNotIn("Traceback", stderr.getvalue())
        self.assertEqual(len(rows), 4)  # the header and the 3 reports before the loss
        self.assertEqual(rows[0][0], "host_s")
        client, = fake.clients
        self.assertEqual(client.written, [tumbller.with_checksum("h 500"),
                                          tumbller.with_checksum("b 20")])  # no stop after

    def test_a_loss_between_the_pieces_of_a_write(self):
        def on_write(client, piece):
            if len(client.written) == 1:
                client.lose()  # after the first piece of the long line

        fake = FakeBleak([object()], ["ok"], on_write)
        transport, _ = fake.connect()
        try:
            with self.assertRaises(tumbller.LinkLost):
                transport.write(b"m 5000 5000 1500*00\n" * 2)  # three 20-byte pieces
            client, = fake.clients
            self.assertEqual(len(client.written), 1)
        finally:
            transport.close()

    def test_a_loss_during_a_write(self):
        def on_write(client, piece):
            client.lose()
            raise RuntimeError("Service Discovery has not been performed yet")

        fake = FakeBleak([object()], ["ok"], on_write)
        transport, _ = fake.connect()
        try:
            with self.assertRaises(tumbller.LinkLost):
                transport.write(b"b 20*00\n")
        finally:
            transport.close()

    def test_a_lost_link_sends_nothing_more(self):
        clock = Clock()
        transport = FakeTransport()
        link = tumbller.Link(transport, clock=clock)
        transport.lost = True
        clock.now += 2.5

        def refuse(data):
            raise tumbller.LinkLost("the Bluetooth link was lost")

        transport.write = refuse
        with self.assertRaises(tumbller.LinkLost) as caught:
            link.send("d 100 0")
        self.assertEqual(str(caught.exception), "the Bluetooth link was lost at 2.5 s; "
                                                "the robot's watchdog stops a drive after 0.5 s")
        link.close()  # sends no stop, so raises nothing
        self.assertTrue(transport.closed)


class StandardLibraryOnly(unittest.TestCase):
    def test_runs_without_bleak(self):
        # A fresh interpreter: the tool and a session over a fake transport
        # load no Bluetooth library.
        code = ("import sys; sys.path.insert(0, %r); import tumbller\n"
                "class T:\n"
                "    resets_board = False\n"
                "    def read(self, timeout): return b''\n"
                "    def write(self, data): pass\n"
                "    def close(self): pass\n"
                "link = tumbller.Link(T()); link.lines(); link.close()\n"
                "assert 'bleak' not in sys.modules, 'bleak was imported'\n"
                % os.path.dirname(os.path.abspath(__file__)))
        subprocess.run([sys.executable, "-I", "-B", "-c", code], check=True)

    def test_ble_without_bleak_says_what_is_needed(self):
        saved = sys.modules.get("bleak")
        sys.modules["bleak"] = None  # makes `import bleak` fail
        try:
            with self.assertRaises(SystemExit) as caught:
                tumbller.BleTransport(tumbller.BLE_NAME)
            self.assertIn("bleak", str(caught.exception))
        finally:
            if saved is None:
                del sys.modules["bleak"]
            else:
                sys.modules["bleak"] = saved

    def test_ble_option(self):
        parser_args = []

        def capture(args):
            parser_args.append(args)

        original = tumbller.cmd_monitor
        tumbller.cmd_monitor = capture
        try:
            tumbller.main(["--ble", "monitor"])
            tumbller.main(["--ble", "--ble-name", "Robot", "--ble-char", "ffe1", "monitor"])
            tumbller.main(["monitor"])
        finally:
            tumbller.cmd_monitor = original
        first, second, serial = parser_args
        self.assertEqual((first.ble, first.ble_name, first.ble_char),
                         (True, tumbller.BLE_NAME, "ffe2"))
        self.assertEqual((second.ble_name, second.ble_char), ("Robot", "ffe1"))
        self.assertFalse(serial.ble)


class BaudOption(unittest.TestCase):
    """--baud picks the serial port's rate to match the firmware's (`n`)."""

    def parse(self, argv, env=None):
        parser_args = []
        original, saved = tumbller.cmd_monitor, os.environ.get("TUMBLLER_BAUD")
        tumbller.cmd_monitor = parser_args.append
        try:
            if env is None:
                os.environ.pop("TUMBLLER_BAUD", None)
            else:
                os.environ["TUMBLLER_BAUD"] = env
            tumbller.main(argv + ["monitor"])
        finally:
            tumbller.cmd_monitor = original
            if saved is None:
                os.environ.pop("TUMBLLER_BAUD", None)
            else:
                os.environ["TUMBLLER_BAUD"] = saved
        return parser_args[0].baud

    def test_default_is_the_firmware_default(self):
        self.assertEqual(self.parse([]), 115200)

    def test_option_and_environment(self):
        self.assertEqual(self.parse(["--baud", "9600"]), 9600)
        self.assertEqual(self.parse([], env="9600"), 9600)
        self.assertEqual(self.parse(["--baud", "115200"], env="9600"), 115200)

    def test_other_rates_are_refused(self):
        for argv, env in ((["--baud", "57600"], None), ([], "57600"), ([], "fast")):
            with self.subTest(argv=argv, env=env), contextlib.redirect_stderr(io.StringIO()), \
                    self.assertRaises(SystemExit):
                self.parse(argv, env=env)

    def test_serial_transport_sets_the_port_to_that_rate(self):
        """The rate reaches tcsetattr, in and out, with the port's other
        settings raw. No port is opened: os.open and termios are stubbed."""
        applied = []
        stubs = {"open": lambda *a: 99, "close": lambda fd: None}
        saved_os = {name: getattr(tumbller.os, name) for name in stubs}
        saved_get, saved_set = tumbller.termios.tcgetattr, tumbller.termios.tcsetattr
        try:
            for name, stub in stubs.items():
                setattr(tumbller.os, name, stub)
            tumbller.termios.tcgetattr = lambda fd: [1, 1, 0, 1, 0, 0, []]
            tumbller.termios.tcsetattr = lambda fd, when, attrs: applied.append(list(attrs))
            for baud, speed in ((9600, termios.B9600), (115200, termios.B115200)):
                tumbller.SerialTransport("/dev/fake", baud).close()
                self.assertEqual(applied[-1][4:6], [speed, speed])
                self.assertEqual(applied[-1][0:2] + applied[-1][3:4], [0, 0, 0])
            tumbller.SerialTransport("/dev/fake").close()
            self.assertEqual(applied[-1][4], termios.B115200)  # the default
        finally:
            for name, original in saved_os.items():
                setattr(tumbller.os, name, original)
            tumbller.termios.tcgetattr, tumbller.termios.tcsetattr = saved_get, saved_set


if __name__ == "__main__":
    unittest.main()
