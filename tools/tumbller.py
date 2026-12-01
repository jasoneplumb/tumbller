#!/usr/bin/env python3
"""Host tool for the Tumbller firmware. Python standard library only, except
for `--ble`, which needs bleak (3.1 or later).

    tumbller.py [--port PORT [--baud 9600|115200] | --ble [--ble-name NAME]] ACTION ...
    tumbller.py monitor [--seconds N]
    tumbller.py run --seconds N [--log FILE.csv] "T:COMMAND" ...
    tumbller.py sweep [--max-mv MV] [--step-mv MV] [--hold S] --log FILE.csv
    tumbller.py recorder [--log FILE.csv]

`run` sends each COMMAND at T seconds after start and prints what comes back.
`sweep` steps both motors through a range of voltages, forward then backward,
and reports each wheel's steady speed at every step. Run it with the wheels
off the ground. `recorder` reads back the flight record of the latest balance
run, kept on the board across power-off, for runs made with no host attached.

Over the USB serial port, opening the port resets the board, so every session
starts from a freshly booted, idle firmware. If no boot line arrives at
`--baud`, the tool tries the other link rate, which resets the board again,
and says which one answered. Over Bluetooth LE (`--ble`, the
board's DX-BT16 module) nothing resets: the tool does not wait for a boot, and
turns on the firmware's link watchdog (`h`) and feeds it, so the robot stops
driving if the link drops. Every line it sends carries a checksum (`*HH`,
core/line.h), which the firmware requires while that watchdog is on, so a
line garbled on the way is refused rather than taken for another command.
The tool sends a stop command on exit, except from
`monitor` over Bluetooth, which sends nothing so it can watch an untethered
run.
"""

import argparse
import asyncio
import csv
import os
import queue
import re
import select
import sys
import termios
import threading
import time

DEFAULT_PORT = "/dev/cu.usbserial-1420"
# The firmware's link rate (`n`): 115200 by default, 9600 for the
# Bluetooth module. Over Bluetooth the rate is the module's business.
BAUD_RATES = {115200: termios.B115200, 9600: termios.B9600}
DEFAULT_BAUD = 115200
BOOT_SECONDS = 2.2  # bootloader timeout plus firmware start-up
BOOT_WAIT_S = BOOT_SECONDS + 1.0  # longest wait for the boot line at one rate
LINK_TIMEOUT_MS = 500  # the firmware's link watchdog, over Bluetooth
HEARTBEAT_S = 0.1  # how often a quiet Bluetooth session feeds it
LINE_MAX = 512  # bytes without a line ending before they are thrown away
BLE_NAME = "ELEGOO BT16"
BLE_SCAN_S = 10.0  # per scan: just after the cable is unplugged, 10 s can miss it
BLE_CONNECT_S = 10.0  # per connect: one in about 12 hangs, and a retry connects
BLE_ATTEMPTS = 3  # scans and connects before giving up
# The DX-BT16's serial service, FFE0. On the robot FFE1 only notifies
# and FFE2 only takes writes, without response and 20 bytes at a time; the
# datasheet's "FFE1 notify and write" does not hold for this unit.
BLE_CHARS = {"ffe1": "0000ffe1-0000-1000-8000-00805f9b34fb",
             "ffe2": "0000ffe2-0000-1000-8000-00805f9b34fb"}
TEST_MAX_MS = 3000  # longest motor test the firmware accepts
SWEEP_MARGIN_MS = 500  # how long each sweep test outlives its step

# Report line fields, in order. See the top of fw/main.c.
FIELDS = ("mode", "armed", "tilt_cdeg", "trim_cdeg", "wheel_crad_s", "target_crad_s",
          "yaw_crad_s", "left_mv", "right_mv", "left_mrad", "right_mrad",
          "battery_mv", "faults", "imu_errors", "loop_us", "overruns", "wander",
          "distance_mm", "ir_left_hits", "ir_right_hits", "rejected_lines")
REPORT = re.compile(
    r"M=(-?\d+) a=(-?\d+) t=(-?\d+) t0=(-?\d+) w=(-?\d+) s=(-?\d+) y=(-?\d+) u=(-?\d+),(-?\d+) "
    r"p=(-?\d+),(-?\d+) b=(-?\d+) f=(-?\d+) e=(-?\d+) us=(-?\d+) o=(-?\d+) x=(-?\d+) d=(-?\d+) "
    r"ir=(\d+),(\d+) le=(\d+)$")


# Flight record lines. See `l` at the top of fw/main.c.
RECORD_FIELDS = ("tilt_cdeg", "wheel_crad_s", "yaw_crad_s", "drive_mv", "wander", "armed",
                 "mode")
RECORD_HEADER = re.compile(r"rec end=(\d+) n=(\d+) hz=(\d+)$")
RECORD_SAMPLE = re.compile(
    r"rec i=(\d+) t=(-?\d+) w=(-?\d+) y=(-?\d+) u=(-?\d+) x=(\d+) a=(\d+) M=(\d+)$")
RUN_ENDS = {1: "time limit", 2: "battery low", 3: "stopped by a command", 4: "fell",
            5: "drive saturated"}
RECORD_TIMEOUT = 5.0  # seconds of quiet that end a dump

# The line the firmware prints at start-up. See the end of setup in fw/main.c.
BOOT_LINE = re.compile(r"tumbller imu=(\S+) link=(\d+)$")


def parse_boot(line):
    """The boot line as {"imu": "ok" or "FAILED", "link": baud}, or None for
    any other line."""
    match = BOOT_LINE.match(line.strip())
    if not match:
        return None
    return {"imu": match.group(1), "link": int(match.group(2))}


def parse_record(lines):
    """The flight record in `lines`: (why the run ended, samples per second, rows),
    each row a dict with "t_s" (seconds before the last sample) and RECORD_FIELDS.
    Returns None if the board had no record, or if the dump is incomplete."""
    header, samples = None, {}
    for line in lines:
        line = line.strip()
        if line == "rec none":
            return None
        match = RECORD_HEADER.match(line)
        if match:
            header = tuple(int(group) for group in match.groups())
            continue
        match = RECORD_SAMPLE.match(line)
        if match:
            values = [int(group) for group in match.groups()]
            samples[values[0]] = dict(zip(RECORD_FIELDS, values[1:]))
    if not header:
        return None
    end, count, hz = header
    if sorted(samples) != list(range(count)):
        return None
    rows = [dict(t_s=(i - (count - 1)) / hz, **samples[i]) for i in range(count)]
    return RUN_ENDS.get(end, "unknown (%d)" % end), hz, rows


def parse_report(line):
    """Return a report line as a dict of ints, or None for any other line."""
    match = REPORT.match(line.strip())
    if not match:
        return None
    return dict(zip(FIELDS, (int(group) for group in match.groups())))


def with_checksum(command):
    """`command` as the firmware wants it while its link watchdog is on:
    ending in `*HH`, the XOR of its bytes as two upper-case hex digits. See
    core/line.h."""
    data = command.encode("ascii")
    total = 0
    for byte in data:
        total ^= byte
    return b"%s*%02X\n" % (data, total)


def check_command(command):
    """Reject commands this tool will not send. Returns an error or None."""
    parts = command.split()
    if parts and parts[0] == "b" and len(parts) < 2:
        return "balance needs a time limit, e.g. 'b 15'"
    return None


def fit_line(points):
    """Least-squares line through (x, y) points: returns (slope, intercept)."""
    n = len(points)
    if n < 2:
        raise ValueError("need at least two points")
    mean_x = sum(x for x, _ in points) / n
    mean_y = sum(y for _, y in points) / n
    spread = sum((x - mean_x) ** 2 for x, _ in points)
    if spread == 0:
        raise ValueError("need at least two distinct x values")
    slope = sum((x - mean_x) * (y - mean_y) for x, y in points) / spread
    return slope, mean_y - slope * mean_x


def motor_fit(steps, min_speed=1.0):
    """Fit speed = (volts - start_volts) / volts_per_rad_s to sweep steps.

    `steps` is a list of (volts, speed) with speed in rad/s. Only steps where
    the wheel is clearly turning are used. Returns (volts_per_rad_s,
    start_volts), or None if fewer than three steps qualify.
    """
    moving = [(abs(speed), abs(volts)) for volts, speed in steps
              if abs(speed) >= min_speed]
    if len(moving) < 3:
        return None
    return fit_line(moving)


def sweep_test_ms(hold):
    """Duration of each sweep step's motor test, in ms.

    It outlives the step, so if this tool dies the firmware stops the motors
    by itself when it runs out. Raises ValueError for a hold the firmware
    would reject: a rejected command would leave the previous step's voltage
    running under the new step's label.
    """
    test_ms = int(hold * 1000) + SWEEP_MARGIN_MS
    if hold <= 0 or test_ms > TEST_MAX_MS:
        raise ValueError("--hold must be above 0 and at most %.1f s"
                         % ((TEST_MAX_MS - SWEEP_MARGIN_MS) / 1000))
    return test_ms


def chunks(data, size):
    """`data` in pieces of at most `size` bytes."""
    return [data[i:i + size] for i in range(0, len(data), size)]


def is_broken(line):
    """True for a line that arrived damaged: bytes lost or garbled on the way,
    as happens over Bluetooth. Lines the firmware sends are printable ASCII,
    and a report shows up as `M=` only at the start of a whole report."""
    if any(not " " <= char <= "~" for char in line):
        return True
    return "M=" in line and not parse_report(line) and not RECORD_SAMPLE.match(line)


class LineReader:
    """Reassembles lines from received fragments of any size, and counts the
    ones that arrived broken."""

    def __init__(self):
        self.pending = b""
        self.broken = 0
        self.discarding = False  # inside a line too long to keep

    def feed(self, data):
        """Whole non-empty lines completed by `data`, broken ones included."""
        self.pending += data
        *whole, self.pending = self.pending.split(b"\n")
        if self.discarding and whole:
            whole.pop(0)  # the end of the over-long line
            self.discarding = False
        if len(self.pending) > LINE_MAX:  # no line ending for far too long
            self.pending = b""
            self.broken += not self.discarding
            self.discarding = True
        lines = [line.strip().decode("ascii", "replace") for line in whole if line.strip()]
        self.broken += sum(1 for line in lines if is_broken(line))
        return lines


class LinkLost(ConnectionError):
    """The transport is gone: nothing more can be read or sent on it."""


class SerialTransport:
    """The USB serial port. Opening it resets the board."""

    resets_board = True

    def __init__(self, port, baud=DEFAULT_BAUD):
        self.fd = os.open(port, os.O_RDWR | os.O_NOCTTY | os.O_NONBLOCK)
        attrs = termios.tcgetattr(self.fd)
        attrs[0] = attrs[1] = attrs[3] = 0  # raw: no input, output or line processing
        attrs[2] = termios.CS8 | termios.CREAD | termios.CLOCAL
        attrs[4] = attrs[5] = BAUD_RATES[baud]
        termios.tcsetattr(self.fd, termios.TCSANOW, attrs)

    def read(self, timeout):
        """Bytes received within `timeout` seconds, possibly none."""
        ready, _, _ = select.select([self.fd], [], [], timeout)
        return os.read(self.fd, 1024) if ready else b""

    def write(self, data):
        os.write(self.fd, data)

    def close(self):
        os.close(self.fd)


class BleTransport:
    """The board's Bluetooth LE module, through bleak. bleak's asyncio runs in
    a thread of its own, so the rest of the tool stays synchronous. Connecting
    does not reset the board."""

    resets_board = False

    def __init__(self, name, char="ffe2"):
        try:
            from bleak import BleakClient, BleakScanner
        except ImportError:
            raise SystemExit("--ble needs bleak 3.1 or later (Python 3.10+): "
                             "pip install 'bleak>=3.1'") from None
        self.queue = queue.Queue()
        self.loop = asyncio.new_event_loop()
        self.thread = threading.Thread(target=self.loop.run_forever, daemon=True)
        self.thread.start()
        self.client = None
        self.trying = None  # the client of the current connect attempt
        self.lost = False  # set once the connected link is gone

        def disconnected(client):
            # A None in the queue tells read() that the link is gone. Only
            # the latest attempt's client counts: an abandoned one may still
            # report its disconnect.
            if client is self.trying:
                self.lost = True
                self.queue.put(None)

        async def open_client(device):
            client = self.trying = BleakClient(device, disconnected_callback=disconnected)
            try:
                await client.connect()
                await client.start_notify(BLE_CHARS["ffe1"],
                                          lambda _, data: self.queue.put(bytes(data)))
            except BaseException:
                self.trying = None  # abandoned: its disconnect is not the link's
                try:
                    await asyncio.wait_for(client.disconnect(), 5)
                except Exception:
                    pass  # it never connected, or is gone anyway
                raise
            return client

        async def connect():
            # Returns (client, None), or (None, what went wrong): a SystemExit
            # raised here would stop the event loop instead.
            def failed(what, error):
                return "%s failed: %s" % (what, str(error) or type(error).__name__)

            for attempt in range(1, BLE_ATTEMPTS + 1):
                # bleak's errors differ by platform, so any error is retried.
                try:
                    device = await BleakScanner.find_device_by_name(name, timeout=BLE_SCAN_S)
                except Exception as error:
                    device, problem = None, failed("scanning for '%s'" % name, error)
                else:
                    if device is None:
                        problem = "no Bluetooth device named '%s' found in %g s" % (
                            name, BLE_SCAN_S)
                if device is not None:
                    try:
                        return await asyncio.wait_for(open_client(device), BLE_CONNECT_S), None
                    except asyncio.TimeoutError:
                        problem = "connecting to '%s' timed out after %g s" % (name, BLE_CONNECT_S)
                    except Exception as error:
                        problem = failed("connecting to '%s'" % name, error)
                if attempt < BLE_ATTEMPTS:
                    print("%s; trying again (%d of %d)" % (problem, attempt + 1, BLE_ATTEMPTS),
                          file=sys.stderr, flush=True)
            return None, problem

        try:
            self.client, problem = self._run(
                connect(), BLE_ATTEMPTS * (BLE_SCAN_S + BLE_CONNECT_S + 5) + 5)
            if self.client is None:
                raise SystemExit(problem)
            target = self.client.services.get_characteristic(BLE_CHARS[char])
            if target is None:
                raise SystemExit("'%s' has no characteristic %s" % (name, char.upper()))
            if not {"write", "write-without-response"} & set(target.properties):
                raise SystemExit("%s on '%s' does not take writes (%s)"
                                 % (char.upper(), name, ", ".join(target.properties)))
        except BaseException:
            self.close()
            raise
        self.char = target
        # Pass `response` explicitly, as bleak asks, and size writes to fit.
        self.response = "write-without-response" not in target.properties
        self.size = target.max_write_without_response_size

    def _run(self, coroutine, timeout):
        return asyncio.run_coroutine_threadsafe(coroutine, self.loop).result(timeout)

    def read(self, timeout):
        """Bytes notified within `timeout` seconds, possibly none. Once the
        link is lost, returns what arrived before, then raises LinkLost."""
        parts = []
        try:
            item = self.queue.get(timeout=timeout)
            while item is not None:
                parts.append(item)
                item = self.queue.get_nowait()
        except queue.Empty:
            return b"".join(parts)
        self.lost = True
        self.queue.put(None)  # so every later read says so too
        if parts:
            return b"".join(parts)
        raise LinkLost("the Bluetooth link was lost")

    def write(self, data):
        # bleak's error for a write on a lost link differs by platform, and
        # does not say the link is gone. The link can drop between
        # pieces, or during one, so each is checked.
        for piece in chunks(data, self.size):
            if self.lost:
                raise LinkLost("the Bluetooth link was lost")
            try:
                self._run(self.client.write_gatt_char(self.char, piece, response=self.response), 5)
            except Exception:
                if self.lost:
                    raise LinkLost("the Bluetooth link was lost") from None
                raise

    def close(self):
        try:
            if self.client is not None and not self.lost:
                self._run(self.client.disconnect(), 5)
        finally:
            self.loop.call_soon_threadsafe(self.loop.stop)
            self.thread.join(1)


class Link:
    """Line-based connection to the firmware over a transport (SerialTransport,
    BleTransport, or a test's fake).

    `boot_s` is how long to wait for the firmware after opening: zero on a
    transport that does not reset the board. On such a transport the link
    turns on the firmware's link watchdog and sends a heartbeat whenever it
    has been quiet for HEARTBEAT_S, unless `passive`, which never sends
    anything, not even the stop on close.

    If the transport is lost (LinkLost), reading or sending raises LinkLost
    saying when, and close() sends nothing on it."""

    def __init__(self, transport, passive=False, clock=time.monotonic):
        self.transport = transport
        self.passive = passive
        self.clock = clock
        self.reader = LineReader()
        self.backlog = []  # lines read by wait_for_boot, not yet returned
        self.rejected = None  # the firmware's count of rejected lines, last reported
        self.boot_s = BOOT_SECONDS if transport.resets_board else 0.0
        self.heartbeat = not passive and not transport.resets_board
        self.start = clock()
        self.last_sent = self.start
        if self.heartbeat:
            self.send("h %d" % LINK_TIMEOUT_MS)

    @property
    def broken(self):
        """Lines that arrived damaged so far."""
        return self.reader.broken

    def elapsed(self):
        return self.clock() - self.start

    def send(self, command):
        """Sends one command line, with its checksum, which the firmware
        requires once the link watchdog is on and checks whenever it is
        there."""
        if self.passive:
            raise RuntimeError("a passive link sends nothing")
        try:
            self.transport.write(with_checksum(command))
        except LinkLost as error:
            raise self._lost(error) from None
        self.last_sent = self.clock()  # any line feeds the watchdog

    def lines(self, timeout=0.02):
        """Complete lines received within `timeout` seconds."""
        if self.heartbeat and self.clock() - self.last_sent >= HEARTBEAT_S:
            self.send("h")
        if self.backlog:
            lines, self.backlog = self.backlog, []
        else:
            try:
                data = self.transport.read(timeout)
            except LinkLost as error:
                raise self._lost(error) from None
            lines = self.reader.feed(data)
        for line in lines:
            report = parse_report(line)
            if report:
                self.rejected = report["rejected_lines"]
        return lines

    def _lost(self, error):
        """`error`, saying when the link was lost and, if the watchdog is
        on, what the robot does about it."""
        what = "%s at %.1f s" % (error, self.elapsed())
        if self.heartbeat:
            what += "; the robot's watchdog stops a drive after %g s" % (LINK_TIMEOUT_MS / 1000)
        return LinkLost(what)

    def wait_for_boot(self, until):
        """Read until the boot line arrives, or until `until` seconds have
        elapsed. Returns it (see parse_boot), or None. The lines read so far
        are kept, for lines() to return next."""
        while self.elapsed() < until:
            new = self.reader.feed(self.transport.read(0.02))
            self.backlog += new
            for line in new:
                boot = parse_boot(line)
                if boot:
                    return boot
        return None

    def close(self):
        try:
            # Nothing can be sent on a lost link.
            if not self.passive and not getattr(self.transport, "lost", False):
                self.send("s")
                time.sleep(0.05)
        finally:
            self.transport.close()
            if self.broken:
                print("%d broken line%s received" % (self.broken, "" if self.broken == 1 else "s"),
                      file=sys.stderr)
            if self.rejected:
                print("the firmware has rejected %d line%s since power-up (`le`)"
                      % (self.rejected, "" if self.rejected == 1 else "s"), file=sys.stderr)


def open_link(args, passive=False, serial=SerialTransport, clock=time.monotonic):
    """A Link over Bluetooth if --ble was given, else over the serial port.

    On the serial port, waits for the firmware's boot line at --baud. If none
    arrives, the firmware's link rate (`n`) is probably the other one: the
    port is opened again at each other rate in BAUD_RATES, which resets the
    board again, until a boot line arrives. If none does, it goes on at
    --baud, as before this check."""
    if args.ble:
        return Link(BleTransport(args.ble_name, args.ble_char), passive=passive, clock=clock)
    rates = [args.baud] + [rate for rate in BAUD_RATES if rate != args.baud]
    for i, rate in enumerate(rates):
        link = Link(serial(args.port, rate), passive=passive, clock=clock)
        if link.wait_for_boot(BOOT_WAIT_S):
            if rate != args.baud:
                print("the firmware answered at %d baud, its link rate (`n`); pass --baud %d"
                      " or set TUMBLLER_BAUD=%d to skip the try at %d"
                      % (rate, rate, rate, args.baud), file=sys.stderr, flush=True)
            return link
        # Nothing is sent: at the wrong rate a stop would arrive as garbage.
        link.transport.close()
        following = rates[i + 1] if i + 1 < len(rates) else None
        print("no boot line at %d baud within %g s; %s"
              % (rate, BOOT_WAIT_S, "trying %d" % following if following
                 else "going on at %d (is this firmware on the board?)" % args.baud),
              file=sys.stderr, flush=True)
    return Link(serial(args.port, args.baud), passive=passive, clock=clock)


class Log:
    """Optional CSV of every report line, with the host time it arrived."""

    def __init__(self, path):
        self.file = open(path, "w", newline="") if path else None
        self.writer = csv.writer(self.file) if self.file else None
        if self.writer:
            self.writer.writerow(("host_s",) + FIELDS)

    def add(self, host_s, report):
        if self.writer:
            self.writer.writerow(["%.3f" % host_s] + [report[name] for name in FIELDS])

    def close(self):
        if self.file:
            self.file.close()


def pump(link, log, until, on_report=None, quiet=False):
    """Read from the link until `until` seconds have elapsed."""
    while link.elapsed() < until:
        for line in link.lines():
            report = parse_report(line)
            if report:
                log.add(link.elapsed(), report)
                if on_report:
                    on_report(link.elapsed(), report)
            if not (quiet and report):
                print("%8.3f %s" % (link.elapsed(), line), flush=True)


def cmd_monitor(args):
    # Over Bluetooth, watching sends nothing, so an untethered run goes on.
    link, log = open_link(args, passive=args.ble), Log(None)
    try:
        pump(link, log, args.seconds)
    finally:
        link.close()


def cmd_run(args):
    schedule = []
    for item in args.commands:
        when, _, command = item.partition(":")
        error = check_command(command)
        if error:
            sys.exit("refused '%s': %s" % (command, error))
        schedule.append((float(when), command))
    schedule.sort(key=lambda item: item[0])  # same-time commands keep listed order

    link, log = open_link(args), Log(args.log)
    try:
        for when, command in schedule:
            pump(link, log, when)
            link.send(command)
            print("%8.3f > %s" % (link.elapsed(), command), flush=True)
        pump(link, log, args.seconds)
    finally:
        link.close()
        log.close()


def cmd_sweep(args):
    hold = args.hold
    levels = list(range(args.step_mv, args.max_mv + 1, args.step_mv))
    plan = levels + [-mv for mv in levels]
    try:
        test_ms = sweep_test_ms(hold)
    except ValueError as error:
        sys.exit(str(error))
    samples = {}  # millivolts -> list of (host_s, left_mrad, right_mrad)
    current = [None]

    def collect(host_s, report):
        # Only count a report that shows this step's voltage on both motors.
        if (report["mode"] == 1 and report["left_mv"] == current[0]
                and report["right_mv"] == current[0]):
            samples[current[0]].append((host_s, report["left_mrad"], report["right_mrad"]))

    link, log = open_link(args), Log(args.log)
    try:
        pump(link, log, link.boot_s, quiet=True)
        link.send("r 4")
        link.send("v %d" % args.max_mv)
        pump(link, log, link.elapsed() + 0.3, quiet=True)
        for mv in plan:
            if mv == -levels[0]:
                current[0] = None
                link.send("s")  # let the wheels stop before reversing
                pump(link, log, link.elapsed() + 1.0, quiet=True)
            current[0] = None  # discard samples while the speed settles
            link.send("m %d %d %d" % (mv, mv, test_ms))
            pump(link, log, link.elapsed() + hold / 2, quiet=True)
            current[0] = mv
            samples[mv] = []
            pump(link, log, link.elapsed() + hold / 2, collect, quiet=True)
    finally:
        link.close()
        log.close()

    steps = {"left": [], "right": []}
    print(" volts   left rad/s  right rad/s")
    for mv in plan:
        rows = samples.get(mv, [])
        if len(rows) < 2:
            print("%6.2f   no data (was the battery on?)" % (mv / 1000))
            continue
        seconds = rows[-1][0] - rows[0][0]
        left = (rows[-1][1] - rows[0][1]) / 1000 / seconds
        right = (rows[-1][2] - rows[0][2]) / 1000 / seconds
        steps["left"].append((mv / 1000, left))
        steps["right"].append((mv / 1000, right))
        print("%6.2f   %10.2f  %11.2f" % (mv / 1000, left, right))

    for wheel, data in steps.items():
        for name, part in (("forward", [s for s in data if s[0] > 0]),
                           ("backward", [s for s in data if s[0] < 0])):
            fit = motor_fit(part)
            if fit:
                print("%s %s: %.3f V per rad/s, starts turning at about %.2f V"
                      % (wheel, name, fit[0], fit[1]))
            else:
                print("%s %s: not enough moving steps to fit" % (wheel, name))


def cmd_recorder(args):
    link = open_link(args)
    lines = []
    try:
        pump(link, Log(None), link.boot_s, quiet=True)
        link.send("l")
        # Quiet for RECORD_TIMEOUT, not a fixed total: at 9600 (`n 1`) the
        # firmware dumps at 5 lines a second, so a full record takes 16 s.
        deadline = link.elapsed() + RECORD_TIMEOUT
        while link.elapsed() < deadline:
            new = [line for line in link.lines() if line.startswith("rec") or line.startswith("err")]
            if new:
                deadline = link.elapsed() + RECORD_TIMEOUT
            lines += new
            if any(line in ("rec end", "rec none") or line.startswith("err") for line in new):
                break
    finally:
        link.close()

    if any(line.startswith("err") for line in lines):
        sys.exit("the board refused the dump (is it idle?): %s" % lines[-1])
    record = parse_record(lines)
    if record is None:
        sys.exit("no flight record on the board" if "rec none" in lines
                 else "incomplete flight record (%d lines)" % len(lines))
    end, hz, rows = record
    if not rows:
        sys.exit("the flight record is empty (run ended: %s)" % end)
    if args.log:
        with open(args.log, "w", newline="") as file:
            writer = csv.writer(file)
            writer.writerow(("t_s",) + RECORD_FIELDS)
            for row in rows:
                writer.writerow(["%.2f" % row["t_s"]] + [row[name] for name in RECORD_FIELDS])
    tilts = [abs(row["tilt_cdeg"]) for row in rows]
    print("run ended: %s; %d samples over %.1f s; largest tilt %.1f deg; last phase %d"
          % (end, len(rows), len(rows) / hz, max(tilts) / 100, rows[-1]["wander"]))
    for row in rows[-15:]:
        print("%6.2f s  tilt %6.1f deg  wheel %6.2f rad/s  yaw %5.2f rad/s  drive %5.2f V"
              "  phase %d  armed %d" % (row["t_s"], row["tilt_cdeg"] / 100,
                                         row["wheel_crad_s"] / 100, row["yaw_crad_s"] / 100,
                                         row["drive_mv"] / 1000, row["wander"], row["armed"]))


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    parser.add_argument("--port", default=os.environ.get("TUMBLLER_PORT", DEFAULT_PORT))
    parser.add_argument("--baud", type=int, choices=sorted(BAUD_RATES),
                        default=os.environ.get("TUMBLLER_BAUD", str(DEFAULT_BAUD)),
                        help="serial port rate: the firmware's link rate, set with `n`"
                             " (default %d)" % DEFAULT_BAUD)
    parser.add_argument("--ble", action="store_true",
                        help="connect over Bluetooth LE instead of the serial port; needs bleak")
    parser.add_argument("--ble-name", default=BLE_NAME,
                        help="name the module advertises (default '%s')" % BLE_NAME)
    parser.add_argument("--ble-char", choices=sorted(BLE_CHARS), default="ffe2",
                        help="characteristic to write commands to (default ffe2)")
    sub = parser.add_subparsers(dest="action", required=True)

    monitor = sub.add_parser("monitor", help="print what the firmware sends")
    monitor.add_argument("--seconds", type=float, default=10.0)
    monitor.set_defaults(func=cmd_monitor)

    run = sub.add_parser("run", help="send timed commands and print or log the replies")
    run.add_argument("--seconds", type=float, required=True)
    run.add_argument("--log", help="CSV file for the report lines")
    run.add_argument("commands", nargs="*", metavar="T:COMMAND")
    run.set_defaults(func=cmd_run)

    sweep = sub.add_parser("sweep", help="motor voltage sweep, wheels off the ground")
    sweep.add_argument("--max-mv", type=int, default=5000)
    sweep.add_argument("--step-mv", type=int, default=250)
    sweep.add_argument("--hold", type=float, default=1.0, help="seconds per step")
    sweep.add_argument("--log", help="CSV file for the report lines")
    sweep.set_defaults(func=cmd_sweep)

    recorder = sub.add_parser("recorder", help="read back the latest run's flight record")
    recorder.add_argument("--log", help="CSV file for the samples")
    recorder.set_defaults(func=cmd_recorder)

    args = parser.parse_args(argv)
    # argparse converts a string default with `type` but does not check it
    # against `choices`, so TUMBLLER_BAUD needs this.
    if args.baud not in BAUD_RATES:
        parser.error("TUMBLLER_BAUD must be one of %s" % ", ".join(map(str, sorted(BAUD_RATES))))
    try:
        args.func(args)
    except LinkLost as error:
        sys.exit(str(error))  # one line, not a traceback; a run's CSV is kept


if __name__ == "__main__":
    main()
