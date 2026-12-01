#!/usr/bin/env python3
"""Slice the robot's telemetry CSVs by time, mode and column.

    logcut.py summary FILE
                        rows, duration, report rate, each mode's rows and
                        unbroken runs, and the column list
    logcut.py slice FILE [--from T] [--to T] [--cols a,b,...] [--mode N]
                     [--every N]
                        the rows between two times (inclusive), only those
                        in mode N, every Nth of them, with the named
                        columns, as CSV on stdout
    logcut.py transitions FILE --col NAME [--mode N]
                        each time the column's value changes: when, from
                        what, to what, and how long the old value held

Columns are named, never positional, and are matched against the header, so
a file's column order does not matter. The time column is `host_s` in logs
from `tumbller.py run` and `t_s` in flight records from `tumbller.py
recorder`; times given and printed are in it. Values are printed as recorded:
the wheel columns of the logs in data/ are not scaled to true units (see
data/README.md, "Encoder count"; `fit.read_log` does that for balance rows).

Line ends may be CRLF. Python standard library only.
"""

import argparse
import csv
import os
import sys

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))

import fit  # noqa: E402

TIME_COLUMNS = ("host_s", "t_s")
MODE_RUNS_SHOWN = 4  # mode runs listed by `summary`, each with its span


class LogError(Exception):
    """A file or an argument that does not fit the log."""


class Log:
    """A telemetry CSV: its columns, its time column, and its rows as
    (seconds, {column: value}) in file order, the form `fit.window` takes."""

    def __init__(self, columns, time_column, rows):
        self.columns = columns
        self.time_column = time_column
        self.rows = rows


def read(path):
    with open(path, newline="") as handle:
        reader = csv.reader(handle)
        header = next(reader, None)
        if not header:
            raise LogError("%s: empty file" % path)
        columns = [name.strip() for name in header]
        time_column = next((name for name in TIME_COLUMNS if name in columns), None)
        if time_column is None:
            raise LogError("%s: no time column (%s)" % (path, " or ".join(TIME_COLUMNS)))
        rows = []
        for line, values in enumerate(reader, start=2):
            if not values:
                continue
            row = dict(zip(columns, (value.strip() for value in values)))
            try:
                rows.append((float(row[time_column]), row))
            except (KeyError, ValueError):
                raise LogError("%s:%d: bad %s %r"
                               % (path, line, time_column, row.get(time_column)))
    return Log(columns, time_column, rows)


def check_columns(log, names):
    unknown = [name for name in names if name not in log.columns]
    if unknown:
        raise LogError("no column %s; the columns are %s"
                       % (", ".join(unknown), ",".join(log.columns)))


def in_mode(log, rows, mode):
    if mode is None:
        return rows
    check_columns(log, ["mode"])
    return [row for row in rows if row[1]["mode"] == str(mode)]


def cut(log, start=None, end=None, columns=None, mode=None, every=1):
    """The header and rows of a slice. The time column comes first whether
    or not it is asked for."""
    columns = list(columns) if columns else list(log.columns)
    check_columns(log, columns)
    if every < 1:
        raise LogError("--every must be 1 or more")
    columns = [log.time_column] + [name for name in columns if name != log.time_column]
    rows = log.rows
    if start is not None or end is not None:
        rows = fit.window(rows, -float("inf") if start is None else start,
                          float("inf") if end is None else end)
    rows = in_mode(log, rows, mode)[::every]
    return columns, [[row[1].get(name, "") for name in columns] for row in rows]


def transitions(log, column, mode=None):
    """(seconds, old value, new value, seconds the old value held) for each
    change of the column's value. The first row starts the first value, with
    an empty old value and no hold."""
    check_columns(log, [column])
    changes = []
    since = None
    previous = None
    for seconds, row in in_mode(log, log.rows, mode):
        value = row.get(column, "")
        if since is None:
            changes.append((seconds, "", value, None))
        elif value != previous:
            changes.append((seconds, previous, value, seconds - since))
        else:
            continue
        since, previous = seconds, value
    return changes


def summary(log):
    """Lines describing the log."""
    lines = ["rows: %d" % len(log.rows)]
    if log.rows:
        first, last = log.rows[0][0], log.rows[-1][0]
        lines.append("%s: %.3f to %.3f (%.3f s)" % (log.time_column, first, last, last - first))
        if len(log.rows) > 1 and last > first:
            lines.append("rate: %.1f rows/s" % ((len(log.rows) - 1) / (last - first)))
    if "mode" in log.columns:
        lines.extend(mode_lines(log))
    lines.append("columns: " + ",".join(log.columns))
    return lines


def mode_runs(log):
    """{mode: (rows, [(first, last), ...])}, a span for each unbroken run of
    rows in that mode."""
    runs = {}
    previous = None
    for seconds, row in log.rows:
        mode = row.get("mode", "")
        count, spans = runs.setdefault(mode, (0, []))
        if mode == previous:
            spans[-1] = (spans[-1][0], seconds)
        else:
            spans.append((seconds, seconds))
        runs[mode] = (count + 1, spans)
        previous = mode
    return runs


def mode_lines(log, shown=MODE_RUNS_SHOWN):
    """A line per mode: its rows and its runs, the first `shown` of them
    with their spans."""
    lines = []
    runs = mode_runs(log)
    for mode in sorted(runs, key=lambda value: (len(value), value)):
        count, spans = runs[mode]
        text = ", ".join("%.3f to %.3f" % span for span in spans[:shown])
        if len(spans) > shown:
            text += ", and %d more (transitions --col mode)" % (len(spans) - shown)
        lines.append("mode %s: %d rows in %d run%s: %s"
                     % (mode, count, len(spans), "" if len(spans) == 1 else "s", text))
    return lines


def write_csv(header, rows, out):
    writer = csv.writer(out, lineterminator="\n")
    writer.writerow(header)
    writer.writerows(rows)


def cmd_summary(args, out):
    out.write("\n".join(summary(read(args.file))) + "\n")


def cmd_slice(args, out):
    columns = [name.strip() for name in args.cols.split(",")] if args.cols else None
    header, rows = cut(read(args.file), args.start, args.end, columns, args.mode, args.every)
    write_csv(header, rows, out)


def cmd_transitions(args, out):
    log = read(args.file)
    rows = [("%.3f" % seconds, old, new, "" if held is None else "%.3f" % held)
            for seconds, old, new, held in transitions(log, args.col, args.mode)]
    write_csv((log.time_column, "from", "to", "held_s"), rows, out)


def main(argv=None, out=None):
    out = out or sys.stdout
    parser = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    commands = parser.add_subparsers(dest="command", required=True)

    sub = commands.add_parser("summary", help="rows, duration, modes and columns")
    sub.add_argument("file")
    sub.set_defaults(func=cmd_summary)

    sub = commands.add_parser("slice", help="rows by time, mode and column, as CSV")
    sub.add_argument("file")
    sub.add_argument("--from", dest="start", type=float, help="first time, s (inclusive)")
    sub.add_argument("--to", dest="end", type=float, help="last time, s (inclusive)")
    sub.add_argument("--cols", help="comma-separated column names (default all)")
    sub.add_argument("--mode", type=int, help="only rows in this mode (2 is balance)")
    sub.add_argument("--every", type=int, default=1, help="every Nth row (default 1)")
    sub.set_defaults(func=cmd_slice)

    sub = commands.add_parser("transitions", help="each change of a column's value")
    sub.add_argument("file")
    sub.add_argument("--col", required=True, help="the column to follow, e.g. wander")
    sub.add_argument("--mode", type=int, help="only rows in this mode")
    sub.set_defaults(func=cmd_transitions)

    args = parser.parse_args(argv)
    try:
        args.func(args, out)
    except BrokenPipeError:
        # Output piped into `head`: stop quietly, and keep Python's exit
        # flush from failing on the closed pipe.
        os.dup2(os.open(os.devnull, os.O_WRONLY), sys.stdout.fileno())
        return 0
    except (LogError, OSError) as error:
        print("logcut.py: %s" % error, file=sys.stderr)
        return 1
    return 0


if __name__ == "__main__":
    sys.exit(main())
