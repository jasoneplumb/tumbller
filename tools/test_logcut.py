"""Tests for the telemetry slicer. No board needed."""

import contextlib
import glob
import io
import os
import sys
import tempfile
import unittest

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))

import fit  # noqa: E402
import logcut  # noqa: E402

# A short telemetry log with CRLF line ends, like many of the logs in data/:
# idle, then balance with the wander phase stepping 0, 1, 1, 2.
LOG = ("host_s,mode,tilt_cdeg,wander\r\n"
       "0.00,0,-79,0\r\n"
       "0.02,0,-40,0\r\n"
       "0.04,2,10,0\r\n"
       "0.06,2,12,1\r\n"
       "0.08,2,11,1\r\n"
       "0.10,2,9,2\r\n")


def run(*argv):
    out = io.StringIO()
    with contextlib.redirect_stderr(io.StringIO()):
        status = logcut.main(list(argv), out)
    return status, out.getvalue()


class Fixture(unittest.TestCase):
    def setUp(self):
        handle = tempfile.NamedTemporaryFile("w", suffix=".csv", newline="", delete=False)
        handle.write(LOG)
        handle.close()
        self.path = handle.name
        self.addCleanup(os.unlink, self.path)


class Read(Fixture):
    def test_strips_crlf_and_keys_rows_by_time(self):
        log = logcut.read(self.path)
        self.assertEqual(log.columns, ["host_s", "mode", "tilt_cdeg", "wander"])
        self.assertEqual(log.time_column, "host_s")
        self.assertEqual(log.rows[-1], (0.10, {"host_s": "0.10", "mode": "2",
                                                "tilt_cdeg": "9", "wander": "2"}))

    def test_rejects_a_file_with_no_time_column(self):
        with open(self.path, "w") as handle:
            handle.write("mode,tilt_cdeg\n2,10\n")
        with self.assertRaises(logcut.LogError):
            logcut.read(self.path)


class Slice(Fixture):
    def test_cuts_by_time_inclusive_with_the_time_column_first(self):
        status, out = run("slice", self.path, "--from", "0.04", "--to", "0.08",
                          "--cols", "wander,tilt_cdeg")
        self.assertEqual(status, 0)
        self.assertEqual(out, "host_s,wander,tilt_cdeg\n"
                              "0.04,0,10\n0.06,1,12\n0.08,1,11\n")

    def test_moves_the_time_column_first_when_it_is_asked_for_later(self):
        header, _ = logcut.cut(logcut.read(self.path), columns=["wander", "host_s"])
        self.assertEqual(header, ["host_s", "wander"])

    def test_filters_by_mode_then_takes_every_nth(self):
        status, out = run("slice", self.path, "--mode", "2", "--every", "2",
                          "--cols", "tilt_cdeg")
        self.assertEqual(status, 0)
        self.assertEqual(out, "host_s,tilt_cdeg\n0.04,10\n0.08,11\n")

    def test_window_is_fit_window(self):
        log = logcut.read(self.path)
        _, rows = logcut.cut(log, 0.02, 0.06, ["host_s"])
        self.assertEqual([row[0] for row in rows],
                         [row[1]["host_s"] for row in fit.window(log.rows, 0.02, 0.06)])

    def test_names_the_columns_when_one_is_unknown(self):
        status, out = run("slice", self.path, "--cols", "tilt,wander")
        self.assertEqual((status, out), (1, ""))
        with self.assertRaisesRegex(logcut.LogError, "no column tilt; the columns are host_s,"):
            logcut.cut(logcut.read(self.path), columns=["tilt"])


class Transitions(Fixture):
    def test_reports_each_change_and_how_long_the_old_value_held(self):
        status, out = run("transitions", self.path, "--col", "wander")
        self.assertEqual(status, 0)
        self.assertEqual(out, "host_s,from,to,held_s\n"
                              "0.000,,0,\n"
                              "0.060,0,1,0.060\n"
                              "0.100,1,2,0.040\n")

    def test_follows_only_the_rows_in_a_mode(self):
        changes = logcut.transitions(logcut.read(self.path), "mode", mode=2)
        self.assertEqual(changes, [(0.04, "", "2", None)])


class Summary(Fixture):
    def test_reports_rows_duration_modes_and_columns(self):
        status, out = run("summary", self.path)
        self.assertEqual(status, 0)
        self.assertEqual(out.splitlines(), [
            "rows: 6",
            "host_s: 0.000 to 0.100 (0.100 s)",
            "rate: 50.0 rows/s",
            "mode 0: 2 rows in 1 run: 0.000 to 0.020",
            "mode 2: 4 rows in 1 run: 0.040 to 0.100",
            "columns: host_s,mode,tilt_cdeg,wander",
        ])

    def test_gives_each_run_of_a_recurring_mode_its_own_span(self):
        """Balance, a fall to idle, balance again: mode 2's span is two
        runs, not one from its first row to its last."""
        modes = "2202220"
        log = logcut.Log(["host_s", "mode"], "host_s",
                         [(i / 10, {"host_s": str(i / 10), "mode": mode})
                          for i, mode in enumerate(modes)])
        self.assertEqual(logcut.mode_lines(log), [
            "mode 0: 2 rows in 2 runs: 0.200 to 0.200, 0.600 to 0.600",
            "mode 2: 5 rows in 2 runs: 0.000 to 0.100, 0.300 to 0.500",
        ])
        self.assertEqual(logcut.mode_lines(log, shown=1)[1],
                         "mode 2: 5 rows in 2 runs: 0.000 to 0.100, "
                         "and 1 more (transitions --col mode)")


class RecordedLogs(unittest.TestCase):
    def test_every_log_in_data_reads(self):
        """Both the host_s telemetry logs and the t_s flight records."""
        paths = sorted(glob.glob(os.path.join(fit.ROOT, "data", "*.csv")))
        self.assertTrue(paths)
        for path in paths:
            with self.subTest(path=os.path.basename(path)):
                log = logcut.read(path)
                self.assertTrue(log.rows)
                self.assertTrue(all("\r" not in name for name in log.columns))

    def test_balance_rows_match_fit_read_log(self):
        path = os.path.join(fit.ROOT, fit.TAP_LOG)
        _, rows = logcut.cut(logcut.read(path), columns=["tilt_cdeg"], mode=2)
        self.assertEqual([float(row[1]) / 100 for row in rows],
                         [row[1] for row in fit.read_log(path)])


if __name__ == "__main__":
    unittest.main()
