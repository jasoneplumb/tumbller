# tumbller

## Quality gate

`make gate` must exit 0 before a change is pushed. It runs `make test`,
`make avr-check`, `make fw` and `make seeds`, logs each to `build/gate/`, and
ends with one line, for example:

    gate: OK (test OK, avr-check OK, fw OK, seeds OK; firmware: 31868 of 32256 bytes)

Judge the result by the exit code, not by grepping the output. On a failure,
read the step's log in `build/gate/`. To try other noise seeds, use
`make seeds SEEDS="..."`, not a hand-written loop.

Nothing in the gate touches a board. Do not run `make flash`.

## Telemetry analysis

To slice the CSVs in `data/`, use `tools/logcut.py` (it reuses `fit.window`),
not `csv.DictReader` or `awk -F,` one-offs. It names columns from the header,
handles CRLF line ends, and reads both `host_s` logs and `t_s` flight records:

    tools/logcut.py summary data/FILE.csv          # rows, duration, modes, columns
    tools/logcut.py slice data/FILE.csv --from 10 --to 20 --cols tilt_cdeg,wander --mode 2 --every 5
    tools/logcut.py transitions data/FILE.csv --col wander

Values are printed as recorded; the wheel columns are not scaled to true units
(data/README.md, "Encoder count"). For balance rows in true units, use
`fit.read_log`.
