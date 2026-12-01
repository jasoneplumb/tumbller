# Security

## Reporting a vulnerability

Report it privately through GitHub: the repository's **Security** tab, then
**Report a vulnerability**. Please do not open a public issue for it. Expect a
first reply within a week.

In scope: the firmware under `fw/` and `core/`, and the host tool and scripts
under `tools/` and `scripts/`. That includes anything that lets a Bluetooth or
serial peer drive the robot in ways the README and `docs/` do not document,
or keeps the motors running after the link watchdog should have stopped them.

## The Bluetooth link is not authenticated

The firmware accepts commands from whichever peer is connected to the DX-BT16
module, including the ElegooKit phone app, and the link carries no
authentication. Anyone in range who connects first can drive the robot. This is how
the hardware works, not a vulnerability. Switch the robot off when you are not
using it.

## Physical safety

`make flash` and `scripts/stock.sh restore` start a balancing controller the
moment the write finishes. Lift the robot or switch off the motors first. The
firmware is experimental: keep it away from stairs, table edges and people.
