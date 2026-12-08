# Tumbller perimeter navigation

**Design draft · 30 November 2026**

Drive one supervised lap along the inside wall boundary of a single room, clockwise or counterclockwise. The operator places and aims Tumbller at a marked start. If a stationary obstacle blocks the offset wall route, Tumbller should stop, find a clear inward bypass, and rejoin the lap ahead. The longer-term target is the inside of the exterior walls of one floor, with interior connectors where the layout requires them.

## Architecture

```text
Polycam 3D Floorplan glTF ──> Mac map import and route preview
                                      │
Mounted iPhone ── local Wi-Fi ──> Mac Python navigator ── BLE ──> Tumbller
ARKit pose + LiDAR depth          map, pose, occupancy           balance and motors
                                      ↑                              │
                                      └──── encoders, yaw, range, IR ┘
```

Polycam is used once to capture the room. A small native iPhone companion runs ARKit while the phone rides in a passive mount. The Mac owns map import, alignment, route planning, control, and logging. Tumbller keeps its 200 Hz balance loop and receives short-lived velocity and yaw-rate commands through the existing Bluetooth interface. The first implementation can use the stock project firmware after confirming the bench gates in [Validation](validation.md).

## Scan layers

Polycam can produce a textured **3D Scan** and an architectural **3D Floorplan**. The textured scan can have gaps in its reconstructed surfaces. The architectural layer gives the floor, wall faces, openings and furniture as separate geometry. Use the architectural layer as the first candidate for an indoor route and the textured scan as the fallback, and confirm the boundary and exclusions in plan view before enabling motion. [Polycam Space Mode](https://learn.poly.cam/hc/en-us/articles/36655587097620-How-to-Use-Space-Mode-with-LiDAR-enabled-devices)

A real capture is a scan of someone's home. The capture, its export, and every value derived from them (dimensions, layout, scale-check results) stay on the operator's machine and out of this public repository, as [Map import](map-and-route.md) asks. Before an export drives the robot, check privately its scale against tape measures and its geometry in a top-down overlay (milestone 1 in [Validation](validation.md)); the [map importer](map-and-route.md#the-importer) has its handling of scene transforms and node names tested on the synthetic fixture only. This directory includes a synthetic glTF and geometry reference in [fixtures/](fixtures/README.md), so implementation can start with a known map. [Polycam export instructions](https://learn.poly.cam/hc/en-us/articles/29647691255316-How-to-Export-Polycam-Captures)

## First run

1. Export the 3D Floorplan layer as glTF if Polycam offers it for that layer. Keep any accompanying buffers with the export. Import locally on the Mac.
2. Select the room and approve its inside wall faces, doorway closures, obstacles, and floor exclusions. Compare the map against two tape measurements. Preview both travel directions and a start pose on a straight section.
3. Secure the iPhone and start the companion in the foreground. Place the axle center at the marked point and aim along the selected direction. The Mac locks the map alignment after a stationary pose and coverage check.
4. Enable balance and explicitly start the lap on the Mac. The navigator follows the offset loop, pauses to plan a verified bypass when needed, and finishes at the start gate. Zero travel and turn targets keep the robot balancing until the operator supports and powers it down.

## Design defaults

The first trial assumes a level hard floor, a clear stop area, physically excluded stairs and drops, a supervising operator, and an existing local Wi-Fi network. The owner reports the intermittent motor fault resolved. A wheel check on 2026-12-04 found the right drive dragging; turning the wheels by hand reduced it but did not fully clear it ([Behaviour](../behaviour.md), #11). Verify both wheels and the loaded balance on the actual unit before route tests. The loaded footprint, wall offset, speed limits, and stop envelope must be measured on the loaded robot before route tests; none has been measured yet, and the figures in these documents are starting values for that validation. Numerical timing and performance targets in these documents are initial test criteria.

The design uses a native iPhone sensing app while keeping all navigation decisions on the Mac. It accepts manually reviewed geometry and a marked start for the first room. Runtime sensing covers the immediate drive corridor, with a stopped scan before committing to detours and, where an obstruction hides the way round, a few short moves through verified free space to look again. This makes missed observations an explicit reason to hold instead of treating the entire Polycam mesh as current free space.

## Documents and examples

- [Map import, bidirectional route, and detours](map-and-route.md)
- [iPhone sensing, mount calibration, and alignment](iphone.md)
- [Mac control, Bluetooth integration, and stop behavior](mac-control.md)
- [Validation and implementation milestones](validation.md)
- [Synthetic fixture and route preview](fixtures/README.md)

Repository references in the design target [Tumbller revision 2ed189e](https://github.com/jasoneplumb/tumbller/tree/2ed189e20b8999b8e46dc2b88c88fe3e8cb10b97). Of this design, only the offline parts are implemented (#10): the [map importer](map-and-route.md#the-importer) (`tools/mapimport.py`), the [route planner](map-and-route.md#the-route-planner) (`tools/routeplan.py`) and a [2D detour replay](map-and-route.md#the-detour-replay) (`tools/replay.py`), tested on synthetic geometry by `make test`. The phone companion and the navigator do not exist, and nothing here has run on the robot. The example scene and route are for offline validation.
