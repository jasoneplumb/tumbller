# Scan import, perimeter planning, and detours

## Import on the Mac

The operator takes a Polycam LiDAR scan and downloads the glTF export through Polycam. Prefer the clean 3D Floorplan layer if Polycam offers glTF for it. Use the textured 3D Scan geometry as the fallback, with more review where the mesh has gaps. Crop either input to the chosen room and close its doorway in the map. The Python importer consumes the local export as a folder containing `.gltf` and its geometry buffers, a ZIP containing that package, or a self-contained `.glb`. Capture sharing URLs can identify a source, but the driving pipeline starts from a local file. Preserve the source privately. The route bundle needs only the approved geometry and coordinates used for alignment. [Polycam export workflow](https://learn.poly.cam/hc/en-us/articles/29647691255316-How-to-Export-Polycam-Captures)

Use a glTF 2.0 loader and traverse the selected scene with composed node transforms. Decode static mesh positions and indices, including multiple primitives and mesh instances. Build the map from geometry. Ignore materials, image textures, cameras, and lights. Read required companion buffers from the local package and report missing dependencies, unsupported required geometry extensions, malformed transforms, or missing usable triangles before producing a route. For ZIP input, resolve members inside the package and reject paths that escape it. Resolve geometry dependencies locally. Test loader behavior on the supplied export before choosing a dependency or promising support for its compression profile. [glTF 2.0 specification](https://registry.khronos.org/glTF/specs/2.0/glTF-2.0.html)

glTF defines meters and a right-handed +Y-up coordinate system. For the host map, use +Z up and store XY geometry in meters with yaw zero along +X and positive yaw counterclockwise as seen from above. For a standard asset, `(x, y, z)` maps to `(x, -z, y)` before local origin translation and any verified axis correction. Record the applied transform and floor elevation. Confirm floor orientation and a known room length in the preview. A missing floor, flipped result, or scale discrepancy needs a corrected import or a recorded explicit correction before approval. A tape measure or a known room dimension can verify scale without any robot-mounted equipment. [glTF coordinate system](https://registry.khronos.org/glTF/specs/2.0/glTF-2.0.html#coordinate-system-and-units) · [Polycam export settings](https://learn.poly.cam/hc/en-us/articles/29647691255316-How-to-Export-Polycam-Captures)

## Turn a mesh into an approved room

1. Identify horizontal support surfaces with a robust plane fit to area-weighted triangles or samples. Show the selected floor and its alternatives in the preview. For the MVP, select one level, one room, and one connected floor region.
2. Propose the room envelope from the supported floor and wall faces at several heights above it. Project wall evidence into XY and prefer persistent alignments over isolated triangles. Combine this with the floor outline to recover concave corners and to avoid mistaking a furniture edge for the outer wall. A wall line or missing triangle alone gives insufficient evidence about walkable floor.
3. Overlay the boundary on a top-down mesh view. Let the operator trace or edit the shell where the scan is ambiguous, close doorways at the selected room limit, and mark holes, uncertain areas, and hazards as exclusions. Show openings and their virtual boundaries in the visualization. Record known floor area and the shell independently, and require verified floor support throughout the route.
4. Project mesh geometry that intersects the loaded robot's measured height and tilt envelope onto the floor as possible fixed obstacle footprints. Preserve narrow legs when present. Let the operator add obstacles missed by the scan, verify which planned segments are clear, and mark any drop or step as an exclusion. MVP approval requires a level, supervised room with physical exclusion of exposed drops. Coarse mesh gaps and missing low or thin obstacles remain unknown.

The single-room shell is the first stand-in for the whole-floor shell. On a later whole-floor map the loop follows the interior side of the exterior envelope. Internal walls remain obstacles, and verified open doorways can connect traversable areas. If the offset shell is broken into inaccessible pieces, show which sections cannot be covered by one loop. Treat room-by-room coverage as a separate route choice.

The approved map stores a version and map ID, source hash, scale and up-axis check, floor elevation, shell, confirmed floor polygon, static obstacle polygons, exclusions, and designated start position and heading reference. Save the reviewed geometry separately from the raw mesh so approvals are reproducible and editing exclusions does not require rescanning. A route is invalidated by geometry, clearance, or robot-footprint changes.

## The importer

`tools/mapimport.py` (package `tools/perimeter/`, standard library only) does the import and approval above. It has been tested on synthetic geometry only. A scan and everything made from it (review, map, preview) are private: keep them outside this repository.

```sh
tools/mapimport.py inspect SOURCE --review-out review.json --svg preview.svg
tools/mapimport.py approve SOURCE review.json --out map.json --svg map.svg
tools/mapimport.py check-scale map.json --span X0 Y0 X1 Y1 TAPE --span X0 Y0 X1 Y1 TAPE
```

`inspect` lists the horizontal levels, the chosen floor (with its height spread and tilt, and the support tolerance taken from them), the floor's outline (the proposed shell) and the footprints of geometry in the height band, and writes a review file to fill in. `--up-axis`, `--scale`, `--origin` and `--floor` correct the import.

**One room of a whole-floor scan.** `--room X0 Y0 X1 Y1` (a box) or `--room-file FILE` (a JSON list of `[x, y]`, a polygon) gives the room in map coordinates, after the `--up-axis`, `--scale` and `--origin` corrections. It is applied first: only floor whose 5 cm cell centre is inside it counts, the shell and holes come from the largest connected piece of that, and only footprints inside that shell are proposed. The preview draws the selection (dotted) over the whole scan, and the places where the selection cuts through floor (green); `inspect` lists them as `opening through floor`, and the review file holds them as `_proposed_doorways_xy_m`. Cut edges within 20 cm of each other (a stair-stepped cut from a slanted selection edge, or holes and noise in the floor beyond it) are one opening, drawn as one straight segment between its two farthest corners, and openings shorter than `--min-opening` (default 0.3 m; a cell or two is scan noise) are dropped. A selection edge that crosses wide open floor is therefore one long opening; check it before closing it. Copy the ones that are doorways into `closed_doorways_xy_m`. The review records the selection as `room_selection_xy_m`, so `approve` with it checks that the shell stays inside it, and records it in the map's `checks`. Prefer a box or a polygon that follows the wall, so the cut is where the wall is.

```sh
tools/mapimport.py inspect SOURCE --room 0 0 4 3 --review-out review.json --svg preview.svg
```

`approve` fails until the review is complete and passes these checks:

| Review keys | Rule |
| --- | --- |
| `map_id`, `start_xy_m`, `start_yaw_ccw_rad` | Required. The start is on the confirmed floor, outside obstacles and exclusions. The clockwise heading is the reverse of the counterclockwise one. |
| `up_axis_confirmed` | `true`, set after looking at the preview. |
| `measurements` (`from_xy_m`, `to_xy_m`, `tape_m`) | Every span within max(5 cm, 2%) of its tape value, with at least two differing in direction by 30° or more. |
| `room_shell_xy_m`, `confirmed_floor_xy_m` | The traced shell. The confirmed floor defaults to the shell and may not leave it. Every 5 cm cell of it, outside obstacles and exclusions, has scanned floor under it. |
| `closed_doorways_xy_m` | Segments with both ends on the shell (within 5 cm). One that crosses the room side cuts the shell there, keeping the side with the start. |
| `added_obstacles_xy_m`, `dismissed_footprints_xy_m`, `exclusions_xy_m` | Detected footprints become obstacles unless a point inside one dismisses it; dismissals are recorded in the map. |
| `height_band_m`, `wall_margin_m` | Default 0.02 to 0.6 m above the floor, and 5 cm: geometry that close to the shell is taken as the wall. The robot has not been measured for either. |
| `up_axis`, `scale`, `origin_xy_m`, `floor_elevation_m` | The corrections, recorded in the map. |
| `floor_fit` | How `inspect` found the floor: `plane` (fitted) or `level` (named with `--floor`). `approve` finds the floor the same way from `floor_elevation_m`. Absent means `level`. |
| `room_selection_xy_m` | Optional. The room selected from a whole-floor scan; every shell vertex must be inside it (within 5 cm). |

The floor is found as the dominant horizontal surface, not as one of the levels: a seed at the height window holding the most area (the lowest one with at least a quarter of the best), then a least-squares plane fitted to the triangles it supports, repeated until the set settles, keeping only the largest connected stretch of floor so a separate flat surface at about the same height is not taken as floor. A scanned floor with height noise or a slight tilt (up to 3 degrees; a steeper fit is refused and the floor is taken as level) is therefore one floor. The support tolerance is three standard deviations of the floor's height about that plane, at least 3 cm and at most 8 cm. When the spread asks for more than 8 cm, `inspect` says so and floor outside the limit is left out, so check the preview. `--floor` names a level instead and takes it as level with the 3 cm tolerance. The review records which was done (`floor_fit`), and `approve` repeats it: for a fitted floor it starts the same fit at the recorded elevation, so the floor under the approved shell is the one `inspect` showed. In the level list, `inspect` marks every level that holds part of the floor, since a noisy or tilted floor spans several; a level is all the flat geometry at one height, so a marked level can also hold a separate surface that is not floor. The walls and the height band are measured from the plane's height at the centre of the floor. A triangle that is part of the floor (fitted, or named with `--floor`; only its connected stretch) is never an obstacle, even when it lies inside the height band (the tolerance can reach 8 cm, the band starts at 2 cm): floor membership decides, because raising the band by the tolerance would also hide real low obstacles. `inspect` prints the band used.

Limits of the importer: the proposed shell follows the scanned floor on a 5 cm grid, so slanted walls come out stepped, and wall faces are drawn in the preview but not fitted. Trace the shell by hand where that is not good enough. A footprint follows the occupied area on the same grid: the height-band geometry is rasterised to 5 cm cells (a solid whose sides stand in the band is filled between its faces, but only where they bound a closed solid: the faces must look away from the fill, by triangle winding, and close it along both the row and the column of the cell, so a wall that looks into the room, an unmatched face, or a solid that is open on one axis fills nothing and the floor between it and the furniture stays free; a mirrored node has its winding reversed, as glTF specifies, but a scan whose winding is inverted keeps only the cells beside its faces) and each connected occupied region is traced as it is, so an L-shaped wall run stays an L and the floor in its crook stays free, to within a cell. Footprints may therefore be non-convex; the map, the route planner and the replay accept simple non-convex polygons. A region that encloses floor is cut into polygons that share an edge, so no footprint covers the enclosed floor. A face seen edge on that is not part of a solid, or a post thinner than a cell, is kept as the cells within 5 mm of it. Compressed, quantised, sparse, skinned, morphed and GPU-instanced geometry is refused.

## Plan and follow the loop

Use a conservative circular footprint centered at the axle midpoint for the first test. Measure the furthest horizontal extent of either wheel, chassis, stand, phone, and mount through the allowed loaded tilt and turn range. Separately measure the clearance needed for balance oscillation, measured map and pose error, and turn or stop overshoot. Use Tumbller's measured 32.5 mm wheel radius for encoder scale and the separately measured loaded footprint for clearance. On the stock robot, a nominal 0.155 m/s step previously peaked at 0.37 m/s, so use measured peak and stopping behavior under the mounted payload when computing clearance and speed limits. [Plant measurements](https://github.com/jasoneplumb/tumbller/blob/2ed189e20b8999b8e46dc2b88c88fe3e8cb10b97/docs/simulation.md#simulation-against-the-robot) · [Drive measurements](https://github.com/jasoneplumb/tumbller/blob/2ed189e20b8999b8e46dc2b88c88fe3e8cb10b97/docs/behaviour.md#status)

Find the area available to the axle center by eroding verified floor and inflating fixed obstacles and exclusions by the footprint radius plus the measured error allowance. Keep a configurable extra standoff between the swept robot and the walls. For a supervised trial, 0.15 m extra standoff and a 0.10 m/s command cap are starting values for bench validation, subject to achieved pose, clearance, speed, and stopping performance. Show the requested and effective axle-to-wall offsets in the preview.

Offset the exterior shell inward to produce the nominal axle loop. Choose the ring that contains the agreed start on a validated segment and preserves coverage of the intended shell. If an offset splits the room or a fixed obstacle interrupts the ring, try a reviewed bypass inside the approved area for the axle center and report the wall segment where the configured standoff could not be maintained. Reject a loop that cannot be closed. Round corners only after validating the swept footprint. For tight corners, use a validated planned stop-and-turn at a clear pose. Sample or analytically check every segment, including the closure and turns.

Store a single ordered, closed path and derive the opposite direction by reversing the traversal and pointing the robot forward along that traversal. Start from a designated straight segment with room for placement error and stopping. Set start pose and require a heading match to the selected direction. Track progression by ordered segments or local arc length so proximity to another wall, parallel segment, or the start cannot trigger a jump. Mark completion when one full loop of ordered progress is accounted for and the robot returns near the start while meeting the configured position and heading tolerances. Report skipped perimeter distance on any bypass.

The Mac follows the active segment using the iPhone-derived axle pose, a short forward lookahead, and bounded forward speed and yaw-rate requests. Apply rate limits through corners. Recheck the upcoming swept corridor and required stopping distance on each control update. At a stop, command zero forward speed and zero turn rate while the robot continues balancing. The existing timed drive and link watchdog provide independent expiry. Reaching a zero setpoint can still involve movement during settling, which is included when measuring the stop envelope. [Firmware drive interface](https://github.com/jasoneplumb/tumbller/blob/2ed189e20b8999b8e46dc2b88c88fe3e8cb10b97/fw/main.c#L23) · [Watchdog and BLE telemetry](https://github.com/jasoneplumb/tumbller/blob/2ed189e20b8999b8e46dc2b88c88fe3e8cb10b97/docs/host-tool.md#over-bluetooth)

## The route planner

`tools/routeplan.py` plans the loop on an approved map. It has been tested on synthetic geometry only, and the footprint radius and error allowance have no defaults because neither has been measured on the loaded robot. A route and preview made from a scan are private, like the map.

```sh
tools/routeplan.py map.json --footprint-radius R --error-allowance E --out route.json --svg route.svg
```

- The axle centre stays at least footprint radius + error allowance + standoff (default 0.15 m) from walls, doorway closures, obstacles and exclusions. The standoff applies to obstacles as well as walls.
- Corners are not rounded: each is a stop and turn in place.
- The map's start must be within 5 cm of the loop, with its heading within 5° of the counterclockwise direction there and 0.3 m of straight loop on both sides (`--start-run`). The error message gives the nearest loop point.
- Where an obstruction takes the loop off the line along the walls, the report names it, the stretch of wall, and the lengths skipped and driven instead. Wall that the clearance cuts off altogether is reported as not covered. Either way the route is written only with `--accept-bypass`, after looking at the preview (exit status 2 without it).
- The route file holds both directions and records the clearance values and a hash of the map geometry.
- Ordered progress (`perimeter.Progress`) searches only from the progress already made to 0.3 m ahead, ignores poses more than 0.15 m off the loop, and completes within 0.15 m and 15° of the start after the whole loop.

Limits: corners of slanted or irregular geometry are kept a little farther off than the offset; a passage exactly twice the offset wide counts as closed; wall counts as reached when the loop passes within 1.41 times the offset (plus 5 cm) on its room side, so sharp corners are reported as not covered.

## Detour around a new obstruction

Fuse fresh phone depth into a small XY occupancy grid, with a 0.05 m candidate cell size to validate on real returns. Use calibrated camera intrinsics and frame-synchronous camera pose. Use occupied, observed free, and unknown states for live observations. Mark credible nonfloor returns in the robot's swept height band as occupied. Derive observed-free cells from valid line of sight and positive floor support at the relevant heights and distances. Apply a per-cell age limit measured for the intended speed and environment. Previously seen cells under or beside the robot carry forward only while their age and pose uncertainty fit the tested allowance. Low-confidence, occluded, and expired data remain unknown. A missing ultrasonic echo or unobserved cell cannot clear a corridor. Use the stock front ultrasonic and binary IR readings as independent vetoes and phone depth to establish the geometry of a bypass. [Apple ARKit scene depth](https://developer.apple.com/documentation/arkit/arframe/scenedepth) · [Tumbller obstacle tests](https://github.com/jasoneplumb/tumbller/blob/2ed189e20b8999b8e46dc2b88c88fe3e8cb10b97/docs/behaviour.md#wander)

1. Brake to a balanced stop when a new obstacle or uncertainty intersects the braking corridor. The required sight distance includes travel during capture, transport and command expiry, measured forward excursion while settling, and an error allowance. When visible distance decreases, slow before it falls below that requirement.
2. Hold position and update the local map from multiple fresh views. A slow look-around turn is allowed only after confirming the rotation's swept footprint and stopping margin. During the first demo, use a stationary box in the path with a clear, observable bypass into the room.
3. Make a bounded A* search from the stopped axle pose to a forward rejoin candidate on the current lap. Use heading states with checked forward arcs and in-place turns so the robot can actually drive the path. Intersect recent observed-free space with approved static free space. Inflate obstacles, unknown regions, and exclusions by the footprint and error allowance before search, with sweep checks on diagonal moves and any simplified segment. Penalize extra length, proximity to obstacles, and skipped perimeter distance. Prefer the nearest safe rejoin. Only permit forward driving, with turns validated through the same swept-footprint checks used for the main loop.
4. If no rejoin can be verified from the stopped pose because the obstruction hides the route behind it, the robot may make a short look-again move: drive the start of a candidate bypass as far as current observations verify it, stop, and observe again from there. Each move stays inside recent observed-free space and approved static free space, with the same inflation, forward-only motion, and freshness, clearance, and braking checks as a detour. A move is made only if it goes far enough to change the view. It does not advance lap progress. Allow a configured number of moves per obstruction, 3 as a starting value, then repeat the search. Unknown space is never driven to find out what it holds.
5. Follow the detour with the normal freshness, clearance, and braking checks still active. Rejoin after matching the planned direction at the selected point, then resume the lap. Report both bypassed arc length and total wall coverage.
6. Stay stopped and report the cause if the system cannot verify a route once the look-again moves are used up or none is available, tracking or communication becomes stale, a hazard or unknown region blocks the bypass, or the detour exceeds its configured search window. When observations show a moving obstruction or a person or pet enters the area, hold position and wait for the area to clear. Resume only from valid pose with a safe forward plan. A timeout can request operator help.

## The detour replay

`tools/replay.py` runs one lap in 2D on the synthetic room, with things in the way that the map does not have, and writes the trace. No robot or phone is involved.

```sh
tools/replay.py obstruction --direction cw --svg trace.svg --json trace.json
```

The scenarios (`clear`, `obstruction`, `near-start-ccw`, `near-start-cw`, `blockage`, `cul-de-sac-ccw`, `cul-de-sac-cw`, `occluded`) are in [fixtures/replay-scenarios.json](fixtures/replay-scenarios.json). Exit status 0 means the lap completed, 2 that the robot stayed stopped.

- A 5 cm grid holds occupied, observed-free and unknown cells, fed by a simulated forward depth sensor (4 m, 90°, hidden behind whatever it hits). Cells older than 30 s are unknown.
- The robot follows the loop at up to 0.10 m/s and 0.8 rad/s. It stops for anything occupied within 0.6 m along the loop, or unknown space in the part of that corridor it faces. It looks around only if the turn is verified clear.
- The search is an A* over position and heading, with forward steps, forward arcs and turns in place. Live occupied and unknown cells are inflated by the footprint radius and error allowance (plus up to a cell diagonal); walls, static obstacles and exclusions keep the loop's full offset, standoff included. The rejoin is at most 3 m of loop ahead, never past the end of the lap, on a path of at most 5 m.
- **Looking from more than one place.** A box across the loop hides the loop behind it, so no rejoin there can be verified from where the robot stopped. When the search fails, the robot drives up to 3 times along the verified start of a hoped-for way round and looks again, as step 4 of the design allows. A move must take the axle at least 0.15 m. These moves cross only observed-free cells and do not advance the lap. Once a detour is verified the robot follows it, rejoins and resumes the lap. `--max-looks 0` holds position instead, and the `obstruction` scenario then stays stopped.
- A stop names its cause: `blocked` (nothing within the search window, even if unseen space were clear), `unverified` (a way round may exist but has not been seen) or `search window exceeded` (the state limit). Lap progress is unchanged.
- The report gives the arc bypassed and the wall passed by the parts of the loop that were driven.

Limits: the robot is kinematic, with exact pose and instant stops. Balance, overshoot, latency, tracking error, moving obstacles, the ultrasonic and IR vetoes and waiting for an area to clear are not modelled. The sensor values, braking distance, age limit and clearances are made up. A detour whose turn at the stop is unverified, such as one needed right at the start, is not attempted.

## Geometry and navigation tests

| Case | Expected result |
| --- | --- |
| Synthetic rectangle with a doorway and a surveyed wall length | Normalize units, close the designated room boundary, produce two valid traversal directions from one loop. |
| Nested glTF transforms, companion buffers, rotation, and deliberate bad metadata | Preserve actual positions and scale on valid input. Reject missing buffers or request a scale or axis correction on ambiguous cases. |
| Concave shell, alcove, incomplete floor, and thin furniture | Retain room shape and uncertainty. Approve only passages with verified floor support. Preview and review an explicit trace or exclusion where needed. |
| Wall standoff larger than a narrow aisle or turn clearance | Fail route validation or show the bypass and uncovered perimeter before motion. |
| New stationary obstacle with observed room-side space | Stop before the obstacle, validate a detour, rejoin ahead in the selected direction, and log the skipped arc. Repeat with the loop reversed. |
| Obstacle blocks the corridor, or the apparent bypass is occluded | Remain stopped. Require a fresh positive observation to clear the detour. |
| Near start early in the lap or near a parallel segment | Keep ordered progress and require an actual closure at the end of the loop. |

Include a synthetic glTF fixture and approved map in the public project. Record only local run logs by default. This allows automated parser, clearances, and detour tests without redistributing a scan of someone's home. Validate the shared scan privately if a complete geometry export becomes available.
