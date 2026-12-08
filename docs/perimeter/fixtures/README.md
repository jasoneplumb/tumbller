# Synthetic single-room fixture

Open [the route preview](route-preview.svg) in a browser for a plan view. It uses the illustrative coordinates in [single-room-map.json](single-room-map.json). The example shows counterclockwise travel. Starting from the same axle position and reversing the ordered loop and heading produces the clockwise lap.

[The glTF scene](single-room.gltf) references [single-room.bin](single-room.bin). Keep both files together. It contains a 5 m × 4 m notched room with a doorway gap between x = 2.20 m and x = 3.15 m on its south wall. The scene has nested translations, an off-origin wall and floor mesh, and one fixed obstruction. In the design's map frame the world-space glTF coordinates convert as (x, −z, y), with the floor at zero.

The map JSON provides reviewed geometry, the virtual doorway closure, the reference loops in each direction, and an example of a box appearing after the scan. The dashed section in the second panel is the 2.30 m nominal arc bypassed by the detour. The numerical routes illustrate geometry and progress checks. Corner smoothing, actual footprint, tracking uncertainty, LiDAR coverage, and stopping clearance must be validated before physical runs.

[replay-scenarios.json](replay-scenarios.json) holds synthetic things in the way for the [detour replay](../map-and-route.md#the-detour-replay), with made-up clearance values.

The fixture is synthetic and contains no household geometry or textures.
