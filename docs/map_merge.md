English · [한국어](map_merge_KO.md)

# map_merge: one new map out of saved maps

> **Summary**: `MapMergeNode` places saved maps on each other by the walls they share and writes one new map. The first map keeps its coordinates and the originals are only read. If a map cannot be placed for sure, nothing is written and the answer says why. It runs only when it is called.

## Use

```cpp
#include "srf_cartographer/nodes/map_merge_node.hpp"
srf_cartographer::MapMergeNode merge(context, "map_merge", {{"maps_directory", maps}});  // the folder of map_server, map_saver and map_catalog
```

The **Map** panel of srf-map (web, Qt, terminal) calls it: load the map to keep, press **Merge maps**, check the others. In code it is the action `map_merge`; goal, feedback and result are `std_msgs/String` with JSON:

| | JSON |
|---|---|
| goal | `{"maps": ["a", "b"], "name": "new"}` |
| feedback | `{"progress": 0.4, "stage": "aligning b"}` |
| result | `{"ok", "reason", "name", "maps": [{"name", "x", "y", "yaw", "overlap_m2", "overlap_share", "matched_m", "agreement", "wall_offset_cm", "runner_up", "floor_offset_cm"}], "files", "left_out"}` |

`x`, `y`, `yaw` place that map in the first one. `floor_offset_cm` is there only when both 3D maps have floor in the same place. Canceling the action stops it and leaves nothing behind. Another App calls it after `srf_map::register_codecs()`.

A map of another robot is copied over first (`map_catalog/get_map_file`, `put_map_file`); the panel does that and deletes its copy afterwards.

## How a map is placed

1. The map is turned in steps of 1.5°, and at each step every shift is scored at once (FFT): walls on walls count for it, walls where the other map saw free space count against it. Only the face of a wall (blocked cells next to free ones) counts, and single specks do not: the inside of a big blocked area would fit anywhere.
2. The best 40 places are refined with the scan matcher of the node, then scored in both directions.
3. The best place is taken only if all of these hold:

| Check | Accepted |
|---|---|
| area both maps know (`overlap_m2`), and its share of the smaller map (`overlap_share`) | 10 m² or more, and 0.3 or more |
| walls in common (`matched_m`: cells on the face of a wall that agree × cell size) | 5 m or more |
| share of the walls in the common area that agree (`agreement`) | 0.7 or more |
| score of the best *other* place, divided by the best (`runner_up`) | 0.8 or less |

The last one refuses a square room, which fits just as well turned by 180°. With three or more maps, each map is placed on what is merged so far, so A and C may touch only through B.

## What is in the new map

| File | |
|---|---|
| `map.yaml`, `map.pgm` | the cells of both. Where they differ, a wall wins over free space |
| `surface.ply` | points and faces of all maps, only if every map has the file |
| `keyframe_clouds.bin` | all clouds, only if every map has the file |
| `markers.yaml` | all markers and zones, moved. A name used twice gets the map's name behind it. The start marker is the one of the first map |
| `map.id` | new, given by map_catalog when the map shows up in the list |
| `slam_state.bin`, `splats.ply` | **not merged**, and listed in `left_out`. Without `slam_state.bin` the camera cannot find its place in the new map by itself: give an `initialpose` |

Everything is written to `maps_directory/.merging/<name>` and renamed at the end, so a half-written map never shows up in the list.

## Accuracy

**Where these maps come from: simulated recordings only, no real ones.** The rules and thresholds above were chosen on the first set and then left alone for the second.

Second set, not used for choosing: the office recordings and three new short walks (office, shared office, classroom). The results of an earlier version on some of the office maps had been seen before.

| Pairs of maps | Pairs | Merged in the right place | Refused | Merged in the wrong place | Error, median / worst |
|---|---|---|---|---|---|
| different places | 52 | – | 52 | 0 | – |
| same place, recorded separately, walked the other way | 6 | 6 | 0 | 0 | 5.3 / 10.0 cm |
| same place, one recording cut by time | 17 | 15 | 2 | 0 | 3.7 / 7.9 cm |
| same place, at least one map is bent | 45 | 0 | 45 | 0 | – |

First set, used for choosing: shared office and maze.

| Pairs of maps | Pairs | Merged in the right place | Refused | Merged in the wrong place | Error, median / worst |
|---|---|---|---|---|---|
| different places | 77 | – | 77 | 0 | – |
| same place, two recordings on the same path | 10 | 5 | 5 | 0 | 11.7 / 21.8 cm |
| same place, one recording cut by time | 20 | 18 | 2 | 0 | 6.1 / 15.7 cm |
| same place, at least one map is bent | 46 | 0 | 46 | 0 | – |

New walk of the shared office against the maps of the first set: 10 pairs, 5 right (2.4 / 4.9 cm), 5 refused, 0 wrong.

- **Bent** means 0.3 m rms or more against the true walk. **A bent map made with a camera alone is almost always refused**: of the 91 pairs with a bent map in the two tables, none was merged. That has to be solved in SLAM.
- Two recordings on the same path are not two separate walks: the simulator walks one route per world, and only the sensor or the noise differs.
- The six pairs recorded separately are one new office map (an 11 m walk that then got stuck at a door) against six pieces of the older recording. The new walks start elsewhere and go the other way, but mostly along the same corridors: in the shared office 84 to 93 % of the way is within 0.3 m of the old one. Really different paths are not measured.
- Every pair that was merged shares 0.44 or more of the smaller map. Between 0.3 and 0.44 nothing is known.
- The closest call among different places: two bent maps, of the shared office and the maze, share 0.49 and agree by 0.78. Only the last check refused them (another place fits as well, 0.94).
- Not measured: real recordings, how thick the walls get, and how far the 3D heights are apart.
