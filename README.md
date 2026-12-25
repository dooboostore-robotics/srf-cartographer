English · [한국어](README_KO.md)

# srf-cartographer — 2D SLAM (mapping + localization)

**It draws the map, and finds itself on it.** 2D SLAM in C++ from a lidar, a depth camera, or both. A smaller port of Cartographer. [See it on the site](https://dooboostore-robotics.github.io/package/srf-cartographer).

![2D map of a room with walls, a robot and red lidar dots](docs/images/front/hero.jpg)

*A map made with a lidar, in the web viewer. Gray is free floor, red dots are what the lidar sees now. Simulation.*

| Make a map | Or use one | Without a lidar |
|---|---|---|
| Drive through a new place once. The map grows as you go. | On a saved map it only corrects where the robot is. | A hand-held depth camera works too. When it gets lost is in [Measured](#measured). |

## Try it: the wheels were wrong

The robot stands at x 1.30, y 1.10 and is turned by 0.10. The wheels say something else, 11 cm away. The walls put it right to within one cell of the map, 5 cm:

```text
guess: x 1.22, y 1.17, yaw 0.05
found: x 1.33, y 1.13, yaw 0.10
```

```cpp
#include <algorithm>
#include <cmath>
#include <cstdio>
#include "srf_cartographer/scan_matcher.hpp"
using namespace srf_cartographer;

// one turn of a lidar in an empty room, 4 x 3 m
ScanPoints look_around(double x, double y, double yaw) {
  ScanPoints scan;
  for (double a = 0.0; a < 6.28; a += 0.0175) {
    const double c = std::cos(a + yaw), s = std::sin(a + yaw);
    const double range = std::min(std::max((4 - x) / c, -x / c),
                                  std::max((3 - y) / s, -y / s));
    scan.push_back({range * std::cos(a), range * std::sin(a)});
  }
  return scan;
}

int main() {
  ProbabilityGrid map(0.05);  // 5 cm cells
  ScanPoints walls = look_around(1.0, 1.0, 0.0);
  for (auto& [x, y] : walls) x += 1.0, y += 1.0;
  map.insert({1.0, 1.0}, walls);

  const Pose2 guess{1.22, 1.17, 0.05};  // the wheels slipped: 11 cm and 3 degrees off
  const auto [found, score] = match(map, look_around(1.30, 1.10, 0.10), guess);
  std::printf("guess: x %.2f, y %.2f, yaw %.2f\n", guess[0], guess[1], guess[2]);
  std::printf("found: x %.2f, y %.2f, yaw %.2f\n", found[0], found[1], found[2]);
}
```

With cells of 2 cm instead, 18 of 100 starts around the true place ended more than 5 cm off; with 5 cm, none. That is this made-up room and a single scan, and why is not known yet.

The room is made up here. On a robot, create `CartographerNode` as in the [example](#example). Build it as in [Build](#build).

## What is inside

> **Summary**: Corrects the robot pose by fitting lidar scans to an occupancy grid (scan matching) and publishes the `map → odom` TF. A depth-camera point cloud (`points_topic`) and camera visual odometry (`visual_topic`) can be added as inputs. In `mapping` mode it builds a new map and publishes it on the `map` topic; in `localization` mode it only corrects the pose against an existing map. A simplified port of cartographer_ros (2D).


Part of the [srf family](https://github.com/dooboostore-robotics/srf#the-srf-family): one static library, `srf_cartographer` (CMake target `srf_cartographer::srf_cartographer`), built on [srf-engine](https://github.com/dooboostore-robotics/srf-engine) and [srf-tf](https://github.com/dooboostore-robotics/srf-tf). Moved out of srf-engine (was `srf_engine/nodes/cartographer.hpp` · `srf_engine/cartographer/`, `srf_engine::nodes::Cartographer` · `srf_engine::cartographer::`). The node name, parameters, topics and TF are unchanged.

## Build

Put srf-engine, srf-tf and srf-point-cloud-reconstruction next to this repo (or pass `-DSRF_ENGINE_DIR=` / `-DSRF_TF_DIR=` / `-DSRF_POINT_CLOUD_RECONSTRUCTION_DIR=`; without them they are fetched from GitHub once):

```bash
git clone https://github.com/dooboostore-robotics/srf-engine.git
git clone https://github.com/dooboostore-robotics/srf-tf.git
git clone https://github.com/dooboostore-robotics/srf-point-cloud-reconstruction.git   # its TSDF and mesher build the faces of a saved map
git clone https://github.com/dooboostore-robotics/srf-cartographer.git && cd srf-cartographer
cmake -S . -B build -DCMAKE_BUILD_TYPE=Release
cmake --build build -j 4
ctest --test-dir build --output-on-failure      # srf_cartographer_tests
```

In your project, after srf-engine and srf-tf (and srf-point-cloud-reconstruction, if you add it yourself):

```cmake
add_subdirectory(../srf-cartographer srf_cartographer)
target_link_libraries(my_robot PRIVATE srf_cartographer::srf_cartographer)
```

## When to use

- When **building a map** of a new place (`mode=mapping`).
- When you want to keep track of **where the robot is** on a saved map (`mode=localization`, with [map_server](https://github.com/dooboostore-robotics/srf-map/blob/main/docs/map_server.md)/[map_catalog](https://github.com/dooboostore-robotics/srf-map/blob/main/docs/map_catalog.md) publishing the map).
- For navigation that needs an accurate map-frame pose (`map → base_footprint`) even when wheel odometry slips.

![2D map of a simulated room in the web viewer: gray is free space, dark edges are walls, red dots are the current lidar scan, with the SLAM panel on the right](docs/images/map-lidar-room.png)

*Mapping in simulation with an LDS-03 lidar, seen in the web viewer.*

## Flow diagram

The part of the TF tree this node is responsible for:

```mermaid
flowchart LR
    map -- "this node" --> odom -- "odometry<br/>(ekf …)" --> base_footprint -- "tf_static" --> base_scan
```

```mermaid
flowchart LR
    S["scan<br/>(LaserScan)"] --> C[cartographer_node]
    P["points<br/>(depth camera)"] --> C
    M["map (latched)<br/>map published by map_server"] --> C
    IP["initialpose<br/>(2D Pose Estimate)"] --> C
    TF["tf / tf_static"] --> C
    C -- "tf: map → odom<br/>(every tf_publish_period_sec)" --> T[TF]
    C -- "map (latched, mapping mode)" --> V[viewer · map_saver · nav2]
    C -- "slam_status (latched)<br/>idle/mapping/localization" --> V
```

Modes:

```mermaid
stateDiagram-v2
    [*] --> mapping: default
    mapping --> localization: mode parameter changed
    localization --> mapping: (restarts on a new empty map)
    mapping --> idle
    localization --> idle
    idle --> mapping
    idle --> localization
    note right of idle: ignores scans · publishes no TF/map
    note right of localization: matches against the map received on the map topic
```

Processing one scan:

```mermaid
flowchart TD
    A["scan or cloud arrives"] --> Q{"skip?"}
    Q -- "yes" --> X["keep the last<br/>correction"]
    Q -- "no" --> G{"map empty?"}
    G -- "yes, localization" --> X
    G -- "no" --> M["search around<br/>the predicted pose"]
    M --> SC{"score ≥<br/>min_score?"}
    SC -- "yes" --> UP["take the pose found"]
    SC -- "no" --> REJ["keep the predicted<br/>pose, rejected + 1"]
    UP & REJ --> MO["map → odom"]
    G -- "yes, mapping" --> MO
    MO -- "mapping, and moved<br/>by motion_filter" --> ADD["add to the map"]
```

Skipped are: `idle`; all but every `match_every`-th scan; no TF; less than 1 cm and 0.5° of movement since the last match, if that was under `stationary_match_period` ago; fewer than 10 valid points.

Parts, threads, one map from start to save, and the states: [architecture](docs/architecture.md). Measured accuracy and time: [Measured](#measured).

## How it works

### 1. Occupancy grid (ProbabilityGrid)

- Each cell accumulates the "probability of being a wall" as **log-odds**. Cells a ray passes through get −0.4 (toward free), the end-point cell gets +0.85 (toward wall), and values are clamped to −2.0 ~ 3.5.
- Cells are created only when needed. Unknown cells have probability 0.5.
- When published as a map message, the grid is cropped to the smallest rectangle containing every touched cell and converted to probability 0~100 (−1 if unknown).
- **Unknown cells (`fill_holes_2d`, off by default; for viewing only)**, two ways. **A diameter in m**: a group of connected unknown cells becomes free (0) when every cell around it is free (below 50) and the circle holding it is smaller than the given diameter. A group that touches a wall-side cell, even at a corner, or the edge of the map stays unknown, and gaps in walls are never closed. Only the published `map` changes: matching, submaps and loop closing never see it. **A saved map does contain the filled cells** (map_saver writes the `map` it receives), and so does localization in that map.
  - **`surface`**: decides the unknown cells of the *saved* map from the faces built on save (needs those faces and `fill_holes_3d`), and only from faces the camera saw: such a face between `points_min_height` and `points_max_height` makes the cell a wall; a seen face at floor height makes it free, unless any face, seen or filled, crosses that height range. Every other cell stays unknown. A filled face is a guess: it never makes a wall or a floor, so the area outside the room is not painted. Observed cells never change. The live `map`, matching and loop closing are not touched. `map.pgm` is rewritten when the faces are done, so a map loaded before that must be loaded again.
  - **Before turning it on**: do not let a robot plan in such a map. In four simulated classrooms (2026-12-23; exact poses, nothing moved, `fill_holes_3d: full`), 97 % of the cells `surface` newly called free were really free and 95 % of those it called objects were objects; of the cells the camera itself saw as free, 87–88 % were. The newly free cells also join gaps that were already wrong in the map: places a robot of 18 cm radius seems able to reach but cannot grew from 3650 to 4508 cells in the four rooms together. The diameter way at 0.3 was right for 45–51 % (two rooms, measured earlier), and on a real hand-held recording 66 % of the cells it filled (under 30 cm) had objects above them.
- When a saved map (`OccupancyGrid`) is received, cell values (0~100) are converted to probability (clamped to 0.01~0.99) → log-odds to build the grid. **Rotation of the map origin is ignored.**

### 2. Scan matching

Searches a grid around the predicted pose (`map_to_odom ∘ sensor pose in odom`) for the pose at which the scan points **best land on cells with high wall probability**.

- Three passes, progressively finer: (5 cm, 0.025 rad) → (1.25 cm, 0.00625 rad) → (3 mm, 0.0015 rad). The first pass covers `±linear_search_window` and `±angular_search_window`; later passes cover only half the previous pass's step.
- Score = average wall probability at the point positions (bilinear interpolation).
- **delta cost**: if `matcher.translation_delta_cost_weight` (wt) or `matcher.rotation_delta_cost_weight` (wr) is greater than 0, the score is multiplied by `exp(−(wt·translation² + wr·rotation²))`. The farther from the predicted pose, the lower the score, so a few points from people or objects not on the map can't drag the pose sideways.
- Scan points are evenly downsampled to about `num_matching_points` (for speed).
- If the score is below `min_score`, the match is discarded (`rejected()` increments) and the odometry prediction is trusted as is.

### 3. Relocalization — widening the search window

In the following cases, **the very next match** searches wider than usual.

| When | Search window |
|---|---|
| On switching to `mapping` or `localization` mode (start pose unknown) | normal window × 5 |
| `initialpose` received with zero covariance (rough click on screen) | normal window × 5 |
| `relocalize_after_rejects` narrow matches in a row rejected (off by default) | `relocalize_linear_window`, `relocalize_angular_window` |
| `initialpose` with covariance | position: `max(linear_search_window, min(3·σxy, 1.0 m))`<br/>angle: `max(angular_search_window, min(3·σyaw, 0.6 rad))` |

When the wide match itself is rejected, it is tried again every second, also at rest.

`σxy = √max(cov[0], cov[7])`, `σyaw = √cov[35]`. In other words, a small covariance never narrows the search below the normal window. For example, if [map_catalog](https://github.com/dooboostore-robotics/srf-map/blob/main/docs/map_catalog.md) announces a saved pose with σ 10 cm and 5°, it searches `max(0.1, 0.3) = ±0.3 m` in position and `max(6°, 15°) = ±15°` in angle.

### 4. initialpose

On receiving `initialpose` (`PoseWithCovarianceStamped`; `header.frame_id` must be `map_frame`), it combines it with the current `odom → tracking_frame` TF to recompute `map → odom` immediately, and turns on the "relocalization" above. If the `odom → tracking_frame` TF isn't available yet, it warns and ignores the message.

### 5. When standing still

Once localized, if the sensor has moved less than **1 cm and 0.5°**, matching is skipped and the last correction is used (saves CPU; the map doesn't change during mapping either). Every `stationary_match_period` (4 s) it matches once anyway, so a start pose that was a little off is corrected while standing. With `odom_static` it always matches.

### 6. Inserting into the map (mapping)

After matching, a scan is inserted into the grid only if the robot has moved at least `motion_filter_max_distance` or turned at least `motion_filter_max_angle` since the last inserted pose. The updated map is published on the `map` topic (latched) every `map_publish_period_sec`. If its own map comes back in on the `map` topic (same stamp and size), it is ignored.

### 7. TF publishing

Every `tf_publish_period_sec` (when not `idle` and localized at least once), it publishes `map → odom` stamped with the current time. If `tf_smoothing` is greater than 0, each publish moves from the previous value toward the target by only the `tf_smoothing` fraction.

### 8. Point cloud input (optional)

Besides the lidar scan, the node takes the `points` cloud and mixes it in, in both `mapping` and `localization`:

- Each cloud is moved to `odom`, cut to the height band and dropped onto the floor (one point per map cell). So a low curb or a table top the lidar plane misses becomes scan-like 2D points.
- Clouds that come less than 0.09 s after the last one used are skipped (about 10 per second are used).
- Every scan is matched together with the latest cloud (if its stamp is within 0.5 s; odometry covers the motion in between). The cloud gets half the matching points of the scan, because a narrow dense view would otherwise pull the match.
- In `mapping`, cloud points are put into the map as occupied cells that lidar rays do not clear (the lidar cannot see that height). A cell seen once therefore stays, even if the thing is moved away.
- With no scan for 1 s (a robot without a lidar), the cloud alone is matched. A camera sees little, so only the directions across the visible surfaces are held.
- **Build the map and localize with the same inputs.** On a map made from the lidar alone, cloud points fall on free cells and lower the score; set `points_topic` to `""` there.

### 9. Visual odometry and landmarks (`visual_topic`, optional)

- About 10 frames per second are used. Motion comes from feature matches against a keyframe; a result more than 0.3 m or 20° from the odometry prediction is discarded. Frames where the camera moved relative to the base (an arm) are not used.
- Keyframes of newly seen places are kept as landmarks (at most 400, oldest dropped first). Seeing one again snaps to it, undoing accumulated error.
- Landmarks loaded by `load_state` are cleared once a frame arrives in `mapping`.

### 10. 3D surface map (`map_surface_topic`, optional)

- In `mapping`, when a cloud used in a match is inserted into the map (after moving by `motion_filter`), its 3D points are accumulated in `map` coordinates: any height, filtered only by `points_min_range` and the exclude regions. One point (the latest) per `map_surface_save_resolution` cell; gray if the cloud has no color.
- Publishing thins them to `map_surface_resolution`. Points between `points_min_height` and `points_max_height` are output only where the 2D grid says wall (probability > 0.65); this applies to `surface.ply` too.
- When a loop closes, the accumulated points move with the keyframe that inserted them. Removed objects stay. Changing `mode` discards them and publishes an empty cloud. In `localization` nothing is accumulated: the topic shows only the current cloud.
- **Small holes (`fill_holes_3d`, `full` by default: only the faces written on save)**: a number (diameter in m) fills gaps inside flat surfaces of the published cloud with points at the same spacing, coloured from the points around them. Gaps open to the outside, gaps between objects, clutter that is not a surface, and gaps up to two cells wide are left alone. Between `points_min_height` and `points_max_height` a point is added only where the published 2D map says wall, and none above it, so the 2D costmap gains no obstacle (3D costmap layers can gain voxels inside those wall cells). `surface.ply` never contains these points. `full` does not fill points: from points alone, an unseen area cannot be told from a passage. It fills only the faces below. It runs every 2 s at most (cost in [Measured](#measured)).
- **Faces (come with the 3D map)**: setting `map_surface_topic` also turns these on. An app whose 3D map comes from another node (srf-point-cloud-reconstruction) turns them on alone by setting `map_mesh_memory_mb`. In `mapping`, the cloud of every keyframe is kept in memory with its 6-DoF sensor pose, thinned to the nearest point per viewing direction (about 90 KB per keyframe). When the map is saved, `write_state` writes them with the loop-corrected poses to `keyframe_clouds.bin` (40 MB for a 93 s walk) and answers. In the background a mesh is then built from that file with srf-point-cloud-reconstruction on the CPU and added to `surface.ply`: cell `map_surface_resolution`, depth up to 4 m, holes filled per `fill_holes_3d` (closed completely by default). Closing them takes time and memory while saving: for a 132 s hand-held walk (514 keyframes, 2 cm cells; measured 2026-12-23) one PC core took 43 s and 1.2 GB with `none`, 66 s and 1.8 GB with `full`. A Raspberry Pi will be several times slower (not measured there); set `fill_holes_3d: none` if that is too much. Filled faces carry `property uchar filled` = 1.
  - It takes half the CPU cores at low priority (Linux), so mapping and driving come first. That 93 s walk took, on one core of a PC (2026-12-23): 40 s at 2 cm, 21 s at 3 cm, 10 s at 5 cm (12 s with `full`). Expect a few times that on a Raspberry Pi (not measured) and use 5 cm there.
  - Progress and result are in `diagnostics` as `<node>: map_mesh` (`state` building · done · failed, `percent`, `map`). Files are replaced only when finished. If the App stops before that, the points and `keyframe_clouds.bin` are there, and the next `load_state` of that map builds the faces again.
  - The vertices of the faces are not map points: readers of points (map_server's `map_surface_loaded`, and through it the costmap) skip them. To other programs the file is a standard PLY mesh.
  - Above the memory limit, the keyframes that moved least are dropped first. Nothing is written to disk before saving. Only depth cameras give faces; a 360° lidar's clouds are kept but not meshed. Views with nothing at wall height are not keyframes and leave gaps.
- Saving is `write_state`; loading is done by map_server of [srf-map](https://github.com/dooboostore-robotics/srf-map#readme) (`map_surface_loaded`).

## Interface

### Topics

| Direction | Name | Type | QoS | Description |
|---|---|---|---|---|
| In | value of `scan_topic` (default `scan`) | `sensor_msgs/LaserScan` | `QOS_DEFAULT` | Lidar |
| In | `map` | `nav_msgs/OccupancyGrid` | `QOS_LATCHED` | Map for localization |
| In | value of `points_topic` (default `points`) | `sensor_msgs/PointCloud2` | `QOS_SENSOR_DATA` | What a depth camera sees now, in the sensor frame with the robot's own body removed (published by [srf-point-cloud-reconstruction](https://github.com/dooboostore-robotics/srf-point-cloud-reconstruction)). Optional |
| In | value of `visual_topic` | `sensor_msgs/PointCloud2` | `QOS_SENSOR_DATA` | Colored cloud for visual odometry. Not subscribed if `""` |
| In | `robot_description` | `std_msgs/String` | `QOS_LATCHED` | URDF for the body self-filter; when `points_topic` or `visual_topic` is set |
| In | `initialpose` | `geometry_msgs/PoseWithCovarianceStamped` | `QOS_DEFAULT` | Manual/automatic initial pose |
| In | `tf`, `tf_static` | `tf2_msgs/TFMessage` | `QOS_TF` / `QOS_TF_STATIC` | `odom → sensor`, `odom → tracking_frame` |
| Out | `tf` | `tf2_msgs/TFMessage` | `QOS_TF` | `map_frame → odom_frame` |
| Out | `map` | `nav_msgs/OccupancyGrid` | `QOS_LATCHED` | Mapping mode only |
| Out | `slam_status` | `std_msgs/String` | `QOS_LATCHED` | Current mode |
| Out | `map_path` | `nav_msgs/Path` | `QOS_LATCHED` | Keyframe poses (`tracking_frame` in `map_frame`, each with the stamp of its cloud or scan) as corrected by the last loop closure, like rtabmap's `mapPath`. Published only when a loop closes, empty when a new map starts. srf-point-cloud-reconstruction rebuilds its 3D map from it. Off with `enable_map_path` |
| Out | `diagnostics` | `diagnostic_msgs/DiagnosticArray` | `QOS_DEFAULT` | Once a second: `<node>: loop` (what `loop_stats()` says) and, after a save, `<node>: map_mesh` |
| Out | value of `map_surface_topic` | `sensor_msgs/PointCloud2` (xyz rgb, `map_frame`) | `QOS_LATCHED` | 3D map; only when changed, at least 2 s apart. None if `""` |

### Parameters

| Name | Type | Default | Validation | Description |
|---|---|---|---|---|
| `map_frame` | string | `"map"` | | |
| `odom_frame` | string | `"odom"` | | |
| `tracking_frame` | string | `"base_footprint"` | | Body frame that initialpose refers to |
| `scan_topic` | string | `"scan"` | | Read at construction only (read-only). `""` = no lidar; `scan_topic` and `points_topic` cannot both be empty (the constructor throws) |
| `points_topic` | string | `"points"` | | Read at construction only (read-only). `""` = lidar only |
| `points_min_height` · `points_max_height` | double | `0.05` · `0.5` | | Height band (m, `odom` z) of the cloud points that are used; below is the floor, above is what the robot drives under |
| `body_clear_radius` | double | `0.0` | 0 ≤ x < 2 | While mapping, mark the cells within this radius (m) of the robot as free (0 = off). For robots whose only sensor cannot see under itself (a camera): the path it drove stays unknown otherwise |
| `visual_topic` | string | `""` | | Read-only. Visual odometry: a colored point cloud (x y z rgb, as the sensor publishes it; points with rgb 0 have no color and are left out). Features seen in two clouds give the motion between them, and where it differs from odom, map → odom is corrected at once — turning no longer twists the pose when odom is off. Empty = off (nothing is computed) |
| `odom_static` | bool | `false` | | The odom frame knows nothing of the motion (a hand-held camera: `odom → base` is a fixed TF). Scan matching is normally skipped while odom says the robot has not moved; with this on it matches every cloud, from the last pose as the prediction. Use it with `matcher.translation_delta_cost_weight` = `matcher.rotation_delta_cost_weight` = 0 and a wider search window |
| `enable_map_path` | bool | `true` | | Publish `map_path` when a loop closes |
| `wall_yaw_lock` | bool | `false` | | Take the heading from the direction of the walls: the map's wall direction (mod 90°) minus the direction of the walls in view. No error accumulates over turns, for rooms with right-angled walls and a narrow sensor. Ignored when it differs from the expected heading by more than 8° |
| `points_self_filter_padding` | double | `0.0` | 0 ≤ x < 0.5 | Drop cloud points on the robot's own body: each URDF link's collision shape (from `robot_description`), inflated by this much (m), placed by TF at the cloud's stamp — arm and gripper included. `0` = off. `package://` meshes are found through the App's `context.packages()` (`Context::Options::packages`) |
| `points_exclude_boxes` | string | `""` | | Regions to drop from the cloud (the robot's own body, or any area you choose): boxes attached to TF frames, so a box on an arm or gripper link follows it. Format `frame:cx,cy,cz,sx,sy,sz;frame:…` (center and size in that frame, m), e.g. `end_effector_link:0,0,0,0.16,0.16,0.08;base_link:0,0,0.1,0.4,0.35,0.3`. Also keeps visual odometry from tracking the robot's own parts |
| `points_min_range` | double | `0.0` | ≥ 0 | Cloud points nearer the sensor than this are dropped (the robot's own arm or gripper, noise inside a depth camera's minimum range). Set it when `points_topic` is the sensor's own cloud instead of a self-filtered one |
| `points_max_range` | double | `0.0` | ≥ 0 | Read at construction only. Cloud points farther from the sensor than this are dropped (0 = no limit). A depth camera's far noise (glass, shiny floor) otherwise draws free-space streaks past the walls |
| `transform_timeout` | double | `0.0` | 0 – 1 | Read at construction only. Wait this long (s) for the odom pose at the cloud's own time, as in `slam_toolbox`. Set it when odom is computed from the same cloud (ICP odometry): the cloud arrives first, so without waiting it is drawn at the previous pose and its image features are lost to `VisualLoopCloser` |
| `points_angle_increment` | double | `0.0` | 0 ≤ x < 0.5 | Read at construction only. Draw the published map from only the nearest cloud point in each direction bin of this width (rad) around each sensor, as `pointcloud_to_laserscan` does (0 = draw all). Table tops and far noise then leave a thin front outline instead of filled areas. Matching and loop closing while mapping still use every point; localization in such a map uses the nearest points |
| `points_floor_slope` | double | `0.0` | 0 ≤ x < 1 | Raise the lower bound by this much per metre from the sensor (tan of the sensor's tilt error): a slightly tilted camera sees the far floor lifted, which would be drawn as walls |
| `map_surface_topic` | string | `""` | | Read-only. Topic the 3D map cloud is published on (usually `map_surface`). `""` = no 3D is accumulated |
| `map_surface_resolution` | double | `0.02` | > 0 | Cell size (m) of what is published on `map_surface_topic` (live view · costmap) |
| `map_surface_save_resolution` | double | `0.005` | > 0 | Cell size (m) the 3D points are accumulated at; also the density of `surface.ply` written on `write_state` |
| `fill_holes_3d` | string | `"full"` | `none`, `full` or a diameter > 0 (m) as text | Fill holes smaller than this in the published 3D points and in the faces written on save; `full` closes the faces completely and leaves the points alone. In yaml quote the number: `"0.15"` |
| `map_mesh_memory_mb` | double | `200.0` with `map_surface_topic`, `0.0` without | ≥ 0 | Memory limit (MB) for the keyframe clouds from which the faces of `surface.ply` are built when the map is saved (also written as `keyframe_clouds.bin`). `0` = nothing kept, no faces |
| `occluded_clear_m` | double | `0.0` | ≥ 0 | For the faces built on save. When > 0, surfaces measured earlier that lie behind a surface seen again, within this distance (m), are erased (same meaning as in srf-point-cloud-reconstruction). `0` keeps them, so floor seen behind low walls stays, but the old surface of an object moved toward the camera stays too. It goes away once the object has left and the place is seen through again. `1.5` also erases walls and floor seen before: 8 % of the cells in a simulated town, against 1 % with `0` |
| `fill_holes_2d` | string | `"none"` | `none`, `surface` or a diameter > 0 (m) as text | For viewing only. A diameter: unknown holes smaller than this, surrounded only by free cells, become free in the published `map` (and so in the saved map). `surface`: the unknown cells of the saved map are decided by the height of the faces the camera saw; refused while `fill_holes_3d` is `none`. In yaml quote a number: `"0.15"` |
| `fill_holes_3d_initial`, `fill_holes_2d_initial` | string | | read-only | The two values the node started with (viewers show them as the config file's value). The `fill_holes_3d` used for the faces is kept in the header of `surface.ply` as `comment srf_fill_holes <value>` |
| `resolution` | double | `0.05` | > 0 | Cell size of a new map (m); a change applies from the next new map (mapping mode, reset, map load) |
| `map_publish_period_sec` | double | `1.0` | > 0 | Map publish period. Changing it rebuilds the timer |
| `tf_publish_period_sec` | double | `0.05` | > 0 | TF publish period. Changing it rebuilds the timer |
| `linear_search_window` | double | `0.1` | > 0 | Normal position search window ± (m) |
| `angular_search_window` | double | `6°` (0.1047 rad) | > 0 | Normal angle search window ± (rad) |
| `relocalize_after_rejects` · `relocalize_linear_window` · `relocalize_angular_window` | int · double · double | `0` · `1.0` · `π` | ≥ 0 · > 0 · > 0 | When this many narrow matches in a row are rejected (lost), search wide once with these windows (mapping and localization) on `matcher.relocalization_device`. `0` = off |
| `min_score` | double | `0.55` | 0~1 | Matches below this are discarded |
| `motion_filter_max_distance` | double | `0.05` | > 0 | Minimum movement before inserting into the map (m) |
| `motion_filter_max_angle` | double | `3°` (0.0524 rad) | > 0 | Minimum rotation before inserting into the map (rad) |
| `submap_length` | double | `1.0` | ≥ 0 | Length of one submap (m). Keyframes are grouped in time into submaps with their own grid; the map is the submaps overlaid at their poses, and loop closure moves whole submaps. 0 = one node per keyframe (RTAB-Map style). Sim comparison: 1 m was the most even (0: slower, one 39 cm failure; 2 m: closes loops late in a small room). |
| `num_matching_points` | int | `60` | > 0 | Number of points used for matching (approx.) |
| `stationary_match_period` | double | `4.0` | ≥ 0 | While standing still, match once every this many seconds (s). `0` = only when moving |
| `match_every` | int | `1` | ≥ 1 | Process every Nth scan |
| `tf_smoothing` | double | `0.0` | 0 ≤ x < 1 | 0 applies immediately |
| `mode` | string | `"mapping"` | `idle`·`mapping`·`localization` | Changeable at runtime |
| `sampler.plugin` · `submap.plugin` · `matcher.plugin` · `loop.plugin` | string | defaults in the plugin table below | a registered name | Read-only: the plugin to start with. Switch at runtime with the `set_plugin` service |
| `sampler.edge_fraction` · `sampler.edge_radius` | double | `0.5` · `0.15` | 0~1 · 0 < x < 2 | EdgeSampler: share of corner points · neighbourhood radius (m) |
| `submap.boundaries` | double[] | `[0.6, 1.2]` | ascending | LayeredGridSubmap, read-only: heights (m) that cut `points_min_height` – `points_max_height` into layers; those outside the band are ignored |
| `refiner.plugins` | string[] | `[]` | registered names | Read-only: the refiners to start with, applied in this order. Empty = none |
| `refiner.line_radius` · `refiner.line_max_step` · `refiner.line_iterations` | double · double · int | `0.15` · `0.1` · `8` | | PointToLineRefiner: radius (m) in which wall cells form a line · largest correction (m, rad; above it the pose stays) · iterations |
| `refiner.plane_max_distance` · `refiner.plane_max_step` | double | `0.15` · `0.1` | | PointToPlaneRefiner: largest distance (m) of a pair · largest correction |
| `matcher.translation_delta_cost_weight` · `matcher.rotation_delta_cost_weight` | double | `0.0` | ≥ 0 | CorrelativeScanMatcher: translation · rotation penalty (0 = none) |
| `matcher.tracking_device` · `matcher.relocalization_device` | string | `"cpu"` · `"auto"` | `auto`·`cuda`·`gpu`·`mps`·`cpu` | CorrelativeScanMatcher, read-only: which device scores the candidates (OpenCL, srf-engine `compute/opencl_device.hpp`; `auto` = cuda → gpu → mps → cpu, a failing device falls to the next, an error while matching falls to the cpu). Same pose and score as the cpu. **tracking** = the usual narrow search every scan — the cpu wins there (the upload dominates; times in [Measured](#measured)). **relocalization** = the wide search after a map load · initialpose · when lost (2 m · π, ~500 points: tens of seconds on the cpu, about 30 ms on a laptop GPU). The log says which device each uses |
| `loop.synchronous` | bool | `false` | | Read-only: run loop search on the matching thread right after the keyframe is added (instead of the background loop thread) — same input → same result, for deterministic replay benchmarks. Slows matching while it searches |
| `loop.min_score` | double | `0.65` | (0, 1) | SubmapLoopCloser · ScanContextLoopCloser · MapClosuresLoopCloser (shared): score a loop match needs. Loops that still disagree after solving (> 0.15 m or 5°) are dropped. When a new loop disagrees with an older one, the higher score wins |
| `loop.search_radius` | double | `1.0` | > 0 | SubmapLoopCloser: how close (m) to an old keyframe the robot must be to try a loop |
| `loop.min_travel` | double | `3.0` | > 0 | SubmapLoopCloser · ScanContext · MapClosures (shared): distance travelled (m) since a keyframe before it counts as a loop candidate |
| `loop.exclude_recent` | int | `100` | ≥ 0 | ScanContext · MapClosures: the newest this many keyframes are never candidates (Scan Context's `NUM_EXCLUDE_RECENT`; keyframes come every 5 cm / 3°) |
| `loop.max_radius` | double | `8.0` | > 0 | ScanContext · MapClosures: radius (m) of the local map a descriptor covers (Scan Context uses 80 m for outdoor lidar; indoor depth cameras see ~6 m) |
| `loop.context_travel` | double | `3.0` | > 0 | ScanContext · MapClosures: a keyframe's local map = its points plus those of the keyframes in the last this many metres (a depth camera sees ~90°; a few metres of a turning handheld cover 360°) |
| `loop.num_candidates` | int | `10` | > 0 | ScanContextLoopCloser: candidates taken by ring-key distance before the full column-shift distance (paper: 10) |
| `loop.num_rings` · `loop.num_sectors` | int | `20` · `60` | 1~200 · 4~720 | ScanContextLoopCloser: descriptor size (paper: 20 × 60, 6° per sector — the yaw resolution before the matcher refines it) |
| `loop.sc_threshold` | double | `0.2` | (0, 1) | ScanContextLoopCloser: maximum descriptor distance (paper code: 0.13 for 360° lidar heights; here bins count map cells). In the sim right and wrong places overlap (right 0.003–0.14, wrong down to 0.086), so this only thins candidates — the correction bound below does the rejecting |
| `loop.max_correction` · `loop.max_correction_angle` | double | `3.0` · `45°` (0.785 rad) | > 0 | ScanContext · MapClosures: the most one found loop may move the current pose, on top of the length-based bound (0.5 m + 10 % of the loop length, 10° + 1°/m). Places that look alike (repeated doors, opposite walls of the same shape) pass the descriptor threshold and the matcher score too; this is what stops them |
| `loop.mc_resolution` | double | `0.05` | 0.02~1 | MapClosuresLoopCloser: BEV density image pixel (m). Paper 0.5 m for outdoor lidar; 0.1 m gave too few corners indoors |
| `loop.mc_density_threshold` | double | `0.05` | 0 ≤ x < 1 | MapClosuresLoopCloser: normalized density below this is dropped (paper default) |
| `loop.mc_hamming_threshold` | int | `50` | 1~255 | MapClosuresLoopCloser: max Hamming distance of a descriptor match (paper default, 256-bit) |
| `loop.mc_min_inliers` | int | `6` | ≥ 2 | MapClosuresLoopCloser: RANSAC inliers a candidate needs before the matcher checks it |
| `loop.visual_min_inliers` | int | `18` | ≥ 15 | VisualLoopCloser: matched image features a loop needs |
| `loop.visual_robust_kernel` | double | `0.0` | ≥ 0 | VisualLoopCloser: Φ of the DCS robust kernel on loop edges (0 = off). A loop that disagrees strongly with the odometry chain or the other loops loses its weight while solving, cannot bend the map, and is dropped. At 10 a lone false loop (1 m, 10°) and six false ones that agree with each other are refused, but so is a **true** loop after more than about 0.4–0.6 m of drift: turn it on only when the odometry drifts less than that between revisits |
| `loop.visual_confirm` | int | `0` | 0~5 | VisualLoopCloser: how many of the 5 keyframes just before must see the same place at the same pose (10 cm, 2°). Stops a mistake made by one frame, not a look-alike place seen for a while; also loses true loops seen by one frame only |

### Plugins (swappable)

Same shape as srf-nav's planners and controllers: one interface per slot (`include/srf_cartographer/plugins/plugin.hpp`) and a static registry of name → factory (srf-engine's [`PluginRegistry`](https://github.com/dooboostore-robotics/srf-engine/blob/main/docs/plugins.md)). Add your own to the constructor's last argument `CartographerPlugins` (default `builtin_plugins()`). Listing and switching are services, like ROS 2 controller_manager's `list_controllers` · `switch_controller` (`list_plugins` · `set_plugin`).

| Slot | Does | Built in (bold = default) |
|---|---|---|
| `sampler` | Picks the points used for matching | **`srf_cartographer::UniformSampler`** (evenly) · `srf_cartographer::EdgeSampler` (corners first) |
| `submap` | How many height layers the map has | **`srf_cartographer::ProbabilityGridSubmap`** (one) · `srf_cartographer::LayeredGridSubmap` (one grid per layer of `submap.boundaries`; the scores are added, the published `map` is all layers together) |
| `matcher` | Fits the points to the map | **`srf_cartographer::CorrelativeScanMatcher`** |
| `refiner` | Refines the pose the matcher found; a list, empty by default | `srf_cartographer::PointToLineRefiner` (points to lines through the wall cells) · `srf_cartographer::PointToPlaneRefiner` (upright faces of the cloud to those of the map) |
| `loop` | Finds loops · solves the pose graph | **`srf_cartographer::SubmapLoopCloser`** (near the current estimate) · `srf_cartographer::ScanContextLoopCloser` · `srf_cartographer::MapClosuresLoopCloser` (place recognition over the whole map, see below) · `srf_cartographer::VisualLoopCloser` (features of the coloured cloud over the whole map) · `srf_cartographer::NoLoopCloser` (off) |

#### Place recognition loop closers

`SubmapLoopCloser` only looks around the current estimate, so after 1–2 m / 20° of drift it cannot find the place. The two place-recognition closers search **all** old keyframes by the shape of their surroundings:

- Every keyframe gets a **local map**: its own points plus those of the keyframes in the last `loop.context_travel` m (relative poses from the graph), cut at `loop.max_radius` and reduced to one point per map cell and height layer — like the local maps of SC-LeGO-LOAM and KISS-SLAM, needed because a depth camera's ~90° view is too narrow for a 360° descriptor. Candidates are keyframes older than `loop.exclude_recent` and `loop.min_travel`, one per 0.2 m of travel; descriptors are cached per keyframe.
- **`ScanContextLoopCloser`** — Scan Context (G. Kim, A. Kim, *Scan Context: Egocentric Spatial Descriptor for Place Recognition within 3D Point Cloud Map*, IROS 2018; formulas checked against the authors' code, github.com/gisbi-kim/scancontext). Polar ring × sector bins; the paper stores the maximum height per bin — keyframes keep only height layers, so a bin counts its (map cell, layer) entries. Ring key = occupied ratio per ring; the `loop.num_candidates` nearest ring keys get the full distance: mean column cosine distance over every column shift (empty columns skipped as in the authors' code; fewer than ¼ shared columns = no match). The best shift is the yaw. Differences from the paper: all ring keys and all shifts are compared brute force (no KD-tree, no sector-key shortcut).
- **`MapClosuresLoopCloser`** — MapClosures (S. Gupta, T. Guadagnino, B. Mersch, I. Vizzo, C. Stachniss, *Effectively Detecting Loop Closures using Point Cloud Density Maps*, ICRA 2024; checked against github.com/PRBonn/MapClosures, used by KISS-SLAM). BEV density image of the local map (count per pixel, (C − min)/(max − min), threshold, × 255), ORB features, nearest descriptor within the Hamming threshold, RANSAC 2D rigid fit (2 pairs, 688 trials, inliers within 3 px, refit on inliers). OpenCV is not a dependency of this repo, so ORB is a small re-implementation from the papers: FAST-9 corners (Rosten & Drummond, ECCV 2006), Harris score, intensity-centroid orientation and steered 256-bit BRIEF on 5×5 box sums (Rublee et al., ICCV 2011; the pattern is BRIEF's random Gaussian G II, not ORB's learned one), plus MapClosures' self-similarity filter. All candidates are matched brute force (MapClosures uses an HBST tree). Sparse indoor maps give few corners (5–20 per local map in the sim), so this closer is weaker than Scan Context there.
- A found place is **verified** with the correlative matcher around the descriptor's pose (Scan Context: same position, its yaw, ±0.5 m; MapClosures: the RANSAC pose, ±0.3 m / 5°) against the old submaps within `loop.context_travel` of the candidate in time (not in space — drifted submaps from other passes would be mixed in), using the last 1 m of points; it needs `loop.min_score`. The correction must stay below 0.5 m + 10 % of the loop length and 10° + 1°/m, at most `loop.max_correction` / `loop.max_correction_angle` — look-alike places pass the descriptor threshold and the matcher score (sim: a place 12 m away had Scan Context distance 0.086 and score 0.73), so this bound is what rejects them; a larger drift than the cap is not closed. The loop edge (old keyframe ↔ current keyframe, σ 3 cm / 1°) goes into the same pose graph and gate as `SubmapLoopCloser`.
- Sim (unit test: 14 × 10 m office ring walked 1.5 times, handheld camera sweeping ±75°, 2.35 m / 21.6° drift when back at the start): `SubmapLoopCloser` closes nothing; Scan Context closes 31 times, MapClosures 19 times, every edge within 10 cm / 2° of the true relative pose (first ones: keyframe 21 ↔ 380, 0.7 cm / 0.5°; 15 ↔ 375, 3.4 cm / 0.3°). In a 30 m corridor with doors at near-regular spacing, no closer closes anything — mostly thanks to the correction bound. Scan Context assumes the same position: at a 0.67 m offset the descriptor distance is 0.6, hence candidates every 0.2 m. Most of a search is the matcher verification on the cpu (±0.5 m: ~150 ms, ±1 m: ~1 s); the GPU matcher (`matcher.relocalization_device`) is not used by the loop closers yet. The descriptor search itself is not worth a GPU (10 000 ring keys: 0.2 ms).

### Services

| Name | Request → response | What it does |
|------|--------------------|--------------|
| `<node>/write_state` | `String` (file path) → `Bool` | If 3D points have been accumulated, writes them as `surface.ply` in the same folder at `map_surface_save_resolution`. Unless `map_mesh_memory_mb` is `0`, also writes `keyframe_clouds.bin` and starts building the faces in the background (the answer does not wait for them; a save while one runs replaces it). Then writes the visual landmarks (keyframes collected from `visual_topic`, with their map poses) to the file. `false` if a write fails. map_catalog calls it with `<map folder>/slam_state.bin` when it saves a map (overwriting the `surface.ply` map_saver wrote just before) |
| `<node>/load_state` | `String` (file path) → `Bool` | Reads that file as landmarks fixed in the map: in localization, passing near one (once a second, the three nearest) snaps the map pose to it, so the robot is localized right after a map load even with no wall in view. A missing file means no landmarks |
| `<node>/list_plugins` | `String` (ignored) → `String` (JSON) | Per slot, the current plugin and the ones to choose from: `{"sampler": {"current": "…", "available": [{"name": "…", "description": "…"}]}, "submap": {…}, "matcher": {…}, "loop": {…}, "refiner": {"current": ["…"], …}}` |
| `<node>/set_plugin` | `String` (`slot=name`) → `String` (JSON) | Switch a plugin at runtime. The map and keyframes stay, except with `submap=…`: that **throws the map away** and starts over in the same mode. `refiner=a,b` sets the list, `refiner=` empties it: `{"ok": true}` or `{"ok": false, "error": "…"}` |

## Measured

On a laptop with an RTX 5060. **Not measured yet on a robot (Raspberry Pi).**

Whole SLAM with one hand-held depth camera (D435, no lidar, `VisualLoopCloser`, odometry from `icp_odometry` of [srf-localization](https://github.com/dooboostore-robotics/srf-localization#readme)) in a 4.4 × 3.8 m maze, 2026-12-24. Simulated rows: 8 runs with different noise, median (worst). Success = never more than 30 cm and 5° from the truth.

| Walk | Sensors | Success | Largest position error | Largest yaw error | Spread of the walls |
|---|---|---|---|---|---|
| Inside the maze, simulated | camera | 8 / 8 | 6.1 (8.5) cm | 1.4 (2.2)° | 2.1 cm |
| Inside the maze, simulated | camera + phone gyro | 8 / 8 | 5.9 (8.5) cm | 1.0 (2.1)° | 2.3 cm |
| From outside into the maze, simulated | camera | **0 / 8** | 674 (867) cm | 25.5 (39.4)° | 6.3 cm |
| From outside into the maze, simulated | camera + phone gyro | 7 / 8 | 17.6 (33.1) cm | 1.7 (4.1)° | 1.9 cm |
| Inside the maze, **real** (one recording) | camera | no truth | – | – | 5.8 cm |
| Inside the maze, **real** (one recording) | camera + phone gyro | no truth | – | – | 4.3 cm |

Gyro rows: `gyro_bias_sigma` 0.0001, the setting for an iPhone. With the bias learned (0.02, the default) it was 8 / 8 on both walks, 4.2 (5.8) and 14.9 (17.9) cm. Without a gyro the pose is lost when one wall fills the picture during a fast turn. The simulation is easier than reality: compare the last column.

Time, from `srf_cartographer_tests` on 2026-12-23 while other work was running, one run each:

| What | CPU | GPU |
|---|---|---|
| Usual match, 60 points, ±0.1 m · ±0.1 rad | 2.8 ms | 8.0 ms |
| Usual match, two layers, 688 points | 24 ms | 19 ms |
| Wide search, 516 points, ±2 m · ±π | 35 s | 31 ms |
| Longest loop search: Scan Context · MapClosures | 272 ms · 162 ms | not used |
| Filling holes in the published points: 48 000 · 287 000 points | 26 ms · 132 ms | not used |

### Camera-only notes (measured in simulation)

- When the matched points lie on one flat wall, the correction along that wall is dropped (`observable_correction`): a narrow view cannot tell that position, and taking it lets small slides pile up match after match. End error of a SLAM loop went from 7–14 cm to about 2 cm.
- A camera that sees only the floor has no points to match against the map (walls). After about 5 s of that the node warns. Raising the camera to look ahead cuts the frames with no wall from hundreds to three or four.
- A wall cell drawn from a cloud is erased only when the floor of that cell is seen (something was moved away). It is kept when the same cloud also has a wall point in that cell or a neighbouring one: the floor at the foot of a thin, low wall falls into the wall's own cell. On a real 38 cm high, 3 mm thick wall this was behind 78–86 % of the wall cells that vanished. An object that stood within one cell of a wall may stay after it is moved.

## Example

```cpp
#include "srf_cartographer/nodes/cartographer_node.hpp"

// Build a map
nodes.push_back(std::make_unique<srf_cartographer::CartographerNode>(context));

// Localize on a saved map (map_server/map_catalog publishes the map topic)
nodes.push_back(std::make_unique<srf_cartographer::CartographerNode>(
    context, "cartographer_node",
    std::map<std::string, srf_engine::ParamValue>{
        {"mode", std::string("localization")},
        {"matcher.translation_delta_cost_weight", 10.0},
        {"matcher.rotation_delta_cost_weight", 10.0},
    }));
```

[map_catalog](https://github.com/dooboostore-robotics/srf-map/blob/main/docs/map_catalog.md) switches modes for you (`map_catalog/set_slam_mode` → any mode, `map_catalog/load_map` → `localization`). To switch directly, change `mode` via `cartographer_node/set_parameters`.

Status: `mode()`, `slam_status()`, `scans()` (number of accepted scans), `rejected()`, `localized()`, `map_cells()`, `map_to_odom()`, `scan_lag()` (how late the last `scan` arrived against its stamp, or for how long none has come, whichever is larger, s), `loop_stats()` (clouds seen, clouds dropped for lack of an odom pose, keyframes, keyframes with image features, loop searches done, waiting and dropped, loops found but rejected for disagreeing (`loop_rejected`, each also logged as a warning at most once a metre) — also on `diagnostics` once a second as `<node>: loop`), `loop_closures()` (loops closed on the current map).

## Differences from ROS 2

- Loop closure is smaller than cartographer's. Keyframes and submaps (`submap_length`) form a 2D pose graph, solved by a small Gauss-Newton optimizer on a background thread (`src/pose_graph.cpp`). Searches that fall behind wait in line, oldest first (up to 300), instead of being skipped; closers that need image features search at every keyframe, the others once a second. `SubmapLoopCloser` searches only around the current estimate (±0.6 m, ±20°), so a loop whose accumulated error is larger than that is not found; after closing a loop the closers wait for 1 m of travel; `ScanContextLoopCloser` · `MapClosuresLoopCloser` search the whole map by place recognition. Driving long distances in large areas can still bend the map when no loop closes.
- Beyond cartographer_ros: a depth-camera point cloud matched with the scan (or alone), camera visual odometry with landmarks, a 3D surface map, and `wall_yaw_lock`.
- Configuration is node parameters, not Lua files. Some parameter names (the last part of `matcher.translation_delta_cost_weight`, `linear_search_window`, `angular_search_window`, `min_score`, `motion_filter_max_*`) mean the same as in cartographer.
- Localization mode is switched within a single node via the `mode` parameter (cartographer uses a pure localization config and a separate launch).
- **The `initialpose` covariance sets the search window** (not something cartographer_ros does).

## Caveats and limitations

- Switching `mode` to `mapping` discards the current map and starts **a new one relative to the start point (the current odom origin)**.
- On switching to `localization`, it keeps the current `map → odom` (zero right after start, i.e. "map origin = current odom origin") and searches wide. If the robot is somewhere else, provide an `initialpose` ([map_catalog](https://github.com/dooboostore-robotics/srf-map/blob/main/docs/map_catalog.md) announces the saved pose automatically).
- Without TF between the scan, body, and odom, it does nothing.
- With `tf_smoothing`, **smaller** values follow more slowly (0.1 = 10% each time). But 0 means "no smoothing (immediate)", so behavior is discontinuous near 0.
- Maps with a rotated origin won't match.
- To see why a match or a loop is refused, start the app with `SRF_CARTOGRAPHER_MATCH_DEBUG=1` or `SRF_CARTOGRAPHER_LOOP_DEBUG=1` (also `_VISUAL_DEBUG`, `_WALL_DEBUG`, `_EXCLUDE_DEBUG`): each prints one line per match, loop, frame or cloud.
- The faces of a saved map cover less than those of a running reconstruction node: on one real recording (2026-12-23), 16 % of the node's surface (some desk tops among it) had no face within 6 cm in the saved file. The faces that are there agree (median 0.6 cm, 99 % within 5 cm). The cause is not known yet.

## Related docs

- [Architecture](docs/architecture.md) — parts, threads, flow, states
- [map_merge](docs/map_merge.md) — one new map out of saved maps (action `map_merge`)
- [map_catalog](https://github.com/dooboostore-robotics/srf-map/blob/main/docs/map_catalog.md) — map name management, mode switching, pose save/restore
- [map_server](https://github.com/dooboostore-robotics/srf-map/blob/main/docs/map_server.md) · [map_saver](https://github.com/dooboostore-robotics/srf-map/blob/main/docs/map_saver.md)
- [ekf](https://github.com/dooboostore-robotics/srf-localization/blob/main/docs/ekf.md) · [diff_drive_odometry](https://github.com/dooboostore-robotics/srf-localization/blob/main/docs/diff_drive_odometry.md) — `odom → base_footprint`
- [frontier_explorer](https://github.com/dooboostore-robotics/srf-nav/blob/main/docs/frontier_explorer.md) — automatic exploration while mapping

## Source locations

- [`include/srf_cartographer/nodes/cartographer_node.hpp`](include/srf_cartographer/nodes/cartographer_node.hpp)
- [`src/nodes/cartographer_node.cpp`](src/nodes/cartographer_node.cpp)
- [`include/srf_cartographer/scan_matcher.hpp`](include/srf_cartographer/scan_matcher.hpp)
- [`include/srf_cartographer/probability_grid.hpp`](include/srf_cartographer/probability_grid.hpp)
- [`include/srf_cartographer/pose_graph.hpp`](include/srf_cartographer/pose_graph.hpp) · [`src/pose_graph.cpp`](src/pose_graph.cpp) (loop closure)
- [`include/srf_cartographer/plugins/loop_closers.hpp`](include/srf_cartographer/plugins/loop_closers.hpp) · [`src/plugins/loop_closers.cpp`](src/plugins/loop_closers.cpp) · [`include/srf_cartographer/place_recognition.hpp`](include/srf_cartographer/place_recognition.hpp) · [`src/place_recognition.cpp`](src/place_recognition.cpp) (Scan Context, MapClosures)
- [`include/srf_cartographer/visual_odometry.hpp`](include/srf_cartographer/visual_odometry.hpp) · [`src/visual_odometry.cpp`](src/visual_odometry.cpp)
- [`include/srf_cartographer/hole_filling.hpp`](include/srf_cartographer/hole_filling.hpp) · [`src/hole_filling.cpp`](src/hole_filling.cpp) (filling holes in the published map and points) · [`include/srf_cartographer/map_mesh.hpp`](include/srf_cartographer/map_mesh.hpp) · [`src/map_mesh.cpp`](src/map_mesh.cpp) (faces on save)
- [`include/srf_cartographer/plugins/plugin.hpp`](include/srf_cartographer/plugins/plugin.hpp) (interfaces) · [`samplers.hpp`](include/srf_cartographer/plugins/samplers.hpp) · [`submaps.hpp`](include/srf_cartographer/plugins/submaps.hpp) · [`matchers.hpp`](include/srf_cartographer/plugins/matchers.hpp) · [`refiners.hpp`](include/srf_cartographer/plugins/refiners.hpp)
- Tests: [`tests/test_cartographer.cpp`](tests/test_cartographer.cpp)
