English · [한국어](README_KO.md)

# srf-cartographer — 2D SLAM (mapping + localization)

> **Summary**: Corrects the robot pose by fitting lidar scans to an occupancy grid (scan matching) and publishes the `map → odom` TF. A depth-camera point cloud (`points_topic`) and camera visual odometry (`visual_topic`) can be added as inputs. In `mapping` mode it builds a new map and publishes it on the `map` topic; in `localization` mode it only corrects the pose against an existing map. A simplified port of cartographer_ros (2D).


Part of the [srf family](https://github.com/dooboostore-robotics/srf#the-srf-family): one static library, `srf_cartographer` (CMake target `srf_cartographer::srf_cartographer`), built on [srf-engine](https://github.com/dooboostore-robotics/srf-engine) and [srf-tf](https://github.com/dooboostore-robotics/srf-tf). Moved out of srf-engine (was `srf_engine/nodes/cartographer.hpp` · `srf_engine/cartographer/`, `srf_engine::nodes::Cartographer` · `srf_engine::cartographer::`). The node name, parameters, topics and TF are unchanged.

## Build

Put srf-engine and srf-tf next to this repo (or pass `-DSRF_ENGINE_DIR=` / `-DSRF_TF_DIR=`; without them they are fetched from GitHub once):

```bash
git clone https://github.com/dooboostore-robotics/srf-engine.git
git clone https://github.com/dooboostore-robotics/srf-tf.git
git clone https://github.com/dooboostore-robotics/srf-cartographer.git && cd srf-cartographer
cmake -S . -B build -DCMAKE_BUILD_TYPE=Release
cmake --build build -j 4
ctest --test-dir build --output-on-failure      # srf_cartographer_tests
```

In your project, after srf-engine and srf-tf:

```cmake
add_subdirectory(../srf-cartographer srf_cartographer)
target_link_libraries(my_robot PRIVATE srf_cartographer::srf_cartographer)
```

## When to use

- When **building a map** of a new place (`mode=mapping`).
- When you want to keep track of **where the robot is** on a saved map (`mode=localization`, with [map_server](https://github.com/dooboostore-robotics/srf-map/blob/main/docs/map_server.md)/[map_catalog](https://github.com/dooboostore-robotics/srf-map/blob/main/docs/map_catalog.md) publishing the map).
- For navigation that needs an accurate map-frame pose (`map → base_footprint`) even when wheel odometry slips.

## Flow diagram

The part of the TF tree this node is responsible for:

```mermaid
flowchart LR
    map -- "cartographer<br/>(map → odom)" --> odom -- "ekf / diff_drive_odometry<br/>(odom → base_footprint)" --> base_footprint -- "robot_state_publisher<br/>(tf_static)" --> base_scan
```

```mermaid
flowchart LR
    S["scan<br/>(LaserScan)"] --> C[cartographer_node]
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
    A[scan arrives] --> I{idle?}
    I -- yes --> X[ignore]
    I -- no --> E{"every match_every-th?"}
    E -- no --> X
    E -- yes --> T["get the sensor pose in odom via TF<br/>(scan time → latest on failure)"]
    T --> ST{"moved less than 1 cm and 0.5° since localizing?"}
    ST -- yes --> X2[keep the last correction]
    ST -- no --> P[at least 10 valid points?]
    P -- no --> X
    P -- yes --> G{is the map empty?}
    G -- "yes (first scan in mapping)" --> INS
    G -- "yes (localization)" --> X
    G -- no --> MATCH["search around the predicted pose<br/>(linear/angular_search_window, wider when relocalizing)"]
    MATCH --> SC{"score ≥ min_score?"}
    SC -- yes --> UP[accept the found pose]
    SC -- no --> REJ[rejected++, keep predicted pose]
    UP & REJ --> MO[update map → odom]
    MO --> INS{"mapping and moved by motion_filter?"}
    INS -- yes --> ADD[insert scan into grid · map dirty]
```

## How it works

### 1. Occupancy grid (ProbabilityGrid)

- Each cell accumulates the "probability of being a wall" as **log-odds**. Cells a ray passes through get −0.4 (toward free), the end-point cell gets +0.85 (toward wall), and values are clamped to −2.0 ~ 3.5.
- Cells are created only when needed. Unknown cells have probability 0.5.
- When published as a map message, the grid is cropped to the smallest rectangle containing every touched cell and converted to probability 0~100 (−1 if unknown).
- When a saved map (`OccupancyGrid`) is received, cell values (0~100) are converted to probability (clamped to 0.01~0.99) → log-odds to build the grid. **Rotation of the map origin is ignored.**

### 2. Scan matching

Searches a grid around the predicted pose (`map_to_odom ∘ sensor pose in odom`) for the pose at which the scan points **best land on cells with high wall probability**.

- Three passes, progressively finer: (5 cm, 0.025 rad) → (1.25 cm, 0.00625 rad) → (3 mm, 0.0015 rad). The first pass covers `±linear_search_window` and `±angular_search_window`; later passes cover only half the previous pass's step.
- Score = average wall probability at the point positions (bilinear interpolation).
- **delta cost**: if `translation_delta_cost_weight` (wt) or `rotation_delta_cost_weight` (wr) is greater than 0, the score is multiplied by `exp(−(wt·translation² + wr·rotation²))`. The farther from the predicted pose, the lower the score, so a few points from people or objects not on the map can't drag the pose sideways.
- Scan points are evenly downsampled to about `num_matching_points` (for speed).
- If the score is below `min_score`, the match is discarded (`rejected()` increments) and the odometry prediction is trusted as is.

### 3. Relocalization — widening the search window

In the following cases, **the very next match** searches wider than usual.

| When | Search window |
|---|---|
| On switching to `mapping` or `localization` mode (start pose unknown) | normal window × 5 |
| `initialpose` received with zero covariance (rough click on screen) | normal window × 5 |
| `initialpose` with covariance | position: `max(linear_search_window, min(3·σxy, 1.0 m))`<br/>angle: `max(angular_search_window, min(3·σyaw, 0.6 rad))` |

`σxy = √max(cov[0], cov[7])`, `σyaw = √cov[35]`. In other words, a small covariance never narrows the search below the normal window. For example, if [map_catalog](https://github.com/dooboostore-robotics/srf-map/blob/main/docs/map_catalog.md) announces a saved pose with σ 10 cm and 5°, it searches `max(0.1, 0.3) = ±0.3 m` in position and `max(6°, 15°) = ±15°` in angle.

### 4. initialpose

On receiving `initialpose` (`PoseWithCovarianceStamped`; `header.frame_id` must be `map_frame`), it combines it with the current `odom → tracking_frame` TF to recompute `map → odom` immediately, and turns on the "relocalization" above. If the `odom → tracking_frame` TF isn't available yet, it warns and ignores the message.

### 5. When standing still

Once localized, if the sensor has moved less than **1 cm and 0.5°**, matching is skipped and the last correction is used (saves CPU; the map doesn't change during mapping either).

### 6. Inserting into the map (mapping)

After matching, a scan is inserted into the grid only if the robot has moved at least `motion_filter_max_distance` or turned at least `motion_filter_max_angle` since the last inserted pose. The updated map is published on the `map` topic (latched) every `map_publish_period_sec`. If its own map comes back in on the `map` topic (same stamp and size), it is ignored.

### 7. TF publishing

Every `tf_publish_period_sec` (when not `idle` and localized at least once), it publishes `map → odom` stamped with the current time. If `tf_smoothing` is greater than 0, each publish moves from the previous value toward the target by only the `tf_smoothing` fraction.

### 8. Point cloud input (optional)

Besides the lidar scan, the node takes the `points` cloud and mixes it in, in both `mapping` and `localization`:

- Each cloud is moved to `odom`, cut to the height band and dropped onto the floor (one point per map cell). So a low curb or a table top the lidar plane misses becomes scan-like 2D points.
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
- Accumulated points are not moved by later pose corrections, and removed objects stay. Changing `mode` discards them and publishes an empty cloud.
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
| `visual_topic` | string | `""` | | Read-only. Visual odometry: a colored point cloud (x y z rgb, as the sensor publishes it). Features seen in two clouds give the motion between them, and where it differs from odom, map → odom is corrected at once — turning no longer twists the pose when odom is off. Empty = off (nothing is computed) |
| `odom_static` | bool | `false` | | The odom frame knows nothing of the motion (a hand-held camera: `odom → base` is a fixed TF). Scan matching is normally skipped while odom says the robot has not moved; with this on it matches every cloud, from the last pose as the prediction. Use it with `translation_delta_cost_weight` = `rotation_delta_cost_weight` = 0 and a wider search window |
| `wall_yaw_lock` | bool | `false` | | Take the heading from the direction of the walls: the map's wall direction (mod 90°) minus the direction of the walls in view. No error accumulates over turns, for rooms with right-angled walls and a narrow sensor. Ignored when it differs from the expected heading by more than 8° |
| `points_self_filter_padding` | double | `0.0` | 0 ≤ x < 0.5 | Drop cloud points on the robot's own body: each URDF link's collision shape (from `robot_description`), inflated by this much (m), placed by TF at the cloud's stamp — arm and gripper included. `0` = off. `package_path` (read-only) is where `package://` meshes are found |
| `points_exclude_boxes` | string | `""` | | Regions to drop from the cloud (the robot's own body, or any area you choose): boxes attached to TF frames, so a box on an arm or gripper link follows it. Format `frame:cx,cy,cz,sx,sy,sz;frame:…` (center and size in that frame, m), e.g. `end_effector_link:0,0,0,0.16,0.16,0.08;base_link:0,0,0.1,0.4,0.35,0.3`. Also keeps visual odometry from tracking the robot's own parts |
| `points_min_range` | double | `0.0` | ≥ 0 | Cloud points nearer the sensor than this are dropped (the robot's own arm or gripper, noise inside a depth camera's minimum range). Set it when `points_topic` is the sensor's own cloud instead of a self-filtered one |
| `points_max_range` | double | `0.0` | ≥ 0 | Cloud points farther from the sensor than this are dropped (0 = no limit). A depth camera's far noise (glass, shiny floor) otherwise draws free-space streaks past the walls |
| `points_floor_slope` | double | `0.0` | 0 ≤ x < 1 | Raise the lower bound by this much per metre from the sensor (tan of the sensor's tilt error): a slightly tilted camera sees the far floor lifted, which would be drawn as walls |
| `package_path` | string | `""` | | Read-only. Folder where `package://` collision meshes are found |
| `map_surface_topic` | string | `""` | | Read-only. Topic the 3D map cloud is published on (usually `map_surface`). `""` = no 3D is accumulated |
| `map_surface_resolution` | double | `0.02` | > 0 | Cell size (m) of what is published on `map_surface_topic` (live view · costmap) |
| `map_surface_save_resolution` | double | `0.005` | > 0 | Cell size (m) the 3D points are accumulated at; also the density of `surface.ply` written on `write_state` |
| `resolution` | double | `0.05` | > 0 | Cell size of a new map (m); a change applies from the next new map (mapping mode, reset, map load) |
| `map_publish_period_sec` | double | `1.0` | > 0 | Map publish period. Changing it rebuilds the timer |
| `tf_publish_period_sec` | double | `0.05` | > 0 | TF publish period. Changing it rebuilds the timer |
| `linear_search_window` | double | `0.1` | > 0 | Normal position search window ± (m) |
| `angular_search_window` | double | `6°` (0.1047 rad) | > 0 | Normal angle search window ± (rad) |
| `translation_delta_cost_weight` | double | `0.0` | ≥ 0 | Translation penalty (0 = none) |
| `rotation_delta_cost_weight` | double | `0.0` | ≥ 0 | Rotation penalty (0 = none) |
| `min_score` | double | `0.55` | 0~1 | Matches below this are discarded |
| `motion_filter_max_distance` | double | `0.05` | > 0 | Minimum movement before inserting into the map (m) |
| `motion_filter_max_angle` | double | `3°` (0.0524 rad) | > 0 | Minimum rotation before inserting into the map (rad) |
| `loop_closure` | bool | `true` | | In `mapping`, once 20 keyframes exist, keep each map insertion as a keyframe and close loops: when the robot comes back within `loop_search_radius` of a keyframe it left more than `loop_min_travel` ago, match recent points against the old submaps around it (±0.6 m, ±20°); if the score reaches `loop_min_score`, solve the 2D pose graph (keyframes + submaps), overlay the submaps again at their new poses and move the 3D points with their keyframes (on its own thread) |
| `submap_length` | double | `1.0` | ≥ 0 | Length of one submap (m). Keyframes are grouped in time into submaps with their own grid; the map is the submaps overlaid at their poses, and loop closure moves whole submaps. 0 = one node per keyframe (RTAB-Map style). Sim comparison: 1 m was the most even (0: slower, one 39 cm failure; 2 m: closes loops late in a small room). |
| `loop_min_score` | double | `0.65` | (0, 1) | Score a loop match needs. Loops that still disagree after solving (> 0.15 m or 5°) are dropped |
| `loop_search_radius` | double | `1.0` | > 0 | How close (m, by the current estimate) to an old keyframe the robot must be to try a loop |
| `loop_min_travel` | double | `3.0` | > 0 | Distance travelled (m) since a keyframe before it counts as a loop candidate |
| `num_matching_points` | int | `60` | > 0 | Number of points used for matching (approx.) |
| `match_every` | int | `1` | ≥ 1 | Process every Nth scan |
| `tf_smoothing` | double | `0.0` | 0 ≤ x < 1 | 0 applies immediately |
| `mode` | string | `"mapping"` | `idle`·`mapping`·`localization` | Changeable at runtime |

### Services

| Name | Request → response | What it does |
|------|--------------------|--------------|
| `<node>/write_state` | `String` (file path) → `Bool` | If 3D points have been accumulated, writes them as `surface.ply` in the same folder at `map_surface_save_resolution`. Then writes the visual landmarks (keyframes collected from `visual_topic`, with their map poses) to the file. `false` if a write fails. map_catalog calls it with `<map folder>/slam_state.bin` when it saves a map (overwriting the `surface.ply` map_saver wrote just before) |
| `<node>/load_state` | `String` (file path) → `Bool` | Reads that file as landmarks fixed in the map: in localization, passing near one (once a second, the three nearest) snaps the map pose to it, so the robot is localized right after a map load even with no wall in view. A missing file means no landmarks |

### Camera-only notes (measured in simulation)

- When the matched points lie on one flat wall, the correction along that wall is dropped (`observable_correction`): a narrow view cannot tell that position, and taking it lets small slides pile up match after match. End error of a SLAM loop went from 7–14 cm to about 2 cm.
- A camera that sees only the floor has no points to match against the map (walls). After about 5 s of that the node warns. Raising the camera to look ahead cuts the frames with no wall from hundreds to three or four.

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
        {"translation_delta_cost_weight", 10.0},
        {"rotation_delta_cost_weight", 10.0},
    }));
```

[map_catalog](https://github.com/dooboostore-robotics/srf-map/blob/main/docs/map_catalog.md) switches modes for you (`map_catalog/mapping` → `mapping`, `map_catalog/load` → `localization`). To switch directly, change `mode` via `cartographer_node/set_parameters`.

Status: `mode()`, `slam_status()`, `scans()` (number of accepted scans), `rejected()`, `localized()`, `map_cells()`, `map_to_odom()`, `loop_closures()` (loops closed on the current map).

## Differences from ROS 2

- Loop closure is smaller than cartographer's. Keyframes and submaps (`submap_length`) form a 2D pose graph, solved by a small Gauss-Newton optimizer on a background thread (`src/pose_graph.cpp`). Candidate loops are searched only around the current estimate (±0.6 m, ±20°), so a loop whose accumulated error is larger than that is not found; there is no global search over the whole map. Driving long distances in large areas can still bend the map when no loop closes.
- Beyond cartographer_ros: a depth-camera point cloud matched with the scan (or alone), camera visual odometry with landmarks, a 3D surface map, and `wall_yaw_lock`.
- Configuration is node parameters, not Lua files. Some parameter names (`translation_delta_cost_weight`, `linear_search_window`, `angular_search_window`, `min_score`, `motion_filter_max_*`) mean the same as in cartographer.
- Localization mode is switched within a single node via the `mode` parameter (cartographer uses a pure localization config and a separate launch).
- **The `initialpose` covariance sets the search window** (not something cartographer_ros does).

## Caveats and limitations

- Switching `mode` to `mapping` discards the current map and starts **a new one relative to the start point (the current odom origin)**.
- On switching to `localization`, it keeps the current `map → odom` (zero right after start, i.e. "map origin = current odom origin") and searches wide. If the robot is somewhere else, provide an `initialpose` ([map_catalog](https://github.com/dooboostore-robotics/srf-map/blob/main/docs/map_catalog.md) announces the saved pose automatically).
- Without TF between the scan, body, and odom, it does nothing.
- With `tf_smoothing`, **smaller** values follow more slowly (0.1 = 10% each time). But 0 means "no smoothing (immediate)", so behavior is discontinuous near 0.
- Maps with a rotated origin won't match.

## Related docs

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
- [`include/srf_cartographer/visual_odometry.hpp`](include/srf_cartographer/visual_odometry.hpp) · [`src/visual_odometry.cpp`](src/visual_odometry.cpp)
- Tests: [`tests/test_cartographer.cpp`](tests/test_cartographer.cpp)
