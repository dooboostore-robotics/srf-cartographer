English · [한국어](architecture_KO.md)

# Architecture

> **Summary**: One node, `cartographer`. It fits scans and clouds to its own map, publishes the map and `map → odom`, and closes loops in a thread of its own. Parameters, topics and services are in the [README](../README.md).

## Parts

```mermaid
flowchart LR
    S["scan"] --> SA
    P["points"] --> SA
    subgraph N["cartographer"]
        SA["sampler"] --> MA["matcher"]
        MA --> RE["refiners"]
        RE --> G["grid,<br/>keyframes"]
        G --> L["loop closer"]
        L -- "moves the keyframes" --> G
    end
    G --> O["map, tf,<br/>map_surface"]
    L --> MP["map_path"]
```

| Part | Code | What it does |
|---|---|---|
| node | `nodes/cartographer_node.cpp` | Topics, TF, services, modes; decides when to match and when to add a keyframe |
| grid | `probability_grid` | Occupancy probability per cell; hit and miss updates; makes the `OccupancyGrid` |
| sampler | `plugins/samplers` | Which cells of a cloud are given to the matcher |
| matcher | `scan_matcher`, `plugins/matchers`, `plugins/matcher_opencl` | Best pose in the search window, on the CPU or the GPU |
| refiners | `plugins/refiners` | Optional: a finer pose after the matcher |
| submaps | `plugins/submaps` | How many height layers are kept |
| loop closers | `plugins/loop_closers`, `place_recognition`, `pose_graph` | Finds a place seen before and spreads the error over all keyframes |
| visual | `visual_odometry` | Landmarks of the picture: for `VisualLoopCloser` and for finding the pose again in a saved map |
| 3D map | `hole_filling`, `map_mesh` | Filled points for `map_surface`; faces (`surface.ply`) after a save |

The plugin interfaces (`PointSampler`, `SubmapLayout`, `ScanMatcher`, `ScanRefiner`, `LoopCloser`) are in `plugins/plugin.hpp`.

## Threads

```mermaid
flowchart LR
    subgraph ST["strand of the node"]
        A["scan, points,<br/>landmarks, timers"]
    end
    subgraph R["any executor thread"]
        I["initialpose"]
    end
    subgraph Q["loop thread"]
        L["find, solve,<br/>redraw"]
    end
    subgraph B["mesh thread"]
        F["faces of<br/>surface.ply"]
    end
    A -- "new keyframe (queue)" --> L
    L -- "corrected poses" --> A
    I -- "next pose to try" --> A
    W["write_state"] -- "starts" --> F
```

- Subscriptions and timers run one after another on the node's strand, so a scan is matched before the next one starts. Scans that arrive meanwhile wait in the topic queue.
- `initialpose` is outside the strand (`CallbackGroup::Reentrant`): a pose given by hand is not held up by waiting clouds.
- The loop thread takes keyframes from a queue, oldest first. Above 300 waiting the oldest is dropped (counted in `loop_stats()`). It copies what it needs, searches without a lock, and takes the lock only to move the keyframes and redraw the map. With `loop.synchronous` the search runs on the strand instead: slower, but a replay gives the same result every time.
- The mesh thread runs at low priority and uses half of the cores. A new save stops it and starts over.
- Services run on the thread of the caller.

Two locks are held for longer than a copy: the state lock during a match and while a closed loop is redrawn, and the save lock during `write_state`.

## Flow

From a cloud to a corrected 3D model:

```mermaid
sequenceDiagram
    participant D as camera or lidar
    participant C as cartographer
    participant L as loop thread
    participant R as point_cloud_reconstruction
    D->>C: scan or points
    C->>C: predict from odom, match, refine
    alt score at least min_score
        Note over C: use the pose found
    else rejected
        Note over C: use the pose predicted by odom
    end
    C->>C: publish map → odom
    opt mapping, and moved far enough
        C->>C: add a keyframe to the map
        C->>L: queue the keyframe
    end
    L->>L: seen before?
    opt loop accepted
        L->>C: move keyframes, redraw the map
        L->>R: map_path (corrected poses)
        R->>R: stack the kept clouds again
    end
```

A scan is added to the map after a rejected match too, at the predicted pose: how good the map is while matches are rejected depends on the odometry.

Saving a map:

```mermaid
sequenceDiagram
    participant M as map_catalog
    participant C as cartographer
    participant F as mesh thread
    M->>C: write_state (path of slam_state.bin)
    C->>F: stop, if the last save is still at it
    C->>C: write surface.ply (points)
    C->>C: write keyframe_clouds.bin
    C->>F: start
    C->>C: write slam_state.bin (landmarks)
    alt a file could not be written
        C-->>M: false
    else
        C-->>M: true, without waiting for the faces
    end
    F->>F: write surface.ply again, with faces
```

If the app is closed before the faces are done, `load_state` of that map makes them again from `keyframe_clouds.bin`.

## States

The `mode` parameter (idle, mapping, localization) is drawn in the [README](../README.md#how-it-works). Within `mapping` and `localization` the pose has these states:

```mermaid
stateDiagram-v2
    [*] --> Searching: map received, or initialpose
    Searching --> Tracking: wide match accepted
    Searching --> Searching: rejected, again after 1 s
    Tracking --> Tracking: narrow match around the odom prediction
    Tracking --> Searching: rejected relocalize_after_rejects times in a row
    Tracking --> Resting: moved less than 1 cm and 0.5°
    Resting --> Tracking: moved, or stationary_match_period passed
```

- **Searching**: `map → odom` stays at the last known value. The window is that of the README's relocalization table.
- **Tracking**: one rejected match changes nothing; odometry carries the pose until the next accepted one.
- `mapping` starts in Tracking: the first scan defines the map.
- `relocalize_after_rejects` is `0` (off) by default.

## Messages

This repository defines no message. It uses `LaserScan`, `PointCloud2`, `OccupancyGrid`, `Path`, `PoseWithCovarianceStamped`, `TFMessage`, `DiagnosticArray`, `String` and `Bool` of [srf-engine](https://github.com/dooboostore-robotics/srf-engine) (`srf_engine/msgs.hpp`), which have the fields of the ROS 2 messages.

It writes three files into the map folder:

| File | Content | When |
|---|---|---|
| `surface.ply` | 3D map: points at once, with faces when the mesh thread is done | `write_state` in `mapping` |
| `keyframe_clouds.bin` | The packed clouds of the keyframes with their corrected poses | `write_state` in `mapping`, unless `map_mesh_memory_mb` is `0` |
| `slam_state.bin` | Landmarks of the picture | `write_state`, if there are any |
