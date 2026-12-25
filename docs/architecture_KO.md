[English](architecture.md) · 한국어

# 구조

> **요약**: 노드는 `cartographer` 하나다. 스캔과 점구름을 자기 지도에 맞추고, 지도와 `map → odom` 을 내며, loop 는 자기 스레드에서 닫는다. 파라미터 · 토픽 · 서비스는 [README](../README_KO.md) 에 있다.

## 부분

```mermaid
flowchart LR
    S["scan"] --> SA
    P["points"] --> SA
    subgraph N["cartographer"]
        SA["고르기"] --> MA["매처"]
        MA --> RE["다듬기"]
        RE --> G["격자,<br/>키프레임"]
        G --> L["loop 닫기"]
        L -- "키프레임을 옮긴다" --> G
    end
    G --> O["map, tf,<br/>map_surface"]
    L --> MP["map_path"]
```

| 부분 | 코드 | 하는 일 |
|---|---|---|
| 노드 | `nodes/cartographer_node.cpp` | 토픽, TF, 서비스, 모드. 언제 맞추고 언제 키프레임을 더할지 정한다 |
| 격자 | `probability_grid` | 칸마다 막혀 있을 확률. 맞음 · 지나감으로 고치고 `OccupancyGrid` 를 만든다 |
| 고르기 | `plugins/samplers` | 점구름의 어느 칸을 매처에 줄지 |
| 매처 | `scan_matcher`, `plugins/matchers`, `plugins/matcher_opencl` | 찾는 창 안에서 가장 잘 맞는 자세. CPU 나 GPU 로 |
| 다듬기 | `plugins/refiners` | 없어도 됨: 매처 다음에 자세를 더 곱게 |
| submap | `plugins/submaps` | 높이 층을 몇 겹 둘지 |
| loop 닫기 | `plugins/loop_closers`, `place_recognition`, `pose_graph` | 전에 본 자리를 찾아 오차를 모든 키프레임에 나눈다 |
| 영상 | `visual_odometry` | 사진의 랜드마크: `VisualLoopCloser` 에, 그리고 저장된 지도에서 자세를 다시 찾는 데 쓴다 |
| 3D 지도 | `hole_filling`, `map_mesh` | `map_surface` 의 메운 점, 저장 뒤의 면 (`surface.ply`) |

플러그인 인터페이스 (`PointSampler`, `SubmapLayout`, `ScanMatcher`, `ScanRefiner`, `LoopCloser`) 는 `plugins/plugin.hpp` 에 있다.

## 스레드

```mermaid
flowchart LR
    subgraph ST["노드의 strand"]
        A["scan, points,<br/>landmarks, 타이머"]
    end
    subgraph R["executor 의 아무 스레드"]
        I["initialpose"]
    end
    subgraph Q["loop 스레드"]
        L["찾기, 풀기,<br/>다시 그리기"]
    end
    subgraph B["면 스레드"]
        F["surface.ply 의<br/>면"]
    end
    A -- "새 키프레임 (큐)" --> L
    L -- "고친 자세" --> A
    I -- "다음에 해 볼 자세" --> A
    W["write_state"] -- "시작시킴" --> F
```

- 구독과 타이머는 노드의 strand 에서 하나씩 돈다. 그래서 스캔 하나를 다 맞춘 뒤에 다음 것을 시작한다. 그 사이 온 스캔은 토픽 큐에서 기다린다.
- `initialpose` 는 strand 밖이다 (`CallbackGroup::Reentrant`): 손으로 준 자세가 밀린 점구름에 막히지 않는다.
- loop 스레드는 큐에서 키프레임을 오래된 것부터 꺼낸다. 300 개 넘게 밀리면 가장 오래된 것을 버린다 (`loop_stats()` 에 센다). 필요한 것을 복사해 잠금 없이 찾고, 키프레임을 옮기고 지도를 다시 그릴 때만 잠근다. `loop.synchronous` 면 strand 에서 찾는다: 느리지만 다시 재생할 때마다 결과가 같다.
- 면 스레드는 낮은 우선순위로 돌며 코어의 절반을 쓴다. 새로 저장하면 멈추고 처음부터 다시 한다.
- 서비스는 부른 쪽 스레드에서 돈다.

복사보다 오래 잡는 잠금이 둘 있다: 맞추는 동안과 닫힌 loop 를 다시 그리는 동안의 상태 잠금, 그리고 `write_state` 동안의 저장 잠금.

## 흐름

점구름에서 고친 3D 모델까지:

```mermaid
sequenceDiagram
    participant D as 카메라나 라이다
    participant C as cartographer
    participant L as loop 스레드
    participant R as point_cloud_reconstruction
    D->>C: scan 또는 points
    C->>C: odom 으로 예측, 매칭, 다듬기
    alt 점수가 min_score 이상
        Note over C: 찾은 자세를 쓴다
    else 거절
        Note over C: odom 이 예측한 자세를 쓴다
    end
    C->>C: map → odom 발행
    opt mapping 이고 충분히 움직임
        C->>C: 지도에 키프레임 더하기
        C->>L: 키프레임을 큐에
    end
    L->>L: 전에 본 자리인가?
    opt loop 를 받아들임
        L->>C: 키프레임 옮기고 지도 다시 그리기
        L->>R: map_path (고친 자세)
        R->>R: 갖고 있던 점구름을 다시 쌓기
    end
```

매칭이 거절돼도 스캔은 예측한 자세로 지도에 들어간다. 그래서 매칭이 거절되는 동안 지도가 얼마나 좋은지는 odometry 에 달렸다.

지도 저장:

```mermaid
sequenceDiagram
    participant M as map_catalog
    participant C as cartographer
    participant F as 면 스레드
    M->>C: write_state (slam_state.bin 의 경로)
    C->>F: 앞 저장의 일이 남았으면 멈춤
    C->>C: surface.ply 쓰기 (점)
    C->>C: keyframe_clouds.bin 쓰기
    C->>F: 시작
    C->>C: slam_state.bin 쓰기 (랜드마크)
    alt 쓰지 못한 파일이 있음
        C-->>M: false
    else
        C-->>M: true, 면은 기다리지 않는다
    end
    F->>F: 면을 넣어 surface.ply 다시 쓰기
```

면이 다 되기 전에 앱을 닫으면, 그 지도를 `load_state` 할 때 `keyframe_clouds.bin` 으로 면을 다시 만든다.

## 상태

`mode` 파라미터 (idle, mapping, localization) 는 [README](../README_KO.md#동작-방식) 에 그려 두었다. `mapping` 과 `localization` 안에서 자세의 상태는 이렇다:

```mermaid
stateDiagram-v2
    state "찾는 중" as Searching
    state "따라가는 중" as Tracking
    state "쉬는 중" as Resting
    [*] --> Searching: 지도를 받음, 또는 initialpose
    Searching --> Tracking: 넓은 매칭이 받아들여짐
    Searching --> Searching: 거절, 1 초 뒤 다시
    Tracking --> Tracking: odom 예측 둘레의 좁은 매칭
    Tracking --> Searching: relocalize_after_rejects 번 잇달아 거절
    Tracking --> Resting: 1 cm, 0.5° 보다 덜 움직임
    Resting --> Tracking: 움직임, 또는 stationary_match_period 가 지남
```

- **찾는 중 (Searching)**: `map → odom` 은 마지막으로 안 값 그대로다. 창은 README 의 재배치 표를 따른다.
- **따라가는 중 (Tracking)**: 매칭이 한 번 거절돼도 달라지지 않는다. 다음에 받아들여질 때까지 odometry 가 자세를 이어 간다.
- `mapping` 은 Tracking 에서 시작한다: 첫 스캔이 지도를 정한다.
- `relocalize_after_rejects` 는 기본이 `0` (끔) 이다.

## 메시지

이 저장소는 메시지를 정의하지 않는다. [srf-engine](https://github.com/dooboostore-robotics/srf-engine) 의 `LaserScan`, `PointCloud2`, `OccupancyGrid`, `Path`, `PoseWithCovarianceStamped`, `TFMessage`, `DiagnosticArray`, `String`, `Bool` (`srf_engine/msgs.hpp`) 을 쓰고, 필드는 ROS 2 메시지와 같다.

지도 폴더에 파일 셋을 쓴다:

| 파일 | 내용 | 언제 |
|---|---|---|
| `surface.ply` | 3D 지도: 점은 바로, 면은 면 스레드가 끝나면 | `mapping` 에서 `write_state` |
| `keyframe_clouds.bin` | 키프레임의 압축한 점구름과 고친 자세 | `mapping` 에서 `write_state`. `map_mesh_memory_mb` 가 `0` 이면 안 쓴다 |
| `slam_state.bin` | 사진의 랜드마크 | `write_state`, 랜드마크가 있을 때 |
