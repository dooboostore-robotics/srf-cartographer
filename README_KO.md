[English](README.md) · 한국어

# srf-cartographer — 2D SLAM (지도 작성 + 위치 추정)

> **요약**: lidar scan 을 occupancy grid 에 맞춰 보며(scan matching) 로봇 pose 를 보정하고 `map → odom` TF 를 publish 한다. 깊이 카메라의 점 구름(`points_topic`)과 카메라 시각 주행거리계(`visual_topic`)를 입력으로 더할 수 있다. `mapping` 모드에서는 새 지도를 만들어 `map` topic 으로 publish 하고, `localization` 모드에서는 기존 지도에 맞춰 pose 만 보정한다. cartographer_ros(2D)를 단순화해서 옮긴 것이다.


[srf family](https://github.com/dooboostore-robotics/srf#the-srf-family) 의 일부: static library 하나, `srf_cartographer`(CMake target `srf_cartographer::srf_cartographer`)이며 [srf-engine](https://github.com/dooboostore-robotics/srf-engine) 과 [srf-tf](https://github.com/dooboostore-robotics/srf-tf) 위에 만들어졌다. srf-engine 에서 떼어 나왔다(예전에는 `srf_engine/nodes/cartographer.hpp` · `srf_engine/cartographer/`, `srf_engine::nodes::Cartographer` · `srf_engine::cartographer::`). node 이름, parameter, topic, TF 는 그대로다.

## 빌드

srf-engine 과 srf-tf 를 이 repo 옆에 둔다(또는 `-DSRF_ENGINE_DIR=` / `-DSRF_TF_DIR=` 을 넘긴다. 없으면 GitHub 에서 한 번 받아 온다):

```bash
git clone https://github.com/dooboostore-robotics/srf-engine.git
git clone https://github.com/dooboostore-robotics/srf-tf.git
git clone https://github.com/dooboostore-robotics/srf-cartographer.git && cd srf-cartographer
cmake -S . -B build -DCMAKE_BUILD_TYPE=Release
cmake --build build -j 4
ctest --test-dir build --output-on-failure      # srf_cartographer_tests
```

내 프로젝트에서는 srf-engine 과 srf-tf 다음에:

```cmake
add_subdirectory(../srf-cartographer srf_cartographer)
target_link_libraries(my_robot PRIVATE srf_cartographer::srf_cartographer)
```

## 언제 쓰나

- 새 장소의 **지도를 만들 때**(`mode=mapping`).
- 저장된 지도 위에서 **로봇이 어디 있는지** 계속 알고 싶을 때(`mode=localization`, [map_server](https://github.com/dooboostore-robotics/srf-map/blob/main/docs/map_server.md)/[map_catalog](https://github.com/dooboostore-robotics/srf-map/blob/main/docs/map_catalog.md) 가 지도를 publish).
- 바퀴 odometry 가 미끄러져도 정확한 map frame pose(`map → base_footprint`)가 필요한 navigation 에.

## 흐름도

이 node 가 맡는 TF tree 부분:

```mermaid
flowchart LR
    map -- "cartographer<br/>(map → odom)" --> odom -- "ekf / diff_drive_odometry<br/>(odom → base_footprint)" --> base_footprint -- "robot_state_publisher<br/>(tf_static)" --> base_scan
```

```mermaid
flowchart LR
    S["scan<br/>(LaserScan)"] --> C[cartographer_node]
    M["map (latched)<br/>map_server 가 publish 한 지도"] --> C
    IP["initialpose<br/>(2D Pose Estimate)"] --> C
    TF["tf / tf_static"] --> C
    C -- "tf: map → odom<br/>(tf_publish_period_sec 마다)" --> T[TF]
    C -- "map (latched, mapping 모드)" --> V[viewer · map_saver · nav2]
    C -- "slam_status (latched)<br/>idle/mapping/localization" --> V
```

모드:

```mermaid
stateDiagram-v2
    [*] --> mapping: 기본값
    mapping --> localization: mode parameter 변경
    localization --> mapping: (빈 새 지도로 다시 시작)
    mapping --> idle
    localization --> idle
    idle --> mapping
    idle --> localization
    note right of idle: scan 무시 · TF/map publish 안 함
    note right of localization: map topic 으로 받은 지도에 맞춘다
```

scan 하나 처리하기:

```mermaid
flowchart TD
    A[scan 도착] --> I{idle?}
    I -- 예 --> X[무시]
    I -- 아니오 --> E{"match_every 번째마다?"}
    E -- 아니오 --> X
    E -- 예 --> T["TF 로 odom 기준 센서 pose 얻기<br/>(scan 시각 → 실패하면 최신)"]
    T --> ST{"위치 추정 이후 1 cm, 0.5° 미만 움직였나?"}
    ST -- 예 --> X2[마지막 보정값 유지]
    ST -- 아니오 --> P[유효한 점이 10개 이상?]
    P -- 아니오 --> X
    P -- 예 --> G{지도가 비었나?}
    G -- "예 (mapping 의 첫 scan)" --> INS
    G -- "예 (localization)" --> X
    G -- 아니오 --> MATCH["예측 pose 주변 탐색<br/>(linear/angular_search_window, 재위치 추정 때는 더 넓게)"]
    MATCH --> SC{"score ≥ min_score?"}
    SC -- 예 --> UP[찾은 pose 채택]
    SC -- 아니오 --> REJ[rejected++, 예측 pose 유지]
    UP & REJ --> MO[map → odom 갱신]
    MO --> INS{"mapping 이고 motion_filter 만큼 움직였나?"}
    INS -- 예 --> ADD[scan 을 grid 에 삽입 · map dirty]
```

## 동작 방식

### 1. Occupancy grid (ProbabilityGrid)

- 각 셀은 "벽일 확률"을 **log-odds** 로 쌓는다. ray 가 지나가는 셀은 −0.4(빈 쪽으로), 끝점 셀은 +0.85(벽 쪽으로)를 받고, 값은 −2.0 ~ 3.5 로 제한한다.
- 셀은 필요할 때만 만든다. 모르는 셀의 확률은 0.5 다.
- map 메시지로 publish 할 때는 건드린 셀을 모두 담는 가장 작은 직사각형으로 잘라 확률 0~100(모르면 −1)으로 바꾼다.
- 저장된 지도(`OccupancyGrid`)를 받으면 셀 값(0~100)을 확률(0.01~0.99 로 제한) → log-odds 로 바꿔 grid 를 만든다. **지도 origin 의 회전은 무시한다.**

### 2. Scan matching

예측 pose(`map_to_odom ∘ odom 기준 센서 pose`) 주변을 grid 로 탐색해서, scan 점들이 **벽 확률이 높은 셀에 가장 잘 놓이는** pose 를 찾는다.

- 세 번에 걸쳐 점점 촘촘하게: (5 cm, 0.025 rad) → (1.25 cm, 0.00625 rad) → (3 mm, 0.0015 rad). 첫 단계는 `±linear_search_window` 와 `±angular_search_window` 를 덮고, 그다음 단계는 이전 단계 step 의 절반 범위만 덮는다.
- Score = 점 위치에서의 벽 확률 평균(bilinear interpolation).
- **delta cost**: `translation_delta_cost_weight`(wt)나 `rotation_delta_cost_weight`(wr)가 0 보다 크면 score 에 `exp(−(wt·translation² + wr·rotation²))` 을 곱한다. 예측 pose 에서 멀어질수록 score 가 낮아지므로, 지도에 없는 사람이나 물체에서 나온 몇 개의 점이 pose 를 옆으로 끌고 가지 못한다.
- scan 점은 `num_matching_points` 개 정도로 고르게 솎아 낸다(속도 때문).
- score 가 `min_score` 보다 낮으면 그 매칭은 버리고(`rejected()` 증가) odometry 예측을 그대로 믿는다.

### 3. 재위치 추정 — 탐색 창 넓히기

다음 경우에는 **바로 다음 매칭**이 평소보다 넓게 탐색한다.

| 언제 | 탐색 창 |
|---|---|
| `mapping` 이나 `localization` 모드로 바꿀 때(시작 pose 를 모름) | 평소 창 × 5 |
| covariance 가 0 인 `initialpose` 를 받았을 때(화면에서 대충 클릭) | 평소 창 × 5 |
| covariance 가 있는 `initialpose` | 위치: `max(linear_search_window, min(3·σxy, 1.0 m))`<br/>각도: `max(angular_search_window, min(3·σyaw, 0.6 rad))` |

`σxy = √max(cov[0], cov[7])`, `σyaw = √cov[35]`. 즉 covariance 가 작아도 탐색 범위가 평소 창보다 좁아지지는 않는다. 예를 들어 [map_catalog](https://github.com/dooboostore-robotics/srf-map/blob/main/docs/map_catalog.md) 가 σ 10 cm, 5° 로 저장된 pose 를 알려 주면, 위치는 `max(0.1, 0.3) = ±0.3 m`, 각도는 `max(6°, 15°) = ±15°` 를 탐색한다.

### 4. initialpose

`initialpose`(`PoseWithCovarianceStamped`, `header.frame_id` 는 `map_frame` 이어야 함)를 받으면 현재 `odom → tracking_frame` TF 와 합쳐 `map → odom` 을 바로 다시 계산하고, 위의 "재위치 추정"을 켠다. `odom → tracking_frame` TF 를 아직 얻을 수 없으면 경고를 내고 메시지를 무시한다.

### 5. 멈춰 있을 때

한 번 위치를 잡은 뒤 센서가 **1 cm, 0.5°** 미만으로 움직였으면 매칭을 건너뛰고 마지막 보정값을 쓴다(CPU 절약. mapping 중에도 지도는 바뀌지 않는다).

### 6. 지도에 삽입하기 (mapping)

매칭 뒤, 마지막으로 삽입한 pose 이후 로봇이 `motion_filter_max_distance` 이상 움직였거나 `motion_filter_max_angle` 이상 돌았을 때만 scan 을 grid 에 삽입한다. 갱신된 지도는 `map_publish_period_sec` 마다 `map` topic(latched)으로 publish 한다. 자기가 낸 지도가 `map` topic 으로 다시 들어오면(stamp 와 크기가 같으면) 무시한다.

### 7. TF publish

`tf_publish_period_sec` 마다(`idle` 이 아니고 한 번이라도 위치를 잡았을 때) 현재 시각을 stamp 로 `map → odom` 을 publish 한다. `tf_smoothing` 이 0 보다 크면 publish 할 때마다 이전 값에서 목표값 쪽으로 `tf_smoothing` 비율만큼만 움직인다.

### 8. 포인트 클라우드 입력 (선택)

lidar scan 말고도 `points` 클라우드를 받아 섞는다. `mapping` 과 `localization` 둘 다 같다.

- 클라우드마다 `odom` 좌표로 옮겨 높이 구간만 남기고 바닥에 내린다(지도 셀마다 점 하나). lidar 평면에 안 걸리는 낮은 턱이나 책상 상판이 scan 과 같은 2D 점이 된다.
- scan 이 올 때마다 가장 최근 클라우드를 같이 매칭한다(시각 차이가 0.5 s 안일 때. 그 사이 움직인 만큼은 odometry 가 맞춘다). 클라우드는 scan 의 절반만큼만 매칭 점을 받는다. 좁고 촘촘한 시야가 매칭을 끌고 가지 않게 하려는 것이다.
- `mapping` 에서는 클라우드 점을 막힌 셀로 넣고, 그 셀은 lidar 레이가 지우지 않는다(lidar 는 그 높이를 못 본다). 그래서 한 번 본 셀은 물건을 치워도 남는다.
- scan 이 1 s 동안 안 오면(lidar 가 없는 로봇) 클라우드만으로 매칭한다. 카메라는 보는 것이 적어, 보이는 면을 가로지르는 방향만 잡힌다.
- **지도를 만들 때와 위치를 잡을 때 입력이 같아야 한다.** lidar 만으로 만든 지도에서는 클라우드 점이 빈 셀에 떨어져 점수를 깎는다. 그런 지도에서는 `points_topic` 을 `""` 로 둔다.

### 9. 영상 주행거리계와 랜드마크 (`visual_topic`, 선택)

- 초당 10 장쯤만 본다. 기준 장 (키프레임) 과 특징점을 맞춰 움직임을 구하고, odom 예측과 0.3 m · 20° 넘게 다르면 버린다. 카메라가 base 에 대해 움직인 장 (팔) 은 쓰지 않는다.
- 새로 본 곳의 기준 장은 랜드마크로 남긴다 (최대 400 장, 오래된 것부터 버림). 다시 보면 그 장에 맞춰 쌓인 오차를 되돌린다.
- `load_state` 로 불러온 랜드마크는 `mapping` 중에 영상이 들어오면 비운다.

### 10. 3D 지도 (`map_surface_topic`, 선택)

- `mapping` 중, 매칭에 섞인 클라우드를 지도에 넣을 때 (`motion_filter` 만큼 움직였을 때) 그 3D 점을 `map` 좌표에 쌓는다. 높이 구간과 무관하게 `points_min_range` · 제외 영역만 거른다. `map_surface_save_resolution` 칸마다 한 점 (마지막 것), 색이 없으면 회색.
- 낼 때는 `map_surface_resolution` 칸으로 줄인다. `points_min_height` ~ `points_max_height` 높이의 점은 2D 격자가 벽 (확률 > 0.65) 인 칸 것만 낸다 (`surface.ply` 도 같다).
- 쌓은 점은 나중의 자세 보정으로 옮기지 않고, 치운 물건도 지우지 않는다. `mode` 를 바꾸면 모두 버리고 빈 구름을 낸다.
- 저장은 `write_state`, 불러오기 · 표시는 [srf-map](https://github.com/dooboostore-robotics/srf-map#readme) 의 map_server (`map_surface_loaded`).

## 인터페이스

### Topic

| 방향 | 이름 | 타입 | QoS | 설명 |
|---|---|---|---|---|
| 입력 | `scan_topic` 값(기본 `scan`) | `sensor_msgs/LaserScan` | `QOS_DEFAULT` | Lidar |
| 입력 | `map` | `nav_msgs/OccupancyGrid` | `QOS_LATCHED` | localization 용 지도 |
| 입력 | `points_topic` 값(기본 `points`) | `sensor_msgs/PointCloud2` | `QOS_SENSOR_DATA` | 뎁스 카메라가 지금 본 점. 센서 좌표이고 로봇 자기 몸은 뺀 것([srf-point-cloud-reconstruction](https://github.com/dooboostore-robotics/srf-point-cloud-reconstruction)이 발행). 없어도 된다 |
| 입력 | `visual_topic` 값 | `sensor_msgs/PointCloud2` | `QOS_SENSOR_DATA` | 색 점 구름 (시각 주행거리계). `""` 이면 구독 안 함 |
| 입력 | `robot_description` | `std_msgs/String` | `QOS_LATCHED` | URDF (자기 몸 거르기). `points_topic` 이나 `visual_topic` 이 있을 때 |
| 입력 | `initialpose` | `geometry_msgs/PoseWithCovarianceStamped` | `QOS_DEFAULT` | 수동/자동 초기 pose |
| 입력 | `tf`, `tf_static` | `tf2_msgs/TFMessage` | `QOS_TF` / `QOS_TF_STATIC` | `odom → sensor`, `odom → tracking_frame` |
| 출력 | `tf` | `tf2_msgs/TFMessage` | `QOS_TF` | `map_frame → odom_frame` |
| 출력 | `map` | `nav_msgs/OccupancyGrid` | `QOS_LATCHED` | mapping 모드에서만 |
| 출력 | `slam_status` | `std_msgs/String` | `QOS_LATCHED` | 현재 모드 |
| 출력 | `map_surface_topic` 값 | `sensor_msgs/PointCloud2` (xyz rgb, `map_frame`) | `QOS_LATCHED` | 3D 지도. 바뀌었을 때만, 2 s 이상 간격. `""` 이면 없음 |

### Parameter

| 이름 | 타입 | 기본값 | 검증 | 설명 |
|---|---|---|---|---|
| `map_frame` | string | `"map"` | | |
| `odom_frame` | string | `"odom"` | | |
| `tracking_frame` | string | `"base_footprint"` | | initialpose 가 가리키는 몸체 frame |
| `scan_topic` | string | `"scan"` | | 생성할 때만 읽음 (읽기 전용). `""` 이면 lidar 없음. `scan_topic` 과 `points_topic` 을 둘 다 비울 수는 없다(생성자가 예외를 던진다) |
| `points_topic` | string | `"points"` | | 생성할 때만 읽음 (읽기 전용). `""` 이면 lidar 만 쓴다 |
| `points_min_height` · `points_max_height` | double | `0.05` · `0.5` | | 쓰는 클라우드 점의 높이 구간(m, `odom` z). 아래는 바닥, 위는 로봇이 밑으로 지나가는 것 |
| `body_clear_radius` | double | `0.0` | 0 ≤ x < 2 | 지도를 만들 때 로봇 둘레 이 반경(m)을 빈 칸으로(0 = 안 함). 발밑을 못 보는 센서(카메라)만 쓰는 로봇: 안 그러면 지나온 길이 모름으로 남는다 |
| `visual_topic` | string | `""` | | 읽기 전용. 시각 주행거리계: 색 점 구름 (x y z rgb, 센서가 낸 그대로). 두 장에서 같은 곳 (특징점) 을 찾아 그 사이 움직임을 구하고, odom 과 다른 만큼 map → odom 을 바로 고친다 — odom 이 틀려도 돌 때 자세가 안 틀어진다. 비우면 끈다 (계산도 안 한다) |
| `wall_yaw_lock` | bool | `false` | | 벽 방향으로 방향을 잡는다: 지도의 벽 방향(90° 마다 같다)에서 지금 보이는 벽 방향을 뺀 것. 돌아도 오차가 안 쌓인다 — 직각 벽이 있는 실내 · 시야가 좁은 센서용. 예상 방향과 8° 넘게 다르면 안 쓴다 |
| `points_self_filter_padding` | double | `0.0` | 0 ≤ x < 0.5 | 자기 몸에 찍힌 클라우드 점을 버린다: URDF 링크마다 충돌 모양 (`robot_description`) 을 이만큼 (m) 부풀려 그 시각의 TF 로 놓는다 — 팔 · 그리퍼 포함. `0` = 끈다. `package_path` (읽기 전용) 는 `package://` 메시를 찾는 폴더 |
| `points_exclude_boxes` | string | `""` | | 클라우드에서 뺄 영역 (자기 몸 · 사용자가 정한 곳): TF 프레임에 붙은 상자라 팔 · 그리퍼 링크에 달면 같이 따라간다. 꼴 `프레임:가운데x,y,z,크기x,y,z;프레임:…` (그 프레임 좌표, m), 예) `end_effector_link:0,0,0,0.16,0.16,0.08;base_link:0,0,0.1,0.4,0.35,0.3`. 시각 주행거리계도 그 안에서는 특징점을 안 뽑는다 |
| `points_min_range` | double | `0.0` | ≥ 0 | 센서에서 이보다 가까운 클라우드 점은 버린다 (자기 팔 · 그리퍼, 깊이 카메라 최소 거리 안쪽의 노이즈). `points_topic` 에 자기 몸을 뺀 구름이 아니라 센서가 낸 구름을 그대로 줄 때 쓴다 |
| `points_max_range` | double | `0.0` | ≥ 0 | 센서에서 이보다 먼 클라우드 점은 버린다 (0 = 상한 없음). 깊이 카메라의 먼 잡음 (유리 · 반사 바닥) 은 벽 너머까지 빈칸 줄무늬를 긋는다 |
| `points_floor_slope` | double | `0.0` | 0 ≤ x < 1 | 센서에서 1 m 멀어질 때마다 아래 높이를 이만큼 올린다(센서 기울기 오차의 tan). 살짝 기운 카메라는 먼 바닥이 떠 보여 벽으로 찍힌다 |
| `package_path` | string | `""` | | 읽기 전용. `package://` 충돌 메시를 찾는 폴더 |
| `map_surface_topic` | string | `""` | | 읽기 전용. 3D 지도 점 구름을 내는 토픽 (보통 `map_surface`). `""` = 3D 를 쌓지 않는다 |
| `map_surface_resolution` | double | `0.02` | > 0 | `map_surface_topic` 으로 낼 때의 칸 (m, 실시간 화면 · costmap) |
| `map_surface_save_resolution` | double | `0.005` | > 0 | 3D 점을 쌓는 칸 (m). `write_state` 때 `surface.ply` 도 이 밀도 |
| `resolution` | double | `0.05` | > 0 | 새 지도의 셀 크기(m). 바꾸면 다음 새 지도(mapping 모드, 초기화, 지도 읽기)부터 적용 |
| `map_publish_period_sec` | double | `1.0` | > 0 | 지도 publish 주기. 바꾸면 타이머를 다시 만든다 |
| `tf_publish_period_sec` | double | `0.05` | > 0 | TF publish 주기. 바꾸면 타이머를 다시 만든다 |
| `linear_search_window` | double | `0.1` | > 0 | 평소 위치 탐색 창 ±(m) |
| `angular_search_window` | double | `6°` (0.1047 rad) | > 0 | 평소 각도 탐색 창 ±(rad) |
| `translation_delta_cost_weight` | double | `0.0` | ≥ 0 | 이동 페널티(0 = 없음) |
| `rotation_delta_cost_weight` | double | `0.0` | ≥ 0 | 회전 페널티(0 = 없음) |
| `min_score` | double | `0.55` | 0~1 | 이보다 낮은 매칭은 버림 |
| `motion_filter_max_distance` | double | `0.05` | > 0 | 지도에 삽입하기 전 최소 이동 거리(m) |
| `motion_filter_max_angle` | double | `3°` (0.0524 rad) | > 0 | 지도에 삽입하기 전 최소 회전(rad) |
| `loop_closure` | bool | `true` | | `mapping` 에서 keyframe 이 20 장 쌓이면, 지도에 넣을 때마다 keyframe 으로 남기고 loop 를 닫는다: `loop_min_travel` 넘게 떠났던 keyframe 의 `loop_search_radius` 안으로 돌아오면 최근 점을 그 둘레 옛 묶음들을 겹친 지도에 맞춰 보고 (±0.6 m, ±20°), `loop_min_score` 를 넘으면 2D 자세 그래프 (keyframe + 묶음) 를 풀어 묶음들을 새 자세로 다시 겹치고 3D 점을 그 keyframe 과 함께 옮긴다 (따로 도는 스레드) |
| `submap_length` | double | `1.0` | ≥ 0 | 묶음 (submap) 하나의 길이 (m). keyframe 을 시간 순으로 묶어 묶음마다 자기 격자를 두고, 지도는 묶음들을 그 자세로 겹친 것 (층). loop 를 닫으면 묶음 통째로 옮긴다. 0 = keyframe 마다 마디 (RTAB-Map 식). 시뮬 비교: 1 m 가 가장 고르다 (0: 느리고 39 cm 실패 한 번 · 2 m: 작은 방에서 loop 를 늦게 닫는다) |
| `loop_min_score` | double | `0.65` | (0, 1) | loop 매칭이 넘어야 하는 점수. 풀고 나서도 어긋난 loop (0.15 m 또는 5° 넘게) 는 버린다 |
| `loop_search_radius` | double | `1.0` | > 0 | 옛 keyframe 에 이만큼 (m, 지금 추정 자세로) 가까워야 loop 를 찾아본다 |
| `loop_min_travel` | double | `3.0` | > 0 | keyframe 을 떠나 이만큼 (m) 지나야 loop 후보가 된다 |
| `num_matching_points` | int | `60` | > 0 | 매칭에 쓰는 점 개수(대략) |
| `match_every` | int | `1` | ≥ 1 | N 번째 scan 마다 처리 |
| `tf_smoothing` | double | `0.0` | 0 ≤ x < 1 | 0 이면 바로 적용 |
| `mode` | string | `"mapping"` | `idle`·`mapping`·`localization` | 실행 중 변경 가능 |

### Service

| 이름 | 요청 → 응답 | 하는 일 |
|------|-------------|---------|
| `<node>/write_state` | `String` (파일 경로) → `Bool` | 쌓은 3D 점이 있으면 같은 폴더의 `surface.ply` 로 `map_surface_save_resolution` 밀도 그대로 쓴다. 그리고 영상 랜드마크 (`visual_topic` 이 쌓은 기준 장과 그 map 자세) 를 그 파일로 쓴다. 어느 쓰기든 실패하면 `false`. map_catalog 가 지도를 저장할 때 `<지도 폴더>/slam_state.bin` 으로 부른다 (map_saver 가 먼저 쓴 `surface.ply` 를 덮는다) |
| `<node>/load_state` | `String` (파일 경로) → `Bool` | 그 파일을 읽어 지도에 고정된 랜드마크로 둔다 — localization 중 그 곁을 지나면 (1 초에 한 번, 가까운 세 장) map 자세를 그 장에 맞춘다. 지도를 불러온 직후 벽이 안 보여도 자리가 잡힌다. 파일이 없으면 랜드마크 없이 간다 |

### 카메라만 쓸 때 (시뮬에서 잰 값)

- 매칭 점이 평평한 벽 한 면뿐이면 그 벽을 따라가는 쪽 보정은 버린다 (`observable_correction`): 좁은 시야에서는 그쪽 자리가 점으로 정해지지 않아, 그대로 받으면 매칭마다 밀린 것이 쌓인다. SLAM 한 바퀴 끝 오차 7 ~ 14 cm → 약 2 cm.
- 카메라가 바닥만 보면 지도 (벽) 에 맞출 점이 없다. 5 초쯤 이어지면 경고를 낸다. 카메라를 정면으로 들면 벽이 안 보이는 장이 수백 장 → 서너 장으로 준다.

## 예제

```cpp
#include "srf_cartographer/nodes/cartographer_node.hpp"

// 지도 만들기
nodes.push_back(std::make_unique<srf_cartographer::CartographerNode>(context));

// 저장된 지도에서 위치 추정 (map_server/map_catalog 가 map topic 을 publish)
nodes.push_back(std::make_unique<srf_cartographer::CartographerNode>(
    context, "cartographer_node",
    std::map<std::string, srf_engine::ParamValue>{
        {"mode", std::string("localization")},
        {"translation_delta_cost_weight", 10.0},
        {"rotation_delta_cost_weight", 10.0},
    }));
```

[map_catalog](https://github.com/dooboostore-robotics/srf-map/blob/main/docs/map_catalog.md) 가 모드를 대신 바꿔 준다(`map_catalog/mapping` → `mapping`, `map_catalog/load` → `localization`). 직접 바꾸려면 `cartographer_node/set_parameters` 로 `mode` 를 바꾼다.

상태: `mode()`, `slam_status()`, `scans()`(채택된 scan 수), `rejected()`, `localized()`, `map_cells()`, `map_to_odom()`, `loop_closures()`(이번 지도에서 닫은 loop 수).

## ROS 2 와 다른 점

- loop closure 는 cartographer 보다 작다. keyframe 과 submap(`submap_length`)이 2D pose graph 를 이루고, 배경 스레드에서 작은 Gauss-Newton 최적화기(`src/pose_graph.cpp`)로 푼다. loop 후보는 지금 추정 자세 둘레(±0.6 m, ±20°)에서만 찾으므로, 쌓인 오차가 그보다 큰 loop 는 찾지 못한다. 전체 지도를 대상으로 한 전역 탐색은 없다. 넓은 곳에서 오래 달리면 loop 가 닫히지 않는 동안 지도가 휠 수 있다.
- cartographer_ros 에 없는 것: scan 과 함께(또는 단독으로) 매칭하는 깊이 카메라 점 구름, landmark 를 쓰는 카메라 시각 주행거리계, 3D 지도, `wall_yaw_lock`.
- 설정은 Lua 파일이 아니라 node parameter 다. 일부 parameter 이름(`translation_delta_cost_weight`, `linear_search_window`, `angular_search_window`, `min_score`, `motion_filter_max_*`)은 cartographer 와 뜻이 같다.
- localization 모드는 node 하나 안에서 `mode` parameter 로 바꾼다(cartographer 는 pure localization 설정과 별도 launch 를 쓴다).
- **`initialpose` 의 covariance 가 탐색 창을 정한다**(cartographer_ros 에는 없는 동작).

## 주의 사항과 한계

- `mode` 를 `mapping` 으로 바꾸면 현재 지도를 버리고 **시작점(현재 odom origin) 기준의 새 지도**를 시작한다.
- `localization` 으로 바꾸면 현재 `map → odom` 을 그대로 두고 (막 켰으면 0 = "지도 origin = 현재 odom origin") 넓게 탐색한다. 로봇이 다른 곳에 있으면 `initialpose` 를 준다([map_catalog](https://github.com/dooboostore-robotics/srf-map/blob/main/docs/map_catalog.md) 는 저장된 pose 를 자동으로 알려 준다).
- scan, 몸체, odom 사이의 TF 가 없으면 아무것도 하지 않는다.
- `tf_smoothing` 은 값이 **작을수록** 더 천천히 따라간다(0.1 = 매번 10%). 하지만 0 은 "smoothing 없음(바로 적용)" 이라서 0 근처에서 동작이 불연속이다.
- origin 이 회전된 지도는 맞지 않는다.

## 관련 문서

- [map_catalog](https://github.com/dooboostore-robotics/srf-map/blob/main/docs/map_catalog.md) — 지도 이름 관리, 모드 전환, pose 저장/복원
- [map_server](https://github.com/dooboostore-robotics/srf-map/blob/main/docs/map_server.md) · [map_saver](https://github.com/dooboostore-robotics/srf-map/blob/main/docs/map_saver.md)
- [ekf](https://github.com/dooboostore-robotics/srf-localization/blob/main/docs/ekf.md) · [diff_drive_odometry](https://github.com/dooboostore-robotics/srf-localization/blob/main/docs/diff_drive_odometry.md) — `odom → base_footprint`
- [frontier_explorer](https://github.com/dooboostore-robotics/srf-nav/blob/main/docs/frontier_explorer.md) — mapping 중 자동 탐사

## 소스 위치

- [`include/srf_cartographer/nodes/cartographer_node.hpp`](include/srf_cartographer/nodes/cartographer_node.hpp)
- [`src/nodes/cartographer_node.cpp`](src/nodes/cartographer_node.cpp)
- [`include/srf_cartographer/scan_matcher.hpp`](include/srf_cartographer/scan_matcher.hpp)
- [`include/srf_cartographer/probability_grid.hpp`](include/srf_cartographer/probability_grid.hpp)
- [`include/srf_cartographer/pose_graph.hpp`](include/srf_cartographer/pose_graph.hpp) · [`src/pose_graph.cpp`](src/pose_graph.cpp) (loop closure)
- [`include/srf_cartographer/visual_odometry.hpp`](include/srf_cartographer/visual_odometry.hpp) · [`src/visual_odometry.cpp`](src/visual_odometry.cpp)
- 테스트: [`tests/test_cartographer.cpp`](tests/test_cartographer.cpp)
