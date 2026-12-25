[English](README.md) · 한국어

# srf-cartographer — 2D SLAM (지도 작성 + 위치 추정)

**지도를 그리고, 그 위에서 자기 자리를 찾는다.** 라이다나 깊이 카메라, 또는 둘 다로 하는 2D SLAM이다. Cartographer를 작게 옮겼다. [소개 페이지](https://dooboostore-robotics.github.io/package/srf-cartographer).

![벽과 로봇, 붉은 라이다 점이 있는 방의 2D 지도](docs/images/front/hero.jpg)

*라이다로 만든 지도를 웹 뷰어로 본 것. 회색은 빈 바닥, 붉은 점은 라이다가 지금 보는 곳이다. 시뮬레이션.*

| 지도를 만든다 | 있는 지도를 쓴다 | 라이다가 없어도 |
|---|---|---|
| 처음 가는 곳을 한 번 돌면 지도가 자란다. | 저장해 둔 지도 위에서는 로봇의 자리만 바로잡는다. | 손에 든 깊이 카메라로도 된다. 언제 길을 잃는지는 [잰 값](#잰-값)에 있다. |

## 해 보기: 바퀴가 틀렸다

로봇은 x 1.30, y 1.10에 0.10만큼 돌아서 있다. 바퀴는 11 cm 떨어진 곳을 말한다. 벽에 맞추면 지도 한 칸, 5 cm 안쪽까지 바로잡힌다:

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

칸을 2 cm로 바꾸면 진짜 자리 둘레에서 시작한 100번 가운데 18번이 5 cm 넘게 틀렸고, 5 cm 칸에서는 한 번도 없었다. 지어낸 이 방에서 스캔 한 번으로 해 본 것이고, 까닭은 아직 모른다.

여기서는 방을 지어냈다. 로봇에서는 [예제](#예제)처럼 `CartographerNode`를 만든다. [빌드](#빌드)대로 빌드한다.

## 무엇이 들어 있나

> **요약**: lidar scan 을 occupancy grid 에 맞춰 보며(scan matching) 로봇 pose 를 보정하고 `map → odom` TF 를 publish 한다. 깊이 카메라의 점 구름(`points_topic`)과 카메라 시각 주행거리계(`visual_topic`)를 입력으로 더할 수 있다. `mapping` 모드에서는 새 지도를 만들어 `map` topic 으로 publish 하고, `localization` 모드에서는 기존 지도에 맞춰 pose 만 보정한다. cartographer_ros(2D)를 단순화해서 옮긴 것이다.


[srf family](https://github.com/dooboostore-robotics/srf/blob/main/README_KO.md#srf-패밀리) 의 일부: static library 하나, `srf_cartographer`(CMake target `srf_cartographer::srf_cartographer`)이며 [srf-engine](https://github.com/dooboostore-robotics/srf-engine) 과 [srf-tf](https://github.com/dooboostore-robotics/srf-tf) 위에 만들어졌다. srf-engine 에서 떼어 나왔다(예전에는 `srf_engine/nodes/cartographer.hpp` · `srf_engine/cartographer/`, `srf_engine::nodes::Cartographer` · `srf_engine::cartographer::`). node 이름, parameter, topic, TF 는 그대로다.

## 빌드

srf-engine, srf-tf, srf-point-cloud-reconstruction 을 이 repo 옆에 둔다(또는 `-DSRF_ENGINE_DIR=` / `-DSRF_TF_DIR=` / `-DSRF_POINT_CLOUD_RECONSTRUCTION_DIR=` 을 넘긴다. 없으면 GitHub 에서 한 번 받아 온다):

```bash
git clone https://github.com/dooboostore-robotics/srf-engine.git
git clone https://github.com/dooboostore-robotics/srf-tf.git
git clone https://github.com/dooboostore-robotics/srf-point-cloud-reconstruction.git   # 저장하는 지도의 면을 이 라이브러리의 TSDF · 메셔로 만든다
git clone https://github.com/dooboostore-robotics/srf-cartographer.git && cd srf-cartographer
cmake -S . -B build -DCMAKE_BUILD_TYPE=Release
cmake --build build -j 4
ctest --test-dir build --output-on-failure      # srf_cartographer_tests
```

내 프로젝트에서는 srf-engine 과 srf-tf (srf-point-cloud-reconstruction 을 직접 더하면 그것도) 다음에:

```cmake
add_subdirectory(../srf-cartographer srf_cartographer)
target_link_libraries(my_robot PRIVATE srf_cartographer::srf_cartographer)
```

## 언제 쓰나

- 새 장소의 **지도를 만들 때**(`mode=mapping`).
- 저장된 지도 위에서 **로봇이 어디 있는지** 계속 알고 싶을 때(`mode=localization`, [map_server](https://github.com/dooboostore-robotics/srf-map/blob/main/docs/map_server_KO.md)/[map_catalog](https://github.com/dooboostore-robotics/srf-map/blob/main/docs/map_catalog_KO.md) 가 지도를 publish).
- 바퀴 odometry 가 미끄러져도 정확한 map frame pose(`map → base_footprint`)가 필요한 navigation 에.

![웹 뷰어에서 본 시뮬레이션 방의 2D 지도: 회색은 빈 곳, 어두운 테두리는 벽, 빨간 점은 지금 라이다 스캔, 오른쪽은 SLAM 패널](docs/images/map-lidar-room.png)

*시뮬레이션에서 LDS-03 라이다로 지도를 만드는 모습 (웹 뷰어).*

## 흐름도

이 node 가 맡는 TF tree 부분:

```mermaid
flowchart LR
    map -- "이 노드" --> odom -- "odometry<br/>(ekf …)" --> base_footprint -- "tf_static" --> base_scan
```

```mermaid
flowchart LR
    S["scan<br/>(LaserScan)"] --> C[cartographer_node]
    P["points<br/>(깊이 카메라)"] --> C
    M["map (latched)<br/>map_server 의<br/>지도"] --> C
    IP["initialpose<br/>(2D Pose Estimate)"] --> C
    TF["tf / tf_static"] --> C
    C -- "map → odom" --> T[TF]
    C -- "map (latched,<br/>mapping 때)" --> V["viewer ·<br/>map_saver · nav2"]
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
    note right of idle: scan 무시 ·<br/>TF/map 안 냄
    note right of localization: map 으로 받은<br/>지도에 맞춘다
```

scan 하나 처리하기:

```mermaid
flowchart TD
    A["scan 이나<br/>구름 도착"] --> Q{"건너뛰나?"}
    Q -- "예" --> X["마지막 보정값<br/>그대로"]
    Q -- "아니오" --> G{"지도가<br/>비었나?"}
    G -- "예, localization" --> X
    G -- "아니오" --> M["예측 자세<br/>둘레 탐색"]
    M --> SC{"score ≥<br/>min_score?"}
    SC -- "예" --> UP["찾은 자세<br/>쓰기"]
    SC -- "아니오" --> REJ["예측 자세 그대로<br/>rejected + 1"]
    UP & REJ --> MO["map → odom"]
    G -- "예, mapping" --> MO
    MO -- "mapping 이고<br/>motion_filter 만큼<br/>움직였으면" --> ADD["지도에<br/>더하기"]
```

건너뛰는 때: `idle`, `match_every` 번째가 아닌 scan, TF 가 없을 때, 지난 매칭에서 1 cm · 0.5° 미만 움직였고 `stationary_match_period` 도 안 지났을 때, 유효한 점이 10 개가 안 될 때.

짜임 · 스레드 · 지도 하나가 시작부터 저장까지 가는 차례 · 상태: [architecture](docs/architecture_KO.md). 잰 정확도와 시간: [잰 값](#잰-값).

## 동작 방식

### 1. Occupancy grid (ProbabilityGrid)

- 각 셀은 "벽일 확률"을 **log-odds** 로 쌓는다. ray 가 지나가는 셀은 −0.4(빈 쪽으로), 끝점 셀은 +0.85(벽 쪽으로)를 받고, 값은 −2.0 ~ 3.5 로 제한한다.
- 셀은 필요할 때만 만든다. 모르는 셀의 확률은 0.5 다.
- map 메시지로 publish 할 때는 건드린 셀을 모두 담는 가장 작은 직사각형으로 잘라 확률 0~100(모르면 −1)으로 바꾼다.
- **모름 칸 정하기 (`fill_holes_2d`, 기본 끔, 보는 용도로만)**, 두 가지다. **지름(m)**: 이어진 모름 칸의 덩어리 가운데, 둘레가 모두 빈 칸(50 미만)이고 그것을 담는 원이 준 지름보다 작은 것을 빈 칸(0)으로 낸다. 벽 쪽 칸에 모서리로라도 닿거나 지도 가장자리에 닿은 덩어리는 모름으로 남고, 벽의 끊긴 틈은 잇지 않는다. 내는 `map` 만 바뀐다: 맞추기 · 묶음(submap) · loop 는 이것을 보지 않는다. **저장한 지도에는 채운 칸이 들어간다**(map_saver 는 받은 `map` 을 적는다). 그 지도에서 위치를 잡을 때도 쓰인다.
  - **`surface`**: *저장하는* 지도의 모름 칸을, 저장할 때 만드는 면으로 정한다(그 면과 `fill_holes_3d` 가 켜져 있어야 한다). 카메라가 본 면만 쓴다: `points_min_height` ~ `points_max_height` 에 본 면이 있으면 벽, 바닥 높이에 본 면이 있고 그 높이 사이를 지나는 면이 (본 것이든 메운 것이든) 없으면 빈 칸, 나머지는 모름 그대로. 메운 면은 짐작이라 벽도 바닥도 만들지 않는다. 그래서 방 바깥이 칠해지지 않는다. 본 칸은 바꾸지 않는다. 실시간 `map` · 맞추기 · loop 에는 안 들어간다. 면이 다 된 뒤에 `map.pgm` 을 고쳐 쓰므로, 그 전에 불러온 지도는 다시 불러와야 한다.
  - **켜기 전에**: 로봇이 이 지도로 길을 찾게 하지 않는다. 시뮬 교실 넷(2026-12-23, 참 자세, 옮긴 물건 없음, `fill_holes_3d: full`)에서 `surface` 가 새로 빈 칸이라고 한 칸의 97 % 가 정말 비었고, 물건이라고 한 칸의 95 % 가 물건이었다. 카메라가 직접 빈 칸으로 본 칸은 87–88 % 다. 새 빈 칸은 지도에 이미 있던 틀린 틈을 잇기도 한다: 반지름 18 cm 로봇이 갈 수 있어 보이지만 못 가는 자리가 네 방 합쳐 3650 → 4508 칸으로 늘었다. 지름 0.3 방식은 45–51 % 만 맞았고(방 둘, 앞서 잰 값), 실물 손 녹화에서는 그렇게 채운 칸(30 cm 미만)의 66 % 위에 물체가 있었다.
- 저장된 지도(`OccupancyGrid`)를 받으면 셀 값(0~100)을 확률(0.01~0.99 로 제한) → log-odds 로 바꿔 grid 를 만든다. **지도 origin 의 회전은 무시한다.**

### 2. Scan matching

예측 pose(`map_to_odom ∘ odom 기준 센서 pose`) 주변을 grid 로 탐색해서, scan 점들이 **벽 확률이 높은 셀에 가장 잘 놓이는** pose 를 찾는다.

- 세 번에 걸쳐 점점 촘촘하게: (5 cm, 0.025 rad) → (1.25 cm, 0.00625 rad) → (3 mm, 0.0015 rad). 첫 단계는 `±linear_search_window` 와 `±angular_search_window` 를 덮고, 그다음 단계는 이전 단계 step 의 절반 범위만 덮는다.
- Score = 점 위치에서의 벽 확률 평균(bilinear interpolation).
- **delta cost**: `matcher.translation_delta_cost_weight`(wt)나 `matcher.rotation_delta_cost_weight`(wr)가 0 보다 크면 score 에 `exp(−(wt·translation² + wr·rotation²))` 을 곱한다. 예측 pose 에서 멀어질수록 score 가 낮아지므로, 지도에 없는 사람이나 물체에서 나온 몇 개의 점이 pose 를 옆으로 끌고 가지 못한다.
- scan 점은 `num_matching_points` 개 정도로 고르게 솎아 낸다(속도 때문).
- score 가 `min_score` 보다 낮으면 그 매칭은 버리고(`rejected()` 증가) odometry 예측을 그대로 믿는다.

### 3. 재위치 추정 — 탐색 창 넓히기

다음 경우에는 **바로 다음 매칭**이 평소보다 넓게 탐색한다.

| 언제 | 탐색 창 |
|---|---|
| `mapping` 이나 `localization` 모드로 바꿀 때(시작 pose 를 모름) | 평소 창 × 5 |
| covariance 가 0 인 `initialpose` 를 받았을 때(화면에서 대충 클릭) | 평소 창 × 5 |
| 좁은 매칭이 `relocalize_after_rejects` 번 잇달아 버려졌을 때(기본 끔) | `relocalize_linear_window`, `relocalize_angular_window` |
| covariance 가 있는 `initialpose` | 위치: `max(linear_search_window, min(3·σxy, 1.0 m))`<br/>각도: `max(angular_search_window, min(3·σyaw, 0.6 rad))` |

넓은 매칭이 버려지면 서 있어도 1 초마다 다시 해 본다.

`σxy = √max(cov[0], cov[7])`, `σyaw = √cov[35]`. 즉 covariance 가 작아도 탐색 범위가 평소 창보다 좁아지지는 않는다. 예를 들어 [map_catalog](https://github.com/dooboostore-robotics/srf-map/blob/main/docs/map_catalog_KO.md) 가 σ 10 cm, 5° 로 저장된 pose 를 알려 주면, 위치는 `max(0.1, 0.3) = ±0.3 m`, 각도는 `max(6°, 15°) = ±15°` 를 탐색한다.

### 4. initialpose

`initialpose`(`PoseWithCovarianceStamped`, `header.frame_id` 는 `map_frame` 이어야 함)를 받으면 현재 `odom → tracking_frame` TF 와 합쳐 `map → odom` 을 바로 다시 계산하고, 위의 "재위치 추정"을 켠다. `odom → tracking_frame` TF 를 아직 얻을 수 없으면 경고를 내고 메시지를 무시한다.

### 5. 멈춰 있을 때

한 번 위치를 잡은 뒤 센서가 **1 cm, 0.5°** 미만으로 움직였으면 매칭을 건너뛰고 마지막 보정값을 쓴다(CPU 절약. mapping 중에도 지도는 바뀌지 않는다). 그래도 `stationary_match_period`(4 s)마다 한 번은 맞춰서, 처음 위치가 조금 틀렸으면 서 있는 동안 고쳐진다. `odom_static` 이면 늘 맞춘다.

### 6. 지도에 삽입하기 (mapping)

매칭 뒤, 마지막으로 삽입한 pose 이후 로봇이 `motion_filter_max_distance` 이상 움직였거나 `motion_filter_max_angle` 이상 돌았을 때만 scan 을 grid 에 삽입한다. 갱신된 지도는 `map_publish_period_sec` 마다 `map` topic(latched)으로 publish 한다. 자기가 낸 지도가 `map` topic 으로 다시 들어오면(stamp 와 크기가 같으면) 무시한다.

### 7. TF publish

`tf_publish_period_sec` 마다(`idle` 이 아니고 한 번이라도 위치를 잡았을 때) 현재 시각을 stamp 로 `map → odom` 을 publish 한다. `tf_smoothing` 이 0 보다 크면 publish 할 때마다 이전 값에서 목표값 쪽으로 `tf_smoothing` 비율만큼만 움직인다.

### 8. 포인트 클라우드 입력 (선택)

lidar scan 말고도 `points` 클라우드를 받아 섞는다. `mapping` 과 `localization` 둘 다 같다.

- 클라우드마다 `odom` 좌표로 옮겨 높이 구간만 남기고 바닥에 내린다(지도 셀마다 점 하나). lidar 평면에 안 걸리는 낮은 턱이나 책상 상판이 scan 과 같은 2D 점이 된다.
- 마지막으로 쓴 것에서 0.09 s 안에 온 클라우드는 건너뛴다(초당 10 장쯤 쓴다).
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
- loop 를 닫으면 쌓은 점도 그것을 넣은 keyframe 이 옮겨진 만큼 옮긴다. 치운 물건은 지우지 않는다. `mode` 를 바꾸면 모두 버리고 빈 구름을 낸다. `localization` 에서는 쌓지 않고 지금 보는 한 장만 낸다.
- **작은 구멍 채우기 (`fill_holes_3d`, 기본 `full`: 저장하는 면만)**: 숫자(지름 m)를 주면 내는 구름에서 평평한 면 안의 빈자리를 같은 간격의 점으로 메운다. 색은 둘레의 점에서 번진다. 바깥으로 트인 자리, 물체 사이 틈, 면이 아닌 어수선한 곳, 두 칸 이하의 틈은 그대로 둔다. `points_min_height` ~ `points_max_height` 에서는 내는 2D 지도가 벽인 칸에만 더하고 그 위로는 더하지 않으므로 2D costmap 에 새 장애물이 안 생긴다(3D costmap 은 그 벽 칸 안의 높이 층이 더 찰 수 있다). `surface.ply` 에는 이 점이 안 들어간다. `full` 은 점을 채우지 않는다: 점만 보고는 못 본 곳과 통로를 가를 수 없다. 아래의 면만 채운다. 많아야 2 초에 한 번 돈다(시간은 [잰 값](#잰-값)).
- **면 (3D 지도를 켜면 저절로)**: `map_surface_topic` 을 주면 면도 만든다. 3D 지도를 다른 노드(srf-point-cloud-reconstruction)가 만드는 앱은 `map_mesh_memory_mb` 를 주어 면만 켠다. `mapping` 중 keyframe 마다의 구름을 6 자유도 센서 자세와 함께 메모리에 갖고 있는다. 보는 방향마다 가장 가까운 점 하나로 솎는다(keyframe 하나에 약 90 KB). 지도를 저장할 때 `write_state` 가 loop 까지 고친 자세와 함께 `keyframe_clouds.bin` 으로 적고(93 초 걸은 녹화에서 40 MB) 답한다. 그 뒤 이 파일로 srf-point-cloud-reconstruction 이 CPU 에서 면을 만들어 `surface.ply` 에 더한다: 칸은 `map_surface_resolution`, 깊이는 4 m 까지, 구멍은 `fill_holes_3d` 대로 채운다(기본은 빈틈없이). 채우면 저장에 시간과 메모리가 더 든다: 손에 들고 132 초 걸은 녹화(keyframe 514 개, 칸 2 cm, 2026-12-23 에 잼)에서 PC 코어 하나로 `none` 43 초 · 1.2 GB, `full` 66 초 · 1.8 GB 였다. 라즈베리파이에서는 몇 배 느릴 것이다(거기서는 안 쟀다). 부담되면 `fill_holes_3d: none`. 채운 면에는 `property uchar filled` = 1 이 붙는다.
  - CPU 코어의 절반만, 낮은 우선순위로 돈다(리눅스): 지도와 주행이 먼저다. 위의 93 초 녹화가 PC 코어 하나로 (2026-12-23) 2 cm 칸 40 초, 3 cm 21 초, 5 cm 10 초(`full` 은 12 초) 걸렸다. Raspberry Pi 는 그 몇 배로 본다(재지 않았다). 거기서는 5 cm 를 쓴다.
  - 진행과 결과는 `diagnostics` 의 `<노드>: map_mesh` (`state` building · done · failed, `percent`, `map`). 파일은 다 된 뒤에만 바꿔 끼운다. 그 전에 App 이 꺼지면 점과 `keyframe_clouds.bin` 이 남고, 그 지도를 다시 불러올 때(`load_state`) 면을 처음부터 만든다.
  - 면의 꼭짓점은 지도의 점이 아니다: 점을 읽는 쪽(map_server 의 `map_surface_loaded`, 그것을 쓰는 costmap)은 건너뛴다. 다른 프로그램에는 표준 PLY 메시다.
  - 메모리 상한을 넘으면 덜 움직인 keyframe 부터 버린다. 저장하기 전에는 디스크에 아무것도 쓰지 않는다. 면은 깊이 카메라만 만든다: 360° 라이다의 구름은 재료로 남지만 면은 안 만든다. 벽 높이에 아무것도 안 보이는 장은 keyframe 이 아니라서 그 자리는 빈다.
- 저장은 `write_state`, 불러오기 · 표시는 [srf-map](https://github.com/dooboostore-robotics/srf-map/blob/main/README_KO.md) 의 map_server (`map_surface_loaded`).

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
| 출력 | `map_path` | `nav_msgs/Path` | `QOS_LATCHED` | 마지막 loop 로 고친 keyframe 자세들(`map_frame` 에서 본 `tracking_frame`, 자세마다 그 구름 · 스캔의 시각). rtabmap 의 `mapPath` 와 같은 뜻이다. loop 를 닫을 때만 내고, 새 지도를 시작하면 빈 것을 낸다. srf-point-cloud-reconstruction 이 이것으로 3D 지도를 다시 쌓는다. `enable_map_path` 로 끈다 |
| 출력 | `diagnostics` | `diagnostic_msgs/DiagnosticArray` | `QOS_DEFAULT` | 1 초마다: `<node>: loop`(`loop_stats()` 의 것), 저장한 뒤에는 `<node>: map_mesh` 도 |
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
| `visual_topic` | string | `""` | | 읽기 전용. 시각 주행거리계: 색 점 구름 (x y z rgb, 센서가 낸 그대로. rgb 0 인 점은 색이 없는 점이라 뺀다). 두 장에서 같은 곳 (특징점) 을 찾아 그 사이 움직임을 구하고, odom 과 다른 만큼 map → odom 을 바로 고친다 — odom 이 틀려도 돌 때 자세가 안 틀어진다. 비우면 끈다 (계산도 안 한다) |
| `odom_static` | bool | `false` | | odom 이 움직임을 전혀 모른다(손에 든 카메라: `odom → base` 가 고정 TF). 보통은 odom 이 안 움직였다고 하면 매칭을 건너뛰는데, 켜면 지난 자세를 예측으로 삼아 클라우드마다 맞춘다. `matcher.translation_delta_cost_weight` = `matcher.rotation_delta_cost_weight` = 0 과 더 넓은 탐색 창을 같이 쓴다 |
| `enable_map_path` | bool | `true` | | loop 를 닫을 때 `map_path` 를 낸다 |
| `wall_yaw_lock` | bool | `false` | | 벽 방향으로 방향을 잡는다: 지도의 벽 방향(90° 마다 같다)에서 지금 보이는 벽 방향을 뺀 것. 돌아도 오차가 안 쌓인다 — 직각 벽이 있는 실내 · 시야가 좁은 센서용. 예상 방향과 8° 넘게 다르면 안 쓴다 |
| `points_self_filter_padding` | double | `0.0` | 0 ≤ x < 0.5 | 자기 몸에 찍힌 클라우드 점을 버린다: URDF 링크마다 충돌 모양 (`robot_description`) 을 이만큼 (m) 부풀려 그 시각의 TF 로 놓는다 — 팔 · 그리퍼 포함. `0` = 끈다. `package://` 메시는 App 의 `context.packages()` (`Context::Options::packages`) 로 찾는다 |
| `points_exclude_boxes` | string | `""` | | 클라우드에서 뺄 영역 (자기 몸 · 사용자가 정한 곳): TF 프레임에 붙은 상자라 팔 · 그리퍼 링크에 달면 같이 따라간다. 꼴 `프레임:가운데x,y,z,크기x,y,z;프레임:…` (그 프레임 좌표, m), 예) `end_effector_link:0,0,0,0.16,0.16,0.08;base_link:0,0,0.1,0.4,0.35,0.3`. 시각 주행거리계도 그 안에서는 특징점을 안 뽑는다 |
| `points_min_range` | double | `0.0` | ≥ 0 | 센서에서 이보다 가까운 클라우드 점은 버린다 (자기 팔 · 그리퍼, 깊이 카메라 최소 거리 안쪽의 노이즈). `points_topic` 에 자기 몸을 뺀 구름이 아니라 센서가 낸 구름을 그대로 줄 때 쓴다 |
| `points_max_range` | double | `0.0` | ≥ 0 | 생성할 때만 읽음. 센서에서 이보다 먼 클라우드 점은 버린다 (0 = 상한 없음). 깊이 카메라의 먼 잡음 (유리 · 반사 바닥) 은 벽 너머까지 빈칸 줄무늬를 긋는다 |
| `transform_timeout` | double | `0.0` | 0 – 1 | 생성할 때만 읽음. 구름 시각의 odom 자세를 이만큼 (s) 기다린다 (`slam_toolbox` 와 같다). odom 을 같은 구름으로 구할 때 (ICP 오도메트리) 켠다: 구름이 먼저 오므로 안 기다리면 앞 장의 자세로 그려지고 그 장의 영상 특징을 `VisualLoopCloser` 가 못 쓴다 |
| `points_angle_increment` | double | `0.0` | 0 ≤ x < 0.5 | 생성할 때만 읽음. 내는 지도를 센서마다 이 폭 (rad) 의 방향 칸에서 가장 가까운 클라우드 점만으로 그린다 — `pointcloud_to_laserscan` 과 같다 (0 = 다 그린다). 책상 윗면 · 먼 잡음이 넓게 칠해지지 않고 앞쪽 윤곽만 선으로 남는다. 지도를 만드는 동안 맞추기 · loop 는 모든 점을 쓰고, 그 지도에서 위치를 잡을 때는 가까운 점만 쓴다 |
| `points_floor_slope` | double | `0.0` | 0 ≤ x < 1 | 센서에서 1 m 멀어질 때마다 아래 높이를 이만큼 올린다(센서 기울기 오차의 tan). 살짝 기운 카메라는 먼 바닥이 떠 보여 벽으로 찍힌다 |
| `map_surface_topic` | string | `""` | | 읽기 전용. 3D 지도 점 구름을 내는 토픽 (보통 `map_surface`). `""` = 3D 를 쌓지 않는다 |
| `map_surface_resolution` | double | `0.02` | > 0 | `map_surface_topic` 으로 낼 때의 칸 (m, 실시간 화면 · costmap) |
| `map_surface_save_resolution` | double | `0.005` | > 0 | 3D 점을 쌓는 칸 (m). `write_state` 때 `surface.ply` 도 이 밀도 |
| `fill_holes_3d` | string | `"full"` | `none` · `full` · 0 보다 큰 지름(m)의 글 | 내는 3D 점과 저장할 때 만드는 면에서 이보다 작은 구멍을 채운다. `full` 은 면만 빈틈없이 닫고 점은 그대로 둔다. yaml 에서는 따옴표로: `"0.15"` |
| `map_mesh_memory_mb` | double | `map_surface_topic` 이 있으면 `200.0`, 없으면 `0.0` | ≥ 0 | 지도를 저장할 때 `surface.ply` 의 면을 만들 재료(keyframe 의 구름, `keyframe_clouds.bin` 으로도 적는다)를 메모리에 갖고 있을 한도(MB). `0` = 갖고 있지 않고 면도 없다 |
| `occluded_clear_m` | double | `0.0` | ≥ 0 | 저장할 때 만드는 면에 쓴다. 0 보다 크면 다시 본 면보다 이 거리(m) 안쪽 뒤에 있는, 전에 잰 면을 지운다(srf-point-cloud-reconstruction 의 것과 같은 뜻). `0` 이면 남긴다: 낮은 벽 뒤로 본 바닥이 남지만, 카메라 쪽으로 옮긴 물건의 옛 면도 남는다. 그 물건이 떠나고 그 자리를 다시 꿰뚫어 보면 지워진다. `1.5` 는 전에 본 벽 · 바닥도 지운다: 시뮬 마을에서 칸의 8 %, `0` 이면 1 % |
| `fill_holes_2d` | string | `"none"` | `none` · `surface` · 0 보다 큰 지름(m)의 글 | 보는 용도로만. 지름: 빈 칸으로만 둘러싸인 이보다 작은 모름을 내는 `map` (그래서 저장하는 지도도) 에서 빈 칸으로. `surface`: 저장하는 지도의 모름을 카메라가 본 면의 높이로 정한다. `fill_holes_3d` 가 `none` 이면 거절한다. yaml 에서 숫자는 따옴표로: `"0.15"` |
| `fill_holes_3d_initial` · `fill_holes_2d_initial` | string | | 읽기 전용 | 노드가 켜질 때의 두 값 (화면이 "설정 파일 값" 으로 보인다). 면을 만들 때 쓴 `fill_holes_3d` 는 `surface.ply` 머리에 `comment srf_fill_holes <값>` 으로 남는다 |
| `resolution` | double | `0.05` | > 0 | 새 지도의 셀 크기(m). 바꾸면 다음 새 지도(mapping 모드, 초기화, 지도 읽기)부터 적용 |
| `map_publish_period_sec` | double | `1.0` | > 0 | 지도 publish 주기. 바꾸면 타이머를 다시 만든다 |
| `tf_publish_period_sec` | double | `0.05` | > 0 | TF publish 주기. 바꾸면 타이머를 다시 만든다 |
| `linear_search_window` | double | `0.1` | > 0 | 평소 위치 탐색 창 ±(m) |
| `angular_search_window` | double | `6°` (0.1047 rad) | > 0 | 평소 각도 탐색 창 ±(rad) |
| `relocalize_after_rejects` · `relocalize_linear_window` · `relocalize_angular_window` | int · double · double | `0` · `1.0` · `π` | ≥ 0 · > 0 · > 0 | 좁은 창 매칭이 이만큼 잇달아 버려지면 (놓쳤다) 이 창으로 한 번 넓게 다시 찾는다 (mapping · localization), `matcher.relocalization_device` 로. `0` = 안 한다 |
| `min_score` | double | `0.55` | 0~1 | 이보다 낮은 매칭은 버림 |
| `motion_filter_max_distance` | double | `0.05` | > 0 | 지도에 삽입하기 전 최소 이동 거리(m) |
| `motion_filter_max_angle` | double | `3°` (0.0524 rad) | > 0 | 지도에 삽입하기 전 최소 회전(rad) |
| `submap_length` | double | `1.0` | ≥ 0 | 묶음 (submap) 하나의 길이 (m). keyframe 을 시간 순으로 묶어 묶음마다 자기 격자를 두고, 지도는 묶음들을 그 자세로 겹친 것 (층). loop 를 닫으면 묶음 통째로 옮긴다. 0 = keyframe 마다 마디 (RTAB-Map 식). 시뮬 비교: 1 m 가 가장 고르다 (0: 느리고 39 cm 실패 한 번 · 2 m: 작은 방에서 loop 를 늦게 닫는다) |
| `num_matching_points` | int | `60` | > 0 | 매칭에 쓰는 점 개수(대략) |
| `stationary_match_period` | double | `4.0` | ≥ 0 | 서 있어도 이 초(s)마다 한 번 맞춘다. `0` = 움직일 때만 |
| `match_every` | int | `1` | ≥ 1 | N 번째 scan 마다 처리 |
| `tf_smoothing` | double | `0.0` | 0 ≤ x < 1 | 0 이면 바로 적용 |
| `mode` | string | `"mapping"` | `idle`·`mapping`·`localization` | 실행 중 변경 가능 |
| `sampler.plugin` · `submap.plugin` · `matcher.plugin` · `loop.plugin` | string | 아래 플러그인 표의 기본 | 등록된 이름 | 읽기 전용: 켤 때 쓸 플러그인. 실행 중에는 `set_plugin` 서비스 |
| `sampler.edge_fraction` · `sampler.edge_radius` | double | `0.5` · `0.15` | 0~1 · 0 < x < 2 | EdgeSampler: 모서리 점 몫 · 둘레를 볼 반경 (m) |
| `submap.boundaries` | double[] | `[0.6, 1.2]` | 오름차순 | LayeredGridSubmap, 읽기 전용: `points_min_height` ~ `points_max_height` 를 층으로 자르는 높이(m). 구간 밖의 것은 버린다 |
| `refiner.plugins` | string[] | `[]` | 등록된 이름 | 읽기 전용: 켤 때 쓸 refiner, 이 차례대로. 비우면 없음 |
| `refiner.line_radius` · `refiner.line_max_step` · `refiner.line_iterations` | double · double · int | `0.15` · `0.1` · `8` | | PointToLineRefiner: 벽 칸으로 선을 그을 반경(m) · 고치는 양의 한도(m, rad. 넘으면 그대로 둔다) · 반복 수 |
| `refiner.plane_max_distance` · `refiner.plane_max_step` | double | `0.15` · `0.1` | | PointToPlaneRefiner: 짝의 최대 거리(m) · 고치는 양의 한도 |
| `matcher.translation_delta_cost_weight` · `matcher.rotation_delta_cost_weight` | double | `0.0` | ≥ 0 | CorrelativeScanMatcher: 이동 · 회전 페널티 (0 = 없음) |
| `matcher.tracking_device` · `matcher.relocalization_device` | string | `"cpu"` · `"auto"` | `auto`·`cuda`·`gpu`·`mps`·`cpu` | CorrelativeScanMatcher, 읽기 전용: 후보 점수를 어느 장치로 매길지 (OpenCL, srf-engine `compute/opencl_device.hpp`. `auto` = cuda → gpu → mps → cpu, 안 되는 장치는 다음으로, 매칭 중 오류면 cpu). 자세 · 점수는 cpu 와 같다. **tracking** = 스캔마다 하는 좁은 창 따라가기 — cpu 가 빠르다 (올리는 비용이 크다. 시간은 [잰 값](#잰-값)). **relocalization** = 지도 load · initialpose · 놓쳤을 때 넓게 다시 찾기 (2 m · π, 점 500 개쯤: cpu 수십 초 · 노트북 GPU 30 ms 쯤). 어느 장치를 쓰는지 로그에 남긴다 |
| `loop.synchronous` | bool | `false` | | 읽기 전용: loop 찾기를 뒤 스레드 대신 keyframe 을 넣은 매칭 스레드에서 바로 한다 — 같은 입력 → 같은 결과 (결정적 재생 벤치용). 찾는 동안 매칭이 늦어진다 |
| `loop.min_score` | double | `0.65` | (0, 1) | SubmapLoopCloser · ScanContextLoopCloser · MapClosuresLoopCloser (같이 씀): loop 매칭이 넘어야 하는 점수. 풀고 나서도 어긋난 loop (0.15 m 또는 5° 넘게) 는 버린다. 예전 loop 와 어긋나면 점수가 높은 쪽을 믿는다 |
| `loop.search_radius` | double | `1.0` | > 0 | SubmapLoopCloser: 옛 keyframe 에 이만큼 (m) 가까워야 loop 를 찾아본다 |
| `loop.min_travel` | double | `3.0` | > 0 | SubmapLoopCloser · ScanContext · MapClosures (같이 씀): keyframe 을 떠나 이만큼 (m) 지나야 loop 후보가 된다 |
| `loop.exclude_recent` | int | `100` | ≥ 0 | ScanContext · MapClosures: 최근 이만큼의 keyframe 은 후보가 아니다 (Scan Context 의 `NUM_EXCLUDE_RECENT` · keyframe 은 5 cm / 3° 마다) |
| `loop.max_radius` | double | `8.0` | > 0 | ScanContext · MapClosures: descriptor 가 덮는 지역 지도 반지름 (m) (Scan Context 원문 80 m 는 실외 라이다 — 실내 깊이 카메라는 6 m 쯤) |
| `loop.context_travel` | double | `3.0` | > 0 | ScanContext · MapClosures: keyframe 의 지역 지도 = 그 점 + 지나온 이만큼 (m) 의 keyframe 점 (깊이 카메라는 90° 쯤만 본다 — 둘러보며 몇 m 걸으면 360°) |
| `loop.num_candidates` | int | `10` | > 0 | ScanContextLoopCloser: ring key 가 가까운 후보 수 (논문 10) |
| `loop.num_rings` · `loop.num_sectors` | int | `20` · `60` | 1~200 · 4~720 | ScanContextLoopCloser: descriptor 크기 (논문 20 × 60 — sector 6° 가 매칭 전 yaw 해상도) |
| `loop.sc_threshold` | double | `0.2` | (0, 1) | ScanContextLoopCloser: descriptor 거리 상한 (원문 코드 0.13 은 360° 라이다 높이 — 여기 칸은 지도 칸 수). 시뮬에서 맞는 자리 (0.003 ~ 0.14) 와 다른 자리 (0.086 까지 내려감) 가 겹친다 — 후보를 줄일 뿐, 막는 것은 아래 옮기는 양 한도 |
| `loop.max_correction` · `loop.max_correction_angle` | double | `3.0` · `45°` (0.785 rad) | > 0 | ScanContext · MapClosures: 찾은 loop 하나가 지금 자세를 옮길 수 있는 최대 (고리 길이로 본 한도 0.5 m + 10 % · 10° + 1°/m 위에). 닮은 곳 (되풀이 문 · 같은 꼴로 마주 본 벽) 은 descriptor 문턱 · 매칭 점수도 넘는다 — 이것이 막는다 |
| `loop.mc_resolution` | double | `0.05` | 0.02~1 | MapClosuresLoopCloser: BEV 밀도 영상 픽셀 (m). 원문 0.5 m 는 실외 — 실내는 0.1 m 도 모서리가 모자랐다 |
| `loop.mc_density_threshold` | double | `0.05` | 0 ≤ x < 1 | MapClosuresLoopCloser: 정규화 밀도가 이보다 작은 칸은 버린다 (원문 기본) |
| `loop.mc_hamming_threshold` | int | `50` | 1~255 | MapClosuresLoopCloser: descriptor 짝의 hamming 거리 상한 (원문 기본, 256 bit) |
| `loop.mc_min_inliers` | int | `6` | ≥ 2 | MapClosuresLoopCloser: 매칭으로 확인하기 전 RANSAC inlier 하한 |
| `loop.visual_min_inliers` | int | `18` | ≥ 15 | VisualLoopCloser: loop 하나에 있어야 하는 맞은 영상 특징점 수 |
| `loop.visual_robust_kernel` | double | `0.0` | ≥ 0 | VisualLoopCloser: loop 이음에 쓰는 강건 커널 DCS 의 Φ (0 = 끔). 오도메트리 사슬이나 다른 loop 와 크게 어긋나는 loop 는 푸는 동안 무게를 잃어 지도를 못 틀고 버려진다. 10 이면 거짓 loop 하나 (1 m · 10°) 도, 서로 맞는 거짓 여섯도 안 받는다. 대신 0.4–0.6 m 넘게 밀린 뒤의 **참** loop 도 안 받는다: 다시 올 때까지 그보다 덜 밀리는 오도메트리에서만 켠다 |
| `loop.visual_confirm` | int | `0` | 0~5 | VisualLoopCloser: 바로 앞 keyframe 5 장 가운데 몇 장이 같은 곳을 같은 자세 (10 cm · 2°) 로 보아야 하나. 한 장만의 착각을 막고, 닮은 곳을 내내 본 것은 못 막는다. 한 장에만 보인 참 loop 도 잃는다 |

### 플러그인 (갈아끼우기)

srf-nav 의 planner · controller 와 같은 꼴: 자리마다 인터페이스 하나 (`include/srf_cartographer/plugins/plugin.hpp`), 이름 → 만드는 함수의 정적 registry (srf-engine 의 [`PluginRegistry`](https://github.com/dooboostore-robotics/srf-engine/blob/main/docs/plugins_KO.md)). 생성자의 마지막 인자 `CartographerPlugins` (기본 `builtin_plugins()`) 에 `add` 하면 밖에서 만든 플러그인도 쓴다. 목록 · 바꾸기는 ROS 2 controller_manager 의 `list_controllers` · `switch_controller` 처럼 서비스 (`list_plugins` · `set_plugin`).

| 자리 | 하는 일 | 든 것 (굵게 = 기본) |
|---|---|---|
| `sampler` | 매칭에 쓸 점 고르기 | **`srf_cartographer::UniformSampler`** (고르게) · `srf_cartographer::EdgeSampler` (모서리 먼저) |
| `submap` | 지도를 높이로 몇 층 쌓나 | **`srf_cartographer::ProbabilityGridSubmap`** (한 층) · `srf_cartographer::LayeredGridSubmap` (`submap.boundaries` 의 층마다 격자 하나. 점수는 합치고, 내는 `map` 은 모든 층을 합친 것) |
| `matcher` | 점을 지도에 맞추기 | **`srf_cartographer::CorrelativeScanMatcher`** |
| `refiner` | matcher 가 찾은 자세 다듬기. 목록이고 기본은 비어 있다 | `srf_cartographer::PointToLineRefiner` (점 ↔ 벽 칸에 그은 선) · `srf_cartographer::PointToPlaneRefiner` (구름의 세로 면 ↔ 지도의 세로 면) |
| `loop` | loop 찾기 · 자세 그래프 | **`srf_cartographer::SubmapLoopCloser`** (지금 추정 둘레) · `srf_cartographer::ScanContextLoopCloser` · `srf_cartographer::MapClosuresLoopCloser` (지도 전체에서 자리 알아보기 — 아래) · `srf_cartographer::VisualLoopCloser` (색 점구름의 특징점으로 지도 전체에서) · `srf_cartographer::NoLoopCloser` (끔) |

#### 자리 알아보기 loop

`SubmapLoopCloser` 는 지금 추정 둘레만 봐서 1 ~ 2 m / 20° 밀리면 그 자리를 못 찾는다. 두 자리 알아보기 loop 는 옛 keyframe **전체** 를 둘레 모양으로 찾는다.

- keyframe 마다 **지역 지도**: 그 점 + 지나온 `loop.context_travel` m 의 keyframe 점 (그래프의 상대 자세), `loop.max_radius` 안, 지도 칸 · 높이 층마다 하나 — SC-LeGO-LOAM · KISS-SLAM 의 local map 처럼 (깊이 카메라 90° 로는 360° descriptor 가 안 된다). 후보는 `loop.exclude_recent` · `loop.min_travel` 보다 오래된 keyframe 을 0.2 m 마다 하나, descriptor 는 keyframe 마다 한 번 만들어 둔다.
- **`ScanContextLoopCloser`** — Scan Context (G. Kim, A. Kim, IROS 2018 · 저자 코드 github.com/gisbi-kim/scancontext 로 식 확인). ring × sector 극좌표 칸 — 원문은 칸의 가장 높은 높이, keyframe 에는 층만 있어서 (지도 칸, 층) 수. ring key = ring 마다 찬 칸 비율, 가까운 `loop.num_candidates` 개만 모든 열 shift 의 열 cosine 거리 평균 (빈 열은 저자 코드처럼 빼고, 겹친 열이 ¼ 안 되면 안 맞음). 가장 좋은 shift 가 yaw. 원문과 다른 점: ring key · shift 를 다 잰다 (KD-tree · sector key 지름길 없음).
- **`MapClosuresLoopCloser`** — MapClosures (S. Gupta 외, ICRA 2024 · github.com/PRBonn/MapClosures, KISS-SLAM 이 쓴다). 지역 지도의 BEV 밀도 영상 (픽셀마다 수 → (C − min)/(max − min) → 문턱 → × 255), ORB 특징, hamming 문턱 안의 가장 가까운 짝, RANSAC 2D 강체 (2 쌍 · 688 번 · inlier 3 px · inlier 로 다시 맞춤). 이 repo 는 OpenCV 를 안 쓰므로 ORB 를 논문대로 줄여 만들었다: FAST-9 (Rosten & Drummond 2006) · Harris 점수 · intensity centroid 방향 · 5×5 상자 합의 steered BRIEF 256 bit (Rublee 외 2011 — 무늬는 학습한 ORB 것이 아니라 BRIEF 의 무작위 G II) + MapClosures 의 self-similarity 거르기. 후보는 다 맞춰 본다 (원문은 HBST 나무). 실내 지도는 성겨 모서리가 적어 (시뮬: 지역 지도마다 5 ~ 20 개) Scan Context 보다 약하다.
- 찾은 자리는 descriptor 가 준 자세 둘레를 상관 매칭으로 **확인**한다 (Scan Context: 같은 자리 · 그 yaw · ±0.5 m, MapClosures: RANSAC 자세 · ±0.3 m / 5°). 맞출 지도는 후보와 **시간으로** `loop.context_travel` 안의 옛 묶음 (자리로 고르면 밀린 다른 때의 묶음이 섞인다), 점은 최근 1 m, `loop.min_score` 이상. 옮기는 양은 0.5 m + 고리 길이의 10 % · 10° + 1°/m, 많아야 `loop.max_correction` · `loop.max_correction_angle` — 닮은 곳은 descriptor 문턱 · 매칭 점수를 넘는다 (시뮬: 12 m 떨어진 곳이 Scan Context 거리 0.086 · 점수 0.73) 그래서 이 한도가 막는다. 한도보다 큰 밀림은 안 닫는다. loop 이음 (옛 keyframe ↔ 지금, σ 3 cm / 1°) 은 SubmapLoopCloser 와 같은 그래프 · 문턱으로 푼다.
- 시뮬 (단위 시험: 14 × 10 m 사무실 고리 한 바퀴 반 · 손에 든 카메라 ±75° 둘러보기 · 처음 자리에 왔을 때 밀림 2.35 m / 21.6°): SubmapLoopCloser 는 못 닫고, Scan Context 31 번 · MapClosures 19 번 닫아 모든 이음이 참 상대 자세와 10 cm / 2° 안 (처음 것: keyframe 21 ↔ 380 0.7 cm / 0.5°, 15 ↔ 375 3.4 cm / 0.3°). 문 간격이 거의 같은 30 m 복도에서는 아무것도 안 닫는다 — 주로 옮기는 양 한도 덕. Scan Context 는 같은 자리를 가정한다: 0.67 m 옮기면 거리 0.6 — 그래서 후보를 0.2 m 마다. 찾기 시간은 대부분 cpu 매칭 확인 (±0.5 m 150 ms 쯤, ±1 m 1 초쯤) — loop 는 아직 GPU 매처 (`matcher.relocalization_device`) 를 안 쓴다. descriptor 찾기는 GPU 로 옮길 만하지 않다 (ring key 10 000 개 0.2 ms).

### Service

| 이름 | 요청 → 응답 | 하는 일 |
|------|-------------|---------|
| `<node>/write_state` | `String` (파일 경로) → `Bool` | 쌓은 3D 점이 있으면 같은 폴더의 `surface.ply` 로 `map_surface_save_resolution` 밀도 그대로 쓴다. `map_mesh_memory_mb` 가 `0` 이 아니면 `keyframe_clouds.bin` 도 쓰고 뒤에서 면을 만들기 시작한다(답은 면을 기다리지 않는다. 만드는 중에 또 저장하면 새것으로 갈아탄다). 그리고 영상 랜드마크 (`visual_topic` 이 쌓은 기준 장과 그 map 자세) 를 그 파일로 쓴다. 어느 쓰기든 실패하면 `false`. map_catalog 가 지도를 저장할 때 `<지도 폴더>/slam_state.bin` 으로 부른다 (map_saver 가 먼저 쓴 `surface.ply` 를 덮는다) |
| `<node>/load_state` | `String` (파일 경로) → `Bool` | 그 파일을 읽어 지도에 고정된 랜드마크로 둔다 — localization 중 그 곁을 지나면 (1 초에 한 번, 가까운 세 장) map 자세를 그 장에 맞춘다. 지도를 불러온 직후 벽이 안 보여도 자리가 잡힌다. 파일이 없으면 랜드마크 없이 간다 |
| `<node>/list_plugins` | `String` (무시) → `String` (JSON) | 자리마다 지금 플러그인과 고를 수 있는 것: `{"sampler": {"current": "…", "available": [{"name": "…", "description": "…"}]}, "submap": {…}, "matcher": {…}, "loop": {…}, "refiner": {"current": ["…"], …}}` |
| `<node>/set_plugin` | `String` (`자리=이름`) → `String` (JSON) | 실행 중에 플러그인을 바꾼다. 지도 · keyframe 은 그대로다. `submap=…` 만 다르다: 쌓던 **지도를 버리고** 같은 모드로 새로 시작한다. `refiner=a,b` 는 목록을 정하고 `refiner=` 는 비운다: `{"ok": true}` 또는 `{"ok": false, "error": "…"}` |

## 잰 값

RTX 5060 이 든 노트북에서 쟀다. **로봇(Raspberry Pi)에서는 아직 안 쟀다.**

손에 든 깊이 카메라 하나로 하는 SLAM 전체(D435, lidar 없음, `VisualLoopCloser`, odometry 는 [srf-localization](https://github.com/dooboostore-robotics/srf-localization/blob/main/README_KO.md) 의 `icp_odometry`), 4.4 × 3.8 m 미로, 2026-12-24. 시뮬 줄은 잡음을 바꿔 8 번 돌린 것의 가운데 값(가장 나쁜 것). 성공 = 참값에서 30 cm · 5° 를 한 번도 안 넘음.

| 걸은 길 | 센서 | 성공 | 가장 큰 위치 오차 | 가장 큰 방향 오차 | 벽이 퍼진 폭 |
|---|---|---|---|---|---|
| 미로 안쪽, 시뮬 | 카메라 | 8 / 8 | 6.1 (8.5) cm | 1.4 (2.2)° | 2.1 cm |
| 미로 안쪽, 시뮬 | 카메라 + 폰 자이로 | 8 / 8 | 5.9 (8.5) cm | 1.0 (2.1)° | 2.3 cm |
| 바깥에서 안으로, 시뮬 | 카메라 | **0 / 8** | 674 (867) cm | 25.5 (39.4)° | 6.3 cm |
| 바깥에서 안으로, 시뮬 | 카메라 + 폰 자이로 | 7 / 8 | 17.6 (33.1) cm | 1.7 (4.1)° | 1.9 cm |
| 미로 안쪽, **진짜** (녹화 하나) | 카메라 | 참값 없음 | – | – | 5.8 cm |
| 미로 안쪽, **진짜** (녹화 하나) | 카메라 + 폰 자이로 | 참값 없음 | – | – | 4.3 cm |

자이로 줄은 아이폰에 맞춘 설정 (`gyro_bias_sigma` 0.0001) 이다. 영점을 배우게 두면 (0.02, 기본) 두 길 다 8 / 8, 4.2 (5.8) · 14.9 (17.9) cm 였다. 자이로가 없으면 빨리 도는 동안 벽 하나가 화면을 채울 때 자리를 놓친다. 시뮬은 진짜보다 쉽다: 마지막 칸을 견줘 본다.

시간은 2026-12-23 에 다른 일이 도는 동안 `srf_cartographer_tests` 로 한 번씩 잰 것이다:

| 무엇 | CPU | GPU |
|---|---|---|
| 평소 매칭, 점 60 개, ±0.1 m · ±0.1 rad | 2.8 ms | 8.0 ms |
| 평소 매칭, 두 층, 점 688 개 | 24 ms | 19 ms |
| 넓게 찾기, 점 516 개, ±2 m · ±π | 35 s | 31 ms |
| 가장 긴 loop 찾기: Scan Context · MapClosures | 272 ms · 162 ms | 안 씀 |
| 내는 점의 구멍 채우기: 4만 8천 · 28만 7천 점 | 26 ms · 132 ms | 안 씀 |

### 카메라만 쓸 때 (시뮬에서 잰 값)

- 매칭 점이 평평한 벽 한 면뿐이면 그 벽을 따라가는 쪽 보정은 버린다 (`observable_correction`): 좁은 시야에서는 그쪽 자리가 점으로 정해지지 않아, 그대로 받으면 매칭마다 밀린 것이 쌓인다. SLAM 한 바퀴 끝 오차 7 ~ 14 cm → 약 2 cm.
- 카메라가 바닥만 보면 지도 (벽) 에 맞출 점이 없다. 5 초쯤 이어지면 경고를 낸다. 카메라를 정면으로 들면 벽이 안 보이는 장이 수백 장 → 서너 장으로 준다.
- 구름이 찍은 벽 칸은 그 칸의 바닥이 보일 때만 지워진다 (치운 물건). 같은 구름에서 그 칸이나 옆 칸에 벽 점도 보였으면 안 지운다: 얇고 낮은 벽 밑의 바닥은 벽과 같은 칸에 들어온다. 실물 (높이 38 cm · 두께 3 mm 벽) 에서 없어지던 벽 칸의 78–86 % 가 이것이었다. 벽에 한 칸 안으로 붙어 있던 물건은 치워도 남을 수 있다.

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
        {"matcher.translation_delta_cost_weight", 10.0},
        {"matcher.rotation_delta_cost_weight", 10.0},
    }));
```

[map_catalog](https://github.com/dooboostore-robotics/srf-map/blob/main/docs/map_catalog_KO.md) 가 모드를 대신 바꿔 준다(`map_catalog/set_slam_mode` → 어느 모드든, `map_catalog/load_map` → `localization`). 직접 바꾸려면 `cartographer_node/set_parameters` 로 `mode` 를 바꾼다.

상태: `mode()`, `slam_status()`, `scans()`(채택된 scan 수), `rejected()`, `localized()`, `map_cells()`, `map_to_odom()`, `scan_lag()`(마지막 `scan` 이 제 시각보다 늦게 온 만큼과 그 뒤로 안 온 시간 가운데 큰 것, s), `loop_stats()`(본 구름, 그 시각의 odom 이 없어 버린 구름, keyframe, 영상 특징이 있는 keyframe, 한 · 기다리는 · 버린 loop 찾기, 찾았지만 크게 어긋나 버린 loop (`loop_rejected`, 1 m 에 한 번까지 경고로도 적는다) — 1 초마다 `diagnostics` 에도 `<노드>: loop` 로), `loop_closures()`(이번 지도에서 닫은 loop 수).

## ROS 2 와 다른 점

- loop closure 는 cartographer 보다 작다. keyframe 과 submap(`submap_length`)이 2D pose graph 를 이루고, 배경 스레드에서 작은 Gauss-Newton 최적화기(`src/pose_graph.cpp`)로 푼다. 찾기가 밀리면 건너뛰지 않고 오래된 것부터 차례로 따라잡고(300 개까지), 영상 특징으로 찾는 것은 keyframe 마다, 나머지는 1 초마다 찾는다. SubmapLoopCloser 는 지금 추정 자세 둘레(±0.6 m, ±20°)에서만 찾으므로 쌓인 오차가 그보다 큰 loop 는 찾지 못한다. loop 를 닫은 뒤에는 1 m 를 더 가야 다시 찾는다. ScanContextLoopCloser · MapClosuresLoopCloser 는 자리 알아보기로 지도 전체에서 찾는다. 넓은 곳에서 오래 달리면 loop 가 닫히지 않는 동안 지도가 휠 수 있다.
- cartographer_ros 에 없는 것: scan 과 함께(또는 단독으로) 매칭하는 깊이 카메라 점 구름, landmark 를 쓰는 카메라 시각 주행거리계, 3D 지도, `wall_yaw_lock`.
- 설정은 Lua 파일이 아니라 node parameter 다. 일부 parameter 이름(`matcher.translation_delta_cost_weight` 의 끝 이름, `linear_search_window`, `angular_search_window`, `min_score`, `motion_filter_max_*`)은 cartographer 와 뜻이 같다.
- localization 모드는 node 하나 안에서 `mode` parameter 로 바꾼다(cartographer 는 pure localization 설정과 별도 launch 를 쓴다).
- **`initialpose` 의 covariance 가 탐색 창을 정한다**(cartographer_ros 에는 없는 동작).

## 주의 사항과 한계

- `mode` 를 `mapping` 으로 바꾸면 현재 지도를 버리고 **시작점(현재 odom origin) 기준의 새 지도**를 시작한다.
- `localization` 으로 바꾸면 현재 `map → odom` 을 그대로 두고 (막 켰으면 0 = "지도 origin = 현재 odom origin") 넓게 탐색한다. 로봇이 다른 곳에 있으면 `initialpose` 를 준다([map_catalog](https://github.com/dooboostore-robotics/srf-map/blob/main/docs/map_catalog_KO.md) 는 저장된 pose 를 자동으로 알려 준다).
- scan, 몸체, odom 사이의 TF 가 없으면 아무것도 하지 않는다.
- `tf_smoothing` 은 값이 **작을수록** 더 천천히 따라간다(0.1 = 매번 10%). 하지만 0 은 "smoothing 없음(바로 적용)" 이라서 0 근처에서 동작이 불연속이다.
- origin 이 회전된 지도는 맞지 않는다.
- 매칭이나 loop 가 왜 버려지는지 보려면 앱을 `SRF_CARTOGRAPHER_MATCH_DEBUG=1` · `SRF_CARTOGRAPHER_LOOP_DEBUG=1` 로 켠다(`_VISUAL_DEBUG` · `_WALL_DEBUG` · `_EXCLUDE_DEBUG` 도 있다): 매칭 · loop · 장 · 구름마다 한 줄씩 적는다.
- 저장한 지도의 면은 켜 둔 재구성 노드의 면보다 덜 덮는다: 실물 녹화 하나(2026-12-23)에서 재구성 노드의 표면 가운데 16 % (책상 윗면 일부 포함) 는 저장한 파일에 6 cm 안의 면이 없었다. 있는 면끼리는 맞는다(중앙 0.6 cm, 99 % 가 5 cm 안). 까닭은 아직 모른다.

## 관련 문서

- [Architecture](docs/architecture_KO.md) — 짜임 · 스레드 · 흐름 · 상태
- [map_merge](docs/map_merge_KO.md) — 저장된 지도 여럿으로 새 지도 하나 (액션 `map_merge`)
- [map_catalog](https://github.com/dooboostore-robotics/srf-map/blob/main/docs/map_catalog_KO.md) — 지도 이름 관리, 모드 전환, pose 저장/복원
- [map_server](https://github.com/dooboostore-robotics/srf-map/blob/main/docs/map_server_KO.md) · [map_saver](https://github.com/dooboostore-robotics/srf-map/blob/main/docs/map_saver_KO.md)
- [ekf](https://github.com/dooboostore-robotics/srf-localization/blob/main/docs/ekf_KO.md) · [diff_drive_odometry](https://github.com/dooboostore-robotics/srf-localization/blob/main/docs/diff_drive_odometry_KO.md) — `odom → base_footprint`
- [frontier_explorer](https://github.com/dooboostore-robotics/srf-nav/blob/main/docs/frontier_explorer_KO.md) — mapping 중 자동 탐사

## 소스 위치

- [`include/srf_cartographer/nodes/cartographer_node.hpp`](include/srf_cartographer/nodes/cartographer_node.hpp)
- [`src/nodes/cartographer_node.cpp`](src/nodes/cartographer_node.cpp)
- [`include/srf_cartographer/scan_matcher.hpp`](include/srf_cartographer/scan_matcher.hpp)
- [`include/srf_cartographer/probability_grid.hpp`](include/srf_cartographer/probability_grid.hpp)
- [`include/srf_cartographer/pose_graph.hpp`](include/srf_cartographer/pose_graph.hpp) · [`src/pose_graph.cpp`](src/pose_graph.cpp) (loop closure)
- [`include/srf_cartographer/plugins/loop_closers.hpp`](include/srf_cartographer/plugins/loop_closers.hpp) · [`src/plugins/loop_closers.cpp`](src/plugins/loop_closers.cpp) · [`include/srf_cartographer/place_recognition.hpp`](include/srf_cartographer/place_recognition.hpp) · [`src/place_recognition.cpp`](src/place_recognition.cpp) (Scan Context, MapClosures)
- [`include/srf_cartographer/visual_odometry.hpp`](include/srf_cartographer/visual_odometry.hpp) · [`src/visual_odometry.cpp`](src/visual_odometry.cpp)
- [`include/srf_cartographer/hole_filling.hpp`](include/srf_cartographer/hole_filling.hpp) · [`src/hole_filling.cpp`](src/hole_filling.cpp) (내는 지도 · 점의 구멍 채우기) · [`include/srf_cartographer/map_mesh.hpp`](include/srf_cartographer/map_mesh.hpp) · [`src/map_mesh.cpp`](src/map_mesh.cpp) (저장할 때 만드는 면)
- [`include/srf_cartographer/plugins/plugin.hpp`](include/srf_cartographer/plugins/plugin.hpp) (인터페이스) · [`samplers.hpp`](include/srf_cartographer/plugins/samplers.hpp) · [`submaps.hpp`](include/srf_cartographer/plugins/submaps.hpp) · [`matchers.hpp`](include/srf_cartographer/plugins/matchers.hpp) · [`refiners.hpp`](include/srf_cartographer/plugins/refiners.hpp)
- 테스트: [`tests/test_cartographer.cpp`](tests/test_cartographer.cpp)
