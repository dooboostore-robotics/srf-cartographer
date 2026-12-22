#pragma once

#include <cstddef>
#include <memory>
#include <cstdint>
#include <optional>
#include <vector>
#include <utility>

#include "srf_cartographer/probability_grid.hpp"
#include "srf_cartographer/scan_matcher.hpp"
#include "srf_cartographer/visual_odometry.hpp"

namespace srf_cartographer {

// 지도에 넣은 한 장: 넣을 때의 센서 좌표 점 (update 의 스캔 · 구름 · 바닥) 과 그 자세의 이음 — loop 를 닫으면 이것으로 지도를 다시 그린다
struct Keyframe {
  double stamp = 0.0;  // 넣은 장의 시각 (map_path 의 시각)
  Pose2 base{0.0, 0.0, 0.0};  // 이 자세 (센서) 에서 본 tracking_frame — map_path 는 base 자세를 낸다. 라이다의 keyframe 은 라이다 자세다
  ScanPoints scan, cloud, floor;
  std::vector<std::uint8_t> cloud_front;  // cloud 점마다 그 방향에서 가장 가까운 점이면 1 (points_angle_increment, 끄면 빈 목록) — 내는 지도는 이것만 그린다
  std::vector<std::uint8_t> cloud_layer;  // cloud 점마다 높이 층 (submap 플러그인 — 한 층이면 다 0)
  std::vector<std::optional<std::pair<double, double>>> origins;  // 구름을 본 센서 자리 (같은 좌표) — 센서마다 (카메라 여럿을 합친 구름 vp_*), 높이 구간 밖 센서는 nullopt
  std::vector<std::size_t> origin_layers;                         // 센서마다 든 층
  std::vector<std::uint8_t> cloud_origin, floor_origin;           // cloud · floor 점마다 origins 번호
  std::shared_ptr<const VisualFrame> visual;  // 그 장의 영상 특징점 (base 좌표) — loop 플러그인이 needs_visual() 일 때만
  Pose2 from_previous{0.0, 0.0, 0.0};  // 앞 keyframe 에서 본 이 자세 (넣을 때 잰 것 — 그래프의 이음)
  bool chained = false;
  std::size_t submap = 0;            // 넣은 묶음
  Pose2 local{0.0, 0.0, 0.0};        // 그 묶음 좌표에서 본 자세 (넣을 때 정해져 안 바뀐다 — 묶음 안 모양은 고정)
};

// 묶음 (cartographer 의 submap): 시간 순으로 keyframe 을 모아 자기 좌표계의 격자에 그린다. 묶음마다 map 자세가 하나 —
//   전체 지도는 묶음들을 그 자세로 겹친 것. loop 를 닫으면 묶음 자세들을 풀고 다시 겹치기만 한다
struct Submap {
  Pose2 pose{0.0, 0.0, 0.0};
  std::shared_ptr<ProbabilityGrid> grid;
  std::size_t first = 0, count = 0;  // keyframe 범위
  std::shared_ptr<ProbabilityGrid> outline;  // 가장 가까운 점만 그린 것 (points_angle_increment 를 켰을 때만)
  std::vector<std::shared_ptr<ProbabilityGrid>> layers;  // 높이 층이 둘 이상이면 층마다 (자기 좌표계)
};

}  // namespace srf_cartographer
