#pragma once

#include <array>
#include <cstddef>
#include <vector>

#include "srf_cartographer/scan_matcher.hpp"

namespace srf_cartographer {

// 2D 자세 그래프 (cartographer 의 sparse pose graph 를 줄인 것): 마디 = keyframe 자세 (map), 이음 = 두 마디 사이의 잰 상대 자세.
//   measured: from 에서 본 to (inverse(from) ∘ to). sigma: x · y (m) · yaw (rad) 표준편차
struct PoseGraphEdge {
  std::size_t from = 0;
  std::size_t to = 0;
  Pose2 measured{0.0, 0.0, 0.0};
  std::array<double, 3> sigma{0.05, 0.05, 0.05};
  double score = 0.0;  // loop 이음: 맞춘 점수 — 서로 어긋나는 loop 중 어느 것을 믿을지 (푸는 데는 안 쓴다)
  double kernel = 0.0;  // 0 보다 크면 강건 커널 DCS (Agarwal 2013) 의 Φ: 다른 이음과 크게 어긋나면 무게를 min(1, 2Φ / (Φ + χ²))² 로 줄인다
};

// 이음의 오차 (to 의 자리에서 잰 것과 지금 자세의 차: x y yaw)
[[nodiscard]] Pose2 edge_error(const std::vector<Pose2>& poses, const PoseGraphEdge& edge);

// Gauss-Newton (선형 풀이는 켤레 기울기 — 행렬을 만들지 않는다). 첫 마디는 고정. 자세를 바로 고친다
void optimize_pose_graph(std::vector<Pose2>& poses, const std::vector<PoseGraphEdge>& edges, int iterations = 10);

}  // namespace srf_cartographer
