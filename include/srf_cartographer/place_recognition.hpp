#pragma once

#include <array>
#include <cstddef>
#include <cstdint>
#include <optional>
#include <utility>
#include <vector>

#include "srf_cartographer/scan_matcher.hpp"

namespace srf_cartographer {

// 자리 알아보기 (place recognition): 쌓인 밀림과 상관없이 "와 본 곳" 을 지역 지도의 모양으로 찾는다 — loop 플러그인 ScanContextLoopCloser · MapClosuresLoopCloser 가 쓴다.
//   지역 지도 = keyframe 하나와 그 앞 몇 m (깊이 카메라는 시야가 좁다 — 지나온 길의 점을 모아 360° 를 덮는다, SC-LeGO-LOAM · KISS-SLAM 의 local map 처럼)

// 지역 지도의 점: keyframe 좌표 (m) 와 높이 층. 지도 칸 (cell) 마다 층마다 하나 (오래 머문 곳이 더 세지지 않게)
struct PlacePoint {
  double x = 0.0, y = 0.0;
  std::uint8_t layer = 0;
};

// Scan Context (Kim & Kim, IROS 2018 — 공개 코드 gisbi-kim/scancontext): 둘레를 ring (거리) × sector (방향) 칸으로 나눈 값.
//   칸 값: 원문은 칸 안 점의 가장 높은 높이 — keyframe 에는 높이 대신 층만 있어서 칸에 든 (지도 칸, 층) 수 (높은 것일수록 층이 많다)
struct ScanContext {
  int rings = 0, sectors = 0;
  std::vector<float> bins;      // ring 마다 sectors 개 (ring 0 = 가운데, sector 0 = +x 에서 반시계)
  std::vector<float> ring_key;  // ring 마다 찬 칸 비율 (논문의 ring key — 돌려도 같아서 후보를 빨리 고른다)
};
[[nodiscard]] ScanContext make_scan_context(const std::vector<PlacePoint>& points, int rings, int sectors, double max_radius);
// 두 descriptor 의 거리 (0 ~ 1): query 를 sector 단위로 돌려 가며 열 (sector) 마다 cosine 거리의 평균 중 가장 작은 것 (원문 그대로 모든 shift — sector key 지름길은 안 쓴다).
//   {거리, candidate 좌표에서 본 query 의 yaw (rad)}. 둘 다 찬 열이 sectors / 4 보다 적으면 거리 1 (안 겹친다)
[[nodiscard]] std::pair<double, double> scan_context_distance(const ScanContext& query, const ScanContext& candidate);
[[nodiscard]] double ring_key_distance(const ScanContext& a, const ScanContext& b);

// MapClosures (Gupta et al., ICRA 2024 — 공개 코드 PRBonn/MapClosures): 지역 지도의 BEV 밀도 영상 → ORB 특징 → 맞춘 쌍으로 RANSAC 2D 강체.
//   OpenCV 를 안 쓰고 같은 것을 줄여 만들었다: FAST-9 (Rosten & Drummond 2006) + Harris 점수 + intensity centroid 방향 + steered BRIEF 256 bit (ORB, Rublee 2011 · 무늬는 BRIEF G II 무작위)
struct PlaceFeatures {
  std::vector<std::array<double, 2>> at;                  // 특징 자리 (keyframe 좌표, m)
  std::vector<std::array<std::uint64_t, 4>> descriptors;  // 256 bit
};
// density_threshold: 정규화한 밀도 (0 ~ 1) 가 이보다 작은 칸은 버린다 (원문 0.05)
[[nodiscard]] PlaceFeatures make_place_features(const std::vector<PlacePoint>& points, double max_radius, double resolution, double density_threshold);
struct PlaceMatch {
  Pose2 candidate_from_query{0.0, 0.0, 0.0};  // candidate keyframe 좌표에서 본 query keyframe 자세
  std::size_t inliers = 0;
};
// 특징을 hamming 거리 hamming_threshold 안의 가장 가까운 것끼리 짝짓고 RANSAC (2 쌍 · 688 번 · inlier 거리 inlier_distance m) 으로 강체를 고른다. 짝이 2 개 안 되면 nullopt
[[nodiscard]] std::optional<PlaceMatch> match_place_features(const PlaceFeatures& query, const PlaceFeatures& candidate, int hamming_threshold, double inlier_distance);

}  // namespace srf_cartographer
