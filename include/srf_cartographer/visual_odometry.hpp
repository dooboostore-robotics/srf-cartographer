#pragma once
// 시각 주행거리계 (visual odometry): 색 점 구름 두 장에서 같은 곳 (특징점) 을 찾아 그 사이 로봇이 움직인 만큼을 구한다.
// 바퀴 · 자이로와 따로 영상에서 직접 나오므로, 도는 동안 오도메트리가 틀려도 방향이 안 밀린다 (cuVSLAM 의 앞단과 같은 일).
//   1) visual_frame: 구름을 그 센서의 영상으로 다시 펴고 (점마다 x/z · y/z), 모서리 (FAST) 를 뽑아 둘레 무늬 (BRIEF 256 비트) 를 적는다
//   2) visual_motion: 무늬가 닮은 짝 → 두 짝으로 평면 움직임을 세워 보고 가장 많이 맞는 것 (RANSAC) → 시선 방향 (ray) 오차로 다듬는다
// 움직임은 평면 (x, y, yaw) 뿐이다 — 바닥을 구르는 로봇. 노드 없이 순수 함수라 나중에 따로 떼어 내기 쉽다.
// 이 단계는 두 장 사이의 움직임만 구한다 — 지나온 곳을 다시 알아보는 일 (루프 클로저) 은 cartographer 의 자세 그래프 (pose_graph) 가 한다.
// shortcut: 영상 랜드마크 지도 저장은 없다, 긴 주행에서 밀리면 키프레임을 모아 붙인다
#include <array>
#include <cstdint>
#include <optional>
#include <string>
#include <vector>

#include "srf_cartographer/scan_matcher.hpp"
#include "srf_engine/msgs.hpp"

namespace srf_cartographer {

struct VisualFrame {
  struct Feature {
    std::array<double, 3> at;           // 그 점의 자리 (base 좌표, m)
    std::array<double, 3> ray;          // 카메라에서 그 점을 보는 방향 (base 좌표, 길이 1) — 깊이 노이즈와 상관없이 정확하다
    std::array<std::uint64_t, 4> code;  // 둘레 무늬
  };
  std::vector<Feature> features;
  std::array<double, 3> eye{};  // 카메라 자리 (base 좌표)
};

// 색 점 구름 (x y z rgb, 센서의 광학 좌표: z 가 앞) → 특징점. base_from_cloud: 그 순간 base 에서 본 센서 (팔 끝 카메라면 팔 자세가 들어 있다)
//   exclude: 참을 주는 점 (클라우드 좌표) 에서는 특징점을 안 뽑는다 (자기 몸 — 카메라와 같이 움직여 "안 움직였다" 쪽으로 끈다)
VisualFrame visual_frame(const srf_engine::msgs::PointCloud2& cloud, const srf_engine::msgs::Transform& base_from_cloud, const PointFilter& exclude = {});

struct VisualMotion {
  Pose2 motion;  // from 의 base 에서 본 to 의 base
  int inliers;   // 그 움직임에 맞는 짝 수
};
// 짝이 kVisualMinInliers 보다 적으면 (무늬 없는 벽 · 너무 많이 돌았다) nullopt
std::optional<VisualMotion> visual_motion(const VisualFrame& from, const VisualFrame& to);
inline constexpr int kVisualMinInliers = 15;

// 랜드마크: 지나온 곳에서 남긴 기준 장. 그곳에 다시 오면 이 장에 맞춰 그동안 쌓인 오차를 되돌린다.
struct VisualLandmark {
  VisualFrame frame;
  Pose2 pose{0.0, 0.0, 0.0};    // 찍은 base 자세 (영상으로 고친 odom 좌표 — 이번 실행 안에서만 뜻이 있다)
  Pose2 in_map{0.0, 0.0, 0.0};  // 찍은 base 자세 (map 좌표) — 지도와 함께 저장하는 값
};
// 지도 폴더에 같이 두는 파일 (frame · in_map 만 적는다). shortcut: 메모리 그대로 적는다 (리틀 엔디언 64 비트끼리만 읽힌다), 다른 CPU 와 주고받게 되면 필드별로 적는다.
bool write_landmarks(const std::string& path, const std::vector<VisualLandmark>& landmarks);
std::vector<VisualLandmark> read_landmarks(const std::string& path);  // 없거나 깨진 파일이면 빈 것

}  // namespace srf_cartographer
