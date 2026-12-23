#pragma once

#include <array>
#include <cstdint>
#include <map>
#include <mutex>

#include "srf_cartographer/place_recognition.hpp"
#include "srf_cartographer/plugins/plugin.hpp"

namespace srf_cartographer {

// srf_cartographer::SubmapLoopCloser — cartographer 의 global SLAM 을 줄인 것. 기본
//   예전 묶음 곁에 돌아오면 (<slot>.min_travel 넘게 돌아온 뒤 <slot>.search_radius 안) 그 둘레 묶음으로 만든 작은 지도에 최근 점을 넓게 맞추고,
//   맞으면 (<slot>.min_score) 자세 그래프 (keyframe · 묶음) 를 푼다
class SubmapLoopCloser final : public LoopCloser {
 public:
  void configure(srf_engine::Node& node, const std::string& slot) override;
  [[nodiscard]] std::optional<LoopClosure> find(const LoopInput& input) const override;
  [[nodiscard]] std::string description() const override { return "묶음 loop — 옛 묶음 곁에 돌아오면 맞추고 자세 그래프를 푼다"; }

 private:
  srf_engine::Parameter<double> min_score_;
  srf_engine::Parameter<double> search_radius_;
  srf_engine::Parameter<double> min_travel_;
};

// 자리 알아보기 loop (ScanContext · MapClosures) 의 공통: 지금 자세 둘레만 보는 SubmapLoopCloser 와 달리 옛 keyframe 전체에서 모양이 닮은 곳을 찾는다 —
//   밀림이 커도 (1 ~ 2 m · 20°) 와 본 곳을 안다. keyframe 마다 지역 지도 (그 keyframe 과 앞 <slot>.context_travel m 의 점, <slot>.max_radius 안) 로 descriptor 를 만들고,
//   후보는 <slot>.exclude_recent 개 넘게 지났고 <slot>.min_travel m 넘게 떠난 keyframe (0.2 m 마다 하나). 찾은 자리는 상관 매칭으로 확인 (<slot>.min_score) 하고,
//   옮기는 양이 고리 길이로 본 밀림 한도 (많아야 <slot>.max_correction m · <slot>.max_correction_angle rad) 안이면 자세 그래프를 푼다
class PlaceLoopCloser : public LoopCloser {
 public:
  void configure(srf_engine::Node& node, const std::string& slot) override;

 protected:
  [[nodiscard]] bool may_try(const LoopInput& input, const std::vector<double>& travel) const;
  [[nodiscard]] std::vector<PlacePoint> local_map(const LoopInput& input, const std::vector<double>& travel, std::size_t i) const;
  [[nodiscard]] std::vector<std::size_t> candidates(const std::vector<double>& travel) const;
  // 후보 keyframe c 좌표에서 본 지금 keyframe 의 예상 (guess) 둘레를 맞춰 보고, 맞으면 loop 이음 (c ↔ 지금) 을 넣어 푼다
  [[nodiscard]] std::optional<LoopClosure> verify_and_close(const LoopInput& input, const std::vector<double>& travel, std::size_t c, const Pose2& guess,
                                                            double linear_window, double angular_window) const;

  srf_engine::Parameter<double> min_score_, min_travel_, max_radius_, context_travel_, max_correction_, max_correction_angle_;
  srf_engine::Parameter<std::int64_t> exclude_recent_, num_candidates_;
};

// srf_cartographer::ScanContextLoopCloser — Scan Context (Kim & Kim, IROS 2018): 지역 지도의 극좌표 descriptor (<slot>.num_rings × <slot>.num_sectors).
//   ring key 가 가까운 <slot>.num_candidates 개 중 열 (sector) 을 돌려 맞춘 거리가 가장 작은 것 (< <slot>.sc_threshold) — 돌린 칸 수가 yaw
class ScanContextLoopCloser final : public PlaceLoopCloser {
 public:
  void configure(srf_engine::Node& node, const std::string& slot) override;
  [[nodiscard]] std::optional<LoopClosure> find(const LoopInput& input) const override;
  [[nodiscard]] std::string description() const override { return "Scan Context — 지역 지도의 극좌표 모양으로 지도 전체에서 와 본 곳을 찾는다 (밀림이 커도)"; }

 private:
  srf_engine::Parameter<std::int64_t> num_rings_, num_sectors_;
  srf_engine::Parameter<double> sc_threshold_;
  mutable std::mutex cache_mutex_;
  mutable const Keyframe* cache_first_ = nullptr;  // 지도를 새로 시작하면 바뀐다
  mutable std::array<double, 5> cache_settings_{};
  mutable std::map<std::size_t, ScanContext> cache_;
};

// srf_cartographer::MapClosuresLoopCloser — MapClosures (Gupta et al., ICRA 2024 · KISS-SLAM): 지역 지도의 BEV 밀도 영상 (<slot>.mc_resolution m/픽셀,
//   <slot>.mc_density_threshold) 의 ORB 특징을 옛 것마다 맞추고 (hamming <slot>.mc_hamming_threshold) RANSAC 2D 강체의 inlier 가 가장 많은 것 (≥ <slot>.mc_min_inliers)
class MapClosuresLoopCloser final : public PlaceLoopCloser {
 public:
  void configure(srf_engine::Node& node, const std::string& slot) override;
  [[nodiscard]] std::optional<LoopClosure> find(const LoopInput& input) const override;
  [[nodiscard]] std::string description() const override { return "MapClosures — 지역 지도의 위에서 본 밀도 영상 특징 (ORB) 으로 지도 전체에서 와 본 곳을 찾는다"; }

 private:
  srf_engine::Parameter<double> resolution_, density_threshold_;
  srf_engine::Parameter<std::int64_t> hamming_threshold_, min_inliers_;
  mutable std::mutex cache_mutex_;
  mutable const Keyframe* cache_first_ = nullptr;
  mutable std::array<double, 5> cache_settings_{};
  mutable std::map<std::size_t, PlaceFeatures> cache_;
};

// srf_cartographer::VisualLoopCloser — RTAB-Map · ORB-SLAM 처럼 영상 특징점으로 와 본 곳을 알아본다 (색 점구름). 지도 모양이 비슷한 책상 줄 · 맨벽 방에서도 구별한다.
//   지금 keyframe 의 특징점을 <slot>.min_travel m 넘게 떠난 옛 keyframe 과 맞춰 (visual_motion: 무늬 짝 → RANSAC → 시선 오차로 다듬기) 맞는 짝이 가장 많은 것이
//   <slot>.visual_min_inliers 이상이면 loop 이음을 넣고 자세 그래프를 푼다. 지도 모양으로는 찾지 않는다: 똑같은 책상 줄에서 옆 줄과 착각해 1 m · 14° 를 두 번 꺾었다 (2026-12-22 실물)
class VisualLoopCloser final : public LoopCloser {
 public:
  void configure(srf_engine::Node& node, const std::string& slot) override;
  [[nodiscard]] std::optional<LoopClosure> find(const LoopInput& input) const override;
  [[nodiscard]] std::string description() const override { return "영상 loop — 색 점구름의 특징점으로 와 본 곳을 알아본다"; }
  [[nodiscard]] bool needs_visual() const override { return true; }

 private:
  srf_engine::Parameter<double> min_travel_, robust_kernel_;
  srf_engine::Parameter<std::int64_t> min_inliers_, confirm_;
  mutable double warned_ = -1.0;  // 버렸다고 마지막으로 적은 곳 (걸은 거리, m)
};

// srf_cartographer::NoLoopCloser — loop 를 안 닫는다
class NoLoopCloser final : public LoopCloser {
 public:
  [[nodiscard]] std::optional<LoopClosure> find(const LoopInput&) const override { return std::nullopt; }
  [[nodiscard]] std::string description() const override { return "끔 — loop 를 안 닫는다 (밀림이 그대로 남는다)"; }
};

}  // namespace srf_cartographer
