#pragma once

#include "srf_cartographer/plugins/plugin.hpp"

namespace srf_cartographer {

// srf_cartographer::UniformSampler — 고르게 (차례로 몇 개마다 하나). 기본
class UniformSampler final : public PointSampler {
 public:
  void sample(const ScanPoints& from, std::size_t wanted, ScanPoints& out) const override;
  [[nodiscard]] std::string description() const override { return "고르게 — 점 몇 개마다 하나"; }
};

// srf_cartographer::EdgeSampler — 꺾인 곳 · 벽 끝 (모서리) 점을 먼저 fraction 몫만큼, 나머지는 고르게.
//   파라미터 <slot>.edge_fraction (0.5) · <slot>.edge_radius (0.15 m: 둘레를 볼 반경)
class EdgeSampler final : public PointSampler {
 public:
  void configure(srf_engine::Node& node, const std::string& slot) override;
  void sample(const ScanPoints& from, std::size_t wanted, ScanPoints& out) const override;
  [[nodiscard]] std::string description() const override { return "모서리 먼저 — 꺾인 곳 · 벽 끝 점을 edge_fraction 만큼, 나머지는 고르게"; }

 private:
  srf_engine::Parameter<double> fraction_;
  srf_engine::Parameter<double> radius_;
};

// EdgeSampler 의 몸: 점마다 radius 안 이웃의 퍼짐 (작은/큰 고유값) 과 쏠림 (평균이 한쪽) 으로 모서리 정도를 매긴다. 이웃이 min_neighbors 보다 적은 점은 안 본다
void sample_edges(const ScanPoints& from, std::size_t wanted, double fraction, ScanPoints& out, double radius = 0.15, std::size_t min_neighbors = 5);

}  // namespace srf_cartographer
