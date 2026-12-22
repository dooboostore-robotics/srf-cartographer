#pragma once

#include "srf_cartographer/plugins/plugin.hpp"

namespace srf_cartographer {

// srf_cartographer::ProbabilityGridSubmap — 한 층: 높이 구간 전체를 바닥에 내려 한 장의 2D 격자로. 기본
class ProbabilityGridSubmap final : public SubmapLayout {
 public:
  [[nodiscard]] std::vector<std::pair<double, double>> layers(double min_z, double max_z) const override { return {{min_z, max_z}}; }
  [[nodiscard]] std::string description() const override { return "한 층 — 높이 구간 전체를 한 장의 2D 격자로"; }
};

// srf_cartographer::LayeredGridSubmap — 높이별 층: <slot>.boundaries (m, 오름차순) 로 구간을 잘라 층마다 격자를 따로 쌓고, 매칭은 층마다 제 격자에 맞춘 점수를 합친다.
//   책상 상판과 그 밑 다리 · 선반 칸처럼 높이에 따라 모양이 다른 곳을 한 장에 겹쳐 뭉개지 않는다. 내는 지도 (map) 는 모든 층을 합친 한 장
class LayeredGridSubmap final : public SubmapLayout {
 public:
  void configure(srf_engine::Node& node, const std::string& slot) override;
  [[nodiscard]] std::vector<std::pair<double, double>> layers(double min_z, double max_z) const override;
  [[nodiscard]] std::string description() const override { return "높이별 층 — boundaries 로 잘라 층마다 격자 · 매칭 점수는 합친다"; }

 private:
  srf_engine::Parameter<std::vector<double>> boundaries_;
};

}  // namespace srf_cartographer
