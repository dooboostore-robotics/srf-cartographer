#pragma once

#include <atomic>
#include <memory>
#include <string>

#include "srf_cartographer/plugins/plugin.hpp"

namespace srf_cartographer {

class OpenClMatcher;  // src/plugins/matcher_opencl.hpp (OpenCL 이 있을 때만)

// srf_cartographer::CorrelativeScanMatcher — cartographer 의 실시간 상관 스캔 매칭 (scan_matcher.hpp match). 기본
//   파라미터 <slot>.translation_delta_cost_weight · <slot>.rotation_delta_cost_weight (0 = 없음): 예상 자리에서 멀수록 점수를 깎는다
//   장치 (읽기 전용, auto | cuda | gpu | mps | cpu — auto 는 cuda → gpu → mps → cpu, 결과는 cpu 와 같다):
//     <slot>.tracking_device (cpu) — 평소 따라가기 (좁은 창) · <slot>.relocalization_device (auto) — 넓게 다시 찾기 (지도 load · initialpose · 놓쳤을 때)
class CorrelativeScanMatcher final : public ScanMatcher {
 public:
  void configure(srf_engine::Node& node, const std::string& slot) override;
  [[nodiscard]] std::pair<Pose2, double> match(const std::vector<const ProbabilityGrid*>& grids, const std::vector<ScanPoints>& layers, const Pose2& guess,
                                               double linear_window, double angular_window, Search search) const override;
  [[nodiscard]] std::string description() const override { return "상관 매칭 — 예상 둘레를 거칠게 → 촘촘히 뒤진다 (cartographer real-time correlative)"; }
  [[nodiscard]] const std::string& device(Search search = Search::Tracking) const { return (search == Search::Relocalization ? relocalization_ : tracking_).name; }  // "cuda: <이름>" · "cpu"

 private:
  srf_engine::Parameter<double> translation_weight_;
  srf_engine::Parameter<double> rotation_weight_;
  struct Device {
    std::shared_ptr<OpenClMatcher> gpu;  // 없으면 cpu
    std::string name = "cpu";
  };
  srf_engine::Parameter<std::string> tracking_device_, relocalization_device_;
  Device tracking_, relocalization_;
  mutable std::atomic<bool> gpu_failed_{false};  // 매칭 중 OpenCL 오류 — 그 뒤로는 cpu (한 번만 알린다)
};

}  // namespace srf_cartographer
