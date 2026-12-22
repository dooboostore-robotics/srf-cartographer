#include "srf_cartographer/plugins/matchers.hpp"

#include <exception>

#include "matcher_opencl.hpp"

namespace srf_cartographer {

void CorrelativeScanMatcher::configure(srf_engine::Node& node, const std::string& slot) {
  ScanMatcher::configure(node, slot);
  const auto nonnegative = [](const double& value) { return value >= 0.0; };
  translation_weight_ = node.declare_parameter<double>(slot + ".translation_delta_cost_weight", 0.0, nonnegative);
  rotation_weight_ = node.declare_parameter<double>(slot + ".rotation_delta_cost_weight", 0.0, nonnegative);
  const auto valid = [](const std::string& value) { return value == "auto" || value == "cuda" || value == "gpu" || value == "mps" || value == "cpu"; };
  // 평소 따라가기 (좁은 창 · 점 적음) 는 GPU 에 올리는 고정 비용이 더 커서 cpu 가 빠르고, 넓게 다시 찾기 (±2 m · ±180°) 는 GPU 가 수백 배 빠르다 (RTX 5060: 0.6 vs 1.4 ms · 20 s vs 25 ms)
  tracking_device_ = node.declare_parameter<std::string>(slot + ".tracking_device", std::string("cpu"), srf_engine::msgs::rcl_interfaces::ParameterDescriptor{.read_only = true}, valid);
  relocalization_device_ = node.declare_parameter<std::string>(slot + ".relocalization_device", std::string("auto"), srf_engine::msgs::rcl_interfaces::ParameterDescriptor{.read_only = true}, valid);
  const auto open = [&](const std::string& want, Device& out) {
    std::string why;
    out = {};
#ifdef SRF_ENGINE_HAS_OPENCL
    if (want != "cpu") {
      for (const auto& device : srf_engine::compute::opencl_devices(want, why)) {  // cuda → gpu → mps, 안 되면 다음 장치
        try {
          out.gpu = std::make_shared<OpenClMatcher>(device.device);
          out.name = device.kind + ": " + device.name;
          break;
        } catch (const std::exception& error) {
          why += device.kind + " (" + device.name + ") 실패: " + error.what() + " · ";
        }
      }
    }
#else
    if (want != "cpu") why = "OpenCL 없이 빌드됐다 · ";
#endif
    if (why.size() >= 4 && why.ends_with(" · ")) why.resize(why.size() - 4);  // " · " (가운뎃점은 UTF-8 2 바이트)
    return why;
  };
  const std::string why_tracking = open(tracking_device_.value(), tracking_);
  const std::string why_relocalization = relocalization_device_.value() == tracking_device_.value() ? why_tracking : open(relocalization_device_.value(), relocalization_);
  if (relocalization_device_.value() == tracking_device_.value()) relocalization_ = tracking_;
  node.logger().info("%s: 따라가기 %s → %s%s%s · 다시 찾기 %s → %s%s%s", slot.c_str(), tracking_device_.value().c_str(), tracking_.name.c_str(), why_tracking.empty() ? "" : " — ",
                     why_tracking.c_str(), relocalization_device_.value().c_str(), relocalization_.name.c_str(), why_relocalization.empty() ? "" : " — ", why_relocalization.c_str());
}

std::pair<Pose2, double> CorrelativeScanMatcher::match(const std::vector<const ProbabilityGrid*>& grids, const std::vector<ScanPoints>& layers, const Pose2& guess,
                                                       double linear_window, double angular_window, Search search) const {
#ifdef SRF_ENGINE_HAS_OPENCL
  const Device& use = search == Search::Relocalization ? relocalization_ : tracking_;
  if (use.gpu && !gpu_failed_) {
    try {
      if (auto found = use.gpu->match(grids, layers, guess, linear_window, angular_window, translation_weight_.value(), rotation_weight_.value())) return *found;
    } catch (const std::exception& error) {
      if (!gpu_failed_.exchange(true) && node_) node_->logger().warn("%s: %s 실패 — 이제 cpu: %s", slot_.c_str(), use.name.c_str(), error.what());
    }
  }
#endif
  return match_layers(grids, layers, guess, linear_window, angular_window, translation_weight_.value(), rotation_weight_.value());
}

}  // namespace srf_cartographer
