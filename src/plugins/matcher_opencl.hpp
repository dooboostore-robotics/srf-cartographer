#pragma once

// CorrelativeScanMatcher 의 GPU 쪽 (OpenCL) — srf_engine 이 OpenCL 을 찾았을 때만 (SRF_ENGINE_HAS_OPENCL)
#ifdef SRF_ENGINE_HAS_OPENCL
#include <mutex>
#include <optional>
#include <utility>
#include <vector>

#include "srf_cartographer/scan_matcher.hpp"
#include "srf_engine/compute/opencl_device.hpp"

namespace srf_cartographer {

// match_layers 와 같은 단계 · 같은 결과: 단계마다 모든 후보 (yaw, x, y) 를 GPU 가 한 번에 float 로 매기고,
//   가장 높은 것 둘레 (kNearTie 안) 후보만 CPU 가 double 로 다시 매겨 match_layers 와 같은 순서 · 같은 비교 (>) 로 고른다
class OpenClMatcher {
 public:
  explicit OpenClMatcher(cl_device_id device);  // context · 커널을 못 만들면 throw
  ~OpenClMatcher();
  OpenClMatcher(const OpenClMatcher&) = delete;
  OpenClMatcher& operator=(const OpenClMatcher&) = delete;

  // OpenCL 오류는 throw. 점이 없거나 층마다 해상도가 다르면 nullopt (부른 쪽이 CPU 로)
  std::optional<std::pair<Pose2, double>> match(const std::vector<const ProbabilityGrid*>& grids, const std::vector<ScanPoints>& layers, const Pose2& guess,
                                                double linear_window, double angular_window, double translation_weight, double rotation_weight);

 private:
  void release();

  std::mutex mutex_;  // 큐 · 커널 인자는 한 번에 하나
  cl_device_id device_;
  cl_context context_ = nullptr;
  cl_command_queue queue_ = nullptr;
  cl_program program_ = nullptr;
  cl_kernel kernel_ = nullptr;
};

}  // namespace srf_cartographer
#endif  // SRF_ENGINE_HAS_OPENCL
