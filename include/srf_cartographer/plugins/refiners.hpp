#pragma once

#include <cstdint>
#include <mutex>
#include <unordered_map>

#include "srf_cartographer/plugins/plugin.hpp"

namespace srf_cartographer {

// srf_cartographer::PointToLineRefiner — 점마다 지도 벽의 가까운 칸들로 선 (주성분) 을 긋고, 점 ↔ 선 거리를 줄이는 자세로 다듬는다 (2D PL-ICP, Gauss-Newton · Huber).
//   격자 칸 크기보다 잘게 맞춘다. 벽이 한 방향뿐 (복도) 이면 그 방향은 start 에 묶어 둔다 (감쇠)
class PointToLineRefiner final : public ScanRefiner {
 public:
  void configure(srf_engine::Node& node, const std::string& slot) override;
  [[nodiscard]] Pose2 refine(const RefineInput& input, const Pose2& start) const override;
  [[nodiscard]] std::string description() const override { return "점 ↔ 선 — 지도 벽에 선을 긋고 점과 선 사이 거리를 줄인다 (PL-ICP)"; }

 private:
  srf_engine::Parameter<double> radius_;      // 선을 그을 이웃 반경 (m)
  srf_engine::Parameter<double> max_step_;    // 다듬는 양 상한 (m) — 넘으면 엉뚱한 선에 끌린 것: start 그대로
  srf_engine::Parameter<std::int64_t> iterations_;
};

// srf_cartographer::PointToPlaneRefiner — 면: 3D 점구름에서 세로로 선 평평한 면 (벽 · 가구 옆면) 을 뽑아 (칸마다 주성분 법선) 자기 면 지도에 쌓고,
//   이번 장의 면 점 ↔ 지도 면 거리를 줄인다. 선 (2D) 을 높이로 넓힌 것 — 낮은 잡동사니보다 크고 평평한 면을 믿는다. 3D 점 (surface) 이 있을 때만
class PointToPlaneRefiner final : public ScanRefiner {
 public:
  void configure(srf_engine::Node& node, const std::string& slot) override;
  [[nodiscard]] Pose2 refine(const RefineInput& input, const Pose2& start) const override;
  [[nodiscard]] bool needs_planes() const override { return true; }
  void observe(const std::vector<SurfaceNormal>& planes, const Pose2& pose) override;
  void reset() override;
  [[nodiscard]] std::string description() const override { return "점 ↔ 면 — 3D 점구름의 세로 면 (벽) 을 뽑아 면끼리 맞춘다"; }

 private:
  struct Plane { double x = 0, y = 0, z = 0, nx = 0, ny = 0; int n = 0; };
  srf_engine::Parameter<double> max_distance_, max_step_;
  double voxel_ = 0.05;  // 면 지도 칸 (vertical_surfaces 와 같은 칸)
  mutable std::mutex mutex_;
  std::unordered_map<std::uint64_t, Plane> map_;  // 칸 (voxel) 마다 면 한 조각 (map 좌표, 법선은 수평 단위)
};

[[nodiscard]] std::vector<SurfaceNormal> vertical_surfaces(const SurfacePoints& surface, double voxel);

// 점 ↔ 선 Gauss-Newton 한 번에 쓰는 핵심 (시험용으로 밖에 둔다): 지도 격자들에 점들을 맞춘 자세
[[nodiscard]] Pose2 refine_point_to_line(const std::vector<const ProbabilityGrid*>& grids, const std::vector<ScanPoints>& layers, const Pose2& start,
                                         double radius, int iterations, double max_step);

}  // namespace srf_cartographer
