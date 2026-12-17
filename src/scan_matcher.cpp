#include "srf_cartographer/scan_matcher.hpp"

#include <cmath>
#include <array>
#include <cstddef>
#include <cstdint>
#include <unordered_set>

#include "srf_engine/cloud_io.hpp"
#include "srf_engine/math.hpp"

namespace srf_cartographer {

double wrap_angle(double angle) { return std::atan2(std::sin(angle), std::cos(angle)); }

ScanPoints project(const srf_engine::msgs::PointCloud2& cloud, const srf_engine::msgs::Transform& parent_from_cloud,
                   double min_z, double max_z, double cell) {
  std::vector<std::array<float, 3>> points;
  std::vector<std::array<std::uint8_t, 3>> colors;
  ScanPoints out;
  if (!srf_engine::read_cloud(cloud, points, colors)) return out;
  std::unordered_set<std::uint64_t> seen;
  for (const auto& p : points) {
    if (!std::isfinite(p[0]) || !std::isfinite(p[1]) || !std::isfinite(p[2])) continue;
    const auto q = srf_engine::math::apply(parent_from_cloud, srf_engine::msgs::Vector3{p[0], p[1], p[2]});
    if (q.z < min_z || q.z > max_z) continue;
    const auto i = static_cast<std::int32_t>(std::floor(q.x / cell)), j = static_cast<std::int32_t>(std::floor(q.y / cell));
    if (seen.insert((static_cast<std::uint64_t>(static_cast<std::uint32_t>(i)) << 32) | static_cast<std::uint32_t>(j)).second) out.emplace_back(q.x, q.y);
  }
  return out;
}

Pose2 compose(const Pose2& a, const Pose2& b) {
  const double c = std::cos(a[2]);
  const double s = std::sin(a[2]);
  return {a[0] + c * b[0] - s * b[1], a[1] + s * b[0] + c * b[1], wrap_angle(a[2] + b[2])};
}

Pose2 inverse(const Pose2& a) {
  const double c = std::cos(a[2]);
  const double s = std::sin(a[2]);
  return {-c * a[0] - s * a[1], s * a[0] - c * a[1], -a[2]};
}

double score(const ProbabilityGrid& grid, const ScanPoints& points, const Pose2& pose) {
  if (points.empty()) {
    return 0.0;
  }
  const double c = std::cos(pose[2]);
  const double s = std::sin(pose[2]);
  double sum = 0.0;
  for (const auto& [px, py] : points) {
    sum += grid.probability(pose[0] + c * px - s * py, pose[1] + s * px + c * py);
  }
  return sum / static_cast<double>(points.size());
}

std::pair<Pose2, double> match(const ProbabilityGrid& grid, const ScanPoints& points, const Pose2& guess,
                               double linear_window, double angular_window, double translation_weight,
                               double rotation_weight) {
  Pose2 best = guess;
  double best_score = score(grid, points, guess);
  if (points.empty()) {
    return {best, best_score};
  }
  double window_linear = linear_window;
  double window_angular = angular_window;
  static constexpr double kStages[][2] = {{0.05, 0.025}, {0.0125, 0.00625}, {0.003, 0.0015}};
  std::vector<std::pair<double, double>> rotated(points.size());
  for (const auto& stage : kStages) {
    const double linear_step = stage[0];
    const double angular_step = stage[1];
    const Pose2 center = best;
    const int n = static_cast<int>(std::llround(window_linear / linear_step));
    const int m = static_cast<int>(std::llround(window_angular / angular_step));
    for (int k = -m; k <= m; ++k) {
      const double yaw = center[2] + static_cast<double>(k) * angular_step;
      const double c = std::cos(yaw);
      const double s = std::sin(yaw);
      for (std::size_t index = 0; index < points.size(); ++index) {
        const double px = points[index].first;
        const double py = points[index].second;
        rotated[index] = {c * px - s * py, s * px + c * py};
      }
      for (int i = -n; i <= n; ++i) {
        const double x = center[0] + static_cast<double>(i) * linear_step;
        for (int j = -n; j <= n; ++j) {
          const double y = center[1] + static_cast<double>(j) * linear_step;
          double sum = 0.0;
          for (const auto& [rx, ry] : rotated) {
            sum += grid.probability(x + rx, y + ry);
          }
          const double dx = x - guess[0], dy = y - guess[1], dyaw = wrap_angle(yaw - guess[2]);
          const double value = sum / static_cast<double>(rotated.size()) *
                               std::exp(-(translation_weight * (dx * dx + dy * dy) + rotation_weight * dyaw * dyaw));
          if (value > best_score) {
            best = {x, y, yaw};
            best_score = value;
          }
        }
      }
    }
    window_linear = linear_step / 2.0;
    window_angular = angular_step / 2.0;
  }
  return {best, best_score};
}

}  // namespace srf_cartographer
