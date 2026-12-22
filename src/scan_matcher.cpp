#include <numbers>
#include <optional>
#include <unordered_map>
#include <vector>
#include "srf_cartographer/scan_matcher.hpp"

#include <cmath>
#include <string>
#include <cstdio>
#include <algorithm>
#include <array>
#include <cstddef>
#include <cstdint>
#include <unordered_set>

#include "srf_engine/cloud_io.hpp"
#include "srf_engine/math.hpp"

namespace srf_cartographer {

double wrap_angle(double angle) { return std::atan2(std::sin(angle), std::cos(angle)); }

std::optional<std::vector<ExcludeBox>> parse_exclude_boxes(const std::string& text) {
  std::vector<ExcludeBox> boxes;
  std::size_t start = 0;
  while (start < text.size()) {
    const std::size_t end = std::min(text.find(';', start), text.size());
    const std::string item = text.substr(start, end - start);
    start = end + 1;
    if (item.find_first_not_of(' ') == std::string::npos) continue;
    const std::size_t colon = item.find(':');
    if (colon == std::string::npos) return std::nullopt;
    ExcludeBox box;
    box.frame = item.substr(item.find_first_not_of(' '), colon - item.find_first_not_of(' '));
    double value[6];
    char tail = 0;
    if (box.frame.empty() || std::sscanf(item.c_str() + colon + 1, " %lf , %lf , %lf , %lf , %lf , %lf %c", &value[0], &value[1], &value[2], &value[3], &value[4], &value[5], &tail) != 6) return std::nullopt;
    if (value[3] <= 0.0 || value[4] <= 0.0 || value[5] <= 0.0) return std::nullopt;
    box.center = {value[0], value[1], value[2]}, box.size = {value[3], value[4], value[5]};
    boxes.push_back(std::move(box));
  }
  return boxes;
}

bool CloudBox::holds(double x, double y, double z) const {
  const auto q = srf_engine::math::apply(box_from_cloud, srf_engine::msgs::Vector3{x, y, z});
  return std::abs(q.x - center[0]) <= half[0] && std::abs(q.y - center[1]) <= half[1] && std::abs(q.z - center[2]) <= half[2];
}

ScanPoints project(const srf_engine::msgs::PointCloud2& cloud, const srf_engine::msgs::Transform& parent_from_cloud,
                   double min_z, double max_z, double cell, double floor_slope, ScanPoints* floor_seen, double min_range, const PointFilter& exclude,
                   SurfacePoints* surface, double max_range, ProjectedViewpoints* viewpoints) {
  std::vector<std::array<float, 3>> points;
  std::vector<std::array<std::uint8_t, 3>> colors;
  ScanPoints out;
  if (viewpoints) *viewpoints = {};
  if (!srf_engine::read_cloud(cloud, points, colors)) return out;
  // 센서 자리: 카메라 여럿을 합친 구름이면 점마다 (vp_*), 아니면 클라우드 원점 하나. 번호는 구름에 나온 차례 (층마다 불러도 같다)
  std::vector<std::array<float, 3>> vp;
  const bool viewed = srf_engine::read_viewpoints(cloud, vp);
  std::vector<std::array<float, 3>> sensors{{0.0F, 0.0F, 0.0F}};
  std::vector<std::uint8_t> sensor_of(viewed ? points.size() : 0, 0);
  if (viewed && !points.empty()) {
    sensors.assign(1, vp[0]);
    std::size_t last = 0;
    for (std::size_t n = 0; n < points.size(); ++n) {
      if (vp[n] != sensors[last]) {  // 합친 구름은 센서마다 이어져 있다: 바뀔 때만 찾는다
        const auto found = std::find(sensors.begin(), sensors.end(), vp[n]);
        if (found != sensors.end()) last = static_cast<std::size_t>(found - sensors.begin());
        else if (sensors.size() < 255) sensors.push_back(vp[n]), last = sensors.size() - 1;  // shortcut: 센서 255 개까지 (넘는 것은 앞 센서로 친다)
      }
      sensor_of[n] = static_cast<std::uint8_t>(last);
    }
  }
  std::vector<srf_engine::msgs::Vector3> sensors_in_parent;
  for (const auto& s : sensors) sensors_in_parent.push_back(srf_engine::math::apply(parent_from_cloud, srf_engine::msgs::Vector3{s[0], s[1], s[2]}));
  if (viewpoints)
    for (const auto& s : sensors_in_parent) viewpoints->at.push_back({s.x, s.y, s.z});
  std::unordered_set<std::uint64_t> seen, seen_floor;
  const bool colored = colors.size() == points.size();
  for (std::size_t n = 0; n < points.size(); ++n) {
    const auto& p = points[n];
    if (!std::isfinite(p[0]) || !std::isfinite(p[1]) || !std::isfinite(p[2])) continue;
    const std::uint8_t sensor = viewed ? sensor_of[n] : 0;
    const auto& o = sensors[sensor];
    const double range2 = (p[0] - o[0]) * (p[0] - o[0]) + (p[1] - o[1]) * (p[1] - o[1]) + (p[2] - o[2]) * (p[2] - o[2]);  // 그 점을 본 센서에서
    if (range2 < min_range * min_range) continue;
    if (max_range > 0.0 && range2 > max_range * max_range) continue;
    if (exclude && exclude(p[0], p[1], p[2])) continue;
    const auto q = srf_engine::math::apply(parent_from_cloud, srf_engine::msgs::Vector3{p[0], p[1], p[2]});
    if (surface) {
      surface->points.push_back({static_cast<float>(q.x), static_cast<float>(q.y), static_cast<float>(q.z)});
      if (colored) surface->colors.push_back(colors[n]);
    }
    // 센서에서 멀수록 바닥 여유를 더 준다: 센서 자세가 조금 기울면 (floor_slope = tan 오차) 먼 바닥이 떠 보여 벽으로 찍힌다
    const double floor = min_z + floor_slope * std::hypot(q.x - sensors_in_parent[sensor].x, q.y - sensors_in_parent[sensor].y);
    if (q.z > max_z) continue;
    const auto i = static_cast<std::int32_t>(std::floor(q.x / cell)), j = static_cast<std::int32_t>(std::floor(q.y / cell));
    if (q.z < floor) {  // 바닥이 보였다 (칸마다 하나)
      if (floor_seen && seen_floor.insert((static_cast<std::uint64_t>(static_cast<std::uint32_t>(i)) << 32) | static_cast<std::uint32_t>(j)).second) {
        floor_seen->emplace_back(q.x, q.y);
        if (viewpoints) viewpoints->of_floor.push_back(sensor);
      }
      continue;
    }
    if (seen.insert((static_cast<std::uint64_t>(static_cast<std::uint32_t>(i)) << 32) | static_cast<std::uint32_t>(j)).second) {
      out.emplace_back(q.x, q.y);
      if (viewpoints) viewpoints->of_point.push_back(sensor);
    }
  }
  return out;
}

std::vector<std::uint8_t> nearest_per_direction(const ScanPoints& points, const std::vector<std::uint8_t>& of_point, const std::vector<std::array<double, 3>>& origins, double angle_increment) {
  std::unordered_map<std::uint64_t, std::pair<double, std::size_t>> nearest;  // (센서, 방향 칸) → 거리² · 점 번호
  for (std::size_t n = 0; n < points.size(); ++n) {
    const auto& o = origins[of_point[n]];
    const double dx = points[n].first - o[0], dy = points[n].second - o[1], range2 = dx * dx + dy * dy;
    const auto bin = static_cast<std::uint32_t>((std::atan2(dy, dx) + std::numbers::pi) / angle_increment);
    const auto [at, added] = nearest.try_emplace((static_cast<std::uint64_t>(of_point[n]) << 32) | bin, range2, n);
    if (!added && range2 < at->second.first) at->second = {range2, n};
  }
  std::vector<std::uint8_t> front(points.size(), 0);
  for (const auto& [key, value] : nearest) front[value.second] = 1;
  return front;
}

std::optional<std::pair<double, double>> wall_direction(const ScanPoints& points, double radius) {
  std::unordered_map<std::uint64_t, std::vector<std::size_t>> buckets;  // radius 칸에 든 점
  const auto bucket = [radius](double x, double y) {
    return (static_cast<std::uint64_t>(static_cast<std::uint32_t>(static_cast<std::int32_t>(std::floor(x / radius)))) << 32) |
           static_cast<std::uint32_t>(static_cast<std::int32_t>(std::floor(y / radius)));
  };
  for (std::size_t i = 0; i < points.size(); ++i) buckets[bucket(points[i].first, points[i].second)].push_back(i);
  double sum_cos = 0.0, sum_sin = 0.0;
  std::size_t lines = 0;
  for (const auto& [x, y] : points) {
    double n = 0.0, mx = 0.0, my = 0.0, xx = 0.0, yy = 0.0, xy = 0.0;
    for (int dx = -1; dx <= 1; ++dx)
      for (int dy = -1; dy <= 1; ++dy) {
        const auto found = buckets.find(bucket(x + dx * radius, y + dy * radius));
        if (found == buckets.end()) continue;
        for (const std::size_t j : found->second) {
          const double px = points[j].first - x, py = points[j].second - y;
          if (px * px + py * py > radius * radius) continue;
          n += 1.0, mx += px, my += py, xx += px * px, yy += py * py, xy += px * py;
        }
      }
    if (n < 5.0) continue;
    xx = xx / n - mx * mx / (n * n), yy = yy / n - my * my / (n * n), xy = xy / n - mx * my / (n * n);
    const double spread = std::hypot(xx - yy, 2.0 * xy);  // 큰 고유값 − 작은 고유값
    if (xx + yy < 1e-9 || spread / (xx + yy) < 0.8) continue;  // 선이 아니다 (모서리 · 뭉친 점)
    const double angle = 0.5 * std::atan2(2.0 * xy, xx - yy);
    sum_cos += std::cos(4.0 * angle), sum_sin += std::sin(4.0 * angle), ++lines;
  }
  if (lines < 15) return std::nullopt;
  double direction = std::atan2(sum_sin, sum_cos) / 4.0;
  if (direction < 0.0) direction += std::numbers::pi / 2.0;
  return std::pair(direction, std::hypot(sum_cos, sum_sin) / static_cast<double>(lines));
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
  return match_layers({&grid}, {points}, guess, linear_window, angular_window, translation_weight, rotation_weight);
}

std::pair<Pose2, double> match_layers(const std::vector<const ProbabilityGrid*>& grids, const std::vector<ScanPoints>& layers, const Pose2& guess,
                                      double linear_window, double angular_window, double translation_weight, double rotation_weight) {
  std::size_t total = 0;
  for (const auto& points : layers) total += points.size();
  const auto score_at = [&](const Pose2& pose) {
    if (total == 0) return 0.0;
    const double c = std::cos(pose[2]), s = std::sin(pose[2]);
    double sum = 0.0;
    for (std::size_t l = 0; l < layers.size(); ++l)
      for (const auto& [px, py] : layers[l]) sum += grids[l]->probability(pose[0] + c * px - s * py, pose[1] + s * px + c * py);
    return sum / static_cast<double>(total);
  };
  Pose2 best = guess;
  double best_score = score_at(guess);
  if (total == 0) {
    return {best, best_score};
  }
  double window_linear = linear_window;
  double window_angular = angular_window;
  static constexpr double kStages[][2] = {{0.05, 0.025}, {0.0125, 0.00625}, {0.003, 0.0015}};
  std::vector<std::vector<std::pair<double, double>>> rotated(layers.size());
  for (std::size_t l = 0; l < layers.size(); ++l) rotated[l].resize(layers[l].size());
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
      for (std::size_t l = 0; l < layers.size(); ++l)
        for (std::size_t index = 0; index < layers[l].size(); ++index) {
          const double px = layers[l][index].first;
          const double py = layers[l][index].second;
          rotated[l][index] = {c * px - s * py, s * px + c * py};
        }
      for (int i = -n; i <= n; ++i) {
        const double x = center[0] + static_cast<double>(i) * linear_step;
        for (int j = -n; j <= n; ++j) {
          const double y = center[1] + static_cast<double>(j) * linear_step;
          double sum = 0.0;
          for (std::size_t l = 0; l < layers.size(); ++l)
            for (const auto& [rx, ry] : rotated[l]) {
              sum += grids[l]->probability(x + rx, y + ry);
            }
          const double dx = x - guess[0], dy = y - guess[1], dyaw = wrap_angle(yaw - guess[2]);
          const double value = sum / static_cast<double>(total) *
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

Pose2 observable_correction(const Pose2& predicted, const Pose2& found, const ScanPoints& points) {
  constexpr double kThickness = 0.04, kLength = 0.2;  // m (표준편차): 이만큼 얇고 긴 띠면 한 직선으로 본다
  if (points.size() < 2) return found;
  const double count = static_cast<double>(points.size());
  double mx = 0.0, my = 0.0, sxx = 0.0, syy = 0.0, sxy = 0.0;
  for (const auto& [x, y] : points) mx += x, my += y;
  mx /= count, my /= count;
  for (const auto& [x, y] : points) sxx += (x - mx) * (x - mx), syy += (y - my) * (y - my), sxy += (x - mx) * (y - my);
  sxx /= count, syy /= count, sxy /= count;
  const double middle = (sxx + syy) / 2.0, spread = std::hypot((sxx - syy) / 2.0, sxy);  // 고유값 = middle ± spread
  if (middle - spread >= kThickness * kThickness || middle + spread <= kLength * kLength) return found;
  const double along = found[2] + 0.5 * std::atan2(2.0 * sxy, sxx - syy);  // 직선 방향 (map)
  const double slide = (found[0] - predicted[0]) * std::cos(along) + (found[1] - predicted[1]) * std::sin(along);
  return {found[0] - slide * std::cos(along), found[1] - slide * std::sin(along), found[2]};
}

}  // namespace srf_cartographer
