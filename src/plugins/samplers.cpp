#include "srf_cartographer/plugins/samplers.hpp"

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <unordered_map>

namespace srf_cartographer {

void UniformSampler::sample(const ScanPoints& from, std::size_t wanted, ScanPoints& out) const {
  const std::size_t step = std::max<std::size_t>(1, from.size() / std::max<std::size_t>(1, wanted));
  for (std::size_t index = 0; index < from.size(); index += step) out.push_back(from[index]);
}

void EdgeSampler::configure(srf_engine::Node& node, const std::string& slot) {
  PointSampler::configure(node, slot);
  fraction_ = node.declare_parameter<double>(slot + ".edge_fraction", 0.5, [](const double& v) { return v >= 0.0 && v <= 1.0; });
  radius_ = node.declare_parameter<double>(slot + ".edge_radius", 0.15, [](const double& v) { return v > 0.0 && v < 2.0; });
}

void EdgeSampler::sample(const ScanPoints& from, std::size_t wanted, ScanPoints& out) const {
  sample_edges(from, wanted, fraction_.value(), out, radius_.value());
}

void sample_edges(const ScanPoints& from, std::size_t wanted, double edge_fraction, ScanPoints& out, double radius, std::size_t min_neighbors) {
  wanted = std::max<std::size_t>(1, wanted);
  const auto uniform = [&](const std::vector<std::size_t>& pool, std::size_t count) {
    const std::size_t step = std::max<std::size_t>(1, pool.size() / std::max<std::size_t>(1, count));
    for (std::size_t i = 0; i < pool.size(); i += step) out.push_back(from[pool[i]]);
  };
  std::vector<std::size_t> all(from.size());
  for (std::size_t i = 0; i < all.size(); ++i) all[i] = i;
  if (edge_fraction <= 0.0 || from.size() <= wanted) return uniform(all, wanted);
  std::unordered_map<std::uint64_t, std::vector<std::size_t>> buckets;
  const auto bucket = [radius](double x, double y) {
    return (static_cast<std::uint64_t>(static_cast<std::uint32_t>(static_cast<std::int32_t>(std::floor(x / radius)))) << 32) |
           static_cast<std::uint32_t>(static_cast<std::int32_t>(std::floor(y / radius)));
  };
  for (std::size_t i = 0; i < from.size(); ++i) buckets[bucket(from[i].first, from[i].second)].push_back(i);
  std::vector<std::pair<double, std::size_t>> corners;  // (모서리 정도, 점)
  for (std::size_t i = 0; i < from.size(); ++i) {
    const auto [x, y] = from[i];
    double n = 0.0, mx = 0.0, my = 0.0, xx = 0.0, yy = 0.0, xy = 0.0;
    for (int dx = -1; dx <= 1; ++dx)
      for (int dy = -1; dy <= 1; ++dy) {
        const auto found = buckets.find(bucket(x + dx * radius, y + dy * radius));
        if (found == buckets.end()) continue;
        for (const std::size_t j : found->second) {
          const double px = from[j].first - x, py = from[j].second - y;
          if (px * px + py * py > radius * radius) continue;
          n += 1.0, mx += px, my += py, xx += px * px, yy += py * py, xy += px * py;
        }
      }
    if (n < static_cast<double>(min_neighbors)) continue;
    mx /= n, my /= n;
    const double cxx = xx / n - mx * mx, cyy = yy / n - my * my, cxy = xy / n - mx * my;
    const double mean = 0.5 * (cxx + cyy), spread = std::sqrt(0.25 * (cxx - cyy) * (cxx - cyy) + cxy * cxy);
    const double small = mean - spread, large = mean + spread;
    // 한 줄 (벽) 이면 작은 고유값 ≈ 0. 꺾인 곳은 두 방향으로 퍼진다. 벽 끝은 둘레가 한쪽에만 있어 평균이 한쪽으로 쏠린다
    const double score = large > 1e-12 ? small / large + std::hypot(mx, my) / radius : 0.0;
    if (score > 0.15) corners.emplace_back(score, i);
  }
  const std::size_t edge_count = std::min(corners.size(), static_cast<std::size_t>(std::lround(edge_fraction * static_cast<double>(wanted))));
  std::nth_element(corners.begin(), corners.begin() + static_cast<std::ptrdiff_t>(edge_count), corners.end(), [](const auto& a, const auto& b) { return a.first > b.first; });
  std::vector<bool> taken(from.size(), false);
  for (std::size_t k = 0; k < edge_count; ++k) out.push_back(from[corners[k].second]), taken[corners[k].second] = true;
  std::vector<std::size_t> rest;
  for (std::size_t i = 0; i < from.size(); ++i) if (!taken[i]) rest.push_back(i);
  uniform(rest, wanted - edge_count);
}

}  // namespace srf_cartographer
