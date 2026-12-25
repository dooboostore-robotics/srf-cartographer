#include "srf_cartographer/hole_filling.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <unordered_map>
#include <vector>

namespace srf_cartographer {

namespace {

using Vec = std::array<double, 3>;

double dot(const Vec& a, const Vec& b) { return a[0] * b[0] + a[1] * b[1] + a[2] * b[2]; }
Vec cross(const Vec& a, const Vec& b) { return {a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0]}; }
Vec minus(const Vec& a, const Vec& b) { return {a[0] - b[0], a[1] - b[1], a[2] - b[2]}; }
Vec unit(const Vec& a) {
  const double n = std::sqrt(dot(a, a));
  return {a[0] / n, a[1] / n, a[2] / n};
}

// 칸들을 담는 원의 지름 (칸 단위, 칸의 바깥 모서리까지): 감싸는 상자 가운데에 둔 원 — 가장 작은 원보다 작지 않다
double circle_diameter(const std::vector<int>& cells, int width) {
  int x0 = width, x1 = -1, y0 = cells.front() / width, y1 = y0;
  for (const int cell : cells) {
    x0 = std::min(x0, cell % width), x1 = std::max(x1, cell % width);
    y0 = std::min(y0, cell / width), y1 = std::max(y1, cell / width);
  }
  const double cx = 0.5 * (x0 + x1), cy = 0.5 * (y0 + y1);
  double radius = 0.0;
  for (const int cell : cells) radius = std::max(radius, std::hypot(std::abs(cell % width - cx) + 0.5, std::abs(cell / width - cy) + 0.5));
  return 2.0 * radius;
}

// 이어진 (8-이웃) hole 칸의 덩어리 가운데 가장자리에 안 닿고, 이웃한 나머지 칸이 모두 rim 이고, 지름이 limit (칸) 보다 작은 것마다 found(칸 번호들)
template <class Hole, class Rim, class Found>
void small_holes(int width, int height, double limit, const Hole& hole, const Rim& rim, const Found& found) {
  std::vector<std::uint8_t> seen(static_cast<std::size_t>(width) * static_cast<std::size_t>(height), 0);
  std::vector<int> cells;  // 덩어리이자 볼 차례
  for (int start = 0; start < static_cast<int>(seen.size()); ++start) {
    if (seen[static_cast<std::size_t>(start)] || !hole(start)) continue;
    seen[static_cast<std::size_t>(start)] = 1;
    cells.assign(1, start);
    bool closed = true;
    for (std::size_t next = 0; next < cells.size(); ++next) {
      const int x = cells[next] % width, y = cells[next] / width;
      if (x == 0 || y == 0 || x == width - 1 || y == height - 1) closed = false;
      for (int j = std::max(0, y - 1); j <= std::min(height - 1, y + 1); ++j)
        for (int i = std::max(0, x - 1); i <= std::min(width - 1, x + 1); ++i) {
          const int near = j * width + i;
          if (!hole(near)) {
            closed = closed && rim(near);
          } else if (!seen[static_cast<std::size_t>(near)]) {
            seen[static_cast<std::size_t>(near)] = 1;
            cells.push_back(near);
          }
        }
    }
    if (closed && static_cast<double>(cells.size()) < limit * limit && circle_diameter(cells, width) < limit) found(cells);
  }
}

struct Plane {
  Vec at, normal;
  [[nodiscard]] double distance(const Vec& p) const { return std::abs(dot(minus(p, at), normal)); }
};

// 점들에 가장 가까운 평면 (guess 의 법선이 가장 큰 축 방향의 오차를 최소로)
Plane refit(const std::vector<Vec>& points, const Plane& guess) {
  int k = 0;
  for (int i = 1; i < 3; ++i)
    if (std::abs(guess.normal[static_cast<std::size_t>(i)]) > std::abs(guess.normal[static_cast<std::size_t>(k)])) k = i;
  const auto a = static_cast<std::size_t>((k + 1) % 3), b = static_cast<std::size_t>((k + 2) % 3), c = static_cast<std::size_t>(k);
  Vec mean{};
  for (const auto& p : points)
    for (std::size_t i = 0; i < 3; ++i) mean[i] += p[i] / static_cast<double>(points.size());
  double aa = 0, ab = 0, bb = 0, ac = 0, bc = 0;
  for (const auto& p : points) {
    const Vec d = minus(p, mean);
    aa += d[a] * d[a], ab += d[a] * d[b], bb += d[b] * d[b], ac += d[a] * d[c], bc += d[b] * d[c];
  }
  const double det = aa * bb - ab * ab;
  if (det < 1e-9 * aa * bb || det <= 0.0) return guess;  // 점이 한 줄로 섰다
  Vec normal{};
  normal[a] = -(ac * bb - bc * ab) / det, normal[b] = -(bc * aa - ac * ab) / det, normal[c] = 1.0;
  return {mean, unit(normal)};
}

}  // namespace

std::size_t fill_holes(srf_engine::msgs::OccupancyGrid& map, double diameter) {
  std::vector<int> cells;  // 다 찾은 뒤에 바꾼다: 채운 칸이 옆 덩어리의 둘레로 보이지 않게
  const auto value = [&map](int cell) { return map.data[static_cast<std::size_t>(cell)]; };
  small_holes(static_cast<int>(map.info.width), static_cast<int>(map.info.height), diameter / map.info.resolution, [&](int cell) { return value(cell) < 0; },
              [&](int cell) { return value(cell) < 50; }, [&](const std::vector<int>& hole) { cells.insert(cells.end(), hole.begin(), hole.end()); });
  for (const int cell : cells) map.data[static_cast<std::size_t>(cell)] = 0;
  return cells.size();
}

SurfacePoints surface_hole_points(const SurfacePoints& surface, double cell, double diameter) {
  constexpr std::size_t kLeast = 30;  // 면으로 볼 점의 수
  constexpr int kTrials = 24, kPlanes = 3;
  const double flat = std::max(1.5 * cell, 0.03);  // m: 면에서 이 안의 점이 그 면 (깊이 카메라의 잡음)
  // 겹치는 정육면체로 나눠 그 안의 면을 찾는다. 구멍은 그 가운데가 든 정육면체 하나만 맡고, 둘레까지 그 안에 다 든다
  const double step = std::max(2.0 * diameter, 10.0 * cell), margin = 0.5 * diameter + 3.0 * cell;
  std::unordered_map<std::uint64_t, std::vector<std::uint32_t>> blocks;
  for (std::uint32_t n = 0; n < surface.points.size(); ++n) {
    std::array<std::int64_t, 3> first{}, last{};
    for (std::size_t k = 0; k < 3; ++k) {
      first[k] = static_cast<std::int64_t>(std::floor((surface.points[n][k] - margin) / step));
      last[k] = static_cast<std::int64_t>(std::floor((surface.points[n][k] + margin) / step));
    }
    for (auto x = first[0]; x <= last[0]; ++x)
      for (auto y = first[1]; y <= last[1]; ++y)
        for (auto z = first[2]; z <= last[2]; ++z)
          blocks[(static_cast<std::uint64_t>(x & 0x1FFFFF) << 42) | (static_cast<std::uint64_t>(y & 0x1FFFFF) << 21) | static_cast<std::uint64_t>(z & 0x1FFFFF)].push_back(n);
  }
  const auto index = [step](double v) { return static_cast<std::uint64_t>(static_cast<std::int64_t>(std::floor(v / step)) & 0x1FFFFF); };
  SurfacePoints out;
  std::vector<Vec> filled;  // 채운 구멍의 가운데
  std::vector<Vec> all, rest, inliers, left;
  std::vector<std::uint32_t> rest_of, inlier_of, left_of;  // 그 점의 surface 번호
  std::vector<int> raster;                                  // 칸마다 inliers 번호, -1 = 점이 없다
  std::vector<std::uint8_t> covered;                        // 점이 있는 칸과 그 이웃
  for (const auto& [key, members] : blocks) {
    if (members.size() < kLeast) continue;
    all.clear();
    for (const auto n : members) all.push_back({surface.points[n][0], surface.points[n][1], surface.points[n][2]});
    rest = all, rest_of = members;
    std::uint32_t seed = 1;  // 같은 점이면 같은 결과
    const auto pick = [&] { return rest[(seed = seed * 1664525U + 1013904223U) / 65536U % rest.size()]; };
    for (int round = 0; round < kPlanes && rest.size() >= kLeast; ++round) {
      Plane plane{};
      std::size_t best = 0;
      const std::size_t skip = rest.size() / 128 + 1;
      for (int trial = 0; trial < kTrials; ++trial) {
        const Vec a = pick(), normal = cross(minus(pick(), a), minus(pick(), a));
        if (dot(normal, normal) < std::pow(4.0 * cell, 4)) continue;  // 셋이 붙었거나 한 줄이다
        const Plane guess{a, unit(normal)};
        std::size_t count = 0;
        for (std::size_t i = 0; i < rest.size(); i += skip) count += guess.distance(rest[i]) < flat;
        if (count > best) best = count, plane = guess;
      }
      if (best == 0) break;
      const auto split = [&] {
        inliers.clear(), inlier_of.clear(), left.clear(), left_of.clear();
        for (std::size_t i = 0; i < rest.size(); ++i) {
          const bool in = plane.distance(rest[i]) < flat;
          (in ? inliers : left).push_back(rest[i]), (in ? inlier_of : left_of).push_back(rest_of[i]);
        }
      };
      split();
      if (inliers.size() < kLeast) break;
      plane = refit(inliers, plane);
      split();
      std::swap(rest, left), std::swap(rest_of, left_of);
      if (inliers.size() < kLeast) continue;
      std::size_t beside = 0;  // 면 바로 앞뒤의 점: 많으면 면이 아니라 어수선한 덩어리를 자른 것이다
      for (const auto& p : all) beside += plane.distance(p) >= flat && plane.distance(p) < 3.0 * flat;
      if (2 * beside > inliers.size()) continue;

      const Vec u = unit(cross(plane.normal, std::abs(plane.normal[2]) < 0.9 ? Vec{0, 0, 1} : Vec{1, 0, 0})), v = cross(plane.normal, u);
      const auto column = [&](const Vec& p, const Vec& axis) { return static_cast<int>(std::floor(dot(minus(p, plane.at), axis) / cell)); };
      int i0 = 1 << 30, i1 = -i0, j0 = i0, j1 = -i0;
      for (const auto& p : inliers) {
        i0 = std::min(i0, column(p, u)), i1 = std::max(i1, column(p, u));
        j0 = std::min(j0, column(p, v)), j1 = std::max(j1, column(p, v));
      }
      i0 -= 2, j0 -= 2;
      const int width = i1 - i0 + 3, height = j1 - j0 + 3;
      raster.assign(static_cast<std::size_t>(width) * static_cast<std::size_t>(height), -1);
      covered.assign(raster.size(), 0);
      for (std::size_t n = 0; n < inliers.size(); ++n) {
        const int at = (column(inliers[n], v) - j0) * width + column(inliers[n], u) - i0;
        raster[static_cast<std::size_t>(at)] = static_cast<int>(n);
        for (int j = -1; j <= 1; ++j)
          for (int i = -1; i <= 1; ++i) covered[static_cast<std::size_t>(at + j * width + i)] = 1;
      }
      small_holes(width, height, diameter / cell, [&](int at) { return covered[static_cast<std::size_t>(at)] == 0; }, [](int) { return true; }, [&](const std::vector<int>& core) {
        std::vector<int> hole = core, ring;  // 구멍의 점 없는 칸 · 그 둘레의 점
        for (const int at : core)
          for (int j = -2; j <= 2; ++j)
            for (int i = -2; i <= 2; ++i) {
              const int near = at + j * width + i;  // 구멍은 가장자리에서 두 칸 안쪽이라 밖으로 안 나간다
              if (near < 0 || near >= static_cast<int>(raster.size())) continue;
              if (const int point = raster[static_cast<std::size_t>(near)]; point >= 0) ring.push_back(point);
              else if (std::abs(i) <= 1 && std::abs(j) <= 1) hole.push_back(near);
            }
        for (auto* list : {&hole, &ring}) std::sort(list->begin(), list->end()), list->erase(std::unique(list->begin(), list->end()), list->end());
        if (circle_diameter(hole, width) * cell >= diameter) return;
        std::vector<Vec> made;
        Vec middle{};
        for (const int at : hole) {
          const double a = (at % width + i0 + 0.5) * cell, b = (at / width + j0 + 0.5) * cell;
          made.push_back({plane.at[0] + a * u[0] + b * v[0], plane.at[1] + a * u[1] + b * v[1], plane.at[2] + a * u[2] + b * v[2]});
          for (std::size_t k = 0; k < 3; ++k) middle[k] += made.back()[k] / static_cast<double>(hole.size());
        }
        // 정육면체마다 칸을 따로 놓아 같은 구멍의 가운데가 조금씩 다르다: 경계에서 한 칸까지는 서로 미루지 않고 먼저 본 쪽이 채운다
        const auto mine = [&](std::size_t k, unsigned shift) {
          const auto block = (key >> shift) & 0x1FFFFF;
          return index(middle[k] - cell) == block || index(middle[k] + cell) == block;
        };
        if (!mine(0, 42) || !mine(1, 21) || !mine(2, 0)) return;  // 옆 정육면체가 맡는다
        for (const auto& other : filled)
          if (const Vec d = minus(other, middle); dot(d, d) < 4.0 * cell * cell) return;  // 옆 정육면체가 이미 채웠다
        filled.push_back(middle);
        for (const auto& p : made) {
          double sum = 0.0;
          Vec color{};
          for (const int n : ring) {  // 가까운 둘레 점일수록 세게 (거리 제곱의 역수)
            const Vec d = minus(inliers[static_cast<std::size_t>(n)], p);
            const double weight = 1.0 / (dot(d, d) + 1e-9);
            const auto& c = surface.colors[inlier_of[static_cast<std::size_t>(n)]];
            for (std::size_t k = 0; k < 3; ++k) color[k] += weight * c[k];
            sum += weight;
          }
          out.points.push_back({static_cast<float>(p[0]), static_cast<float>(p[1]), static_cast<float>(p[2])});
          out.colors.push_back({static_cast<std::uint8_t>(std::lround(color[0] / sum)), static_cast<std::uint8_t>(std::lround(color[1] / sum)), static_cast<std::uint8_t>(std::lround(color[2] / sum))});
        }
      });
    }
  }
  return out;
}

}  // namespace srf_cartographer
