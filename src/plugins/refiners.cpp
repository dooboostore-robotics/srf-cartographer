#include "srf_cartographer/plugins/refiners.hpp"

#include <array>
#include <algorithm>
#include <cstdint>
#include <unordered_map>
#include <cmath>

namespace srf_cartographer {
namespace {

constexpr double kWall = 0.6;    // 이보다 벽 확률이 높은 칸으로 선을 긋는다
constexpr double kHuber = 0.05;  // 이보다 먼 짝은 덜 믿는다 (m)

// 3x3 대칭 H dx = -g 를 고유분해로 푼다: 고유값이 가장 큰 것의 ratio 보다 작은 방향 (점이 알려주지 못하는 쪽 — 복도를 따라) 은 0 으로 둔다
//   (degeneracy-aware, Zhang 2016). 감쇠로 묶으면 작은 기울기에도 그 방향으로 크게 미끄러졌다
// 3x3 대칭의 고유분해 (Jacobi): a 의 대각 = 고유값, v 의 열 = 고유벡터
void eig3(std::array<double, 9>& a, std::array<double, 9>& v) {
  v = {1, 0, 0, 0, 1, 0, 0, 0, 1};
  for (int sweep = 0; sweep < 30; ++sweep) {  // Jacobi 회전
    double off = std::abs(a[1]) + std::abs(a[2]) + std::abs(a[5]);
    if (off < 1e-15) break;
    for (const auto& [p, q] : {std::pair{0, 1}, std::pair{0, 2}, std::pair{1, 2}}) {
      const double apq = a[p * 3 + q];
      if (std::abs(apq) < 1e-18) continue;
      const double theta = 0.5 * std::atan2(2 * apq, a[q * 3 + q] - a[p * 3 + p]);
      const double c = std::cos(theta), s = std::sin(theta);
      for (int k = 0; k < 3; ++k) {  // A ← A J
        const double akp = a[k * 3 + p], akq = a[k * 3 + q];
        a[k * 3 + p] = c * akp - s * akq, a[k * 3 + q] = s * akp + c * akq;
      }
      for (int k = 0; k < 3; ++k) {  // A ← Jᵀ A
        const double apk = a[p * 3 + k], aqk = a[q * 3 + k];
        a[p * 3 + k] = c * apk - s * aqk, a[q * 3 + k] = s * apk + c * aqk;
      }
      for (int k = 0; k < 3; ++k) {
        const double vkp = v[k * 3 + p], vkq = v[k * 3 + q];
        v[k * 3 + p] = c * vkp - s * vkq, v[k * 3 + q] = s * vkp + c * vkq;
      }
    }
  }
}

bool solve_observable(std::array<double, 9> a, const std::array<double, 3>& g, std::array<double, 3>& x, double ratio) {
  std::array<double, 9> v{};
  eig3(a, v);
  const double top = std::max({a[0], a[4], a[8]});
  if (top <= 0) return false;
  x = {0, 0, 0};
  for (int e = 0; e < 3; ++e) {
    const double lambda = a[e * 3 + e];
    if (lambda < ratio * top) continue;
    const double along = -(v[0 * 3 + e] * g[0] + v[1 * 3 + e] * g[1] + v[2 * 3 + e] * g[2]) / lambda;
    for (int k = 0; k < 3; ++k) x[k] += along * v[k * 3 + e];
  }
  return true;
}


// 점 (센서 qx, qy) 하나의 점 ↔ 선/면 잔차를 H · g 에 더한다 (법선 nx, ny 는 map 좌표 · 단위)
void accumulate(double nx, double ny, double r, double qx, double qy, double c, double s, std::array<double, 9>& h, std::array<double, 3>& g) {
  const double w = std::abs(r) < kHuber ? 1.0 : kHuber / std::abs(r);
  const std::array<double, 3> j{nx, ny, nx * (-s * qx - c * qy) + ny * (c * qx - s * qy)};
  for (int a = 0; a < 3; ++a) {
    g[a] += w * j[a] * r;
    for (int b = 0; b < 3; ++b) h[a * 3 + b] += w * j[a] * j[b];
  }
}

std::uint64_t voxel_key(int x, int y, int z) {
  return (static_cast<std::uint64_t>(static_cast<std::uint32_t>(x) & 0x1FFFFF) << 42) | (static_cast<std::uint64_t>(static_cast<std::uint32_t>(y) & 0x1FFFFF) << 21) |
         (static_cast<std::uint64_t>(static_cast<std::uint32_t>(z) & 0x1FFFFF));
}

}  // namespace

Pose2 refine_point_to_line(const std::vector<const ProbabilityGrid*>& grids, const std::vector<ScanPoints>& layers, const Pose2& start,
                           double radius, int iterations, double max_step) {
  Pose2 pose = start;
  for (int it = 0; it < iterations; ++it) {
    std::array<double, 9> h{};
    std::array<double, 3> g{};
    int used = 0;
    const double c = std::cos(pose[2]), s = std::sin(pose[2]);
    for (std::size_t l = 0; l < layers.size() && l < grids.size(); ++l) {
      const ProbabilityGrid& grid = *grids[l];
      const double res = grid.resolution();
      const int reach = std::max(1, static_cast<int>(std::lround(radius / res)));
      for (const auto& [qx, qy] : layers[l]) {
        const double px = pose[0] + c * qx - s * qy, py = pose[1] + s * qx + c * qy;
        // 둘레 벽 칸의 무게 중심 · 공분산 → 선 (큰 고유벡터) 과 법선
        double sw = 0, mx = 0, my = 0;
        std::vector<std::array<double, 3>> cells;
        for (int i = -reach; i <= reach; ++i)
          for (int j = -reach; j <= reach; ++j) {
            const double cx = std::floor(px / res + i) * res + res / 2, cy = std::floor(py / res + j) * res + res / 2;
            const double p = grid.probability_at(cx, cy);
            if (p < kWall || std::hypot(cx - px, cy - py) > radius) continue;
            cells.push_back({cx, cy, p});
            sw += p, mx += p * cx, my += p * cy;
          }
        if (cells.size() < 3) continue;
        mx /= sw, my /= sw;
        double sxx = 0, sxy = 0, syy = 0;
        for (const auto& [cx, cy, p] : cells) sxx += p * (cx - mx) * (cx - mx), sxy += p * (cx - mx) * (cy - my), syy += p * (cy - my) * (cy - my);
        const double angle = 0.5 * std::atan2(2 * sxy, sxx - syy);  // 선 방향
        const double l1 = 0.5 * (sxx + syy) + std::hypot(0.5 * (sxx - syy), sxy), l2 = 0.5 * (sxx + syy) - std::hypot(0.5 * (sxx - syy), sxy);
        if (l1 <= 0 || l2 / l1 > 0.3) continue;  // 선이 아니다 (덩어리 · 모서리)
        const double nx = -std::sin(angle), ny = std::cos(angle);
        const double r = nx * (px - mx) + ny * (py - my);
        accumulate(nx, ny, r, qx, qy, c, s, h, g);
        ++used;
      }
    }
    if (used < 10) return start;
    std::array<double, 3> step{};
    if (!solve_observable(h, g, step, 0.02)) return start;
    pose = {pose[0] + step[0], pose[1] + step[1], pose[2] + step[2]};
    if (std::hypot(step[0], step[1]) < 1e-4 && std::abs(step[2]) < 1e-4) break;
  }
  if (std::hypot(pose[0] - start[0], pose[1] - start[1]) > max_step || std::abs(pose[2] - start[2]) > max_step) return start;
  return pose;
}

void PointToLineRefiner::configure(srf_engine::Node& node, const std::string& slot) {
  ScanRefiner::configure(node, slot);
  radius_ = node.declare_parameter<double>(slot + ".line_radius", 0.15);
  max_step_ = node.declare_parameter<double>(slot + ".line_max_step", 0.1);
  iterations_ = node.declare_parameter<std::int64_t>(slot + ".line_iterations", 8);
}

Pose2 PointToLineRefiner::refine(const RefineInput& input, const Pose2& start) const {
  return refine_point_to_line(input.grids, input.layers, start, radius_.value(), static_cast<int>(iterations_.value()), max_step_.value());
}

}  // namespace srf_cartographer

namespace srf_cartographer {

std::vector<SurfaceNormal> vertical_surfaces(const SurfacePoints& surface, double voxel) {
  // 칸마다 평균 한 점 → 26 이웃으로 주성분 → 가장 작은 고유벡터 = 법선. 평평하고 (λ0/λ1 < 0.1) 법선이 수평 (벽 · 가구 옆면) 인 것만
  struct Cell { double x = 0, y = 0, z = 0; int n = 0; };
  std::unordered_map<std::uint64_t, Cell> cells;
  const auto index = [voxel](double v) { return static_cast<int>(std::floor(v / voxel)); };
  for (const auto& p : surface.points) {
    auto& cell = cells[voxel_key(index(p[0]), index(p[1]), index(p[2]))];
    cell.x += p[0], cell.y += p[1], cell.z += p[2], ++cell.n;
  }
  std::vector<SurfaceNormal> out;
  for (auto& [key, cell] : cells) cell.x /= cell.n, cell.y /= cell.n, cell.z /= cell.n;
  for (const auto& [key, cell] : cells) {
    const int ix = index(cell.x), iy = index(cell.y), iz = index(cell.z);
    std::vector<const Cell*> near;
    for (int i = -1; i <= 1; ++i)
      for (int j = -1; j <= 1; ++j)
        for (int k = -1; k <= 1; ++k)
          if (const auto it = cells.find(voxel_key(ix + i, iy + j, iz + k)); it != cells.end()) near.push_back(&it->second);
    if (near.size() < 6) continue;
    double mx = 0, my = 0, mz = 0;
    for (const auto* n : near) mx += n->x, my += n->y, mz += n->z;
    mx /= near.size(), my /= near.size(), mz /= near.size();
    std::array<double, 9> cov{};
    for (const auto* n : near) {
      const double d[3] = {n->x - mx, n->y - my, n->z - mz};
      for (int a = 0; a < 3; ++a)
        for (int b = 0; b < 3; ++b) cov[a * 3 + b] += d[a] * d[b];
    }
    std::array<double, 9> v{};
    eig3(cov, v);
    int e0 = 0, e1 = 1;  // 가장 작은 · 그다음
    std::array<int, 3> order{0, 1, 2};
    std::sort(order.begin(), order.end(), [&](int a, int b) { return cov[a * 3 + a] < cov[b * 3 + b]; });
    e0 = order[0], e1 = order[1];
    if (cov[e1 * 3 + e1] <= 0 || cov[e0 * 3 + e0] / cov[e1 * 3 + e1] > 0.1) continue;
    const double nx = v[0 * 3 + e0], ny = v[1 * 3 + e0], nz = v[2 * 3 + e0];
    const double flat = std::hypot(nx, ny);
    if (flat < 0.95) continue;  // 법선이 수평이 아니다 (바닥 · 책상 윗면 · 비스듬한 면)
    out.push_back({cell.x, cell.y, cell.z, nx / flat, ny / flat});
  }
  return out;
}

void PointToPlaneRefiner::configure(srf_engine::Node& node, const std::string& slot) {
  ScanRefiner::configure(node, slot);
  max_distance_ = node.declare_parameter<double>(slot + ".plane_max_distance", 0.15);
  max_step_ = node.declare_parameter<double>(slot + ".plane_max_step", 0.1);
}

void PointToPlaneRefiner::reset() {
  std::lock_guard<std::mutex> lock(mutex_);
  map_.clear();
}

void PointToPlaneRefiner::observe(const std::vector<SurfaceNormal>& planes, const Pose2& pose) {
  const double c = std::cos(pose[2]), s = std::sin(pose[2]), voxel = voxel_;
  std::lock_guard<std::mutex> lock(mutex_);
  // shortcut: 루프 닫힘으로 키프레임 자세가 바뀌어도 이 지도는 옮기지 않는다 (이미 쌓은 면 그대로), 오래 돌며 루프가 크게 닫히면 키프레임마다 따로 두고 다시 쌓는다
  for (const auto& p : planes) {
    const double x = pose[0] + c * p.x - s * p.y, y = pose[1] + s * p.x + c * p.y;
    const double nx = c * p.nx - s * p.ny, ny = s * p.nx + c * p.ny;
    auto& cell = map_[voxel_key(static_cast<int>(std::floor(x / voxel)), static_cast<int>(std::floor(y / voxel)), static_cast<int>(std::floor(p.z / voxel)))];
    const double k = cell.n < 20 ? 1.0 / (cell.n + 1) : 0.05;
    double ax = nx, ay = ny;
    if (cell.n > 0 && cell.nx * nx + cell.ny * ny < 0) ax = -nx, ay = -ny;  // 법선 방향 맞춰 평균
    cell.x += k * (x - cell.x), cell.y += k * (y - cell.y), cell.z += k * (p.z - cell.z);
    cell.nx += k * (ax - cell.nx), cell.ny += k * (ay - cell.ny);
    const double norm = std::hypot(cell.nx, cell.ny);
    if (norm > 1e-9) cell.nx /= norm, cell.ny /= norm;
    ++cell.n;
  }
}

Pose2 PointToPlaneRefiner::refine(const RefineInput& input, const Pose2& start) const {
  if (!input.planes || input.planes->empty()) return start;
  const auto& planes = *input.planes;
  const double voxel = voxel_, reach = max_distance_.value();
  std::lock_guard<std::mutex> lock(mutex_);
  if (map_.empty()) return start;
  Pose2 pose = start;
  for (int it = 0; it < 8; ++it) {
    std::array<double, 9> h{};
    std::array<double, 3> g{};
    int used = 0;
    const double c = std::cos(pose[2]), s = std::sin(pose[2]);
    for (const auto& p : planes) {
      const double px = pose[0] + c * p.x - s * p.y, py = pose[1] + s * p.x + c * p.y;
      const double nx = c * p.nx - s * p.ny, ny = s * p.nx + c * p.ny;
      const int ix = static_cast<int>(std::floor(px / voxel)), iy = static_cast<int>(std::floor(py / voxel)), iz = static_cast<int>(std::floor(p.z / voxel));
      const int r = std::max(1, static_cast<int>(std::ceil(reach / voxel)));
      const Plane* best = nullptr;
      double best_d = reach;
      for (int i = -r; i <= r; ++i)
        for (int j = -r; j <= r; ++j)
          for (int k = -1; k <= 1; ++k) {
            const auto found = map_.find(voxel_key(ix + i, iy + j, iz + k));
            if (found == map_.end() || std::abs(found->second.nx * nx + found->second.ny * ny) < 0.8) continue;  // 방향이 다른 면
            const double d = std::hypot(found->second.x - px, found->second.y - py);
            if (d < best_d) best_d = d, best = &found->second;
          }
      if (!best) continue;
      accumulate(best->nx, best->ny, best->nx * (px - best->x) + best->ny * (py - best->y), p.x, p.y, c, s, h, g);
      ++used;
    }
    if (used < 20) return start;
    std::array<double, 3> step{};
    if (!solve_observable(h, g, step, 0.02)) return start;
    pose = {pose[0] + step[0], pose[1] + step[1], pose[2] + step[2]};
    if (std::hypot(step[0], step[1]) < 1e-4 && std::abs(step[2]) < 1e-4) break;
  }
  if (std::hypot(pose[0] - start[0], pose[1] - start[1]) > max_step_.value() || std::abs(pose[2] - start[2]) > max_step_.value()) return start;
  return pose;
}

}  // namespace srf_cartographer
