#include "srf_cartographer/map_merge.hpp"

#include <algorithm>
#include <atomic>
#include <bit>
#include <cmath>
#include <complex>
#include <cstdint>
#include <map>
#include <mutex>
#include <numbers>
#include <set>
#include <stdexcept>
#include <thread>

#include "srf_cartographer/probability_grid.hpp"
#include "srf_engine/cloud_io.hpp"
#include "srf_engine/keyframe_cloud_io.hpp"
#include "srf_engine/math.hpp"
#include "srf_map/map_io.hpp"
#include "srf_map/nodes/map_marker_node.hpp"

namespace srf_cartographer {

using namespace srf_engine;

namespace {

// 받아들이는 문턱
constexpr double kMinOverlap = 10.0;    // m²
constexpr double kMinShare = 0.3;       // 작은 지도의 이만큼은 겹쳐야 한다: 다른 곳끼리도 귀퉁이 조금은 맞는다 (docs/map_merge_KO.md 의 표)
constexpr double kMinMatched = 5.0;     // m: 이보다 적게 맞으면 우연일 수 있다
constexpr double kMinAgreement = 0.7;
constexpr double kMaxRunnerUp = 0.8;

constexpr double kYawStep = 1.5 * std::numbers::pi / 180.0;
constexpr double kCoarseCell = 0.1;     // m: 넓은 탐색의 칸 (지도가 크면 두 배씩)
constexpr std::size_t kMaxFft = 1024;   // 한 변
constexpr double kSameShift = 0.5, kSameTurn = 10.0 * std::numbers::pi / 180.0;  // 이 안의 후보는 같은 자리로 친다
constexpr std::size_t kRefine = 40;     // 다듬을 후보 수
constexpr double kNear = 0.10, kFar = 0.20;  // m: 벽끼리 이 안이면 맞다 · 이보다 멀면 모순

enum : std::uint8_t { kUnknown, kFree, kSolid, kWall };

// 칸 넷 (모름 · 빈 칸 · 막힌 속 · 벽) 과 가장 가까운 벽까지의 거리. 벽 = 막힌 칸 가운데 빈 칸에 닿은 겉면만: 속까지 세면 바닥이 통째로 막힌 지도는 어디에 놓아도 맞는다
struct Cells {
  int width = 0, height = 0;
  double res = 0.05, x0 = 0.0, y0 = 0.0;
  std::vector<std::uint8_t> kind;
  std::vector<float> wall_distance;  // m, kFar 넘으면 아주 큼
  std::vector<std::array<double, 2>> walls;  // 벽 칸의 가운데

  [[nodiscard]] long index(double x, double y) const {
    const int i = static_cast<int>(std::floor((x - x0) / res)), j = static_cast<int>(std::floor((y - y0) / res));
    return i < 0 || j < 0 || i >= width || j >= height ? -1 : static_cast<long>(j) * width + i;
  }
};

Cells read_cells(const msgs::OccupancyGrid& grid) {
  Cells c;
  c.width = static_cast<int>(grid.info.width), c.height = static_cast<int>(grid.info.height);
  c.res = grid.info.resolution, c.x0 = grid.info.origin.position.x, c.y0 = grid.info.origin.position.y;
  c.kind.resize(grid.data.size(), kUnknown), c.wall_distance.assign(grid.data.size(), 1e9F);
  for (std::size_t at = 0; at < grid.data.size(); ++at) {
    const int value = grid.data[at];
    c.kind[at] = value < 0 ? kUnknown : value >= 65 ? kSolid : value < 25 ? kFree : kUnknown;
  }
  const auto free = [&c](int x, int y) { return x >= 0 && y >= 0 && x < c.width && y < c.height && c.kind[static_cast<std::size_t>(y) * c.width + x] == kFree; };
  const auto alone = [&grid, &c](int x, int y) {  // 둘레 여덟 칸에 막힌 칸이 둘도 없다: 벽이 아니라 점 잡음
    int blocked = -1;
    for (int j = std::max(0, y - 1); j <= std::min(c.height - 1, y + 1); ++j)
      for (int i = std::max(0, x - 1); i <= std::min(c.width - 1, x + 1); ++i) blocked += grid.data[static_cast<std::size_t>(j) * c.width + i] >= 65 ? 1 : 0;
    return blocked < 2;
  };
  const int reach = static_cast<int>(std::ceil(kFar / c.res));
  for (int y = 0; y < c.height; ++y)
    for (int x = 0; x < c.width; ++x) {
      const std::size_t at = static_cast<std::size_t>(y) * c.width + x;
      if (c.kind[at] != kSolid || !(free(x - 1, y) || free(x + 1, y) || free(x, y - 1) || free(x, y + 1)) || alone(x, y)) continue;
      c.kind[at] = kWall;
      c.walls.push_back({c.x0 + (x + 0.5) * c.res, c.y0 + (y + 0.5) * c.res});
      for (int j = std::max(0, y - reach); j <= std::min(c.height - 1, y + reach); ++j)
        for (int i = std::max(0, x - reach); i <= std::min(c.width - 1, x + reach); ++i) {
          auto& d = c.wall_distance[static_cast<std::size_t>(j) * c.width + i];
          d = std::min(d, static_cast<float>(std::hypot(i - x, j - y) * c.res));
        }
    }
  return c;
}

std::array<double, 2> move(const Pose2& p, double c, double s, const std::array<double, 2>& at) { return {p[0] + c * at[0] - s * at[1], p[1] + s * at[0] + c * at[1]}; }

struct Fit {
  Pose2 pose{0.0, 0.0, 0.0};
  double score = 0.0;  // 맞는 벽 − 모순 (칸)
  double matched = 0.0, against = 0.0, offset = 0.0;
  std::array<double, 2> center{};  // 맞는 벽의 가운데 (target 좌표): 두 후보가 같은 자리인지 여기서 잰다
};

// from 의 벽이 to 의 어디에 떨어지나
void count_walls(const Cells& from, const Cells& to, const Pose2& to_from, Fit& fit, bool center) {
  const double c = std::cos(to_from[2]), s = std::sin(to_from[2]);
  double x = 0.0, y = 0.0, matched = 0.0;
  for (const auto& wall : from.walls) {
    const auto at = move(to_from, c, s, wall);
    const long i = to.index(at[0], at[1]);
    if (i < 0 || to.kind[static_cast<std::size_t>(i)] == kUnknown) continue;
    const double d = to.wall_distance[static_cast<std::size_t>(i)];
    if (d <= kNear + 1e-6) matched += 1.0, fit.offset += d, x += at[0], y += at[1];
    else if (d > kFar && to.kind[static_cast<std::size_t>(i)] == kFree) fit.against += 1.0;  // 막힌 속은 모순이 아니다: 벽의 두께는 지도마다 다르게 찍힌다
  }
  fit.matched += matched;
  if (center && matched > 0.0) fit.center = {x / matched, y / matched};
}

Fit evaluate(const Cells& target, const Cells& source, const Pose2& pose) {
  Fit fit;
  fit.pose = pose;
  count_walls(source, target, pose, fit, true);
  count_walls(target, source, inverse(pose), fit, false);
  if (fit.matched > 0.0) fit.offset /= fit.matched;
  fit.score = fit.matched - fit.against;
  return fit;
}

// b 가 a 와 같은 자리인가: a 의 맞는 벽 가운데가 두 자세로 얼마나 다른 곳에 가나
bool same_place(const Fit& a, const Fit& b) {
  const Pose2 back = compose(b.pose, inverse(a.pose));
  const auto at = move(back, std::cos(back[2]), std::sin(back[2]), a.center);
  return std::abs(wrap_angle(back[2])) < kSameTurn && std::hypot(at[0] - a.center[0], at[1] - a.center[1]) < kSameShift;
}

// ── 넓은 탐색 ──
using Complex = std::complex<float>;

class Fft2 {
 public:
  explicit Fft2(std::size_t n) : n_(n), twiddle_(n / 2), reversed_(n) {
    const int bits = std::countr_zero(n);
    for (std::size_t i = 0; i < n / 2; ++i) twiddle_[i] = std::polar(1.0F, static_cast<float>(-2.0 * std::numbers::pi * static_cast<double>(i) / static_cast<double>(n)));
    for (std::size_t i = 0; i < n; ++i)
      for (int b = 0; b < bits; ++b) reversed_[i] |= ((i >> b) & 1U) << (bits - 1 - b);
  }
  // 제자리에서 (n × n). 되돌리기는 n² 배 크게 나온다
  void run(std::vector<Complex>& a, bool back) const {
    if (back)
      for (auto& v : a) v = std::conj(v);
    for (int pass = 0; pass < 2; ++pass) {  // 줄마다 → 눕혀서 줄마다 → 되눕힌다
      for (std::size_t y = 0; y < n_; ++y) line(a.data() + y * n_);
      for (std::size_t by = 0; by < n_; by += 16)  // 토막으로: 한 줄씩 눕히면 캐시를 매번 놓친다
        for (std::size_t bx = by; bx < n_; bx += 16)
          for (std::size_t y = by; y < std::min(n_, by + 16); ++y)
            for (std::size_t x = std::max(bx, y + 1); x < std::min(n_, bx + 16); ++x) std::swap(a[y * n_ + x], a[x * n_ + y]);
    }
    if (back)
      for (auto& v : a) v = std::conj(v);
  }

 private:
  void line(Complex* a) const {
    for (std::size_t i = 0; i < n_; ++i)
      if (i < reversed_[i]) std::swap(a[i], a[reversed_[i]]);
    for (std::size_t half = 1; half < n_; half *= 2)
      for (std::size_t start = 0; start < n_; start += 2 * half)
        for (std::size_t k = 0; k < half; ++k) {
          const Complex w = twiddle_[k * (n_ / (2 * half))], v = a[start + half + k];
          const Complex t{w.real() * v.real() - w.imag() * v.imag(), w.real() * v.imag() + w.imag() * v.real()};
          a[start + half + k] = a[start + k] - t, a[start + k] += t;
        }
  }
  std::size_t n_;
  std::vector<Complex> twiddle_;
  std::vector<std::size_t> reversed_;
};

struct Peak {
  double score = 0.0;
  Pose2 pose{0.0, 0.0, 0.0};
};

std::size_t worker_count() { return std::max(1U, std::thread::hardware_concurrency() / 2); }  // 코어의 절반: 로봇에서는 주행 · SLAM 이 먼저다

// 1.5° 마다 모든 옮김의 (맞는 벽 − 모순) 을 세어 나은 자리들. 그만두면 빈 목록
std::vector<Peak> search_everywhere(const Cells& target, const Cells& source, const std::function<bool(double)>& proceed) {
  const double span = std::max(target.width, target.height) * target.res + std::hypot(source.width, source.height) * source.res;
  double cell = std::max(kCoarseCell, target.res);
  while (span / cell + 4.0 > static_cast<double>(kMaxFft)) cell *= 2.0;
  const std::size_t n = std::bit_ceil(static_cast<std::size_t>(span / cell) + 4);
  const Fft2 fft(n);
  const double cx = source.x0 + 0.5 * source.width * source.res, cy = source.y0 + 0.5 * source.height * source.res;  // 여기를 축으로 돌린다
  const double radius = 0.5 * std::hypot(source.width, source.height) * source.res;

  // 굵은 칸: 벽이 하나라도 있으면 벽, 아니면 빈 칸이 있으면 빈 칸
  const auto coarse = [&](const Cells& cells, const auto& place) {
    std::vector<std::uint8_t> out(n * n, kUnknown);
    for (int y = 0; y < cells.height; ++y)
      for (int x = 0; x < cells.width; ++x) {
        const auto kind = cells.kind[static_cast<std::size_t>(y) * cells.width + x];
        if (kind == kUnknown) continue;
        const std::array<double, 2> at = place(cells.x0 + (x + 0.5) * cells.res, cells.y0 + (y + 0.5) * cells.res);
        auto& cell_kind = out[static_cast<std::size_t>(at[1] / cell) * n + static_cast<std::size_t>(at[0] / cell)];
        cell_kind = std::max(cell_kind, kind);
      }
    return out;
  };
  // 벽에 붙은 칸 · 벽에서 떨어진 빈 칸
  const auto beside_wall = [&](const std::vector<std::uint8_t>& kinds, std::size_t x, std::size_t y) {
    for (std::size_t j = y == 0 ? 0 : y - 1; j <= std::min(n - 1, y + 1); ++j)
      for (std::size_t i = x == 0 ? 0 : x - 1; i <= std::min(n - 1, x + 1); ++i)
        if (kinds[j * n + i] == kWall) return true;
    return false;
  };
  const auto kinds = coarse(target, [&](double x, double y) { return std::array<double, 2>{x - target.x0, y - target.y0}; });
  // score(t) = Σ source벽(p)·reward(p+t) − Σ source빈칸(p)·target벽(p+t),  reward = 벽 1 · 벽 옆 0.6 · 떨어진 빈 칸 −1
  std::vector<Complex> reward(n * n), target_wall(n * n);
  for (std::size_t y = 0; y < n; ++y)
    for (std::size_t x = 0; x < n; ++x) {
      const std::size_t i = y * n + x;
      reward[i] = kinds[i] == kWall ? 1.0F : beside_wall(kinds, x, y) ? 0.6F : kinds[i] == kFree ? -1.0F : 0.0F;
      target_wall[i] = kinds[i] == kWall ? 1.0F : 0.0F;
    }
  fft.run(reward, false), fft.run(target_wall, false);

  const int turns = static_cast<int>(std::lround(2.0 * std::numbers::pi / kYawStep));
  std::vector<Peak> peaks;
  std::mutex mutex;
  std::atomic<int> next{0}, done{0};
  std::atomic<bool> stop{false};
  const auto work = [&](bool reports) {
    std::vector<Complex> both(n * n), sum(n * n);  // 실수부 = 벽, 허수부 = 벽에서 떨어진 빈 칸: 둘을 한 번에 바꾼다
    std::vector<float> score(n * n);
    for (int turn = 0; !stop && (turn = next++) < turns;) {
      const double yaw = turn * kYawStep, c = std::cos(yaw), s = std::sin(yaw);
      const auto turned = coarse(source, [&](double x, double y) { return std::array<double, 2>{radius + c * (x - cx) - s * (y - cy), radius + s * (x - cx) + c * (y - cy)}; });
      for (std::size_t y = 0; y < n; ++y)
        for (std::size_t x = 0; x < n; ++x) {
          const std::size_t i = y * n + x;
          both[i] = {turned[i] == kWall ? 1.0F : 0.0F, turned[i] == kFree && !beside_wall(turned, x, y) ? 1.0F : 0.0F};
        }
      fft.run(both, false);
      for (std::size_t y = 0; y < n; ++y)
        for (std::size_t x = 0; x < n; ++x) {
          const Complex here = std::conj(both[y * n + x]), there = both[((n - y) % n) * n + (n - x) % n];
          const Complex wall = 0.5F * (here + there), bare = Complex{0.0F, -0.5F} * (there - here);  // 저마다의 변환의 켤레
          sum[y * n + x] = wall * reward[y * n + x] - bare * target_wall[y * n + x];
        }
      fft.run(sum, true);
      for (std::size_t i = 0; i < n * n; ++i) score[i] = sum[i].real() / static_cast<float>(n * n);
      // 봉우리 여섯: 가장 큰 것을 뽑고 둘레를 지운다
      const auto wrapped = [&](std::size_t v) { return v < n / 2 + n / 4 ? static_cast<double>(v) : static_cast<double>(v) - static_cast<double>(n); };
      const long clear = std::lround(kSameShift / cell);
      std::vector<Peak> mine;
      for (int k = 0; k < 6; ++k) {
        const std::size_t best = static_cast<std::size_t>(std::max_element(score.begin(), score.end()) - score.begin());
        if (score[best] <= 0.0F) break;
        const std::size_t bx = best % n, by = best / n;
        const double tx = wrapped(bx) * cell + target.x0 + radius, ty = wrapped(by) * cell + target.y0 + radius;  // source 가운데가 가는 곳
        mine.push_back({score[best], {tx - (c * cx - s * cy), ty - (s * cx + c * cy), wrap_angle(yaw)}});
        for (long j = -clear; j <= clear; ++j)
          for (long i = -clear; i <= clear; ++i)
            score[((by + n + static_cast<std::size_t>(j)) % n) * n + (bx + n + static_cast<std::size_t>(i)) % n] = 0.0F;
      }
      {
        const std::lock_guard lock(mutex);
        peaks.insert(peaks.end(), mine.begin(), mine.end());
      }
      ++done;
      if (reports && proceed && !proceed(static_cast<double>(done) / turns)) stop = true;
    }
  };
  std::vector<std::thread> threads;
  for (std::size_t i = 1; i < worker_count(); ++i) threads.emplace_back(work, false);
  work(true);
  for (auto& t : threads) t.join();
  if (stop) return {};
  std::sort(peaks.begin(), peaks.end(), [](const Peak& a, const Peak& b) { return a.score != b.score ? a.score > b.score : a.pose < b.pose; });  // 스레드 차례와 상관없이 같은 답
  return peaks;
}

// ── 파일 ──
msgs::Transform lift(const Pose2& p) {
  msgs::Transform t;
  t.translation = {p[0], p[1], 0.0}, t.rotation = math::from_yaw(p[2]);
  return t;
}

bool plain_name(const std::string& name) {  // map_catalog 의 이름 규칙
  return !name.empty() && name != "." && name != ".." && name.find('/') == std::string::npos && name.find('\\') == std::string::npos &&
         std::none_of(name.begin(), name.end(), [](unsigned char c) { return c < 0x20; });
}

struct Surface {
  std::vector<std::array<float, 3>> points, vertices;
  std::vector<std::array<std::uint8_t, 3>> colors, vertex_colors;
  PlyMesh mesh;  // vertices 의 번호
};

bool read_surface(const std::string& path, Surface& out) {
  std::vector<std::array<float, 3>> all;
  std::vector<std::array<std::uint8_t, 3>> all_colors;
  if (!read_ply(path, out.points, out.colors) || !read_ply(path, all, all_colors, &out.mesh)) return false;
  std::vector<std::uint32_t> moved(all.size(), UINT32_MAX);  // 면이 쓰는 꼭짓점만
  for (auto& triangle : out.mesh.triangles)
    for (auto& at : triangle) {
      if (moved[at] == UINT32_MAX) moved[at] = static_cast<std::uint32_t>(out.vertices.size()), out.vertices.push_back(all[at]), out.vertex_colors.push_back(all_colors[at]);
      at = moved[at];
    }
  return true;
}

void transform(std::vector<std::array<float, 3>>& points, const Pose2& p) {
  const double c = std::cos(p[2]), s = std::sin(p[2]);
  for (auto& q : points) q = {static_cast<float>(p[0] + c * q[0] - s * q[1]), static_cast<float>(p[1] + s * q[0] + c * q[1]), q[2]};
}

void append(Surface& to, const Surface& from) {
  const auto base = static_cast<std::uint32_t>(to.vertices.size());
  to.points.insert(to.points.end(), from.points.begin(), from.points.end()), to.colors.insert(to.colors.end(), from.colors.begin(), from.colors.end());
  to.vertices.insert(to.vertices.end(), from.vertices.begin(), from.vertices.end()), to.vertex_colors.insert(to.vertex_colors.end(), from.vertex_colors.begin(), from.vertex_colors.end());
  auto moved = from.mesh.triangles;
  for (auto& triangle : moved)
    for (auto& at : triangle) at += base;
  const auto seen = moved.end() - static_cast<std::ptrdiff_t>(from.mesh.filled);  // 채운 면은 끝에 모은다
  to.mesh.triangles.insert(to.mesh.triangles.end() - static_cast<std::ptrdiff_t>(to.mesh.filled), moved.begin(), seen);
  to.mesh.triangles.insert(to.mesh.triangles.end(), seen, moved.end());
  to.mesh.filled += from.mesh.filled;
  if (to.mesh.fill != from.mesh.fill) to.mesh.fill.clear();  // 서로 다르게 채웠다: 모른다고 적는다
}

double median(std::vector<double>& v) {
  std::nth_element(v.begin(), v.begin() + static_cast<std::ptrdiff_t>(v.size() / 2), v.end());
  return v[v.size() / 2];
}

// 0.25 m 칸마다 바닥 (|z| < 0.15 m) 높이의 가운데값
std::map<std::pair<int, int>, double> floor_heights(const std::vector<std::array<float, 3>>& points) {
  std::map<std::pair<int, int>, std::vector<double>> cells;
  for (const auto& p : points)
    if (std::abs(p[2]) < 0.15F) cells[{static_cast<int>(std::floor(p[0] / 0.25)), static_cast<int>(std::floor(p[1] / 0.25))}].push_back(p[2]);
  std::map<std::pair<int, int>, double> out;
  for (auto& [at, z] : cells)
    if (z.size() >= 10) out[at] = median(z);
  return out;
}

void add_markers(msgs::MapMarkers& to, msgs::MapMarkers from, const Pose2& pose, const std::string& map, bool first) {
  const auto t = lift(pose);
  std::set<std::string> names;
  for (const auto& m : to.markers) names.insert(m.name);
  for (const auto& z : to.zones) names.insert(z.name);
  const auto own_name = [&](std::string& name) {
    const std::string base = name;
    if (names.contains(name)) name = base + " (" + map + ")";
    for (int i = 2; !names.insert(name).second; ++i) name = base + " (" + map + " " + std::to_string(i) + ")";
  };
  const auto place = [&](msgs::Pose& p) { p.position = math::apply(t, p.position), p.orientation = math::multiply(t.rotation, p.orientation); };
  for (auto& m : from.markers) {
    if (!first && srf_map::marker_property(m.properties, "role") == "start") continue;  // 출발 자리는 하나: 첫 지도의 것
    own_name(m.name), place(m.pose), to.markers.push_back(std::move(m));
  }
  for (auto& z : from.zones) {
    own_name(z.name), place(z.pose);
    for (auto& p : z.polygon) p = math::apply(t, p);
    to.zones.push_back(std::move(z));
  }
}

}  // namespace

MapAlignment align_maps(const msgs::OccupancyGrid& target_grid, const msgs::OccupancyGrid& source_grid, const std::function<bool(double)>& proceed) {
  MapAlignment out;
  if (std::abs(target_grid.info.resolution - source_grid.info.resolution) > 1e-6) {
    out.reason = "the maps have different cell sizes";
    return out;
  }
  const Cells target = read_cells(target_grid), source = read_cells(source_grid);
  const double res = target.res;
  if (target.walls.empty() || source.walls.empty()) {
    out.reason = "a map has no walls";
    return out;
  }
  const auto peaks = search_everywhere(target, source, proceed);
  if (proceed && !proceed(1.0)) {
    out.reason = "cancelled";
    return out;
  }
  // 나은 자리부터 서로 다른 kRefine 개를 다듬는다
  const ProbabilityGrid field = ProbabilityGrid::from_message(target_grid);
  std::vector<Fit> rough, fits;
  for (const auto& peak : peaks) {
    if (rough.size() >= kRefine) break;
    const Fit fit = evaluate(target, source, peak.pose);
    if (fit.matched > 0.0 && std::none_of(rough.begin(), rough.end(), [&](const Fit& f) { return same_place(f, fit); })) rough.push_back(fit);
  }
  for (Fit fit : rough) {
    for (const double window : {0.2, 0.05}) {
      ScanPoints points;  // target 이 아는 곳에 떨어지는 벽만
      const double c = std::cos(fit.pose[2]), s = std::sin(fit.pose[2]);
      for (const auto& wall : source.walls) {
        const auto at = move(fit.pose, c, s, wall);
        if (const long i = target.index(at[0], at[1]); i >= 0 && target.kind[static_cast<std::size_t>(i)] != kUnknown) points.emplace_back(at[0] - fit.center[0], at[1] - fit.center[1]);
      }
      if (points.empty()) break;
      // 맞는 벽의 가운데를 축으로: 돌림과 옮김이 서로 안 얽힌다
      const Pose2 pivot{fit.center[0], fit.center[1], 0.0};
      const auto [found, unused] = match(field, points, pivot, window, 0.2 * window);
      (void)unused;
      fit = evaluate(target, source, compose(compose(found, inverse(pivot)), fit.pose));
      if (fit.matched <= 0.0) break;
    }
    if (fit.matched > 0.0) fits.push_back(fit);
  }
  std::sort(fits.begin(), fits.end(), [](const Fit& a, const Fit& b) { return a.score > b.score; });
  if (fits.empty() || fits[0].score <= 0.0) {
    out.reason = "no place where the two maps agree";
    return out;
  }
  const Fit& best = fits[0];
  out.target_from_source = best.pose;
  out.matched_m = 0.5 * best.matched * res;
  out.agreement = best.matched / (best.matched + best.against);
  out.wall_offset_m = best.offset;
  for (const auto& fit : fits)
    if (!same_place(best, fit)) {
      out.runner_up = std::max(0.0, fit.score / best.score);
      break;
    }
  const Pose2 back = inverse(best.pose);
  const double c = std::cos(back[2]), s = std::sin(back[2]);
  for (int y = 0; y < target.height; ++y)
    for (int x = 0; x < target.width; ++x) {
      if (target.kind[static_cast<std::size_t>(y) * target.width + x] == kUnknown) continue;
      const auto at = move(back, c, s, {target.x0 + (x + 0.5) * res, target.y0 + (y + 0.5) * res});
      if (const long i = source.index(at[0], at[1]); i >= 0 && source.kind[static_cast<std::size_t>(i)] != kUnknown) out.overlap_m2 += res * res;
    }
  const auto known_m2 = [res](const Cells& cells) { return res * res * static_cast<double>(cells.kind.size() - static_cast<std::size_t>(std::count(cells.kind.begin(), cells.kind.end(), kUnknown))); };
  out.target_share = out.overlap_m2 / known_m2(target), out.source_share = out.overlap_m2 / known_m2(source);
  if (out.overlap_m2 < kMinOverlap) out.reason = "the maps overlap too little: at least 10 m² must be shared";
  else if (std::max(out.target_share, out.source_share) < kMinShare) out.reason = "the maps overlap too little: about a third of the smaller map must be shared";
  else if (out.matched_m < kMinMatched) out.reason = "too few walls in common";
  else if (out.agreement < kMinAgreement) out.reason = "the walls contradict each other: these look like different places";
  else if (out.runner_up > kMaxRunnerUp) out.reason = "ambiguous: another placement fits almost as well";
  else out.ok = true;
  return out;
}

msgs::OccupancyGrid merge_grids(const msgs::OccupancyGrid& target, const msgs::OccupancyGrid& source, const Pose2& target_from_source) {
  const double res = target.info.resolution, sres = source.info.resolution;
  const double x0 = target.info.origin.position.x, y0 = target.info.origin.position.y, sx0 = source.info.origin.position.x, sy0 = source.info.origin.position.y;
  const int width = static_cast<int>(target.info.width), height = static_cast<int>(target.info.height), swidth = static_cast<int>(source.info.width), sheight = static_cast<int>(source.info.height);
  int low_x = 0, low_y = 0, high_x = width, high_y = height;  // target 칸 번호로
  const double c = std::cos(target_from_source[2]), s = std::sin(target_from_source[2]);
  for (const double x : {sx0, sx0 + swidth * sres})
    for (const double y : {sy0, sy0 + sheight * sres}) {
      const auto at = move(target_from_source, c, s, {x, y});
      low_x = std::min(low_x, static_cast<int>(std::floor((at[0] - x0) / res))), high_x = std::max(high_x, static_cast<int>(std::ceil((at[0] - x0) / res)));
      low_y = std::min(low_y, static_cast<int>(std::floor((at[1] - y0) / res))), high_y = std::max(high_y, static_cast<int>(std::ceil((at[1] - y0) / res)));
    }
  msgs::OccupancyGrid out;
  out.header = target.header, out.info = target.info;
  out.info.width = static_cast<std::uint32_t>(high_x - low_x), out.info.height = static_cast<std::uint32_t>(high_y - low_y);
  out.info.origin.position.x = x0 + low_x * res, out.info.origin.position.y = y0 + low_y * res;
  out.data.assign(static_cast<std::size_t>(out.info.width) * out.info.height, -1);
  // 새 칸마다 거꾸로 옮겨 source 의 칸을 읽는다: 돌려도 벽에 구멍이 안 난다
  const Pose2 back = inverse(target_from_source);
  const double bc = std::cos(back[2]), bs = std::sin(back[2]);
  for (int y = low_y; y < high_y; ++y)
    for (int x = low_x; x < high_x; ++x) {
      std::int8_t value = x >= 0 && y >= 0 && x < width && y < height ? target.data[static_cast<std::size_t>(y) * width + x] : std::int8_t{-1};
      const auto at = move(back, bc, bs, {x0 + (x + 0.5) * res, y0 + (y + 0.5) * res});
      const int i = static_cast<int>(std::floor((at[0] - sx0) / sres)), j = static_cast<int>(std::floor((at[1] - sy0) / sres));
      if (i >= 0 && j >= 0 && i < swidth && j < sheight) value = std::max(value, source.data[static_cast<std::size_t>(j) * swidth + i]);  // 모름 −1 < 빈 칸 0 < 벽 100
      out.data[static_cast<std::size_t>(y - low_y) * out.info.width + static_cast<std::size_t>(x - low_x)] = value;
    }
  return out;
}

MapMergeResult merge_maps(const std::filesystem::path& directory, const std::vector<std::string>& maps, const std::string& name, const std::function<bool(double, const std::string&)>& proceed) {
  namespace fs = std::filesystem;
  MapMergeResult out;
  const auto fail = [&](std::string why) {
    out.ok = false, out.reason = std::move(why);
    return out;
  };
  if (!plain_name(name)) return fail("not a map name: '" + name + "'");
  if (maps.size() < 2) return fail("choose two or more maps");
  if (std::set<std::string>(maps.begin(), maps.end()).size() != maps.size()) return fail("the same map is chosen twice");
  for (const auto& map : maps)
    if (!plain_name(map) || !fs::exists(directory / map / "map.yaml")) return fail("map not found: '" + map + "'");
  if (fs::exists(directory / name)) return fail("a map named '" + name + "' already exists");

  const auto say = [&](double part, const std::string& text) { return !proceed || proceed(part, text); };
  const fs::path holding = directory / ".merging", folder = holding / name;
  try {
    // 맞추기: 첫 지도에서 시작해, 지금까지 합친 것에 맞는 지도를 차례로 얹는다 (A–B–C 처럼 가운데를 거쳐야만 닿는 것도 된다)
    std::vector<msgs::OccupancyGrid> grids;
    for (const auto& map : maps) grids.push_back(srf_map::load_map((directory / map / "map.yaml").string()));
    auto merged = grids[0];
    out.maps.push_back({maps[0], {}});
    std::vector<std::size_t> order{0}, waiting;
    for (std::size_t i = 1; i < maps.size(); ++i) waiting.push_back(i);
    while (!waiting.empty()) {
      bool placed = false;
      MapMergeResult::Map failed;
      for (std::size_t k = 0; k < waiting.size() && !placed; ++k) {
        const std::size_t i = waiting[k];
        const double base = 0.8 * static_cast<double>(order.size() - 1) / static_cast<double>(maps.size() - 1), share = 0.8 / static_cast<double>(maps.size() - 1);
        MapMergeResult::Map map{maps[i], align_maps(merged, grids[i], [&](double part) { return say(base + share * part, "aligning " + maps[i]); })};
        if (map.alignment.reason == "cancelled") return fail("cancelled");
        if (!map.alignment.ok) {
          if (k == 0) failed = std::move(map);
          continue;
        }
        merged = merge_grids(merged, grids[i], map.alignment.target_from_source);
        out.maps.push_back(std::move(map));
        order.push_back(i), waiting.erase(waiting.begin() + static_cast<std::ptrdiff_t>(k));
        placed = true;
      }
      if (!placed) {
        out.maps.push_back(failed);
        return fail("cannot place '" + failed.name + "': " + failed.alignment.reason);
      }
    }

    fs::remove_all(folder);  // 앞서 꺼진 합치기가 남긴 것 (이 폴더는 여기서만 쓴다)
    fs::create_directories(folder);
    struct Cleanup {
      fs::path folder, holding;
      ~Cleanup() {
        std::error_code ignored;
        fs::remove_all(folder, ignored), fs::remove(holding, ignored);  // holding 은 비었을 때만 지워진다
      }
    } cleanup{folder, holding};

    // 모든 지도에 있을 때만 합친다: 반쪽 3D 를 온전한 것으로 보이게 하지 않는다
    const auto everywhere = [&](const std::string& file) {
      std::string missing;
      for (const auto& map : maps)
        if (!fs::exists(directory / map / file)) missing += (missing.empty() ? "" : ", ") + map;
      if (missing.empty()) return true;
      if (std::any_of(maps.begin(), maps.end(), [&](const auto& map) { return fs::exists(directory / map / file); })) out.left_out.push_back(file + ": not in " + missing);
      return false;
    };

    if (everywhere("surface.ply")) {
      Surface all;
      std::map<std::pair<int, int>, double> floor;
      bool readable = true;
      for (std::size_t k = 0; k < order.size() && readable; ++k) {
        if (!say(0.8 + 0.1 * static_cast<double>(k) / static_cast<double>(order.size()), "surface.ply")) return fail("cancelled");
        Surface one;
        if (!read_surface((directory / maps[order[k]] / "surface.ply").string(), one)) {
          out.left_out.push_back("surface.ply: cannot read the one of " + maps[order[k]]), readable = false;
          break;
        }
        transform(one.points, out.maps[k].alignment.target_from_source), transform(one.vertices, out.maps[k].alignment.target_from_source);
        const auto heights = floor_heights(one.points);
        std::vector<double> gaps;
        for (const auto& [at, z] : heights)
          if (const auto before = floor.find(at); before != floor.end()) gaps.push_back(z - before->second);
        if (gaps.size() >= 10) out.maps[k].floor_known = true, out.maps[k].floor_offset_m = median(gaps);
        floor.insert(heights.begin(), heights.end());
        if (k == 0) all = std::move(one);
        else append(all, one);
      }
      if (readable) {
        const std::size_t vertices = all.vertices.size();
        for (auto& triangle : all.mesh.triangles)
          for (auto& at : triangle) at += static_cast<std::uint32_t>(all.points.size());
        all.points.insert(all.points.end(), all.vertices.begin(), all.vertices.end()), all.colors.insert(all.colors.end(), all.vertex_colors.begin(), all.vertex_colors.end());
        if (!write_ply((folder / "surface.ply").string(), make_cloud(all.points, all.colors, "map", 0.0), all.mesh, vertices)) return fail("cannot write surface.ply (is the disk full?)");
        out.files.push_back("surface.ply");
      }
    }
    if (everywhere(KEYFRAME_CLOUDS_FILE_NAME)) {
      std::vector<PackedKeyframeCloud> clouds;
      for (std::size_t k = 0; k < order.size(); ++k) {
        const auto t = lift(out.maps[k].alignment.target_from_source);
        const bool finished = read_keyframe_clouds((directory / maps[order[k]] / KEYFRAME_CLOUDS_FILE_NAME).string(), [&](KeyframeCloud&& cloud, std::size_t) {
          cloud.map_from_sensor = math::compose(t, cloud.map_from_sensor);
          clouds.push_back(pack_keyframe_cloud(cloud));
          return say(0.9 + 0.09 * static_cast<double>(k) / static_cast<double>(order.size()), KEYFRAME_CLOUDS_FILE_NAME);
        });
        if (!finished) return fail("cancelled");
      }
      if (!write_keyframe_clouds((folder / KEYFRAME_CLOUDS_FILE_NAME).string(), clouds)) return fail("cannot write keyframe_clouds.bin (is the disk full?)");
      out.files.push_back(KEYFRAME_CLOUDS_FILE_NAME);
    }
    msgs::MapMarkers markers;
    for (std::size_t k = 0; k < order.size(); ++k)
      if (const auto file = directory / maps[order[k]] / "markers.yaml"; fs::exists(file)) add_markers(markers, srf_map::load_markers(file.string()), out.maps[k].alignment.target_from_source, maps[order[k]], k == 0);
    if (!markers.markers.empty() || !markers.zones.empty()) srf_map::save_markers(markers, (folder / "markers.yaml").string()), out.files.push_back("markers.yaml");
    for (const auto& [file, why] : std::vector<std::pair<std::string, std::string>>{{"slam_state.bin", "camera landmarks are not merged, so the camera cannot find its place in the new map by itself"}, {"splats.ply", "splats are not merged"}})
      if (std::any_of(maps.begin(), maps.end(), [&, f = file](const auto& map) { return fs::exists(directory / map / f); })) out.left_out.push_back(file + ": " + why);

    if (!say(0.99, "map.yaml")) return fail("cancelled");
    srf_map::save_map(merged, (folder / "map").string());
    out.files.insert(out.files.begin(), {"map.yaml", "map.pgm"});
    if (fs::exists(directory / name)) return fail("a map named '" + name + "' already exists");  // 그 사이에 생겼다
    fs::rename(folder, directory / name);
  } catch (const std::exception& error) {
    return fail(error.what());
  }
  out.ok = true;
  return out;
}

}  // namespace srf_cartographer
