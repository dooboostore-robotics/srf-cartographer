#include "srf_cartographer/visual_odometry.hpp"

#include <algorithm>
#include <bit>
#include <cmath>
#include <fstream>

#include "srf_engine/cloud_io.hpp"
#include "srf_engine/math.hpp"

namespace srf_cartographer {
namespace {

constexpr int kBorder = 9;       // 무늬가 둘레 ±8 px 를 읽는다
constexpr int kMaxHamming = 70;  // 256 비트 중 이보다 많이 다르면 짝이 아니다
constexpr int kCircle[16][2] = {{0, -3}, {1, -3}, {2, -2}, {3, -1}, {3, 0}, {3, 1}, {2, 2}, {1, 3},
                                {0, 3}, {-1, 3}, {-2, 2}, {-3, 1}, {-3, 0}, {-3, -1}, {-2, -2}, {-1, -3}};

struct Lcg {  // 늘 같은 순서 (시험이 흔들리지 않게)
  std::uint32_t state;
  std::uint32_t next() { return state = state * 1664525u + 1013904223u, state >> 8; }
};

// FAST-9: 둘레 16 px 중 이어진 9 개가 다 밝거나 다 어두우면 모서리. 점수 = 둘레와의 밝기 차 합
int fast_score(const std::vector<std::uint8_t>& gray, int width, int u, int v, int threshold) {
  const int center = gray[v * width + u];
  int ring[16], brighter = 0, darker = 0;
  for (int i = 0; i < 16; ++i) ring[i] = gray[(v + kCircle[i][1]) * width + u + kCircle[i][0]] - center;
  for (int i : {0, 4, 8, 12}) brighter += ring[i] > threshold, darker += ring[i] < -threshold;
  if (brighter < 2 && darker < 2) return 0;
  for (const int sign : {1, -1}) {
    int run = 0;
    for (int i = 0; i < 16 + 8; ++i) {
      run = sign * ring[i % 16] > threshold ? run + 1 : 0;
      if (run >= 9) {
        int score = 0;
        for (int k = 0; k < 16; ++k) score += std::abs(ring[k]);
        return score;
      }
    }
  }
  return 0;
}

}  // namespace

VisualFrame visual_frame(const srf_engine::msgs::PointCloud2& cloud, const srf_engine::msgs::Transform& base_from_cloud, const PointFilter& exclude, const VisualOptions& options) {
  VisualFrame frame;
  frame.eye = {base_from_cloud.translation.x, base_from_cloud.translation.y, base_from_cloud.translation.z};
  std::vector<std::array<float, 3>> points;
  std::vector<std::array<std::uint8_t, 3>> colors;
  if (!srf_engine::read_cloud(cloud, points, colors) || points.size() < 2000) return frame;

  // 영상으로 다시 편다: 점마다 (x/z, y/z). 픽셀 크기는 점 밀도에서 (센서의 픽셀 격자보다 조금 성기게 — 구멍이 덜 난다)
  // rgb 0 = 색을 모르는 점 (pointcloud.allow_no_texture_points): 검정으로 읽으면 색 영상의 테두리가 모서리로 뽑힌다
  const auto drawn = [&](std::size_t i) {
    const auto& p = points[i];
    return p[2] > 0.05f && std::isfinite(p[0]) && std::isfinite(p[1]) && std::isfinite(p[2]) && (colors[i][0] | colors[i][1] | colors[i][2]) != 0;  // NaN · inf 는 픽셀 밖을 가리킨다
  };
  float low_a = 1e9f, high_a = -1e9f, low_b = 1e9f, high_b = -1e9f;
  std::size_t seen = 0;
  for (std::size_t i = 0; i < points.size(); ++i) {
    if (!drawn(i)) continue;
    const auto& p = points[i];
    const float a = p[0] / p[2], b = p[1] / p[2];
    low_a = std::min(low_a, a), high_a = std::max(high_a, a), low_b = std::min(low_b, b), high_b = std::max(high_b, b);
    ++seen;
  }
  if (seen < 2000 || high_a - low_a < 0.1f || high_b - low_b < 0.1f) return frame;
  const float focal = std::min(0.85f * std::sqrt(static_cast<float>(seen) / ((high_a - low_a) * (high_b - low_b))), 1000.0f / (high_a - low_a));
  const int width = static_cast<int>((high_a - low_a) * focal) + 1, height = static_cast<int>((high_b - low_b) * focal) + 1;
  if (width < 4 * kBorder || height < 4 * kBorder) return frame;
  std::vector<std::uint8_t> gray(static_cast<std::size_t>(width) * height, 0);
  std::vector<std::int32_t> source(gray.size(), -1);  // 그 픽셀의 점 (-1 = 비었다)
  for (std::size_t i = 0; i < points.size(); ++i) {
    if (!drawn(i)) continue;
    const auto& p = points[i];
    const int u = static_cast<int>((p[0] / p[2] - low_a) * focal), v = static_cast<int>((p[1] / p[2] - low_b) * focal);
    const std::size_t at = static_cast<std::size_t>(v) * width + u;
    if (source[at] >= 0 && points[source[at]][2] <= p[2]) continue;  // 겹치면 가까운 점
    source[at] = static_cast<std::int32_t>(i);
    gray[at] = static_cast<std::uint8_t>((colors[i][0] * 77 + colors[i][1] * 150 + colors[i][2] * 29) >> 8);
  }
  // 빈 픽셀은 왼쪽 · 위 값으로 메운다 (무늬 읽기용 — 모서리는 빈 픽셀 곁에서 안 뽑는다)
  std::vector<std::uint8_t> hole(gray.size(), 0);
  for (int v = 0; v < height; ++v)
    for (int u = 0; u < width; ++u) {
      const std::size_t at = static_cast<std::size_t>(v) * width + u;
      if (source[at] >= 0) continue;
      hole[at] = 1;
      gray[at] = u > 0 ? gray[at - 1] : v > 0 ? gray[at - width] : 0;
    }
  // 3x3 평균 (센서 노이즈 · JPEG 자국에 덜 흔들리게)
  std::vector<std::uint8_t> smooth(gray);
  for (int v = 1; v + 1 < height; ++v)
    for (int u = 1; u + 1 < width; ++u) {
      int sum = 0;
      for (int dv = -1; dv <= 1; ++dv)
        for (int du = -1; du <= 1; ++du) sum += gray[(v + dv) * width + u + du];
      smooth[v * width + u] = static_cast<std::uint8_t>(sum / 9);
    }

  static const auto pairs = [] {  // 무늬: 둘레 ±7 px 안의 정해진 256 쌍의 밝기 비교
    std::array<std::array<std::int8_t, 4>, 256> out{};
    Lcg random{20261217u};
    for (auto& pair : out)
      for (auto& value : pair) value = static_cast<std::int8_t>(static_cast<int>(random.next() % 15) - 7);
    return out;
  }();
  for (int cell_v = kBorder; cell_v + kBorder < height; cell_v += options.cell)
    for (int cell_u = kBorder; cell_u + kBorder < width; cell_u += options.cell) {
      int best = 0, best_u = 0, best_v = 0;
      for (int v = cell_v; v < std::min(cell_v + options.cell, height - kBorder); ++v)
        for (int u = cell_u; u < std::min(cell_u + options.cell, width - kBorder); ++u) {
          if (hole[v * width + u]) continue;
          const int score = fast_score(smooth, width, u, v, options.fast_threshold);
          if (score > best) best = score, best_u = u, best_v = v;
        }
      if (best == 0) continue;
      // 둘레가 비었거나 깊이가 끊기는 곳 (물체의 가장자리 — 보는 자리에 따라 뒤 배경이 달라진다) 은 버린다
      const float depth = points[source[best_v * width + best_u]][2];
      bool steady = true;
      for (int dv = -options.steady; dv <= options.steady && steady; ++dv)
        for (int du = -options.steady; du <= options.steady && steady; ++du) {
          const std::int32_t near = source[(best_v + dv) * width + best_u + du];
          steady = near >= 0 && std::abs(points[near][2] - depth) < 0.03f + 0.04f * depth;
        }
      if (!steady) continue;
      VisualFrame::Feature feature;
      const auto& p = points[source[best_v * width + best_u]];
      if (exclude && exclude(p[0], p[1], p[2])) continue;
      const srf_engine::msgs::Vector3 at = srf_engine::math::apply(base_from_cloud, srf_engine::msgs::Vector3{p[0], p[1], p[2]});
      feature.at = {at.x, at.y, at.z};
      const double dx = at.x - frame.eye[0], dy = at.y - frame.eye[1], dz = at.z - frame.eye[2], length = std::sqrt(dx * dx + dy * dy + dz * dz);
      feature.ray = {dx / length, dy / length, dz / length};
      feature.code = {};
      for (int bit = 0; bit < 256; ++bit) {
        const auto& pair = pairs[bit];
        if (smooth[(best_v + pair[1]) * width + best_u + pair[0]] < smooth[(best_v + pair[3]) * width + best_u + pair[2]]) feature.code[bit / 64] |= std::uint64_t{1} << (bit % 64);
      }
      frame.features.push_back(feature);
    }
  return frame;
}

std::optional<VisualMotion> visual_motion(const VisualFrame& from, const VisualFrame& to, bool free_height) {
  const auto hamming = [](const VisualFrame::Feature& a, const VisualFrame::Feature& b) {
    int bits = 0;
    for (int i = 0; i < 4; ++i) bits += std::popcount(a.code[i] ^ b.code[i]);
    return bits;
  };
  // 짝: 서로가 서로의 가장 닮은 것이고, 둘째로 닮은 것보다 뚜렷이 닮았다
  const auto nearest = [&hamming](const VisualFrame& a, const VisualFrame& b) {
    std::vector<int> out(a.features.size(), -1);
    for (std::size_t i = 0; i < a.features.size(); ++i) {
      int best = 257, second = 257, index = -1;
      for (std::size_t j = 0; j < b.features.size(); ++j) {
        const int d = hamming(a.features[i], b.features[j]);
        if (d < best) second = best, best = d, index = static_cast<int>(j);
        else if (d < second) second = d;
      }
      if (best <= kMaxHamming && best * 10 < second * 8) out[i] = index;
    }
    return out;
  };
  const auto forward = nearest(from, to), backward = nearest(to, from);
  std::vector<std::pair<int, int>> matches;
  for (std::size_t i = 0; i < forward.size(); ++i)
    if (forward[i] >= 0 && backward[forward[i]] == static_cast<int>(i)) matches.emplace_back(static_cast<int>(i), forward[i]);
  if (static_cast<int>(matches.size()) < kVisualMinInliers) return std::nullopt;

  // m = (x, y, yaw, 높이): from 의 점 p 가 to 의 base 에서는 R(yaw) p + (x, y, 높이) 에 보인다. 높이는 free_height 일 때만 푼다 (아니면 0)
  using Move = std::array<double, 4>;
  const auto moved = [](const Move& m, const std::array<double, 3>& p) {
    const double c = std::cos(m[2]), s = std::sin(m[2]);
    return std::array<double, 3>{c * p[0] - s * p[1] + m[0], s * p[0] + c * p[1] + m[1], p[2] + m[3]};
  };
  const auto fits = [&](const Move& m, const std::pair<int, int>& match) {  // 3D 자리로: 멀수록 깊이 노이즈가 커서 너그럽게
    const auto& a = from.features[match.first];
    const auto& b = to.features[match.second];
    const auto q = moved(m, a.at);
    const double range = std::hypot(b.at[0] - to.eye[0], b.at[1] - to.eye[1], b.at[2] - to.eye[2]);
    return std::hypot(q[0] - b.at[0], q[1] - b.at[1], q[2] - b.at[2]) < 0.03 + 0.03 * range * range;
  };
  Lcg random{7u};
  Move best{};
  int best_count = 0;
  for (int round = 0; round < 200; ++round) {
    const auto& first = matches[random.next() % matches.size()];
    const auto& second = matches[random.next() % matches.size()];
    const auto& a1 = from.features[first.first].at;
    const auto& a2 = from.features[second.first].at;
    const auto& b1 = to.features[first.second].at;
    const auto& b2 = to.features[second.second].at;
    if (std::hypot(a2[0] - a1[0], a2[1] - a1[1]) < 0.15) continue;  // 너무 가까운 두 점은 방향을 못 정한다
    const double yaw = wrap_angle(std::atan2(b2[1] - b1[1], b2[0] - b1[0]) - std::atan2(a2[1] - a1[1], a2[0] - a1[0]));
    const double c = std::cos(yaw), s = std::sin(yaw);
    const Move m{b1[0] - (c * a1[0] - s * a1[1]), b1[1] - (s * a1[0] + c * a1[1]), yaw, free_height ? (b1[2] - a1[2] + b2[2] - a2[2]) / 2.0 : 0.0};
    int count = 0;
    for (const auto& match : matches) count += fits(m, match);
    if (count > best_count) best_count = count, best = m;
  }
  if (best_count < kVisualMinInliers) return std::nullopt;
  std::vector<std::pair<int, int>> inliers;
  for (const auto& match : matches)
    if (fits(best, match)) inliers.push_back(match);

  // 다듬기: 옮긴 점을 to 의 카메라에서 보는 방향이 실제로 본 방향 (ray) 과 같게 — 깊이가 아니라 픽셀 자리로 재므로 방향이 훨씬 정확하다 (Gauss-Newton, 3 변수)
  const auto residual = [&](const Move& m, const std::pair<int, int>& match) {
    const auto q = moved(m, from.features[match.first].at);
    const double dx = q[0] - to.eye[0], dy = q[1] - to.eye[1], dz = q[2] - to.eye[2], length = std::sqrt(dx * dx + dy * dy + dz * dz);
    const auto& ray = to.features[match.second].ray;
    return std::array<double, 3>{dx / length - ray[0], dy / length - ray[1], dz / length - ray[2]};
  };
  constexpr double kRayGate = 0.012;  // rad: 이보다 어긋난 짝은 다듬을 때 뺀다 (≈ 4 px)
  Move m = best;
  int kept = 0;
  const int unknowns = free_height ? 4 : 3;
  for (int iteration = 0; iteration < 6; ++iteration) {
    double h[4][5] = {};  // 마지막 칸 = 오른쪽
    kept = 0;
    for (const auto& match : inliers) {
      const auto r = residual(m, match);
      if (iteration > 0 && std::hypot(r[0], r[1], r[2]) > kRayGate) continue;
      ++kept;
      double jacobian[4][3];  // [변수][성분], 수치 미분
      for (int k = 0; k < unknowns; ++k) {
        Move nudged = m;
        nudged[k] += 1e-5;
        const auto rk = residual(nudged, match);
        for (int e = 0; e < 3; ++e) jacobian[k][e] = (rk[e] - r[e]) / 1e-5;
      }
      for (int a = 0; a < unknowns; ++a) {
        for (int b = 0; b < unknowns; ++b)
          for (int e = 0; e < 3; ++e) h[a][b] += jacobian[a][e] * jacobian[b][e];
        for (int e = 0; e < 3; ++e) h[a][4] -= jacobian[a][e] * r[e];
      }
    }
    if (kept < kVisualMinInliers) return std::nullopt;
    for (int a = 0; a < unknowns; ++a) h[a][a] += 1e-9;
    bool solved = true;  // 가우스 소거 (대칭 양정이라 대각이 늘 양수 — 자리바꿈 없이)
    for (int a = 0; a < unknowns && solved; ++a) {
      solved = h[a][a] > 1e-12;
      for (int b = 0; b < unknowns && solved; ++b) {
        if (b == a) continue;
        const double f = h[b][a] / h[a][a];
        for (int k = a; k < unknowns; ++k) h[b][k] -= f * h[a][k];
        h[b][4] -= f * h[a][4];
      }
    }
    if (!solved) break;
    for (int k = 0; k < unknowns; ++k) m[k] += h[k][4] / h[k][k];
  }
  return VisualMotion{inverse(Pose2{m[0], m[1], m[2]}), kept, -m[3]};  // 점이 m 만큼 옮겨 보였다 = 로봇은 그 반대로 움직였다
}

namespace {
constexpr std::uint64_t kLandmarkMagic = 0x3130'4b4d'4c46'5253ULL;  // "SRFLMK01"
constexpr std::uint64_t kMostLandmarks = 100'000, kMostFeatures = 100'000;  // 깨진 파일이 메모리를 다 잡지 못하게
static_assert(sizeof(VisualFrame::Feature) == 80, "파일 형식은 Feature 를 빈칸 없이 그대로 적는다");
}  // namespace

bool write_landmarks(const std::string& path, const std::vector<VisualLandmark>& landmarks) {
  std::ofstream out(path + ".tmp", std::ios::binary);
  const auto put = [&](const void* data, std::size_t bytes) { out.write(static_cast<const char*>(data), static_cast<std::streamsize>(bytes)); };
  const std::uint64_t count = landmarks.size();
  put(&kLandmarkMagic, 8), put(&count, 8);
  for (const auto& landmark : landmarks) {
    const std::uint64_t features = landmark.frame.features.size();
    put(landmark.in_map.data(), 24), put(landmark.frame.eye.data(), 24), put(&features, 8);
    put(landmark.frame.features.data(), features * sizeof(VisualFrame::Feature));
  }
  out.close();
  if (!out) return false;
  return std::rename((path + ".tmp").c_str(), path.c_str()) == 0;  // 쓰다가 꺼져도 앞 파일이 남는다
}

std::vector<VisualLandmark> read_landmarks(const std::string& path) {
  std::ifstream in(path, std::ios::binary);
  const auto get = [&](void* data, std::size_t bytes) { in.read(static_cast<char*>(data), static_cast<std::streamsize>(bytes)); };
  std::uint64_t magic = 0, count = 0;
  get(&magic, 8), get(&count, 8);
  if (!in || magic != kLandmarkMagic || count > kMostLandmarks) return {};
  std::vector<VisualLandmark> landmarks(count);
  for (auto& landmark : landmarks) {
    std::uint64_t features = 0;
    get(landmark.in_map.data(), 24), get(landmark.frame.eye.data(), 24), get(&features, 8);
    if (!in || features > kMostFeatures) return {};
    landmark.frame.features.resize(features);
    get(landmark.frame.features.data(), features * sizeof(VisualFrame::Feature));
    if (!in) return {};
  }
  return landmarks;
}

}  // namespace srf_cartographer
