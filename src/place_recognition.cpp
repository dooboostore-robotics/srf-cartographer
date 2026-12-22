#include "srf_cartographer/place_recognition.hpp"

#include <algorithm>
#include <bit>
#include <cmath>
#include <limits>
#include <numbers>
#include <random>

namespace srf_cartographer {

namespace {
constexpr double kTwoPi = 2.0 * std::numbers::pi;
}  // namespace

ScanContext make_scan_context(const std::vector<PlacePoint>& points, int rings, int sectors, double max_radius) {
  ScanContext out;
  out.rings = rings, out.sectors = sectors;
  out.bins.assign(static_cast<std::size_t>(rings * sectors), 0.0f);
  for (const auto& p : points) {
    const double r = std::hypot(p.x, p.y);
    if (r >= max_radius) continue;
    double theta = std::atan2(p.y, p.x);
    if (theta < 0.0) theta += kTwoPi;
    const int ring = std::min(rings - 1, static_cast<int>(r / max_radius * rings));
    const int sector = std::min(sectors - 1, static_cast<int>(theta / kTwoPi * sectors));
    out.bins[static_cast<std::size_t>(ring * sectors + sector)] += 1.0f;
  }
  out.ring_key.assign(static_cast<std::size_t>(rings), 0.0f);
  for (int ring = 0; ring < rings; ++ring) {
    int filled = 0;
    for (int sector = 0; sector < sectors; ++sector) filled += out.bins[static_cast<std::size_t>(ring * sectors + sector)] > 0.0f;
    out.ring_key[static_cast<std::size_t>(ring)] = static_cast<float>(filled) / static_cast<float>(sectors);
  }
  return out;
}

double ring_key_distance(const ScanContext& a, const ScanContext& b) {
  double sum = 0.0;
  for (std::size_t i = 0; i < a.ring_key.size() && i < b.ring_key.size(); ++i) sum += (a.ring_key[i] - b.ring_key[i]) * (a.ring_key[i] - b.ring_key[i]);
  return std::sqrt(sum);
}

std::pair<double, double> scan_context_distance(const ScanContext& query, const ScanContext& candidate) {
  const int rings = query.rings, sectors = query.sectors;
  if (rings != candidate.rings || sectors != candidate.sectors || sectors == 0) return {1.0, 0.0};
  const auto at = [sectors](const ScanContext& sc, int ring, int sector) { return static_cast<double>(sc.bins[static_cast<std::size_t>(ring * sectors + sector)]); };
  std::vector<double> qn(static_cast<std::size_t>(sectors), 0.0), cn(static_cast<std::size_t>(sectors), 0.0);
  for (int s = 0; s < sectors; ++s)
    for (int r = 0; r < rings; ++r) qn[static_cast<std::size_t>(s)] += at(query, r, s) * at(query, r, s), cn[static_cast<std::size_t>(s)] += at(candidate, r, s) * at(candidate, r, s);
  for (auto& v : qn) v = std::sqrt(v);
  for (auto& v : cn) v = std::sqrt(v);
  double best = 1.0;
  int best_shift = 0;
  // query 가 candidate 보다 ψ 돌아 있으면 candidate 의 방향 α 가 query 에서는 α - ψ — query 열 j 가 candidate 열 j + n (ψ = n 칸)
  for (int shift = 0; shift < sectors; ++shift) {
    double similarity = 0.0;
    int valid = 0;
    for (int j = 0; j < sectors; ++j) {
      const int c = (j + shift) % sectors;
      if (qn[static_cast<std::size_t>(j)] <= 0.0 || cn[static_cast<std::size_t>(c)] <= 0.0) continue;  // 빈 열은 원문처럼 뺀다
      double dot = 0.0;
      for (int r = 0; r < rings; ++r) dot += at(query, r, j) * at(candidate, r, c);
      similarity += dot / (qn[static_cast<std::size_t>(j)] * cn[static_cast<std::size_t>(c)]);
      ++valid;
    }
    if (valid * 4 < sectors) continue;  // 겹친 열이 적으면 몇 열만 우연히 닮아도 가깝게 나온다 (원문은 빈 열만 뺀다)
    const double distance = 1.0 - similarity / valid;
    if (distance < best) best = distance, best_shift = shift;
  }
  return {best, wrap_angle(kTwoPi * best_shift / sectors)};
}

namespace {

// ORB · MapClosures 의 값 (픽셀 단위)
constexpr int kFastThreshold = 35;      // MapClosures ORB fastThreshold
constexpr std::size_t kMaxFeatures = 500;
constexpr int kPatchRadius = 15;        // patch 31
constexpr int kPatternHalf = 13;        // BRIEF 점은 ±13 안 (ORB 의 bit_pattern_31 처럼)
constexpr int kMargin = 22;             // 돌린 무늬 (≤ 13√2) + 5×5 상자 + 1
constexpr int kSelfSimilarity = 35;     // MapClosures: 같은 영상 안에서 이만큼 닮은 특징은 버린다 (되풀이 무늬)
constexpr int kRansacTrials = 688;      // ceil(log(1 - 0.999) / log(1 - 0.1²)) — MapClosures AlignRansac2D

struct Image {
  int width = 0, height = 0;
  std::vector<std::uint8_t> pixels;
  [[nodiscard]] int at(int x, int y) const { return pixels[static_cast<std::size_t>(y * width + x)]; }
};

const std::array<std::array<int, 4>, 256>& brief_pattern() {
  static const auto pattern = [] {
    std::array<std::array<int, 4>, 256> out{};
    std::mt19937 rng(0x5eedU);  // 고정 — 모든 descriptor 가 같은 무늬여야 한다
    std::normal_distribution<double> gauss(0.0, 31.0 / 5.0);  // BRIEF G II: σ² = S² / 25
    const auto draw = [&] { return std::clamp(static_cast<int>(std::lround(gauss(rng))), -kPatternHalf, kPatternHalf); };
    for (auto& pair : out) pair = {draw(), draw(), draw(), draw()};
    return out;
  }();
  return pattern;
}

// FAST-9: 반지름 3 원의 16 픽셀 중 9 개 넘게 이어서 모두 밝거나 모두 어두우면 모서리
bool fast_corner(const Image& image, int x, int y) {
  static constexpr int kCircle[16][2] = {{0, -3}, {1, -3}, {2, -2}, {3, -1}, {3, 0}, {3, 1}, {2, 2}, {1, 3}, {0, 3}, {-1, 3}, {-2, 2}, {-3, 1}, {-3, 0}, {-3, -1}, {-2, -2}, {-1, -3}};
  const int p = image.at(x, y);
  for (const int sign : {1, -1}) {
    int run = 0;
    for (int i = 0; i < 32; ++i) {  // 두 바퀴 — 0 을 넘어 이어진 것도 센다
      const int v = image.at(x + kCircle[i % 16][0], y + kCircle[i % 16][1]);
      run = sign * (v - p) > kFastThreshold ? run + 1 : 0;
      if (run >= 9) return true;
    }
  }
  return false;
}

// Harris 점수 (ORB: blockSize 7, k = 0.04) — Sobel 기울기
double harris(const Image& image, int x, int y) {
  double xx = 0.0, yy = 0.0, xy = 0.0;
  for (int dy = -3; dy <= 3; ++dy)
    for (int dx = -3; dx <= 3; ++dx) {
      const int u = x + dx, v = y + dy;
      const double ix = (image.at(u + 1, v - 1) + 2 * image.at(u + 1, v) + image.at(u + 1, v + 1)) - (image.at(u - 1, v - 1) + 2 * image.at(u - 1, v) + image.at(u - 1, v + 1));
      const double iy = (image.at(u - 1, v + 1) + 2 * image.at(u, v + 1) + image.at(u + 1, v + 1)) - (image.at(u - 1, v - 1) + 2 * image.at(u, v - 1) + image.at(u + 1, v - 1));
      xx += ix * ix, yy += iy * iy, xy += ix * iy;
    }
  return xx * yy - xy * xy - 0.04 * (xx + yy) * (xx + yy);
}

int hamming(const std::array<std::uint64_t, 4>& a, const std::array<std::uint64_t, 4>& b) {
  return std::popcount(a[0] ^ b[0]) + std::popcount(a[1] ^ b[1]) + std::popcount(a[2] ^ b[2]) + std::popcount(a[3] ^ b[3]);
}

// 2D 강체 최소제곱 (Kabsch 의 2D 꼴): to ≈ R · from + t
Pose2 fit_rigid(const std::vector<std::array<double, 2>>& from, const std::vector<std::array<double, 2>>& to, const std::vector<std::size_t>& use) {
  double fx = 0.0, fy = 0.0, tx = 0.0, ty = 0.0;
  for (const auto i : use) fx += from[i][0], fy += from[i][1], tx += to[i][0], ty += to[i][1];
  const double count = static_cast<double>(use.size());
  fx /= count, fy /= count, tx /= count, ty /= count;
  double cross = 0.0, dot = 0.0;
  for (const auto i : use) {
    const double ax = from[i][0] - fx, ay = from[i][1] - fy, bx = to[i][0] - tx, by = to[i][1] - ty;
    cross += ax * by - ay * bx, dot += ax * bx + ay * by;
  }
  const double yaw = std::atan2(cross, dot), c = std::cos(yaw), s = std::sin(yaw);
  return {tx - (c * fx - s * fy), ty - (s * fx + c * fy), yaw};
}

}  // namespace

PlaceFeatures make_place_features(const std::vector<PlacePoint>& points, double max_radius, double resolution, double density_threshold) {
  PlaceFeatures out;
  const int half = static_cast<int>(std::ceil(max_radius / resolution));
  Image image;
  image.width = image.height = 2 * (half + kMargin);
  const int center = half + kMargin;
  // 칸마다 점 수 → (C - min) / (max - min) → 문턱 아래 0 → × 255 (MapClosures DensityMap)
  std::vector<int> count(static_cast<std::size_t>(image.width * image.height), 0);
  for (const auto& p : points) {
    if (std::hypot(p.x, p.y) >= max_radius) continue;
    const int x = center + static_cast<int>(std::floor(p.x / resolution)), y = center + static_cast<int>(std::floor(p.y / resolution));
    ++count[static_cast<std::size_t>(y * image.width + x)];
  }
  int low = std::numeric_limits<int>::max(), high = 0;
  for (const int c : count)
    if (c > 0) low = std::min(low, c), high = std::max(high, c);
  if (high == 0) return out;
  image.pixels.assign(count.size(), 0);
  for (std::size_t i = 0; i < count.size(); ++i) {
    if (count[i] == 0) continue;
    const double density = high == low ? 1.0 : static_cast<double>(count[i] - low) / (high - low);  // 다 같으면 원문은 빈 영상 (0/0) — 다 찬 것으로 본다
    if (density > density_threshold) image.pixels[i] = static_cast<std::uint8_t>(255.0 * density);
  }
  // FAST 모서리 → 이웃 8 칸 중 Harris 가 가장 큰 것만 → 큰 차례로 kMaxFeatures 개
  std::vector<double> score(count.size(), -std::numeric_limits<double>::infinity());
  for (int y = kMargin; y < image.height - kMargin; ++y)
    for (int x = kMargin; x < image.width - kMargin; ++x)
      if (fast_corner(image, x, y)) score[static_cast<std::size_t>(y * image.width + x)] = harris(image, x, y);
  std::vector<std::pair<double, int>> corners;
  for (int y = kMargin; y < image.height - kMargin; ++y)
    for (int x = kMargin; x < image.width - kMargin; ++x) {
      const double s = score[static_cast<std::size_t>(y * image.width + x)];
      if (!std::isfinite(s)) continue;
      bool peak = true;
      for (int dy = -1; dy <= 1 && peak; ++dy)
        for (int dx = -1; dx <= 1 && peak; ++dx)
          if ((dx != 0 || dy != 0) && score[static_cast<std::size_t>((y + dy) * image.width + x + dx)] > s) peak = false;
      if (peak) corners.emplace_back(s, y * image.width + x);
    }
  std::sort(corners.begin(), corners.end(), [](const auto& a, const auto& b) { return a.first > b.first; });
  if (corners.size() > kMaxFeatures) corners.resize(kMaxFeatures);
  // 5×5 상자 합 (ORB 처럼 적분 영상) — BRIEF 비교가 잡음에 덜 흔들린다
  const int w1 = image.width + 1;
  std::vector<int> integral(static_cast<std::size_t>(w1 * (image.height + 1)), 0);
  for (int y = 0; y < image.height; ++y)
    for (int x = 0; x < image.width; ++x)
      integral[static_cast<std::size_t>((y + 1) * w1 + x + 1)] = image.at(x, y) + integral[static_cast<std::size_t>(y * w1 + x + 1)] + integral[static_cast<std::size_t>((y + 1) * w1 + x)] - integral[static_cast<std::size_t>(y * w1 + x)];
  const auto box = [&](int x, int y) {
    return integral[static_cast<std::size_t>((y + 3) * w1 + x + 3)] - integral[static_cast<std::size_t>((y - 2) * w1 + x + 3)] - integral[static_cast<std::size_t>((y + 3) * w1 + x - 2)] + integral[static_cast<std::size_t>((y - 2) * w1 + x - 2)];
  };
  std::vector<std::array<double, 2>> at;
  std::vector<std::array<std::uint64_t, 4>> descriptors;
  for (const auto& [s, index] : corners) {
    (void)s;
    const int x = index % image.width, y = index / image.width;
    double m10 = 0.0, m01 = 0.0;  // intensity centroid (Rosin) — 방향
    for (int dy = -kPatchRadius; dy <= kPatchRadius; ++dy)
      for (int dx = -kPatchRadius; dx <= kPatchRadius; ++dx)
        if (dx * dx + dy * dy <= kPatchRadius * kPatchRadius) m10 += dx * image.at(x + dx, y + dy), m01 += dy * image.at(x + dx, y + dy);
    const double angle = std::atan2(m01, m10), c = std::cos(angle), sn = std::sin(angle);
    std::array<std::uint64_t, 4> bits{};
    const auto& pattern = brief_pattern();
    for (std::size_t i = 0; i < pattern.size(); ++i) {
      const auto& [ax, ay, bx, by] = pattern[i];
      const int pax = x + static_cast<int>(std::lround(c * ax - sn * ay)), pay = y + static_cast<int>(std::lround(sn * ax + c * ay));
      const int pbx = x + static_cast<int>(std::lround(c * bx - sn * by)), pby = y + static_cast<int>(std::lround(sn * bx + c * by));
      if (box(pax, pay) < box(pbx, pby)) bits[i / 64] |= std::uint64_t{1} << (i % 64);
    }
    at.push_back({(x - center + 0.5) * resolution, (y - center + 0.5) * resolution});
    descriptors.push_back(bits);
  }
  // 같은 영상 안에 닮은 것이 있는 특징은 뺀다 (MapClosures self-similarity) — 되풀이 무늬 (같은 문 · 기둥) 가 엉뚱한 짝을 만든다
  for (std::size_t i = 0; i < descriptors.size(); ++i) {
    bool unique = true;
    for (std::size_t j = 0; j < descriptors.size() && unique; ++j)
      if (i != j && hamming(descriptors[i], descriptors[j]) <= kSelfSimilarity) unique = false;
    if (unique) out.at.push_back(at[i]), out.descriptors.push_back(descriptors[i]);
  }
  return out;
}

std::optional<PlaceMatch> match_place_features(const PlaceFeatures& query, const PlaceFeatures& candidate, int hamming_threshold, double inlier_distance) {
  std::vector<std::array<double, 2>> from, to;  // query 자리 → candidate 자리
  for (std::size_t i = 0; i < query.descriptors.size(); ++i) {
    int best = hamming_threshold + 1;
    std::size_t best_j = 0;
    for (std::size_t j = 0; j < candidate.descriptors.size(); ++j) {
      const int d = hamming(query.descriptors[i], candidate.descriptors[j]);
      if (d < best) best = d, best_j = j;
    }
    if (best <= hamming_threshold) from.push_back(query.at[i]), to.push_back(candidate.at[best_j]);
  }
  if (from.size() < 2) return std::nullopt;
  const double limit = inlier_distance * inlier_distance;
  const auto inliers_of = [&](const Pose2& pose) {
    std::vector<std::size_t> in;
    const double c = std::cos(pose[2]), s = std::sin(pose[2]);
    for (std::size_t i = 0; i < from.size(); ++i) {
      const double dx = pose[0] + c * from[i][0] - s * from[i][1] - to[i][0], dy = pose[1] + s * from[i][0] + c * from[i][1] - to[i][1];
      if (dx * dx + dy * dy < limit) in.push_back(i);
    }
    return in;
  };
  std::mt19937 rng(0x2d2dU);  // 고정 — 같은 입력 → 같은 결과
  std::uniform_int_distribution<std::size_t> pick(0, from.size() - 1);
  std::vector<std::size_t> best;
  for (int trial = 0; trial < kRansacTrials; ++trial) {
    const std::size_t a = pick(rng), b = pick(rng);
    if (a == b) continue;
    // 강체는 거리를 바꾸지 않는다 — 두 쌍의 길이가 다르면 풀 것도 없다
    if (std::abs(std::hypot(from[a][0] - from[b][0], from[a][1] - from[b][1]) - std::hypot(to[a][0] - to[b][0], to[a][1] - to[b][1])) > 2.0 * inlier_distance) continue;
    auto in = inliers_of(fit_rigid(from, to, {a, b}));
    if (in.size() > best.size()) best = std::move(in);
  }
  if (best.size() < 2) return std::nullopt;
  const Pose2 pose = fit_rigid(from, to, best);
  return PlaceMatch{pose, inliers_of(pose).size()};
}

}  // namespace srf_cartographer
