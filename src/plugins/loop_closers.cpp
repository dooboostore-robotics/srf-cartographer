#include "srf_cartographer/plugins/loop_closers.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdlib>
#include <functional>
#include <numbers>
#include <unordered_set>

namespace srf_cartographer {

namespace {
constexpr double kDeg = 3.14159265358979323846 / 180.0;
const std::array<double, 3> kSubmapSigma{0.01, 0.01, 0.2 * kDeg};  // 묶음 ↔ 그 안 keyframe (넣을 때 맞춘 것)
const std::array<double, 3> kChainSigma{0.02, 0.02, 0.5 * kDeg};   // 이웃 keyframe 사이 (매칭으로 잰 것)
const std::array<double, 3> kLoopSigma{0.05, 0.05, 2.0 * kDeg};
const std::array<double, 3> kPlaceLoopSigma{0.03, 0.03, 1.0 * kDeg};  // 자리 알아보기 loop: 밀림이 커서 (20°) 사슬 전체를 당겨야 한다 — 2° 면 묶음 이음이 뻣뻣해 5° 넘게 남는다 (시험: 25° 밀림 → 7°)
constexpr double kLoopLinearWindow = 0.6;  // m: loop 를 찾을 때 지금 자세 둘레로 넓게 본다 (쌓인 밀림)
constexpr double kLoopAngularWindow = 20.0 * kDeg;
constexpr double kLoopSubmapRadius = 2.5;  // m: 찾은 마디 둘레 이만큼의 옛 keyframe 으로 작은 지도를 만든다
constexpr double kLoopQueryTravel = 1.0;   // m: 최근 이만큼 지나온 keyframe 의 점을 같이 맞춘다 (좁은 시야)
constexpr double kLoopRepeatTravel = 1.0;  // m: loop 를 닫은 뒤 이만큼 더 가야 다시 닫는다 (다시 그리기가 무겁다)
constexpr double kLoopMinSpread = 0.1;     // m: 맞출 점이 이보다 얇은 띠 (한 직선) 면 loop 로 안 쓴다
constexpr double kLoopDriftBase = 0.1, kLoopDriftPerMeter = 0.05;  // 한 번에 옮길 수 있는 양 = base + 고리 길이 × per meter
constexpr double kLoopDriftBaseAngle = 2.0 * kDeg, kLoopDriftAnglePerMeter = 1.0 * kDeg;
constexpr int kKernelIterations = 30;      // 강건 커널은 무게가 같이 바뀌어 10 번으로는 덜 풀린다
constexpr std::size_t kConfirmReach = 5;   // 영상 loop 의 확인: 바로 앞 이만큼의 keyframe 에서
constexpr double kConfirmLinear = 0.10, kConfirmAngular = 2.0 * kDeg;
constexpr double kLoopGateLinear = 0.15, kLoopGateAngular = 5.0 * kDeg;  // 풀고 나서도 이보다 어긋난 loop 는 틀린 것

// 자리 알아보기 (ScanContext · MapClosures) 의 값
constexpr double kVisualLoopReach = 3.0;  // m: 이만큼 떨어져 서도 같은 곳을 볼 수 있다 (+ 고리 길이의 밀림)
constexpr double kPlaceStride = 0.2;  // m: 옛 keyframe 은 이만큼마다 하나만 후보 (keyframe 은 5 cm · 3° 마다 — 다 보면 비슷한 것만 많다)
constexpr double kPlaceDriftBase = 0.5, kPlaceDriftPerMeter = 0.1;  // 찾은 loop 가 옮기는 양의 상한 = base + 고리 길이 × per meter (같은 모양 복도에서 엉뚱한 곳으로 뛰지 않게)
constexpr double kPlaceDriftBaseAngle = 10.0 * kDeg, kPlaceDriftAnglePerMeter = 1.0 * kDeg;
constexpr double kScanContextLinearWindow = 0.5;  // m: Scan Context 는 방향만 준다 — 자리는 같은 곳 (후보 0.2 m 마다) 이라 보고 둘레를. 1 m 면 cpu 로 1 초 (상관 매칭 41² 자리)
constexpr double kMapClosuresLinearWindow = 0.3, kMapClosuresAngularWindow = 5.0 * kDeg;  // MapClosures 는 자리까지 준다
constexpr double kMapClosuresInlierPixels = 3.0;  // MapClosures AlignRansac2D 의 inlier 거리 (픽셀)

void sample(const ScanPoints& from, std::size_t wanted, ScanPoints& out) {
  const std::size_t step = std::max<std::size_t>(1, from.size() / wanted);
  for (std::size_t index = 0; index < from.size(); index += step) out.push_back(from[index]);
}

// 같은 자리 (loop) 의 여러 플러그인이 같은 파라미터 (min_score · min_travel …) 를 쓴다 — 먼저 선언한 것을 같이 쓴다
template <class T>
srf_engine::Parameter<T> shared_parameter(srf_engine::Node& node, const std::string& name, T value, std::function<bool(const T&)> valid) {
  try {
    return node.declare_parameter<T>(name, value, std::move(valid));
  } catch (const srf_engine::ParameterAlreadyDeclaredError&) {
    return {&node.context().parameters(), node.name(), name};
  }
}

// 점이 한 직선 (벽 한 면) 뿐이면 그 방향 자리를 모른다 — 벽을 따라 미끄러진 자리도 똑같이 맞는다 (시뮬: 점 55 개 · 점수 0.81 로 46 cm 엉뚱하게 옮겼다). 그 폭 (m) 을 돌려준다
double thickness(const ScanPoints& query) {
  double mx = 0.0, my = 0.0, sxx = 0.0, syy = 0.0, sxy = 0.0;
  const double count = static_cast<double>(query.size());
  for (const auto& [x, y] : query) mx += x, my += y;
  mx /= count, my /= count;
  for (const auto& [x, y] : query) sxx += (x - mx) * (x - mx), syy += (y - my) * (y - my), sxy += (x - mx) * (y - my);
  sxx /= count, syy /= count, sxy /= count;
  const double thin = (sxx + syy) / 2.0 - std::hypot((sxx - syy) / 2.0, sxy);  // 작은 고유값 (분산)
  return std::sqrt(std::max(0.0, thin));
}

std::vector<double> travel_of(const std::vector<Pose2>& poses) {  // 처음부터 지나온 길이
  std::vector<double> travel(poses.size(), 0.0);
  for (std::size_t i = 1; i < poses.size(); ++i) travel[i] = travel[i - 1] + std::hypot(poses[i][0] - poses[i - 1][0], poses[i][1] - poses[i - 1][1]);
  return travel;
}

// 그래프: 마디 = keyframe (0 ~ n-1) · 묶음 (n + s). 이음 = 이웃 keyframe · 묶음 ↔ 그 안 keyframe · loops. 풀고 나서도 새 loop (loops.back()) 가 어긋나면 nullopt,
//   예전 loop 중 어긋난 것은 loops 에서 뺀다
// 저장하는 loop 이음의 묶음 마디 = kSubmapNode + s: keyframe 수 (n) 가 늘어도 같은 묶음을 가리킨다 — 풀 때만 n + s 로
constexpr std::size_t kSubmapNode = std::size_t{1} << 40;

// kernel: 0 보다 크면 loop 이음에 강건 커널 (PoseGraphEdge::kernel) — 사슬이나 다른 loop 와 크게 어긋나는 새 loop 는 지도를 못 움직이고, 그래서 어긋난 채 남아 버려진다
std::optional<std::vector<Pose2>> solve(const LoopInput& input, std::vector<PoseGraphEdge>& loops, double kernel = 0.0) {
  const auto& frames = input.frames;
  const std::size_t n = frames.size();
  const auto graph = [n](PoseGraphEdge edge) {
    if (edge.from >= kSubmapNode) edge.from = n + (edge.from - kSubmapNode);
    return edge;
  };
  std::vector<PoseGraphEdge> fixed;
  for (std::size_t i = 1; i < n; ++i)
    if (frames[i]->chained) fixed.push_back({i - 1, i, frames[i]->from_previous, kChainSigma});
  for (std::size_t i = 0; i < n; ++i) fixed.push_back({n + frames[i]->submap, i, frames[i]->local, kSubmapSigma});
  std::vector<Pose2> start = input.poses;
  for (const auto& submap : input.submaps) start.push_back(submap.pose);
  std::vector<Pose2> optimized;
  const auto bad = [&](const PoseGraphEdge& edge) {
    const Pose2 e = edge_error(optimized, graph(edge));
    return std::hypot(e[0], e[1]) > kLoopGateLinear || std::abs(e[2]) > kLoopGateAngular;
  };
  std::vector<PoseGraphEdge> doubted;  // 새 loop 와 어긋나 잠시 뺀, 점수가 더 낮은 예전 loop
  for (int attempt = 0; attempt < 2; ++attempt) {  // 풀고 나서도 크게 어긋난 loop 는 틀린 것 — 빼고 한 번 더
    auto edges = fixed;
    for (const auto& loop : loops) edges.push_back(graph(loop)), edges.back().kernel = kernel;
    optimized = start;
    optimize_pose_graph(optimized, edges, kernel > 0.0 ? kKernelIterations : 10);
    if (bad(loops.back())) {  // 더 잘 맞은 (점수 높은) 쪽을 믿는다 — 조금 틀리게 닫힌 첫 loop 가 뒤의 맞는 것을 다 막았다 (2026-12-22 실물 34 m)
      const auto lower = std::stable_partition(loops.begin(), loops.end() - 1, [&](const PoseGraphEdge& old) { return old.score >= loops.back().score; });
      if (attempt > 0 || lower == loops.end() - 1) return std::nullopt;
      doubted.assign(lower, loops.end() - 1);
      loops.erase(lower, loops.end() - 1);
      continue;
    }
    const auto before = loops.size();
    loops.erase(std::remove_if(loops.begin(), loops.end(), bad), loops.end());
    if (loops.size() == before) break;
  }
  for (const auto& old : doubted)
    if (!bad(old)) loops.insert(loops.end() - 1, old);  // 새 답과 맞는 것은 되살린다
  return optimized;
}
}  // namespace

void SubmapLoopCloser::configure(srf_engine::Node& node, const std::string& slot) {
  LoopCloser::configure(node, slot);
  const auto positive = [](const double& value) { return value > 0.0; };
  min_score_ = shared_parameter<double>(node, slot + ".min_score", 0.65, [](const double& v) { return v > 0.0 && v < 1.0; });
  search_radius_ = shared_parameter<double>(node, slot + ".search_radius", 1.0, positive);
  min_travel_ = shared_parameter<double>(node, slot + ".min_travel", 3.0, positive);
}

std::optional<LoopClosure> SubmapLoopCloser::find(const LoopInput& input) const {
  const auto& frames = input.frames;
  const auto& poses = input.poses;
  const auto& submaps = input.submaps;
  std::vector<PoseGraphEdge> loops = input.loops;
  if (frames.size() < 20 || submaps.size() < 2) return std::nullopt;
  const bool debug = std::getenv("SRF_CARTOGRAPHER_LOOP_DEBUG") != nullptr;
  const std::size_t k = frames.size() - 1, n = frames.size();
  const std::vector<double> travel = travel_of(poses);
  if (!loops.empty() && travel[k] - travel[loops.back().to] < kLoopRepeatTravel) return std::nullopt;
  // 다 찬 묶음 중, 떠난 지 loop_min_travel 넘었고 그 안의 keyframe 이 지금 자세에 가장 가까운 것
  const double min_travel = min_travel_.value();
  std::size_t anchor = submaps.size();
  double nearest = search_radius_.value();
  for (std::size_t s = 0; s + 1 < submaps.size(); ++s) {
    const std::size_t last = submaps[s].first + submaps[s].count - 1;
    if (travel[k] - travel[last] < min_travel) continue;
    for (std::size_t i = submaps[s].first; i <= last; ++i) {
      const double d = std::hypot(poses[i][0] - poses[k][0], poses[i][1] - poses[k][1]);
      if (d < nearest) nearest = d, anchor = s;
    }
  }
  if (anchor == submaps.size()) return std::nullopt;
  const Submap& old = submaps[anchor];
  // 맞출 지도: 둘레 (kLoopSubmapRadius) 의 옛 묶음들을 찾은 묶음 좌표로 겹친 지역 지도
  ProbabilityGrid target(input.resolution);
  for (std::size_t s = 0; s + 1 < submaps.size(); ++s) {
    const std::size_t last = submaps[s].first + submaps[s].count - 1;
    if (travel[k] - travel[last] < min_travel) continue;
    bool near = false;
    for (std::size_t i = submaps[s].first; i <= last && !near; ++i) near = std::hypot(poses[i][0] - poses[k][0], poses[i][1] - poses[k][1]) < kLoopSubmapRadius;
    if (near) target.overlay(*submaps[s].grid, compose(inverse(old.pose), submaps[s].pose));
  }
  // 맞출 점: 최근 keyframe 들 (좁은 시야 — 한 장으로는 모자라다) 을 지금 자세 좌표로
  ScanPoints recent;
  for (std::size_t i = k + 1; i-- > 0 && travel[k] - travel[i] < kLoopQueryTravel;) {
    const Pose2 rel = compose(inverse(poses[k]), poses[i]);
    const double c = std::cos(rel[2]), s = std::sin(rel[2]);
    for (const auto* from : {&frames[i]->scan, &frames[i]->cloud})
      for (const auto& [px, py] : *from) recent.emplace_back(rel[0] + c * px - s * py, rel[1] + s * px + c * py);
  }
  ScanPoints query;
  sample(recent, 300, query);
  if (query.size() < 80 || target.empty()) return std::nullopt;
  if (const double thin = thickness(query); thin < kLoopMinSpread) {
    if (debug) node_->logger().info("LOOP 묶음 %zu ↔ keyframe %zu: 점이 한 직선 (폭 %.3f m) — 안 맞춘다", anchor, k, thin);
    return std::nullopt;
  }
  // 옛 묶음 (자기 좌표) 에 맞춘다: 예상 = 그 묶음에서 본 지금 자세
  const Pose2 guess = compose(inverse(old.pose), poses[k]);
  const auto [found, score] = srf_cartographer::match(target, query, guess, kLoopLinearWindow, kLoopAngularWindow, 0.0, 0.0);
  if (debug) node_->logger().info("LOOP 묶음 %zu ↔ keyframe %zu (%.2f m) · 점 %zu · 점수 %.3f", anchor, k, nearest, query.size(), score);
  if (score < min_score_.value()) return std::nullopt;
  {  // 한 번에 옮기는 양: 그 고리를 도는 동안 쌓일 만한 밀림까지만
    const double length = travel[k] - travel[old.first];
    const Pose2 step = compose(inverse(guess), found);
    if (std::hypot(step[0], step[1]) > kLoopDriftBase + kLoopDriftPerMeter * length ||
        std::abs(step[2]) > kLoopDriftBaseAngle + kLoopDriftAnglePerMeter * length) {
      if (debug) node_->logger().info("LOOP 묶음 %zu ↔ keyframe %zu: 옮길 양 %.2f m %.1f° 가 고리 %.1f m 의 밀림보다 크다 — 버림", anchor, k, std::hypot(step[0], step[1]), step[2] / kDeg, length);
      return std::nullopt;
    }
  }
  // loop 이음: 묶음 ↔ 지금 keyframe
  loops.push_back({kSubmapNode + anchor, k, found, kLoopSigma, score});
  auto optimized = solve(input, loops);
  if (!optimized) {
    if (debug) node_->logger().info("LOOP 묶음 %zu ↔ keyframe %zu: 풀고 나서도 어긋난다 — 버림", anchor, k);
    return std::nullopt;
  }
  return LoopClosure{std::move(*optimized), std::move(loops), anchor, score};
}

void PlaceLoopCloser::configure(srf_engine::Node& node, const std::string& slot) {
  LoopCloser::configure(node, slot);
  const auto positive = [](const double& value) { return value > 0.0; };
  min_score_ = shared_parameter<double>(node, slot + ".min_score", 0.65, [](const double& v) { return v > 0.0 && v < 1.0; });
  min_travel_ = shared_parameter<double>(node, slot + ".min_travel", 3.0, positive);
  max_radius_ = shared_parameter<double>(node, slot + ".max_radius", 8.0, positive);
  context_travel_ = shared_parameter<double>(node, slot + ".context_travel", 3.0, positive);
  exclude_recent_ = shared_parameter<std::int64_t>(node, slot + ".exclude_recent", 100, [](const std::int64_t& v) { return v >= 0; });
  num_candidates_ = shared_parameter<std::int64_t>(node, slot + ".num_candidates", 10, [](const std::int64_t& v) { return v > 0; });
  max_correction_ = shared_parameter<double>(node, slot + ".max_correction", 3.0, positive);
  max_correction_angle_ = shared_parameter<double>(node, slot + ".max_correction_angle", 45.0 * kDeg, [](const double& v) { return v > 0.0 && v <= 3.15; });
}

bool PlaceLoopCloser::may_try(const LoopInput& input, const std::vector<double>& travel) const {
  if (input.frames.size() < 20 || input.submaps.size() < 2) return false;
  return input.loops.empty() || travel.back() - travel[input.loops.back().to] >= kLoopRepeatTravel;
}

std::vector<PlacePoint> PlaceLoopCloser::local_map(const LoopInput& input, const std::vector<double>& travel, std::size_t i) const {
  const double cell = input.resolution, radius = max_radius_.value(), context = context_travel_.value();
  std::unordered_set<std::uint64_t> seen;
  std::vector<PlacePoint> out;
  for (std::size_t j = i + 1; j-- > 0 && travel[i] - travel[j] < context;) {
    const Pose2 rel = compose(inverse(input.poses[i]), input.poses[j]);
    const double c = std::cos(rel[2]), s = std::sin(rel[2]);
    const Keyframe& frame = *input.frames[j];
    const auto add = [&](const ScanPoints& points, const std::vector<std::uint8_t>* layers) {
      for (std::size_t p = 0; p < points.size(); ++p) {
        const double x = rel[0] + c * points[p].first - s * points[p].second, y = rel[1] + s * points[p].first + c * points[p].second;
        if (std::hypot(x, y) >= radius) continue;
        const std::uint8_t layer = layers != nullptr && p < layers->size() ? (*layers)[p] : 0;
        const auto key = (static_cast<std::uint64_t>(static_cast<std::int64_t>(std::floor(x / cell)) & 0xFFFFFF) << 32) |
                         (static_cast<std::uint64_t>(static_cast<std::int64_t>(std::floor(y / cell)) & 0xFFFFFF) << 8) | layer;
        if (seen.insert(key).second) out.push_back({x, y, layer});
      }
    };
    add(frame.scan, nullptr);
    add(frame.cloud, &frame.cloud_layer);
  }
  return out;
}

std::vector<std::size_t> PlaceLoopCloser::candidates(const std::vector<double>& travel) const {
  const std::size_t k = travel.size() - 1;
  const auto recent = static_cast<std::size_t>(exclude_recent_.value());
  std::vector<std::size_t> out;
  double last = -kPlaceStride;
  for (std::size_t c = 0; c + recent <= k && travel[k] - travel[c] >= min_travel_.value(); ++c)
    if (travel[c] - last >= kPlaceStride) out.push_back(c), last = travel[c];
  return out;
}

std::optional<LoopClosure> PlaceLoopCloser::verify_and_close(const LoopInput& input, const std::vector<double>& travel, std::size_t c, const Pose2& guess,
                                                            double linear_window, double angular_window) const {
  const auto& frames = input.frames;
  const auto& poses = input.poses;
  const auto& submaps = input.submaps;
  const bool debug = std::getenv("SRF_CARTOGRAPHER_LOOP_DEBUG") != nullptr;
  const std::size_t k = frames.size() - 1;
  const double context = context_travel_.value();
  // 맞출 지도: 후보 앞뒤 context_travel m 안에 든 옛 묶음들을 후보 keyframe 좌표로 겹친 것. 자리로 (지금 자세 둘레) 고르면 안 된다 —
  //   밀린 채 그 자리에 겹쳐 그려진 다른 때의 묶음이 섞인다 (시험: 맞는 자리인데 점수 0.38)
  ProbabilityGrid target(input.resolution);
  for (std::size_t s = 0; s + 1 < submaps.size(); ++s) {
    const std::size_t last = submaps[s].first + submaps[s].count - 1;
    if (travel[k] - travel[last] < min_travel_.value()) continue;
    bool near = false;
    for (std::size_t i = submaps[s].first; i <= last && !near; ++i)
      near = std::abs(travel[c] - travel[i]) < context;
    if (near) target.overlay(*submaps[s].grid, compose(inverse(poses[c]), submaps[s].pose));
  }
  // 맞출 점: 최근 keyframe 들 (kLoopQueryTravel) — 지역 지도 전체 (context_travel) 는 처음 자리 둘레의 옛 지도보다 넓어 모르는 칸에 떨어진다 (시험: 맞는 자리인데 점수 0.54)
  ScanPoints recent;
  for (std::size_t i = k + 1; i-- > 0 && travel[k] - travel[i] < kLoopQueryTravel;) {
    const Pose2 rel = compose(inverse(poses[k]), poses[i]);
    const double cs = std::cos(rel[2]), sn = std::sin(rel[2]);
    for (const auto* from : {&frames[i]->scan, &frames[i]->cloud})
      for (const auto& [px, py] : *from) recent.emplace_back(rel[0] + cs * px - sn * py, rel[1] + sn * px + cs * py);
  }
  ScanPoints query;
  sample(recent, 300, query);
  if (query.size() < 80 || target.empty() || thickness(query) < kLoopMinSpread) return std::nullopt;
  const auto [found, score] = srf_cartographer::match(target, query, guess, linear_window, angular_window, 0.0, 0.0);
  if (debug) node_->logger().info("LOOP %s keyframe %zu ↔ %zu · 점 %zu · 점수 %.3f", description().c_str(), c, k, query.size(), score);
  if (score < min_score_.value()) return std::nullopt;
  {  // 옮기는 양: 고리를 도는 동안 쌓일 만한 밀림 (지나온 길의 10 % · 1°/m, 많아야 max_correction · max_correction_angle) 까지만 —
    //   같은 모양의 다른 곳 (복도 · 되풀이 무늬 · 마주 보는 같은 꼴 벽) 은 descriptor 문턱 · 매칭 점수를 넘기도 한다 (시뮬: 12 m 떨어진 곳이 거리 0.086 · 점수 0.73). 이것이 막는다
    const double length = travel[k] - travel[c];
    const Pose2 step = compose(inverse(compose(inverse(poses[c]), poses[k])), found);
    if (std::hypot(step[0], step[1]) > std::min(max_correction_.value(), kPlaceDriftBase + kPlaceDriftPerMeter * length) ||
        std::abs(step[2]) > std::min(max_correction_angle_.value(), kPlaceDriftBaseAngle + kPlaceDriftAnglePerMeter * length)) {
      if (debug) node_->logger().info("LOOP keyframe %zu ↔ %zu: 옮길 양 %.2f m %.1f° 가 고리 %.1f m 의 밀림보다 크다 — 버림", c, k, std::hypot(step[0], step[1]), step[2] / kDeg, length);
      return std::nullopt;
    }
  }
  std::vector<PoseGraphEdge> loops = input.loops;
  loops.push_back({c, k, found, kPlaceLoopSigma, score});  // loop 이음: 옛 keyframe ↔ 지금 keyframe
  auto optimized = solve(input, loops);
  if (!optimized) {
    if (debug) node_->logger().info("LOOP keyframe %zu ↔ %zu: 풀고 나서도 어긋난다 — 버림", c, k);
    return std::nullopt;
  }
  return LoopClosure{std::move(*optimized), std::move(loops), frames[c]->submap, score};
}

void ScanContextLoopCloser::configure(srf_engine::Node& node, const std::string& slot) {
  PlaceLoopCloser::configure(node, slot);
  num_rings_ = node.declare_parameter<std::int64_t>(slot + ".num_rings", 20, [](const std::int64_t& v) { return v > 0 && v <= 200; });
  num_sectors_ = node.declare_parameter<std::int64_t>(slot + ".num_sectors", 60, [](const std::int64_t& v) { return v >= 4 && v <= 720; });
  sc_threshold_ = node.declare_parameter<double>(slot + ".sc_threshold", 0.2, [](const double& v) { return v > 0.0 && v < 1.0; });
}

std::optional<LoopClosure> ScanContextLoopCloser::find(const LoopInput& input) const {
  const auto travel = travel_of(input.poses);
  if (!may_try(input, travel)) return std::nullopt;
  const auto list = candidates(travel);
  if (list.empty()) return std::nullopt;
  const int rings = static_cast<int>(num_rings_.value()), sectors = static_cast<int>(num_sectors_.value());
  const double radius = max_radius_.value();
  std::lock_guard<std::mutex> lock(cache_mutex_);
  const std::array<double, 5> settings{static_cast<double>(rings), static_cast<double>(sectors), radius, context_travel_.value(), input.resolution};
  if (cache_first_ != input.frames.front().get() || cache_settings_ != settings) cache_.clear(), cache_first_ = input.frames.front().get(), cache_settings_ = settings;
  // 옛 keyframe 은 한 번 만들어 둔다 (그 뒤 loop 로 옮겨져도 지역 지도 안의 모양은 거의 그대로). 지금 것은 매번
  const auto descriptor = [&](std::size_t i) -> const ScanContext& {
    auto it = cache_.find(i);
    if (it == cache_.end()) it = cache_.emplace(i, make_scan_context(local_map(input, travel, i), rings, sectors, radius)).first;
    return it->second;
  };
  const ScanContext query = make_scan_context(local_map(input, travel, travel.size() - 1), rings, sectors, radius);
  // ring key 가 가까운 num_candidates 개 (원문은 KD-tree — keyframe 수천 개까지는 다 재도 1 ms 안)
  std::vector<std::pair<double, std::size_t>> near;
  near.reserve(list.size());
  for (const auto c : list) near.emplace_back(ring_key_distance(query, descriptor(c)), c);
  const auto keep = std::min<std::size_t>(near.size(), static_cast<std::size_t>(num_candidates_.value()));
  std::partial_sort(near.begin(), near.begin() + static_cast<std::ptrdiff_t>(keep), near.end());
  double best = 1.0, yaw = 0.0;
  std::size_t best_c = 0;
  for (std::size_t i = 0; i < keep; ++i) {
    const auto [distance, turn] = scan_context_distance(query, descriptor(near[i].second));
    if (distance < best) best = distance, yaw = turn, best_c = near[i].second;
  }
  if (std::getenv("SRF_CARTOGRAPHER_LOOP_DEBUG") != nullptr)
    node_->logger().info("LOOP ScanContext keyframe %zu: 가장 닮은 %zu (거리 %.3f · yaw %.1f°)", travel.size() - 1, best_c, best, yaw / kDeg);
  if (best > sc_threshold_.value()) return std::nullopt;
  const double angular = std::max(10.0 * kDeg, 2.0 * 2.0 * std::numbers::pi / sectors);  // sector 하나 넓이의 두 배 (yaw 는 sector 단위)
  return verify_and_close(input, travel, best_c, Pose2{0.0, 0.0, yaw}, kScanContextLinearWindow, angular);
}

void MapClosuresLoopCloser::configure(srf_engine::Node& node, const std::string& slot) {
  PlaceLoopCloser::configure(node, slot);
  resolution_ = node.declare_parameter<double>(slot + ".mc_resolution", 0.05, [](const double& v) { return v >= 0.02 && v <= 1.0; });
  density_threshold_ = node.declare_parameter<double>(slot + ".mc_density_threshold", 0.05, [](const double& v) { return v >= 0.0 && v < 1.0; });
  hamming_threshold_ = node.declare_parameter<std::int64_t>(slot + ".mc_hamming_threshold", 50, [](const std::int64_t& v) { return v > 0 && v < 256; });
  min_inliers_ = node.declare_parameter<std::int64_t>(slot + ".mc_min_inliers", 6, [](const std::int64_t& v) { return v >= 2; });
}

std::optional<LoopClosure> MapClosuresLoopCloser::find(const LoopInput& input) const {
  const auto travel = travel_of(input.poses);
  if (!may_try(input, travel)) return std::nullopt;
  const auto list = candidates(travel);
  if (list.empty()) return std::nullopt;
  const double radius = max_radius_.value(), pixel = resolution_.value(), density = density_threshold_.value();
  std::lock_guard<std::mutex> lock(cache_mutex_);
  const std::array<double, 5> settings{radius, pixel, density, context_travel_.value(), input.resolution};
  if (cache_first_ != input.frames.front().get() || cache_settings_ != settings) cache_.clear(), cache_first_ = input.frames.front().get(), cache_settings_ = settings;
  const PlaceFeatures query = make_place_features(local_map(input, travel, travel.size() - 1), radius, pixel, density);
  // 옛 지역 지도마다 특징을 맞춰 RANSAC inlier 가 가장 많은 것 (원문은 HBST 나무로 찾는다 — 여기는 다 잰다)
  std::optional<PlaceMatch> best;
  std::size_t best_c = 0;
  const int hamming = static_cast<int>(hamming_threshold_.value());
  for (const auto c : list) {
    auto it = cache_.find(c);
    if (it == cache_.end()) it = cache_.emplace(c, make_place_features(local_map(input, travel, c), radius, pixel, density)).first;
    const auto found = match_place_features(query, it->second, hamming, kMapClosuresInlierPixels * pixel);
    if (found && (!best || found->inliers > best->inliers)) best = found, best_c = c;
  }
  if (std::getenv("SRF_CARTOGRAPHER_LOOP_DEBUG") != nullptr && best)
    node_->logger().info("LOOP MapClosures keyframe %zu: inlier 가 가장 많은 %zu (%zu 개 · 특징 %zu)", travel.size() - 1, best_c, best->inliers, query.at.size());
  if (!best || best->inliers < static_cast<std::size_t>(min_inliers_.value())) return std::nullopt;
  return verify_and_close(input, travel, best_c, best->candidate_from_query, kMapClosuresLinearWindow, kMapClosuresAngularWindow);
}

void VisualLoopCloser::configure(srf_engine::Node& node, const std::string& slot) {
  LoopCloser::configure(node, slot);
  min_travel_ = shared_parameter<double>(node, slot + ".min_travel", 3.0, [](const double& v) { return v > 0.0; });
  min_inliers_ = node.declare_parameter<std::int64_t>(slot + ".visual_min_inliers", 18, [](const std::int64_t& v) { return v >= kVisualMinInliers; });
  robust_kernel_ = node.declare_parameter<double>(slot + ".visual_robust_kernel", 0.0, [](const double& v) { return v >= 0.0 && std::isfinite(v); });
  confirm_ = node.declare_parameter<std::int64_t>(slot + ".visual_confirm", 0, [](const std::int64_t& v) { return v >= 0 && v <= static_cast<std::int64_t>(kConfirmReach); });
}

std::optional<LoopClosure> VisualLoopCloser::find(const LoopInput& input) const {
  const auto& frames = input.frames;
  const auto& poses = input.poses;
  if (frames.size() < 20 || input.submaps.size() < 2) return std::nullopt;
  const std::size_t k = frames.size() - 1;
  const auto travel = travel_of(poses);
  if (!input.loops.empty() && travel[k] - travel[input.loops.back().to] < kLoopRepeatTravel) return std::nullopt;
  if (!frames[k]->visual) return std::nullopt;
  const bool debug = std::getenv("SRF_CARTOGRAPHER_LOOP_DEBUG") != nullptr;
  // 옛 keyframe 모두 (자리 0.2 m · 방향 10° 마다 하나) — 밀림 한도 안이고 보는 방향이 60° 안이면 견준다: 화각이 겹칠 수 있는 것만
  std::size_t best = k;
  std::optional<VisualMotion> found;
  std::optional<std::size_t> last;
  std::size_t tried = 0;
  for (std::size_t c = 0; c < k && travel[k] - travel[c] >= min_travel_.value(); ++c) {
    if (!frames[c]->visual) continue;
    if (last && travel[c] - travel[*last] < kPlaceStride && std::abs(wrap_angle(poses[c][2] - poses[*last][2])) < 10.0 * kDeg) continue;
    last = c;
    const Pose2 apart = compose(inverse(poses[c]), poses[k]);
    const double length = travel[k] - travel[c];
    if (std::hypot(apart[0], apart[1]) > kVisualLoopReach + kPlaceDriftPerMeter * length || std::abs(apart[2]) > 60.0 * kDeg) continue;
    ++tried;
    if (const auto motion = visual_motion(*frames[c]->visual, *frames[k]->visual, true); motion && (!found || motion->inliers > found->inliers)) found = motion, best = c;
  }
  if (debug) node_->logger().info("LOOP 영상 keyframe %zu: %zu 장과 견줌 · 가장 많이 맞은 %zu (짝 %d · 특징점 %zu)", k, tried, best, found ? found->inliers : 0, frames[k]->visual->features.size());
  if (!found || found->inliers < min_inliers_.value()) return std::nullopt;
  const Pose2 step = compose(inverse(compose(inverse(poses[best]), poses[k])), found->motion);
  const double length = travel[k] - travel[best];
  const auto reject = [&](const char* why) {
    if (input.rejected != nullptr) ++*input.rejected;
    if (!debug && warned_ >= 0.0 && std::abs(travel[k] - warned_) < 1.0) return;  // 같은 곳에서 장마다 적지 않는다
    warned_ = travel[k];
    node_->logger().warn("Cartographer: loop 버림 — keyframe %zu ↔ %zu (짝 %d) 가 %.2f m %.1f° 어긋난다 (고리 %.1f m): %s", best, k, found->inliers, std::hypot(step[0], step[1]), step[2] / kDeg, length, why);
  };
  if (std::hypot(step[0], step[1]) > kPlaceDriftBase + kPlaceDriftPerMeter * length || std::abs(step[2]) > kPlaceDriftBaseAngle + kPlaceDriftAnglePerMeter * length) {
    reject("그 거리에 쌓일 수 있는 밀림보다 크다");
    return std::nullopt;
  }
  // 확인: 바로 앞 keyframe 들도 그곳을 보고 같은 자리라고 하나 (한 장만의 착각을 거른다. 닮은 곳을 내내 본 것은 못 거른다)
  std::int64_t agreed = 0;
  for (std::size_t j = k; j-- > 0 && k - j <= kConfirmReach && agreed < confirm_.value();) {
    if (!frames[j]->visual) continue;
    const auto other = visual_motion(*frames[best]->visual, *frames[j]->visual, true);
    if (!other) continue;
    const Pose2 off = compose(inverse(compose(other->motion, compose(inverse(poses[j]), poses[k]))), found->motion);
    agreed += std::hypot(off[0], off[1]) < kConfirmLinear && std::abs(off[2]) < kConfirmAngular;
  }
  if (agreed < confirm_.value()) {
    reject("앞의 keyframe 들이 같은 말을 하지 않는다");
    return std::nullopt;
  }
  auto loops = input.loops;
  loops.push_back({best, k, found->motion, kPlaceLoopSigma, 1.0 + found->inliers});  // 지도로 맞춘 점수 (0 ~ 1) 보다 늘 믿고, 영상끼리는 짝이 많은 쪽
  auto optimized = solve(input, loops, robust_kernel_.value());
  if (!optimized) {
    reject("풀고 나서도 어긋난다");
    return std::nullopt;
  }
  return LoopClosure{std::move(*optimized), std::move(loops), frames[best]->submap, static_cast<double>(found->inliers)};
}

}  // namespace srf_cartographer
