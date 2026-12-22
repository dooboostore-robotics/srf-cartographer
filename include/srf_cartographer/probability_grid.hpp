#pragma once

#include <array>
#include <cstddef>
#include <cstdint>
#include <optional>
#include <unordered_map>
#include <unordered_set>
#include <utility>
#include <vector>

#include "srf_engine/msgs.hpp"

namespace srf_cartographer {

// cartographer의 ProbabilityGrid 흉내: 칸마다 "벽일 확률"을 log-odds로 쌓는 2D 격자.
// 칸은 필요할 때만 생긴다 (unordered_map). 스캔 매칭이 자주 읽는 확률은 같이 캐시한다.
class ProbabilityGrid {
 public:
  static constexpr double kHit = 0.85;
  static constexpr double kMiss = -0.4;
  static constexpr double kLimitLow = -2.0;
  static constexpr double kLimitHigh = 3.5;

  explicit ProbabilityGrid(double resolution) : resolution_(resolution) {}

  [[nodiscard]] double resolution() const { return resolution_; }
  [[nodiscard]] bool empty() const { return cells_.empty(); }
  [[nodiscard]] std::size_t size() const { return cells_.size(); }

  [[nodiscard]] std::pair<int, int> cell(double x, double y) const;

  // (x, y)에서 벽일 확률을 둘레 네 칸 중심에서 이중선형 보간한다 (스캔 매칭 점수가 칸 경계에서 계단처럼
  // 튀지 않게). 모르는 칸은 0.5.
  [[nodiscard]] double probability(double x, double y) const;
  // 그 점이 든 칸 하나의 확률 (보간 없이)
  [[nodiscard]] double probability_at(double x, double y) const {
    const auto [i, j] = cell(x, y);
    return probability_cell(i, j);
  }

  // 센서 위치에서 각 끝점까지 레이를 그어, 지나간 칸은 빈 곳 쪽으로, 끝점 칸은 벽 쪽으로.
  // sensor/hits는 같은 좌표계(보통 map)의 미터 단위다.
  void insert(std::pair<double, double> sensor, const std::vector<std::pair<double, double>>& hits);

  // 라이다 평면에 안 걸리는 점 (클라우드에서 온 것 — 책상 상판 · 낮은 턱): 레이 없이 끝점 칸만 벽 쪽으로, 그리고 그 칸은 insert 가 빈 곳으로 깎지 않는다
  // (라이다는 그 높이를 못 봐서 지나갈 때마다 지워 버린다).
  // 그 칸을 지우는 것은 같은 센서가 그 칸의 바닥을 봤을 때뿐이다 (floor) — 빈 곳 쪽으로 넘어가면 보호도 푼다. 지나가는 광선은 못 지운다 (낮은 물체 위로 지나갔을 수 있다)
  // sensor 를 주면 (센서가 그 높이 구간 안에 있을 때) sensor → 끝점 사이 칸을 빈 곳 쪽으로 — 라이다 없는 로봇 (드론) 의 지도에 빈 칸이 생긴다
  // floor: 바닥이 보인 점 — sensor 에서 거기까지와 그 칸을 빈 곳 쪽으로 (벽이 안 보이는 방 한가운데도 빈 칸이 된다)
  void insert_points(const std::vector<std::pair<double, double>>& hits, std::optional<std::pair<double, double>> sensor = std::nullopt,
                     const std::vector<std::pair<double, double>>& floor = {});
  // 점마다 센서가 다를 때 (카메라 여럿을 합친 구름 — vp_*): hit_sensors · floor_sensors 는 hits · floor 와 같은 수, nullopt 인 점은 광선 없이
  void insert_points(const std::vector<std::pair<double, double>>& hits, const std::vector<std::optional<std::pair<double, double>>>& hit_sensors,
                     const std::vector<std::pair<double, double>>& floor, const std::vector<std::optional<std::pair<double, double>>>& floor_sensors);

  // 다른 격자 (자기 좌표계 — 묶음 지도) 를 pose (x, y, yaw) 로 옮겨 겹친다: 칸마다 log-odds 를 더하고 넣은 칸 (held) 도 옮긴다.
  //   결과 칸마다 거꾸로 옮겨 layer 의 칸을 읽는다 — 돌려 놓아도 벽에 구멍이 안 난다
  void overlay(const ProbabilityGrid& layer, const std::array<double, 3>& pose);

  // 닿은 칸을 모두 담는 가장 작은 사각형으로 OccupancyGrid를 만든다 (확률 0~100, 닿지 않은 칸 -1).
  [[nodiscard]] srf_engine::msgs::OccupancyGrid to_message(const srf_engine::msgs::Header& header) const;

  // 저장한 지도(map_server)로 만든다: 칸 중심을 이 격자의 칸에 놓는다. 지도 origin의 회전은 무시한다.
  static ProbabilityGrid from_message(const srf_engine::msgs::OccupancyGrid& grid);

 private:
  struct Entry {
    double log_odds = 0.0;
    double probability = 0.5;
  };

  static std::uint64_t key(int x, int y);
  static std::pair<int, int> decode(std::uint64_t value);
  [[nodiscard]] double probability_cell(int x, int y) const;
  static double probability_of_log_odds(double log_odds);
  void add(int x, int y, double amount);
  void add_key(std::uint64_t key_value, double amount);

  // 브레젠험 직선: start부터 end 앞까지의 칸 (레이가 지나간 칸).
  static void add_line(int x, int y, int x1, int y1, std::unordered_set<std::uint64_t>& out);

  double resolution_;
  std::unordered_map<std::uint64_t, Entry> cells_;
  std::unordered_set<std::uint64_t> held_;  // insert_points 가 넣은 칸
};

}  // namespace srf_cartographer
