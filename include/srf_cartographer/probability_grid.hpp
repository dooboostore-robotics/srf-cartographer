#pragma once

#include <cstddef>
#include <cstdint>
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

  // 센서 위치에서 각 끝점까지 레이를 그어, 지나간 칸은 빈 곳 쪽으로, 끝점 칸은 벽 쪽으로.
  // sensor/hits는 같은 좌표계(보통 map)의 미터 단위다.
  void insert(std::pair<double, double> sensor, const std::vector<std::pair<double, double>>& hits);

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
};

}  // namespace srf_cartographer
