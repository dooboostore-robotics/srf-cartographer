#include "srf_cartographer/probability_grid.hpp"

#include <algorithm>
#include <cmath>
#include <cstdlib>

namespace srf_cartographer {

std::pair<int, int> ProbabilityGrid::cell(double x, double y) const {
  return {static_cast<int>(std::floor(x / resolution_)), static_cast<int>(std::floor(y / resolution_))};
}

double ProbabilityGrid::probability(double x, double y) const {
  const double u = x / resolution_ - 0.5;
  const double v = y / resolution_ - 0.5;
  const int i = static_cast<int>(std::floor(u));
  const int j = static_cast<int>(std::floor(v));
  const double fu = u - i;
  const double fv = v - j;
  return probability_cell(i, j) * (1.0 - fu) * (1.0 - fv) +
         probability_cell(i + 1, j) * fu * (1.0 - fv) +
         probability_cell(i, j + 1) * (1.0 - fu) * fv +
         probability_cell(i + 1, j + 1) * fu * fv;
}

void ProbabilityGrid::insert(std::pair<double, double> sensor, const std::vector<std::pair<double, double>>& hits) {
  if (hits.empty()) {
    return;
  }
  const auto start = cell(sensor.first, sensor.second);
  std::unordered_set<std::uint64_t> ends;
  std::unordered_set<std::uint64_t> misses;
  ends.reserve(hits.size());
  misses.reserve(hits.size() * 32);
  for (const auto& hit : hits) {
    const auto end = cell(hit.first, hit.second);
    const std::uint64_t end_key = key(end.first, end.second);
    ends.insert(end_key);
    add_line(start.first, start.second, end.first, end.second, misses);
  }
  for (const std::uint64_t key_value : misses) {
    if (ends.find(key_value) == ends.end() && held_.find(key_value) == held_.end()) {
      add_key(key_value, kMiss);
    }
  }
  for (const std::uint64_t key_value : ends) {
    add_key(key_value, kHit);
  }
}

void ProbabilityGrid::insert_points(const std::vector<std::pair<double, double>>& hits, std::optional<std::pair<double, double>> sensor,
                                    const std::vector<std::pair<double, double>>& floor) {
  insert_points(hits, std::vector<std::optional<std::pair<double, double>>>(hits.size(), sensor), floor,
                std::vector<std::optional<std::pair<double, double>>>(floor.size(), sensor));
}

void ProbabilityGrid::insert_points(const std::vector<std::pair<double, double>>& hits, const std::vector<std::optional<std::pair<double, double>>>& hit_sensors,
                                    const std::vector<std::pair<double, double>>& floor, const std::vector<std::optional<std::pair<double, double>>>& floor_sensors,
                                    const std::vector<std::pair<double, double>>& seen) {
  std::unordered_set<std::uint64_t> ends;
  std::unordered_set<std::uint64_t> misses;
  std::unordered_set<std::uint64_t> bare;  // 바닥이 보인 칸
  for (std::size_t i = 0; i < hits.size(); ++i) {
    const auto end = cell(hits[i].first, hits[i].second);
    ends.insert(key(end.first, end.second));
    if (i < hit_sensors.size() && hit_sensors[i]) {
      const auto start = cell(hit_sensors[i]->first, hit_sensors[i]->second);
      add_line(start.first, start.second, end.first, end.second, misses);
    }
  }
  for (std::size_t i = 0; i < floor.size(); ++i) {  // 바닥이 보인 곳: 그 센서에서 거기까지 · 그 칸도 비었다 (센서가 없는 바닥 점은 안 쓴다)
    if (i >= floor_sensors.size() || !floor_sensors[i]) continue;
    const auto start = cell(floor_sensors[i]->first, floor_sensors[i]->second);
    const auto end = cell(floor[i].first, floor[i].second);
    add_line(start.first, start.second, end.first, end.second, misses);
    bare.insert(key(end.first, end.second));
  }
  std::unordered_set<std::uint64_t> walls = ends;  // 이번에 벽 점이 보인 칸
  for (const auto& p : seen) {
    const auto [i, j] = cell(p.first, p.second);
    walls.insert(key(i, j));
  }
  for (const std::uint64_t key_value : misses) {  // 광선이 지나간 칸: 넣은 칸 (held_) 은 안 깎는다 — 광선이 낮은 물체 위로 지나갔을 수 있다
    if (ends.find(key_value) == ends.end() && bare.find(key_value) == bare.end() && held_.find(key_value) == held_.end()) add_key(key_value, kMiss);
  }
  for (const std::uint64_t key_value : bare) {  // 바닥이 보인 바로 그 칸: 넣은 칸도 깎는다 (잘못 찍힌 점 — 깊이 노이즈 · 뜬 바닥 — 이 다시 보면 지워진다), 빈 곳 쪽이 되면 보호도 푼다
    if (ends.find(key_value) != ends.end()) continue;
    if (held_.count(key_value) != 0 && beside(key_value, [&](std::uint64_t k) { return walls.count(k) != 0; })) continue;
    add_key(key_value, kMiss);
    Entry& entry = cells_[key_value];
    entry.bare += kMiss;
    if (entry.log_odds < 0.0) held_.erase(key_value);
  }
  for (const std::uint64_t key_value : ends) {
    add_key(key_value, kHit);
    held_.insert(key_value);
  }
}

void ProbabilityGrid::overlay(const ProbabilityGrid& layer, const std::array<double, 3>& pose) {
  if (layer.cells_.empty()) return;
  const double c = std::cos(pose[2]), s = std::sin(pose[2]), r = layer.resolution_;
  const auto moved = [&](std::uint64_t key_value) {  // layer 칸 중심 → 이 격자의 칸
    const auto [i, j] = decode(key_value);
    const double lx = (i + 0.5) * r, ly = (j + 0.5) * r;
    return cell(pose[0] + c * lx - s * ly, pose[1] + s * lx + c * ly);
  };
  struct Added {
    double log_odds = 0.0, bare = 0.0;
    bool held = false;
  };
  std::unordered_map<std::uint64_t, Added> added;  // 이 격자의 칸 → 더할 것
  // 빈 칸 · 모르는 쪽: 결과 칸마다 거꾸로 옮겨 읽는다 (돌려도 빈 곳에 구멍이 안 난다)
  int i0 = 1 << 30, j0 = 1 << 30, i1 = -(1 << 30), j1 = -(1 << 30);
  for (const auto& [key_value, entry] : layer.cells_) {
    (void)entry;
    const auto [i, j] = moved(key_value);
    i0 = std::min(i0, i), j0 = std::min(j0, j), i1 = std::max(i1, i), j1 = std::max(j1, j);
  }
  for (int i = i0 - 1; i <= i1 + 1; ++i)
    for (int j = j0 - 1; j <= j1 + 1; ++j) {
      const double dx = (i + 0.5) * resolution_ - pose[0], dy = (j + 0.5) * resolution_ - pose[1];
      const auto [li, lj] = layer.cell(c * dx + s * dy, -s * dx + c * dy);
      const auto found = layer.cells_.find(key(li, lj));
      if (found != layer.cells_.end() && found->second.log_odds <= 0.0) added[key(i, j)] = {found->second.log_odds, found->second.bare, layer.held_.count(found->first) != 0};
    }
  // 벽 쪽 칸: 칸마다 앞으로 옮겨 찍는다 (한 칸 두께 벽도 끊기지 않는다) — 같은 칸의 빈 값보다 앞선다
  for (const auto& [key_value, entry] : layer.cells_) {
    if (entry.log_odds <= 0.0) continue;
    const auto [i, j] = moved(key_value);
    auto& slot = added[key(i, j)];
    if (slot.log_odds <= 0.0 || entry.log_odds > slot.log_odds) slot.log_odds = entry.log_odds;
    slot.held = slot.held || layer.held_.count(key_value) != 0;
  }
  for (const auto& [key_value, value] : added) {
    Entry& entry = cells_[key_value];
    if (value.held) {
      add_key(key_value, value.log_odds - entry.passed);
      entry.passed = 0.0;
      held_.insert(key_value);
    } else if (value.log_odds < 0.0 && held_.count(key_value) != 0) {
      const auto wall = [&](std::uint64_t k) {
        const auto found = added.find(k);
        return found != added.end() && found->second.held && found->second.log_odds > 0.0;
      };
      if (beside(key_value, wall)) continue;
      add_key(key_value, value.bare);
      if (entry.log_odds < 0.0) held_.erase(key_value);
    } else {
      const double changed = add_key(key_value, value.log_odds);
      if (value.log_odds < 0.0 && value.bare == 0.0) entry.passed += changed;
    }
  }
}

srf_engine::msgs::OccupancyGrid ProbabilityGrid::to_message(const srf_engine::msgs::Header& header) const {
  srf_engine::msgs::OccupancyGrid message;
  message.header = header;
  message.info.map_load_time = header.stamp;
  message.info.resolution = resolution_;
  if (cells_.empty()) {
    message.info.width = 0;
    message.info.height = 0;
    message.info.origin = srf_engine::msgs::Pose{};
    message.info.origin.orientation.w = 1.0;
    return message;
  }
  int x0 = 0;
  int y0 = 0;
  int x1 = 0;
  int y1 = 0;
  bool first = true;
  for (const auto& [key_value, entry] : cells_) {
    (void)entry;
    const auto [x, y] = decode(key_value);
    if (first) {
      x0 = x1 = x;
      y0 = y1 = y;
      first = false;
    } else {
      x0 = std::min(x0, x);
      y0 = std::min(y0, y);
      x1 = std::max(x1, x);
      y1 = std::max(y1, y);
    }
  }
  const int width = x1 - x0 + 1;
  const int height = y1 - y0 + 1;
  message.info.width = static_cast<std::uint32_t>(width);
  message.info.height = static_cast<std::uint32_t>(height);
  message.info.origin.position.x = x0 * resolution_;
  message.info.origin.position.y = y0 * resolution_;
  message.info.origin.orientation.w = 1.0;
  message.data.assign(static_cast<std::size_t>(width) * static_cast<std::size_t>(height),
                      static_cast<std::int8_t>(-1));
  for (const auto& [key_value, entry] : cells_) {
    const auto [x, y] = decode(key_value);
    const int i = x - x0;
    const int j = y - y0;
    message.data[static_cast<std::size_t>(j) * static_cast<std::size_t>(width) + static_cast<std::size_t>(i)] =
        static_cast<std::int8_t>(std::lround(entry.probability * 100.0));
  }
  return message;
}

ProbabilityGrid ProbabilityGrid::from_message(const srf_engine::msgs::OccupancyGrid& grid) {
  ProbabilityGrid made(grid.info.resolution);
  const auto& info = grid.info;
  if (info.width == 0 || info.height == 0 || !(info.resolution > 0.0) ||
      grid.data.size() < static_cast<std::size_t>(info.width) * info.height) {  // 밖에서 온 메시지: 크기를 믿지 않는다
    return made;
  }
  for (std::uint32_t j = 0; j < info.height; ++j) {
    for (std::uint32_t i = 0; i < info.width; ++i) {
      const std::int8_t value = grid.data[static_cast<std::size_t>(j) * info.width + i];
      if (value < 0) {
        continue;
      }
      const double p = std::min(0.99, std::max(0.01, static_cast<double>(value) / 100.0));
      const double log_odds = std::log(p / (1.0 - p));
      const double x = info.origin.position.x + (static_cast<double>(i) + 0.5) * info.resolution;
      const double y = info.origin.position.y + (static_cast<double>(j) + 0.5) * info.resolution;
      const auto cell_index = made.cell(x, y);
      made.add(cell_index.first, cell_index.second, log_odds);
    }
  }
  return made;
}

std::uint64_t ProbabilityGrid::key(int x, int y) {
  return (static_cast<std::uint64_t>(static_cast<std::uint32_t>(x)) << 32) |
         static_cast<std::uint64_t>(static_cast<std::uint32_t>(y));
}

std::pair<int, int> ProbabilityGrid::decode(std::uint64_t value) {
  return {static_cast<std::int32_t>(value >> 32), static_cast<std::int32_t>(value & 0xffffffffu)};
}

bool ProbabilityGrid::beside(std::uint64_t key_value, const std::function<bool(std::uint64_t)>& wall) {
  const auto [x, y] = decode(key_value);
  for (int i = x - 1; i <= x + 1; ++i)
    for (int j = y - 1; j <= y + 1; ++j)
      if (wall(key(i, j))) return true;
  return false;
}

double ProbabilityGrid::probability_cell(int x, int y) const {
  const auto found = cells_.find(key(x, y));
  return found == cells_.end() ? 0.5 : found->second.probability;
}

double ProbabilityGrid::probability_of_log_odds(double log_odds) { return 1.0 - 1.0 / (1.0 + std::exp(log_odds)); }

double ProbabilityGrid::add(int x, int y, double amount) {
  auto [found, inserted] = cells_.try_emplace(key(x, y));
  (void)inserted;
  const double before = found->second.log_odds;
  found->second.log_odds = std::min(kLimitHigh, std::max(kLimitLow, before + amount));
  found->second.probability = probability_of_log_odds(found->second.log_odds);
  return found->second.log_odds - before;
}

double ProbabilityGrid::add_key(std::uint64_t key_value, double amount) {
  const auto [x, y] = decode(key_value);
  return add(x, y, amount);
}

void ProbabilityGrid::add_line(int x, int y, int x1, int y1, std::unordered_set<std::uint64_t>& out) {
  const int dx = std::abs(x1 - x);
  const int dy = -std::abs(y1 - y);
  const int sx = x < x1 ? 1 : -1;
  const int sy = y < y1 ? 1 : -1;
  int error = dx + dy;
  while (x != x1 || y != y1) {
    out.insert(key(x, y));
    const int e2 = 2 * error;
    if (e2 >= dy) {
      error += dy;
      x += sx;
    }
    if (e2 <= dx) {
      error += dx;
      y += sy;
    }
  }
}

}  // namespace srf_cartographer
