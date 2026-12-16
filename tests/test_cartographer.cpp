#include <cmath>
#include <cstdint>
#include <string>
#include <numbers>
#include <utility>
#include <vector>

#include "srf_cartographer/nodes/cartographer_node.hpp"
#include "srf_cartographer/probability_grid.hpp"
#include "srf_cartographer/scan_matcher.hpp"
#include "srf_engine/context.hpp"
#include "srf_engine/node.hpp"

#include "test_framework.hpp"

namespace {

using srf_cartographer::Pose2;
using srf_cartographer::ProbabilityGrid;
using srf_cartographer::ScanPoints;

std::vector<std::pair<double, double>> walls() {
  std::vector<std::pair<double, double>> points;
  for (int index = 0; index < 40; ++index) {
    const double t = 0.025 + 0.05 * static_cast<double>(index);  // 칸 중심 (0.025 .. 1.975)
    points.emplace_back(0.025, t);
    points.emplace_back(1.975, t);
    points.emplace_back(t, 0.025);
    points.emplace_back(t, 1.975);
  }
  return points;
}

ProbabilityGrid room_grid() {
  ProbabilityGrid grid(0.05);
  grid.insert({1.0, 1.0}, walls());
  return grid;
}

ScanPoints room_scan(const Pose2& sensor) {
  ScanPoints points;
  for (const auto& wall : walls()) {
    // map 점을 센서 좌표로: 센서 자세의 역변환
    const double dx = wall.first - sensor[0];
    const double dy = wall.second - sensor[1];
    const double c = std::cos(sensor[2]);
    const double s = std::sin(sensor[2]);
    points.emplace_back(c * dx + s * dy, -s * dx + c * dy);
  }
  return points;
}

}  // namespace

SRF_TEST(probability_grid_marks_walls_and_clears_free_space) {
  auto grid = room_grid();
  CHECK(!grid.empty());
  CHECK(grid.probability(0.025, 1.025) > 0.65);   // 벽 (칸 중심)
  CHECK(grid.probability(0.5, 1.0) < 0.45);   // 빈 곳
}

SRF_TEST(probability_grid_message_roundtrip) {
  auto grid = room_grid();
  const auto message = grid.to_message(srf_engine::msgs::Header{1.0, "map"});
  CHECK(message.info.width > 0);
  CHECK(message.info.height > 0);
  CHECK_EQ(message.data.size(), static_cast<std::size_t>(message.info.width) * message.info.height);
  CHECK_EQ(message.header.frame_id, std::string("map"));
  auto back = ProbabilityGrid::from_message(message);
  CHECK(back.probability(0.025, 1.025) > 0.6);
  CHECK(back.probability(0.5, 1.0) < 0.5);
}

SRF_TEST(scan_matcher_finds_the_true_pose_from_a_wrong_guess) {
  const auto grid = room_grid();
  const Pose2 truth{1.0, 1.0, 0.0};
  const auto scan = room_scan(truth);
  const Pose2 guess{1.06, 0.97, 0.05};  // 6cm, 3도쯤 틀린 예상
  const auto [found, value] = srf_cartographer::match(grid, scan, guess);
  CHECK_NEAR(truth[0], found[0], 0.015);
  CHECK_NEAR(truth[1], found[1], 0.015);
  CHECK_NEAR(truth[2], found[2], std::numbers::pi / 180.0);
  CHECK(value > 0.65);
}

SRF_TEST(cartographer_publish_period_is_live_and_scan_topic_is_read_only) {
  namespace rcl = srf_engine::msgs::rcl_interfaces;
  srf_engine::Context context;
  srf_cartographer::CartographerNode cartographer(context, "cartographer");
  srf_engine::Node client(context, "cartographer_client");
  rcl::SetParametersRequest request;
  rcl::Parameter p;
  p.name = "map_publish_period_sec";
  p.value.type = static_cast<std::uint8_t>(rcl::ParameterType::Double);
  p.value.double_value = 0.25;
  request.parameters.push_back(p);
  p = {};
  p.name = "scan_topic";
  p.value.type = static_cast<std::uint8_t>(rcl::ParameterType::String);
  p.value.string_value = "other";
  request.parameters.push_back(p);
  const auto response = client.call_service<rcl::SetParametersRequest, rcl::SetParametersResponse>("cartographer/set_parameters", request);
  CHECK_EQ(2U, response.results.size());
  if (response.results.size() == 2) {
    CHECK(response.results[0].successful);
    CHECK(!response.results[1].successful);
    CHECK(response.results[1].reason.find("읽기 전용") != std::string::npos);
  }
  bool found = false;
  for (const auto& timer : context.timers().stats())
    if (std::abs(timer.period - 0.25) < 1e-9) found = true;
  CHECK(found);
}
