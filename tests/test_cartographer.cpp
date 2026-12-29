#include <thread>
#include "srf_tf/tf_topics.hpp"
#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstdint>
#include <algorithm>
#include <any>
#include <array>
#include <atomic>
#include <filesystem>
#include <fstream>
#include <map>
#include <mutex>
#include <string>
#include <numbers>
#include <stdexcept>
#include <utility>
#include <vector>

#include "srf_cartographer/hole_filling.hpp"
#include "srf_cartographer/keyframe.hpp"
#include "srf_cartographer/map_merge.hpp"
#include "srf_cartographer/map_mesh.hpp"
#include "srf_cartographer/nodes/cartographer_node.hpp"
#include "srf_cartographer/nodes/map_merge_node.hpp"
#include "srf_cartographer/place_recognition.hpp"
#include "srf_cartographer/plugins/loop_closers.hpp"
#include "srf_cartographer/plugins/matchers.hpp"
#include "srf_cartographer/plugins/refiners.hpp"
#include "srf_cartographer/plugins/samplers.hpp"
#include "srf_cartographer/plugins/submaps.hpp"
#include "srf_cartographer/pose_graph.hpp"
#include "srf_cartographer/probability_grid.hpp"
#include "srf_cartographer/scan_matcher.hpp"
#include "srf_cartographer/visual_odometry.hpp"
#include "srf_engine/cloud_io.hpp"
#include "srf_engine/context.hpp"
#include "srf_engine/keyframe_cloud_io.hpp"
#include "srf_engine/math.hpp"
#include "srf_engine/node.hpp"
#include "srf_engine/time/simulated_time_source.hpp"
#include "srf_engine/util/json.hpp"
#include "srf_engine/action/action_client.hpp"
#include "srf_map/map_io.hpp"
#include "srf_map/nodes/map_marker_node.hpp"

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

SRF_TEST(probability_grid_overlay_places_a_turned_layer_without_holes) {
  srf_cartographer::ProbabilityGrid layer(0.05);
  std::vector<std::pair<double, double>> wall;
  for (int n = 0; n < 40; ++n) wall.emplace_back(1.025, -0.975 + 0.05 * n);  // x = 1 m 의 벽 (2 m)
  for (int seen = 0; seen < 3; ++seen) layer.insert({0.025, 0.025}, wall);
  srf_cartographer::ProbabilityGrid map(0.05);
  map.overlay(layer, {2.0, 1.0, std::numbers::pi / 6.0});  // 30° 돌려 (2, 1) 에
  std::size_t holes = 0;
  for (int n = 2; n < 38; ++n) {  // 옮긴 벽 위를 따라가며
    const double ly = -0.975 + 0.05 * n;
    const double x = 2.0 + std::cos(std::numbers::pi / 6.0) * 1.025 - std::sin(std::numbers::pi / 6.0) * ly;
    const double y = 1.0 + std::sin(std::numbers::pi / 6.0) * 1.025 + std::cos(std::numbers::pi / 6.0) * ly;
    holes += map.probability_at(x, y) < 0.65;
  }
  CHECK_EQ(0U, holes);
  CHECK(map.probability_at(2.0 + 0.4, 1.0 + 0.2) < 0.4);  // 센서와 벽 사이는 빈 칸으로 옮겨졌다
}

SRF_TEST(probability_grid_overlay_keeps_walls_that_other_layers_only_looked_past) {
  using srf_cartographer::ProbabilityGrid;
  const std::pair<double, double> eye{0.025, 0.025}, wall{1.025, 0.025}, far{2.025, 0.025};
  ProbabilityGrid seen(0.05), past(0.05), gone(0.05);
  for (int n = 0; n < 6; ++n) seen.insert_points({wall}, eye);
  for (int n = 0; n < 20; ++n) past.insert_points({far}, eye);        // 광선이 그 칸 위로 지나갔을 뿐이다
  for (int n = 0; n < 12; ++n) gone.insert_points({}, eye, {wall});   // 그 칸의 바닥이 보였다: 치운 물건이다
  const auto merged = [&](const std::vector<const ProbabilityGrid*>& layers) {
    ProbabilityGrid map(0.05);
    for (const auto* layer : layers) map.overlay(*layer, {0.0, 0.0, 0.0});
    return map.probability_at(wall.first, wall.second);
  };
  const double alone = merged({&seen});
  CHECK(alone > 0.9);
  CHECK_NEAR(alone, merged({&seen, &past, &past, &past}), 1e-9);
  CHECK_NEAR(alone, merged({&past, &past, &past, &seen}), 1e-9);  // 차례와 상관없다
  CHECK_NEAR(alone, merged({&past, &seen, &past}), 1e-9);
  CHECK(merged({&past}) < 0.3);
  CHECK(merged({&seen, &gone}) < 0.5);
  CHECK(merged({&seen, &past, &gone}) < 0.5);
  CHECK(merged({&seen, &gone, &seen}) > 0.5);  // 다시 놓았다
}

SRF_TEST(probability_grid_floor_does_not_erase_a_wall_seen_in_the_same_cloud) {
  using srf_cartographer::ProbabilityGrid;
  using Points = std::vector<std::pair<double, double>>;
  const std::pair<double, double> eye{0.025, 0.025}, wall{1.025, 0.025}, beside{1.075, 0.025}, apart{1.125, 0.025};
  const std::vector<std::optional<std::pair<double, double>>> from{eye};
  const auto after = [&](const Points& hits, const Points& seen, const std::pair<double, double>& floor) {  // 벽을 찍은 뒤, 바닥과 함께 hits · seen 이 보이는 장을 12 번
    ProbabilityGrid grid(0.05);
    for (int n = 0; n < 6; ++n) grid.insert_points({wall}, eye);
    for (int n = 0; n < 12; ++n) grid.insert_points(hits, std::vector<std::optional<std::pair<double, double>>>(hits.size(), eye), {floor}, from, seen);
    return grid;
  };
  CHECK(after({}, {wall}, wall).probability_at(wall.first, wall.second) > 0.9);      // 앞 물체에 가려 안 찍는 벽 점: 그 칸의 바닥이 벽을 못 지운다
  CHECK(after({}, {beside}, wall).probability_at(wall.first, wall.second) > 0.9);    // 옆 칸의 벽도
  CHECK(after({beside}, {}, wall).probability_at(wall.first, wall.second) > 0.9);    // 찍은 점이어도 같다
  CHECK(after({apart}, {apart}, wall).probability_at(wall.first, wall.second) < 0.35);  // 두 칸 떨어진 벽은 못 지킨다: 벽 가까이 있던 물건도 치우면 지워진다
  CHECK(after({}, {apart}, wall).probability_at(apart.first, apart.second) <= 0.5);  // seen 은 찍히지 않는다
  // 겹치기도 같은 규칙: 다른 묶음이 옆 칸에서 그 벽을 봤으면 그 묶음의 바닥이 안 지운다
  ProbabilityGrid first(0.05), shifted(0.05), gone(0.05);
  for (int n = 0; n < 6; ++n) first.insert_points({wall}, eye);
  for (int n = 0; n < 12; ++n) shifted.insert_points({beside}, from, {wall}, from), gone.insert_points({apart}, from, {wall}, from);
  for (const auto& [layer, kept] : {std::pair(&shifted, true), std::pair(&gone, false)}) {
    ProbabilityGrid map(0.05);
    map.overlay(first, {0.0, 0.0, 0.0}), map.overlay(*layer, {0.0, 0.0, 0.0});
    CHECK_EQ(kept, map.probability_at(wall.first, wall.second) > 0.5);
  }
}

SRF_TEST(pose_graph_closes_a_drifted_square_loop) {
  // 2 m 사각형을 40 걸음으로 돈다. 걸음마다 방향이 1° 씩 더 돈다고 잰 (odom 이 밀린) 이음 + 끝 → 처음 (같은 자리) loop 하나
  std::vector<srf_cartographer::Pose2> truth;
  for (int side = 0; side < 4; ++side)
    for (int step = 0; step < 10; ++step) {
      const double yaw = side * std::numbers::pi / 2.0;
      const double along = 0.2 * step;
      const double corners[4][2] = {{0, 0}, {2, 0}, {2, 2}, {0, 2}};
      truth.push_back({corners[side][0] + along * std::cos(yaw), corners[side][1] + along * std::sin(yaw), srf_cartographer::wrap_angle(yaw)});
    }
  truth.push_back({0.0, 0.0, 0.0});  // 한 바퀴 돌아 처음 자리
  std::vector<srf_cartographer::PoseGraphEdge> edges;
  std::vector<srf_cartographer::Pose2> poses{truth[0]};
  for (std::size_t i = 1; i < truth.size(); ++i) {
    auto measured = srf_cartographer::compose(srf_cartographer::inverse(truth[i - 1]), truth[i]);
    measured[2] += std::numbers::pi / 180.0;  // 밀림
    edges.push_back({i - 1, i, measured});
    poses.push_back(srf_cartographer::compose(poses.back(), measured));
  }
  const auto apart = [](const srf_cartographer::Pose2& a, const srf_cartographer::Pose2& b) { return std::hypot(a[0] - b[0], a[1] - b[1]); };
  CHECK(apart(poses.back(), truth.back()) > 0.5);  // 닫기 전: 끝이 크게 어긋났다
  edges.push_back({truth.size() - 1, 0, srf_cartographer::Pose2{0.0, 0.0, 0.0}});
  srf_cartographer::optimize_pose_graph(poses, edges);
  CHECK(apart(poses.back(), truth.back()) < 0.03);
  CHECK(std::abs(srf_cartographer::wrap_angle(poses.back()[2])) < 0.02);
  double worst = 0.0;
  for (std::size_t i = 0; i < truth.size(); ++i) worst = std::max(worst, apart(poses[i], truth[i]));
  CHECK(worst < 0.25);  // 41° 밀림을 고르게 나눴다
  CHECK(std::abs(srf_cartographer::edge_error(poses, edges.back())[0]) < 0.03);
}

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

SRF_TEST(project_keeps_the_height_band_and_one_point_per_cell) {
  // 카메라가 (1, 0, 0.5) 에 있다: 바닥 · 책상 높이 (같은 칸에 둘) · 천장
  const auto cloud = srf_engine::make_cloud({{0.0F, 0.0F, -0.5F}, {1.0F, 0.0F, -0.2F}, {1.01F, 0.0F, -0.2F}, {2.0F, 0.0F, 1.5F}}, {}, "camera", 0.0);
  srf_engine::msgs::Transform odom_from_camera;
  odom_from_camera.translation = {1.0, 0.0, 0.5};
  const auto points = srf_cartographer::project(cloud, odom_from_camera, 0.05, 0.5, 0.05);
  CHECK_EQ(1U, points.size());
  if (points.size() == 1) CHECK_NEAR(2.0, points[0].first, 1e-6);
}

SRF_TEST(wall_direction_reads_the_room_axis_from_one_wall_piece) {
  // 20° 돌아간 방의 벽 한 조각 (1 m) 과 그 직각 벽 조각 — 방향은 20° (90° 마다 같다), 점이 뭉치면 못 구한다
  const double tilt = 20.0 * std::numbers::pi / 180.0;
  srf_cartographer::ScanPoints wall;
  for (int i = 0; i < 20; ++i) wall.emplace_back(1.0 + 0.05 * i * std::cos(tilt), 0.05 * i * std::sin(tilt));
  for (int i = 1; i < 12; ++i) wall.emplace_back(1.0 - 0.05 * i * std::sin(tilt), 0.05 * i * std::cos(tilt));
  const auto found = srf_cartographer::wall_direction(wall);
  CHECK(found.has_value());
  if (found) CHECK_NEAR(tilt, found->first, 0.5 * std::numbers::pi / 180.0), CHECK(found->second > 0.9);
  srf_cartographer::ScanPoints blob;
  for (int i = 0; i < 6; ++i)
    for (int j = 0; j < 6; ++j) blob.emplace_back(0.05 * i, 0.05 * j);
  CHECK(!srf_cartographer::wall_direction(blob).has_value());
}

SRF_TEST(edge_sampler_takes_corners_first) {
  // L 자 벽 (가로 2 m · 세로 2 m, 2 cm 간격) — 고르게만이면 모서리 (0,0) 둘레 점이 거의 안 뽑히고, EdgeSampler 는 먼저 뽑는다
  srf_cartographer::ScanPoints wall;
  for (int i = 0; i <= 100; ++i) wall.emplace_back(0.02 * i, 0.0);
  for (int i = 1; i <= 100; ++i) wall.emplace_back(0.0, 0.02 * i);
  const auto near_corner = [](const srf_cartographer::ScanPoints& points) {
    std::size_t n = 0;
    for (const auto& [x, y] : points) n += std::hypot(x, y) < 0.1;
    return n;
  };
  srf_cartographer::ScanPoints uniform, edges;
  srf_cartographer::UniformSampler{}.sample(wall, 20, uniform);
  srf_cartographer::sample_edges(wall, 20, 0.5, edges);
  CHECK(uniform.size() >= 20U && uniform.size() <= 22U);
  CHECK(edges.size() >= 20U && edges.size() <= 22U);
  CHECK(near_corner(uniform) <= 2U);
  CHECK(near_corner(edges) >= 5U);
}

SRF_TEST(project_raises_the_floor_with_distance) {
  // 카메라 (원점, 높이 0.3) 가 2 m 앞의 8 cm 뜬 바닥과 30 cm 벽, 0.5 m 앞의 8 cm 문턱을 본다 — 먼 바닥만 빠진다 (1 m 마다 0.05)
  const auto cloud = srf_engine::make_cloud({{2.0F, 0.0F, -0.22F}, {2.0F, 0.2F, 0.0F}, {0.5F, 0.0F, -0.22F}}, {}, "camera", 0.0);
  srf_engine::msgs::Transform odom_from_camera;
  odom_from_camera.translation = {0.0, 0.0, 0.3};
  CHECK_EQ(3U, srf_cartographer::project(cloud, odom_from_camera, 0.05, 0.5, 0.05).size());
  CHECK_EQ(2U, srf_cartographer::project(cloud, odom_from_camera, 0.05, 0.5, 0.05, 0.05).size());
}

SRF_TEST(project_drops_points_beyond_the_max_range) {
  const auto cloud = srf_engine::make_cloud({{1.0F, 0.0F, 0.0F}, {8.0F, 0.0F, 0.0F}, {9.0F, 0.0F, -0.29F}}, {}, "camera", 0.0);  // 벽 · 먼 잡음 · 먼 "바닥"
  srf_engine::msgs::Transform odom_from_camera;
  odom_from_camera.translation = {0.0, 0.0, 0.3};
  srf_cartographer::ScanPoints floor;
  srf_cartographer::SurfacePoints surface;
  CHECK_EQ(1U, srf_cartographer::project(cloud, odom_from_camera, 0.05, 0.5, 0.05, 0.0, &floor, 0.0, {}, &surface, 3.0).size());
  CHECK(floor.empty());
  CHECK_EQ(1U, surface.points.size());
}

SRF_TEST(nearest_per_direction_marks_the_front_outline_of_each_sensor) {
  // 센서 0 (원점) 앞의 책상 윗면 1 · 1.5 · 2 m, 옆 방향의 벽 하나 · 센서 1 (x = 3) 이 같은 책상을 뒤에서
  const srf_cartographer::ScanPoints points{{2.0, 0.0}, {1.0, 0.0}, {1.5, 0.0}, {0.01, 4.0}, {1.0, 0.0}, {2.0, 0.0}};
  CHECK((srf_cartographer::nearest_per_direction(points, {0, 0, 0, 0, 1, 1}, {{0.0, 0.0, 1.0}, {3.0, 0.0, 1.0}}, 0.05) == std::vector<std::uint8_t>{0, 1, 0, 1, 0, 1}));
}

SRF_TEST(probability_grid_cloud_rays_free_the_floor_and_erase_their_own_noise) {
  srf_cartographer::ProbabilityGrid grid(0.05);
  for (int seen = 0; seen < 2; ++seen) grid.insert_points({{1.025, 0.025}}, std::pair{0.025, 0.025});  // 잘못 찍힌 점 (뜬 바닥)
  CHECK(grid.probability(1.025, 0.025) > 0.65);
  for (int seen = 0; seen < 6; ++seen) grid.insert_points({}, std::pair{0.025, 0.025}, {{2.025, 0.025}});  // 그 너머 바닥이 보인다: 지나가는 광선은 못 지운다
  CHECK(grid.probability(1.025, 0.025) > 0.65);
  CHECK(grid.probability(2.025, 0.025) < 0.35);  // 바닥이 보인 칸은 빈 칸
  for (int seen = 0; seen < 6; ++seen) grid.insert_points({}, std::pair{0.025, 0.025}, {{1.025, 0.025}});  // 그 칸의 바닥이 보인다
  CHECK(grid.probability(1.025, 0.025) < 0.35);  // 지워졌다
}

SRF_TEST(probability_grid_keeps_cloud_points_the_lidar_sees_through) {
  auto grid = room_grid();
  for (int seen = 0; seen < 2; ++seen) grid.insert_points({{0.525, 1.025}});  // 책상 상판 (카메라가 두 번 봤다): 라이다는 그 밑으로 벽까지 본다
  for (int pass = 0; pass < 20; ++pass) grid.insert({1.0, 1.0}, walls());
  CHECK(grid.probability(0.525, 1.025) > 0.65);
  CHECK(grid.probability(1.5, 1.0) < 0.45);  // 다른 빈 곳은 그대로 빈다
}

SRF_TEST(probability_grid_cloud_rays_free_the_cells_before_the_hit) {
  srf_cartographer::ProbabilityGrid grid(0.05);
  for (int seen = 0; seen < 3; ++seen) grid.insert_points({{2.025, 1.025}}, std::pair(1.025, 1.025));
  CHECK(grid.probability(1.525, 1.025) < 0.45);  // 센서와 점 사이는 빈다
  CHECK(grid.probability(2.025, 1.025) > 0.65);  // 끝점은 벽
  for (int seen = 0; seen < 20; ++seen) grid.insert_points({{3.025, 1.025}}, std::pair(1.025, 1.025));
  CHECK(grid.probability(2.025, 1.025) > 0.65);  // 한 번 넣은 점 칸은 다른 광선이 깎지 않는다
}

SRF_TEST(cartographer_needs_at_least_one_input) {
  srf_engine::Context context;
  bool refused = false;
  try {
    srf_cartographer::CartographerNode none(context, "none", {{"scan_topic", std::string("")}, {"points_topic", std::string("")}});
  } catch (const std::invalid_argument&) {
    refused = true;
  }
  CHECK(refused);
  srf_cartographer::CartographerNode camera_only(context, "camera_only", {{"scan_topic", std::string("")}});  // 라이다 없는 로봇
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
    CHECK(response.results[1].reason.find("read-only") != std::string::npos);
  }
  bool found = false;
  for (const auto& timer : context.timers().stats())
    if (std::abs(timer.period - 0.25) < 1e-9) found = true;
  CHECK(found);
}

namespace {

// 무늬 있는 방 (앞벽 x = 2.5 · 왼벽 y = 1.5 · 바닥) 을 로봇 자세 pose 에서 앞을 보는 카메라 (높이 0.3 m, 화각 약 80°) 로 본 색 점 구름
srf_engine::msgs::PointCloud2 textured_room_cloud(const Pose2& pose, srf_engine::msgs::Transform& base_from_cloud, double depth_noise) {
  base_from_cloud.translation = {0.1, 0.0, 0.3};
  base_from_cloud.rotation = {-0.5, 0.5, -0.5, 0.5};  // 광학 좌표 (z 앞 · x 오른쪽 · y 아래) → base (x 앞 · y 왼쪽 · z 위)
  const auto texture = [](double a, double b, int salt) {  // 6 cm 칸마다 정해진 밝기
    std::uint32_t h = (static_cast<std::uint32_t>(static_cast<int>(std::floor(a / 0.06))) * 73856093u) ^ (static_cast<std::uint32_t>(static_cast<int>(std::floor(b / 0.06))) * 19349663u) ^ static_cast<std::uint32_t>(salt * 83492791);
    h ^= h >> 13, h *= 0x5bd1e995u, h ^= h >> 15;
    return static_cast<std::uint8_t>(40 + h % 180);
  };
  std::vector<std::array<float, 3>> points;
  std::vector<std::array<std::uint8_t, 3>> colors;
  const double c = std::cos(pose[2]), s = std::sin(pose[2]);
  std::uint32_t noise = 12345u;
  for (int v = 0; v < 200; ++v)
    for (int u = 0; u < 320; ++u) {
      const double ox = (u - 160) / 190.0, oy = (v - 100) / 190.0;  // 광학 좌표의 시선 (z = 1)
      const double bx = 1.0, by = -ox, bz = -oy;                    // base 좌표
      const double dx = c * bx - s * by, dy = s * bx + c * by, dz = bz;  // 세계 좌표
      const double ex = pose[0] + c * 0.1, ey = pose[1] + s * 0.1, ez = 0.3;
      double best = 1e9;
      int wall = -1;
      if (dx > 1e-6 && (2.5 - ex) / dx < best) best = (2.5 - ex) / dx, wall = 0;
      if (dy > 1e-6 && (1.5 - ey) / dy < best) best = (1.5 - ey) / dy, wall = 1;
      if (dz < -1e-6 && -ez / dz < best) best = -ez / dz, wall = 2;
      if (wall < 0 || best > 6.0) continue;
      const double wx = ex + best * dx, wy = ey + best * dy, wz = ez + best * dz;
      const std::uint8_t gray = wall == 0 ? texture(wy, wz, 1) : wall == 1 ? texture(wx, wz, 2) : texture(wx, wy, 3);
      noise = noise * 1664525u + 1013904223u;
      const double range = best * (1.0 + depth_noise * (static_cast<double>(noise >> 8) / 8388608.0 - 1.0));  // 광학 z 방향 깊이 (시선의 z 가 1)
      points.push_back({static_cast<float>(ox * range), static_cast<float>(oy * range), static_cast<float>(range)});
      colors.push_back({gray, gray, gray});
    }
  return srf_engine::make_cloud(points, colors, "camera", 0.0);
}

}  // namespace

SRF_TEST(visual_odometry_finds_the_turn_and_the_step_between_two_views) {
  srf_engine::msgs::Transform base_from_cloud;
  const Pose2 first{0.0, 0.0, 0.0};
  const auto a = srf_cartographer::visual_frame(textured_room_cloud(first, base_from_cloud, 0.01), base_from_cloud);
  CHECK(a.features.size() > 60);
  for (const Pose2& second : {Pose2{0.0, 0.0, 12.0 * std::numbers::pi / 180.0}, Pose2{0.06, -0.02, -7.0 * std::numbers::pi / 180.0}, Pose2{0.0, 0.0, 0.0}}) {
    const auto b = srf_cartographer::visual_frame(textured_room_cloud(second, base_from_cloud, 0.01), base_from_cloud);
    const auto found = srf_cartographer::visual_motion(a, b);
    CHECK(found.has_value());
    if (!found) continue;
    CHECK(found->inliers >= 30);
    CHECK(std::abs(found->motion[0] - second[0]) < 0.01);
    CHECK(std::abs(found->motion[1] - second[1]) < 0.01);
    CHECK(std::abs(found->motion[2] - second[2]) < 0.3 * std::numbers::pi / 180.0);
  }
}

SRF_TEST(visual_frame_ignores_points_without_colour) {  // rgb 0 = 색 영상 밖의 점: 있으나 없으나 같은 특징점
  srf_engine::msgs::Transform base_from_cloud;
  const auto cloud = textured_room_cloud({0.0, 0.0, 0.0}, base_from_cloud, 0.01);
  std::vector<std::array<float, 3>> points, inner;
  std::vector<std::array<std::uint8_t, 3>> colors, inner_colors;
  CHECK(srf_engine::read_cloud(cloud, points, colors));
  for (std::size_t i = 0; i < points.size(); ++i) {
    if (std::abs(points[i][0] / points[i][2]) < 0.6f && std::abs(points[i][1] / points[i][2]) < 0.4f) inner.push_back(points[i]), inner_colors.push_back(colors[i]);
    else colors[i] = {0, 0, 0};
  }
  const auto all = srf_cartographer::visual_frame(srf_engine::make_cloud(points, colors, "camera", 0.0), base_from_cloud, {}, {6, 4, 0});
  const auto colored = srf_cartographer::visual_frame(srf_engine::make_cloud(inner, inner_colors, "camera", 0.0), base_from_cloud, {}, {6, 4, 0});
  CHECK(colored.features.size() > 40);
  CHECK(all.features.size() == colored.features.size());
  for (std::size_t i = 0; i < std::min(all.features.size(), colored.features.size()); ++i) CHECK(all.features[i].at == colored.features[i].at && all.features[i].code == colored.features[i].code);
}

SRF_TEST(observable_correction_drops_the_slide_along_a_single_wall) {
  using srf_cartographer::Pose2;
  srf_cartographer::ScanPoints wall, corner;  // 센서 좌표: 앞 1 m 에 가로로 놓인 벽 (y 방향으로 길다)
  for (int i = -10; i <= 10; ++i) wall.emplace_back(1.0, 0.05 * i);
  corner = wall;
  for (int i = 0; i <= 10; ++i) corner.emplace_back(1.0 - 0.05 * i, 0.5);  // 옆 벽까지 보인다
  const Pose2 predicted{2.0, 3.0, 0.0}, found{2.03, 3.04, 0.02};
  const Pose2 one = srf_cartographer::observable_correction(predicted, found, wall);
  CHECK(std::abs(one[0] - 2.03) < 2e-3);  // 벽에 수직인 쪽 (x) 은 그대로
  CHECK(std::abs(one[1] - 3.0) < 2e-3);   // 벽을 따라가는 쪽 (y) 은 예상 그대로
  CHECK(one[2] == found[2]);
  CHECK(srf_cartographer::observable_correction(predicted, found, corner) == found);
  // 로봇이 돌아 있어도 map 에서의 벽 방향으로 뺀다: 90° 돌면 벽은 map 의 x 방향으로 길다
  const Pose2 turned = srf_cartographer::observable_correction({2.0, 3.0, std::numbers::pi / 2}, {2.03, 3.04, std::numbers::pi / 2}, wall);
  CHECK(std::abs(turned[0] - 2.0) < 2e-3 && std::abs(turned[1] - 3.04) < 2e-3);
}

SRF_TEST(landmarks_come_back_from_the_file_as_they_were_written) {
  srf_cartographer::VisualLandmark one;
  one.in_map = {1.5, -0.25, 0.75};
  one.frame.eye = {0.1, 0.0, 0.3};
  one.frame.features.push_back({{1.0, 2.0, 3.0}, {0.0, 0.6, 0.8}, {1, 2, 3, 0xffff'ffff'ffff'ffffULL}});
  one.frame.features.push_back({{-1.0, 0.5, 0.2}, {1.0, 0.0, 0.0}, {9, 8, 7, 6}});
  const std::string path = "/tmp/srf_cartographer_landmarks_test.bin";
  CHECK(srf_cartographer::write_landmarks(path, {one, srf_cartographer::VisualLandmark{}}));
  const auto back = srf_cartographer::read_landmarks(path);
  CHECK(back.size() == 2 && back[1].frame.features.empty());
  CHECK(back[0].in_map == one.in_map && back[0].frame.eye == one.frame.eye && back[0].frame.features.size() == 2);
  CHECK(back[0].frame.features[0].code == one.frame.features[0].code && back[0].frame.features[1].at == one.frame.features[1].at);
  CHECK(srf_cartographer::read_landmarks(path + ".none").empty());
  { std::ofstream(path, std::ios::binary) << "SRFLMK01 broken"; }
  CHECK(srf_cartographer::read_landmarks(path).empty());
}

SRF_TEST(visual_odometry_gives_nothing_for_a_plain_wall) {
  std::vector<std::array<float, 3>> points;
  std::vector<std::array<std::uint8_t, 3>> colors;
  for (int v = 0; v < 120; ++v)
    for (int u = 0; u < 160; ++u) points.push_back({(u - 80) / 100.0f * 2.0f, (v - 60) / 100.0f * 2.0f, 2.0f}), colors.push_back({128, 128, 128});
  srf_engine::msgs::Transform base_from_cloud;
  base_from_cloud.rotation = {-0.5, 0.5, -0.5, 0.5};
  const auto frame = srf_cartographer::visual_frame(srf_engine::make_cloud(points, colors, "camera", 0.0), base_from_cloud);
  CHECK(!srf_cartographer::visual_motion(frame, frame).has_value());
}

SRF_TEST(project_drops_points_inside_the_exclude_boxes) {
  const auto boxes = srf_cartographer::parse_exclude_boxes("gripper: 0,0,0, 0.2,0.2,0.2 ; base_link:1,0,0.2,0.1,0.1,0.1");
  CHECK(boxes.has_value() && boxes->size() == 2);
  CHECK((*boxes)[0].frame == "gripper" && (*boxes)[1].center[0] == 1.0 && (*boxes)[1].size[2] == 0.1);
  CHECK(srf_cartographer::parse_exclude_boxes("").has_value());
  CHECK(!srf_cartographer::parse_exclude_boxes("gripper 0,0,0,1,1,1").has_value());   // 프레임 뒤 ':' 이 없다
  CHECK(!srf_cartographer::parse_exclude_boxes("gripper:0,0,0,1,1").has_value());     // 값이 모자란다
  CHECK(!srf_cartographer::parse_exclude_boxes("gripper:0,0,0,1,1,-1").has_value());  // 크기는 양수
  // 클라우드 좌표에서 (0.5, 0, 0.2) 에 놓인 20 cm 상자 (상자 프레임 = 클라우드에서 x 로 0.5 옮긴 곳)
  srf_cartographer::CloudBox box;
  box.box_from_cloud.translation = {-0.5, 0.0, -0.2};
  box.half = {0.1, 0.1, 0.1};
  const auto cloud = srf_engine::make_cloud({{0.5f, 0.0f, 0.2f}, {0.55f, 0.05f, 0.25f}, {1.0f, 0.0f, 0.2f}}, {{0, 0, 0}, {0, 0, 0}, {0, 0, 0}}, "sensor", 0.0);
  const auto kept = srf_cartographer::project(cloud, srf_engine::msgs::Transform{}, 0.05, 0.5, 0.05, 0.0, nullptr, 0.0, [&box](double x, double y, double z) { return box.holds(x, y, z); });
  CHECK_EQ(std::size_t{1}, kept.size());
  CHECK(std::abs(kept[0].first - 1.0) < 1e-6);
}

// 3D 지도에 쌓을 점: 높이로는 안 거르고 (바닥 포함) 가까운 점 · 뺄 상자 안의 점만 뺀다
SRF_TEST(project_hands_back_the_3d_points_it_kept) {
  const auto cloud = srf_engine::make_cloud({{1.0F, 0.0F, 0.0F}, {1.0F, 0.0F, 0.2F}, {0.1F, 0.0F, 0.2F}, {2.0F, 0.0F, 0.2F}},
                                            {{1, 2, 3}, {4, 5, 6}, {7, 8, 9}, {10, 11, 12}}, "map", 0.0);
  srf_cartographer::SurfacePoints surface;
  const auto walls = srf_cartographer::project(cloud, srf_engine::msgs::Transform{}, 0.05, 0.5, 0.05, 0.0, nullptr, 0.3,
                                               [](double x, double, double) { return x > 1.5; }, &surface);
  CHECK_EQ(1U, walls.size());
  CHECK_EQ(2U, surface.points.size());
  CHECK_EQ(2U, surface.colors.size());
  if (surface.colors.size() == 2) CHECK_EQ(4, static_cast<int>(surface.colors[1][0]));
}

// 지도 load 직후 넓게 맞추기가 실패해도 (카메라가 바닥만 봤다 등) 서 있는 채로 다시 맞춘다 — 전에는 움직이기 전까지 영영 안 맞췄다 (실기 2026-12-18)
SRF_TEST(localization_retries_the_wide_match_while_standing_still) {
  namespace rcl = srf_engine::msgs::rcl_interfaces;
  srf_engine::Context context;
  srf_cartographer::CartographerNode cartographer(context, "cartographer");
  srf_engine::Node client(context, "cartographer_client");
  srf_tf::TransformBroadcaster broadcaster(client);
  srf_engine::msgs::OccupancyGrid map;  // 4 m 방: 벽 칸 100, 안 0
  map.header.frame_id = "map";
  map.info.resolution = 0.05;
  map.info.width = map.info.height = 81;
  map.info.origin.position = {-2.025, -2.025, 0.0};
  map.info.origin.orientation.w = 1.0;
  map.data.assign(81 * 81, 0);
  for (int i = 0; i < 81; ++i) map.data[i] = map.data[80 * 81 + i] = map.data[i * 81] = map.data[i * 81 + 80] = 100;
  for (int i = 0; i < 20; ++i) client.publish("map", map), std::this_thread::sleep_for(std::chrono::milliseconds(10));
  rcl::SetParametersRequest request;
  rcl::Parameter p;
  p.name = "mode";
  p.value.type = static_cast<std::uint8_t>(rcl::ParameterType::String);
  p.value.string_value = "localization";
  request.parameters.push_back(p);
  (void)client.call_service<rcl::SetParametersRequest, rcl::SetParametersResponse>("cartographer/set_parameters", request);
  const auto send = [&](bool wall) {  // 로봇은 map (0.2, 0.1) 에 서 있다 (odom 은 원점 — 지도 원점과 0.22 m 어긋남)
    srf_engine::msgs::TransformStamped odom;
    odom.header = srf_engine::msgs::Header{client.now(), "odom"};
    odom.child_frame_id = "base_footprint";
    odom.transform.rotation.w = 1.0;
    broadcaster.send_transform(odom);
    srf_engine::msgs::LaserScan scan;
    scan.header = srf_engine::msgs::Header{client.now(), "base_footprint"};
    scan.angle_min = -3.14159265;
    scan.angle_increment = 2.0 * 3.14159265 / 360.0;
    scan.range_min = 0.1, scan.range_max = 10.0;
    for (int n = 0; n < 360; ++n) {
      const double a = scan.angle_min + n * scan.angle_increment, c = std::cos(a), s = std::sin(a);
      const double tx = c > 1e-9 ? (2.0 - 0.2) / c : c < -1e-9 ? (-2.0 - 0.2) / c : 1e9, ty = s > 1e-9 ? (2.0 - 0.1) / s : s < -1e-9 ? (-2.0 - 0.1) / s : 1e9;
      scan.ranges.push_back(static_cast<float>(wall ? std::min(tx, ty) : 0.5));  // 0.5 m 원: 지도 어디에도 안 맞는다
    }
    client.publish("scan", scan);
    std::this_thread::sleep_for(std::chrono::milliseconds(50));
  };
  for (int i = 0; i < 4; ++i) send(false);  // 넓게 맞추기 실패
  CHECK_NEAR(0.0, cartographer.map_to_odom()[0], 1e-6);
  for (int i = 0; i < 60 && std::abs(cartographer.map_to_odom()[0] - 0.2) > 0.03; ++i) send(true);  // 서 있는 채로 벽이 보인다 (3 s)
  CHECK_NEAR(0.2, cartographer.map_to_odom()[0], 0.03);
  CHECK_NEAR(0.1, cartographer.map_to_odom()[1], 0.03);
}

// 기본 플러그인은 갈아끼우기 전의 계산과 똑같다 (고르게 고르기 · 상관 매칭)
SRF_TEST(default_plugins_match_the_old_code) {
  srf_cartographer::ScanPoints points;
  for (int i = 0; i < 437; ++i) points.emplace_back(std::cos(i * 0.1) * (1.0 + 0.001 * i), std::sin(i * 0.1) * 2.0);
  for (const std::size_t wanted : {1U, 7U, 60U, 436U, 437U, 1000U}) {
    srf_cartographer::ScanPoints old, now;
    const std::size_t step = std::max<std::size_t>(1, points.size() / wanted);  // 옛 sample()
    for (std::size_t index = 0; index < points.size(); index += step) old.push_back(points[index]);
    srf_cartographer::UniformSampler{}.sample(points, wanted, now);
    CHECK(old == now);
  }
  srf_engine::Context context;
  srf_engine::Node node(context, "matcher_host", {{"m.translation_delta_cost_weight", 3.0}, {"m.rotation_delta_cost_weight", 2.0}});
  srf_cartographer::CorrelativeScanMatcher matcher;
  matcher.configure(node, "m");
  srf_cartographer::ProbabilityGrid grid(0.05);
  grid.insert({0.0, 0.0}, points);
  const srf_cartographer::Pose2 guess{0.03, -0.02, 0.04};
  const auto [old_pose, old_score] = srf_cartographer::match(grid, points, guess, 0.1, 0.1, 3.0, 2.0);
  const auto [new_pose, new_score] = matcher.match({&grid}, {points}, guess, 0.1, 0.1, srf_cartographer::Search::Tracking);
  CHECK(old_pose == new_pose);
  CHECK(old_score == new_score);
}

// GPU (OpenCL) 상관 매칭 = cpu 와 같은 자세 · 점수 — 보통 창 (0.1 m · 0.1 rad, 두 층) 과 넓은 창 (2 m · π, 다시 찾기). GPU 가 없으면 건너뛴다
//   20 × 20 m 비대칭 방 (돌려도 안 겹친다) · 점 500 개쯤. 걸린 시간 (ms) 을 찍는다
SRF_TEST(gpu_matcher_matches_cpu) {
  srf_engine::Context context;
  srf_engine::Node node(context, "gpu_matcher_host", {{"m.translation_delta_cost_weight", 1.0}, {"m.rotation_delta_cost_weight", 0.5}});
  srf_cartographer::CorrelativeScanMatcher matcher, relocalizer;  // 보통 (delta cost 있음) · 다시 찾기 (delta cost 없음 — 넓게 뒤질 때)
  matcher.configure(node, "m");
  relocalizer.configure(node, "w");
  const auto kWide = srf_cartographer::Search::Relocalization;  // GPU 는 다시 찾기 장치 (relocalization_device = auto)
  std::printf("  matcher device: %s\n", matcher.device(kWide).c_str());
  if (matcher.device(kWide) == "cpu") return;  // GPU 없음
  std::vector<std::pair<double, double>> walls;
  const auto segment = [&](double x0, double y0, double x1, double y1) {
    const int steps = static_cast<int>(std::hypot(x1 - x0, y1 - y0) / 0.05);
    for (int s = 0; s <= steps; ++s) walls.emplace_back(x0 + (x1 - x0) * s / steps, y0 + (y1 - y0) * s / steps);
  };
  segment(0, 0, 20, 0), segment(20, 0, 20, 20), segment(20, 20, 0, 20), segment(0, 20, 0, 0);  // 바깥
  segment(4, 3, 4, 9), segment(4, 9, 9, 9), segment(13, 2, 13, 6.5), segment(15, 12, 18, 15);  // ㄱ 자 벽 · 짧은 벽 · 비스듬한 벽
  segment(6, 14, 8, 14), segment(8, 14, 8, 17.5), segment(2.5, 12, 3.5, 12), segment(10.5, 10.5, 11, 11.5);  // 기둥 · 조각들
  ProbabilityGrid grid(0.05);
  for (int k = 0; k < 3; ++k) grid.insert({10.0, 10.0}, walls);
  const auto scan_from = [&](const Pose2& sensor, double range) {
    ScanPoints all, points;
    for (const auto& [wx, wy] : walls) {
      const double dx = wx - sensor[0], dy = wy - sensor[1], c = std::cos(sensor[2]), s = std::sin(sensor[2]);
      if (std::hypot(dx, dy) < range) all.emplace_back(c * dx + s * dy, -s * dx + c * dy);
    }
    const std::size_t step = std::max<std::size_t>(1, all.size() / 500);
    for (std::size_t i = 0; i < all.size(); i += step) points.push_back(all[i]);
    return points;
  };
  const auto ms_since = [](std::chrono::steady_clock::time_point start) {
    return std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - start).count();
  };
  const auto compare = [&](const char* name, const srf_cartographer::CorrelativeScanMatcher& gpu_matcher, double wt, double wr,
                           const std::vector<const ProbabilityGrid*>& grids, const std::vector<ScanPoints>& layers, const Pose2& guess, double linear,
                           double angular, int repeat) {
    auto start = std::chrono::steady_clock::now();
    std::pair<Pose2, double> cpu, gpu;
    for (int r = 0; r < repeat; ++r) cpu = srf_cartographer::match_layers(grids, layers, guess, linear, angular, wt, wr);
    const double cpu_ms = ms_since(start) / repeat;
    gpu = gpu_matcher.match(grids, layers, guess, linear, angular, kWide);  // 첫 번은 데우기
    start = std::chrono::steady_clock::now();
    for (int r = 0; r < repeat; ++r) gpu = gpu_matcher.match(grids, layers, guess, linear, angular, kWide);
    const double gpu_ms = ms_since(start) / repeat;
    std::size_t total = 0;
    for (const auto& layer : layers) total += layer.size();
    std::printf("  %s (%zu 점): cpu %.2f ms · gpu %.2f ms — cpu (%.4f, %.4f, %.4f) %.6f · gpu (%.4f, %.4f, %.4f) %.6f\n", name, total, cpu_ms, gpu_ms,
                cpu.first[0], cpu.first[1], cpu.first[2], cpu.second, gpu.first[0], gpu.first[1], gpu.first[2], gpu.second);
    CHECK_NEAR(cpu.first[0], gpu.first[0], 1e-3);
    CHECK_NEAR(cpu.first[1], gpu.first[1], 1e-3);
    CHECK_NEAR(0.0, srf_cartographer::wrap_angle(cpu.first[2] - gpu.first[2]), 1e-3);
    CHECK_NEAR(cpu.second, gpu.second, 1e-4);
    return cpu;
  };
  const Pose2 truth{7.3, 11.2, 0.4};
  const auto scan = scan_from(truth, 8.0);
  ProbabilityGrid upper(0.05);  // 두 층: 위 층은 바깥 벽만
  std::vector<std::pair<double, double>> outer(walls.begin(), walls.begin() + 1604);
  for (int k = 0; k < 3; ++k) upper.insert({10.0, 10.0}, outer);
  ScanPoints upper_scan;
  for (std::size_t i = 0; i < scan.size(); i += 3) upper_scan.push_back(scan[i]);
  compare("보통 창 0.1 m · 0.1 rad · 두 층", matcher, 1.0, 0.5, {&grid, &upper}, {scan, upper_scan}, {7.36, 11.17, 0.45}, 0.1, 0.1, 5);
  ScanPoints few;  // 기본 num_matching_points (60) 쯤
  for (std::size_t i = 0; i < scan.size(); i += scan.size() / 60) few.push_back(scan[i]);
  compare("보통 창 0.1 m · 0.1 rad · 점 60", matcher, 1.0, 0.5, {&grid}, {few}, {7.36, 11.17, 0.45}, 0.1, 0.1, 20);
  const auto wide = compare("넓은 창 2 m · π", relocalizer, 0.0, 0.0, {&grid}, {scan}, {8.5, 10.4, 0.4 + 2.0}, 2.0, std::numbers::pi, 1);
  CHECK_NEAR(truth[0], wide.first[0], 0.04);  // 넓게 뒤져 제자리를 찾았다 (칸 반쯤 — 벽 칸 가운데 쪽으로)
  CHECK_NEAR(truth[1], wide.first[1], 0.04);
  CHECK_NEAR(0.0, srf_cartographer::wrap_angle(truth[2] - wide.first[2]), 0.01);
}

// LayeredGridSubmap: 경계로 높이 구간을 자른다 (구간 밖 경계는 버린다) · 한 층은 구간 그대로
SRF_TEST(submap_layers_split_the_height_band) {
  srf_engine::Context context;
  srf_engine::Node node(context, "layers_host", {{"s.boundaries", std::vector<double>{0.1, 0.6, 1.2, 3.0}}});
  srf_cartographer::LayeredGridSubmap layered;
  layered.configure(node, "s");
  const auto bands = layered.layers(0.15, 2.0);
  CHECK(bands.size() == 3U);
  CHECK_NEAR(0.15, bands[0].first, 1e-12);
  CHECK_NEAR(0.6, bands[0].second, 1e-12);
  CHECK_NEAR(1.2, bands[2].first, 1e-12);
  CHECK_NEAR(2.0, bands[2].second, 1e-12);
  CHECK(srf_cartographer::ProbabilityGridSubmap{}.layers(0.15, 2.0).size() == 1U);
  // 층마다 점이 제 격자에만 맞는다: 아래 층 벽 (x = 1) 과 위 층 벽 (x = 2) — 섞어 한 격자에 맞추면 두 벽 다 반쯤만 맞는다
  srf_cartographer::ProbabilityGrid low(0.05), high(0.05);
  srf_cartographer::ScanPoints low_wall, high_wall;
  for (int i = -20; i <= 20; ++i) low_wall.emplace_back(1.0, 0.05 * i), high_wall.emplace_back(2.0, 0.05 * i);
  for (int k = 0; k < 5; ++k) low.insert({0.0, 0.0}, low_wall), high.insert({0.0, 0.0}, high_wall);
  const auto [pose, score] = srf_cartographer::match_layers({&low, &high}, {low_wall, high_wall}, {0.03, 0.0, 0.0}, 0.1, 0.05);
  CHECK(score > 0.8);
  CHECK(std::abs(pose[0] - 0.025) < 0.01);  // 벽 칸 가운데 (1.025 · 2.025) 쪽으로
  const auto swapped = srf_cartographer::match_layers({&high, &low}, {low_wall, high_wall}, {0.03, 0.0, 0.0}, 0.1, 0.05);
  CHECK(swapped.second < 0.6);  // 층을 바꿔 맞추면 안 맞는다
}

// 점 ↔ 선: 격자 칸 (5 cm) 보다 잘게 — 방 모서리 (두 벽) 를 1.7 cm · 0.8° 어긋난 자세에서 다듬으면 제자리로. 한 벽 (복도) 이면 벽 쪽만 고친다
SRF_TEST(point_to_line_refiner_pulls_onto_walls) {
  srf_cartographer::ProbabilityGrid grid(0.05);
  srf_cartographer::ScanPoints corner;
  for (int i = 0; i <= 60; ++i) corner.emplace_back(2.0, -1.5 + 0.05 * i), corner.emplace_back(-1.0 + 0.05 * i, 1.5);
  for (int k = 0; k < 5; ++k) grid.insert({0.0, 0.0}, corner);
  // 벽 칸 가운데 (2.025 · 1.525) 에 놓인 점을 센서 좌표로
  srf_cartographer::ScanPoints seen;
  for (int i = 0; i <= 60; ++i) seen.emplace_back(2.025, -1.475 + 0.05 * i), seen.emplace_back(-0.975 + 0.05 * i, 1.525);
  const srf_cartographer::Pose2 off{0.012, -0.012, 0.014};
  const auto fixed = srf_cartographer::refine_point_to_line({&grid}, {seen}, off, 0.15, 8, 0.1);
  CHECK(std::hypot(fixed[0], fixed[1]) < 0.004);
  CHECK(std::abs(fixed[2]) < 0.003);
  srf_cartographer::ScanPoints wall(seen.begin(), seen.begin() + 0);
  for (int i = 0; i <= 60; ++i) wall.emplace_back(2.025, -1.475 + 0.05 * i);
  const auto slid = srf_cartographer::refine_point_to_line({&grid}, {wall}, {0.012, 0.03, 0.0}, 0.15, 8, 0.1);
  CHECK(std::abs(slid[0]) < 0.004);      // 벽에 수직은 고친다
  CHECK(std::abs(slid[1] - 0.03) < 0.01);  // 벽을 따라서는 모른다 — start 쪽에 남는다
}

// 점 ↔ 면: 방 (네 벽, 높이 0 ~ 2 m) 을 지도로 쌓고 1.5 cm · 1° 어긋난 자세에서 다듬으면 제자리로. 바닥은 면으로 안 친다
SRF_TEST(point_to_plane_refiner_pulls_onto_vertical_surfaces) {
  srf_cartographer::SurfacePoints room;
  for (double z = 0.0; z <= 2.0; z += 0.03) {
    for (double t = -2.0; t <= 2.0; t += 0.03) {
      room.points.push_back({2.5F, static_cast<float>(t), static_cast<float>(z)});
      room.points.push_back({-2.5F, static_cast<float>(t), static_cast<float>(z)});
      room.points.push_back({static_cast<float>(t), 2.2F, static_cast<float>(z)});
      room.points.push_back({static_cast<float>(t) * 0.5F, -2.2F, static_cast<float>(z)});
    }
  }
  for (double x = -2.0; x <= 2.0; x += 0.05)
    for (double y = -2.0; y <= 2.0; y += 0.05) room.points.push_back({static_cast<float>(x), static_cast<float>(y), 0.0F});
  CHECK(srf_cartographer::vertical_surfaces(room, 0.05).size() > 1000U);
  srf_engine::Context context;
  srf_engine::Node node(context, "plane_host");
  srf_cartographer::PointToPlaneRefiner plane;
  plane.configure(node, "r");
  const auto planes = srf_cartographer::vertical_surfaces(room, 0.05);
  plane.observe(planes, {0.0, 0.0, 0.0});
  const std::vector<const srf_cartographer::ProbabilityGrid*> grids;
  const std::vector<srf_cartographer::ScanPoints> layers;
  const auto fixed = plane.refine({grids, layers, &planes}, {0.015, -0.01, 0.017});
  CHECK(std::hypot(fixed[0], fixed[1]) < 0.005);
  CHECK(std::abs(fixed[2]) < 0.004);
}

// 플러그인 목록 · 바꾸기는 서비스 (list_plugins · set_plugin). 없는 이름 · 자리는 거절
SRF_TEST(plugins_are_listed_and_switched_by_service) {
  srf_engine::Context context;
  srf_cartographer::CartographerNode cartographer(context, "cartographer");
  srf_engine::Node client(context, "plugins_client");
  const auto list = [&] { return client.call_service<srf_engine::msgs::String, srf_engine::msgs::String>("cartographer/list_plugins", {}).data; };
  const auto set = [&](const std::string& request) {
    return client.call_service<srf_engine::msgs::String, srf_engine::msgs::String>("cartographer/set_plugin", srf_engine::msgs::String{request}).data;
  };
  for (const char* old : {"cartographer/list_algorithms", "cartographer/set_algorithm"}) CHECK(!context.services().has_service(old));  // 옛 이름은 없다
  const std::string before = list();
  CHECK(before.find("\"sampler\":{\"current\":\"srf_cartographer::UniformSampler\"") != std::string::npos);
  CHECK(before.find("srf_cartographer::EdgeSampler") != std::string::npos);
  CHECK(before.find("srf_cartographer::NoLoopCloser") != std::string::npos);
  CHECK(before.find("srf_cartographer::ScanContextLoopCloser") != std::string::npos);
  CHECK(before.find("srf_cartographer::MapClosuresLoopCloser") != std::string::npos);
  CHECK(set("loop=srf_cartographer::ScanContextLoopCloser") == "{\"ok\":true}");
  CHECK(set("loop=srf_cartographer::MapClosuresLoopCloser") == "{\"ok\":true}");
  CHECK(before.find("\"submap\":{\"current\":\"srf_cartographer::ProbabilityGridSubmap\"") != std::string::npos);
  CHECK(set("submap=srf_cartographer::LayeredGridSubmap") == "{\"ok\":true}");
  CHECK(list().find("\"submap\":{\"current\":\"srf_cartographer::LayeredGridSubmap\"") != std::string::npos);
  CHECK(cartographer.mode() == "mapping");  // 층을 바꾸면 같은 mode 로 새 지도
  CHECK(list().find("\"refiner\":{\"current\":[]") != std::string::npos);
  CHECK(set("refiner=srf_cartographer::PointToLineRefiner,srf_cartographer::PointToPlaneRefiner") == "{\"ok\":true}");
  CHECK(list().find("\"current\":[\"srf_cartographer::PointToLineRefiner\",\"srf_cartographer::PointToPlaneRefiner\"]") != std::string::npos);
  CHECK(set("refiner=nope").find("\"ok\":false") != std::string::npos);
  CHECK(set("sampler=srf_cartographer::EdgeSampler") == "{\"ok\":true}");
  CHECK(list().find("\"sampler\":{\"current\":\"srf_cartographer::EdgeSampler\"") != std::string::npos);
  CHECK(set("sampler=no::Such").find("\"ok\":false") != std::string::npos);
  CHECK(set("nowhere=srf_cartographer::EdgeSampler").find("\"ok\":false") != std::string::npos);
  CHECK(list().find("\"sampler\":{\"current\":\"srf_cartographer::EdgeSampler\"") != std::string::npos);
}

// SLAM 이 바퀴 미끄러짐을 고친 값 (map → odom) 은 위치 잡기로 바꿔도 남는다 — 버리면 로봇이 그만큼 튀어, 마지막 위치 근처만 찾는 첫 매칭이 못 붙는다
SRF_TEST(switching_to_localization_keeps_the_correction) {
  namespace rcl = srf_engine::msgs::rcl_interfaces;
  srf_engine::Context context;
  srf_cartographer::CartographerNode cartographer(context, "cartographer");
  srf_engine::Node client(context, "cartographer_client");
  srf_tf::TransformBroadcaster broadcaster(client);
  srf_engine::msgs::PoseWithCovarianceStamped initial;
  initial.header.frame_id = "map";
  initial.pose.pose.position = {0.4, 0.3, 0.0};
  initial.pose.pose.orientation.w = 1.0;
  for (int i = 0; i < 100 && std::abs(cartographer.map_to_odom()[0] - 0.4) > 1e-6; ++i) {
    srf_engine::msgs::TransformStamped odom;
    odom.header = srf_engine::msgs::Header{client.now(), "odom"};
    odom.child_frame_id = "base_footprint";
    odom.transform.rotation.w = 1.0;
    broadcaster.send_transform(odom);
    client.publish("initialpose", initial);
    std::this_thread::sleep_for(std::chrono::milliseconds(20));
  }
  std::this_thread::sleep_for(std::chrono::milliseconds(100));  // 남은 initialpose 가 다 처리되게
  CHECK_NEAR(0.4, cartographer.map_to_odom()[0], 1e-6);
  for (const char* mode : {"idle", "localization"}) {
    rcl::SetParametersRequest request;
    rcl::Parameter p;
    p.name = "mode";
    p.value.type = static_cast<std::uint8_t>(rcl::ParameterType::String);
    p.value.string_value = mode;
    request.parameters.push_back(p);
    (void)client.call_service<rcl::SetParametersRequest, rcl::SetParametersResponse>("cartographer/set_parameters", request);
  }
  CHECK_NEAR(0.4, cartographer.map_to_odom()[0], 1e-6);
  CHECK_NEAR(0.3, cartographer.map_to_odom()[1], 1e-6);
}

SRF_TEST(cartographer_waits_for_the_pose_of_the_cloud) {  // ICP 의 odom 은 구름보다 늦게 온다: 앞 장의 자세 (0 m) 로 그리면 벽이 1 m 안쪽에 선다
  auto time = std::make_shared<srf_engine::SimulatedTimeSource>(100.0);
  srf_engine::Context::Options options;
  options.time_source = time;
  srf_engine::Context context(options);
  srf_cartographer::CartographerNode cartographer(context, "cartographer", {{"scan_topic", std::string("")}, {"points_topic", std::string("points")}, {"mode", std::string("mapping")},
                                                                           {"transform_timeout", 1.0}, {"map_publish_period_sec", 0.1}});
  srf_engine::Node client(context, "cartographer_client");
  srf_tf::TransformBroadcaster broadcaster(client);
  srf_engine::msgs::OccupancyGrid map;
  std::mutex map_mutex;
  auto subscription = context.topics().subscribe<srf_engine::msgs::OccupancyGrid>("map", [&](const srf_engine::msgs::OccupancyGrid& m) {
    std::lock_guard<std::mutex> lock(map_mutex);
    map = m;
  });
  const auto pose = [&](double stamp, double x) {
    srf_engine::msgs::TransformStamped odom;
    odom.header = srf_engine::msgs::Header{stamp, "odom"};
    odom.child_frame_id = "base_footprint";
    odom.transform.translation.x = x;
    odom.transform.rotation.w = 1.0;
    broadcaster.send_transform(odom);
  };
  const auto wall = [](double stamp, float y) {  // 앞 2 m 의 벽 한 조각
    std::vector<std::array<float, 3>> points;
    for (int i = 0; i < 20; ++i) points.push_back({2.0F, y + 0.025F * static_cast<float>(i), 0.3F});
    return srf_engine::make_cloud(points, {}, "base_footprint", stamp);
  };
  pose(100.0, 0.0);
  client.publish("points", wall(100.0, -1.5F));
  time->set(101.0);
  std::thread cloud([&] { client.publish("points", wall(101.0, 1.0F)); });
  std::this_thread::sleep_for(std::chrono::milliseconds(100));
  pose(101.0, 1.0);
  cloud.join();
  for (int i = 0; i < 20; ++i) time->advance(0.1), std::this_thread::sleep_for(std::chrono::milliseconds(5));
  std::lock_guard<std::mutex> lock(map_mutex);
  double near = 0.0, count = 0.0;
  for (std::size_t i = 0; i < map.data.size(); ++i) {
    const double x = map.info.origin.position.x + (static_cast<double>(i % map.info.width) + 0.5) * map.info.resolution;
    const double y = map.info.origin.position.y + (static_cast<double>(i / map.info.width) + 0.5) * map.info.resolution;
    if (map.data[i] > 50 && y > 0.5) near += x, count += 1.0;
  }
  CHECK(count > 0.0);
  if (count > 0.0) CHECK_NEAR(3.0, near / count, 0.15);
}

namespace {
struct SlowCloser final : srf_cartographer::LoopCloser {  // 어느 keyframe 까지로 찾았는지 적고, 한 번에 20 ms 걸린다
  explicit SlowCloser(std::shared_ptr<std::vector<std::size_t>> out) : seen(std::move(out)) {}
  std::string description() const override { return "test"; }
  bool needs_visual() const override { return true; }  // keyframe 마다 찾는다
  std::optional<srf_cartographer::LoopClosure> find(const srf_cartographer::LoopInput& input) const override {
    std::this_thread::sleep_for(std::chrono::milliseconds(20));
    seen->push_back(input.frames.size() - 1);
    return std::nullopt;
  }
  std::shared_ptr<std::vector<std::size_t>> seen;  // loop 스레드만 쓴다 — attempts 가 다 찬 뒤 읽는다
};
}  // namespace

SRF_TEST(cartographer_catches_up_with_the_loop_searches_it_is_behind_on) {  // 밀렸을 때 마지막 keyframe 만 보면 그 사이 지나친 자리의 loop 를 놓친다
  auto time = std::make_shared<srf_engine::SimulatedTimeSource>(100.0);
  srf_engine::Context::Options options;
  options.time_source = time;
  srf_engine::Context context(options);
  const auto seen = std::make_shared<std::vector<std::size_t>>();
  auto plugins = srf_cartographer::builtin_plugins();
  plugins.loop_closers.add("slow", [seen] { return std::make_unique<SlowCloser>(seen); });
  {
    srf_cartographer::CartographerNode cartographer(context, "cartographer", {{"scan_topic", std::string("")}, {"points_topic", std::string("points")}, {"mode", std::string("mapping")},
                                                                             {"loop.plugin", std::string("slow")}}, plugins);
    srf_engine::Node client(context, "cartographer_client");
    srf_tf::TransformBroadcaster broadcaster(client);
    for (int i = 0; i < 40; ++i) {
      const double stamp = 100.0 + 0.2 * i;
      time->set(stamp);
      srf_engine::msgs::TransformStamped odom;
      odom.header = srf_engine::msgs::Header{stamp, "odom"};
      odom.child_frame_id = "base_footprint";
      odom.transform.translation.x = 0.2 * i;
      odom.transform.rotation.w = 1.0;
      broadcaster.send_transform(odom);
      std::vector<std::array<float, 3>> points;
      for (int p = 0; p < 40; ++p) points.push_back({static_cast<float>(10.0 - 0.2 * i), -1.0F + 0.05F * static_cast<float>(p), 0.3F});
      client.publish("points", srf_engine::make_cloud(points, {}, "base_footprint", stamp));
    }
    CHECK_EQ(40U, cartographer.loop_stats().keyframes);
    for (int i = 0; i < 200 && cartographer.loop_stats().waiting > 0; ++i) std::this_thread::sleep_for(std::chrono::milliseconds(20));
    CHECK_EQ(0U, cartographer.loop_stats().dropped);
  }  // loop 스레드까지 끝난다
  CHECK_EQ(21U, seen->size());  // keyframe 20 장부터 하나도 안 건너뛰고: 19 – 39
  for (std::size_t i = 0; i < seen->size(); ++i) CHECK_EQ(19 + i, (*seen)[i]);
}

namespace {
struct ShiftCloser final : srf_cartographer::LoopCloser {  // keyframe 30 에서 한 번, 모든 자세를 옆으로 0.5 m 옮긴다
  std::string description() const override { return "test"; }
  bool needs_visual() const override { return true; }
  std::optional<srf_cartographer::LoopClosure> find(const srf_cartographer::LoopInput& input) const override {
    if (input.frames.size() != 31) return std::nullopt;
    srf_cartographer::LoopClosure out;
    for (const auto& pose : input.poses) out.optimized.push_back({pose[0], pose[1] + 0.5, pose[2]});
    for (const auto& submap : input.submaps) out.optimized.push_back({submap.pose[0], submap.pose[1] + 0.5, submap.pose[2]});
    return out;
  }
};
}  // namespace

SRF_TEST(cartographer_publishes_the_corrected_base_poses_when_a_loop_closes) {
  for (const bool lidar : {false, true}) {  // 라이다의 keyframe 은 라이다 자세다: 그래도 base 자세를 낸다
    auto time = std::make_shared<srf_engine::SimulatedTimeSource>(100.0);
    srf_engine::Context::Options options;
    options.time_source = time;
    srf_engine::Context context(options);
    auto plugins = srf_cartographer::builtin_plugins();
    plugins.loop_closers.add("shift", [] { return std::make_unique<ShiftCloser>(); });
    srf_engine::Node client(context, "cartographer_client");
    std::vector<srf_engine::msgs::Path> paths;
    auto sub = client.subscribe<srf_engine::msgs::Path>(srf_engine::MAP_PATH_TOPIC_NAME, [&](const srf_engine::msgs::Path& m) { paths.push_back(m); }, srf_engine::QOS_LATCHED);
    srf_cartographer::CartographerNode cartographer(context, "cartographer", {{"scan_topic", std::string(lidar ? "scan" : "")}, {"points_topic", std::string(lidar ? "" : "points")}, {"mode", std::string("mapping")},
                                                                             {"loop.synchronous", true}, {"loop.plugin", std::string("shift")}}, plugins);
    srf_tf::TransformBroadcaster broadcaster(client);
    for (int i = 0; i < 35; ++i) {
      const double stamp = 100.0 + 0.2 * i;
      time->set(stamp);
      srf_engine::msgs::TransformStamped odom, laser;
      odom.header = srf_engine::msgs::Header{stamp, "odom"}, odom.child_frame_id = "base_footprint";
      odom.transform.translation.x = 0.2 * i, odom.transform.rotation.w = 1.0;
      laser.header = srf_engine::msgs::Header{stamp, "base_footprint"}, laser.child_frame_id = "laser";
      laser.transform.translation.x = 0.3, laser.transform.rotation = srf_engine::math::from_yaw(M_PI);
      broadcaster.send_transform({odom, laser});
      if (lidar) {  // 앞의 벽 (x 10 m) 과 왼쪽 벽 (y 1 m) — 라이다는 뒤를 보고 달렸다
        srf_engine::msgs::LaserScan scan;
        scan.header = srf_engine::msgs::Header{stamp, "laser"};
        scan.angle_min = -M_PI, scan.angle_increment = M_PI / 180.0, scan.range_min = 0.05, scan.range_max = 20.0;
        for (int k = 0; k < 360; ++k) {
          const double a = scan.angle_min + k * scan.angle_increment + M_PI, dx = std::cos(a), dy = std::sin(a);
          scan.ranges.push_back(static_cast<float>(std::min(dx > 0.01 ? (9.7 - 0.2 * i) / dx : 1e9, dy > 0.01 ? 1.0 / dy : 1e9)));
        }
        client.publish("scan", scan);
      } else {
        std::vector<std::array<float, 3>> points;
        for (int p = 0; p < 40; ++p) points.push_back({static_cast<float>(10.0 - 0.2 * i), -1.0F + 0.05F * static_cast<float>(p), 0.3F}), points.push_back({0.05F * static_cast<float>(p), 1.0F, 0.3F});
        client.publish("points", srf_engine::make_cloud(points, {}, "base_footprint", stamp));
      }
    }
    CHECK_EQ(1U, cartographer.loop_closures());
    CHECK_EQ(2U, paths.size());  // 새 지도의 빈 것 하나, loop 하나
    if (paths.size() != 2) continue;
    CHECK(paths[0].poses.empty());
    const auto& path = paths[1];
    CHECK_EQ(31U, path.poses.size());
    CHECK(path.header.stamp >= path.poses.back().header.stamp);
    const auto map_to_odom = cartographer.map_to_odom();  // 처음 넓게 찾으며 몇 cm 옮겨 앉는다: 지금 고친 양과 견준다
    CHECK(map_to_odom[1] > 0.2);
    for (std::size_t i = 0; i < path.poses.size(); ++i) {
      CHECK_NEAR(100.0 + 0.2 * static_cast<double>(i), path.poses[i].header.stamp, 1e-6);
      if (i < 3) continue;  // 넓게 찾아 앉기 전
      CHECK_NEAR(map_to_odom[0] + 0.2 * static_cast<double>(i), path.poses[i].pose.position.x, 0.15);
      CHECK_NEAR(map_to_odom[1], path.poses[i].pose.position.y, 0.15);
      CHECK_NEAR(0.0, srf_engine::math::yaw_of(path.poses[i].pose.orientation), 0.12);
    }
  }
}

SRF_TEST(project_and_insert_use_each_points_own_viewpoint) {  // 카메라 여럿을 합친 구름 (vp_*): 거리 · 빈 칸 광선은 그 점을 본 센서에서
  // base 좌표: 앞 센서 (0.5, 0, 0.3) 가 앞 1 m 의 벽 점을, 뒤 센서 (−0.5, 0, 0.3) 가 뒤 1 m 의 벽 점과 바로 곁 (0.15 m) 의 점을 봤다
  auto cloud = srf_engine::make_cloud({{1.5F, 0.0F, 0.3F}, {-1.5F, 0.0F, 0.3F}, {-0.35F, 0.0F, 0.3F}}, {}, "base", 0.0);
  srf_engine::add_viewpoints(cloud, {{0.5F, 0.0F, 0.3F}, {-0.5F, 0.0F, 0.3F}, {-0.5F, 0.0F, 0.3F}});
  srf_engine::msgs::Transform identity;
  srf_cartographer::ProjectedViewpoints views;
  const auto points = srf_cartographer::project(cloud, identity, 0.1, 1.0, 0.05, 0.0, nullptr, 0.2, {}, nullptr, 0.0, &views);
  CHECK_EQ(2u, points.size());  // 곁의 점은 뒤 센서에서 0.15 m (min_range 0.2) — 원점에서는 0.35 m 라도 버린다
  CHECK_EQ(2u, views.at.size());
  CHECK(views.of_point.size() == 2 && views.of_point[0] == 0 && views.of_point[1] == 1);
  CHECK_NEAR(-0.5, views.at[1][0], 1e-6);
  ProbabilityGrid grid(0.05);
  std::vector<std::optional<std::pair<double, double>>> sensors;
  for (const auto o : views.of_point) sensors.emplace_back(std::pair(views.at[o][0], views.at[o][1]));
  grid.insert_points(points, sensors, {}, {});
  CHECK(grid.probability(1.025, 0.025) < 0.5);    // 앞 센서 → 앞 벽 사이는 비었다
  CHECK(grid.probability(-1.025, 0.025) < 0.5);   // 뒤 센서 → 뒤 벽 사이도
  CHECK(grid.probability(0.025, 0.025) == 0.5);   // 두 센서 사이 (몸) 는 어느 광선도 안 지났다 — 원점 하나로 그었으면 비었다
}

// ── 자리 알아보기 loop (Scan Context · MapClosures) ─────────────────────────────────────────────
namespace place_test {

struct Segment {
  double x0, y0, x1, y1;
};

void add_box(std::vector<Segment>& world, double cx, double cy, double w, double h) {
  const double x0 = cx - w / 2, x1 = cx + w / 2, y0 = cy - h / 2, y1 = cy + h / 2;
  world.push_back({x0, y0, x1, y0}), world.push_back({x1, y0, x1, y1}), world.push_back({x1, y1, x0, y1}), world.push_back({x0, y1, x0, y0});
}

// 사무실 고리 복도: 바깥 14 × 10 m · 가운데 덩어리 8 × 4 m (폭 3 m 고리). 벽 곁의 책상 · 기둥 · 감실은 곳마다 다르다
std::vector<Segment> office_loop() {
  std::vector<Segment> world;
  add_box(world, 7.0, 5.0, 14.0, 10.0);
  add_box(world, 7.0, 5.0, 8.0, 4.0);
  for (const auto& [x, y, w, h] : std::vector<std::array<double, 4>>{{4.5, 0.4, 1.0, 0.6}, {9.0, 0.3, 0.6, 0.5}, {13.6, 4.0, 0.6, 1.2}, {13.5, 8.0, 0.8, 0.6},
                                                                     {10.0, 9.6, 1.5, 0.6}, {5.0, 9.5, 0.6, 0.8}, {2.2, 9.6, 0.8, 0.6}, {0.4, 6.0, 0.6, 1.4},
                                                                     {0.3, 3.2, 0.5, 0.5}, {6.5, 2.8, 1.0, 0.4}, {11.3, 5.5, 0.5, 1.0}, {8.0, 7.3, 0.8, 0.5},
                                                                     {2.7, 4.5, 0.5, 0.8}})
    add_box(world, x, y, w, h);
  return world;
}

// 곧은 복도 30 m (폭 2.4 m): 양쪽 문 감실 (폭 1 m · 깊이 0.3 m) 이 비슷한 간격으로 — 비슷하게 생겼지만 loop 는 없다
std::vector<Segment> corridor() {
  std::vector<Segment> world;
  const auto wall = [&](double y, double depth, const std::vector<double>& doors) {
    double x = 0.0;
    for (const double door : doors) {
      world.push_back({x, y, door, y});
      world.push_back({door, y, door, y + depth}), world.push_back({door, y + depth, door + 1.0, y + depth}), world.push_back({door + 1.0, y + depth, door + 1.0, y});
      x = door + 1.0;
    }
    world.push_back({x, y, 30.0, y});
  };
  wall(-1.2, -0.3, {2.0, 5.1, 8.0, 11.2, 14.0, 17.1, 20.0, 23.2, 26.0});
  wall(1.2, 0.3, {3.5, 6.4, 9.6, 12.5, 15.4, 18.6, 21.5, 24.4, 27.6});
  world.push_back({0.0, -1.2, 0.0, 1.2}), world.push_back({30.0, -1.2, 30.0, 1.2});
  return world;
}

// 깊이 카메라 한 장 (시야 87° · 6 m) 을 바닥에 내린 점 (센서 좌표)
ScanPoints camera_view(const std::vector<Segment>& world, const Pose2& sensor) {
  ScanPoints points;
  constexpr int kRays = 120;
  const double fov = 87.0 * std::numbers::pi / 180.0;
  for (int r = 0; r < kRays; ++r) {
    const double a = -fov / 2 + fov * r / (kRays - 1), dx = std::cos(sensor[2] + a), dy = std::sin(sensor[2] + a);
    double best = 6.0;
    for (const auto& s : world) {
      const double ex = s.x1 - s.x0, ey = s.y1 - s.y0, den = dx * ey - dy * ex;
      if (std::abs(den) < 1e-12) continue;
      const double wx = s.x0 - sensor[0], wy = s.y0 - sensor[1];
      const double t = (wx * ey - wy * ex) / den, u = (wx * dy - wy * dx) / den;
      if (t > 0.05 && u >= 0.0 && u <= 1.0) best = std::min(best, t);
    }
    if (best < 6.0) points.emplace_back(best * std::cos(a), best * std::sin(a));
  }
  return points;
}

// 손에 든 카메라로 길을 따라 걷는다 (0.1 m 마다 keyframe · 걸으며 ±75° 둘러본다). 잰 이음은 걸음마다 yaw 가 drift 씩 밀렸다 → 쌓인 자세 (poses) · 1 m 마다 묶음
struct Run {
  std::vector<std::shared_ptr<const srf_cartographer::Keyframe>> frames;
  std::vector<Pose2> truth, poses;
  std::vector<srf_cartographer::Submap> submaps;
};
Run walk(const std::vector<Segment>& world, const std::vector<std::array<double, 2>>& path, double drift) {
  Run run;
  double s = 0.0;
  for (std::size_t w = 1; w < path.size(); ++w) {
    const double len = std::hypot(path[w][0] - path[w - 1][0], path[w][1] - path[w - 1][1]), heading = std::atan2(path[w][1] - path[w - 1][1], path[w][0] - path[w - 1][0]);
    for (double t = w == 1 ? 0.0 : 0.1; t <= len + 1e-9; t += 0.1, s += 0.1) {
      const double look = 1.3 * std::sin(2.0 * std::numbers::pi * s / 3.0);
      run.truth.push_back({path[w - 1][0] + t * std::cos(heading), path[w - 1][1] + t * std::sin(heading), srf_cartographer::wrap_angle(heading + look)});
    }
  }
  double submap_travel = 0.0;
  for (std::size_t i = 0; i < run.truth.size(); ++i) {
    auto frame = std::make_shared<srf_cartographer::Keyframe>();
    frame->cloud = camera_view(world, run.truth[i]);
    frame->cloud_layer.assign(frame->cloud.size(), 0);
    if (i == 0) {
      run.poses.push_back(run.truth[0]);
    } else {
      auto measured = srf_cartographer::compose(srf_cartographer::inverse(run.truth[i - 1]), run.truth[i]);
      measured[2] += drift;
      frame->from_previous = measured, frame->chained = true;
      submap_travel += std::hypot(measured[0], measured[1]);
      run.poses.push_back(srf_cartographer::compose(run.poses.back(), measured));
    }
    if (run.submaps.empty() || submap_travel >= 1.0) {
      run.submaps.push_back({run.poses.back(), std::make_shared<ProbabilityGrid>(0.05), i, 0, {}});
      submap_travel = 0.0;
    }
    auto& submap = run.submaps.back();
    ++submap.count;
    frame->submap = run.submaps.size() - 1;
    frame->local = srf_cartographer::compose(srf_cartographer::inverse(submap.pose), run.poses.back());
    const double c = std::cos(frame->local[2]), sn = std::sin(frame->local[2]);
    ScanPoints hits;
    for (const auto& [x, y] : frame->cloud) hits.emplace_back(frame->local[0] + c * x - sn * y, frame->local[1] + sn * x + c * y);
    submap.grid->insert({frame->local[0], frame->local[1]}, hits);
    run.frames.push_back(std::move(frame));
  }
  return run;
}

// 노드처럼 keyframe 이 쌓이는 동안 (5 장마다) loop 를 찾아 닫은 것 모두: {지금 keyframe, 결과} (풀어 고친 자세는 다음 찾기에 안 넣는다 — 찾을 때마다 따로)
std::vector<std::pair<std::size_t, srf_cartographer::LoopClosure>> closures(const srf_cartographer::LoopCloser& closer, const Run& run, double* worst_ms = nullptr) {
  std::vector<std::pair<std::size_t, srf_cartographer::LoopClosure>> out;
  for (std::size_t k = 20; k < run.frames.size(); k += 5) {
    std::vector<std::shared_ptr<const srf_cartographer::Keyframe>> frames(run.frames.begin(), run.frames.begin() + static_cast<std::ptrdiff_t>(k + 1));
    std::vector<Pose2> poses(run.poses.begin(), run.poses.begin() + static_cast<std::ptrdiff_t>(k + 1));
    std::vector<srf_cartographer::Submap> submaps;
    for (const auto& submap : run.submaps)
      if (submap.first <= k) submaps.push_back(submap), submaps.back().count = std::min(submap.count, k + 1 - submap.first);
    const std::vector<srf_cartographer::PoseGraphEdge> loops;
    const auto start = std::chrono::steady_clock::now();
    auto closure = closer.find(srf_cartographer::LoopInput{frames, poses, submaps, loops, 0.05});
    if (worst_ms != nullptr) *worst_ms = std::max(*worst_ms, std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - start).count());
    if (closure) out.emplace_back(k, std::move(*closure));
  }
  return out;
}

double yaw_gap(double a, double b) { return std::abs(srf_cartographer::wrap_angle(a - b)); }

}  // namespace place_test

// 방향이 정해진 장면을 돌리고 옮겨 보면: Scan Context 는 돈 각도 (sector 단위) 를, MapClosures 는 옮긴 자세까지 그대로 준다 (부호 · 좌표 약속)
SRF_TEST(place_descriptors_find_the_turn_between_two_views) {
  const auto world = place_test::office_loop();
  std::vector<srf_cartographer::PlacePoint> base;
  const Pose2 at{2.0, 1.5, 0.0};
  for (double yaw = -3.0; yaw < 3.2; yaw += 1.5)  // 한 자리에서 둘러본 점 (360°)
    for (const auto& [x, y] : place_test::camera_view(world, {at[0], at[1], yaw})) base.push_back({std::cos(yaw) * x - std::sin(yaw) * y, std::sin(yaw) * x + std::cos(yaw) * y, 0});
  const Pose2 moved{0.6, -0.3, 0.7};  // candidate (base) 좌표에서 본 query 자세
  std::vector<srf_cartographer::PlacePoint> query;
  for (const auto& p : base) {
    const auto q = srf_cartographer::compose(srf_cartographer::inverse(moved), Pose2{p.x, p.y, 0.0});
    query.push_back({q[0], q[1], 0});
  }
  const auto a = srf_cartographer::make_scan_context(base, 20, 60, 8.0);
  std::vector<srf_cartographer::PlacePoint> turned;  // 자리는 그대로 · 돌기만
  for (const auto& p : base) turned.push_back({std::cos(-0.7) * p.x - std::sin(-0.7) * p.y, std::sin(-0.7) * p.x + std::cos(-0.7) * p.y, 0});
  const auto [distance, yaw] = srf_cartographer::scan_context_distance(srf_cartographer::make_scan_context(turned, 20, 60, 8.0), a);
  CHECK(distance < 0.1);
  CHECK(place_test::yaw_gap(yaw, 0.7) < 6.0 * std::numbers::pi / 180.0);  // sector 하나 (6°) 안
  const auto [far, far_yaw] = srf_cartographer::scan_context_distance(srf_cartographer::make_scan_context(query, 20, 60, 8.0), a);
  std::printf("  scan context: 돌기만 거리 %.3f · yaw %.1f° / 0.67 m 옮기고 돌면 거리 %.3f · yaw %.1f° (참 40.1° — Scan Context 는 자리가 같을 때만, 그래서 지역 지도의 0.2 m 마다 후보)\n", distance, yaw * 180.0 / std::numbers::pi, far, far_yaw * 180.0 / std::numbers::pi);
  const auto features = srf_cartographer::make_place_features(base, 8.0, 0.05, 0.05);
  const auto query_features = srf_cartographer::make_place_features(query, 8.0, 0.05, 0.05);
  const auto match = srf_cartographer::match_place_features(query_features, features, 50, 0.15);
  CHECK(match.has_value());
  if (match) {
    std::printf("  map closures: 특징 %zu · %zu, inlier %zu, 자세 (%.2f, %.2f, %.1f°) (참 0.60, -0.30, 40.1°)\n", features.at.size(), query_features.at.size(), match->inliers,
                match->candidate_from_query[0], match->candidate_from_query[1], match->candidate_from_query[2] * 180.0 / std::numbers::pi);
    CHECK(std::hypot(match->candidate_from_query[0] - moved[0], match->candidate_from_query[1] - moved[1]) < 0.2);
    CHECK(place_test::yaw_gap(match->candidate_from_query[2], moved[2]) < 3.0 * std::numbers::pi / 180.0);
  }
}

// 사무실 고리를 한 바퀴 반 돈다 — 처음 자리에 오면 쌓인 밀림이 1 m · 20° 를 넘는다: 지금 자세 둘레만 보는 SubmapLoopCloser 는 못 닫고,
//   ScanContext · MapClosures 는 지도 전체에서 그 자리를 찾아 맞는 keyframe · 자세로 닫는다 (닫은 것이 모두 맞는 자리)
SRF_TEST(place_loop_closers_close_a_drifted_loop_the_submap_closer_misses) {
  const auto run = place_test::walk(place_test::office_loop(), {{1.5, 1.5}, {12.5, 1.5}, {12.5, 8.5}, {1.5, 8.5}, {1.5, 1.5}, {12.5, 1.5}, {12.5, 8.5}}, 0.06 * std::numbers::pi / 180.0);
  const std::size_t back = 360;  // 한 바퀴 (36 m) 돌아 처음 자리
  const double drift = std::hypot(run.poses[back][0] - run.truth[back][0], run.poses[back][1] - run.truth[back][1]);
  std::printf("  keyframe %zu · 묶음 %zu · 처음 자리에 돌아왔을 때 밀림 %.2f m %.1f°\n", run.frames.size(), run.submaps.size(), drift, place_test::yaw_gap(run.poses[back][2], run.truth[back][2]) * 180.0 / std::numbers::pi);
  CHECK(drift > 1.0);
  srf_engine::Context context;
  srf_engine::Node node(context, "loop_host");
  srf_cartographer::SubmapLoopCloser submap;
  srf_cartographer::ScanContextLoopCloser scan_context;
  srf_cartographer::MapClosuresLoopCloser map_closures;
  submap.configure(node, "loop"), scan_context.configure(node, "loop"), map_closures.configure(node, "loop");  // 같은 자리 — min_score · min_travel 을 같이 쓴다
  CHECK(place_test::closures(submap, run).empty());
  for (const srf_cartographer::LoopCloser* closer : {static_cast<const srf_cartographer::LoopCloser*>(&scan_context), static_cast<const srf_cartographer::LoopCloser*>(&map_closures)}) {
    double worst_ms = 0.0;
    const auto found = place_test::closures(*closer, run, &worst_ms);
    CHECK(!found.empty());
    std::printf("  %s: 닫은 것 %zu 번 · find 최대 %.1f ms\n", closer->description().substr(0, 12).c_str(), found.size(), worst_ms);
    for (const auto& [k, closure] : found) {  // 닫은 것마다 이음이 참 상대 자세와 맞는다 (엉뚱한 곳은 하나도 없다 — MapClosures 는 2 m 떨어진 keyframe 도 바르게 잇는다)
      const auto& loop = closure.loops.back();
      const Pose2 truth = srf_cartographer::compose(srf_cartographer::inverse(run.truth[loop.from]), run.truth[k]);
      if (std::hypot(loop.measured[0] - truth[0], loop.measured[1] - truth[1]) >= 0.1)
        std::printf("    틀림: keyframe %zu ↔ %zu 실제 (%.2f, %.2f, %.1f°) 이음 (%.2f, %.2f, %.1f°)\n", loop.from, k, truth[0], truth[1], truth[2] * 180.0 / std::numbers::pi,
                    loop.measured[0], loop.measured[1], loop.measured[2] * 180.0 / std::numbers::pi);
      CHECK(std::hypot(loop.measured[0] - truth[0], loop.measured[1] - truth[1]) < 0.1);
      CHECK(place_test::yaw_gap(loop.measured[2], truth[2]) < 2.0 * std::numbers::pi / 180.0);
    }
    if (found.empty()) continue;
    const auto& [k, closure] = found.front();
    const auto& loop = closure.loops.back();
    const Pose2 truth = srf_cartographer::compose(srf_cartographer::inverse(run.truth[loop.from]), run.truth[k]);
    const auto& fixed = closure.optimized[k];
    std::printf("  %s: keyframe %zu ↔ %zu (실제 %.2f m 떨어짐) · 점수 %.2f · 이음 오차 %.3f m %.1f° · 푼 뒤 지금 자세 오차 %.3f m %.1f°\n", closer->description().substr(0, 12).c_str(),
                loop.from, k, std::hypot(truth[0], truth[1]), closure.score, std::hypot(loop.measured[0] - truth[0], loop.measured[1] - truth[1]),
                place_test::yaw_gap(loop.measured[2], truth[2]) * 180.0 / std::numbers::pi, std::hypot(fixed[0] - run.truth[k][0], fixed[1] - run.truth[k][1]),
                place_test::yaw_gap(fixed[2], run.truth[k][2]) * 180.0 / std::numbers::pi);
    CHECK(loop.to == k);
    CHECK(std::hypot(loop.measured[0] - truth[0], loop.measured[1] - truth[1]) < 0.1);
    CHECK(place_test::yaw_gap(loop.measured[2], truth[2]) < 2.0 * std::numbers::pi / 180.0);
    // 푼 뒤 지금 자세: 옛 keyframe 자체의 밀림 (처음부터 쌓인 것) 이 남아 0 은 아니다 — 밀림의 1/4 아래로
    CHECK(std::hypot(fixed[0] - run.truth[k][0], fixed[1] - run.truth[k][1]) < 0.3);
    CHECK(place_test::yaw_gap(fixed[2], run.truth[k][2]) < 0.25 * place_test::yaw_gap(run.poses[k][2], run.truth[k][2]));
  }
}

// 문 감실이 비슷한 간격으로 이어진 곧은 복도를 끝까지 걸으면 (loop 없음) 아무것도 닫지 않는다.
//   막는 것은 주로 옮기는 양 한도다 — 비슷한 문 앞은 descriptor 문턱 · 매칭 점수를 넘기도 한다 (곧은 길에서 엉뚱한 문은 지나온 거리만큼 옮기려 한다)
SRF_TEST(place_loop_closers_do_not_close_a_similar_looking_corridor) {
  const auto run = place_test::walk(place_test::corridor(), {{0.5, 0.0}, {29.5, 0.0}}, 0.02 * std::numbers::pi / 180.0);
  srf_engine::Context context;
  srf_engine::Node node(context, "loop_host");
  srf_cartographer::SubmapLoopCloser submap;
  srf_cartographer::ScanContextLoopCloser scan_context;
  srf_cartographer::MapClosuresLoopCloser map_closures;
  submap.configure(node, "loop"), scan_context.configure(node, "loop"), map_closures.configure(node, "loop");
  CHECK(place_test::closures(submap, run).empty());
  CHECK(place_test::closures(scan_context, run).empty());
  CHECK(place_test::closures(map_closures, run).empty());
}

namespace visual_loop_test {
// 2.4 m 네모를 돈다. 방의 점 1200 개 (무늬는 저마다 다름) 가운데 앞 ±45° · 4 m 안의 것이 특징점. lie(k) 가 있으면 그 장은 그만큼 옆에서 본 것처럼 그린다 (닮은 다른 곳)
struct Run {
  std::vector<std::shared_ptr<const srf_cartographer::Keyframe>> frames;
  std::vector<Pose2> poses;
  std::vector<srf_cartographer::Submap> submaps;
};
Run walk(std::size_t count, const std::function<std::optional<Pose2>(std::size_t)>& lie, const std::function<bool(std::size_t)>& sees) {
  std::uint64_t state = 7;
  const auto bits = [&state] { state ^= state << 13, state ^= state >> 7, state ^= state << 17; return state; };
  const auto between = [&bits](double low, double high) { return low + (high - low) * static_cast<double>(bits() >> 11) / 9007199254740992.0; };
  std::vector<std::pair<std::array<double, 3>, std::array<std::uint64_t, 4>>> room;
  for (int i = 0; i < 1200; ++i) room.push_back({{between(-2.0, 4.4), between(-2.0, 4.4), between(0.0, 2.0)}, {bits(), bits(), bits(), bits()}});
  Run run;
  Pose2 at{0.0, 0.0, 0.0};
  for (std::size_t k = 0; k < count; ++k) {
    auto frame = std::make_shared<srf_cartographer::Keyframe>();
    if (k > 0) {
      const Pose2 step = k % 28 >= 24 ? Pose2{0.0, 0.0, std::numbers::pi / 8.0} : Pose2{0.1, 0.0, 0.0};  // 변 24 걸음, 모퉁이 4 걸음
      at = srf_cartographer::compose(at, step);
      frame->from_previous = step, frame->chained = true;
    }
    if (k % 14 == 0) run.submaps.push_back({at, std::make_shared<srf_cartographer::ProbabilityGrid>(0.05), k, 0, nullptr, {}});
    ++run.submaps.back().count;
    frame->stamp = 0.2 * static_cast<double>(k), frame->submap = run.submaps.size() - 1;
    frame->local = srf_cartographer::compose(srf_cartographer::inverse(run.submaps.back().pose), at);
    if (sees(k)) {
      auto view = std::make_shared<srf_cartographer::VisualFrame>();
      view->eye = {0.0, 0.0, 1.0};
      const Pose2 from = srf_cartographer::inverse(srf_cartographer::compose(at, lie(k).value_or(Pose2{0.0, 0.0, 0.0})));
      for (const auto& [p, code] : room) {
        const Pose2 q = srf_cartographer::compose(from, Pose2{p[0], p[1], 0.0});
        const double far = std::sqrt(q[0] * q[0] + q[1] * q[1] + (p[2] - 1.0) * (p[2] - 1.0));
        if (q[0] > 0.3 && std::abs(q[1]) < q[0] && far < 4.0) view->features.push_back({{q[0], q[1], p[2]}, {q[0] / far, q[1] / far, (p[2] - 1.0) / far}, code});
      }
      frame->visual = std::move(view);
    }
    run.frames.push_back(std::move(frame)), run.poses.push_back(at);
  }
  return run;
}
// keyframe 하나씩 늘리며 찾는다 (노드처럼 받은 이음을 다음에 넘긴다). 닫은 수와, 지도가 가장 많이 옮겨진 만큼 (사슬이 정확하니 0 이어야 맞다)
std::pair<std::size_t, double> closures(const Run& run, double kernel, std::int64_t confirm, std::size_t* rejected = nullptr) {
  srf_engine::Context context;
  srf_engine::Node node(context, "loop_host");
  srf_cartographer::VisualLoopCloser closer;
  closer.configure(node, "loop");
  context.parameters().set("loop_host", "loop.visual_robust_kernel", srf_engine::ParamValue{kernel});
  context.parameters().set("loop_host", "loop.visual_confirm", srf_engine::ParamValue{confirm});
  std::vector<srf_cartographer::PoseGraphEdge> loops;
  std::size_t closed = 0;
  double worst = 0.0;
  for (std::size_t k = 20; k < run.frames.size(); ++k) {
    std::vector<srf_cartographer::Submap> submaps(run.submaps.begin(), run.submaps.begin() + static_cast<std::ptrdiff_t>(run.frames[k]->submap + 1));
    auto closure = closer.find(srf_cartographer::LoopInput{{run.frames.begin(), run.frames.begin() + static_cast<std::ptrdiff_t>(k + 1)},
                                                          {run.poses.begin(), run.poses.begin() + static_cast<std::ptrdiff_t>(k + 1)}, submaps, loops, 0.05, rejected});
    if (!closure) continue;
    ++closed, loops = closure->loops;
    for (std::size_t i = 0; i <= k; ++i) worst = std::max(worst, std::hypot(closure->optimized[i][0] - run.poses[i][0], closure->optimized[i][1] - run.poses[i][1]));
  }
  return {closed, worst};
}
}  // namespace visual_loop_test

SRF_TEST(visual_loop_closer_is_not_bent_by_false_loops) {
  using namespace visual_loop_test;
  const Pose2 wrong{1.0, 0.0, 10.0 * std::numbers::pi / 180.0};
  const auto never = [](std::size_t) { return std::optional<Pose2>{}; };
  // 처음 20 장과 한 바퀴 (112 장) 뒤만 본다
  const auto honest = walk(125, never, [](std::size_t k) { return k < 20 || k >= 112; });
  const auto lone = walk(125, [&](std::size_t k) { return k == 118 ? std::optional(wrong) : std::nullopt; }, [](std::size_t k) { return k < 20 || k == 118; });
  const auto six = walk(125, [&](std::size_t k) { return k >= 116 ? std::optional(wrong) : std::nullopt; }, [](std::size_t k) { return k < 20 || (k >= 116 && k < 122); });
  const auto off = closures(lone, 0.0, 0);
  CHECK(off.first == 1 && off.second > 0.5);  // 둘 다 끄면 거짓 하나가 지도를 크게 튼다 — 이 시험이 뜻이 있다
  CHECK_EQ(0U, closures(lone, 0.0, 1).first);  // 확인: 한 장만의 착각
  CHECK(closures(six, 0.0, 1).first > 0);      // 확인은 서로 맞는 거짓을 못 막는다
  std::size_t rejected = 0;
  CHECK_EQ(0U, closures(lone, 10.0, 0, &rejected).first);
  CHECK_EQ(1U, rejected);  // 버린 것은 센다
  CHECK_EQ(0U, closures(six, 10.0, 0).first);  // 그것은 커널이 막는다
  const auto plain = closures(honest, 0.0, 0), robust = closures(honest, 10.0, 1);
  CHECK(plain.first > 0);
  CHECK_EQ(plain.first, robust.first);  // 참 loop 는 그대로 닫는다
  CHECK(robust.second < 0.01);
}

// ring key 후보 고르기를 keyframe 10000 개에 다 재도 얼마인가 (GPU 로 옮길지 정하려고 잰다)
SRF_TEST(scan_context_ring_key_search_is_cheap_on_cpu) {
  std::vector<srf_cartographer::ScanContext> all(10000);
  std::uint32_t seed = 1;
  for (auto& sc : all) {
    sc.rings = 20, sc.sectors = 60;
    for (int r = 0; r < 20; ++r) sc.ring_key.push_back(static_cast<float>((seed = seed * 1664525U + 1013904223U) >> 8) / 16777216.0f);
  }
  const auto start = std::chrono::steady_clock::now();
  double best = 1e9;
  for (const auto& sc : all) best = std::min(best, srf_cartographer::ring_key_distance(all.front(), sc));
  const double ms = std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - start).count();
  std::printf("  ring key 10000 개 다 재기: %.3f ms\n", ms);
  CHECK(best == 0.0);
  CHECK(ms < 50.0);
}

// SubmapLoopCloser 가 받아들인 loop 이음을 다음 찾기에 다시 넣어도 (노드처럼) 같은 묶음을 가리킨다 — keyframe 이 늘어도 번호가 밀리지 않는다
SRF_TEST(submap_loop_closer_lets_a_better_match_replace_a_wrong_old_loop) {
  const auto run = place_test::walk(place_test::office_loop(), {{1.5, 1.5}, {12.5, 1.5}, {12.5, 8.5}, {1.5, 8.5}, {1.5, 1.5}, {12.5, 1.5}, {12.5, 8.5}}, 0.004 * std::numbers::pi / 180.0);
  srf_engine::Context context;
  srf_engine::Node node(context, "loop_host");
  srf_cartographer::SubmapLoopCloser closer;
  closer.configure(node, "loop");
  std::size_t tried = 0;
  for (std::size_t k = 20; k < run.frames.size() && tried == 0; k += 5) {
    std::vector<std::shared_ptr<const srf_cartographer::Keyframe>> frames(run.frames.begin(), run.frames.begin() + static_cast<std::ptrdiff_t>(k + 1));
    std::vector<Pose2> poses(run.poses.begin(), run.poses.begin() + static_cast<std::ptrdiff_t>(k + 1));
    std::vector<srf_cartographer::Submap> submaps;
    for (const auto& submap : run.submaps)
      if (submap.first <= k) submaps.push_back(submap), submaps.back().count = std::min(submap.count, k + 1 - submap.first);
    const auto right = closer.find(srf_cartographer::LoopInput{frames, poses, submaps, {}, 0.05});
    if (!right) continue;
    ++tried;
    auto wrong = right->loops.back();  // 같은 묶음에 1 m 틀리게 닫힌 예전 loop (조금 전 keyframe)
    while (wrong.to > 0 && std::hypot(poses[k][0] - poses[wrong.to][0], poses[k][1] - poses[wrong.to][1]) < 1.1) --wrong.to;
    wrong.measured[0] += 1.0;
    wrong.score = 0.1;
    const auto fixed = closer.find(srf_cartographer::LoopInput{frames, poses, submaps, {wrong}, 0.05});
    CHECK(fixed.has_value());
    if (fixed) CHECK_EQ(1U, fixed->loops.size());  // 틀린 것은 버렸다
    wrong.score = 0.99;  // 예전 것이 더 잘 맞았으면 그대로 믿는다
    CHECK(!closer.find(srf_cartographer::LoopInput{frames, poses, submaps, {wrong}, 0.05}).has_value());
  }
  CHECK_EQ(1U, tried);
}

SRF_TEST(submap_loop_closer_keeps_its_old_loops_as_keyframes_grow) {
  const auto run = place_test::walk(place_test::office_loop(), {{1.5, 1.5}, {12.5, 1.5}, {12.5, 8.5}, {1.5, 8.5}, {1.5, 1.5}, {12.5, 1.5}, {12.5, 8.5}}, 0.004 * std::numbers::pi / 180.0);
  srf_engine::Context context;
  srf_engine::Node node(context, "loop_host");
  srf_cartographer::SubmapLoopCloser closer;
  closer.configure(node, "loop");
  std::vector<srf_cartographer::PoseGraphEdge> loops;
  std::size_t closed = 0;
  double worst = 0.0;
  for (std::size_t k = 20; k < run.frames.size(); k += 5) {
    std::vector<std::shared_ptr<const srf_cartographer::Keyframe>> frames(run.frames.begin(), run.frames.begin() + static_cast<std::ptrdiff_t>(k + 1));
    std::vector<Pose2> poses(run.poses.begin(), run.poses.begin() + static_cast<std::ptrdiff_t>(k + 1));
    std::vector<srf_cartographer::Submap> submaps;
    for (const auto& submap : run.submaps)
      if (submap.first <= k) submaps.push_back(submap), submaps.back().count = std::min(submap.count, k + 1 - submap.first);
    auto closure = closer.find(srf_cartographer::LoopInput{frames, poses, submaps, loops, 0.05});
    if (!closure) continue;
    ++closed;
    loops = closure->loops;
    worst = 0.0;
    for (std::size_t i = 0; i <= k; ++i) worst = std::max(worst, std::hypot(closure->optimized[i][0] - run.truth[i][0], closure->optimized[i][1] - run.truth[i][1]));
  }
  std::printf("  submap loop: 닫은 것 %zu 번 · 남은 이음 %zu · 마지막 풀이의 최대 오차 %.3f m\n", closed, loops.size(), worst);
  CHECK(closed >= 3);
  CHECK(loops.size() >= 3);  // 예전 이음이 엉뚱한 마디를 가리키면 풀고 나서 어긋나 버려진다
  CHECK(worst < 0.3);
}

namespace {
// 글자 그림 → 지도 (0.05 m 칸): '.' 빈 칸 20 · '#' 벽 90 · '~' 반반 50 · '?' 모름
srf_engine::msgs::OccupancyGrid drawn(const std::vector<std::string>& rows) {
  srf_engine::msgs::OccupancyGrid map;
  map.info.resolution = 0.05;
  map.info.width = static_cast<std::uint32_t>(rows[0].size()), map.info.height = static_cast<std::uint32_t>(rows.size());
  for (const auto& row : rows)
    for (const char c : row) map.data.push_back(c == '?' ? std::int8_t{-1} : c == '#' ? std::int8_t{90} : c == '~' ? std::int8_t{50} : std::int8_t{20});
  return map;
}
std::string filled_cells(const srf_engine::msgs::OccupancyGrid& before, const srf_engine::msgs::OccupancyGrid& after) {  // 바뀐 칸 번호
  std::string out;
  for (std::size_t i = 0; i < before.data.size(); ++i)
    if (before.data[i] != after.data[i]) out += std::to_string(i) + (before.data[i] == -1 && after.data[i] == 0 ? " " : "! ");
  return out;
}
std::string fill(const std::vector<std::string>& rows, double diameter) {
  const auto before = drawn(rows);
  auto after = before;
  (void)srf_cartographer::fill_holes(after, diameter);
  return filled_cells(before, after);
}
}  // namespace

SRF_TEST(fill_holes_fills_only_small_unknown_cells_inside_free_space) {
  CHECK_EQ(std::string("6 "), fill({"....", ".?.."}, 0.0) + fill({".....", ".?...", "....."}, 0.15));
  CHECK_EQ(std::string(), fill({".....", ".?#..", "....."}, 0.5));   // 벽에 닿았다
  CHECK_EQ(std::string(), fill({"..#..", ".?...", "....."}, 0.5));   // 비스듬히 닿아도
  CHECK_EQ(std::string(), fill({".....", ".?~..", "....."}, 0.5));   // 벽인지 반반인 칸도 빈 칸이 아니다
  CHECK_EQ(std::string(), fill({".....", ".?...", ".?..."}, 0.5));   // 지도 가장자리 = 바깥과 이어졌다
  CHECK_EQ(std::string(), fill({"?....", ".?...", "..?..", "....."}, 0.5));  // 비스듬히 바깥과 이어졌다
  CHECK_EQ(std::string(), fill({".......", "###?###", "......."}, 0.5));     // 벽의 틈 (문)
  // 2 × 2 칸을 담는 원: 0.1 × √2 = 0.1414 m — 값보다 작은 것만
  const std::vector<std::string> square{"....", ".??.", ".??.", "...."};
  CHECK_EQ(std::string(), fill(square, 0.141));
  CHECK_EQ(std::string("5 6 9 10 "), fill(square, 0.142));
  // 길고 가는 것은 길이로 잰다 (4 칸: 0.206 m)
  CHECK_EQ(std::string(), fill({"......", ".????.", "......"}, 0.2));
  // 채운 칸이 옆 덩어리를 채우게 하지 않는다 · 저마다 따로 본다
  CHECK_EQ(std::string("8 "), fill({".......", ".?.??#.", "......."}, 0.15));
  srf_engine::msgs::OccupancyGrid empty;
  empty.info.resolution = 0.05;
  CHECK_EQ(std::size_t{0}, srf_cartographer::fill_holes(empty, 0.15));
}

SRF_TEST(fill_holes_is_quick_on_a_large_map) {
  srf_engine::msgs::OccupancyGrid map;
  map.info.resolution = 0.05, map.info.width = map.info.height = 2000;
  map.data.assign(4000000, -1);
  std::uint32_t seed = 1;
  for (int y = 300; y < 1700; ++y)  // 둘레는 바깥 모름, 안은 빈 칸에 2 % 구멍
    for (int x = 300; x < 1700; ++x) map.data[static_cast<std::size_t>(y * 2000 + x)] = (seed = seed * 1664525U + 1013904223U) / 65536U % 50 == 0 ? std::int8_t{-1} : std::int8_t{20};
  const auto start = std::chrono::steady_clock::now();
  const auto filled = srf_cartographer::fill_holes(map, 0.15);
  const double ms = std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - start).count();
  std::printf("  fill_holes 2000x2000: %zu cells, %.0f ms\n", filled, ms);
  CHECK(filled > 10000U);
  CHECK(ms < 2000.0);
}

namespace {
// 면 위 1.5 cm 간격의 점: at + a·u + b·v (a · b 는 가운데가 0), 색은 a 를 따라 바뀐다. keep(a, b) 인 곳만
template <class Keep>
void add_patch(srf_cartographer::SurfacePoints& out, const std::array<double, 3>& at, const std::array<double, 3>& u, const std::array<double, 3>& v, double half_u, double half_v, const Keep& keep) {
  for (double a = -half_u; a <= half_u; a += 0.015)
    for (double b = -half_v; b <= half_v; b += 0.015) {
      if (!keep(a, b)) continue;
      out.points.push_back({static_cast<float>(at[0] + a * u[0] + b * v[0]), static_cast<float>(at[1] + a * u[1] + b * v[1]), static_cast<float>(at[2] + a * u[2] + b * v[2])});
      out.colors.push_back({static_cast<std::uint8_t>(128 + 100 * a / half_u), 60, 200});
    }
}
}  // namespace

SRF_TEST(surface_hole_points_fill_a_hole_in_a_flat_surface_only) {
  using srf_cartographer::surface_hole_points;
  const std::array<double, 3> up{0, 0, 1}, along{std::cos(0.5), std::sin(0.5), 0}, across{-std::sin(0.5), std::cos(0.5), 0};  // 비스듬한 벽
  const auto hole = [](double at_a, double at_b, double size) { return [=](double a, double b) { return std::hypot(a - at_a, b - at_b) > size / 2; }; };
  srf_cartographer::SurfacePoints wall;
  add_patch(wall, {1, 2, 0.6}, along, up, 0.6, 0.5, hole(0.1, 0.05, 0.12));
  CHECK_EQ(std::size_t{0}, surface_hole_points(wall, 0.02, 0.1).points.size());  // 구멍이 값보다 크다
  const auto made = surface_hole_points(wall, 0.02, 0.2);
  CHECK(made.points.size() > 15U && made.points.size() < 50U);  // 0.12 m 원 ÷ 2 cm 칸 = 28
  CHECK_EQ(made.points.size(), made.colors.size());
  int low = 255, high = 0;
  for (std::size_t n = 0; n < made.points.size(); ++n) {
    const double dx = made.points[n][0] - 1, dy = made.points[n][1] - 2, dz = made.points[n][2] - 0.6;
    CHECK_NEAR(0.0, dx * across[0] + dy * across[1], 0.005);                                    // 벽 위
    CHECK(std::hypot(dx * along[0] + dy * along[1] - 0.1, dz - 0.05) < 0.08);                   // 구멍 안
    low = std::min<int>(low, made.colors[n][0]), high = std::max<int>(high, made.colors[n][0]);  // 구멍 양쪽의 색 (135 · 155) 사이에서 바뀐다
  }
  CHECK(low > 130 && high < 160 && high - low >= 5);

  for (int i = -10; i <= 10; ++i)  // 구멍의 가운데가 나눈 정육면체 (0.3 m) 의 경계를 지나가도: 빠뜨리지도, 두 번 채우지도 않는다
    for (int j = -10; j <= 10; ++j) {
      srf_cartographer::SurfacePoints floor;
      add_patch(floor, {1.2 + 0.002 * i, 0.002 * j, 0}, {1, 0, 0}, {0, 1, 0}, 0.4, 0.4, hole(0, 0, 0.1));
      const auto points = surface_hole_points(floor, 0.02, 0.15).points;
      double closest = points.empty() ? 0.0 : 1.0;
      for (std::size_t a = 0; a < points.size(); ++a)
        for (std::size_t b = 0; b < a; ++b) closest = std::min<double>(closest, std::hypot(points[a][0] - points[b][0], points[a][1] - points[b][1], points[a][2] - points[b][2]));
      CHECK(closest > 0.019);  // 한 번 채운 점은 2 cm 칸마다 하나
    }
  for (int i = -10; i <= 10; ++i) {  // 경계 양쪽의 다른 두 구멍 (사이 5 cm) 은 둘 다 채운다
    srf_cartographer::SurfacePoints floor;
    const double x = 1.2 + 0.002 * i;
    add_patch(floor, {x, 0, 0}, {1, 0, 0}, {0, 1, 0}, 0.4, 0.4, [&](double a, double b) { return hole(-0.075, 0, 0.1)(a, b) && hole(0.075, 0, 0.1)(a, b); });
    const auto points = surface_hole_points(floor, 0.02, 0.15).points;
    const auto left = std::count_if(points.begin(), points.end(), [x](const auto& p) { return p[0] < x; });
    CHECK(left > 3 && static_cast<std::ptrdiff_t>(points.size()) - left > 3);
  }

  srf_cartographer::SurfacePoints boxes;  // 나란한 상자 둘 (사이 8 cm): 위아래가 뚫린 틈
  add_patch(boxes, {0, 0, 0.3}, {1, 0, 0}, up, 0.4, 0.3, [](double a, double) { return std::abs(a) > 0.04; });
  CHECK_EQ(std::size_t{0}, surface_hole_points(boxes, 0.02, 0.3).points.size());

  srf_cartographer::SurfacePoints edge;  // 벽 가장자리의 파인 곳
  add_patch(edge, {0, 0, 0.3}, {1, 0, 0}, up, 0.4, 0.3, hole(0.0, 0.3, 0.12));
  CHECK_EQ(std::size_t{0}, surface_hole_points(edge, 0.02, 0.3).points.size());

  srf_cartographer::SurfacePoints clutter;  // 어수선한 덩어리: 자르면 어디나 구멍이 있지만 면이 아니다
  std::uint32_t seed = 1;
  const auto next = [&seed] { return static_cast<float>((seed = seed * 1664525U + 1013904223U) / 65536U) / 65536.0F; };
  for (int n = 0; n < 12000; ++n) clutter.points.push_back({next(), next(), next()}), clutter.colors.push_back({1, 2, 3});
  CHECK_EQ(std::size_t{0}, surface_hole_points(clutter, 0.02, 0.2).points.size());
}

SRF_TEST(surface_hole_points_time) {
  for (const std::size_t wanted : {std::size_t{50000}, std::size_t{300000}}) {
    srf_cartographer::SurfacePoints room;  // 바닥과 네 벽, 0.4 m 마다 구멍
    const double side = std::sqrt(static_cast<double>(wanted) * 0.015 * 0.015 / 1.8) / 2;
    const auto keep = [](double a, double b) { return std::hypot(a - 0.4 * std::round(a / 0.4), b - 0.4 * std::round(b / 0.4)) > 0.05; };
    add_patch(room, {0, 0, 0}, {1, 0, 0}, {0, 1, 0}, side, side, keep);
    for (const double s : {-1.0, 1.0}) {
      add_patch(room, {s * side, 0, side * 0.2}, {0, 1, 0}, {0, 0, 1}, side, side * 0.2, keep);
      add_patch(room, {0, s * side, side * 0.2}, {1, 0, 0}, {0, 0, 1}, side, side * 0.2, keep);
    }
    const auto start = std::chrono::steady_clock::now();
    const auto made = srf_cartographer::surface_hole_points(room, 0.02, 0.15);
    std::printf("  surface_hole_points %zu points: +%zu, %.0f ms\n", room.points.size(), made.points.size(),
                std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - start).count());
    CHECK(made.points.size() > room.points.size() / 100);
  }
}

SRF_TEST(fill_holes_parameters_explain_what_they_refuse) {
  srf_engine::Context context;
  srf_cartographer::CartographerNode cartographer(context, "cartographer");
  const auto reason = [&](const std::string& name, const srf_engine::ParamValue& value) -> std::string {
    try {
      context.parameters().set("cartographer", name, value);
      return "";
    } catch (const std::exception& error) {
      return error.what();
    }
  };
  for (const char* name : {"fill_holes_2d", "fill_holes_3d"}) {
    CHECK_EQ(std::string(name) == "fill_holes_3d" ? "full" : "none", std::get<std::string>(context.parameters().get("cartographer", name)));
    CHECK_EQ(std::string(), reason(name, std::string("0.15")));
    for (const char* bad : {"", "0", "-0.1", "abc", "0.15m", "nan", "inf"}) CHECK(reason(name, std::string(bad)).find("0 보다 큰 지름") != std::string::npos);
    CHECK_EQ(std::string("0.15"), std::get<std::string>(context.parameters().get("cartographer", name)));  // 거절하면 앞의 값 그대로
    CHECK(reason(name, 0.15).find("put it in quotes: '0.15'") != std::string::npos);
    CHECK_EQ(std::string(), reason(name, std::string("none")));
    std::string at_start;  // 켤 때 (yaml 의 따옴표 없는 0.15)
    try {
      srf_cartographer::CartographerNode other(context, std::string("other_") + name, {{name, 0.15}});
    } catch (const std::exception& error) {
      at_start = error.what();
    }
    CHECK(at_start.find("put it in quotes: '0.15'") != std::string::npos);
  }
  CHECK(reason("fill_holes_2d", std::string("full")).find("길을 찾는다") != std::string::npos);
  // surface 는 채운 3D 면이 있어야 한다. 쓰는 동안은 3D 채우기를 못 끈다
  CHECK(reason("fill_holes_2d", std::string("surface")).find("fill_holes_3d") != std::string::npos);
  CHECK_EQ(std::string(), reason("fill_holes_3d", std::string("full")));
  CHECK_EQ(std::string(), reason("fill_holes_2d", std::string("surface")));
  CHECK(reason("fill_holes_3d", std::string("none")).find("fill_holes_2d 를 먼저") != std::string::npos);
  CHECK_EQ(std::string(), reason("fill_holes_3d", std::string("0.3")));
  CHECK_EQ(std::string(), reason("fill_holes_2d", std::string("none")));
  CHECK_EQ(std::string(), reason("fill_holes_3d", std::string("none")));
  srf_cartographer::CartographerNode both(context, "both", {{"fill_holes_2d", std::string("surface")}, {"fill_holes_3d", std::string("full")}});  // 켤 때는 차례와 상관없이
  CHECK_EQ(std::string("surface"), std::get<std::string>(context.parameters().get("both", "fill_holes_2d")));
}

SRF_TEST(fill_holes_changes_only_the_published_map) {  // 켰다 껐다: 내는 map 만 바뀌고, 끄면 바이트까지 처음과 같다
  auto time = std::make_shared<srf_engine::SimulatedTimeSource>(100.0);
  srf_engine::Context::Options options;
  options.time_source = time;
  srf_engine::Context context(options);
  srf_cartographer::CartographerNode cartographer(context, "cartographer", {{"points_topic", std::string("")}, {"mode", std::string("mapping")}, {"map_publish_period_sec", 0.1}});
  srf_engine::Node client(context, "cartographer_client");
  srf_tf::TransformBroadcaster broadcaster(client);
  srf_engine::msgs::OccupancyGrid map;
  std::mutex map_mutex;
  auto subscription = context.topics().subscribe<srf_engine::msgs::OccupancyGrid>("map", [&](const srf_engine::msgs::OccupancyGrid& m) {
    std::lock_guard<std::mutex> lock(map_mutex);
    map = m;
  });
  const auto latest = [&] {
    for (int i = 0; i < 5; ++i) time->advance(0.1), std::this_thread::sleep_for(std::chrono::milliseconds(10));
    std::lock_guard<std::mutex> lock(map_mutex);
    return map;
  };
  for (int i = 0; i < 3; ++i) {  // 4 m 방을 4° 마다의 광선으로: 광선 사이가 모름으로 남는다
    const double stamp = 100.0 + 0.2 * i, x = 0.3 * i;
    time->set(stamp);
    srf_engine::msgs::TransformStamped odom;
    odom.header = srf_engine::msgs::Header{stamp, "odom"};
    odom.child_frame_id = "base_footprint";
    odom.transform.translation.x = x;
    odom.transform.rotation.w = 1.0;
    broadcaster.send_transform(odom);
    srf_engine::msgs::LaserScan scan;
    scan.header = srf_engine::msgs::Header{stamp, "base_footprint"};
    scan.angle_increment = std::numbers::pi / 45.0, scan.angle_min = -std::numbers::pi;
    scan.range_min = 0.1, scan.range_max = 10.0;
    for (int k = 0; k < 90; ++k) {
      const double c = std::cos(scan.angle_min + k * scan.angle_increment), s = std::sin(scan.angle_min + k * scan.angle_increment);
      scan.ranges.push_back(static_cast<float>(std::min(c > 0 ? (2.0 - x) / c : c < 0 ? (-2.0 - x) / c : 1e9, s > 0 ? 2.0 / s : s < 0 ? -2.0 / s : 1e9)));
    }
    client.publish("scan", scan);
    std::this_thread::sleep_for(std::chrono::milliseconds(20));
  }
  const auto off = latest();
  const auto cells = cartographer.map_cells();
  context.parameters().set("cartographer", "fill_holes_2d", std::string("0.2"));  // 로봇이 서 있어도 다시 낸다
  const auto on = latest();
  auto wanted = off;
  CHECK(srf_cartographer::fill_holes(wanted, 0.2) > 0U);
  CHECK(on.data == wanted.data);
  CHECK_EQ(cells, cartographer.map_cells());  // 맞추기에 쓰는 격자는 그대로
  context.parameters().set("cartographer", "fill_holes_2d", std::string("none"));
  CHECK(latest().data == off.data);
}

SRF_TEST(fill_holes_3d_adds_no_obstacle_and_is_not_saved) {
  auto time = std::make_shared<srf_engine::SimulatedTimeSource>(100.0);
  srf_engine::Context::Options options;
  options.time_source = time;
  srf_engine::Context context(options);
  srf_cartographer::CartographerNode cartographer(context, "cartographer", {{"scan_topic", std::string("")}, {"points_topic", std::string("points")}, {"mode", std::string("mapping")},
                                                                           {"map_surface_topic", std::string("map_surface")}, {"map_mesh_memory_mb", 0.0}, {"map_publish_period_sec", 0.1}});  // 점만 본다: 면은 안 만든다
  srf_engine::Node client(context, "cartographer_client");
  srf_tf::TransformBroadcaster broadcaster(client);
  srf_engine::msgs::OccupancyGrid map;
  srf_engine::msgs::PointCloud2 surface;
  std::mutex mutex;
  auto map_subscription = context.topics().subscribe<srf_engine::msgs::OccupancyGrid>("map", [&](const srf_engine::msgs::OccupancyGrid& m) {
    std::lock_guard<std::mutex> lock(mutex);
    map = m;
  });
  auto surface_subscription = context.topics().subscribe<srf_engine::msgs::PointCloud2>("map_surface", [&](const srf_engine::msgs::PointCloud2& m) {
    std::lock_guard<std::mutex> lock(mutex);
    surface = m;
  });
  using Points = std::vector<std::array<float, 3>>;
  std::vector<std::array<std::uint8_t, 3>> colors;
  const auto latest = [&] {
    for (int i = 0; i < 30; ++i) time->advance(0.1), std::this_thread::sleep_for(std::chrono::milliseconds(5));
    std::lock_guard<std::mutex> lock(mutex);
    Points points;
    CHECK(srf_engine::read_cloud(surface, points, colors));
    return points;
  };
  // 벽 (x = 2.03, 구멍: 벽 높이 구간 안 · 위) 과 바닥 (구멍 하나)
  srf_cartographer::SurfacePoints scene;
  const auto away = [](double a, double b, double x, double y) { return std::hypot(a - x, b - y) > 0.05; };
  add_patch(scene, {2.03, 0, 0.6}, {0, 1, 0}, {0, 0, 1}, 1.0, 0.6, [&](double a, double b) { return away(a, b, 0.0, -0.3) && away(a, b, 0.5, 0.3); });
  add_patch(scene, {1.2, 0, 0}, {1, 0, 0}, {0, 1, 0}, 0.7, 1.0, [&](double a, double b) { return away(a, b, 0.0, 0.0); });
  srf_engine::msgs::TransformStamped odom;
  odom.header = srf_engine::msgs::Header{100.0, "odom"};
  odom.child_frame_id = "base_footprint";
  odom.transform.rotation.w = 1.0;
  broadcaster.send_transform(odom);
  client.publish("points", srf_engine::make_cloud(scene.points, scene.colors, "base_footprint", 100.0));
  const auto off = latest();
  context.parameters().set("cartographer", "fill_holes_3d", std::string("0.15"));
  const auto on = latest();
  const auto near = [](const Points& points, double x, double y, double z) {
    return std::count_if(points.begin(), points.end(), [&](const auto& p) { return std::hypot(p[0] - x, p[1] - y, p[2] - z) < 0.035; });
  };
  CHECK_EQ(0, near(off, 2.03, 0.0, 0.3) + near(off, 1.2, 0.0, 0.0) + near(off, 2.03, 0.5, 0.9));
  CHECK(near(on, 2.03, 0.0, 0.3) > 3);          // 벽의 구멍
  CHECK(near(on, 1.2, 0.0, 0.0) > 3);           // 바닥의 구멍
  CHECK_EQ(0, near(on, 2.03, 0.5, 0.9));        // points_max_height 위는 안 채운다
  CHECK(on.size() > off.size() && std::equal(off.begin(), off.end(), on.begin()));  // 원래 점은 그대로, 뒤에 더한다
  // costmap (static_layer 65 이상 + voxel_layer: 0.05–0.5 m 의 점) 의 막힌 칸이 켜나 끄나 같다
  const auto lethal = [&](const Points& points) {
    std::vector<bool> out;
    for (const auto v : map.data) out.push_back(v >= 65);
    for (const auto& p : points) {
      const auto i = static_cast<int>(std::floor((p[0] - map.info.origin.position.x) / map.info.resolution)), j = static_cast<int>(std::floor((p[1] - map.info.origin.position.y) / map.info.resolution));
      if (p[2] >= 0.05 && p[2] <= 0.5 && i >= 0 && j >= 0 && i < static_cast<int>(map.info.width) && j < static_cast<int>(map.info.height)) out[static_cast<std::size_t>(j) * map.info.width + static_cast<std::size_t>(i)] = true;
    }
    return out;
  };
  CHECK(lethal(on) == lethal(off));
  // 저장하는 surface.ply 에는 채운 점이 없다
  const auto folder = std::filesystem::temp_directory_path() / "srf_cartographer_fill_test";
  std::filesystem::create_directories(folder);
  CHECK((client.call_service<srf_engine::msgs::String, srf_engine::msgs::Bool>("cartographer/write_state", srf_engine::msgs::String{(folder / "slam_state.bin").string()}).data));
  Points saved;
  CHECK(srf_engine::read_ply((folder / "surface.ply").string(), saved, colors));
  CHECK(saved.size() >= off.size());
  CHECK_EQ(0, near(saved, 2.03, 0.0, 0.3) + near(saved, 1.2, 0.0, 0.0));
  std::filesystem::remove_all(folder);
  context.parameters().set("cartographer", "fill_holes_3d", std::string("none"));
  CHECK(off == latest());  // 기본 (full) 은 내는 점을 안 바꾼다
}

SRF_TEST(map_mesh_occluded_clear_decides_whether_a_moved_surface_stays) {  // 1.5 m 앞의 판이 1.2 m 로 다가왔다: 옛 판은 새 판 뒤라 다시는 안 꿰뚫린다
  const auto file = (std::filesystem::temp_directory_path() / "srf_cartographer_occluded_test.bin").string();
  std::vector<srf_engine::PackedKeyframeCloud> clouds;
  for (int n = 0; n < 6; ++n) {
    srf_engine::KeyframeCloud cloud;
    cloud.stamp = n, cloud.angle_step = 0.01F, cloud.map_from_sensor.rotation.w = 1.0;
    const float z = n < 3 ? 1.5F : 1.2F;
    for (int i = -30; i < 30; ++i)
      for (int j = -30; j < 30; ++j) cloud.points.push_back({(static_cast<float>(i) + 0.5F) * 0.01F * z, (static_cast<float>(j) + 0.5F) * 0.01F * z, z}), cloud.colors.push_back({90, 90, 90});
    clouds.push_back(srf_engine::pack_keyframe_cloud(cloud));
  }
  CHECK(srf_engine::write_keyframe_clouds(file, clouds));
  const auto near = [&file](double occluded_clear, float z) {
    const auto mesh = srf_cartographer::build_map_mesh(file, 0.02, 0.0, occluded_clear, [](double) { return true; });
    return mesh ? std::count_if(mesh->vertices.begin(), mesh->vertices.end(), [z](const auto& p) { return std::abs(p[2] - z) < 0.03F && std::abs(p[0]) < 0.25F && std::abs(p[1]) < 0.25F; }) : -1;
  };
  CHECK(near(0.0, 1.2F) > 100);
  CHECK(near(0.0, 1.5F) > 100);
  CHECK(near(1.5, 1.2F) > 100);
  CHECK_EQ(0, near(1.5, 1.5F));
  std::filesystem::remove(file);
}

namespace {
void write_map(const std::filesystem::path& folder, int width, int height, double x0, double y0, const std::string& pixels) {  // map_saver 의 꼴, 0.05 m 칸
  std::filesystem::create_directories(folder);
  std::ofstream(folder / "map.pgm", std::ios::binary) << "P5\n# CREATOR: srf map_saver 0.050 m/pix\n" << width << " " << height << "\n255\n" << pixels;
  std::ofstream(folder / "map.yaml") << "image: map.pgm\nmode: trinary\nresolution: 0.05\norigin: [" << x0 << ", " << y0 << ", 0]\nnegate: 0\noccupied_thresh: 0.65\nfree_thresh: 0.196\n";
}
std::string read_pixels(const std::filesystem::path& folder, std::size_t count) {
  std::ifstream in(folder / "map.pgm", std::ios::binary);
  const std::string all((std::istreambuf_iterator<char>(in)), std::istreambuf_iterator<char>());
  return all.size() < count ? std::string() : all.substr(all.size() - count);
}
}  // namespace

SRF_TEST(squash_into_map_decides_only_unknown_cells_by_the_height_of_the_faces) {
  const auto folder = std::filesystem::temp_directory_path() / "srf_cartographer_squash_test";
  constexpr char U = static_cast<char>(205), F = static_cast<char>(254), W = 0;
  // 10 × 4 칸, 원점 (1, 2). 아래 (y 작은) 줄이 그림의 마지막 줄. 둘째 줄 (y 2.05–2.10) 에 본 빈 칸 · 본 벽을 하나씩
  std::string pixels(40, U);
  pixels[2 * 10 + 2] = F, pixels[2 * 10 + 3] = W;
  write_map(folder, 10, 4, 1.0, 2.0, pixels);
  srf_cartographer::MapMesh mesh;
  const auto quad = [&mesh](std::array<float, 3> a, std::array<float, 3> b, std::array<float, 3> c, std::array<float, 3> d) {
    const auto n = static_cast<std::uint32_t>(mesh.vertices.size());
    for (const auto& p : {a, b, c, d}) mesh.vertices.push_back(p), mesh.colors.push_back({0, 0, 0});
    mesh.faces.triangles.push_back({n, n + 1, n + 2}), mesh.faces.triangles.push_back({n, n + 2, n + 3});
  };
  quad({1.01F, 2.01F, 0.02F}, {1.39F, 2.01F, 0.02F}, {1.39F, 2.09F, 0.02F}, {1.01F, 2.09F, 0.02F});  // 바닥: x 0–7 칸, y 0–1 칸
  quad({1.21F, 2.01F, 0.7F}, {1.29F, 2.01F, 0.7F}, {1.29F, 2.09F, 0.7F}, {1.21F, 2.09F, 0.7F});      // 그 위 책상: x 4–5 칸
  quad({1.31F, 2.01F, 0.0F}, {1.39F, 2.01F, 0.3F}, {1.39F, 2.09F, 0.3F}, {1.31F, 2.09F, 0.0F});      // 비탈: x 6–7 칸 (0 → 0.3 m)
  quad({1.01F, 2.11F, 2.5F}, {1.49F, 2.11F, 2.5F}, {1.49F, 2.19F, 2.5F}, {1.01F, 2.19F, 2.5F});      // 천장뿐인 곳: 모름 그대로
  quad({1.41F, 2.01F, -0.6F}, {1.49F, 2.01F, -0.6F}, {1.49F, 2.09F, -0.6F}, {1.41F, 2.09F, -0.6F});  // 바닥보다 훨씬 아래: 바닥이 아니다
  const auto cells = srf_cartographer::squash_into_map((folder / "map.yaml").string(), mesh, 0.1, 2.0);
  std::string wanted = pixels;
  for (const int row : {2, 3})
    for (int x = 0; x < 8; ++x)
      if (char& p = wanted[static_cast<std::size_t>(row * 10 + x)]; p == U) p = x < 4 ? F : W;
  CHECK(read_pixels(folder, 40) == wanted);
  CHECK_EQ(std::size_t{6}, cells.floor);
  CHECK_EQ(std::size_t{8}, cells.objects);

  // 구멍을 메운 면 (끝의 filled 개) 은 짐작이다: 벽도 바닥도 못 만들고, 물건 높이를 지나면 본 바닥도 빈 칸으로 못 적게만 한다
  write_map(folder, 10, 4, 1.0, 2.0, std::string(40, U));
  mesh = {};
  quad({1.01F, 2.01F, 0.02F}, {1.19F, 2.01F, 0.02F}, {1.19F, 2.04F, 0.02F}, {1.01F, 2.04F, 0.02F});  // 본 바닥: x 0–3 칸
  quad({1.16F, 2.01F, 0.5F}, {1.19F, 2.01F, 0.5F}, {1.19F, 2.04F, 0.5F}, {1.16F, 2.04F, 0.5F});      // 본 물건: x 3 칸
  const std::size_t measured = mesh.faces.triangles.size();
  quad({1.11F, 2.01F, 0.6F}, {1.29F, 2.01F, 0.6F}, {1.29F, 2.04F, 0.6F}, {1.11F, 2.04F, 0.6F});      // 메운 벽: 본 바닥 위 (x 2), 본 물건 위 (x 3), 못 본 곳 (x 4–5)
  quad({1.31F, 2.01F, 0.02F}, {1.49F, 2.01F, 0.02F}, {1.49F, 2.04F, 0.02F}, {1.31F, 2.04F, 0.02F});  // 메운 바닥뿐: x 6–9 칸
  mesh.faces.filled = mesh.faces.triangles.size() - measured;
  const auto careful = srf_cartographer::squash_into_map((folder / "map.yaml").string(), mesh, 0.1, 2.0);
  std::string expected(40, U);
  expected[30] = expected[31] = F, expected[33] = W;
  CHECK(read_pixels(folder, 40) == expected);
  CHECK_EQ(std::size_t{2}, careful.floor);
  CHECK_EQ(std::size_t{1}, careful.objects);

  std::ofstream(folder / "map.pgm") << "P5\n10 4\n255\nshort";
  CHECK_THROWS_AS(srf_cartographer::squash_into_map((folder / "map.yaml").string(), mesh, 0.1, 2.0), std::runtime_error);
  std::filesystem::remove_all(folder);
}

SRF_TEST(saved_map_gets_faces_from_the_keyframe_clouds) {  // 손에 든 카메라 (높이 1.2 m · 15° 숙임) 로 벽을 보며 옆으로 걷는다 → 저장한 장마다의 점을 그 자세로 놓으면 벽 위
  namespace math = srf_engine::math;
  using srf_engine::msgs::Vector3;
  const auto walk = [](const std::map<std::string, srf_engine::ParamValue>& surface, bool faces, const std::string& fill, const std::filesystem::path& folder, std::vector<srf_engine::KeyframeCloud>& back) {
    auto time = std::make_shared<srf_engine::SimulatedTimeSource>(100.0);
    srf_engine::Context::Options options;
    options.time_source = time;
    srf_engine::Context context(options);
    std::map<std::string, srf_engine::ParamValue> parameters{{"scan_topic", std::string("")}, {"points_topic", std::string("points")}, {"mode", std::string("mapping")},
                                                             {"points_max_height", 2.0}, {"points_max_range", 5.0}};
    if (!fill.empty()) parameters["fill_holes_3d"] = fill, parameters["fill_holes_2d"] = std::string(fill == "none" ? "none" : "surface");  // "" = 기본값
    parameters.insert(surface.begin(), surface.end());
    srf_cartographer::CartographerNode cartographer(context, "cartographer", parameters);
    srf_engine::Node client(context, "cartographer_client");
    srf_tf::TransformBroadcaster broadcaster(client);
    srf_engine::msgs::Transform mount;
    mount.translation = {0.05, 0.0, 1.2};
    mount.rotation = math::multiply(math::from_rpy(0.0, 0.26, 0.0), math::from_rpy(-math::kPi / 2, 0.0, -math::kPi / 2));
    for (int i = 0; i < 20; ++i) {
      const double stamp = 100.0 + 0.2 * i, y = 0.06 * i;
      time->set(stamp);
      srf_engine::msgs::TransformStamped tf;
      tf.header = srf_engine::msgs::Header{stamp, "odom"};
      tf.child_frame_id = "base_footprint";
      tf.transform.translation.y = y;
      tf.transform.rotation.w = 1.0;
      broadcaster.send_transform(tf);
      auto camera = tf;
      camera.header.frame_id = "base_footprint", camera.child_frame_id = "camera", camera.transform = mount;
      broadcaster.send_transform(camera);
      const auto camera_from_odom = math::inverse(math::compose(tf.transform, mount));
      std::vector<std::array<float, 3>> points;
      std::vector<std::array<std::uint8_t, 3>> colors;
      const auto see = [&](double px, double py, double pz) {
        const auto q = math::apply(camera_from_odom, Vector3{px, py, pz});
        points.push_back({static_cast<float>(q.x), static_cast<float>(q.y), static_cast<float>(q.z)});
        colors.push_back({static_cast<std::uint8_t>(40 + 80 * pz), 9, 9});
      };
      for (double a = -1.0; a <= 1.0; a += 0.02)
        for (double z = 0.2; z <= 1.8; z += 0.02)
          if (std::hypot(a, z - 1.0) > 0.1) see(2.03, 0.5 + a, z);  // 벽, 가운데에 지름 0.2 m 의 구멍
      for (double z = 0.2; z <= 1.8; z += 0.02) see(1.5, 1.1, z), see(1.5, -0.1, z);  // 기둥 둘 (옆으로 밀림을 잡는다)
      points.push_back({0.0F, 0.0F, 9.0F}), colors.push_back({1, 1, 1});  // points_max_range 밖
      client.publish("points", srf_engine::make_cloud(points, colors, "camera", stamp));
      std::this_thread::sleep_for(std::chrono::milliseconds(20));
    }
    std::filesystem::create_directories(folder);
    const auto file = folder / srf_engine::KEYFRAME_CLOUDS_FILE_NAME;
    std::ofstream(file) << "앞 지도의 것";
    write_map(folder, 60, 60, 0.0, -1.0, std::string(3600, static_cast<char>(205)));  // map_saver 가 먼저 적은 지도 (다 모름)
    CHECK(srf_engine::write_ply((folder / "surface.ply").string(), srf_engine::make_cloud({{9, 9, 9}, {8, 9, 9}, {9, 8, 9}}, {{1, 1, 1}, {1, 1, 1}, {1, 1, 1}}, "map", 0.0), {{{0, 1, 2}}, 0}));  // 앞 지도의 면
    CHECK((client.call_service<srf_engine::msgs::String, srf_engine::msgs::Bool>("cartographer/write_state", srf_engine::msgs::String{(folder / "slam_state.bin").string()}).data));
    for (int i = 0; i < 600 && faces; ++i) {  // 면은 뒤에서 만든다
      srf_engine::PlyMesh mesh;
      std::vector<std::array<float, 3>> p;
      std::vector<std::array<std::uint8_t, 3>> c;
      if (srf_engine::read_ply((folder / "surface.ply").string(), p, c, &mesh) && !mesh.triangles.empty()) break;
      std::this_thread::sleep_for(std::chrono::milliseconds(50));
    }
    back.clear();
    if (std::filesystem::exists(file)) srf_engine::read_keyframe_clouds(file.string(), [&](srf_engine::KeyframeCloud&& c, std::size_t) {
        back.push_back(std::move(c));
        return true;
      });
  };
  const auto folder = std::filesystem::temp_directory_path() / "srf_cartographer_clouds_test";
  std::vector<srf_engine::KeyframeCloud> all, few;
  walk({{"map_mesh_memory_mb", 50.0}}, true, "none", folder, all);
  CHECK(all.size() >= 15U && all.size() <= 20U);
  double worst = 0.0, highest = 0.0, bytes = static_cast<double>(std::filesystem::file_size(folder / srf_engine::KEYFRAME_CLOUDS_FILE_NAME));
  for (const auto& shot : all) {
    CHECK(shot.angle_step > 0.0F && shot.points.size() > 1000U);
    CHECK_NEAR(1.2, shot.map_from_sensor.translation.z, 1e-6);
    for (const auto& p : shot.points) {
      const auto q = math::apply(shot.map_from_sensor, Vector3{p[0], p[1], p[2]});
      worst = std::max(worst, std::min(std::abs(q.x - 2.03), std::abs(q.x - 1.5))), highest = std::max(highest, q.z);
    }
  }
  CHECK(worst < 0.03);  // 매칭이 자세를 조금 옮긴 만큼
  CHECK_NEAR(1.8, highest, 0.03);
  // surface.ply 의 면: 벽 (2 × 1.6 m) 위에 있고 넓이가 맞다. 점만 읽는 쪽 (costmap 에 가는 것) 은 면의 꼭짓점을 안 받는다
  struct Faces {
    double seen = 0.0, filled = 0.0, off = 0.0;  // 본 넓이 · 채운 넓이 (m²) · 벽에서 가장 먼 꼭짓점 (m)
    std::size_t points = 0;
  };
  const auto faces = [&folder] {
    Faces out;
    std::vector<std::array<float, 3>> v;
    std::vector<std::array<std::uint8_t, 3>> colors;
    srf_engine::PlyMesh mesh;
    CHECK(srf_engine::read_ply((folder / "surface.ply").string(), v, colors));
    out.points = v.size();
    CHECK(srf_engine::read_ply((folder / "surface.ply").string(), v, colors, &mesh));
    for (std::size_t i = 0; i < mesh.triangles.size(); ++i) {
      const auto &a = v[mesh.triangles[i][0]], &b = v[mesh.triangles[i][1]], &c = v[mesh.triangles[i][2]];
      if (a[0] < 1.8F) continue;  // 기둥
      (i < mesh.triangles.size() - mesh.filled ? out.seen : out.filled) += 0.5 * std::abs((b[1] - a[1]) * (c[2] - a[2]) - (b[2] - a[2]) * (c[1] - a[1]));
      out.off = std::max<double>(out.off, std::abs(a[0] - 2.03F));
    }
    return out;
  };
  const auto open = faces();
  CHECK_EQ(std::size_t{0}, open.points);  // map_surface_topic 을 안 켰다
  CHECK(open.seen > 2.4 && open.seen < 3.6);
  CHECK(open.off < 0.04);
  CHECK_EQ(0.0, open.filled);
  const auto column = [&folder](double x, double y) { return static_cast<unsigned char>(read_pixels(folder, 3600)[static_cast<std::size_t>((59 - static_cast<int>((y + 1.0) / 0.05)) * 60 + static_cast<int>(x / 0.05))]); };
  CHECK_EQ(205, static_cast<int>(column(2.03, 0.8)));  // fill_holes_2d 가 none: 모름 그대로
  walk({{"map_mesh_memory_mb", 50.0}}, true, "", folder, few);  // 기본: 면은 빈틈없이 채워 저장하고 (채운 것은 표시), 2D 지도는 그대로
  CHECK((srf_engine::read_ply_faces((folder / "surface.ply").string()).fill == "full"));
  CHECK(faces().filled > 0.1);
  CHECK(read_pixels(folder, 3600) == std::string(3600, static_cast<char>(205)));
  walk({{"map_mesh_memory_mb", 50.0}}, true, "0.3", folder, few);
  const auto patched = faces();
  CHECK((srf_engine::read_ply_faces((folder / "surface.ply").string()).fill == "0.3"));  // 무엇으로 채웠는지 지도에 남는다
  CHECK(patched.filled > 0.015 && patched.filled < 0.06);  // 지름 0.2 m 의 원 = 0.031 m²
  CHECK_NEAR(open.seen, patched.seen, 0.05);
  CHECK_EQ(std::size_t{0}, patched.points);
  CHECK_EQ(0, static_cast<int>(column(2.03, 0.8)));    // surface: 벽의 면이 있는 칸은 벽
  CHECK_EQ(205, static_cast<int>(column(1.0, 0.5)));   // 면이 없는 칸은 모름
  {  // 면을 만들다 앱이 꺼진 지도 (재료는 있고 면이 없다): 불러올 때 다시 만든다. 도중에 끄면 바로 꺼지고 반쯤 적힌 것이 안 남는다
    std::filesystem::remove(folder / "surface.ply");
    srf_engine::Context context;
    srf_cartographer::CartographerNode cartographer(context, "cartographer", {{"mode", std::string("idle")}, {"map_mesh_memory_mb", 50.0}});
    srf_engine::Node client(context, "cartographer_client");
    const auto load = [&] { return client.call_service<srf_engine::msgs::String, srf_engine::msgs::Bool>("cartographer/load_state", srf_engine::msgs::String{(folder / "slam_state.bin").string()}).data; };
    CHECK(load());
    for (int i = 0; i < 600 && !srf_engine::ply_has_faces((folder / "surface.ply").string()); ++i) std::this_thread::sleep_for(std::chrono::milliseconds(50));
    CHECK(faces().seen > 2.4);
    std::filesystem::remove(folder / "surface.ply");
    const auto start = std::chrono::steady_clock::now();
    { srf_cartographer::MapMeshJob job({folder, 0.004, 0.0, std::nullopt, "map"}); }  // 켜자마자 끈다
    CHECK(std::chrono::steady_clock::now() - start < std::chrono::seconds(4));
    CHECK(!std::filesystem::exists(folder / "surface.ply") && !std::filesystem::exists(folder / "surface.ply.tmp"));
  }
  walk({{"map_mesh_memory_mb", 0.4 * bytes * 1e-6}}, true, "none", folder, few);  // 상한: 덜 움직인 장부터 솎아 처음과 끝이 다 남는다
  CHECK(few.size() >= 3U && few.size() < all.size() * 2 / 3);
  if (!few.empty()) CHECK(few.back().map_from_sensor.translation.y - few.front().map_from_sensor.translation.y > 0.8);
  walk({{"map_surface_topic", std::string("map_surface")}}, true, "none", folder, few);  // 3D 지도를 켜면 저절로: 점과 면이 함께
  CHECK(few.size() >= 15U);
  CHECK(faces().seen > 2.4 && faces().points > 1000U);
  // 3D 가 꺼져 있거나 0 이면: 갖고 있은 구름이 없어 (있으면 적는다) 재료를 안 쓰고 면도 없다. 덮어쓴 앞 지도의 재료도 남기지 않는다
  walk({}, false, "none", folder, few);
  CHECK(few.empty() && !std::filesystem::exists(folder / srf_engine::KEYFRAME_CLOUDS_FILE_NAME));
  walk({{"map_surface_topic", std::string("map_surface")}, {"map_mesh_memory_mb", 0.0}}, false, "none", folder, few);
  CHECK(!std::filesystem::exists(folder / srf_engine::KEYFRAME_CLOUDS_FILE_NAME) && !srf_engine::ply_has_faces((folder / "surface.ply").string()));
  std::filesystem::remove_all(folder);
}

namespace merge_test {
// ㄱ 자로 꺾인 방과 가구: 돌려서 같아지는 모양이 아니다
std::vector<place_test::Segment> bent_room() {
  std::vector<place_test::Segment> world{{0, 0, 14, 0}, {14, 0, 14, 10}, {14, 10, 9, 10}, {9, 10, 9, 4}, {9, 4, 0, 4}, {0, 4, 0, 0}};
  for (const auto& [x, y, w, h] : std::vector<std::array<double, 4>>{{3.0, 0.4, 1.2, 0.6}, {6.5, 3.7, 0.8, 0.5}, {13.6, 2.0, 0.6, 1.2}, {9.4, 7.0, 0.6, 1.4}, {13.5, 8.0, 0.8, 0.6}}) place_test::add_box(world, x, y, w, h);
  return world;
}
// 길을 따라 걸으며 만든 2D 지도: 좌표는 걷기 시작한 자세 (start) 가 원점이다
srf_engine::msgs::OccupancyGrid walked_map(const std::vector<place_test::Segment>& world, const std::vector<std::array<double, 2>>& path, double drift, Pose2* start) {
  const auto run = place_test::walk(world, path, drift);
  *start = run.truth[0];
  ProbabilityGrid grid(0.05);
  const auto back = srf_cartographer::inverse(run.truth[0]);
  for (std::size_t i = 0; i < run.frames.size(); ++i) {
    const auto at = srf_cartographer::compose(back, run.poses[i]);
    ScanPoints hits;
    for (const auto& [x, y] : run.frames[i]->cloud) {
      const auto p = srf_cartographer::compose(at, Pose2{x, y, 0.0});
      hits.emplace_back(p[0], p[1]);
    }
    grid.insert({at[0], at[1]}, hits);
  }
  srf_engine::msgs::Header header;
  header.frame_id = "map";
  auto map = grid.to_message(header);
  for (auto& value : map.data) value = value < 0 ? -1 : value >= 65 ? 100 : value < 20 ? 0 : -1;  // 저장한 지도처럼 셋으로
  return map;
}
std::string bytes(const std::filesystem::path& path) {
  std::ifstream in(path, std::ios::binary);
  return {std::istreambuf_iterator<char>(in), {}};
}
}  // namespace merge_test

// 따로 걸은 두 지도 (시작 자리 · 방향이 다르다) 를 겹치는 벽으로 맞춘다. 모양으로 가를 수 없는 것 (네모난 방 — 180° 돌려도 같다) · 다른 곳은 맞추지 않는다
SRF_TEST(maps_are_aligned_only_when_the_walls_decide) {
  const double drift = 0.005 * std::numbers::pi / 180.0;
  Pose2 at_a, at_b, at_c;
  const auto a = merge_test::walked_map(merge_test::bent_room(), {{1.0, 1.5}, {11.5, 1.5}, {11.5, 5.0}}, drift, &at_a);
  const auto b = merge_test::walked_map(merge_test::bent_room(), {{12.0, 8.5}, {12.0, 2.5}, {5.0, 2.5}}, -drift, &at_b);
  const auto found = srf_cartographer::align_maps(a, b);
  const auto truth = srf_cartographer::compose(srf_cartographer::inverse(at_a), at_b);
  const Pose2 start_a = at_a, start_b = at_b;
  std::printf("  겹침 %.1f m² · 맞는 벽 %.1f m · 일치 %.2f · 벽 어긋남 %.1f cm · 둘째 %.2f · 오차 %.3f m %.2f° %s\n", found.overlap_m2, found.matched_m, found.agreement, 100.0 * found.wall_offset_m, found.runner_up,
              std::hypot(found.target_from_source[0] - truth[0], found.target_from_source[1] - truth[1]), place_test::yaw_gap(found.target_from_source[2], truth[2]) * 180.0 / std::numbers::pi, found.reason.c_str());
  CHECK(found.ok);
  CHECK(std::hypot(found.target_from_source[0] - truth[0], found.target_from_source[1] - truth[1]) < 0.15);
  CHECK(place_test::yaw_gap(found.target_from_source[2], truth[2]) < 1.5 * std::numbers::pi / 180.0);

  std::vector<place_test::Segment> plain;
  place_test::add_box(plain, 4.0, 3.0, 8.0, 6.0);
  const auto room = merge_test::walked_map(plain, {{2.0, 1.5}, {6.0, 1.5}, {6.0, 4.5}, {2.0, 4.5}, {2.0, 1.5}}, 0.0, &at_a);
  const auto again = merge_test::walked_map(plain, {{6.0, 4.0}, {2.0, 4.0}, {2.0, 2.0}, {6.0, 2.0}, {6.0, 4.0}}, 0.0, &at_b);
  const auto unsure = srf_cartographer::align_maps(room, again);
  std::printf("  네모난 방: 둘째 %.2f — %s\n", unsure.runner_up, unsure.reason.c_str());
  CHECK(!unsure.ok);

  const auto corridor = merge_test::walked_map(place_test::corridor(), {{0.5, 0.0}, {20.0, 0.0}}, 0.0, &at_c);
  const auto other = srf_cartographer::align_maps(a, corridor);
  std::printf("  다른 곳: 겹침 %.1f m² · 일치 %.2f · 둘째 %.2f — %s\n", other.overlap_m2, other.agreement, other.runner_up, other.reason.c_str());
  CHECK(!other.ok);
  CHECK_EQ(std::string("the maps overlap too little: at least 10 m² must be shared"), other.reason);

  // 벽이 똑같이 맞아도 겹친 곳이 좁으면 안 받는다: 다른 곳끼리도 귀퉁이 하나는 맞는다
  const auto between = [](auto map, double low, double high) {
    for (std::size_t i = 0; i < map.data.size(); ++i)
      if (const double x = map.info.origin.position.x + (static_cast<double>(i % map.info.width) + 0.5) * map.info.resolution; x < low || x > high) map.data[i] = -1;
    return map;
  };
  const auto strip = srf_cartographer::align_maps(a, between(a, 12.1, 13.0));  // 0.9 m × 10 m: 어디에 놓아도 10 m² 가 안 된다
  std::printf("  좁은 조각: 겹침 %.1f m² (%.2f · %.2f) — %s\n", strip.overlap_m2, strip.target_share, strip.source_share, strip.reason.c_str());
  CHECK(!strip.ok);
  CHECK_EQ(std::string("the maps overlap too little: at least 10 m² must be shared"), strip.reason);

  // 통째로 막힌 덩어리 (바닥이 벽으로 찍힌 지도) 는 어디에 놓아도 속이 맞는다: 겉면만 세어 덩어리가 자리를 정하지 못한다
  const auto blocked = [](auto map, const Pose2& start) {
    for (std::size_t i = 0; i < map.data.size(); ++i) {
      const auto at = srf_cartographer::compose(start, Pose2{map.info.origin.position.x + (static_cast<double>(i % map.info.width) + 0.5) * map.info.resolution,
                                                             map.info.origin.position.y + (static_cast<double>(i / map.info.width) + 0.5) * map.info.resolution, 0.0});
      if (at[0] > 1.0 && at[0] < 8.0 && at[1] > 4.5 && at[1] < 9.5) map.data[i] = 100;
    }
    return map;
  };
  const auto blob = srf_cartographer::align_maps(blocked(a, start_a), blocked(b, start_b));
  std::printf("  막힌 덩어리: 둘째 %.2f — %s\n", blob.runner_up, blob.reason.c_str());
  CHECK(blob.ok);
}

// 액션으로: 새 폴더 하나가 생기고 원본은 그대로다. 못 만들면 (이름이 있다 · 지도가 없다 · 못 맞춘다) 아무것도 안 남는다
SRF_TEST(map_merge_node_makes_one_new_map_and_never_touches_the_originals) {
  namespace fs = std::filesystem;
  const auto maps = fs::temp_directory_path() / "srf_cartographer_merge_test";
  fs::remove_all(maps);
  Pose2 at_a, at_b, at_c;
  const auto a = merge_test::walked_map(merge_test::bent_room(), {{1.0, 1.5}, {11.5, 1.5}, {11.5, 5.0}}, 0.0, &at_a);
  const auto b = merge_test::walked_map(merge_test::bent_room(), {{12.0, 8.5}, {12.0, 2.5}, {5.0, 2.5}}, 0.0, &at_b);
  const auto elsewhere = merge_test::walked_map(place_test::corridor(), {{0.5, 0.0}, {20.0, 0.0}}, 0.0, &at_c);
  for (const auto& [name, grid] : std::vector<std::pair<std::string, const srf_engine::msgs::OccupancyGrid*>>{{"a", &a}, {"b", &b}, {"elsewhere", &elsewhere}}) {
    fs::create_directories(maps / name);
    (void)srf_map::save_map(*grid, (maps / name / "map").string());
  }
  // 두 지도에 같은 이름의 마커 하나씩, 저마다의 출발 자리, 3D 점 하나 · 면 둘 (하나는 채운 것) · keyframe 한 장
  for (const std::string name : {"a", "b"}) {
    srf_engine::msgs::MapMarkers markers;
    srf_engine::msgs::MapMarker dock, start;
    dock.name = "dock", dock.pose.position.x = 1.0, dock.pose.orientation.w = 1.0;
    start.name = "start", start.pose.orientation.w = 1.0, start.properties = {{"role", "start"}};
    markers.markers = {dock, start};
    srf_engine::msgs::MapZone zone;
    zone.name = "zone " + name, zone.polygon = {{0.0, 0.0, 0.0}, {1.0, 0.0, 0.0}, {0.0, 1.0, 0.0}}, zone.pose.orientation.w = 1.0;
    markers.zones = {zone};
    srf_map::save_markers(markers, (maps / name / "markers.yaml").string());
    srf_engine::PlyMesh mesh;
    mesh.triangles = {{1, 2, 3}, {1, 3, 4}}, mesh.filled = 1, mesh.fill = "full";
    CHECK(srf_engine::write_ply((maps / name / "surface.ply").string(), srf_engine::make_cloud({{1, 0, 0.5F}, {0, 0, 0}, {1, 0, 0}, {0, 1, 0}, {1, 1, 0}}, std::vector<std::array<std::uint8_t, 3>>(5, {9, 9, 9}), "map", 0.0), mesh, 4));
    srf_engine::KeyframeCloud cloud;
    cloud.stamp = 1.0, cloud.map_from_sensor.translation = {1.0, 0.0, 0.5}, cloud.map_from_sensor.rotation = {0.0, 0.0, 0.0, 1.0}, cloud.points = {{0.0F, 0.0F, 1.0F}}, cloud.colors = {{1, 2, 3}};
    CHECK(srf_engine::write_keyframe_clouds((maps / name / srf_engine::KEYFRAME_CLOUDS_FILE_NAME).string(), {srf_engine::pack_keyframe_cloud(cloud)}));
  }
  std::ofstream(maps / "b" / "slam_state.bin") << "x";
  std::map<fs::path, std::string> before;
  for (const auto& entry : fs::recursive_directory_iterator(maps))
    if (entry.is_regular_file()) before[entry.path()] = merge_test::bytes(entry.path());

  using String = srf_engine::msgs::String;
  srf_engine::Context context;
  srf_cartographer::MapMergeNode node(context, "map_merge", {{"maps_directory", maps.string()}});
  srf_engine::ActionClient<String, String, String> client(context, "map_merge");
  std::atomic<int> feedbacks{0};
  const auto merge = [&](const std::string& goal) {
    const auto answer = client.send_goal(String{goal}, [&](const String&) { ++feedbacks; })->result(120.0);
    return srf_engine::Json::parse(std::any_cast<String>(answer.result).data).value_or(srf_engine::Json::object());
  };
  for (const std::string goal : {R"({"maps":["a","b"],"name":"a"})", R"({"maps":["a","none"],"name":"new"})", R"({"maps":["a"],"name":"new"})", R"({"maps":["a","a"],"name":"new"})",
                                 R"({"maps":["a","b"],"name":"../new"})", R"({"maps":["a","../b"],"name":"new"})", R"({"maps":["a","elsewhere"],"name":"new"})", "not json"}) {
    const auto answer = merge(goal);
    CHECK(!answer["ok"].as_bool(true) && !answer["reason"].as_string().empty());
  }
  CHECK(!fs::exists(maps / "new") && !fs::exists(maps / ".merging"));
  {  // 도중에 취소
    const auto stopped = srf_cartographer::merge_maps(maps, {"a", "b"}, "new", [](double progress, const std::string&) { return progress < 0.95; });
    CHECK(!stopped.ok && stopped.reason == "cancelled");
    CHECK(!fs::exists(maps / "new") && !fs::exists(maps / ".merging"));
  }
  const auto answer = merge(R"({"maps":["a","b"],"name":"new"})");
  CHECK(answer["ok"].as_bool(false));
  CHECK(feedbacks > 5);
  CHECK(!fs::exists(maps / ".merging"));
  CHECK_EQ(std::size_t{1}, answer["left_out"].as_array().size());
  const auto& placed = answer["maps"].as_array().at(1);
  const Pose2 pose{placed["x"].as_double(), placed["y"].as_double(), placed["yaw"].as_double()};
  const auto merged = srf_map::load_map((maps / "new" / "map.yaml").string());
  CHECK(merged.info.width * merged.info.height > a.info.width * a.info.height);
  const auto where = srf_cartographer::compose(pose, Pose2{1.0, 0.0, 0.0});  // b 의 (1, 0)
  const auto markers = srf_map::load_markers((maps / "new" / "markers.yaml").string());
  CHECK_EQ(std::size_t{3}, markers.markers.size());  // dock · start · dock (b)
  CHECK_EQ(std::size_t{2}, markers.zones.size());
  const auto* dock = srf_map::find_marker(markers, "dock (b)");
  CHECK(dock != nullptr);
  if (dock) CHECK(std::hypot(dock->pose.position.x - where[0], dock->pose.position.y - where[1]) < 0.01);
  std::vector<std::array<float, 3>> points;
  std::vector<std::array<std::uint8_t, 3>> colors;
  srf_engine::PlyMesh mesh;
  CHECK(srf_engine::read_ply((maps / "new" / "surface.ply").string(), points, colors));
  CHECK_EQ(std::size_t{2}, points.size());
  if (points.size() == 2) CHECK(std::hypot(points[1][0] - where[0], points[1][1] - where[1]) < 0.001);
  CHECK(srf_engine::read_ply((maps / "new" / "surface.ply").string(), points, colors, &mesh));
  CHECK_EQ(std::size_t{4}, mesh.triangles.size());
  CHECK_EQ(std::size_t{2}, mesh.filled);
  int frames = 0;
  (void)srf_engine::read_keyframe_clouds((maps / "new" / srf_engine::KEYFRAME_CLOUDS_FILE_NAME).string(), [&](srf_engine::KeyframeCloud&& cloud, std::size_t) {
    if (++frames == 2) CHECK(std::hypot(cloud.map_from_sensor.translation.x - where[0], cloud.map_from_sensor.translation.y - where[1]) < 0.001);
    return true;
  });
  CHECK_EQ(2, frames);
  for (const auto& [path, text] : before) CHECK(merge_test::bytes(path) == text);
  fs::remove_all(maps);
}
