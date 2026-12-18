#include <thread>
#include "srf_tf/tf_topics.hpp"
#include <cmath>
#include <cstdint>
#include <fstream>
#include <string>
#include <numbers>
#include <stdexcept>
#include <utility>
#include <vector>

#include "srf_cartographer/nodes/cartographer_node.hpp"
#include "srf_cartographer/pose_graph.hpp"
#include "srf_cartographer/probability_grid.hpp"
#include "srf_cartographer/scan_matcher.hpp"
#include "srf_cartographer/visual_odometry.hpp"
#include "srf_engine/cloud_io.hpp"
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
    CHECK(response.results[1].reason.find("읽기 전용") != std::string::npos);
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
