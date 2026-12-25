#pragma once

#include <cstdint>
#include <optional>
#include <array>
#include <functional>
#include <string>
#include <utility>
#include <vector>

#include "srf_cartographer/probability_grid.hpp"

namespace srf_cartographer {

using Pose2 = std::array<double, 3>;  // (x, y, yaw)
using ScanPoints = std::vector<std::pair<double, double>>;

double wrap_angle(double angle);

// 클라우드 (x · y · z, 자기 좌표) 를 parent 좌표로 옮겨 높이 min_z ~ max_z 의 점만 바닥에 내린다 (cell 칸마다 점 하나) —
// 카메라가 본 것을 라이다 스캔처럼 쓴다. 바닥 (min_z 아래) 과 로봇이 밑으로 지나가는 것 (max_z 위) 은 뺀다.
// 클라우드에서 뺄 영역 (자기 몸 · 사용자가 정한 곳): TF 프레임 frame 에 붙은 상자 — 그 프레임이 움직이면 (팔 · 그리퍼) 같이 따라간다.
//   글로 적는 꼴 (파라미터): "프레임:가운데x,y,z,크기x,y,z;프레임:…" 예) "end_effector_link:0,0,0,0.16,0.16,0.08;base_link:0,0,0.1,0.4,0.35,0.3"
struct ExcludeBox {
  std::string frame;
  std::array<double, 3> center{}, size{};
};
std::optional<std::vector<ExcludeBox>> parse_exclude_boxes(const std::string& text);  // 꼴이 틀리면 nullopt. "" 는 빈 목록
// 그 순간 클라우드 좌표에서 본 상자 (노드가 TF 로 채운다)
struct CloudBox {
  srf_engine::msgs::Transform box_from_cloud;
  std::array<double, 3> center{}, half{};
  [[nodiscard]] bool holds(double x, double y, double z) const;  // 클라우드 좌표의 점이 상자 안인가
};

using PointFilter = std::function<bool(double x, double y, double z)>;

// project 가 거른 (자기 몸 · 최소 거리) 뒤의 3D 점 (parent 좌표, 높이로는 안 거른다) — 3D 지도 (map_surface) 를 쌓을 때. colors 는 구름에 색이 있을 때만
struct SurfacePoints {
  std::vector<std::array<float, 3>> points;
  std::vector<std::array<std::uint8_t, 3>> colors;
};

// project 가 점마다 그 점을 본 센서를 적는다: 구름에 vp_* (카메라 여럿을 합친 구름 — point_cloud_merge) 가 있으면 점마다 그 센서, 없으면 클라우드 원점 하나.
//   거리 (min_range · max_range) 와 바닥 여유 (floor_slope) 도 그 센서에서 잰다
struct ProjectedViewpoints {
  std::vector<std::array<double, 3>> at;           // 센서 자리 (parent 좌표) — 구름에 나온 차례
  std::vector<std::uint8_t> of_point, of_floor;    // 내놓은 점 · floor_seen 점마다 at 번호
};

ScanPoints project(const srf_engine::msgs::PointCloud2& cloud, const srf_engine::msgs::Transform& parent_from_cloud,
                   double min_z, double max_z, double cell, double floor_slope = 0.0,  // floor_slope: 센서에서 1 m 멀어질 때마다 아래 높이를 이만큼 올린다
                   ScanPoints* floor_seen = nullptr,  // 주면: 그 높이 아래로 보인 점 (바닥) 을 칸마다 하나씩 담는다
                   double min_range = 0.0,
                   const PointFilter& exclude = {},
                   SurfacePoints* surface = nullptr,
                   double max_range = 0.0,  // 센서에서 이보다 먼 점은 버린다 (0 = 상한 없음) — 깊이 카메라의 먼 잡음이 벽 너머까지 빈칸 광선을 긋는다
                   ProjectedViewpoints* viewpoints = nullptr);  // 주면: 점마다 그 점을 본 센서 (위)

// 센서마다 · angle_increment (rad) 방향 칸마다 가장 가까운 점이면 1, 아니면 0 (ROS 의 pointcloud_to_laserscan 처럼) — 책상 윗면 · 먼 잡음이 넓은 벽이 되지 않고 앞쪽 윤곽만 선으로 남는다.
//   origins · of_point: project 의 ProjectedViewpoints (at · of_point)
std::vector<std::uint8_t> nearest_per_direction(const ScanPoints& points, const std::vector<std::uint8_t>& of_point, const std::vector<std::array<double, 3>>& origins, double angle_increment);
//   project 의 exclude: 참을 주는 점 (클라우드 좌표) 은 버린다 — 자기 몸 · 정해 둔 영역
//   min_range: 센서에서 이보다 가까운 점은 버린다 (자기 몸 — 팔 · 그리퍼, 깊이 카메라의 최소 거리 안쪽 노이즈)

// 점들이 이루는 벽의 방향 (직각인 벽들은 같은 방향으로 친다 — 90° 마다 같다): 점마다 둘레 radius 안 이웃의 선 방향을 구해 4 배각으로 평균한다.
//   {방향 (rad, [0, π/2)), 뾰족함 (0 ~ 1: 선들이 한 방향 · 그 직각으로만 서 있을수록 1)}. 선을 이루는 점이 모자라면 nullopt
//   쓰임: 지도의 벽 방향과 지금 보이는 벽 방향의 차이 = 로봇 방향 — 시야가 좁아도 (벽 한 조각) 쌓이는 오차 없이 나온다
std::optional<std::pair<double, double>> wall_direction(const ScanPoints& points, double radius = 0.25);

// a 좌표계 안의 b를 a의 부모 좌표계로.
Pose2 compose(const Pose2& a, const Pose2& b);

Pose2 inverse(const Pose2& a);

// 센서가 pose에 있을 때 스캔 점(센서 좌표)들이 놓이는 칸의 평균 벽 확률.
double score(const ProbabilityGrid& grid, const ScanPoints& points, const Pose2& pose);

// cartographer의 실시간 상관 스캔 매칭 흉내: 예상 위치 둘레를 격자로 뒤져 스캔 점들이 벽에 가장 잘
// 얹히는 위치를 찾는다. 거친 간격으로 본 뒤 앞 단계 격자의 절반만 점점 촘촘히 본다.
// delta cost (cartographer translation/rotation_delta_cost_weight): 예상 위치에서 멀어질수록 점수에
//   exp(-(wt·이동² + wr·회전²)) 를 곱한다 → 지도에 없는 사람·물체 몇 점 때문에 옆으로 끌려가지 않는다. 0 이면 없음.
std::pair<Pose2, double> match(const ProbabilityGrid& grid, const ScanPoints& points, const Pose2& guess,
                               double linear_window = 0.1, double angular_window = 0.1,
                               double translation_weight = 0.0, double rotation_weight = 0.0);

// 높이 층마다 격자 하나 · 점 하나 (layers[i] 의 점은 grids[i] 에 맞춘다): 점수 = 모든 점의 벽 확률 평균. 층이 하나면 위 match 와 같다
std::pair<Pose2, double> match_layers(const std::vector<const ProbabilityGrid*>& grids, const std::vector<ScanPoints>& layers, const Pose2& guess,
                                      double linear_window = 0.1, double angular_window = 0.1,
                                      double translation_weight = 0.0, double rotation_weight = 0.0);

// 매칭이 준 자세에서 점으로 알 수 없는 쪽 보정을 뺀다: 점 (센서 좌표) 이 한 직선 — 평평한 벽 한 면 — 위에만 있으면 그 벽을 따라가는 쪽 자리는 정해지지 않는다.
// 좁은 시야의 카메라는 자주 그렇고, 그쪽 보정을 그대로 받으면 매칭마다 조금씩 밀린 것이 쌓인다 (시뮬: 카메라만 SLAM 끝 오차 7 ~ 14 cm → 2 cm).
// 벽에 수직인 쪽 보정과 방향은 그대로 둔다. 모서리 · 벽 두 면이 보이면 found 그대로.
Pose2 observable_correction(const Pose2& predicted, const Pose2& found, const ScanPoints& points);

}  // namespace srf_cartographer
