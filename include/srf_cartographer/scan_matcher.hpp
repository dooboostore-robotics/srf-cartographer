#pragma once

#include <array>
#include <utility>
#include <vector>

#include "srf_cartographer/probability_grid.hpp"

namespace srf_cartographer {

using Pose2 = std::array<double, 3>;  // (x, y, yaw)
using ScanPoints = std::vector<std::pair<double, double>>;

double wrap_angle(double angle);

// 클라우드 (x · y · z, 자기 좌표) 를 parent 좌표로 옮겨 높이 min_z ~ max_z 의 점만 바닥에 내린다 (cell 칸마다 점 하나) —
// 카메라가 본 것을 라이다 스캔처럼 쓴다. 바닥 (min_z 아래) 과 로봇이 밑으로 지나가는 것 (max_z 위) 은 뺀다.
ScanPoints project(const srf_engine::msgs::PointCloud2& cloud, const srf_engine::msgs::Transform& parent_from_cloud,
                   double min_z, double max_z, double cell);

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

}  // namespace srf_cartographer
