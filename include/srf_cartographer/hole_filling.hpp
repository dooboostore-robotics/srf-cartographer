#pragma once

// 내보내는 지도의 작은 구멍 채우기 — 2D (map 의 모름 칸) 와 3D (map_surface 의 점). 순수 계산이고 쌓은 지도 (맞추기 · loop) 는 안 건드린다.
#include <cstddef>

#include "srf_cartographer/scan_matcher.hpp"
#include "srf_engine/msgs.hpp"

namespace srf_cartographer {

// 이어진 (8-이웃) 모름 (< 0) 덩어리 가운데 둘레가 모두 빈 칸 (0–49) 이고 그것을 담는 원의 지름이 diameter (m) 보다 작은 것을 빈 칸 (0) 으로. 바꾼 칸 수.
//   벽 쪽 칸 (50 이상) 에 하나라도 닿거나 지도 가장자리에 닿은 덩어리는 그대로 둔다. 벽 · 빈 칸의 값은 안 바꾼다
std::size_t fill_holes(srf_engine::msgs::OccupancyGrid& map, double diameter);

// 점이 이루는 평평한 면 안에서, 둘레가 다 점으로 막힌 지름 diameter (m) 미만의 빈자리를 메울 점 (cell 간격, 색은 둘레에서 번진 것). surface 의 점은 안 들어 있다.
//   surface 는 cell 칸마다 한 점 (colors 는 points 와 같은 수). 두 칸보다 좁은 틈은 점 간격과 구별이 안 돼 그대로 둔다
[[nodiscard]] SurfacePoints surface_hole_points(const SurfacePoints& surface, double cell, double diameter);

}  // namespace srf_cartographer
