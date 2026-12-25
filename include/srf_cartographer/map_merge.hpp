#pragma once

// 저장된 지도 여럿 → 새 지도 하나. 순수 계산 · 파일만 (노드 없음): map_merge_node 가 부른다
#include <cstddef>
#include <filesystem>
#include <functional>
#include <string>
#include <vector>

#include "srf_cartographer/scan_matcher.hpp"
#include "srf_engine/msgs.hpp"

namespace srf_cartographer {

// source 를 target 에 맞춘 답. 겹친 곳 = 두 지도가 다 아는 칸
struct MapAlignment {
  bool ok = false;
  std::string reason;                       // ok 가 아닐 때의 까닭 (영어)
  Pose2 target_from_source{0.0, 0.0, 0.0};  // 가장 나은 후보 (ok 가 아니어도)
  double overlap_m2 = 0.0;                  // 겹친 넓이
  double target_share = 0.0, source_share = 0.0;  // 겹친 넓이 ÷ 그 지도가 아는 넓이
  double matched_m = 0.0;                   // 서로 맞는 벽 (양쪽 벽 칸 수의 평균 × 칸)
  double agreement = 0.0;                   // 겹친 곳의 벽 가운데 맞는 몫 (0 ~ 1). 나머지 = 모순: 한쪽의 벽 자리가 다른 쪽에서는 빈 칸
  double wall_offset_m = 0.0;               // 맞는 벽끼리의 평균 거리
  double runner_up = 0.0;                   // 자리가 다른 둘째 후보의 점수 ÷ 첫째의 점수 (1 = 가를 수 없다: 네모난 방을 180° 돌린 것)
};

// 어느 자리 · 방향이든 모두 견준다 (처음 짐작이 없다): 1.5° 마다 돌려 벽 · 빈 칸의 겹침을 FFT 로 모든 옮김에서 세고, 나은 후보들을 scan matcher 로 다듬어 다시 센다.
//   확실하지 않으면 ok = false — 잘못 맞추는 것이 못 맞추는 것보다 나쁘다.
//   proceed(0 ~ 1) 이 false 를 주면 그만둔다 (reason "cancelled")
[[nodiscard]] MapAlignment align_maps(const srf_engine::msgs::OccupancyGrid& target, const srf_engine::msgs::OccupancyGrid& source,
                                      const std::function<bool(double)>& proceed = {});

// target 의 칸은 그대로 두고 source 를 옮겨 얹는다 (축은 target 의 것). 둘이 다르면 벽이 이긴다: 없는 벽은 돌아가면 되지만 있는 벽을 지우면 부딪힌다
[[nodiscard]] srf_engine::msgs::OccupancyGrid merge_grids(const srf_engine::msgs::OccupancyGrid& target, const srf_engine::msgs::OccupancyGrid& source, const Pose2& target_from_source);

struct MapMergeResult {
  bool ok = false;
  std::string reason;
  struct Map {
    std::string name;
    MapAlignment alignment;  // target = 앞에서 합친 것 (첫 지도의 좌표). 첫 지도는 0
    bool floor_known = false;
    double floor_offset_m = 0.0;  // 겹친 곳의 3D 바닥 높이 차 (이 지도 − 앞의 것). 고치지 않고 알리기만 한다
  };
  std::vector<Map> maps;  // 맞춘 차례
  std::vector<std::string> files;     // 새 폴더에 든 파일
  std::vector<std::string> left_out;  // 안 합친 것과 까닭
};

// directory/<maps[i]> 를 합쳐 directory/<name> 을 만든다. 첫 지도의 좌표가 새 지도의 좌표. 원본은 읽기만 하고, 같은 이름이 있으면 안 만든다.
//   directory/.merging/<name> 에 다 쓴 뒤 이름을 바꾼다 — 목록 (map_catalog) 에 반쯤 된 지도가 안 뜬다. 실패 · 취소하면 그것만 지운다.
//   하나라도 못 맞추면 아무것도 안 만든다
[[nodiscard]] MapMergeResult merge_maps(const std::filesystem::path& directory, const std::vector<std::string>& maps, const std::string& name,
                                        const std::function<bool(double, const std::string&)>& proceed = {});

}  // namespace srf_cartographer
