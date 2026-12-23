#pragma once

// 지도를 저장할 때 한 번: keyframe 마다의 3D 구름과 고친 자세를 TSDF 로 쌓아 면 (메시) 을 만든다 (srf-point-cloud-reconstruction 의 TsdfMap · SurfaceNetsMesher, CPU)
#include <array>
#include <cstdint>
#include <filesystem>
#include <functional>
#include <memory>
#include <optional>
#include <string>
#include <thread>
#include <utility>
#include <vector>

#include "srf_engine/cloud_io.hpp"
#include "srf_engine/keyframe_cloud_io.hpp"

namespace srf_cartographer {

struct MapMesh {
  std::vector<std::array<float, 3>> vertices;  // map 좌표
  std::vector<std::array<std::uint8_t, 3>> colors;
  srf_engine::PlyMesh faces;
};

// voxel: 칸 (m). fill: 이보다 작은 구멍을 채운다 (지름 m, 0 = 안 채운다, 무한 = 못 본 곳까지 다 — 재구성 노드의 fill_holes 처럼).
//   occluded_clear: > 0 이면 다시 본 면보다 이만큼 (m) 뒤까지의 옛 면을 지운다 (재구성 노드의 occluded_clear_m 과 같은 뜻).
//   clouds: keyframe_clouds.bin (한 장씩 읽는다). proceed(0 ~ 1 진행) 가 false 를 주면 그만두고 nullopt. 카메라의 장 (angle_step > 0) 만 쓴다 — 하나도 없으면 빈 메시
[[nodiscard]] std::optional<MapMesh> build_map_mesh(const std::string& clouds, double voxel, double fill, double occluded_clear, const std::function<bool(double)>& proceed);

// 저장한 2D 지도 (map_saver 가 적은 map.yaml · 그 pgm) 의 모름 칸만 '본 면' 의 높이로 정한다:
//   low ~ high (m) 에 본 면이 있으면 벽 · 물건, 거기에 아무 면도 없고 바닥 높이 (−low ~ low) 에 본 면이 있으면 빈 칸, 나머지는 모름 그대로. 본 칸 (벽 · 빈 칸) 은 안 바꾼다.
//   구멍을 메운 면은 짐작이라 벽도 빈 칸도 못 만든다. low ~ high 를 지나면 '거기에 무엇이 있을지 모른다' 는 뜻으로, 그 칸을 빈 칸으로 적는 것만 막는다
//   임시 파일에 쓰고 이름을 바꾼다. 못 읽거나 못 쓰면 std::runtime_error (까닭)
struct SquashedCells {
  std::size_t objects = 0, floor = 0;  // 새로 정한 칸
};
SquashedCells squash_into_map(const std::string& yaml, const MapMesh& mesh, double low, double high);


// 저장한 지도의 면 만들기를 뒤의 스레드에서 (로봇에서 수십 초 ~ 몇 분). 코어의 절반만 · 낮은 우선순위로 (리눅스): 지도 · 위치 · 주행이 먼저다.
//   폴더의 keyframe_clouds.bin → surface.ply 에 면을 더하고 (있던 점은 그대로), squash 를 주면 (low, high) map.pgm 의 모름도 정한다. 다 된 것으로 바꿔 끼우므로 반쯤 적힌 파일은 안 남는다
class MapMeshJob {
 public:
  struct Options {
    std::filesystem::path folder;
    double voxel = 0.02, fill = 0.0;
    std::optional<std::pair<double, double>> squash;
    std::string frame = "map";
    std::string fill_holes = {};  // fill 이 된 설정의 글: surface.ply 에 적는다
    double occluded_clear = 0.0;
  };
  explicit MapMeshJob(Options options);
  // 그만둔다. 한 장 쌓는 틈마다 멈추지만 면을 뽑는 마지막 단계는 도중에 못 멈춘다: 2 초까지만 기다리고, 넘으면 놓아 둔다 (자기 것만 쓰고, 끝나도 아무것도 안 적는다)
  ~MapMeshJob();
  MapMeshJob(const MapMeshJob&) = delete;
  MapMeshJob& operator=(const MapMeshJob&) = delete;

  struct State {
    bool done = false, failed = false;
    int percent = 0;
    std::string text;  // 사람이 읽을 결과 (done 뒤)
  };
  [[nodiscard]] State state() const;
  [[nodiscard]] std::string map() const;  // 지도 이름 (폴더)

 private:
  struct Shared;
  std::filesystem::path folder_;
  std::shared_ptr<Shared> shared_;
  std::thread thread_;
};

}  // namespace srf_cartographer
