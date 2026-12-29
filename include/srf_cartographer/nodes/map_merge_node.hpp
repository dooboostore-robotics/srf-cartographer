#pragma once

// map_merge: 저장된 지도 여럿을 겹치는 벽으로 맞춰 새 지도 하나로 만든다. 지도가 있는 App 안에서 돌고 그 App 의 폴더만 본다
//   (다른 App 의 지도는 먼저 복사해 온다 — map_catalog 의 put_map_file). 새 폴더는 map_catalog 가 스스로 목록에 올린다.
//
//   action <node name> (기본 map_merge) — 모두 String (JSON)
//     goal      {"maps": ["a", "b", …], "name": "새 이름"}   첫 지도의 좌표가 새 지도의 좌표
//     feedback  {"progress": 0 ~ 1, "stage": "aligning b"}
//     result    {"ok", "reason", "name", "maps": [{"name", "x", "y", "yaw", "overlap_m2", "overlap_share" (작은 지도의 몫), "matched_m", "agreement", "wall_offset_cm", "runner_up", "floor_offset_cm" (3D 가 겹칠 때만)}, …],
//                "files": […], "left_out": ["slam_state.bin: 까닭", …]}
//   확실히 못 맞추면 아무것도 안 만들고 ok = false 와 까닭. 값의 뜻은 map_merge.hpp
//
// Parameters (defaults): maps_directory "maps" (map_server · map_saver · map_catalog 와 같은 것)
#include <map>
#include <memory>
#include <string>

#include "srf_engine/action/action_server.hpp"
#include "srf_engine/msgs.hpp"
#include "srf_engine/node.hpp"
#include "srf_map/map_srv.hpp"

namespace srf_cartographer {

class MapMergeNode final : public srf_engine::Node {
 public:
  explicit MapMergeNode(srf_engine::Context& context, std::string name = srf_map::MAP_MERGE_ACTION, std::map<std::string, srf_engine::ParamValue> parameters = {});
  ~MapMergeNode() override;
  MapMergeNode(const MapMergeNode&) = delete;
  MapMergeNode& operator=(const MapMergeNode&) = delete;

 private:
  using String = srf_engine::msgs::String;
  using Server = srf_engine::ActionServer<String, String, String>;
  String execute(srf_engine::ServerGoalHandle<String, String>& handle);

  srf_engine::Parameter<std::string> maps_directory_;
  std::unique_ptr<Server> server_;
};

}  // namespace srf_cartographer
