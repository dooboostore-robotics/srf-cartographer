#include "srf_cartographer/nodes/map_merge_node.hpp"

#include <algorithm>
#include <utility>
#include <vector>

#include "srf_cartographer/map_merge.hpp"
#include "srf_engine/util/json.hpp"
#include "srf_map/codecs.hpp"

namespace srf_cartographer {

using namespace srf_engine;

MapMergeNode::MapMergeNode(Context& context, std::string name, std::map<std::string, ParamValue> parameters)
    : Node(context, std::move(name), std::move(parameters)), maps_directory_(declare_parameter<std::string>("maps_directory", "maps")) {
  srf_map::register_codecs();
  server_ = std::make_unique<Server>(*this, this->name(), [this](auto& handle) { return execute(handle); });
}

MapMergeNode::~MapMergeNode() {
  server_.reset();  // 돌던 합치기는 취소된다 (임시 폴더를 치우고 끝난다)
  shutdown();
}

msgs::String MapMergeNode::execute(ServerGoalHandle<String, String>& handle) {
  const Json goal = Json::parse(handle.goal().data).value_or(Json::object());
  std::vector<std::string> maps;
  if (goal["maps"].is_array())
    for (const auto& map : goal["maps"].as_array()) maps.push_back(map.as_string());
  const std::string name = goal["name"].as_string();
  double told = -1.0;
  const auto merged = merge_maps(maps_directory_.value(), maps, name, [&](double progress, const std::string& stage) {
    if (progress - told >= 0.01) {
      told = progress;
      Json feedback = Json::object();
      feedback["progress"] = progress, feedback["stage"] = stage;
      handle.publish_feedback({feedback.dump()});
    }
    return !handle.is_cancel_requested();
  });

  Json out = Json::object(), placed = Json::array(), files = Json::array(), left_out = Json::array();
  for (const auto& map : merged.maps) {
    const auto& a = map.alignment;
    Json one = Json::object();
    one["name"] = map.name, one["x"] = a.target_from_source[0], one["y"] = a.target_from_source[1], one["yaw"] = a.target_from_source[2];
    one["overlap_m2"] = a.overlap_m2, one["overlap_share"] = std::max(a.target_share, a.source_share), one["matched_m"] = a.matched_m, one["agreement"] = a.agreement, one["wall_offset_cm"] = 100.0 * a.wall_offset_m, one["runner_up"] = a.runner_up;
    if (map.floor_known) one["floor_offset_cm"] = 100.0 * map.floor_offset_m;
    placed.push(std::move(one));
  }
  for (const auto& file : merged.files) files.push(file);
  for (const auto& file : merged.left_out) left_out.push(file);
  out["ok"] = merged.ok, out["reason"] = merged.reason, out["name"] = name, out["maps"] = std::move(placed), out["files"] = std::move(files), out["left_out"] = std::move(left_out);
  if (merged.ok) logger().info("map_merge: %zu maps -> %s", maps.size(), name.c_str());
  else logger().warn("map_merge: '%s' was not made: %s", name.c_str(), merged.reason.c_str());
  return {out.dump()};
}

}  // namespace srf_cartographer
