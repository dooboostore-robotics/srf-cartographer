#include "srf_cartographer/plugins/submaps.hpp"

#include <algorithm>

namespace srf_cartographer {

void LayeredGridSubmap::configure(srf_engine::Node& node, const std::string& slot) {
  SubmapLayout::configure(node, slot);
  boundaries_ = node.declare_parameter<std::vector<double>>(slot + ".boundaries", std::vector<double>{0.6, 1.2},
                                                            srf_engine::msgs::rcl_interfaces::ParameterDescriptor{.read_only = true},  // 층 수가 바뀌면 지도가 어긋난다 — 켤 때만
                                                            [](const std::vector<double>& v) { return std::is_sorted(v.begin(), v.end()); });
}

std::vector<std::pair<double, double>> LayeredGridSubmap::layers(double min_z, double max_z) const {
  std::vector<std::pair<double, double>> out;
  double low = min_z;
  for (const double cut : boundaries_.value()) {
    if (cut <= low || cut >= max_z) continue;  // 구간 밖 경계는 버린다
    out.emplace_back(low, cut);
    low = cut;
  }
  out.emplace_back(low, max_z);
  return out;
}

}  // namespace srf_cartographer
