#include "srf_cartographer/plugins/loop_closers.hpp"
#include "srf_cartographer/plugins/matchers.hpp"
#include "srf_cartographer/plugins/refiners.hpp"
#include "srf_cartographer/plugins/samplers.hpp"
#include "srf_cartographer/plugins/submaps.hpp"

namespace srf_cartographer {

CartographerPlugins builtin_plugins() {
  CartographerPlugins plugins;
  plugins.samplers.add("srf_cartographer::UniformSampler", [] { return std::make_unique<UniformSampler>(); });
  plugins.samplers.add("srf_cartographer::EdgeSampler", [] { return std::make_unique<EdgeSampler>(); });
  plugins.submaps.add("srf_cartographer::ProbabilityGridSubmap", [] { return std::make_unique<ProbabilityGridSubmap>(); });
  plugins.submaps.add("srf_cartographer::LayeredGridSubmap", [] { return std::make_unique<LayeredGridSubmap>(); });
  plugins.refiners.add("srf_cartographer::PointToLineRefiner", [] { return std::make_unique<PointToLineRefiner>(); });
  plugins.refiners.add("srf_cartographer::PointToPlaneRefiner", [] { return std::make_unique<PointToPlaneRefiner>(); });
  plugins.matchers.add("srf_cartographer::CorrelativeScanMatcher", [] { return std::make_unique<CorrelativeScanMatcher>(); });
  plugins.loop_closers.add("srf_cartographer::SubmapLoopCloser", [] { return std::make_unique<SubmapLoopCloser>(); });
  plugins.loop_closers.add("srf_cartographer::ScanContextLoopCloser", [] { return std::make_unique<ScanContextLoopCloser>(); });
  plugins.loop_closers.add("srf_cartographer::MapClosuresLoopCloser", [] { return std::make_unique<MapClosuresLoopCloser>(); });
  plugins.loop_closers.add("srf_cartographer::VisualLoopCloser", [] { return std::make_unique<VisualLoopCloser>(); });
  plugins.loop_closers.add("srf_cartographer::NoLoopCloser", [] { return std::make_unique<NoLoopCloser>(); });
  return plugins;
}

}  // namespace srf_cartographer
