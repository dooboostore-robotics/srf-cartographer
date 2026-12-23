#pragma once

#include <cstddef>
#include <functional>
#include <map>
#include <memory>
#include <optional>
#include <string>
#include <utility>
#include <vector>

#include "srf_cartographer/keyframe.hpp"
#include "srf_cartographer/pose_graph.hpp"
#include "srf_cartographer/probability_grid.hpp"
#include "srf_cartographer/scan_matcher.hpp"
#include "srf_engine/node.hpp"

namespace srf_cartographer {

// 플러그인 (srf-nav 의 planner · controller 와 같은 꼴 — pluginlib 대신 정적 registry): 자리 (slot) 마다 인터페이스 하나.
//   CartographerNode 는 켤 때 registry 에 있는 것을 다 만들어 configure(node, slot) 하고, 읽기 전용 파라미터 "<slot>.plugin" 이 고른 것으로 시작한다.
//   플러그인은 자기 파라미터를 "<slot>.<이름>" 으로 선언한다. 서비스 (controller_manager 의 list_controllers · switch_controller 처럼):
//     <노드>/list_plugins  (String 무시) → JSON {"sampler": {"current": "...", "available": [{"name": "...", "description": "..."}]}, "submap": {...}, "matcher": {...}, "loop": {...}}
//     <노드>/set_plugin    "sampler=srf_cartographer::EdgeSampler" → {"ok": true} | {"ok": false, "error": "..."} — 실행 중에 바꿔 끼운다 (상태는 노드의 지도 · keyframe 에 있다)
class Plugin {
 public:
  virtual ~Plugin() = default;
  virtual void configure(srf_engine::Node& node, const std::string& slot) {
    node_ = &node;
    slot_ = slot;
  }
  [[nodiscard]] virtual std::string description() const = 0;  // 사람이 읽는 한 줄 (viz 가 고르는 칸 옆에 보인다)

 protected:
  srf_engine::Node* node_ = nullptr;
  std::string slot_;
};

// sampler: 매칭에 쓸 점을 wanted 개쯤 골라 out 뒤에 붙인다
class PointSampler : public Plugin {
 public:
  virtual void sample(const ScanPoints& from, std::size_t wanted, ScanPoints& out) const = 0;
};

// matcher: 예상 자세 둘레 (창) 에서 점들이 지도에 가장 잘 얹히는 자세와 점수 (0 ~ 1). 높이 층마다 격자 하나 · 점 하나 (layers[i] 는 grids[i] 에)
//   search: 평소 따라가기 (좁은 창) 인지 넓게 다시 찾기인지 — 장치 · 방법을 달리 고를 수 있게 부르는 쪽이 밝힌다
enum class Search { Tracking, Relocalization };
class ScanMatcher : public Plugin {
 public:
  [[nodiscard]] virtual std::pair<Pose2, double> match(const std::vector<const ProbabilityGrid*>& grids, const std::vector<ScanPoints>& layers, const Pose2& guess,
                                                       double linear_window, double angular_window, Search search) const = 0;
};

// refiner: matcher 가 찾은 자세를 이어서 다듬는다 (여럿을 차례로 — refiner.plugins 목록). 못 다듬으면 start 를 그대로 돌려준다
// 세로 면 한 조각: 자리 (x, y, z) 와 수평 법선 (nx, ny) — 3D 점을 칸마다 모아 주성분으로 (vertical_surfaces)
struct SurfaceNormal { double x, y, z, nx, ny; };
struct RefineInput {
  const std::vector<const ProbabilityGrid*>& grids;   // 층마다 지도 (map 좌표)
  const std::vector<ScanPoints>& layers;              // 층마다 점 (센서 좌표)
  const std::vector<SurfaceNormal>* planes = nullptr;  // 이번 장의 세로 면 (센서 좌표 · 높이는 바닥 기준) — needs_planes() 인 refiner 가 있을 때만
};
class ScanRefiner : public Plugin {
 public:
  [[nodiscard]] virtual Pose2 refine(const RefineInput& input, const Pose2& start) const = 0;
  // 세로 면 (planes) 이 필요한가 — 노드가 이것이 있을 때만 구름마다 한 번 (잠금 밖에서) 면을 뽑는다
  [[nodiscard]] virtual bool needs_planes() const { return false; }
  // 키프레임이 지도에 들어갈 때 (pose = 지도 자세). 자기 지도를 따로 쌓는 refiner (평면) 만 쓴다. 지도를 새로 시작하면 reset
  virtual void observe(const std::vector<SurfaceNormal>& /*planes*/, const Pose2& /*pose*/) {}
  virtual void reset() {}
};

// submap: 점구름의 높이 구간 (points_min_height ~ points_max_height) 을 몇 층으로 나눠 층마다 따로 지도를 쌓고 맞출지.
//   층 [아래, 위) 의 목록 — 아래에서 위로. 첫 층이 바닥 (floor) · 라이다 스캔을 받는다. 바꾸면 쌓던 지도를 버리고 새로 시작한다
class SubmapLayout : public Plugin {
 public:
  [[nodiscard]] virtual std::vector<std::pair<double, double>> layers(double min_z, double max_z) const = 0;
};

// loop: 지금까지의 keyframe · 묶음에서 loop 를 찾아 풀면 고친 자세 (keyframe 0 ~ n-1, 묶음 n + s) 와 남길 loop 이음
struct LoopInput {
  const std::vector<std::shared_ptr<const Keyframe>>& frames;
  const std::vector<Pose2>& poses;  // keyframe 자세 (map)
  const std::vector<Submap>& submaps;
  const std::vector<PoseGraphEdge>& loops;  // 지금까지 받아들인 loop
  double resolution;
  std::size_t* rejected = nullptr;  // 와 본 곳을 찾고도 (크게 어긋나서) 버렸으면 하나 올린다
};
struct LoopClosure {
  std::vector<Pose2> optimized;
  std::vector<PoseGraphEdge> loops;
  std::size_t anchor = 0;  // 맞춘 묶음
  double score = 0.0;
};
class LoopCloser : public Plugin {
 public:
  [[nodiscard]] virtual std::optional<LoopClosure> find(const LoopInput& input) const = 0;
  // 영상 특징점 (Keyframe::visual) 이 필요한가 — 노드가 이것일 때만 구름마다 뽑는다
  [[nodiscard]] virtual bool needs_visual() const { return false; }
};

template <class T>
class Registry {
 public:
  using Factory = std::function<std::unique_ptr<T>()>;
  void add(const std::string& name, Factory factory) { factories_[name] = std::move(factory); }
  [[nodiscard]] std::unique_ptr<T> create(const std::string& name) const {
    const auto it = factories_.find(name);
    return it == factories_.end() ? nullptr : it->second();
  }
  [[nodiscard]] bool contains(const std::string& name) const { return factories_.count(name) != 0; }
  [[nodiscard]] std::vector<std::string> names() const {
    std::vector<std::string> out;
    for (const auto& [name, factory] : factories_) out.push_back(name);
    return out;
  }

 private:
  std::map<std::string, Factory> factories_;
};

struct CartographerPlugins {
  Registry<PointSampler> samplers;
  Registry<ScanMatcher> matchers;
  Registry<SubmapLayout> submaps;
  Registry<ScanRefiner> refiners;
  Registry<LoopCloser> loop_closers;
};

// 기본으로 든 것 (builtin_plugins.cpp). 밖에서 만든 것은 여기에 add 해서 CartographerNode 에 넘긴다
CartographerPlugins builtin_plugins();

}  // namespace srf_cartographer
