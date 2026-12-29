#pragma once

#include <unordered_map>
#include <atomic>
#include <condition_variable>
#include <deque>
#include <filesystem>
#include <thread>
#include <cstdint>
#include <map>
#include <memory>
#include <mutex>
#include <optional>
#include <string>
#include <utility>
#include <vector>

#include "srf_cartographer/keyframe.hpp"
#include "srf_cartographer/map_mesh.hpp"
#include "srf_cartographer/plugins/plugin.hpp"
#include "srf_cartographer/pose_graph.hpp"
#include "srf_cartographer/probability_grid.hpp"
#include "srf_cartographer/scan_matcher.hpp"
#include "srf_cartographer/visual_odometry.hpp"
#include "srf_engine/keyframe_cloud_io.hpp"
#include "srf_engine/msgs.hpp"
#include "srf_engine/node.hpp"
#include "srf_engine/plugin/plugin_slot.hpp"
#include "srf_tf/buffer.hpp"
#include "srf_tf/robot_body.hpp"
#include "srf_tf/tf_topics.hpp"

namespace srf_cartographer {

// cartographer_ros 흉내 (2D): 라이다 스캔을 격자 지도에 맞춰(스캔 매칭) 로봇 위치를 바로잡고,
// map -> odom TF를 낸다. odom -> base는 EKF가 내고 이 노드는 그 위에 map -> odom 하나만 얹는다.
//
// 입력 (오는 것을 다 섞는다 — mapping · localization 둘 다):
//   scan_topic   LaserScan ("" = 안 쓴다). 올 때마다 매칭한다. 둘 중 하나는 있어야 한다 (둘 다 "" 면 생성자가 std::invalid_argument)
//   points_topic PointCloud2 (센서 좌표 · 자기 몸은 뺀 것 — point_cloud_reconstruction 의 points. "" = 안 쓴다).
//                높이 points_min_height ~ points_max_height (odom z) 의 점을 바닥에 내려 스캔 점과 함께 매칭 · 지도에 넣는다
//                (라이다 평면에 안 걸리는 책상 상판 · 낮은 턱). 스캔이 안 오면 (라이다 없음) 이 점만으로 매칭한다.
//   지도를 만들 때와 위치를 잡을 때 입력이 같아야 한다 — 라이다만으로 만든 지도 위에서 points 를 섞으면 지도에 없는 점이 점수를 깎는다.
//
// mode: idle / mapping / localization. mapping은 새 지도를 만들며 map 토픽(latch)으로 내고,
// localization은 map_server가 낸 지도에 맞춰 위치만 고친다. /initialpose(2D Pose Estimate)를 받는다.
class CartographerNode final : public srf_engine::Node {
 public:
  explicit CartographerNode(srf_engine::Context& context, std::string name = "cartographer_node",
                        std::map<std::string, srf_engine::ParamValue> parameters = {}, CartographerPlugins plugins = builtin_plugins());
  ~CartographerNode() override;

  CartographerNode(const CartographerNode&) = delete;
  CartographerNode& operator=(const CartographerNode&) = delete;

  [[nodiscard]] std::string mode() const;
  [[nodiscard]] int scans() const;
  [[nodiscard]] int rejected() const;
  [[nodiscard]] bool localized() const;
  [[nodiscard]] std::size_t map_cells() const;
  [[nodiscard]] Pose2 map_to_odom() const;
  [[nodiscard]] std::string slam_status() const;
  [[nodiscard]] std::size_t loop_closures() const;  // 닫은 loop 수 (이번 지도)
  struct LoopStats {  // 어디서 새는지: 구름 → keyframe → 영상 특징이 있는 keyframe → loop 찾기 (diagnostics 로도 1 초마다)
    std::size_t clouds = 0, clouds_without_pose = 0;  // 본 구름 · 그중 그 시각의 odom 이 없어 버린 것
    std::size_t keyframes = 0, visual_keyframes = 0;  // 이번 지도
    std::size_t attempts = 0, waiting = 0, dropped = 0, closed = 0, rejected = 0;  // 찾기 · 밀려 기다리는 것 · 너무 밀려 버린 것 · 닫은 것 · 찾았지만 크게 어긋나 버린 것 (keyframe 마다)
  };
  [[nodiscard]] LoopStats loop_stats() const;
  // 마지막 스캔이 콜백에 도착한 시각과 스캔 시각의 차 (시뮬레이션 초). 고배속에서
  // 엔진이 못 따라가면 커진다 → 시뮬레이터 속도 governor가 이 값을 보고 속도를 낮춘다.
  [[nodiscard]] double scan_lag() const {
    const double last = last_scan_arrival_.load(std::memory_order_relaxed);
    const double age = last > 0.0 ? now() - last : 0.0;
    const double lag = scan_lag_.load(std::memory_order_relaxed);
    return age > lag ? age : lag;
  }

 private:
  void on_scan(const srf_engine::msgs::LaserScan& scan);
  void on_points(const srf_engine::msgs::PointCloud2& cloud);
  // 시각 주행거리계 (visual_odometry.hpp): 색 점 구름에서 본 움직임이 odom 과 다른 만큼 map → odom 을 바로 고친다 (도는 동안 odom 이 틀려도 자세가 안 밀린다)
  void on_visual(const srf_engine::msgs::PointCloud2& cloud);
  // 매칭 · 지도 넣기: points 는 frame (stamp 의 자세) 좌표의 스캔 점. 그 시각 가까이 온 클라우드 점을 보탠다
  void update(double stamp, const std::string& frame, const ScanPoints& points);
  [[nodiscard]] std::optional<srf_engine::msgs::Transform> odom_from(const std::string& frame, double stamp);
  void on_map(const srf_engine::msgs::OccupancyGrid& map);
  void on_initial_pose(const srf_engine::msgs::PoseWithCovarianceStamped& message);
  void publish_map();
  // 쌓은 3D 점을 cell 칸마다 한 점으로, 벽 높이 구간은 2D 벽 칸 것만 (mutex_ 를 잡고 부른다)
  [[nodiscard]] srf_engine::msgs::PointCloud2 surface_cloud(double cell) const;
  void fill_surface(srf_engine::msgs::PointCloud2& cloud, double diameter);  // fill_holes_3d — 낼 구름에 채운 점을 더한다 (mutex_ 를 안 잡고 부른다)
  void publish_surface();  // 3D 지도 (map_surface_topic) — 바뀌었고 kSurfacePeriod 가 지났으면
  void publish_tf();
  void set_mode(const std::string& mode);
  [[nodiscard]] bool moved(const Pose2& pose) const;  // mutex를 잡은 채로 부른다

  // 파라미터
  srf_engine::Parameter<std::string> map_frame_;
  srf_engine::Parameter<std::string> odom_frame_;
  srf_engine::Parameter<std::string> tracking_frame_;
  srf_engine::Parameter<std::string> scan_topic_;
  srf_engine::Parameter<std::string> points_topic_;
  srf_engine::Parameter<std::string> visual_topic_;  // 색 점 구름 (x y z rgb, 센서가 낸 그대로). "" = 시각 주행거리계를 안 쓴다 (계산도 안 한다)
  // 아래는 on_visual 만 쓴다 (구독 하나의 콜백은 차례로 온다)
  VisualFrame visual_key_;                    // 기준 장 (키프레임): 겹치는 동안은 이 장과 견준다 — 장마다 이어 붙이는 것보다 덜 밀리고, 서 있으면 전혀 안 밀린다
  Pose2 visual_key_pose_{0.0, 0.0, 0.0};      // 그 장을 찍은 base 자세 (영상으로 고친 odom 좌표)
  bool has_visual_key_ = false;
  std::mutex visual_mutex_;  // on_visual 과 write_state · load_state 서비스 사이
  // 불러온 지도의 랜드마크 (map 좌표에 고정): 위치 잡기 때 그 곁을 지나면 map 자세를 바로 이 장에 맞춘다. 새 지도를 만들기 시작하면 비운다
  std::vector<VisualLandmark> map_landmarks_;
  std::size_t map_landmark_hits_ = 0;
  double map_landmark_tried_ = -1.0;  // 마지막으로 견줘 본 시각
  std::vector<VisualLandmark> visual_landmarks_;  // 지나온 기준 장과 그 자세 — 다시 그곳을 보면 여기에 맞춘다
  std::size_t visual_revisits_ = 0;
  srf_engine::msgs::Transform visual_mount_;  // 지난 장의 base → 카메라 (팔이 움직였나)
  double visual_seen_ = -1.0;                 // 마지막으로 본 장의 시각
  std::optional<Pose2> visual_last_odom_;     // 지난 장의 base 자세 (odom) — 바퀴가 안 움직였나
  Pose2 visual_correction_{0.0, 0.0, 0.0};    // 영상으로 고친 odom 좌표에서 본 odom 좌표 (지금까지 고친 만큼)
  std::size_t visual_frames_ = 0, visual_tracked_ = 0;
  double visual_stamp_ = -1.0;                // 영상으로 움직임을 구한 마지막 시각 (mutex_)
  srf_engine::Parameter<double> points_min_height_;
  // 3D 지도: SLAM (mapping) 중 받은 구름을 map 좌표 칸 (map_surface_save_resolution, depth 픽셀 간격 수준) 마다 한 점으로 쌓아
  //   map_surface_topic 으로는 map_surface_resolution 칸으로 줄여 낸다 (실시간 화면 · costmap). "" = 안 쌓는다.
  //   지도 저장 (write_state) 때 쌓은 것 그대로를 surface.ply 로 적고 (map_saver 가 적은 줄인 것을 덮는다), map_server 가 불러올 때 map_surface_loaded 로 낸다 — costmap voxel_layer · viz 3D 가 쓴다
  srf_engine::Parameter<std::string> map_surface_topic_;
  srf_engine::Parameter<double> map_surface_resolution_;
  srf_engine::Parameter<double> map_surface_save_resolution_;
  srf_engine::Parameter<std::string> fill_holes_3d_;  // none · full · 지름 m: 내는 점 (숫자만) 과 저장하는 면의 구멍 채우기
  srf_engine::Parameter<std::string> fill_holes_2d_;  // 2D 지도의 모름: none · 지름 m (내는 map, hole_filling.hpp) · surface (저장하는 지도만, map_mesh.hpp squash_into_map)
  std::atomic<bool> surface_filled_{false}, squash_surface_{false};  // fill_holes_3d 가 none 이 아니다 · fill_holes_2d 가 surface 다
  SurfacePoints cloud3d_in_odom_;  // 마지막 구름의 3D 점 (odom) — 지도에 넣을 때 한 번 쓴다 (mutex_)
  bool cloud3d_fresh_ = false;
  // 칸마다 마지막 점과 그것을 넣은 keyframe — loop 를 닫으면 그 keyframe 이 옮겨진 만큼 옮긴다. shortcut: 치운 물건은 지우지 않는다
  struct SurfaceCell {
    std::array<float, 3> at;
    std::array<std::uint8_t, 3> color;
    std::uint32_t keyframe;
  };
  std::unordered_map<std::uint64_t, SurfaceCell> surface_;  // (mutex_)
  // 3D 재료 (map_mesh_memory_mb > 0 — map_surface_topic 을 켜면 기본 200): keyframe 마다 그때의 구름을 줄여 갖고 있다가 write_state 때 고친 자세와 함께 지도 폴더의 keyframe_clouds.bin 으로 적는다 —
  //   면을 만드는 노드가 없던 로봇의 지도도 나중에 · 다른 PC 에서 면을 만들 수 있다. 디스크로 흘리지 않는다: 저장하지 않고 끝나면 남는 파일이 없다
  struct RawCloud {
    srf_engine::msgs::PointCloud2 cloud;
    srf_engine::msgs::Transform odom_from_cloud;  // 6 자유도 (손에 든 카메라의 높이 · 기울기)
    PointFilter filter;                          // 자기 몸
  };
  struct KeptCloud {
    std::size_t keyframe;
    srf_engine::msgs::Transform keyframe_from_sensor;  // map 자세 = 저장할 때의 keyframe 자세 (loop 뒤) ∘ 이것
    srf_engine::msgs::Transform odom_from_cloud;       // 솎을 때 얼마나 움직였나
    srf_engine::PackedKeyframeCloud packed;
  };
  srf_engine::Parameter<double> map_mesh_memory_mb_;
  srf_engine::Parameter<double> occluded_clear_m_;  // 면을 만들 때 다시 본 면 뒤 이만큼 (m) 의 옛 면을 지운다. 0 = 안 지운다 (벽 뒤로 본 바닥이 남는다)
  std::shared_ptr<const RawCloud> raw_cloud_;  // 마지막 구름, keyframe 이 가져가면 빈다 (mutex_)
  std::vector<KeptCloud> kept_clouds_;         // (mutex_)
  std::size_t kept_bytes_ = 0;                 // (mutex_)
  double kept_spacing_ = 0.0;                  // m: 상한을 넘어 솎은 뒤의 간격 (각은 1 cm 마다 0.5°) (mutex_)
  void keep_cloud(const RawCloud& raw, std::size_t keyframe, const Pose2& keyframe_in_odom, std::uint64_t generation);
  // write_state 의 한 부분 (mesh_mutex_): 재료를 keyframe_clouds.bin 으로 적고, 뒤의 스레드가 그것으로 면을 만들어 surface.ply 에 더한다 (map_mesh.hpp)
  [[nodiscard]] bool save_clouds(const std::filesystem::path& folder);
  void start_mesh(const std::filesystem::path& folder);
  std::mutex mesh_mutex_;                 // 저장 하나씩, 아래
  std::unique_ptr<MapMeshJob> mesh_job_;  // 마지막 면 만들기 (끝난 것도 남긴다: diagnostics 가 결과를 말한다)
  bool mesh_reported_ = true;
  bool surface_dirty_ = false;
  double surface_published_ = -1e9;
  srf_engine::Parameter<double> points_max_height_;
  srf_engine::Parameter<double> body_clear_radius_;  // 지도를 만들 때 로봇 둘레 이 반경을 빈 칸으로 (0 = 안 한다) — 발밑을 못 보는 센서 (카메라) 만 쓸 때
  srf_engine::Parameter<double> points_floor_slope_;
  srf_engine::Parameter<std::string> points_exclude_boxes_;  // 클라우드에서 뺄 상자들 (scan_matcher.hpp ExcludeBox 의 글 꼴). 실행 중에 바꿀 수 있다
  std::atomic<bool> exclude_warned_{false};
  [[nodiscard]] std::vector<CloudBox> exclude_boxes(const std::string& cloud_frame, double stamp);  // 그 시각의 TF 로 클라우드 좌표에 놓는다
  [[nodiscard]] PointFilter exclude_filter(const std::string& cloud_frame, double stamp);  // 상자 + 자기 몸 모양 (뺄 것이 없으면 빈 함수)
  srf_engine::Parameter<double> points_self_filter_padding_;  // 자기 몸 (URDF 충돌 모양) 을 이만큼 부풀려 그 안의 클라우드 점을 버린다. 0 = 안 거른다
  std::shared_ptr<const std::vector<srf_tf::BodyShape>> body_;  // robot_description 에서 (mutex_)
  srf_engine::Parameter<double> points_min_range_;  // 센서에서 이보다 가까운 점은 버린다 (자기 몸 · 최소 거리 안쪽 노이즈) — 센서가 낸 구름을 그대로 받을 때
  double points_max_range_{0.0};  // 이보다 먼 클라우드 점은 버린다 (0 = 상한 없음)
  double points_angle_increment_{0.0};  // 내는 지도에는 방향 칸 (rad) 마다 가장 가까운 점만 그린다 (0 = 다)
  double transform_timeout_{0.0};  // 구름 시각의 자세를 이만큼 (s) 기다린다 (slam_toolbox 의 transform_timeout). 0 = 없으면 최신 자세로, 그 장의 영상 특징은 버린다
  srf_engine::Parameter<double> stationary_match_period_;  // 서 있어도 이 초마다 다시 맞춘다 (0 = 움직일 때만)
  srf_engine::Parameter<bool> odom_static_;  // odom 이 움직임을 모른다 (손에 든 카메라: odom → base 가 고정 TF) — "odom 이 안 움직였으면 매칭을 건너뛴다" 를 끈다
  srf_engine::Parameter<bool> wall_yaw_lock_;  // 벽 방향으로 방향을 잡는다 (직각 벽이 있는 실내 · 시야가 좁은 센서) — scan_matcher 의 wall_direction
  std::optional<double> wall_reference_;  // 지도의 벽 방향 (rad, mod 90°)
  const ProbabilityGrid* wall_reference_grid_ = nullptr;  // 그 기준을 구한 지도 (바뀌면 다시 구한다)
  std::size_t wall_locks_ = 0;  // 벽 방향으로 잡은 횟수  // 센서에서 1 m 멀어질 때마다 points_min_height 를 이만큼 올린다 (센서 자세 오차로 뜬 먼 바닥을 벽으로 안 본다)
  srf_engine::Parameter<double> resolution_;
  srf_engine::Parameter<double> map_publish_period_sec_;
  srf_engine::Parameter<double> tf_publish_period_sec_;
  srf_engine::Parameter<double> linear_search_window_;
  srf_engine::Parameter<double> angular_search_window_;
  srf_engine::Parameter<double> min_score_;
  srf_engine::Parameter<double> motion_filter_max_distance_;
  srf_engine::Parameter<double> motion_filter_max_angle_;
  srf_engine::Parameter<double> tf_smoothing_;
  srf_engine::Parameter<std::int64_t> num_matching_points_;
  srf_engine::Parameter<std::int64_t> match_every_;
  srf_engine::Parameter<std::string> mode_;

  // 상태
  mutable std::mutex mutex_;
  std::string mode_str_;  // ""로 시작해 첫 set_mode에서 slam_status를 반드시 발행한다
  std::unique_ptr<ProbabilityGrid> grid_;
  std::unique_ptr<ProbabilityGrid> outline_grid_;  // 내는 지도: 방향마다 가장 가까운 점만 (points_angle_increment > 0 인 mapping 만, 없으면 grid_ 를 낸다). 맞추기 · loop 는 모든 점의 grid_ 로
  std::optional<srf_engine::msgs::OccupancyGrid> external_map_;
  Pose2 map_to_odom_{0.0, 0.0, 0.0};
  Pose2 last_inserted_{0.0, 0.0, 0.0};
  Pose2 last_match_odom_{0.0, 0.0, 0.0};
  double last_match_stamp_ = 0.0;
  Pose2 tf_published_{0.0, 0.0, 0.0};
  ScanPoints cloud_in_odom_;  // 마지막 클라우드를 바닥에 내린 점 (odom 좌표 — 스캔 시각의 센서 좌표로는 odom 으로 옮긴다)
  double cloud_stamp_ = -1e9;
  // 그 클라우드의 센서 자리 (odom) — 센서가 높이 구간 안에 있을 때만: 그래야 센서 → 점 사이가 그 구간에서 비었다고 할 수 있다
  // shortcut: 구간 밖 (높이 뜬 드론) 에서 본 클라우드는 빈 칸을 못 그린다, 필요해지면 광선을 구간에 잘라 넣는다
  std::shared_ptr<const VisualFrame> cloud_visual_;  // 이번 구름의 영상 특징점 (영상 loop 일 때만)
  std::vector<SurfaceNormal> cloud_planes_in_odom_;  // 이번 구름의 세로 면 (면 refiner 가 있을 때만)
  std::vector<std::uint8_t> cloud_front_;  // cloud_in_odom_ 점마다 그 방향에서 가장 가까운가 (points_angle_increment, 끄면 빈 목록)
  std::vector<std::uint8_t> cloud_layer_;  // cloud_in_odom_ 점마다 높이 층 (submap 플러그인의 층)
  ScanPoints cloud_floor_in_odom_;  // 마지막 클라우드가 바닥을 본 점 (odom 좌표) — 거기까지 빈 칸
  std::vector<std::optional<std::pair<double, double>>> cloud_origins_in_odom_;  // 센서마다 (카메라 여럿을 합친 구름이면 여럿), 구간 밖 센서는 nullopt
  std::vector<std::size_t> cloud_origin_layers_;                               // 센서마다 든 층
  std::vector<std::uint8_t> cloud_origin_of_, cloud_floor_origin_of_;          // cloud_in_odom_ · cloud_floor_in_odom_ 점마다 센서 번호
  bool has_last_inserted_ = false;
  int no_wall_frames_ = 0;  // 맞출 점이 없던 장이 이어진 수 (mutex_)
  bool has_last_match_ = false;
  bool localized_ = false;
  bool relocalize_ = false;
  double relocalize_next_ = 0.0;  // 넓게 맞추기가 실패했으면 이때 다시 (서 있어도) — 지도 load 직후 한 번 놓치면 영영 안 맞추던 것
  // 다시 맞출 때 탐색 범위 (initialpose 공분산 3σ, 공분산이 없으면 평소 범위 × kRelocalizeScale)
  double relocalize_linear_ = 0.0;
  double relocalize_angular_ = 0.0;
  bool tf_published_valid_ = false;
  bool dirty_ = false;
  std::int64_t scan_index_ = 0;
  int scans_ = 0;
  int rejected_ = 0;
  mutable std::atomic<double> scan_lag_{0.0};
  mutable std::atomic<double> last_scan_arrival_{0.0};
  double own_map_stamp_ = -1.0;
  std::uint32_t own_map_width_ = 0;
  std::uint32_t own_map_height_ = 0;

  // 플러그인 (plugins/plugin.hpp): 자리마다 등록된 것을 켤 때 다 만들어 configure 해 두고 "<slot>.plugin" (시작) · set_plugin 서비스 (실행 중) 가 고른 것을 쓴다 (current 는 mutex_)
  template <class T>
  struct PluginSlot {
    std::string slot;
    std::map<std::string, std::shared_ptr<T>> all;
    std::shared_ptr<T> current;
    std::string current_name;
    srf_engine::Parameter<std::string> parameter;
  };
  template <class T>
  void setup_slot(PluginSlot<T>& slot, const Registry<T>& registry, const std::string& name, const std::string& fallback);
  [[nodiscard]] std::string plugins_json() const;  // list_plugins 서비스의 답
  std::string set_plugin(const std::string& request);  // "자리=이름" → 오류 글 ("" = 됐다)
  PluginSlot<PointSampler> sampler_;
  // 놓쳤을 때 넓게 다시 찾기 (mapping · localization): 잇달아 버린 매칭 수 · 그때 창
  srf_engine::Parameter<std::int64_t> relocalize_after_rejects_;
  srf_engine::Parameter<double> relocalize_linear_window_, relocalize_angular_window_;
  std::int64_t consecutive_rejects_ = 0;  // (mutex_)
  std::size_t lost_relocalizations_ = 0;
  PluginSlot<SubmapLayout> submap_;
  PluginSlot<ScanMatcher> matcher_;
  std::map<std::string, std::shared_ptr<ScanRefiner>> refiners_all_;  // 등록된 refiner 모두 (켤 때 만든다)
  std::vector<std::shared_ptr<ScanRefiner>> refiners_;                // 지금 쓰는 것 (차례대로, mutex_)
  std::vector<std::string> refiner_names_;
  srf_engine::Parameter<std::vector<std::string>> refiner_parameter_;
  std::vector<std::unique_ptr<ProbabilityGrid>> layer_grids_;  // 층이 둘 이상일 때 층마다 전체 지도 (매칭용, mapping 만 — 내는 지도는 grid_) (mutex_)
  PluginSlot<LoopCloser> loop_;
  // loop closure: 지도에 넣을 때마다 그 점을 keyframe 으로 남기고, loop_ 플러그인이 찾아 풀면 2D 지도 · 3D 점을 고친 자세로 다시 그린다.
  //   찾기 · 풀기 · 다시 그리기는 loop_thread_ 에서 (매칭을 세우지 않는다)
  std::vector<Submap> submaps_;  // (mutex_)
  double submap_travel_ = 0.0;   // 지금 묶음에서 지나온 길이 (mutex_)
  // layer 를 주면 그 높이 층만 (층 지도), 없으면 다 (합친 지도)
  static void insert_keyframe(ProbabilityGrid& grid, const Keyframe& frame, const Pose2& pose, double body_radius, std::optional<std::size_t> layer = std::nullopt, bool front_only = false);
  void loop_worker();
  bool try_close_loop(std::size_t keyframe, std::uint64_t generation);
  void publish_status();
  srf_engine::Parameter<double> submap_length_;  // m: 묶음 하나의 길이 (0 = keyframe 마다)
  srf_engine::Parameter<bool> loop_synchronous_;  // loop.synchronous: loop 찾기를 매칭 스레드에서 바로 (결정적 재생 · 벤치용, 기본 false = loop_thread_)
  std::vector<std::shared_ptr<const Keyframe>> keyframes_;  // (mutex_)
  std::vector<Pose2> keyframe_poses_;                       // map (mutex_)
  std::vector<PoseGraphEdge> loop_edges_;                   // 받아들인 loop (mutex_)
  std::uint64_t keyframe_generation_ = 0;                   // 새 지도마다 늘린다 — 일하는 사이 지도가 바뀌면 결과를 버린다 (mutex_)
  double loop_tried_ = -1e9;                                // (mutex_)
  std::size_t loop_rejected_ = 0;                           // (mutex_)
  std::size_t loop_closures_ = 0;                           // (mutex_)
  std::size_t clouds_ = 0, clouds_without_pose_ = 0, loop_attempts_ = 0;  // (mutex_)
  std::size_t reported_lost_ = 0;                           // 지난 진단까지 버린 수 (publish_status 만)
  mutable std::mutex loop_mutex_;
  std::condition_variable loop_cv_;
  std::deque<std::pair<std::size_t, std::uint64_t>> loop_waiting_;  // 찾을 keyframe 과 그 지도의 keyframe_generation_, 오래된 것부터 (loop_mutex_)
  std::size_t loop_dropped_ = 0;  // (loop_mutex_)
  bool loop_stop_ = false;        // (loop_mutex_)
  std::thread loop_thread_;

  srf_tf::Buffer buffer_;
  std::unique_ptr<srf_tf::TransformListener> listener_;
  srf_tf::TransformBroadcaster broadcaster_;
  srf_engine::Timer map_timer_;  // 주기를 바꾸면 다시 만든다
  srf_engine::Timer tf_timer_;
};

}  // namespace srf_cartographer
