#pragma once

#include <atomic>
#include <cstdint>
#include <map>
#include <memory>
#include <mutex>
#include <optional>
#include <string>

#include "srf_cartographer/probability_grid.hpp"
#include "srf_cartographer/scan_matcher.hpp"
#include "srf_engine/msgs.hpp"
#include "srf_engine/node.hpp"
#include "srf_tf/buffer.hpp"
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
                        std::map<std::string, srf_engine::ParamValue> parameters = {});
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
  // 매칭 · 지도 넣기: points 는 frame (stamp 의 자세) 좌표의 스캔 점. 그 시각 가까이 온 클라우드 점을 보탠다
  void update(double stamp, const std::string& frame, const ScanPoints& points);
  [[nodiscard]] std::optional<srf_engine::msgs::Transform> odom_from(const std::string& frame, double stamp);
  void on_map(const srf_engine::msgs::OccupancyGrid& map);
  void on_initial_pose(const srf_engine::msgs::PoseWithCovarianceStamped& message);
  void publish_map();
  void publish_tf();
  void set_mode(const std::string& mode);
  [[nodiscard]] bool moved(const Pose2& pose) const;  // mutex를 잡은 채로 부른다

  // 파라미터
  srf_engine::Parameter<std::string> map_frame_;
  srf_engine::Parameter<std::string> odom_frame_;
  srf_engine::Parameter<std::string> tracking_frame_;
  srf_engine::Parameter<std::string> scan_topic_;
  srf_engine::Parameter<std::string> points_topic_;
  srf_engine::Parameter<double> points_min_height_;
  srf_engine::Parameter<double> points_max_height_;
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
  std::optional<srf_engine::msgs::OccupancyGrid> external_map_;
  Pose2 map_to_odom_{0.0, 0.0, 0.0};
  Pose2 last_inserted_{0.0, 0.0, 0.0};
  Pose2 last_match_odom_{0.0, 0.0, 0.0};
  Pose2 tf_published_{0.0, 0.0, 0.0};
  ScanPoints cloud_in_odom_;  // 마지막 클라우드를 바닥에 내린 점 (odom 좌표 — 스캔 시각의 센서 좌표로는 odom 으로 옮긴다)
  double cloud_stamp_ = -1e9;
  // 그 클라우드의 센서 자리 (odom) — 센서가 높이 구간 안에 있을 때만: 그래야 센서 → 점 사이가 그 구간에서 비었다고 할 수 있다
  // shortcut: 구간 밖 (높이 뜬 드론) 에서 본 클라우드는 빈 칸을 못 그린다, 필요해지면 광선을 구간에 잘라 넣는다
  std::optional<std::pair<double, double>> cloud_origin_in_odom_;
  bool has_last_inserted_ = false;
  bool has_last_match_ = false;
  bool localized_ = false;
  srf_engine::Parameter<double> translation_delta_cost_weight_;  // 예상 위치에서 벗어난 만큼 점수 깎기 (0 = 없음)
  srf_engine::Parameter<double> rotation_delta_cost_weight_;
  bool relocalize_ = false;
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

  srf_tf::Buffer buffer_;
  std::unique_ptr<srf_tf::TransformListener> listener_;
  srf_tf::TransformBroadcaster broadcaster_;
  srf_engine::Timer map_timer_;  // 주기를 바꾸면 다시 만든다
  srf_engine::Timer tf_timer_;
};

}  // namespace srf_cartographer
