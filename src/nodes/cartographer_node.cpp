#include "srf_cartographer/nodes/cartographer_node.hpp"

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <numbers>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

#include "srf_engine/math.hpp"
#include "srf_engine/qos.hpp"
#include "srf_tf/tf_topics.hpp"

namespace srf_cartographer {

using namespace srf_engine;

namespace {

constexpr double kDegreesToRadians = std::numbers::pi / 180.0;
constexpr double kMatchMinLinear = 0.01;  // m: 이만큼도 안 움직였으면 스캔 매칭을 건너뛴다
constexpr double kMatchMinAngular = 0.5 * kDegreesToRadians;
constexpr double kRelocalizeScale = 5.0;  // 지도 load/initialpose 뒤 첫 매칭은 탐색 범위를 이만큼 넓힌다
constexpr double kPointsMaxAge = 0.5;  // s: 스캔 시각과 이보다 벌어진 클라우드는 안 섞는다
constexpr double kScanGone = 1.0;  // s: 스캔이 이만큼 안 오면 클라우드만으로 매칭한다

// from 에서 wanted 개쯤을 고르게 골라 out 뒤에 붙인다
void sample(const ScanPoints& from, std::size_t wanted, ScanPoints& out) {
  const std::size_t step = std::max<std::size_t>(1, from.size() / wanted);
  for (std::size_t index = 0; index < from.size(); index += step) {
    out.push_back(from[index]);
  }
}

}  // namespace

CartographerNode::CartographerNode(Context& context, std::string name, std::map<std::string, ParamValue> parameters)
    : Node(context, std::move(name), std::move(parameters)), buffer_(60.0), broadcaster_(*this) {
  const auto positive = [](const double& value) { return value > 0.0; };
  const auto nonnegative = [](const double& value) { return value >= 0.0; };
  map_frame_ = declare_parameter<std::string>("map_frame", std::string("map"));
  odom_frame_ = declare_parameter<std::string>("odom_frame", std::string("odom"));
  tracking_frame_ = declare_parameter<std::string>("tracking_frame", std::string("base_footprint"));
  scan_topic_ = declare_parameter<std::string>("scan_topic", std::string("scan"), msgs::rcl_interfaces::ParameterDescriptor{.read_only = true});  // 켤 때 구독을 정해 읽기 전용
  // 클라우드 입력 ("" = 안 쓴다): 이 높이 (odom z) 사이의 점만 바닥에 내려 쓴다 — 아래는 바닥 (카메라 자세 오차로 몇 cm 뜬다), 위는 로봇이 밑으로 지나가는 것
  points_topic_ = declare_parameter<std::string>("points_topic", std::string(POINTS_TOPIC_NAME), msgs::rcl_interfaces::ParameterDescriptor{.read_only = true});
  points_min_height_ = declare_parameter<double>("points_min_height", 0.05);
  points_max_height_ = declare_parameter<double>("points_max_height", 0.5);
  // 셀 크기: 쌓고 있는 지도는 그대로 두고, 바꾸면 다음 새 지도부터 (원래 동작)
  resolution_ = declare_parameter<double>("resolution", 0.05, positive);  // 바꾸면 다음 새 지도 (mapping 으로 · 초기화 · 지도 읽기) 부터
  map_publish_period_sec_ = declare_parameter<double>("map_publish_period_sec", 1.0, positive, [this](const double& period) {
    map_timer_.cancel();  // 서비스로 바꾸면 그 주기로 다시
    map_timer_ = create_timer(period, [this] { publish_map(); });
  });
  tf_publish_period_sec_ = declare_parameter<double>("tf_publish_period_sec", 0.05, positive, [this](const double& period) {
    tf_timer_.cancel();
    tf_timer_ = create_timer(period, [this] { publish_tf(); });
  });
  linear_search_window_ = declare_parameter<double>("linear_search_window", 0.1, positive);
  angular_search_window_ = declare_parameter<double>("angular_search_window", 6.0 * kDegreesToRadians, positive);
  translation_delta_cost_weight_ = declare_parameter<double>("translation_delta_cost_weight", 0.0, nonnegative);
  rotation_delta_cost_weight_ = declare_parameter<double>("rotation_delta_cost_weight", 0.0, nonnegative);
  min_score_ = declare_parameter<double>("min_score", 0.55,
                                         [](const double& value) { return value >= 0.0 && value <= 1.0; });
  motion_filter_max_distance_ = declare_parameter<double>("motion_filter_max_distance", 0.05, positive);
  motion_filter_max_angle_ = declare_parameter<double>("motion_filter_max_angle", 3.0 * kDegreesToRadians, positive);
  num_matching_points_ = declare_parameter("num_matching_points", 60,
                                           [](const std::int64_t& value) { return value > 0; });
  match_every_ = declare_parameter("match_every", 1, [](const std::int64_t& value) { return value >= 1; });
  tf_smoothing_ = declare_parameter<double>("tf_smoothing", 0.0,
                                            [](const double& value) { return value >= 0.0 && value < 1.0; });

  grid_ = std::make_unique<ProbabilityGrid>(resolution_.value());
  listener_ = std::make_unique<srf_tf::TransformListener>(buffer_, *this);
  if (scan_topic_.value().empty() && points_topic_.value().empty()) {
    throw std::invalid_argument("Cartographer: scan_topic 과 points_topic 이 둘 다 비었다 — 입력이 하나는 있어야 한다");
  }
  if (!scan_topic_.value().empty()) {
    subscribe<msgs::LaserScan>(scan_topic_.value(), [this](const msgs::LaserScan& scan) { on_scan(scan); });
  }
  if (!points_topic_.value().empty()) {
    subscribe<msgs::PointCloud2>(
        points_topic_.value(), [this](const msgs::PointCloud2& cloud) { on_points(cloud); }, QOS_SENSOR_DATA);
  }
  subscribe<msgs::OccupancyGrid>(
      "map", [this](const msgs::OccupancyGrid& map) { on_map(map); }, QOS_LATCHED);
  subscribe<msgs::PoseWithCovarianceStamped>(
      "initialpose", [this](const msgs::PoseWithCovarianceStamped& message) { on_initial_pose(message); });
  map_timer_ = create_timer(map_publish_period_sec_.value(), [this] { publish_map(); });
  tf_timer_ = create_timer(tf_publish_period_sec_.value(), [this] { publish_tf(); });
  mode_ = declare_parameter<std::string>(
      "mode", std::string("mapping"),
      [](const std::string& value) { return value == "idle" || value == "mapping" || value == "localization"; },
      [this](const std::string& value) { set_mode(value); });
  set_mode(mode_.value());
  logger().info("Cartographer: map=%s odom=%s scan=%s points=%s resolution=%.2f",
                map_frame_.value().c_str(), odom_frame_.value().c_str(), scan_topic_.value().c_str(),
                points_topic_.value().c_str(), resolution_.value());
}

std::string CartographerNode::mode() const {
  std::lock_guard<std::mutex> lock(mutex_);
  return mode_str_;
}

CartographerNode::~CartographerNode() {
  shutdown();  // 타이머·구독 콜백이 멤버를 만지기 전에 멈춘다
}

int CartographerNode::scans() const {
  std::lock_guard<std::mutex> lock(mutex_);
  return scans_;
}

int CartographerNode::rejected() const {
  std::lock_guard<std::mutex> lock(mutex_);
  return rejected_;
}

bool CartographerNode::localized() const {
  std::lock_guard<std::mutex> lock(mutex_);
  return localized_;
}

std::size_t CartographerNode::map_cells() const {
  std::lock_guard<std::mutex> lock(mutex_);
  return grid_ ? grid_->size() : 0;
}

Pose2 CartographerNode::map_to_odom() const {
  std::lock_guard<std::mutex> lock(mutex_);
  return map_to_odom_;
}

std::string CartographerNode::slam_status() const {
  std::lock_guard<std::mutex> lock(mutex_);
  return mode_str_;
}

void CartographerNode::set_mode(const std::string& mode) {
  {
    std::lock_guard<std::mutex> lock(mutex_);
    if (mode == mode_str_) {
      return;
    }
    mode_str_ = mode;
    has_last_inserted_ = false;
    tf_published_valid_ = false;
    dirty_ = false;
    if (mode == "mapping") {
      grid_ = std::make_unique<ProbabilityGrid>(resolution_.value());
      // 새 지도는 출발점 기준으로 다시 만든다.
      map_to_odom_ = {0.0, 0.0, 0.0};
      localized_ = false;
      has_last_match_ = false;
      relocalize_ = true;
      relocalize_linear_ = relocalize_angular_ = 0.0;  // 출발 위치를 모른다 → 넓게
    } else if (mode == "localization") {
      grid_ = external_map_ ? std::make_unique<ProbabilityGrid>(
                                  ProbabilityGrid::from_message(*external_map_))
                            : std::make_unique<ProbabilityGrid>(resolution_.value());
      // 지도 원점 = 저장 당시 출발점이라는 가정으로 재출발하고, 첫 매칭은 넓게 찾는다.
      // (2D Pose를 주지 않아도 몇 스캔 안에 붙게 하기 위함)
      map_to_odom_ = {0.0, 0.0, 0.0};
      localized_ = false;
      has_last_match_ = false;
      relocalize_ = true;
      relocalize_linear_ = relocalize_angular_ = 0.0;  // 출발 위치를 모른다 → 넓게
    }
  }
  logger().info("Cartographer mode: %s", mode.c_str());
  publish("slam_status", msgs::String{mode}, QOS_LATCHED);
}

void CartographerNode::on_scan(const msgs::LaserScan& scan) {
  scan_lag_.store(std::max(0.0, now() - scan.header.stamp), std::memory_order_relaxed);
  last_scan_arrival_.store(now(), std::memory_order_relaxed);
  ScanPoints points;
  points.reserve(scan.ranges.size());
  for (std::size_t index = 0; index < scan.ranges.size(); ++index) {
    const double range = static_cast<double>(scan.ranges[index]);
    if (!std::isfinite(range) || range < scan.range_min || range > scan.range_max) {
      continue;
    }
    const double angle = scan.angle_min + static_cast<double>(index) * scan.angle_increment;
    points.emplace_back(range * std::cos(angle), range * std::sin(angle));
  }
  update(scan.header.stamp, scan.header.frame_id, points);
}

void CartographerNode::on_points(const msgs::PointCloud2& cloud) {
  {
    std::lock_guard<std::mutex> lock(mutex_);
    if (mode_str_ == "idle") {
      return;
    }
  }
  const auto odom_from_cloud = odom_from(cloud.header.frame_id, cloud.header.stamp);
  if (!odom_from_cloud) {
    return;
  }
  auto projected = project(cloud, *odom_from_cloud, points_min_height_.value(), points_max_height_.value(), resolution_.value());
  {
    std::lock_guard<std::mutex> lock(mutex_);
    if (cloud_stamp_ < 0.0) {  // 첫 장: 클라우드가 실제로 들어오는지 · 높이 구간에 얼마나 남는지 한 번 알린다
      logger().info("Cartographer: points 첫 장 (%s) — %u 점 → 높이 %.2f ~ %.2f m 의 %zu 칸", cloud.header.frame_id.c_str(),
                    cloud.width * cloud.height, points_min_height_.value(), points_max_height_.value(), projected.size());
    }
    cloud_in_odom_ = std::move(projected);
    const auto& at = odom_from_cloud->translation;
    cloud_origin_in_odom_ = at.z >= points_min_height_.value() && at.z <= points_max_height_.value() ? std::optional(std::pair(at.x, at.y)) : std::nullopt;
    cloud_stamp_ = cloud.header.stamp;
  }
  if (now() - last_scan_arrival_.load(std::memory_order_relaxed) > kScanGone) {
    update(cloud.header.stamp, tracking_frame_.value(), {});  // 라이다가 없다: 클라우드 점만으로
  }
}

std::optional<msgs::Transform> CartographerNode::odom_from(const std::string& frame, double stamp) {
  try {
    return buffer_.lookup_transform(odom_frame_.value(), frame, stamp).transform;
  } catch (const srf_tf::TransformException&) {
    try {  // 스캔이 TF보다 먼저 왔다: 최신 TF로 (버리면 바퀴가 헛돌 때 스캔이 연달아 빠져 위치를 놓친다)
      return buffer_.lookup_transform(odom_frame_.value(), frame).transform;
    } catch (const srf_tf::TransformException&) {
      return std::nullopt;
    }
  }
}

void CartographerNode::update(double stamp, const std::string& frame, const ScanPoints& points) {
  std::string mode;
  {
    std::lock_guard<std::mutex> lock(mutex_);
    if (mode_str_ == "idle") {
      return;
    }
    ++scan_index_;
    const std::int64_t every = std::max<std::int64_t>(1, match_every_.value());
    if (scan_index_ % every != 0) {
      return;
    }
    mode = mode_str_;
  }

  const auto transform = odom_from(frame, stamp);
  if (!transform) {
    return;
  }
  const Pose2 sensor_in_odom{transform->translation.x, transform->translation.y, math::yaw_of(transform->rotation)};

  ScanPoints extra;  // 클라우드 점을 이 센서 좌표로 (그 사이 움직인 만큼은 odom 이 맞춘다)
  ScanPoints extra_origin;  // 클라우드 센서 자리 (같은 좌표, 0 또는 1 개)
  {
    std::lock_guard<std::mutex> lock(mutex_);
    if ((mode == "localization" || mode == "mapping") && localized_ && has_last_match_ && !relocalize_ &&
        std::hypot(sensor_in_odom[0] - last_match_odom_[0], sensor_in_odom[1] - last_match_odom_[1]) <
            kMatchMinLinear &&
        std::abs(wrap_angle(sensor_in_odom[2] - last_match_odom_[2])) < kMatchMinAngular) {
      return;  // 서 있는 동안은 지난 보정을 그대로 쓴다 (매핑도 지도가 안 변한다: CPU/거절 방지)
    }
    if (std::abs(stamp - cloud_stamp_) < kPointsMaxAge) {
      const double c = std::cos(sensor_in_odom[2]);
      const double s = std::sin(sensor_in_odom[2]);
      extra.reserve(cloud_in_odom_.size());
      const auto local = [&](double x, double y) {
        const double dx = x - sensor_in_odom[0];
        const double dy = y - sensor_in_odom[1];
        return std::pair(c * dx + s * dy, -s * dx + c * dy);
      };
      for (const auto& [x, y] : cloud_in_odom_) extra.push_back(local(x, y));
      if (cloud_origin_in_odom_) extra_origin.push_back(local(cloud_origin_in_odom_->first, cloud_origin_in_odom_->second));
    }
    if (points.size() + extra.size() < 10) {
      return;
    }
    last_match_odom_ = sensor_in_odom;
    has_last_match_ = true;
  }

  {
    std::lock_guard<std::mutex> lock(mutex_);
    if (!grid_) {
      return;
    }
    Pose2 pose = compose(map_to_odom_, sensor_in_odom);
    if (!grid_->empty()) {
      const std::size_t wanted = static_cast<std::size_t>(std::max<std::int64_t>(1, num_matching_points_.value()));
      ScanPoints sampled;
      sample(points, wanted, sampled);
      // 클라우드는 시야가 좁고 촘촘하다 — 스캔과 같이 쓸 때는 절반만 (한쪽 벽의 점이 매칭을 끌고 가지 않게)
      sample(extra, points.empty() ? wanted : std::max<std::size_t>(1, wanted / 2), sampled);
      double linear = linear_search_window_.value(), angular = angular_search_window_.value();
      if (relocalize_) {
        linear = relocalize_linear_ > 0.0 ? relocalize_linear_ : linear * kRelocalizeScale;
        angular = relocalize_angular_ > 0.0 ? relocalize_angular_ : angular * kRelocalizeScale;
      }
      relocalize_ = false;
      const auto [found, value] = match(*grid_, sampled, pose, linear, angular,
                                                      translation_delta_cost_weight_.value(),
                                                      rotation_delta_cost_weight_.value());
      if (value >= min_score_.value()) {
        pose = found;
      } else {
        ++rejected_;
      }
    } else if (mode == "localization") {
      return;  // 지도가 아직 없다
    }

    map_to_odom_ = compose(pose, inverse(sensor_in_odom));
    ++scans_;
    localized_ = true;
    if (mode == "mapping" && moved(pose)) {
      const double c = std::cos(pose[2]);
      const double s = std::sin(pose[2]);
      const auto in_map = [&](const ScanPoints& from) {
        std::vector<std::pair<double, double>> hits;
        hits.reserve(from.size());
        for (const auto& [px, py] : from) {
          hits.emplace_back(pose[0] + c * px - s * py, pose[1] + s * px + c * py);
        }
        return hits;
      };
      const auto origin = in_map(extra_origin);
      grid_->insert_points(in_map(extra), origin.empty() ? std::nullopt : std::optional(origin[0]));
      grid_->insert({pose[0], pose[1]}, in_map(points));
      last_inserted_ = pose;
      has_last_inserted_ = true;
      dirty_ = true;
    }
  }
}

void CartographerNode::on_map(const msgs::OccupancyGrid& map) {
  std::lock_guard<std::mutex> lock(mutex_);
  if (std::abs(map.header.stamp - own_map_stamp_) < 1e-9 && map.info.width == own_map_width_ &&
      map.info.height == own_map_height_) {
    return;  // 내가 낸 지도가 map 토픽으로 되돌아온 것
  }
  external_map_ = map;
  if (mode_str_ == "localization") {
    grid_ = std::make_unique<ProbabilityGrid>(ProbabilityGrid::from_message(map));
    has_last_inserted_ = false;
  }
}

void CartographerNode::on_initial_pose(const msgs::PoseWithCovarianceStamped& message) {
  if (message.header.frame_id != map_frame_.value()) {
    logger().warn("/initialpose는 %s 좌표계여야 한다: %s", map_frame_.value().c_str(),
                  message.header.frame_id.c_str());
    return;
  }
  msgs::TransformStamped transform;
  try {
    transform = buffer_.lookup_transform(odom_frame_.value(), tracking_frame_.value());
  } catch (const srf_tf::TransformException&) {
    logger().warn("%s -> %s TF가 아직 없어 /initialpose를 쓸 수 없다", odom_frame_.value().c_str(),
                  tracking_frame_.value().c_str());
    return;
  }
  const Pose2 base_in_odom{transform.transform.translation.x, transform.transform.translation.y,
                                         math::yaw_of(transform.transform.rotation)};
  const Pose2 base_in_map{message.pose.pose.position.x, message.pose.pose.position.y,
                                        math::yaw_of(message.pose.pose.orientation)};
  {
    std::lock_guard<std::mutex> lock(mutex_);
    map_to_odom_ = compose(base_in_map, inverse(base_in_odom));
    relocalize_ = true;
    // 공분산이 있으면 그만큼만 찾는다 (3σ, 평소 범위보다 좁히지는 않는다). 없으면(0) 넓게 — 화면에서 대충 찍은 위치
    const double sigma_xy = std::sqrt(std::max(message.pose.covariance[0], message.pose.covariance[7]));
    const double sigma_yaw = std::sqrt(message.pose.covariance[35]);
    relocalize_linear_ = sigma_xy > 0.0 ? std::max(linear_search_window_.value(), 3.0 * sigma_xy) : 0.0;
    relocalize_angular_ = sigma_yaw > 0.0 ? std::max(angular_search_window_.value(), 3.0 * sigma_yaw) : 0.0;
    localized_ = true;
    has_last_inserted_ = false;
    tf_published_valid_ = false;
  }
  logger().info("initialpose: (%.2f, %.2f, %.0fdeg) 탐색 ±%.2f m ±%.0fdeg", base_in_map[0], base_in_map[1],
                base_in_map[2] / kDegreesToRadians,
                relocalize_linear_ > 0.0 ? relocalize_linear_ : linear_search_window_.value() * kRelocalizeScale,
                (relocalize_angular_ > 0.0 ? relocalize_angular_ : angular_search_window_.value() * kRelocalizeScale) /
                    kDegreesToRadians);
}

void CartographerNode::publish_map() {
  msgs::OccupancyGrid message;
  {
    std::lock_guard<std::mutex> lock(mutex_);
    if (!dirty_ || mode_str_ != "mapping" || !grid_) {
      return;
    }
    dirty_ = false;
    message = grid_->to_message(msgs::Header{now(), map_frame_.value()});
    own_map_stamp_ = message.header.stamp;
    own_map_width_ = message.info.width;
    own_map_height_ = message.info.height;
  }
  const std::uint32_t width = message.info.width;
  const std::uint32_t height = message.info.height;
  publish("map", std::move(message), QOS_LATCHED);
  logger().info("지도 발행: %ux%u", width, height);
}

void CartographerNode::publish_tf() {
  Pose2 pose;
  {
    std::lock_guard<std::mutex> lock(mutex_);
    if (mode_str_ == "idle" || !localized_) {
      return;
    }
    const Pose2 target = map_to_odom_;
    const double blend = tf_smoothing_.value();
    if (!tf_published_valid_ || blend <= 0.0) {
      pose = target;
    } else {
      const double delta = wrap_angle(target[2] - tf_published_[2]);
      pose = {tf_published_[0] + blend * (target[0] - tf_published_[0]),
              tf_published_[1] + blend * (target[1] - tf_published_[1]),
              wrap_angle(tf_published_[2] + blend * delta)};
    }
    tf_published_ = pose;
    tf_published_valid_ = true;
  }
  msgs::TransformStamped transform;
  transform.header.stamp = now();
  transform.header.frame_id = map_frame_.value();
  transform.child_frame_id = odom_frame_.value();
  transform.transform.translation = {pose[0], pose[1], 0.0};
  transform.transform.rotation = math::from_yaw(pose[2]);
  broadcaster_.send_transform(transform);
}

bool CartographerNode::moved(const Pose2& pose) const {
  if (!has_last_inserted_) {
    return true;
  }
  const double turn = std::abs(wrap_angle(pose[2] - last_inserted_[2]));
  return std::hypot(pose[0] - last_inserted_[0], pose[1] - last_inserted_[1]) >=
             motion_filter_max_distance_.value() ||
         turn >= motion_filter_max_angle_.value();
}

}  // namespace srf_cartographer
