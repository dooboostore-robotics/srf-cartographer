#include "srf_cartographer/nodes/cartographer_node.hpp"
#include "srf_engine/urdf.hpp"
#include "srf_engine/cloud_io.hpp"

#include <unordered_set>
#include <filesystem>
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
constexpr double kVisualPeriod = 0.09;  // s: 영상은 이 간격으로만 본다 (초당 10 장쯤)
constexpr double kSurfaceWall = 0.65;  // 지도를 저장할 때 벽으로 적는 기준 (map_saver occupied_thresh) 과 같게
constexpr double kSurfacePeriod = 2.0;  // s: 3D 지도는 이 간격으로만 낸다 (수만 점 — viz 로 가는 망). 저장은 마지막으로 낸 것 (최대 이만큼 늦다)
constexpr std::size_t kVisualLandmarks = 400;  // 저장해 두는 기준 장 수 (한 장 ≈ 10 KB)
constexpr double kVisualFresh = 1.0;  // s: 이 안에 영상으로 움직임을 구했으면 자세 예상을 믿고 매칭은 좁게 본다
constexpr double kVisualLinear = 0.05;  // m
constexpr double kVisualAngular = 2.0 * 3.14159265358979323846 / 180.0;
constexpr double kWallYawSharp = 0.6;  // 벽 방향의 뾰족함이 이보다 낮으면 (벽이 잘 안 보인다 · 방향이 여럿) 안 쓴다
constexpr double kWallYawGate = 8.0 * 3.14159265358979323846 / 180.0;  // 예상 방향과 이보다 다르면 안 쓴다
constexpr double kWallYawRefine = 1.5 * 3.14159265358979323846 / 180.0;  // 벽 방향으로 잡은 뒤 매칭이 돌려 보는 폭
constexpr double kScanGone = 1.0;  // s: 스캔이 이만큼 안 오면 클라우드만으로 매칭한다
const std::array<double, 3> kSubmapSigma{0.01, 0.01, 0.2 * 3.14159265358979323846 / 180.0};  // 묶음 ↔ 그 안 keyframe (넣을 때 맞춘 것)
constexpr double kLoopPeriod = 1.0;
constexpr double kRelocalizeRetry = 1.0;  // s  // s: loop 찾기는 이 간격으로만
constexpr double kLoopLinearWindow = 0.6;  // m: loop 를 찾을 때 지금 자세 둘레로 넓게 본다 (쌓인 밀림)
constexpr double kLoopAngularWindow = 20.0 * 3.14159265358979323846 / 180.0;
constexpr double kLoopSubmapRadius = 2.5;  // m: 찾은 마디 둘레 이만큼의 옛 keyframe 으로 작은 지도를 만든다
constexpr double kLoopQueryTravel = 1.0;  // m: 최근 이만큼 지나온 keyframe 의 점을 같이 맞춘다 (좁은 시야)
constexpr double kLoopRepeatTravel = 1.0;  // m: loop 를 닫은 뒤 이만큼 더 가야 다시 닫는다 (다시 그리기가 무겁다)
constexpr double kLoopMinSpread = 0.1;  // m: 맞출 점이 이보다 얇은 띠 (한 직선) 면 loop 로 안 쓴다
constexpr double kLoopDriftBase = 0.1, kLoopDriftPerMeter = 0.05;  // 한 번에 옮길 수 있는 양 = base + 고리 길이 × per meter
constexpr double kLoopDriftBaseAngle = 2.0 * 3.14159265358979323846 / 180.0, kLoopDriftAnglePerMeter = 1.0 * 3.14159265358979323846 / 180.0;
constexpr double kLoopGateLinear = 0.15, kLoopGateAngular = 5.0 * 3.14159265358979323846 / 180.0;  // 풀고 나서도 이보다 어긋난 loop 는 틀린 것
const std::array<double, 3> kChainSigma{0.02, 0.02, 0.5 * 3.14159265358979323846 / 180.0};  // 이웃 keyframe 사이 (매칭으로 잰 것)
const std::array<double, 3> kLoopSigma{0.05, 0.05, 2.0 * 3.14159265358979323846 / 180.0};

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
  map_surface_topic_ = declare_parameter<std::string>("map_surface_topic", std::string(), msgs::rcl_interfaces::ParameterDescriptor{.read_only = true});
  map_surface_resolution_ = declare_parameter<double>("map_surface_resolution", 0.02, positive);
  map_surface_save_resolution_ = declare_parameter<double>("map_surface_save_resolution", 0.005, positive);
  points_floor_slope_ = declare_parameter<double>("points_floor_slope", 0.0, [](const double& v) { return v >= 0.0 && v < 1.0; });
  body_clear_radius_ = declare_parameter<double>("body_clear_radius", 0.0, [](const double& v) { return v >= 0.0 && v < 2.0; });
  wall_yaw_lock_ = declare_parameter<bool>("wall_yaw_lock", false);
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
  loop_closure_ = declare_parameter<bool>("loop_closure", true);
  loop_min_score_ = declare_parameter<double>("loop_min_score", 0.65, [](const double& v) { return v > 0.0 && v < 1.0; });
  loop_search_radius_ = declare_parameter<double>("loop_search_radius", 1.0, positive);
  loop_min_travel_ = declare_parameter<double>("loop_min_travel", 3.0, positive);
  submap_length_ = declare_parameter<double>("submap_length", 1.0, nonnegative);  // 시뮬 비교 (2026-12-18): 0 (RTAB-Map 식) · 0.5 · 1 · 2 m 중 1 m 가 세 조건 모두 고르다
  motion_filter_max_angle_ = declare_parameter<double>("motion_filter_max_angle", 3.0 * kDegreesToRadians, positive);
  num_matching_points_ = declare_parameter("num_matching_points", 60,
                                           [](const std::int64_t& value) { return value > 0; });
  odom_static_ = declare_parameter<bool>("odom_static", false);
  // 서 있어도 이 초마다 한 번 지도에 다시 맞춘다 (좁은 창이라 싸다 · 처음 위치가 조금 틀렸으면 서서도 고쳐진다). 0 = 움직일 때만
  stationary_match_period_ = declare_parameter<double>("stationary_match_period", 4.0, [](const double& v) { return v >= 0.0; });
  match_every_ = declare_parameter("match_every", 1, [](const std::int64_t& value) { return value >= 1; });
  tf_smoothing_ = declare_parameter<double>("tf_smoothing", 0.0,
                                            [](const double& value) { return value >= 0.0 && value < 1.0; });

  grid_ = std::make_unique<ProbabilityGrid>(resolution_.value());
  listener_ = std::make_unique<srf_tf::TransformListener>(buffer_, *this);
  points_min_range_ = declare_parameter<double>("points_min_range", 0.0, [](double value) { return value >= 0.0; });
  points_max_range_ = declare_parameter<double>("points_max_range", 0.0, [](double value) { return value >= 0.0; });
  points_exclude_boxes_ = declare_parameter<std::string>("points_exclude_boxes", std::string(), [](const std::string& value) { return parse_exclude_boxes(value).has_value(); });
  // 자기 몸 거르기 (URDF 충돌 모양): padding 0 = 끈다. package_path 는 메시 (package://) 를 찾는 폴더
  points_self_filter_padding_ = declare_parameter<double>("points_self_filter_padding", 0.0, [](double value) { return value >= 0.0 && value < 0.5; });
  package_path_ = declare_parameter<std::string>("package_path", std::string(), srf_engine::msgs::rcl_interfaces::ParameterDescriptor{.read_only = true});
  visual_topic_ = declare_parameter<std::string>("visual_topic", std::string(), srf_engine::msgs::rcl_interfaces::ParameterDescriptor{.read_only = true});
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
  if (!points_topic_.value().empty() || !visual_topic_.value().empty()) {
    subscribe<msgs::String>(
        srf_engine::ROBOT_DESCRIPTION_TOPIC_NAME,
        [this](const msgs::String& description) {
          try {
            std::string warnings;
            auto shapes = std::make_shared<const std::vector<srf_tf::BodyShape>>(srf_tf::body_shapes(srf_engine::parse_urdf(description.data), package_path_.value(), warnings));
            if (!warnings.empty()) logger().warn("Cartographer: 자기 몸 모양: %s", warnings.c_str());
            logger().info("Cartographer: 자기 몸 모양 %zu 개 (robot_description) — points_self_filter_padding %.3f m%s", shapes->size(), points_self_filter_padding_.value(),
                          points_self_filter_padding_.value() > 0.0 ? "" : " (0 = 안 거른다)");
            std::lock_guard<std::mutex> lock(mutex_);
            body_ = std::move(shapes);
          } catch (const std::exception& error) {
            logger().warn("Cartographer: robot_description: %s", error.what());
          }
        },
        QOS_LATCHED);
  }
  // 지도 저장 · 불러오기 때 map_catalog 가 부른다 (ROS 2 cartographer 의 write_state 와 같은 자리): 영상 랜드마크를 지도 폴더의 파일로
  create_service<msgs::String, msgs::Bool>(this->name() + "/write_state", [this](const msgs::String& request) {
    // 3D 지도 원본 (request.data 는 지도 폴더의 slam_state.bin — 같은 폴더의 surface.ply 를 덮는다). 위치 잡기 중에는 쌓은 것이 없어 건드리지 않는다
    msgs::PointCloud2 full;
    {
      std::lock_guard<std::mutex> lock(mutex_);
      if (mode_str_ == "mapping" && !surface_.empty()) full = surface_cloud(map_surface_save_resolution_.value());  // 위치 잡기의 surface_ 는 지금 한 장뿐 — 지도의 surface.ply 를 덮지 않는다
    }
    if (full.width > 0) {
      const auto path = (std::filesystem::path(request.data).parent_path() / "surface.ply").string();
      const bool saved = srf_engine::write_ply(path, full);
      logger().info("Cartographer: 3D 지도 %u 점 저장 %s (%s)", full.width, saved ? "됨" : "실패", path.c_str());
      if (!saved) return msgs::Bool{false};
    }
    std::lock_guard<std::mutex> lock(visual_mutex_);
    auto all = map_landmarks_;
    all.insert(all.end(), visual_landmarks_.begin(), visual_landmarks_.end());
    if (all.empty()) return msgs::Bool{true};  // 영상을 안 쓴다 — 적을 것이 없다
    const bool written = write_landmarks(request.data, all);
    logger().info("Cartographer: 랜드마크 %zu 장 저장 %s (%s)", all.size(), written ? "됨" : "실패", request.data.c_str());
    return msgs::Bool{written};
  });
  create_service<msgs::String, msgs::Bool>(this->name() + "/load_state", [this](const msgs::String& request) {
    auto loaded = read_landmarks(request.data);
    std::lock_guard<std::mutex> lock(visual_mutex_);
    map_landmarks_ = std::move(loaded);
    map_landmark_hits_ = 0;
    logger().info("Cartographer: 랜드마크 %zu 장 불러옴 (%s)", map_landmarks_.size(), request.data.c_str());
    return msgs::Bool{true};
  });
  if (!visual_topic_.value().empty()) {
    subscribe<msgs::PointCloud2>(
        visual_topic_.value(), [this](const msgs::PointCloud2& cloud) { on_visual(cloud); }, QOS_SENSOR_DATA);
  }
  subscribe<msgs::OccupancyGrid>(
      "map", [this](const msgs::OccupancyGrid& map) { on_map(map); }, QOS_LATCHED);
  subscribe<msgs::PoseWithCovarianceStamped>(
      "initialpose", [this](const msgs::PoseWithCovarianceStamped& message) { on_initial_pose(message); }, QOS_DEFAULT,
      srf_engine::CallbackGroup::Reentrant);  // 스캔 · 점구름이 밀려 있으면 같은 strand 의 initialpose 차례가 안 온다 (넓은 탐색 한 번에 수 초) — 따로 돈다, mutex_ 로 지킨다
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
  loop_thread_ = std::thread([this] { loop_worker(); });
}

std::string CartographerNode::mode() const {
  std::lock_guard<std::mutex> lock(mutex_);
  return mode_str_;
}

CartographerNode::~CartographerNode() {
  {
    std::lock_guard<std::mutex> lock(loop_mutex_);
    loop_stop_ = true;
  }
  loop_cv_.notify_all();
  if (loop_thread_.joinable()) loop_thread_.join();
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

std::size_t CartographerNode::loop_closures() const {
  std::lock_guard<std::mutex> lock(mutex_);
  return loop_closures_;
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
    keyframes_.clear();
    keyframe_poses_.clear();
    submaps_.clear();
    submap_travel_ = 0.0;
    loop_edges_.clear();
    loop_closures_ = 0;
    ++keyframe_generation_;
    surface_.clear();  // 새 지도 · 위치 잡기 · 쉼: 쌓던 3D 는 버린다 (빈 것을 내 costmap · viz 에 남은 것을 지운다 — 저장은 그 전에 끝났다)
    cloud3d_fresh_ = false;
    surface_dirty_ = true;
    surface_published_ = -1e9;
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
      // map → odom 은 그대로 둔다: 켠 직후엔 0 (지도 원점 = 출발점), 방금 만든 지도를 다시 부르면 SLAM 이 바퀴 미끄러짐을 고친 값이 남아야
      // 로봇이 그 자리에 있다 (버리면 그만큼 튀고, 그 위치가 '마지막 위치' 로 적힌다). 첫 매칭은 넓게 찾는다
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
  {
    std::lock_guard<std::mutex> lock(mutex_);
    if (cloud.header.stamp >= cloud_stamp_ && cloud.header.stamp - cloud_stamp_ < kVisualPeriod) {
      return;  // 센서가 낸 구름을 그대로 받으면 초당 30 장도 온다 — 다 볼 필요가 없다 (CPU)
    }
  }
  const auto odom_from_cloud = odom_from(cloud.header.frame_id, cloud.header.stamp);
  if (!odom_from_cloud) {
    return;
  }
  if (std::getenv("SRF_CARTOGRAPHER_EXCLUDE_DEBUG")) {  // 상자마다 이번 장에서 몇 점이 걸렸나 (상자 자리 · 크기를 맞출 때)
    std::vector<std::array<float, 3>> all;
    std::vector<std::array<std::uint8_t, 3>> colors;
    (void)srf_engine::read_cloud(cloud, all, colors);
    const auto named = parse_exclude_boxes(points_exclude_boxes_.value()).value_or(std::vector<ExcludeBox>{});
    const auto boxes = exclude_boxes(cloud.header.frame_id, cloud.header.stamp);
    std::size_t near = 0;
    for (const auto& p : all) near += p[0] * p[0] + p[1] * p[1] + p[2] * p[2] < points_min_range_.value() * points_min_range_.value();
    std::string line = "EXCLUDE 점 " + std::to_string(all.size()) + " · 가까운 점 (min_range) " + std::to_string(near);
    for (std::size_t b = 0; b < boxes.size() && b < named.size(); ++b) {
      std::size_t inside = 0;
      for (const auto& p : all) inside += boxes[b].holds(p[0], p[1], p[2]);
      line += " · " + named[b].frame + " " + std::to_string(inside);
    }
    if (const auto filter = exclude_filter(cloud.header.frame_id, cloud.header.stamp)) {
      std::size_t dropped = 0;
      for (const auto& p : all) dropped += filter(p[0], p[1], p[2]);
      line += " · 모두 (상자 + 몸 모양) " + std::to_string(dropped);
    }
    logger().info("%s", line.c_str());
  }
  ScanPoints floor;
  SurfacePoints surface;
  auto projected = project(cloud, *odom_from_cloud, points_min_height_.value(), points_max_height_.value(), resolution_.value(), points_floor_slope_.value(), &floor, points_min_range_.value(), exclude_filter(cloud.header.frame_id, cloud.header.stamp),
                           map_surface_topic_.value().empty() ? nullptr : &surface, points_max_range_);
  {
    std::lock_guard<std::mutex> lock(mutex_);
    if (cloud_stamp_ < 0.0) {  // 첫 장: 클라우드가 실제로 들어오는지 · 높이 구간에 얼마나 남는지 한 번 알린다
      logger().info("Cartographer: points 첫 장 (%s) — %u 점 → 높이 %.2f ~ %.2f m 의 %zu 칸", cloud.header.frame_id.c_str(),
                    cloud.width * cloud.height, points_min_height_.value(), points_max_height_.value(), projected.size());
    }
    cloud_in_odom_ = std::move(projected);
    if (!map_surface_topic_.value().empty()) {
      cloud3d_in_odom_ = std::move(surface);
      cloud3d_fresh_ = true;
    }
    cloud_floor_in_odom_ = std::move(floor);
    const auto& at = odom_from_cloud->translation;
    cloud_origin_in_odom_ = at.z >= points_min_height_.value() && at.z <= points_max_height_.value() ? std::optional(std::pair(at.x, at.y)) : std::nullopt;
    cloud_stamp_ = cloud.header.stamp;
  }
  if (now() - last_scan_arrival_.load(std::memory_order_relaxed) > kScanGone) {
    update(cloud.header.stamp, tracking_frame_.value(), {});  // 라이다가 없다: 클라우드 점만으로
  }
}

void CartographerNode::on_visual(const msgs::PointCloud2& cloud) {
  std::lock_guard<std::mutex> visual_lock(visual_mutex_);
  {
    std::lock_guard<std::mutex> lock(mutex_);
    if (mode_str_ == "idle") {
      has_visual_key_ = false;
      visual_landmarks_.clear();
      return;
    }
    if (mode_str_ == "mapping") map_landmarks_.clear();  // 새 지도: 옛 지도의 랜드마크는 좌표가 다르다
  }
  const double stamp = cloud.header.stamp;
  if (stamp >= visual_seen_ && stamp - visual_seen_ < kVisualPeriod) {
    return;  // 카메라는 초당 30 장도 낸다 — 다 볼 필요가 없다 (CPU)
  }
  visual_seen_ = stamp;
  const auto odom_from_base = odom_from(tracking_frame_.value(), stamp);
  msgs::Transform base_from_cloud;
  try {
    base_from_cloud = buffer_.lookup_transform(tracking_frame_.value(), cloud.header.frame_id, stamp).transform;
  } catch (const std::exception&) {
    return;
  }
  if (!odom_from_base) {
    return;
  }
  const Pose2 base_in_odom{odom_from_base->translation.x, odom_from_base->translation.y, math::yaw_of(odom_from_base->rotation)};
  VisualFrame frame = visual_frame(cloud, base_from_cloud, exclude_filter(cloud.header.frame_id, stamp));

  Pose2 base = compose(visual_correction_, base_in_odom);  // 영상을 못 쓰면 odom 이 움직인 만큼
  int inliers = 0;
  // 팔 끝 카메라: 팔이 움직이는 동안은 TF 와 영상의 시각이 조금만 어긋나도 로봇이 움직인 것처럼 보인다 → 카메라가 base 에서 움직였으면 그 장은 안 쓰고 기준 장을 새로 잡는다
  const auto& mount = base_from_cloud;
  const bool arm_moved = has_visual_key_ && (std::hypot(mount.translation.x - visual_mount_.translation.x, mount.translation.y - visual_mount_.translation.y, mount.translation.z - visual_mount_.translation.z) > 0.002 ||
                                             std::abs(mount.rotation.x * visual_mount_.rotation.x + mount.rotation.y * visual_mount_.rotation.y + mount.rotation.z * visual_mount_.rotation.z + mount.rotation.w * visual_mount_.rotation.w) < 0.99999);
  visual_mount_ = mount;
  bool revisited = false;
  // 바퀴가 그대로면 (서 있다) 영상으로 고치지도, 기준 장을 바꾸지도 않는다: 짝이 모자란 장마다 기준 장을 갈면 장마다의 측정 잡음이 쌓여
  //   서 있는 로봇의 방향이 흘렀다 (실기 2026-12-18: 90 초에 −5° → −8°, 맞는 짝 0 ~ 33)
  const bool still = visual_last_odom_ && std::hypot(base_in_odom[0] - (*visual_last_odom_)[0], base_in_odom[1] - (*visual_last_odom_)[1]) < 0.002 &&
                     std::abs(wrap_angle(base_in_odom[2] - (*visual_last_odom_)[2])) < 0.1 * kDegreesToRadians;
  visual_last_odom_ = base_in_odom;
  if (has_visual_key_ && !arm_moved && !still) {
    // odom 과 터무니없이 다르면 (엉뚱한 짝 · 움직이는 물체가 화면을 채웠다) 안 믿는다
    const auto against = [&](const VisualFrame& key, const Pose2& key_pose, int least) {
      const auto found = visual_motion(key, frame);
      if (!found || found->inliers < least) return false;
      const Pose2 seen = compose(key_pose, found->motion);
      if (std::hypot(seen[0] - base[0], seen[1] - base[1]) > 0.3 || std::abs(wrap_angle(seen[2] - base[2])) > 20.0 * kDegreesToRadians) return false;
      base = seen, inliers = found->inliers;
      return true;
    };
    const Pose2 predicted = base;
    (void)against(visual_key_, visual_key_pose_, kVisualMinInliers);
    // 전에 본 곳 (저장해 둔 기준 장 — 랜드마크) 으로 돌아왔으면 가장 오래된 그 장에 맞춘다: 그동안 기준 장을 갈아타며 쌓인 오차가 되돌아간다 (제자리에서 몇 바퀴를 돌아도 안 밀린다)
    for (const auto& landmark : visual_landmarks_) {
      const Pose2 apart = compose(inverse(landmark.pose), inliers > 0 ? base : predicted);
      if (std::hypot(apart[0], apart[1]) < 0.2 && std::abs(apart[2]) < 12.0 * kDegreesToRadians && against(landmark.frame, landmark.pose, 40)) {
        revisited = true;
        ++visual_revisits_;
        break;
      }
    }
  }
  const Pose2 correction = compose(base, inverse(base_in_odom));
  Pose2 in_map;
  {
    std::lock_guard<std::mutex> lock(mutex_);
    map_to_odom_ = compose(map_to_odom_, compose(inverse(visual_correction_), correction));
    if (inliers > 0) visual_stamp_ = stamp;
    in_map = compose(map_to_odom_, base_in_odom);
  }
  // 불러온 지도의 랜드마크 곁이면 map 자세를 그 장에 바로 맞춘다 (지도에 고정된 기준 — 지도와 맞출 벽이 화면에 없어도 자리가 잡힌다).
  // shortcut: 가까운 세 장까지만 견준다 (장마다 매칭 최대 세 번 — Pi CPU), 넓은 곳에서 못 맞추는 일이 잦으면 무늬로 후보를 고른다 (bag of words).
  // 1 초에 한 번만: 곁에 장이 있는데 안 맞는 자리에서 장마다 세 번씩 견주면 영상 처리가 밀려 자세가 늦게 나온다 (시뮬: 주행이 멈칫했다)
  if (!map_landmarks_.empty() && !arm_moved && (stamp < map_landmark_tried_ || stamp - map_landmark_tried_ >= 1.0)) {
    map_landmark_tried_ = stamp;
    std::vector<std::pair<double, const VisualLandmark*>> near;
    for (const auto& landmark : map_landmarks_) {
      const Pose2 apart = compose(inverse(landmark.in_map), in_map);
      if (const double far = std::hypot(apart[0], apart[1]) + std::abs(apart[2]); far < 0.4) near.emplace_back(far, &landmark);  // 1 rad 을 1 m 로 친 거리
    }
    std::sort(near.begin(), near.end());
    if (near.size() > 3) near.resize(3);
    for (const auto& [far, landmark] : near) {
      const auto found = visual_motion(landmark->frame, frame);
      if (!found || found->inliers < 40) continue;
      const Pose2 seen = compose(landmark->in_map, found->motion);
      if (std::hypot(seen[0] - in_map[0], seen[1] - in_map[1]) > 0.3 || std::abs(wrap_angle(seen[2] - in_map[2])) > 20.0 * kDegreesToRadians) continue;
      std::lock_guard<std::mutex> lock(mutex_);
      map_to_odom_ = compose(seen, inverse(base_in_odom));
      visual_stamp_ = stamp;
      localized_ = true;  // 지도에 고정된 장에 맞았다: 벽 점이 화면에 없어도 자리를 안다
      in_map = seen;
      ++map_landmark_hits_;
      break;
    }
  }
  visual_correction_ = correction;
  ++visual_frames_;
  if (std::getenv("SRF_CARTOGRAPHER_VISUAL_DEBUG")) {
    logger().info("VO t=%.2f 영상 %.3f %.3f %.2f odom %.3f %.3f %.2f 짝 %d 특징점 %zu%s%s", stamp, base[0], base[1], base[2] / kDegreesToRadians, base_in_odom[0], base_in_odom[1], base_in_odom[2] / kDegreesToRadians, inliers, frame.features.size(), arm_moved ? " 팔" : "", revisited ? " 다시" : "");
  }
  visual_tracked_ += inliers > 0;
  if (visual_frames_ % 100 == 0 && !map_landmarks_.empty()) {
    logger().info("Cartographer: 지도 랜드마크 %zu 장 · 맞춘 %zu 번", map_landmarks_.size(), map_landmark_hits_);
  }
  if (visual_frames_ == 1 || visual_frames_ % 100 == 0) {
    logger().info("Cartographer: 영상으로 움직임 (%s) — %zu 장 중 %zu 장 · 이번 장 특징점 %zu 개 · 맞는 짝 %d · 랜드마크 %zu 장 (다시 맞춘 %zu 번) · odom 을 고친 만큼 %.3f m %.1f°", visual_topic_.value().c_str(),
                  visual_frames_, visual_tracked_, frame.features.size(), inliers, visual_landmarks_.size(), visual_revisits_, std::hypot(correction[0], correction[1]), correction[2] / kDegreesToRadians);
  }
  // 기준 장을 바꾼다: 놓쳤다 · 겹치는 곳이 줄었다 · 많이 움직였다
  const Pose2 since = has_visual_key_ ? compose(inverse(visual_key_pose_), base) : Pose2{0.0, 0.0, 0.0};
  if (arm_moved || (!still && inliers < 40) || std::hypot(since[0], since[1]) > 0.25 || std::abs(since[2]) > 15.0 * kDegreesToRadians) {
    has_visual_key_ = static_cast<int>(frame.features.size()) >= kVisualMinInliers;
    // 새로 본 곳이면 랜드마크로 남긴다 (다시 왔을 때 맞출 장). kVisualLandmarks 장까지만 — shortcut: 넓은 곳은 오래된 것부터 잊는다, 그런 곳을 다니게 되면 자리별로 솎아 낸다. 지도 저장 때 write_state 로 같이 저장된다.
    const bool known = std::any_of(visual_landmarks_.begin(), visual_landmarks_.end(), [&](const auto& landmark) {  // 바로 곁에 이미 있다 (못 맞췄어도 또 남기지 않는다)
      const Pose2 apart = compose(inverse(landmark.pose), base);
      return std::hypot(apart[0], apart[1]) < 0.1 && std::abs(apart[2]) < 6.0 * kDegreesToRadians;
    });
    if (has_visual_key_ && !arm_moved && !revisited && !known && frame.features.size() >= 60) {
      if (visual_landmarks_.size() >= kVisualLandmarks) visual_landmarks_.erase(visual_landmarks_.begin());
      visual_landmarks_.push_back({frame, base, in_map});
    }
    visual_key_ = std::move(frame);
    visual_key_pose_ = base;
  }
}

std::vector<CloudBox> CartographerNode::exclude_boxes(const std::string& cloud_frame, double stamp) {
  std::vector<CloudBox> out;
  const auto boxes = parse_exclude_boxes(points_exclude_boxes_.value());  // 실행 중에 바꿀 수 있어 장마다 읽는다 (상자 몇 개 — 싸다)
  for (const auto& box : boxes.value_or(std::vector<ExcludeBox>{})) {
    try {
      out.push_back({buffer_.lookup_transform(box.frame, cloud_frame, stamp).transform, box.center, {box.size[0] / 2, box.size[1] / 2, box.size[2] / 2}});
    } catch (const std::exception&) {
      try {  // 그 시각의 TF 가 아직 없으면 가장 최근 것으로
        out.push_back({buffer_.lookup_transform(box.frame, cloud_frame).transform, box.center, {box.size[0] / 2, box.size[1] / 2, box.size[2] / 2}});
      } catch (const std::exception& error) {
        if (!exclude_warned_.exchange(true)) logger().warn("Cartographer: points_exclude_boxes 의 프레임 %s 의 TF 가 없어 그 상자는 못 뺀다 (%s)", box.frame.c_str(), error.what());
      }
    }
  }
  return out;
}

PointFilter CartographerNode::exclude_filter(const std::string& cloud_frame, double stamp) {
  auto boxes = exclude_boxes(cloud_frame, stamp);
  // 자기 몸 (URDF 충돌 모양 — srf_tf/robot_body.hpp, 재구성 노드가 하던 것과 같다): 그 시각의 링크 TF 로 모양을 클라우드 좌표에 놓는다
  struct Placed {
    const srf_tf::BodyShape* shape;
    msgs::Transform shape_from_cloud;
    std::array<double, 3> center;  // 클라우드 좌표
    double reach;                  // 가운데에서 이보다 멀면 볼 것도 없다 (제곱)
  };
  std::vector<Placed> placed;
  std::shared_ptr<const std::vector<srf_tf::BodyShape>> body;
  const double padding = points_self_filter_padding_.value();
  if (padding > 0.0) {
    std::lock_guard<std::mutex> lock(mutex_);
    body = body_;
  }
  if (body) {
    for (const auto& shape : *body) {
      try {
        const auto cloud_from_shape = math::compose(buffer_.lookup_transform(cloud_frame, shape.link, stamp).transform, shape.link_from_shape);
        const double reach = std::hypot(shape.half[0], shape.half[1], shape.half[2]) + padding;
        placed.push_back({&shape, math::inverse(cloud_from_shape), {cloud_from_shape.translation.x, cloud_from_shape.translation.y, cloud_from_shape.translation.z}, reach * reach});
      } catch (const std::exception&) {  // 그 링크 TF 가 없다 — 그 모양은 못 뺀다
      }
    }
  }
  if (boxes.empty() && placed.empty()) {
    return {};
  }
  return [boxes = std::move(boxes), placed = std::move(placed), body, padding](double x, double y, double z) {
    for (const auto& box : boxes)
      if (box.holds(x, y, z)) return true;
    for (const auto& item : placed) {
      const double dx = x - item.center[0], dy = y - item.center[1], dz = z - item.center[2];
      if (dx * dx + dy * dy + dz * dz > item.reach) continue;
      if (srf_tf::inside(*item.shape, math::apply(item.shape_from_cloud, msgs::Vector3{x, y, z}), padding)) return true;
    }
    return false;
  };
}

std::optional<msgs::Transform> CartographerNode::odom_from(const std::string& frame, double stamp) {
  try {
    return buffer_.lookup_transform(odom_frame_.value(), frame, stamp).transform;
  } catch (const srf_tf::TransformException&) {
    // 스캔이 TF보다 먼저 왔다: 최신 TF로 (버리면 바퀴가 헛돌 때 스캔이 연달아 빠져 위치를 놓친다).
    // 그 시각의 TF 를 50 ms 기다려 보는 것은 해 보고 뺐다: 카메라만 주행에서 map 자세 오차가 평균 4.2 → 7.2 cm 로 커졌다 (각 6 회)
    try {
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
    if (std::getenv("SRF_CARTOGRAPHER_MATCH_DEBUG")) logger().info("MATCH t=%.2f odom TF 없음", stamp);
    return;
  }
  const Pose2 sensor_in_odom{transform->translation.x, transform->translation.y, math::yaw_of(transform->rotation)};

  ScanPoints extra;  // 클라우드 점을 이 센서 좌표로 (그 사이 움직인 만큼은 odom 이 맞춘다)
  ScanPoints extra_origin;  // 클라우드 센서 자리 (같은 좌표, 0 또는 1 개)
  ScanPoints extra_floor;  // 클라우드가 바닥을 본 점 (같은 좌표)
  {
    std::lock_guard<std::mutex> lock(mutex_);
    if (relocalize_ && stamp < relocalize_next_) return;  // 넓게 맞추기 다시 하기는 kRelocalizeRetry 마다 (Pi CPU)
    if (!odom_static_.value() && (mode == "localization" || mode == "mapping") && localized_ && has_last_match_ && !relocalize_ &&
        std::hypot(sensor_in_odom[0] - last_match_odom_[0], sensor_in_odom[1] - last_match_odom_[1]) <
            kMatchMinLinear &&
        std::abs(wrap_angle(sensor_in_odom[2] - last_match_odom_[2])) < kMatchMinAngular &&
        (stationary_match_period_.value() <= 0.0 || stamp - last_match_stamp_ < stationary_match_period_.value())) {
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
      for (const auto& [x, y] : cloud_floor_in_odom_) extra_floor.push_back(local(x, y));
      if (cloud_origin_in_odom_) extra_origin.push_back(local(cloud_origin_in_odom_->first, cloud_origin_in_odom_->second));
    }
    if (points.size() + extra.size() < 10) {
      // 지도 (벽) 에 맞출 점이 없다 — 그동안은 odom · 영상만으로 간다. 아래를 보는 카메라는 바닥만 본다: 5 초쯤 이어지면 한 번 알린다
      //   (시뮬 시험: 카메라가 23° 아래를 보면 SLAM 끝 오차 7 ~ 14 cm, 정면이면 2 cm)
      if (++no_wall_frames_ == 50) logger().warn("Cartographer: 지도에 맞출 벽이 안 보인다 (높이 %.2f ~ %.2f m 에 점 %zu 개) — 카메라가 바닥만 보면 위치가 밀린다, 카메라를 정면으로 든다", points_min_height_.value(), points_max_height_.value(), points.size() + extra.size());
      if (std::getenv("SRF_CARTOGRAPHER_MATCH_DEBUG")) logger().info("MATCH t=%.2f 점이 모자라다 (스캔 %zu · 구름 %zu · 구름 나이 %.2f s)", stamp, points.size(), extra.size(), stamp - cloud_stamp_);
      return;
    }
    no_wall_frames_ = 0;
    last_match_odom_ = sensor_in_odom;
    last_match_stamp_ = stamp;
    has_last_match_ = true;
  }

  {
    std::lock_guard<std::mutex> lock(mutex_);
    if (!grid_) {
      return;
    }
    Pose2 pose = compose(map_to_odom_, sensor_in_odom);
    bool yaw_locked = false;
    if (wall_yaw_lock_.value() && !grid_->empty() && !relocalize_) {
      // 벽 방향으로 방향을 잡는다: 지도의 벽 방향 (한 번 구해 둔다) 과 지금 보이는 벽 방향의 차이가 로봇 방향 — 매칭을 거치며 쌓이는 방향 오차 (좁은 시야 · 늦은 도장) 가 없다.
      //   예상 방향에서 kWallYawGate 넘게 다르면 다른 방향의 벽 (비스듬한 벽) 으로 보고 안 쓴다
      if (wall_reference_grid_ != grid_.get()) wall_reference_.reset(), wall_reference_grid_ = grid_.get();
      if (!wall_reference_ && scans_ % 10 == 0) {  // 지도가 벽을 넉넉히 담으면 정한다 (그때까지 열 장에 한 번 본다)
        const auto map = grid_->to_message({});
        ScanPoints walls;
        for (std::uint32_t j = 0; j < map.info.height; ++j)
          for (std::uint32_t i = 0; i < map.info.width; ++i)
            if (map.data[j * map.info.width + i] >= 65)
              walls.emplace_back(map.info.origin.position.x + (i + 0.5) * map.info.resolution, map.info.origin.position.y + (j + 0.5) * map.info.resolution);
        if (const auto found = wall_direction(walls); found && walls.size() >= 60 && found->second >= kWallYawSharp) {
          wall_reference_ = found->first;
          logger().info("Cartographer: 벽 방향 기준 %.1f° (지도의 벽 %zu 칸 · 뾰족함 %.2f)", found->first / kDegreesToRadians, walls.size(), found->second);
        }
      }
      ScanPoints seen = points;
      seen.insert(seen.end(), extra.begin(), extra.end());
      if (const auto found = wall_reference_ ? wall_direction(seen) : std::nullopt; found) {
        double delta = wrap_angle(*wall_reference_ - found->first - pose[2]);
        delta -= std::round(delta / (std::numbers::pi / 2.0)) * (std::numbers::pi / 2.0);  // 90° 마다 같다 → 예상에 가장 가까운 것
        if (found->second >= kWallYawSharp && std::abs(delta) < kWallYawGate) pose[2] = wrap_angle(pose[2] + delta), yaw_locked = true, ++wall_locks_;
        if (std::getenv("SRF_CARTOGRAPHER_WALL_DEBUG")) logger().info("WALL t=%.2f 점 %zu 뾰족함 %.2f 보정 %+.2f° %s", stamp, seen.size(), found->second, delta / kDegreesToRadians, yaw_locked ? "잡음" : "버림");
      } else if (wall_reference_ && std::getenv("SRF_CARTOGRAPHER_WALL_DEBUG")) {
        logger().info("WALL t=%.2f 점 %zu 방향 없음", stamp, seen.size());
      }
    }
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
      const bool widened = relocalize_;
      relocalize_ = false;
      if (!widened && visual_stamp_ >= 0.0 && std::abs(stamp - visual_stamp_) < kVisualFresh) {
        // 영상이 움직임을 잡고 있다: 좁은 시야의 점 몇 개가 자세를 멀리 끌고 가지 못하게 예상 둘레만 본다 (지도와의 작은 어긋남은 매칭이 계속 고친다)
        linear = std::min(linear, kVisualLinear), angular = std::min(angular, kVisualAngular);
      }
      if (yaw_locked) angular = std::min(angular, kWallYawRefine);  // 방향은 이미 잡았다: 매칭은 자리만 (조금만 돌려 본다)
      const auto [found, value] = match(*grid_, sampled, pose, linear, angular,
                                                      translation_delta_cost_weight_.value(),
                                                      rotation_delta_cost_weight_.value());
      if (std::getenv("SRF_CARTOGRAPHER_MATCH_DEBUG"))
        logger().info("MATCH t=%.2f 점 %zu 창 %.2f m %.0f° 예상 (%.2f %.2f %.0f°) → (%.2f %.2f %.0f°) 점수 %.2f %s", stamp, sampled.size(), linear, angular / kDegreesToRadians, pose[0], pose[1],
                      pose[2] / kDegreesToRadians, found[0], found[1], found[2] / kDegreesToRadians, value, value >= min_score_.value() ? "받음" : "버림");
      if (value >= min_score_.value()) {
        // 점이 평평한 벽 한 면뿐이면 벽을 따라가는 쪽 보정은 버린다 (observable_correction). 지도 load · initialpose 뒤 넓게 찾을 때는 그대로 쓴다
        pose = widened ? found : observable_correction(pose, found, sampled);
      } else {
        ++rejected_;
        if (widened) relocalize_ = true, relocalize_next_ = stamp + kRelocalizeRetry;  // 지도 load · initialpose 뒤 넓게 찾기가 실패: 서 있어도 맞을 때까지 다시
      }
    } else if (mode == "localization") {
      if (std::getenv("SRF_CARTOGRAPHER_MATCH_DEBUG")) logger().info("MATCH t=%.2f 지도가 비었다", stamp);
      return;  // 지도가 아직 없다
    }

    map_to_odom_ = compose(pose, inverse(sensor_in_odom));
    const auto add_surface = [this](std::uint32_t keyframe) {  // 받은 3D 구름을 map 좌표로 surface_ 에
      cloud3d_fresh_ = false;
      const double r = map_surface_save_resolution_.value();
      const double mc = std::cos(map_to_odom_[2]), ms = std::sin(map_to_odom_[2]);
      const bool colored = cloud3d_in_odom_.colors.size() == cloud3d_in_odom_.points.size();
      const auto key = [r](float v) { return static_cast<std::uint64_t>(static_cast<std::int64_t>(std::floor(v / r)) & 0x1FFFFF); };  // 칸 번호 21 비트씩 (5 mm 칸이면 ±5 km)
      for (std::size_t n = 0; n < cloud3d_in_odom_.points.size(); ++n) {
        const auto& p = cloud3d_in_odom_.points[n];
        const std::array<float, 3> q{static_cast<float>(map_to_odom_[0] + mc * p[0] - ms * p[1]), static_cast<float>(map_to_odom_[1] + ms * p[0] + mc * p[1]), p[2]};
        surface_[(key(q[0]) << 42) | (key(q[1]) << 21) | key(q[2])] = {q, colored ? cloud3d_in_odom_.colors[n] : std::array<std::uint8_t, 3>{200, 200, 200}, keyframe};
      }
      surface_dirty_ = true;
    };
    ++scans_;
    localized_ = true;
    if (mode == "localization" && cloud3d_fresh_) {  // 위치 잡기: 지도는 그대로, Live 3D 에는 지금 보고 있는 한 장만 (쌓지 않는다)
      surface_.clear();
      add_surface(0);
    }
    if (mode == "mapping" && moved(pose)) {
      auto frame = std::make_shared<Keyframe>();
      frame->scan = points, frame->cloud = std::move(extra), frame->floor = std::move(extra_floor);
      if (!extra_origin.empty()) frame->origin = extra_origin[0];
      if (!keyframe_poses_.empty()) frame->from_previous = compose(inverse(keyframe_poses_.back()), pose), frame->chained = true;
      if (!keyframe_poses_.empty()) submap_travel_ += std::hypot(pose[0] - keyframe_poses_.back()[0], pose[1] - keyframe_poses_.back()[1]);
      if (submaps_.empty() || submap_travel_ >= submap_length_.value()) {  // 새 묶음: 지금 자세가 그 원점 (0 m 면 keyframe 마다 — RTAB-Map 처럼 마디 = keyframe)
        submap_travel_ = 0.0;
        submaps_.push_back({pose, std::make_shared<ProbabilityGrid>(resolution_.value()), keyframes_.size(), 0});
      }
      frame->submap = submaps_.size() - 1;
      frame->local = compose(inverse(submaps_.back().pose), pose);
      insert_keyframe(*submaps_.back().grid, *frame, frame->local, body_clear_radius_.value());
      ++submaps_.back().count;
      insert_keyframe(*grid_, *frame, pose, body_clear_radius_.value());
      const bool had_cloud = !frame->cloud.empty();
      keyframes_.push_back(std::move(frame));
      keyframe_poses_.push_back(pose);
      const auto keyframe = static_cast<std::uint32_t>(keyframes_.size() - 1);
      if (cloud3d_fresh_ && had_cloud) add_surface(keyframe);  // 이번 매칭에 그 구름이 섞였다 (같은 장을 두 번 넣지 않는다)
      if (loop_closure_.value() && keyframes_.size() >= 20 && std::abs(stamp - loop_tried_) >= kLoopPeriod) {
        loop_tried_ = stamp;
        {
          std::lock_guard<std::mutex> wake(loop_mutex_);
          loop_wanted_ = true;
        }
        loop_cv_.notify_one();
      }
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
    // 탐색 자세 수는 창의 세제곱으로 는다 (이 노드의 strand 에서 mutex_ 를 잡고 돈다): 큰 공분산이 노드를 세우지 않게 묶는다
    relocalize_linear_ = sigma_xy > 0.0 ? std::max(linear_search_window_.value(), std::min(3.0 * sigma_xy, 1.0)) : 0.0;
    relocalize_angular_ = sigma_yaw > 0.0 ? std::max(angular_search_window_.value(), std::min(3.0 * sigma_yaw, 0.6)) : 0.0;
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

msgs::PointCloud2 CartographerNode::surface_cloud(double cell) const {
  std::vector<std::array<float, 3>> points;
  std::vector<std::array<std::uint8_t, 3>> colors;
  points.reserve(surface_.size());
  colors.reserve(surface_.size());
  std::unordered_set<std::uint64_t> taken;  // 쌓은 칸보다 성기게 낼 때: 칸마다 한 점
  const bool thin = cell > map_surface_save_resolution_.value();
  // 벽 높이 구간의 점은 2D 지도가 벽이라고 하는 칸 것만 낸다: 3D 는 한 번 찍힌 칸을 다 남겨 (깊이 잡음 · 자세 오차) 벽이 한 칸씩 두꺼워지고,
  //   costmap 3D 층이 그 점으로 좁은 길을 막았다 (시험: 목표 4 개 다 되던 lidar+camera 도 3 번 중 1 번 실패). 2D 확률 격자는 지나가며 본 잡음을 지운다
  const double low = points_min_height_.value(), high = points_max_height_.value();
  for (const auto& [key, value] : surface_) {
    (void)key;
    const auto& p = value.at;
    if (p[2] >= low && p[2] <= high && grid_ && grid_->probability_at(p[0], p[1]) <= kSurfaceWall) continue;
    if (thin) {
      const auto index = [cell](float v) { return static_cast<std::uint64_t>(static_cast<std::int64_t>(std::floor(v / cell)) & 0x1FFFFF); };
      if (!taken.insert((index(p[0]) << 42) | (index(p[1]) << 21) | index(p[2])).second) continue;
    }
    points.push_back(p);
    colors.push_back(value.color);
  }
  return make_cloud(points, colors, map_frame_.value(), now());
}

void CartographerNode::publish_surface() {
  if (map_surface_topic_.value().empty()) return;
  msgs::PointCloud2 cloud;
  {
    std::lock_guard<std::mutex> lock(mutex_);
    if (!surface_dirty_ || (!surface_.empty() && now() - surface_published_ < kSurfacePeriod)) return;
    surface_dirty_ = false;
    surface_published_ = now();
    cloud = surface_cloud(map_surface_resolution_.value());
  }
  publish(map_surface_topic_.value(), cloud, QOS_LATCHED);
}

void CartographerNode::publish_map() {
  publish_surface();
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

void CartographerNode::insert_keyframe(ProbabilityGrid& grid, const Keyframe& frame, const Pose2& pose, double body_radius) {
  const double c = std::cos(pose[2]), s = std::sin(pose[2]);
  const auto in_map = [&](const ScanPoints& from) {
    std::vector<std::pair<double, double>> hits;
    hits.reserve(from.size());
    for (const auto& [px, py] : from) hits.emplace_back(pose[0] + c * px - s * py, pose[1] + s * px + c * py);
    return hits;
  };
  std::optional<std::pair<double, double>> origin;
  if (frame.origin) origin = in_map({*frame.origin})[0];
  grid.insert_points(in_map(frame.cloud), origin, in_map(frame.floor));
  grid.insert({pose[0], pose[1]}, in_map(frame.scan));
  if (body_radius > 0.0) {  // 로봇이 서 있는 자리는 비었다 (카메라는 발밑을 못 본다 — 지나온 길이 모름으로 남는다)
    std::vector<std::pair<double, double>> body;
    const double step = grid.resolution();
    for (double dx = -body_radius; dx <= body_radius; dx += step)
      for (double dy = -body_radius; dy <= body_radius; dy += step)
        if (std::hypot(dx, dy) <= body_radius) body.emplace_back(pose[0] + dx, pose[1] + dy);
    grid.insert_points({}, std::pair(pose[0], pose[1]), body);
  }
}

void CartographerNode::loop_worker() {
  std::unique_lock<std::mutex> lock(loop_mutex_);
  for (;;) {
    loop_cv_.wait(lock, [this] { return loop_wanted_ || loop_stop_; });
    if (loop_stop_) return;
    loop_wanted_ = false;
    lock.unlock();
    try {
      try_close_loop();
    } catch (const std::exception& error) {
      logger().warn("Cartographer: loop 찾기 실패: %s", error.what());
    }
    lock.lock();
  }
}

bool CartographerNode::try_close_loop() {
  std::vector<std::shared_ptr<const Keyframe>> frames;
  std::vector<Pose2> poses;
  std::vector<Submap> submaps;  // 격자는 shared_ptr — 다 찬 묶음은 더 안 바뀐다
  std::vector<PoseGraphEdge> loops;
  std::uint64_t generation = 0;
  {
    std::lock_guard<std::mutex> lock(mutex_);
    if (mode_str_ != "mapping") return false;
    frames = keyframes_, poses = keyframe_poses_, submaps = submaps_, loops = loop_edges_, generation = keyframe_generation_;
  }
  if (frames.size() < 20 || submaps.size() < 2) return false;
  const bool debug = std::getenv("SRF_CARTOGRAPHER_LOOP_DEBUG") != nullptr;
  const std::size_t k = frames.size() - 1, n = frames.size();
  std::vector<double> travel(n, 0.0);  // 처음부터 지나온 길이
  for (std::size_t i = 1; i < n; ++i) travel[i] = travel[i - 1] + std::hypot(poses[i][0] - poses[i - 1][0], poses[i][1] - poses[i - 1][1]);
  if (!loops.empty() && travel[k] - travel[loops.back().to] < kLoopRepeatTravel) return false;
  // 다 찬 묶음 중, 떠난 지 loop_min_travel 넘었고 그 안의 keyframe 이 지금 자세에 가장 가까운 것
  const double min_travel = loop_min_travel_.value();
  std::size_t anchor = submaps.size();
  double nearest = loop_search_radius_.value();
  for (std::size_t s = 0; s + 1 < submaps.size(); ++s) {
    const std::size_t last = submaps[s].first + submaps[s].count - 1;
    if (travel[k] - travel[last] < min_travel) continue;
    for (std::size_t i = submaps[s].first; i <= last; ++i) {
      const double d = std::hypot(poses[i][0] - poses[k][0], poses[i][1] - poses[k][1]);
      if (d < nearest) nearest = d, anchor = s;
    }
  }
  if (anchor == submaps.size()) return false;
  const Submap& old = submaps[anchor];
  // 맞출 지도: 둘레 (kLoopSubmapRadius) 의 옛 묶음들을 찾은 묶음 좌표로 겹친 지역 지도
  ProbabilityGrid target(resolution_.value());
  for (std::size_t s = 0; s + 1 < submaps.size(); ++s) {
    const std::size_t last = submaps[s].first + submaps[s].count - 1;
    if (travel[k] - travel[last] < min_travel) continue;
    bool near = false;
    for (std::size_t i = submaps[s].first; i <= last && !near; ++i) near = std::hypot(poses[i][0] - poses[k][0], poses[i][1] - poses[k][1]) < kLoopSubmapRadius;
    if (near) target.overlay(*submaps[s].grid, compose(inverse(old.pose), submaps[s].pose));
  }
  // 맞출 점: 최근 keyframe 들 (좁은 시야 — 한 장으로는 모자라다) 을 지금 자세 좌표로
  ScanPoints recent;
  for (std::size_t i = k + 1; i-- > 0 && travel[k] - travel[i] < kLoopQueryTravel;) {
    const Pose2 rel = compose(inverse(poses[k]), poses[i]);
    const double c = std::cos(rel[2]), s = std::sin(rel[2]);
    for (const auto* from : {&frames[i]->scan, &frames[i]->cloud})
      for (const auto& [px, py] : *from) recent.emplace_back(rel[0] + c * px - s * py, rel[1] + s * px + c * py);
  }
  ScanPoints query;
  sample(recent, 300, query);
  if (query.size() < 80 || target.empty()) return false;
  {  // 점이 한 직선 (벽 한 면) 뿐이면 그 방향 자리를 모른다 — 벽을 따라 미끄러진 자리도 똑같이 맞는다 (시뮬: 점 55 개 · 점수 0.81 로 46 cm 엉뚱하게 옮겼다)
    double mx = 0.0, my = 0.0, sxx = 0.0, syy = 0.0, sxy = 0.0;
    const double count = static_cast<double>(query.size());
    for (const auto& [x, y] : query) mx += x, my += y;
    mx /= count, my /= count;
    for (const auto& [x, y] : query) sxx += (x - mx) * (x - mx), syy += (y - my) * (y - my), sxy += (x - mx) * (y - my);
    sxx /= count, syy /= count, sxy /= count;
    const double thin = (sxx + syy) / 2.0 - std::hypot((sxx - syy) / 2.0, sxy);  // 작은 고유값 (분산)
    if (thin < kLoopMinSpread * kLoopMinSpread) {
      if (debug) logger().info("LOOP 묶음 %zu ↔ keyframe %zu: 점이 한 직선 (폭 %.3f m) — 안 맞춘다", anchor, k, std::sqrt(std::max(0.0, thin)));
      return false;
    }
  }
  // 옛 묶음 (자기 좌표) 에 맞춘다: 예상 = 그 묶음에서 본 지금 자세
  const Pose2 guess = compose(inverse(old.pose), poses[k]);
  const auto [found, score] = match(target, query, guess, kLoopLinearWindow, kLoopAngularWindow, 0.0, 0.0);
  if (debug) logger().info("LOOP 묶음 %zu ↔ keyframe %zu (%.2f m) · 점 %zu · 점수 %.3f", anchor, k, nearest, query.size(), score);
  if (score < loop_min_score_.value()) return false;
  {  // 한 번에 옮기는 양: 그 고리를 도는 동안 쌓일 만한 밀림까지만
    const double length = travel[k] - travel[old.first];
    const Pose2 step = compose(inverse(guess), found);
    if (std::hypot(step[0], step[1]) > kLoopDriftBase + kLoopDriftPerMeter * length ||
        std::abs(step[2]) > kLoopDriftBaseAngle + kLoopDriftAnglePerMeter * length) {
      if (debug) logger().info("LOOP 묶음 %zu ↔ keyframe %zu: 옮길 양 %.2f m %.1f° 가 고리 %.1f m 의 밀림보다 크다 — 버림", anchor, k, std::hypot(step[0], step[1]), step[2] / kDegreesToRadians, length);
      return false;
    }
  }
  // 그래프: 마디 = keyframe (0 ~ n-1) · 묶음 (n + s). 이음 = 이웃 keyframe · 묶음 ↔ 그 안 keyframe · loop (묶음 ↔ 지금 keyframe)
  loops.push_back({n + anchor, k, found, kLoopSigma});
  std::vector<PoseGraphEdge> fixed;
  for (std::size_t i = 1; i < n; ++i)
    if (frames[i]->chained) fixed.push_back({i - 1, i, frames[i]->from_previous, kChainSigma});
  for (std::size_t i = 0; i < n; ++i) fixed.push_back({n + frames[i]->submap, i, frames[i]->local, kSubmapSigma});
  std::vector<Pose2> start = poses;
  for (const auto& submap : submaps) start.push_back(submap.pose);
  const auto solve_start = std::chrono::steady_clock::now();
  std::vector<Pose2> optimized;
  for (int attempt = 0; attempt < 2; ++attempt) {  // 풀고 나서도 크게 어긋난 loop 는 틀린 것 — 빼고 한 번 더
    auto edges = fixed;
    edges.insert(edges.end(), loops.begin(), loops.end());
    optimized = start;
    optimize_pose_graph(optimized, edges);
    const auto bad = [&](const PoseGraphEdge& edge) {
      const Pose2 e = edge_error(optimized, edge);
      return std::hypot(e[0], e[1]) > kLoopGateLinear || std::abs(e[2]) > kLoopGateAngular;
    };
    if (bad(loops.back())) {
      if (debug) logger().info("LOOP 묶음 %zu ↔ keyframe %zu: 풀고 나서도 어긋난다 — 버림", anchor, k);
      return false;
    }
    const auto before = loops.size();
    loops.erase(std::remove_if(loops.begin(), loops.end(), bad), loops.end());
    if (loops.size() == before) break;
  }
  const Pose2 shift = compose(optimized[k], inverse(poses[k]));  // 마지막 keyframe 이 옮겨진 만큼 (그 뒤에 생긴 것 · 지금 자세)
  {
    std::lock_guard<std::mutex> lock(mutex_);
    if (generation != keyframe_generation_ || mode_str_ != "mapping") return false;
    std::vector<Pose2> moves(keyframes_.size(), shift);  // keyframe 마다 옮긴 만큼 (map 에서 왼쪽에 곱한다) — 3D 점
    for (std::size_t i = 0; i < n; ++i) moves[i] = compose(optimized[i], inverse(poses[i])), keyframe_poses_[i] = optimized[i];
    for (std::size_t i = n; i < keyframes_.size(); ++i) keyframe_poses_[i] = compose(shift, keyframe_poses_[i]);
    for (std::size_t s = 0; s < submaps_.size(); ++s) submaps_[s].pose = s < submaps.size() ? optimized[n + s] : compose(shift, submaps_[s].pose);
    // 전체 지도 = 묶음들을 새 자세로 겹친 것 (층)
    auto grid = std::make_unique<ProbabilityGrid>(resolution_.value());
    for (const auto& submap : submaps_) grid->overlay(*submap.grid, submap.pose);
    grid_ = std::move(grid);
    map_to_odom_ = compose(shift, map_to_odom_);
    last_inserted_ = compose(shift, last_inserted_);
    loop_edges_ = loops;
    ++loop_closures_;
    dirty_ = true;
    // 3D 점도 넣은 keyframe 이 옮겨진 만큼. shortcut: mutex_ 를 잡고 한다 (수백만 점이면 Pi 에서 1 초쯤 자세가 멈춘다), 잦아지면 밖에서 옮기고 바꿔 끼운다
    if (!surface_.empty()) {
      const double r = map_surface_save_resolution_.value();
      const auto cell = [r](float v) { return static_cast<std::uint64_t>(static_cast<std::int64_t>(std::floor(v / r)) & 0x1FFFFF); };
      std::unordered_map<std::uint64_t, SurfaceCell> moved;
      moved.reserve(surface_.size());
      for (const auto& [key, value] : surface_) {
        (void)key;
        const Pose2& m = moves[std::min<std::size_t>(value.keyframe, moves.size() - 1)];
        const double c = std::cos(m[2]), s = std::sin(m[2]);
        SurfaceCell next = value;
        next.at = {static_cast<float>(m[0] + c * value.at[0] - s * value.at[1]), static_cast<float>(m[1] + s * value.at[0] + c * value.at[1]), value.at[2]};
        moved[(cell(next.at[0]) << 42) | (cell(next.at[1]) << 21) | cell(next.at[2])] = next;
      }
      surface_ = std::move(moved);
      surface_dirty_ = true;
    }
  }
  logger().info("Cartographer: loop 닫음 #%zu — 묶음 %zu ↔ keyframe %zu (점수 %.2f · 묶음 %zu 개), 지금 자세를 %.3f m %.1f° 옮김 · %.0f ms", loop_closures(), anchor, k, score,
                submaps.size(), std::hypot(shift[0], shift[1]), shift[2] / kDegreesToRadians,
                std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - solve_start).count());
  return true;
}

}  // namespace srf_cartographer
