#include "srf_cartographer/map_mesh.hpp"

#ifdef __linux__
#include <sched.h>
#include <unistd.h>
#endif

#include <algorithm>
#include <atomic>
#include <cctype>
#include <cerrno>
#include <chrono>
#include <cmath>
#include <condition_variable>
#include <cstdio>
#include <filesystem>
#include <fstream>
#include <iterator>
#include <mutex>
#include <stdexcept>
#include <utility>

#include "srf_engine/util/strings.hpp"
#include "srf_engine/util/yaml.hpp"
#include "srf_point_cloud_reconstruction/tsdf_map.hpp"

namespace srf_cartographer {

namespace {

namespace pcr = srf_point_cloud_reconstruction;

constexpr double kMeshRange = 4.0;   // m: 이보다 먼 깊이는 면을 만들지 않고 비우는 데만 쓴다 (D435 의 잡음은 거리² 로 커진다)
constexpr double kMeshClear = 10.0;  // m
constexpr int kMeshSmooth = 10;

// 솎아 둔 점은 이미 방향 칸마다 하나다: 그 칸 그대로 놓는다 (TsdfMap::view 로 다시 만들면 칸이 1.5 배 커진다. 실물 182236: 재구성 노드의 면과 중앙 0.6 cm, 다시 만들면 1.0 cm)
pcr::TsdfView view_of(const srf_engine::KeyframeCloud& cloud) {
  pcr::TsdfView view;
  const auto cell = [&cloud](float slope) { return static_cast<int>(std::floor(slope / cloud.angle_step)); };
  int i0 = 1 << 30, i1 = -i0, j0 = i0, j1 = -i0;
  for (const auto& p : cloud.points) {
    if (p[2] <= 0.0F) continue;
    i0 = std::min(i0, cell(p[0] / p[2])), i1 = std::max(i1, cell(p[0] / p[2]));
    j0 = std::min(j0, cell(p[1] / p[2])), j1 = std::max(j1, cell(p[1] / p[2]));
  }
  if (i1 < i0 || i1 - i0 > 4096 || j1 - j0 > 4096) return view;  // 비었거나 꼴이 이상한 장 (파일에서 왔다)
  view.step = cloud.angle_step, view.u0 = static_cast<float>(i0) * view.step, view.v0 = static_cast<float>(j0) * view.step;
  view.cols = i1 - i0 + 1, view.rows = j1 - j0 + 1;
  view.points.assign(static_cast<std::size_t>(view.cols) * static_cast<std::size_t>(view.rows), {0.0F, 0.0F, 0.0F});
  view.colors.assign(view.points.size(), {0, 0, 0});
  for (std::size_t n = 0; n < cloud.points.size(); ++n) {
    const auto& p = cloud.points[n];
    if (p[2] <= 0.0F) continue;
    const auto at = static_cast<std::size_t>(cell(p[1] / p[2]) - j0) * static_cast<std::size_t>(view.cols) + static_cast<std::size_t>(cell(p[0] / p[2]) - i0);
    if (view.points[at][2] <= 0.0F || p[2] < view.points[at][2]) view.points[at] = p, view.colors[at] = cloud.colors[n];
  }
  return view;
}

}  // namespace

std::optional<MapMesh> build_map_mesh(const std::string& clouds, double voxel, double fill, double occluded_clear, const std::function<bool(double)>& proceed) {
  pcr::TsdfOptions options;
  options.voxel_size = voxel, options.truncation = std::max(0.04, 3.0 * voxel);
  options.max_range = kMeshRange, options.clear_range = kMeshClear;
  options.occluded_clear = occluded_clear;
  options.device = "cpu";
  pcr::TsdfMap map(options);
  const bool full = std::isinf(fill);
  map.carve_free_space(full);
  std::size_t n = 0;
  const bool all = srf_engine::read_keyframe_clouds(clouds, [&](srf_engine::KeyframeCloud&& cloud, std::size_t total) {
    if (cloud.angle_step > 0.0F) map.integrate(view_of(cloud), cloud.map_from_sensor, cloud.stamp);
    return proceed((full ? 0.5 : 0.8) * static_cast<double>(++n) / static_cast<double>(total));
  });
  if (!all) return std::nullopt;
  auto mesh = full ? map.closed_mesh(kMeshSmooth) : map.mesh();
  if (!proceed(0.95)) return std::nullopt;
  if (!full) pcr::smooth_mesh(mesh, kMeshSmooth), pcr::fill_holes(mesh, fill);
  return MapMesh{std::move(mesh.positions), std::move(mesh.colors), {std::move(mesh.triangles), mesh.filled}};
}

SquashedCells squash_into_map(const std::string& yaml, const MapMesh& mesh, double low, double high) {
  constexpr char kWall = 0, kFree = static_cast<char>(254), kUnknown = static_cast<char>(205);  // map_saver (nav2 trinary) 의 값
  const auto fail = [&yaml](const std::string& why) { throw std::runtime_error("2D 지도의 모름을 못 정했다 — " + why + " (" + yaml + ")"); };
  const auto values = srf_engine::yaml::load(yaml);
  const double resolution = values["resolution"].as_double(0.0);
  const auto image = std::filesystem::path(yaml).parent_path() / std::filesystem::path(values["image"].as_string()).filename();
  if (!values["origin"].is_array() || values["origin"].as_array().size() != 3 || !(resolution > 0.0)) fail("origin · resolution 이 틀렸다");
  const double x0 = values["origin"].as_array()[0].as_double(), y0 = values["origin"].as_array()[1].as_double(), turn = values["origin"].as_array()[2].as_double();
  if (std::abs(turn) > 1e-9 || values["negate"].as_int(0) != 0) fail("돌아간 지도 · negate 는 못 다룬다");

  std::ifstream in(image, std::ios::binary);
  std::string bytes((std::istreambuf_iterator<char>(in)), std::istreambuf_iterator<char>());
  std::size_t at = 0;
  const auto word = [&] {  // 머리의 다음 낱말 ('#' 줄은 건너뛴다)
    while (at < bytes.size() && (std::isspace(static_cast<unsigned char>(bytes[at])) != 0 || bytes[at] == '#'))
      at = bytes[at] == '#' ? std::min(bytes.find('\n', at), bytes.size()) : at + 1;
    const std::size_t from = at;
    while (at < bytes.size() && std::isspace(static_cast<unsigned char>(bytes[at])) == 0) ++at;
    return bytes.substr(from, at - from);
  };
  const std::string kind = word();
  const auto width = srf_engine::strings::to_int(word()).value_or(0), height = srf_engine::strings::to_int(word()).value_or(0);
  if (kind != "P5" || word() != "255" || width <= 0 || height <= 0 || width > 100000 || height > 100000 || bytes.size() - std::min(++at, bytes.size()) != static_cast<std::size_t>(width * height)) fail("pgm 의 꼴이 틀렸다");

  enum : std::uint8_t { kFloor = 1, kGuessed = 2, kObject = 4 };  // 본 바닥 · 메운 면이 물건 높이 · 본 물건. 메운 바닥은 아무것도 말하지 않는다
  std::vector<std::uint8_t> faces(static_cast<std::size_t>(width * height), 0);
  const auto mark = [&](double x, double y, double z, bool filled) {
    const auto i = static_cast<long long>(std::floor((x - x0) / resolution)), j = static_cast<long long>(std::floor((y - y0) / resolution));
    if (i < 0 || j < 0 || i >= width || j >= height || z < -low || z > high) return;
    faces[static_cast<std::size_t>(j * width + i)] |= z >= low ? (filled ? kGuessed : kObject) : (filled ? 0 : kFloor);
  };
  for (std::size_t n = 0; n < mesh.faces.triangles.size(); ++n) {
    const auto& triangle = mesh.faces.triangles[n];
    const bool filled = n + mesh.faces.filled >= mesh.faces.triangles.size();  // 채운 면은 끝에 모여 있다
    const auto &a = mesh.vertices[triangle[0]], &b = mesh.vertices[triangle[1]], &c = mesh.vertices[triangle[2]];
    const auto length = [](const auto& p, const auto& q) { return std::hypot(double{p[0]} - q[0], double{p[1]} - q[1], double{p[2]} - q[2]); };
    const int steps = std::max(1, static_cast<int>(std::ceil(3.0 * std::max({length(a, b), length(b, c), length(c, a)}) / resolution)));  // 칸의 1/3 마다 찍는다
    for (int u = 0; u <= steps; ++u)
      for (int v = 0; u + v <= steps; ++v) {
        const double s = static_cast<double>(u) / steps, t = static_cast<double>(v) / steps;
        mark(a[0] + s * (b[0] - a[0]) + t * (c[0] - a[0]), a[1] + s * (b[1] - a[1]) + t * (c[1] - a[1]), a[2] + s * (b[2] - a[2]) + t * (c[2] - a[2]), filled);
      }
  }
  SquashedCells out;
  for (long long j = 0; j < height; ++j)
    for (long long i = 0; i < width; ++i) {
      char& pixel = bytes[at + static_cast<std::size_t>((height - 1 - j) * width + i)];  // 그림은 위가 y 큰 쪽
      const std::uint8_t cell = faces[static_cast<std::size_t>(j * width + i)];
      const bool object = (cell & kObject) != 0;
      if (pixel != kUnknown || (!object && cell != kFloor)) continue;
      pixel = object ? kWall : kFree;
      ++(object ? out.objects : out.floor);
    }
  const std::string temp = image.string() + ".tmp";
  {
    std::ofstream file(temp, std::ios::binary | std::ios::trunc);
    file.write(bytes.data(), static_cast<std::streamsize>(bytes.size()));
    file.close();
    if (!file || std::rename(temp.c_str(), image.string().c_str()) != 0) {
      std::remove(temp.c_str());
      fail("pgm 을 못 썼다");
    }
  }
  return out;
}


namespace {

void stay_out_of_the_way() {
#ifdef __linux__  // 둘 다 이 스레드와 여기서 만드는 스레드만. TSDF 의 스레드 수도 쓸 수 있는 코어 수를 따른다
  cpu_set_t all, half;
  CPU_ZERO(&all);
  CPU_ZERO(&half);
  if (::sched_getaffinity(0, sizeof(all), &all) == 0) {
    int left = std::max(1, CPU_COUNT(&all) / 2);
    for (int cpu = CPU_SETSIZE - 1; cpu >= 0 && left > 0; --cpu)
      if (CPU_ISSET(cpu, &all)) CPU_SET(cpu, &half), --left;
    (void)::sched_setaffinity(0, sizeof(half), &half);
  }
  errno = 0;
  (void)!::nice(10);
#endif
}

}  // namespace

struct MapMeshJob::Shared {
  std::atomic<bool> stop{false};
  std::atomic<int> percent{0};
  std::mutex mutex;  // 아래
  std::condition_variable ended;
  bool done = false, failed = false;
  std::string text;
};

MapMeshJob::MapMeshJob(Options options) : folder_(options.folder), shared_(std::make_shared<Shared>()) {
  thread_ = std::thread([shared = shared_, o = std::move(options)] {
    stay_out_of_the_way();
    const auto start = std::chrono::steady_clock::now();
    std::string text;
    bool failed = false;
    try {
      const auto mesh = build_map_mesh((o.folder / srf_engine::KEYFRAME_CLOUDS_FILE_NAME).string(), o.voxel, o.fill, o.occluded_clear, [&](double part) {
        shared->percent = static_cast<int>(100.0 * part);
        return !shared->stop.load();
      });
      if (!mesh || shared->stop) {
        text = "그만뒀다", failed = true;
      } else if (mesh->faces.triangles.empty()) {
        text = "면이 하나도 없다 (깊이 카메라의 구름이 없다) — surface.ply 에는 점만 있다", failed = true;
      } else {
        std::string cells;
        if (o.squash) {
          const auto squashed = squash_into_map((o.folder / "map.yaml").string(), *mesh, o.squash->first, o.squash->second);
          cells = " · 2D 의 모름을 물건 " + std::to_string(squashed.objects) + " 칸, 바닥 " + std::to_string(squashed.floor) + " 칸으로 정했다";
        }
        const auto ply = (o.folder / "surface.ply").string();
        std::vector<std::array<float, 3>> points;
        std::vector<std::array<std::uint8_t, 3>> colors;
        if (!srf_engine::read_ply(ply, points, colors)) points.clear(), colors.clear();  // 3D 점을 안 쌓는 설정: 면만
        auto faces = mesh->faces;
        faces.fill = o.fill_holes;
        for (auto& triangle : faces.triangles)
          for (auto& at : triangle) at += static_cast<std::uint32_t>(points.size());
        points.insert(points.end(), mesh->vertices.begin(), mesh->vertices.end()), colors.insert(colors.end(), mesh->colors.begin(), mesh->colors.end());
        // 꼭짓점은 점으로 치지 않는다: 벽 칸이 아닌 곳의 것이 costmap 을 막지 않게
        if (!srf_engine::write_ply(ply, srf_engine::make_cloud(points, colors, o.frame, 0.0), faces, mesh->vertices.size())) throw std::runtime_error("surface.ply 를 못 썼다 (디스크가 모자란가?)");
        text = "면 " + std::to_string(faces.triangles.size()) + " 개 (채운 것 " + std::to_string(faces.filled) + ") 저장 " +
               std::to_string(std::chrono::duration_cast<std::chrono::seconds>(std::chrono::steady_clock::now() - start).count()) + " s" + cells;
      }
    } catch (const std::exception& error) {
      text = std::string("못 만들었다 (점은 저장돼 있다): ") + error.what(), failed = true;
    }
    std::lock_guard<std::mutex> lock(shared->mutex);
    shared->done = true, shared->failed = failed, shared->text = std::move(text);
    shared->ended.notify_all();
  });
}

MapMeshJob::~MapMeshJob() {
  shared_->stop = true;
  std::unique_lock<std::mutex> lock(shared_->mutex);
  const bool ended = shared_->ended.wait_for(lock, std::chrono::seconds(2), [this] { return shared_->done; });
  lock.unlock();
  if (ended) thread_.join();
  else thread_.detach();
}

MapMeshJob::State MapMeshJob::state() const {
  std::lock_guard<std::mutex> lock(shared_->mutex);
  return {shared_->done, shared_->failed, shared_->percent.load(), shared_->text};
}

std::string MapMeshJob::map() const { return folder_.filename().string(); }

}  // namespace srf_cartographer
