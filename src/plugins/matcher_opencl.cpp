// 상관 스캔 매칭 — OpenCL GPU. 후보 하나 = work-item 하나, 점마다 격자 조각 (patch) 의 이중선형 보간 (ProbabilityGrid::probability 와 같은 식)
#include "matcher_opencl.hpp"

#ifdef SRF_ENGINE_HAS_OPENCL
#include <algorithm>
#include <cmath>
#include <stdexcept>
#include <string>

namespace srf_cartographer {
namespace {

const char* kKernel = R"CL(
float cell_at(__global const float* g, const int width, const int height, const int i, const int j) {
  return (i < 0 || j < 0 || i >= width || j >= height) ? 0.5f : g[j * width + i];  // 조각 밖 = 모르는 칸
}

// 후보 gid = (k · side + i) · side + j (match_layers 의 yaw → x → y 순서). 점은 칸 단위 (센서 좌표 / 해상도)
// yaws[k] = (cos, sin, rotation_weight · dyaw², 0). cu · cv = 단계 가운데의 조각 좌표 (x / res − 0.5 − i0)
__kernel void score_candidates(__global const float* patch, const int width, const int height, const int layers,
                               __global const int* layer_start, __global const float2* points, __global const float4* yaws,
                               const int side, const int count, const float cu, const float cv, const float step_cells,
                               const float dx0, const float dy0, const float step, const float wt, const float inv_total,
                               __global float* scores) {
  const int gid = get_global_id(0);
  if (gid >= count) return;
  const int k = gid / (side * side), rest = gid % (side * side), mid = side / 2;  // half 는 OpenCL 의 타입 이름
  const int i = rest / side - mid, j = rest % side - mid;
  const float4 yaw = yaws[k];
  const float bu = cu + (float)i * step_cells, bv = cv + (float)j * step_cells;
  float sum = 0.0f;
  for (int l = 0; l < layers; ++l) {
    __global const float* g = patch + (size_t)l * width * height;
    for (int p = layer_start[l]; p < layer_start[l + 1]; ++p) {
      const float2 q = points[p];
      const float u = bu + yaw.x * q.x - yaw.y * q.y, v = bv + yaw.y * q.x + yaw.x * q.y;
      const float fu0 = floor(u), fv0 = floor(v);
      const int a = (int)fu0, b = (int)fv0;
      const float fu = u - fu0, fv = v - fv0;
      sum += cell_at(g, width, height, a, b) * (1.0f - fu) * (1.0f - fv) + cell_at(g, width, height, a + 1, b) * fu * (1.0f - fv) +
             cell_at(g, width, height, a, b + 1) * (1.0f - fu) * fv + cell_at(g, width, height, a + 1, b + 1) * fu * fv;
    }
  }
  const float dx = dx0 + (float)i * step, dy = dy0 + (float)j * step;
  scores[gid] = sum * inv_total * exp(-(wt * (dx * dx + dy * dy) + yaw.z));
}
)CL";

// float 로 매긴 점수의 오차 (점 수백 개 평균 · 1e-6 쯤) 보다 넉넉히: 이 안의 후보는 CPU 가 double 로 다시 매긴다
constexpr float kNearTie = 1e-4f;
// match_layers 와 같은 단계 (scan_matcher.cpp kStages) — 하나를 고치면 둘 다
constexpr double kStages[][2] = {{0.05, 0.025}, {0.0125, 0.00625}, {0.003, 0.0015}};

void check(cl_int status, const char* what) {
  if (status != CL_SUCCESS) throw std::runtime_error(std::string(what) + " (OpenCL " + std::to_string(status) + ")");
}

struct Buffer {  // 매칭마다 한 번 쓰고 버린다
  Buffer(cl_context context, cl_mem_flags flags, std::size_t bytes, const void* data) {
    cl_int status = CL_SUCCESS;
    mem = clCreateBuffer(context, flags | (data ? CL_MEM_COPY_HOST_PTR : 0), std::max<std::size_t>(bytes, 4), const_cast<void*>(data), &status);
    check(status, "clCreateBuffer");
  }
  ~Buffer() { clReleaseMemObject(mem); }
  Buffer(const Buffer&) = delete;
  Buffer& operator=(const Buffer&) = delete;
  cl_mem mem = nullptr;
};

template <class T>
void arg(cl_kernel kernel, cl_uint index, const T& value) {
  check(clSetKernelArg(kernel, index, sizeof(T), &value), "clSetKernelArg");
}

}  // namespace

OpenClMatcher::OpenClMatcher(cl_device_id device) : device_(device) {
  cl_int status = CL_SUCCESS;
  try {
    context_ = clCreateContext(nullptr, 1, &device_, nullptr, nullptr, &status);
    check(status, "clCreateContext");
    queue_ = clCreateCommandQueue(context_, device_, 0, &status);
    check(status, "clCreateCommandQueue");
    program_ = clCreateProgramWithSource(context_, 1, &kKernel, nullptr, &status);
    check(status, "clCreateProgramWithSource");
    if (clBuildProgram(program_, 1, &device_, "-cl-std=CL1.2", nullptr, nullptr) != CL_SUCCESS) {
      std::size_t size = 0;
      clGetProgramBuildInfo(program_, device_, CL_PROGRAM_BUILD_LOG, 0, nullptr, &size);
      std::string text(size, '\0');
      clGetProgramBuildInfo(program_, device_, CL_PROGRAM_BUILD_LOG, size, text.data(), nullptr);
      throw std::runtime_error("clBuildProgram: " + text);
    }
    kernel_ = clCreateKernel(program_, "score_candidates", &status);
    check(status, "clCreateKernel");
  } catch (...) {
    release();
    throw;
  }
}

OpenClMatcher::~OpenClMatcher() { release(); }

void OpenClMatcher::release() {
  if (kernel_) clReleaseKernel(kernel_), kernel_ = nullptr;
  if (program_) clReleaseProgram(program_), program_ = nullptr;
  if (queue_) clReleaseCommandQueue(queue_), queue_ = nullptr;
  if (context_) clReleaseContext(context_), context_ = nullptr;
}

std::optional<std::pair<Pose2, double>> OpenClMatcher::match(const std::vector<const ProbabilityGrid*>& grids, const std::vector<ScanPoints>& layers,
                                                             const Pose2& guess, double linear_window, double angular_window, double translation_weight,
                                                             double rotation_weight) {
  std::size_t total = 0;
  for (const auto& points : layers) total += points.size();
  if (total == 0 || grids.empty()) return std::nullopt;  // 뒤질 것이 없다 — CPU 와 똑같이 돌려주게
  const double res = grids[0]->resolution();
  for (const auto* grid : grids)
    if (grid->resolution() != res) return std::nullopt;  // shortcut: 층마다 해상도가 같을 때만 GPU — 다른 층이 생기면 조각을 층마다
  // match_layers 와 같은 double 계산 (같은 식 · 같은 순서) — 마지막 판정은 이것으로
  const auto score_at = [&](const Pose2& pose) {
    const double c = std::cos(pose[2]), s = std::sin(pose[2]);
    double sum = 0.0;
    for (std::size_t l = 0; l < layers.size(); ++l)
      for (const auto& [px, py] : layers[l]) sum += grids[l]->probability(pose[0] + c * px - s * py, pose[1] + s * px + c * py);
    return sum / static_cast<double>(total);
  };
  const auto candidate = [&](double x, double y, double yaw) {
    const double c = std::cos(yaw), s = std::sin(yaw);
    double sum = 0.0;
    for (std::size_t l = 0; l < layers.size(); ++l)
      for (const auto& [px, py] : layers[l]) {
        const double rx = c * px - s * py, ry = s * px + c * py;
        sum += grids[l]->probability(x + rx, y + ry);
      }
    const double dx = x - guess[0], dy = y - guess[1], dyaw = wrap_angle(yaw - guess[2]);
    return sum / static_cast<double>(total) * std::exp(-(translation_weight * (dx * dx + dy * dy) + rotation_weight * dyaw * dyaw));
  };

  // 격자 조각: 예상 둘레 (창 + 다음 단계들의 여유) + 가장 먼 점까지, 보간 때문에 한 칸 더
  double reach = 0.0;
  std::vector<float> points;
  std::vector<cl_int> layer_start{0};
  points.reserve(total * 2);
  for (const auto& layer : layers) {
    for (const auto& [px, py] : layer) {
      reach = std::max(reach, std::hypot(px, py));
      points.push_back(static_cast<float>(px / res)), points.push_back(static_cast<float>(py / res));
    }
    layer_start.push_back(static_cast<cl_int>(points.size() / 2));
  }
  const double half = linear_window + 0.1 + reach;
  const int i0 = static_cast<int>(std::floor((guess[0] - half) / res - 0.5)) - 1, i1 = static_cast<int>(std::floor((guess[0] + half) / res - 0.5)) + 2;
  const int j0 = static_cast<int>(std::floor((guess[1] - half) / res - 0.5)) - 1, j1 = static_cast<int>(std::floor((guess[1] + half) / res - 0.5)) + 2;
  const int width = i1 - i0 + 1, height = j1 - j0 + 1;
  std::vector<float> patch(static_cast<std::size_t>(width) * height * layers.size());
  for (std::size_t l = 0; l < layers.size(); ++l)
    for (int j = 0; j < height; ++j)
      for (int i = 0; i < width; ++i)
        patch[(l * height + j) * width + i] = static_cast<float>(grids[l]->probability_at((i0 + i + 0.5) * res, (j0 + j + 0.5) * res));

  std::lock_guard lock(mutex_);
  const Buffer patch_buffer(context_, CL_MEM_READ_ONLY, patch.size() * sizeof(float), patch.data());
  const Buffer start_buffer(context_, CL_MEM_READ_ONLY, layer_start.size() * sizeof(cl_int), layer_start.data());
  const Buffer point_buffer(context_, CL_MEM_READ_ONLY, points.size() * sizeof(float), points.data());
  const cl_int layer_count = static_cast<cl_int>(layers.size());
  const float wt = static_cast<float>(translation_weight), inv_total = static_cast<float>(1.0 / static_cast<double>(total));
  arg(kernel_, 0, patch_buffer.mem), arg(kernel_, 1, static_cast<cl_int>(width)), arg(kernel_, 2, static_cast<cl_int>(height));
  arg(kernel_, 3, layer_count), arg(kernel_, 4, start_buffer.mem), arg(kernel_, 5, point_buffer.mem);
  arg(kernel_, 15, wt), arg(kernel_, 16, inv_total);

  Pose2 best = guess;
  double best_score = score_at(guess);
  double window_linear = linear_window, window_angular = angular_window;
  std::vector<float> scores, yaws;
  for (const auto& stage : kStages) {
    const double linear_step = stage[0], angular_step = stage[1];
    const Pose2 center = best;
    const int n = static_cast<int>(std::llround(window_linear / linear_step));
    const int m = static_cast<int>(std::llround(window_angular / angular_step));
    const int side = 2 * n + 1;
    const std::size_t count = static_cast<std::size_t>(2 * m + 1) * side * side;
    yaws.clear();
    for (int k = -m; k <= m; ++k) {
      const double yaw = center[2] + static_cast<double>(k) * angular_step, dyaw = wrap_angle(yaw - guess[2]);
      yaws.insert(yaws.end(), {static_cast<float>(std::cos(yaw)), static_cast<float>(std::sin(yaw)), static_cast<float>(rotation_weight * dyaw * dyaw), 0.0f});
    }
    const Buffer yaw_buffer(context_, CL_MEM_READ_ONLY, yaws.size() * sizeof(float), yaws.data());
    const Buffer score_buffer(context_, CL_MEM_WRITE_ONLY, count * sizeof(float), nullptr);
    arg(kernel_, 6, yaw_buffer.mem), arg(kernel_, 7, static_cast<cl_int>(side)), arg(kernel_, 8, static_cast<cl_int>(count));
    arg(kernel_, 9, static_cast<float>(center[0] / res - 0.5 - i0)), arg(kernel_, 10, static_cast<float>(center[1] / res - 0.5 - j0));
    arg(kernel_, 11, static_cast<float>(linear_step / res));
    arg(kernel_, 12, static_cast<float>(center[0] - guess[0])), arg(kernel_, 13, static_cast<float>(center[1] - guess[1]));
    arg(kernel_, 14, static_cast<float>(linear_step)), arg(kernel_, 17, score_buffer.mem);
    const std::size_t local = 64, global = (count + local - 1) / local * local;
    check(clEnqueueNDRangeKernel(queue_, kernel_, 1, nullptr, &global, &local, 0, nullptr, nullptr), "clEnqueueNDRangeKernel");
    scores.resize(count);
    check(clEnqueueReadBuffer(queue_, score_buffer.mem, CL_TRUE, 0, count * sizeof(float), scores.data(), 0, nullptr, nullptr), "clEnqueueReadBuffer");
    const float top = *std::max_element(scores.begin(), scores.end());
    // shortcut: 점수가 거의 같은 후보가 아주 많으면 (지도 밖 · 모르는 곳만 보일 때) 다시 매기기가 느려진다 — 그때는 후보 묶음마다 줄인다
    for (std::size_t gid = 0; gid < count; ++gid) {  // match_layers 와 같은 순서 · 같은 비교
      if (scores[gid] < top - kNearTie) continue;
      const int k = static_cast<int>(gid / (side * side)) - m, rest = static_cast<int>(gid % (side * side));
      const int i = rest / side - n, j = rest % side - n;
      const double yaw = center[2] + static_cast<double>(k) * angular_step;
      const double x = center[0] + static_cast<double>(i) * linear_step, y = center[1] + static_cast<double>(j) * linear_step;
      const double value = candidate(x, y, yaw);
      if (value > best_score) best = {x, y, yaw}, best_score = value;
    }
    window_linear = linear_step / 2.0;
    window_angular = angular_step / 2.0;
  }
  return std::pair(best, best_score);
}

}  // namespace srf_cartographer
#endif  // SRF_ENGINE_HAS_OPENCL
