#include "srf_cartographer/pose_graph.hpp"

#include <algorithm>
#include <cmath>

namespace srf_cartographer {
namespace {

using Vec3 = std::array<double, 3>;
using Mat3 = std::array<Vec3, 3>;

Vec3 mul(const Mat3& m, const Vec3& v) {
  return {m[0][0] * v[0] + m[0][1] * v[1] + m[0][2] * v[2], m[1][0] * v[0] + m[1][1] * v[1] + m[1][2] * v[2],
          m[2][0] * v[0] + m[2][1] * v[1] + m[2][2] * v[2]};
}
Vec3 mul_t(const Mat3& m, const Vec3& v) {  // mᵀ v
  return {m[0][0] * v[0] + m[1][0] * v[1] + m[2][0] * v[2], m[0][1] * v[0] + m[1][1] * v[1] + m[2][1] * v[2],
          m[0][2] * v[0] + m[1][2] * v[1] + m[2][2] * v[2]};
}

struct Linearized {
  Mat3 a, b;  // ∂e/∂from, ∂e/∂to
  Vec3 e, w;  // 오차, 가중 (1/σ²)
};

Linearized linearize(const std::vector<Pose2>& poses, const PoseGraphEdge& edge) {
  const Pose2& p = poses[edge.from];
  const Pose2& q = poses[edge.to];
  const double ci = std::cos(p[2]), si = std::sin(p[2]), cz = std::cos(edge.measured[2]), sz = std::sin(edge.measured[2]);
  const double dx = q[0] - p[0], dy = q[1] - p[1];
  const double lx = ci * dx + si * dy, ly = -si * dx + ci * dy;      // Riᵀ dt
  const double gx = -si * dx + ci * dy, gy = -ci * dx - si * dy;     // dRiᵀ/dθ dt
  // Rzᵀ Riᵀ (2x2)
  const double r00 = cz * ci - sz * si, r01 = cz * si + sz * ci, r10 = -sz * ci - cz * si, r11 = -sz * si + cz * ci;
  Linearized out;
  const double ex = lx - edge.measured[0], ey = ly - edge.measured[1];
  out.e = {cz * ex + sz * ey, -sz * ex + cz * ey, wrap_angle(q[2] - p[2] - edge.measured[2])};
  out.a = Mat3{Vec3{-r00, -r01, cz * gx + sz * gy}, Vec3{-r10, -r11, -sz * gx + cz * gy}, Vec3{0.0, 0.0, -1.0}};
  out.b = Mat3{Vec3{r00, r01, 0.0}, Vec3{r10, r11, 0.0}, Vec3{0.0, 0.0, 1.0}};
  double chi2 = 0.0;
  for (int k = 0; k < 3; ++k) out.w[k] = 1.0 / (edge.sigma[k] * edge.sigma[k]), chi2 += out.w[k] * out.e[k] * out.e[k];
  if (edge.kernel > 0.0) {
    const double scale = std::min(1.0, 2.0 * edge.kernel / (edge.kernel + chi2));
    for (double& w : out.w) w *= scale * scale;
  }
  return out;
}

}  // namespace

Pose2 edge_error(const std::vector<Pose2>& poses, const PoseGraphEdge& edge) {
  const Vec3 e = linearize(poses, edge).e;
  return {e[0], e[1], e[2]};
}

void optimize_pose_graph(std::vector<Pose2>& poses, const std::vector<PoseGraphEdge>& edges, int iterations) {
  const std::size_t n = poses.size();
  if (n < 2 || edges.empty()) return;
  constexpr double kAnchor = 1e9;  // 첫 마디를 묶는 무게
  std::vector<Linearized> lin(edges.size());
  std::vector<Vec3> b(n), x(n), r(n), z(n), p(n), hp(n), diag(n);
  const auto multiply = [&](const std::vector<Vec3>& v, std::vector<Vec3>& out) {  // out = H v
    std::fill(out.begin(), out.end(), Vec3{0.0, 0.0, 0.0});
    for (std::size_t k = 0; k < edges.size(); ++k) {
      const auto& l = lin[k];
      Vec3 jv = mul(l.a, v[edges[k].from]);
      const Vec3 bv = mul(l.b, v[edges[k].to]);
      for (int c = 0; c < 3; ++c) jv[c] = l.w[c] * (jv[c] + bv[c]);
      const Vec3 fa = mul_t(l.a, jv), fb = mul_t(l.b, jv);
      for (int c = 0; c < 3; ++c) out[edges[k].from][c] += fa[c], out[edges[k].to][c] += fb[c];
    }
    for (int c = 0; c < 3; ++c) out[0][c] += kAnchor * v[0][c];
  };
  const auto dot = [n](const std::vector<Vec3>& u, const std::vector<Vec3>& v) {
    double s = 0.0;
    for (std::size_t i = 0; i < n; ++i) s += u[i][0] * v[i][0] + u[i][1] * v[i][1] + u[i][2] * v[i][2];
    return s;
  };
  for (int iteration = 0; iteration < iterations; ++iteration) {
    std::fill(b.begin(), b.end(), Vec3{0.0, 0.0, 0.0});
    std::fill(diag.begin(), diag.end(), Vec3{0.0, 0.0, 0.0});
    for (int c = 0; c < 3; ++c) diag[0][c] = kAnchor;
    for (std::size_t k = 0; k < edges.size(); ++k) {
      lin[k] = linearize(poses, edges[k]);
      const auto& l = lin[k];
      const Vec3 we{l.w[0] * l.e[0], l.w[1] * l.e[1], l.w[2] * l.e[2]};
      const Vec3 fa = mul_t(l.a, we), fb = mul_t(l.b, we);
      for (int c = 0; c < 3; ++c) {
        b[edges[k].from][c] -= fa[c], b[edges[k].to][c] -= fb[c];
        for (int row = 0; row < 3; ++row) {
          diag[edges[k].from][c] += l.w[row] * l.a[row][c] * l.a[row][c];
          diag[edges[k].to][c] += l.w[row] * l.b[row][c] * l.b[row][c];
        }
      }
    }
    // H x = b 를 대각 전처리 켤레 기울기로
    std::fill(x.begin(), x.end(), Vec3{0.0, 0.0, 0.0});
    r = b;
    for (std::size_t i = 0; i < n; ++i)
      for (int c = 0; c < 3; ++c) z[i][c] = diag[i][c] > 0.0 ? r[i][c] / diag[i][c] : r[i][c];
    p = z;
    double rz = dot(r, z);
    const double start = std::sqrt(dot(r, r));
    if (start < 1e-12) break;
    for (std::size_t step = 0; step < 6 * n + 50; ++step) {
      multiply(p, hp);
      const double php = dot(p, hp);
      if (php <= 0.0) break;
      const double alpha = rz / php;
      for (std::size_t i = 0; i < n; ++i)
        for (int c = 0; c < 3; ++c) x[i][c] += alpha * p[i][c], r[i][c] -= alpha * hp[i][c];
      if (std::sqrt(dot(r, r)) < 1e-9 * start) break;
      for (std::size_t i = 0; i < n; ++i)
        for (int c = 0; c < 3; ++c) z[i][c] = diag[i][c] > 0.0 ? r[i][c] / diag[i][c] : r[i][c];
      const double next = dot(r, z);
      const double beta = next / rz;
      rz = next;
      for (std::size_t i = 0; i < n; ++i)
        for (int c = 0; c < 3; ++c) p[i][c] = z[i][c] + beta * p[i][c];
    }
    double largest = 0.0;
    for (std::size_t i = 0; i < n; ++i) {
      poses[i] = {poses[i][0] + x[i][0], poses[i][1] + x[i][1], wrap_angle(poses[i][2] + x[i][2])};
      largest = std::max({largest, std::abs(x[i][0]), std::abs(x[i][1]), std::abs(x[i][2])});
    }
    if (largest < 1e-6) break;
  }
}

}  // namespace srf_cartographer
