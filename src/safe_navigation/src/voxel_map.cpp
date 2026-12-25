#include "safe_navigation/voxel_map.hpp"

#include <algorithm>
#include <cmath>
#include <fstream>
#include <limits>
#include <sstream>
#include <stdexcept>

namespace safe_navigation
{
static double obstacleDistance(const Obstacle & o, double x, double y)
{
  const double dx = x - o.x, dy = y - o.y;
  if (o.round) {return std::max(0.0, std::hypot(dx, dy) - o.sx / 2);}
  const double c = std::cos(o.yaw), s = std::sin(o.yaw);
  return std::hypot(std::max(0.0, std::abs(c * dx + s * dy) - o.sx / 2),
           std::max(0.0, std::abs(-s * dx + c * dy) - o.sy / 2));
}

void VoxelMap::load(const std::string & dir, double res)
{
  std::ifstream f(dir + "/heightmap.pgm", std::ios::binary);
  if (!f) {throw std::runtime_error("cannot open " + dir + "/heightmap.pgm");}
  std::string magic; int w = 0, h = 0, maxv = 0;
  f >> magic >> w >> h >> maxv; f.get();
  if (magic != "P5" || w != h || w < 2 || maxv != 255) {throw std::runtime_error("heightmap.pgm has an unexpected format");}
  std::vector<unsigned char> raw(static_cast<size_t>(w) * h);
  f.read(reinterpret_cast<char *>(raw.data()), raw.size());
  if (!f) {throw std::runtime_error("heightmap.pgm is cut short");}
  hn_ = w; h_.resize(raw.size());
  std::transform(raw.begin(), raw.end(), h_.begin(), [](unsigned char v) {return v / 255.0 * kTerrainMax;});

  std::ifstream c(dir + "/obstacles.csv");
  if (!c) {throw std::runtime_error("cannot open " + dir + "/obstacles.csv");}
  std::string line; std::getline(c, line); obs_.clear();
  while (std::getline(c, line)) {
    std::stringstream ss(line); std::string kind, v; std::vector<double> n;
    std::getline(ss, kind, ',');
    while (std::getline(ss, v, ',')) {n.push_back(std::stod(v));}
    if (n.size() < 7) {continue;}
    obs_.push_back({kind == "tree" || kind == "mast", n[0], n[1], n[2], n[3], n[4], n[5], n[6]});
  }
  build(res);
}

void VoxelMap::makeFlat(const std::vector<Obstacle> & o, double res)
{
  hn_ = 2; h_.assign(4, 0.0f); obs_ = o; build(res);
}

// 1D squared distance transform (Felzenszwalb & Huttenlocher)
static void edt1d(const std::vector<float> & f, std::vector<float> & d, std::vector<int> & v, std::vector<float> & z, int n)
{
  int k = 0; v[0] = 0; z[0] = -1e20f; z[1] = 1e20f;
  for (int q = 1; q < n; ++q) {
    float s;
    do {
      const int r = v[k];
      s = ((f[q] + static_cast<float>(q) * q) - (f[r] + static_cast<float>(r) * r)) / (2.0f * (q - r));
    } while (s <= z[k] && --k >= 0);
    ++k; v[k] = q; z[k] = s; z[k + 1] = 1e20f;
  }
  k = 0;
  for (int q = 0; q < n; ++q) {
    while (z[k + 1] < q) {++k;}
    d[q] = static_cast<float>(q - v[k]) * (q - v[k]) + f[v[k]];
  }
}

void VoxelMap::build(double res)
{
  res_ = res; nx_ = static_cast<int>(2 * kHalf / res); nz_ = static_cast<int>(kCeiling / res);
  dist_.assign(static_cast<size_t>(nx_) * nx_ * nz_, 1e9f);
  std::vector<float> top(static_cast<size_t>(nx_) * nx_);
  for (int j = 0; j < nx_; ++j) {
    for (int i = 0; i < nx_; ++i) {
      const double x0 = -kHalf + i * res, y0 = -kHalf + j * res;
      double t = 0;
      for (double a : {0.0, 0.5, 1.0}) {for (double b : {0.0, 0.5, 1.0}) {t = std::max(t, ground(x0 + a * res, y0 + b * res));}}
      top[j * nx_ + i] = t;
    }
  }
  for (const auto & o : obs_) {
    const double r = 0.5 * std::hypot(o.sx, o.sy) + 2 * res;
    for (int j = std::max(0, int((o.y - r + kHalf) / res)); j <= std::min(nx_ - 1, int((o.y + r + kHalf) / res)); ++j) {
      for (int i = std::max(0, int((o.x - r + kHalf) / res)); i <= std::min(nx_ - 1, int((o.x + r + kHalf) / res)); ++i) {
        if (obstacleDistance(o, -kHalf + (i + .5) * res, -kHalf + (j + .5) * res) < 0.7 * res) {
          top[j * nx_ + i] = std::max<float>(top[j * nx_ + i], o.top);
        }
      }
    }
  }
  for (int k = 0; k < nz_; ++k) {
    for (size_t c = 0; c < top.size(); ++c) {if (k * res < top[c] || k == 0) {dist_[k * top.size() + c] = 0;}}
  }
  const int n = std::max(nx_, nz_);
  std::vector<float> f(n), d(n), z(n + 1); std::vector<int> v(n);
  auto pass = [&](size_t count, auto start, size_t stride, int len) {
      for (size_t c = 0; c < count; ++c) {
        const size_t s = start(c);
        for (int q = 0; q < len; ++q) {f[q] = dist_[s + q * stride];}
        edt1d(f, d, v, z, len);
        for (int q = 0; q < len; ++q) {dist_[s + q * stride] = d[q];}
      }
    };
  const size_t N = nx_;
  pass(N * nz_, [N](size_t c) {return c * N;}, 1, nx_);
  pass(N * nz_, [N](size_t c) {return (c / N) * N * N + c % N;}, N, nx_);
  pass(N * N, [](size_t c) {return c;}, N * N, nz_);
  // cell centres are half a cell from the solid face
  for (auto & q : dist_) {q = q <= 0 ? 0.0f : std::max(0.0f, static_cast<float>((std::sqrt(q) - 0.5) * res));}
}

double VoxelMap::ground(double x, double y) const
{
  const double c = std::clamp((x + kHalf) / (2 * kHalf) * (hn_ - 1), 0.0, hn_ - 1.001);
  const double r = std::clamp((kHalf - y) / (2 * kHalf) * (hn_ - 1), 0.0, hn_ - 1.001);
  const int c0 = c, r0 = r; const double a = c - c0, b = r - r0;
  auto H = [&](int rr, int cc) {return h_[rr * hn_ + cc];};
  return (H(r0, c0) * (1 - a) + H(r0, c0 + 1) * a) * (1 - b) + (H(r0 + 1, c0) * (1 - a) + H(r0 + 1, c0 + 1) * a) * b;
}

double VoxelMap::slope(double x, double y) const
{
  return std::hypot(ground(x + 1.5, y) - ground(x - 1.5, y), ground(x, y + 1.5) - ground(x, y - 1.5)) / 3.0;
}

double VoxelMap::distance(const Eigen::Vector3d & p) const
{
  const double fx = std::clamp((p.x() + kHalf) / res_ - .5, 0.0, nx_ - 1.001);
  const double fy = std::clamp((p.y() + kHalf) / res_ - .5, 0.0, nx_ - 1.001);
  const double fz = std::clamp(p.z() / res_ - .5, 0.0, nz_ - 1.001);
  const int i = fx, j = fy, k = fz; const double a = fx - i, b = fy - j, c = fz - k;
  auto l = [&](int jj, int kk) {return at(i, jj, kk) * (1 - a) + at(i + 1, jj, kk) * a;};
  return (l(j, k) * (1 - b) + l(j + 1, k) * b) * (1 - c) + (l(j, k + 1) * (1 - b) + l(j + 1, k + 1) * b) * c;
}

double VoxelMap::horizontalObstacleDistance(double x, double y) const
{
  double best = 1e9;
  for (const auto & o : obs_) {best = std::min(best, obstacleDistance(o, x, y));}
  return best;
}
}  // namespace safe_navigation
