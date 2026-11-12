#include "voxel_map_tools/dynamic_filter.hpp"
#include <algorithm>
#include <array>
#include <cmath>
#include <limits>
#include <stdexcept>
#include <unordered_map>
#include <vector>
namespace voxel_map_tools {
namespace {
struct Key {
  std::int64_t x, y, z;
  bool operator==(const Key &b) const {
    return x == b.x && y == b.y && z == b.z;
  }
};
struct Hash {
  std::size_t operator()(const Key &k) const {
    return std::uint64_t(k.x) * 73856093ULL ^ std::uint64_t(k.y) * 19349663ULL ^
           std::uint64_t(k.z) * 83492791ULL;
  }
};
Key index(const Eigen::Vector3d &p, double size) {
  Eigen::Array3d v = (p / size).array().floor();
  if (!v.isFinite().all() ||
      (v.abs() > double(std::numeric_limits<std::int64_t>::max() / 4)).any())
    throw std::invalid_argument("unsafe dynamic voxel index");
  return {std::int64_t(v.x()), std::int64_t(v.y()), std::int64_t(v.z())};
}
void append(std::vector<std::int64_t> &bins, std::int64_t bin) {
  if (bins.empty() || bins.back() != bin)
    bins.push_back(bin);
}
} // namespace
void DynamicOptions::validate() const {
  for (double v : {voxel_m, ray_tolerance_m, endpoint_margin_m, min_range_m,
                   max_range_m, time_bin_sec, min_free_span_sec})
    if (!std::isfinite(v) || v <= 0)
      throw std::invalid_argument("invalid dynamic-removal distance/time");
  if (!std::isfinite(min_free_ratio) || min_free_ratio < 0 ||
      min_free_ratio > 1 || !std::isfinite(occupied_time_margin_sec) ||
      occupied_time_margin_sec < 0 || !sensor_origin_imu.allFinite() ||
      sensor_origin_imu.cwiseAbs().maxCoeff() > 10 ||
      max_range_m <= min_range_m + endpoint_margin_m ||
      ray_tolerance_m > voxel_m || voxel_m < .02 ||
      max_range_m / voxel_m > 100000 || min_free_bins < 2 ||
      ray_stride_scans < 1 || min_free_span_sec < time_bin_sec)
    throw std::invalid_argument("inconsistent dynamic-removal options");
}
struct DynamicFilter::Impl {
  struct Cell {
    Eigen::Vector3d center = Eigen::Vector3d::Zero();
    std::uint64_t count = 0;
    std::vector<std::int64_t> hits, free;
    bool removed = false;
  };
  DynamicOptions o;
  std::unordered_map<Key, Cell, Hash> cells;
  std::unordered_map<Key, std::vector<Cell *>, Hash> blocks;
  bool prepared = false, finished = false;
  double last_hit = -1, last_ray = -1;
  std::uint64_t rays = 0, contradictions = 0, removed_count = 0;
  explicit Impl(const DynamicOptions &v) : o(v) {}
  std::int64_t bin(double t) const {
    if (!std::isfinite(t) || t < 0 ||
        t / o.time_bin_sec >
            double(std::numeric_limits<std::int64_t>::max() / 4))
      throw std::invalid_argument("invalid dynamic-removal relative timestamp");
    return std::int64_t(std::floor(t / o.time_bin_sec));
  }
};
DynamicFilter::DynamicFilter(const DynamicOptions &o) : impl_(new Impl(o)) {
  o.validate();
}
DynamicFilter::~DynamicFilter() = default;
void DynamicFilter::hit(const Eigen::Vector3d &p, double t) {
  auto &a = *impl_;
  if (a.prepared)
    throw std::logic_error("dynamic hits after prepare");
  const auto b = a.bin(t);
  if (t < a.last_hit)
    throw std::invalid_argument("dynamic timestamps must increase");
  a.last_hit = t;
  auto &c = a.cells[index(p, a.o.voxel_m)];
  c.center += p;
  ++c.count;
  append(c.hits, b);
}
void DynamicFilter::prepare() {
  auto &a = *impl_;
  if (a.prepared)
    throw std::logic_error("dynamic prepare repeated");
  for (auto &kv : a.cells) {
    auto &c = kv.second;
    c.center /= double(c.count);
    a.blocks[index(c.center, a.o.voxel_m * 4)].push_back(&c);
  }
  a.prepared = true;
}
void DynamicFilter::ray(const Eigen::Vector3d &origin,
                        const Eigen::Vector3d &endpoint, double t) {
  auto &a = *impl_;
  if (!a.prepared || a.finished)
    throw std::logic_error("dynamic ray phase");
  const auto bin = a.bin(t);
  if (t < a.last_ray)
    throw std::invalid_argument("dynamic ray times must increase");
  a.last_ray = t;
  if (!origin.allFinite() || !endpoint.allFinite())
    throw std::invalid_argument("invalid ray coordinate");
  Eigen::Vector3d direction = endpoint - origin;
  double range = direction.norm();
  const double end = std::min(a.o.max_range_m, range - a.o.endpoint_margin_m);
  if (end <= a.o.min_range_m)
    return;
  direction /= range;
  ++a.rays;
  const double block = a.o.voxel_m * 4;
  // Traverse sparse coarse blocks; test the actual occupied centroid, not an
  // entire voxel as free. Padded neighbor blocks protect boundary-crossing
  // tubes.
  Key k = index(origin + direction * a.o.min_range_m, block);
  std::array<int, 3> step;
  std::array<double, 3> next, delta;
  std::int64_t *coords[3] = {&k.x, &k.y, &k.z};
  for (int i = 0; i < 3; ++i) {
    step[i] = direction[i] > 0 ? 1 : -1;
    if (std::abs(direction[i]) < 1e-12) {
      next[i] = delta[i] = std::numeric_limits<double>::infinity();
      continue;
    }
    next[i] =
        ((double(*coords[i]) + (step[i] > 0 ? 1. : 0.)) * block - origin[i]) /
        direction[i];
    delta[i] = block / std::abs(direction[i]);
  }
  double at = a.o.min_range_m;
  while (at <= end) {
    // Neighbor search is limited to centroids whose narrow tube can cross this
    // block. It avoids classifying a wall merely because a ray clips its voxel.
    auto visit = [&](const Key &b) {
      auto it = a.blocks.find(b);
      if (it == a.blocks.end())
        return;
      for (auto *c : it->second) {
        if (!c->free.empty() && c->free.back() == bin)
          continue;
        Eigen::Vector3d v = c->center - origin;
        const double along = v.dot(direction);
        if (along < a.o.min_range_m || along > end ||
            (v - direction * along).squaredNorm() >
                a.o.ray_tolerance_m * a.o.ray_tolerance_m)
          continue;
        // A return at/near this time vetoes free evidence, independent of the
        // number of returns. Thus a 10s stationary person is NOT frozen static.
        auto h = std::lower_bound(c->hits.begin(), c->hits.end(), bin);
        const auto gap = std::int64_t(
            std::ceil(a.o.occupied_time_margin_sec / a.o.time_bin_sec));
        if ((h != c->hits.end() && *h - bin <= gap) ||
            (h != c->hits.begin() && bin - *std::prev(h) <= gap))
          continue;
        append(c->free, bin);
        ++a.contradictions;
      }
    };
    // 27 coarse lookups would be costly for every return. Ray tubes crossing a
    // side boundary inspect only the needed neighbors at this segment midpoint.
    const double stop = std::min({end, next[0], next[1], next[2]});
    std::array<std::array<int, 3>, 3> offsets{};
    std::array<int, 3> sizes{1, 1, 1};
    for (int i = 0; i < 3; ++i) {
      offsets[i][0] = 0;
      double lo = double(*coords[i]) * block, hi = lo + block;
      // Endpoint tests cover even a segment that starts/ends near a boundary.
      double v1 = origin[i] + direction[i] * at,
             v2 = origin[i] + direction[i] * stop;
      if (std::min(v1, v2) - lo <= a.o.ray_tolerance_m)
        offsets[i][sizes[i]++] = -1;
      if (hi - std::max(v1, v2) <= a.o.ray_tolerance_m)
        offsets[i][sizes[i]++] = 1;
    }
    for (int x = 0; x < sizes[0]; ++x)
      for (int y = 0; y < sizes[1]; ++y)
        for (int z = 0; z < sizes[2]; ++z)
          visit(
              {k.x + offsets[0][x], k.y + offsets[1][y], k.z + offsets[2][z]});
    int axis = int(std::min_element(next.begin(), next.end()) - next.begin());
    at = next[axis];
    *coords[axis] += step[axis];
    next[axis] += delta[axis];
  }
}
void DynamicFilter::finish() {
  auto &a = *impl_;
  if (!a.prepared || a.finished)
    throw std::logic_error("dynamic finish phase");
  for (auto &kv : a.cells) {
    auto &c = kv.second;
    c.removed =
        c.free.size() >= std::size_t(a.o.min_free_bins) &&
        double(c.free.size()) / double(c.free.size() + c.hits.size()) + 1e-12 >=
            a.o.min_free_ratio &&
        double(c.free.back() - c.free.front()) * a.o.time_bin_sec + 1e-9 >=
            a.o.min_free_span_sec;
    if (c.removed)
      ++a.removed_count;
  }
  a.finished = true;
  a.blocks.clear();
}
bool DynamicFilter::removed(const Eigen::Vector3d &p) const {
  const auto &a = *impl_;
  if (!a.finished)
    throw std::logic_error("dynamic decision before finish");
  auto it = a.cells.find(index(p, a.o.voxel_m));
  return it != a.cells.end() && it->second.removed;
}
YAML::Node DynamicFilter::statistics() const {
  const auto &a = *impl_;
  YAML::Node n;
  n["occupied_voxels"] = a.cells.size();
  n["candidate_dynamic_voxels"] = a.removed_count;
  n["tested_rays"] = a.rays;
  n["independent_free_bin_votes"] = a.contradictions;
  return n;
}
} // namespace voxel_map_tools
