#include "voxel_map_tools/dynamic_filter.hpp"
#include <algorithm>
#include <array>
#include <atomic>
#include <cmath>
#include <exception>
#include <limits>
#include <stdexcept>
#include <thread>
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
  if (ground_protection_height_m &&
      (!std::isfinite(*ground_protection_height_m) || *ground_protection_height_m < 0))
    throw std::invalid_argument("ground_protection_height_m must be finite and nonnegative");
  if (backend != "freedom" && backend != "raycast")
    throw std::invalid_argument("dynamic_removal.backend must be freedom or raycast");
  if (!sensor_origin_imu.allFinite() || sensor_origin_imu.cwiseAbs().maxCoeff()>10 ||
      !sensor_rotation_imu.coeffs().allFinite() || std::abs(sensor_rotation_imu.norm()-1)>1e-6)
    throw std::invalid_argument("invalid LiDAR to IMU extrinsic");
  if (backend == "freedom") {
    freedom.validate();
    return;
  }
  if (!ray_optimization && ray_threads != 1)
    throw std::invalid_argument(
        "ray_threads must be 1 when ray_optimization is false");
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
      ray_stride_scans < 1 || ray_threads < 1 || ray_threads > 64 ||
      min_free_span_sec < time_bin_sec)
    throw std::invalid_argument("inconsistent dynamic-removal options");
}
struct DynamicFilter::Impl {
  struct Cell {
    Eigen::Vector3d center = Eigen::Vector3d::Zero();
    std::uint64_t count = 0;
    std::vector<std::int64_t> hits, free;
    bool removed = false;
    std::size_t id = 0;
  };
  struct Block {
    std::size_t id = 0;
    std::vector<Cell *> cells;
  };
  struct RayResult {
    std::vector<Cell *> free;
    std::uint64_t rays = 0, hit_queries = 0, skipped_blocks = 0;
  };
  struct RayCache {
    // A generation belongs to one task, even if a time bin spans batches.
    std::uint64_t generation = 0;
    std::vector<std::uint64_t> cell_seen, block_seen;
    std::vector<unsigned char> done;
    std::vector<std::size_t> remaining;
    RayCache(std::size_t cells, std::size_t blocks)
        : cell_seen(cells, 0), block_seen(blocks, 0), done(cells, 0),
          remaining(blocks, 0) {}
    void begin() {
      if (++generation == 0) {
        std::fill(cell_seen.begin(), cell_seen.end(), 0);
        std::fill(block_seen.begin(), block_seen.end(), 0);
        generation = 1;
      }
    }
  };
  DynamicOptions o;
  std::unordered_map<Key, Cell, Hash> cells;
  std::unordered_map<Key, Block, Hash> blocks;
  std::vector<std::unique_ptr<RayCache>> caches;
  std::uint64_t cached_hit_queries = 0, skipped_blocks = 0;
  int used_threads = 0;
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
  void trace(const Eigen::Vector3d &origin, const Eigen::Vector3d &endpoint,
             std::int64_t bin, RayCache &cache, RayResult &result) const {
    Eigen::Vector3d direction = endpoint - origin;
    double range = direction.norm();
    const double end = std::min(o.max_range_m, range - o.endpoint_margin_m);
    if (end <= o.min_range_m)
      return;
    direction /= range;
    ++result.rays;
    const double block = o.voxel_m * 4;
    // Traverse sparse coarse blocks; test the actual occupied centroid, not an
    // entire voxel as free. Padded neighbor blocks protect boundary-crossing
    // tubes.
    Key k = index(origin + direction * o.min_range_m, block);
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
    double at = o.min_range_m;
    while (at <= end) {
      // Neighbor search is limited to centroids whose narrow tube can cross this
      // block. It avoids classifying a wall merely because a ray clips its voxel.
      auto visit = [&](const Key &b) {
        const auto &read_blocks = blocks;
        auto it = read_blocks.find(b);
        if (it == read_blocks.end())
          return;
        const auto &block_data = it->second;
        const auto block_id = block_data.id;
        if (cache.block_seen[block_id] != cache.generation) {
          cache.block_seen[block_id] = cache.generation;
          cache.remaining[block_id] = block_data.cells.size();
        }
        auto &remaining = cache.remaining[block_id];
        if (!remaining) {
          ++result.skipped_blocks;
          return;
        }
        for (auto *c : block_data.cells) {
          const auto id = c->id;
          if (cache.cell_seen[id] != cache.generation) {
            cache.cell_seen[id] = cache.generation;
            cache.done[id] = 0;
            // Existing votes from an earlier batch in the same time bin count
            // once. Workers never modify shared cells while traversing rays.
            bool blocked = !c->free.empty() && c->free.back() == bin;
            if (!blocked) {
              ++result.hit_queries;
              const auto h = std::lower_bound(c->hits.begin(), c->hits.end(), bin);
              const auto gap = std::int64_t(std::ceil(
                  o.occupied_time_margin_sec / o.time_bin_sec));
              blocked = (h != c->hits.end() && *h - bin <= gap) ||
                        (h != c->hits.begin() && bin - *std::prev(h) <= gap);
            }
            if (blocked) {
              cache.done[id] = 1;
              --remaining;
            }
          }
          if (cache.done[id])
            continue;
          Eigen::Vector3d v = c->center - origin;
          const double along = v.dot(direction);
          if (along < o.min_range_m || along > end ||
              (v - direction * along).squaredNorm() >
                  o.ray_tolerance_m * o.ray_tolerance_m)
            continue;
          cache.done[id] = 1;
          --remaining;
          result.free.push_back(c);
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
        if (std::min(v1, v2) - lo <= o.ray_tolerance_m)
          offsets[i][sizes[i]++] = -1;
        if (hi - std::max(v1, v2) <= o.ray_tolerance_m)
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
};
DynamicFilter::DynamicFilter(const DynamicOptions &o) : impl_(new Impl(o)) {
  auto legacy = o; legacy.backend = "raycast";
  legacy.validate();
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
    auto it = a.blocks.try_emplace(index(c.center, a.o.voxel_m * 4));
    if (it.second) it.first->second.id = a.blocks.size() - 1;
    it.first->second.cells.push_back(&c);
  }
  std::size_t id = 0;
  for (auto &kv : a.cells) kv.second.id = id++;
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
      for (auto *c : it->second.cells) {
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
void DynamicFilter::ray_scans(const std::vector<RayScan> &scans) {
  auto &a = *impl_;
  if (!a.prepared || a.finished)
    throw std::logic_error("dynamic ray phase");
  if (scans.empty()) return;
  double last_time = a.last_ray;
  struct Task {
    std::size_t begin, end;
    std::int64_t bin;
    Impl::RayResult result;
    std::exception_ptr error;
  };
  std::vector<Task> tasks;
  for (std::size_t i = 0; i < scans.size(); ++i) {
    const auto &scan = scans[i];
    const auto bin = a.bin(scan.time);
    if (scan.time < last_time)
      throw std::invalid_argument("dynamic ray times must increase");
    last_time = scan.time;
    if (!scan.origin.allFinite())
      throw std::invalid_argument("invalid ray origin");
    for (const auto &p : scan.endpoints)
      if (!p.allFinite()) throw std::invalid_argument("invalid ray endpoint");
    if (tasks.empty() || tasks.back().bin != bin)
      tasks.push_back({i, i + 1, bin, {}, {}});
    else
      tasks.back().end = i + 1;
  }
  if (!a.o.ray_optimization) {
    for (const auto &scan : scans)
      for (const auto &p : scan.endpoints)
        ray(scan.origin, p, scan.time);
    a.used_threads = 1;
    a.last_ray = last_time;
    return;
  }
  const auto workers = std::min(std::size_t(a.o.ray_threads), tasks.size());
  while (a.caches.size() < workers)
    a.caches.emplace_back(new Impl::RayCache(a.cells.size(), a.blocks.size()));
  std::atomic<std::size_t> next{0};
  auto work = [&](std::size_t worker) {
    auto &cache = *a.caches[worker];
    for (;;) {
      const auto n = next.fetch_add(1, std::memory_order_relaxed);
      if (n >= tasks.size()) return;
      auto &task = tasks[n];
      try {
        cache.begin();
        for (auto i = task.begin; i < task.end; ++i)
          for (const auto &p : scans[i].endpoints)
            a.trace(scans[i].origin, p, task.bin, cache, task.result);
      } catch (...) {
        task.error = std::current_exception();
      }
    }
  };
  std::vector<std::thread> threads;
  try {
    for (std::size_t i = 1; i < workers; ++i)
      threads.emplace_back(work, i);
  } catch (...) {
    for (auto &thread : threads)
      thread.join();
    throw;
  }
  work(0);
  for (auto &thread : threads)
    thread.join();
  for (const auto &task : tasks)
    if (task.error) std::rethrow_exception(task.error);
  // One task owns each bin; merge complete jobs in ascending time order so
  // hit/free ratio, spans, same-bin de-duplication and statistics are unchanged.
  for (const auto &task : tasks) {
    a.rays += task.result.rays;
    a.cached_hit_queries += task.result.hit_queries;
    a.skipped_blocks += task.result.skipped_blocks;
    for (auto *cell : task.result.free) {
      append(cell->free, task.bin);
      ++a.contradictions;
    }
  }
  a.used_threads = std::max(a.used_threads, int(workers));
  a.last_ray = last_time;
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
  a.caches.clear();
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
  n["ray_optimization"] = a.o.ray_optimization;
  n["ray_threads_requested"] = a.o.ray_threads;
  n["ray_threads_used"] = a.used_threads;
  n["cached_hit_time_queries"] = a.cached_hit_queries;
  n["completed_block_skips"] = a.skipped_blocks;
  return n;
}
} // namespace voxel_map_tools
