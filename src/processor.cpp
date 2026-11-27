#include "voxel_map_tools/processor.hpp"
#include <Eigen/Geometry>
#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <fstream>
#include <iostream>
#include <limits>
#include <map>
#include <pcl/common/transforms.h>
#include <pcl/console/print.h>
#include <pcl/filters/radius_outlier_removal.h>
#include <pcl/io/pcd_io.h>
#include <pcl/segmentation/sac_segmentation.h>
#include <queue>
#include <set>
#include <unistd.h>
#include <sys/resource.h>
#include <unordered_map>
#include <vector>
namespace voxel_map_tools {
namespace fs = std::filesystem;
namespace {
using Point = pcl::PointXYZI;
using Cloud = pcl::PointCloud<Point>;
constexpr double pi = 3.14159265358979323846;
struct Key {
  std::int64_t x = 0, y = 0, z = 0;
  bool operator==(const Key &b) const {
    return x == b.x && y == b.y && z == b.z;
  }
  bool operator<(const Key &b) const {
    return std::tie(x, y, z) < std::tie(b.x, b.y, b.z);
  }
};
struct Hash {
  std::size_t operator()(const Key &k) const {
    return (std::uint64_t(k.x) * 73856093ULL) ^
           (std::uint64_t(k.y) * 19349663ULL) ^
           (std::uint64_t(k.z) * 83492791ULL);
  }
};
Key key(double x, double y, double z, double leaf) {
  auto index = [leaf](double v) {
    const double scaled = std::floor(v / leaf);
    if (!std::isfinite(scaled) ||
        std::abs(scaled) > double(std::numeric_limits<std::int64_t>::max() / 4))
      throw std::runtime_error(
          "coordinate/voxel-size ratio exceeds supported index range");
    return std::int64_t(scaled);
  };
  return {index(x), index(y), index(z)};
}
Key xy(double x, double y, double leaf) {
  auto k = key(x, y, 0, leaf);
  return k;
}
struct Sum {
  double x = 0, y = 0, z = 0, intensity = 0;
  std::uint64_t n = 0;
};
class Voxels {
public:
  explicit Voxels(double leaf) : leaf_(leaf) {}
  void add(const Point &p) {
    auto &s = data_[key(p.x, p.y, p.z, leaf_)];
    s.x += p.x;
    s.y += p.y;
    s.z += p.z;
    s.intensity += p.intensity;
    ++s.n;
  }
  std::size_t size() const { return data_.size(); }
  Cloud::Ptr cloud() const {
    Cloud::Ptr result(new Cloud);
    result->reserve(data_.size());
    for (const auto &kv : data_) {
      const auto &s = kv.second;
      Point p;
      p.x = s.x / s.n;
      p.y = s.y / s.n;
      p.z = s.z / s.n;
      p.intensity = s.intensity / s.n;
      result->push_back(p);
    }
    return result;
  }
  void save(const fs::path &path) const {
    std::ofstream out(path, std::ios::binary);
    out << "# .PCD v0.7\nVERSION 0.7\nFIELDS x y z intensity\nSIZE 4 4 4 "
           "4\nTYPE F F F F\nCOUNT 1 1 1 1\nWIDTH "
        << size() << "\nHEIGHT 1\nVIEWPOINT 0 0 0 1 0 0 0\nPOINTS " << size()
        << "\nDATA binary\n";
    for (const auto &kv : data_) {
      const auto &s = kv.second;
      float p[4] = {float(s.x / s.n), float(s.y / s.n), float(s.z / s.n),
                    float(s.intensity / s.n)};
      out.write(reinterpret_cast<const char *>(p), sizeof(p));
    }
    if (!out)
      throw std::runtime_error("cannot write " + path.string());
  }

private:
  double leaf_;
  std::unordered_map<Key, Sum, Hash> data_;
};
struct Scan {
  fs::path file;
  Eigen::Matrix4d transform;
  Eigen::Vector3d position;
  std::size_t points;
  double stamp;
};
bool under(const fs::path &path, const fs::path &root) {
  auto p = path.begin(), r = root.begin();
  for (; r != root.end(); ++r, ++p)
    if (p == path.end() || *p != *r)
      return false;
  return true;
}
std::vector<Scan> read_index(const Config &c) {
  auto manifest = YAML::LoadFile((c.input_map / "manifest.yaml").string());
  if (manifest["format"].as<std::string>() != "voxel_slam_sc_scans" ||
      manifest["version"].as<int>() != 4 ||
      manifest["frame"].as<std::string>() != "imu")
    throw std::runtime_error("expected an IMU-frame v4 scan map");
  auto index = YAML::LoadFile((c.input_map / "scans.yaml").string());
  if (!index.IsSequence() || index.size() == 0 ||
      index.size() != manifest["scan_count"].as<std::size_t>())
    throw std::runtime_error("scan count/index mismatch");
  std::vector<Scan> scans;
  for (const auto &row : index) {
    if (row["id"].as<std::size_t>() != scans.size() ||
        !row["pose"].IsSequence() || row["pose"].size() != 7)
      throw std::runtime_error("invalid scan id/pose");
    auto p = row["pose"].as<std::vector<double>>();
    Eigen::Quaterniond q(p[6], p[3], p[4], p[5]);
    Eigen::Vector3d t(p[0], p[1], p[2]);
    if (!q.coeffs().allFinite() || std::abs(q.norm() - 1) > 1e-3 ||
        !t.allFinite())
      throw std::runtime_error("invalid scan quaternion/translation");
    auto file = fs::canonical(c.input_map / row["file"].as<std::string>());
    if (!under(file, c.input_map))
      throw std::runtime_error("scan path escapes map package");
    Eigen::Matrix4d tf = Eigen::Matrix4d::Identity();
    tf.topLeftCorner<3, 3>() = q.normalized().toRotationMatrix();
    tf.topRightCorner<3, 1>() = t;
    double stamp =
        row["stamp"] ? row["stamp"].as<double>() : double(scans.size());
    if (c.dynamic.enabled && (!row["stamp"] || !std::isfinite(stamp) ||
                              (!scans.empty() && stamp <= scans.back().stamp)))
      throw std::runtime_error("dynamic removal requires finite, strictly "
                               "increasing scan timestamps");
    scans.push_back({file, tf, t, row["points"].as<std::size_t>(), stamp});
  }
  return scans;
}
Cloud::Ptr filter(const Cloud::ConstPtr &in, const Config &c) {
  // Sparse int64 indices do not depend on the volume of the bounding box.
  // PCL VoxelGrid can silently return an unfiltered cloud on int32 overflow.
  Voxels voxels(c.processing_leaf);
  for (const auto &p : *in)
    voxels.add(p);
  auto out = voxels.cloud();
  if (c.radius_filter && !out->empty()) {
    Cloud::Ptr cleaned(new Cloud);
    pcl::RadiusOutlierRemoval<Point> f;
    f.setInputCloud(out);
    f.setRadiusSearch(c.radius);
    f.setMinNeighborsInRadius(c.min_neighbors);
    f.filter(*cleaned);
    out = cleaned;
  }
  return out;
}
struct Plane {
  Eigen::Vector4d coeff = Eigen::Vector4d::Zero();
  double minx = 0, maxx = 0, miny = 0, maxy = 0;
  bool accepted = false;
  double support = 0;
  double z(double x, double y) const {
    return -(coeff[0] * x + coeff[1] * y + coeff[3]) / coeff[2];
  }
  bool supported(double x, double y, double margin) const {
    return x >= minx - margin && x <= maxx + margin && y >= miny - margin &&
           y <= maxy + margin;
  }
};
using Models = std::map<Key, Plane>;
using Hypotheses = std::map<Key, std::vector<Plane>>;
struct Counters {
  std::uint64_t input = 0, finite = 0, nonfinite = 0, core_scans = 0,
                processed = 0, known = 0, unknown = 0, ground = 0, below = 0,
                nonground = 0, obstacles = 0;
  std::uint64_t windows = 0, tiles = 0, fit_failed = 0, candidate_planes = 0,
                accepted_planes = 0;
};
Models fit_ground_candidates(const Cloud::ConstPtr &cloud, const Config &c,
                             Counters &n) {
  std::map<Key, std::vector<int>> cells;
  for (std::size_t i = 0; i < cloud->size(); ++i)
    cells[xy((*cloud)[i].x, (*cloud)[i].y, c.tile_size)].push_back(int(i));
  const bool single = c.ground_mode == "window_single";
  if (single) {
    std::vector<int> all;
    all.reserve(cloud->size());
    for (std::size_t i = 0; i < cloud->size(); ++i) all.push_back(int(i));
    cells.clear();
    if (!all.empty()) cells.emplace(Key{}, std::move(all));
  }
  Models models;
  const int neighbors = int(std::ceil(c.halo / c.tile_size));
  for (const auto &cell : cells) {
    ++n.tiles;
    const auto k = cell.first;
    const double x0 = k.x * c.tile_size, y0 = k.y * c.tile_size;
    Cloud::Ptr patch(new Cloud);
    if (single) *patch = *cloud;
    else for (int dx = -neighbors; dx <= neighbors; ++dx)
      for (int dy = -neighbors; dy <= neighbors; ++dy) {
        auto it = cells.find({k.x + dx, k.y + dy, 0});
        if (it == cells.end())
          continue;
        for (int i : it->second) {
          const auto &p = (*cloud)[i];
          if (p.x >= x0 - c.halo && p.x <= x0 + c.tile_size + c.halo &&
              p.y >= y0 - c.halo && p.y <= y0 + c.tile_size + c.halo)
            patch->push_back(p);
        }
      }
    if (patch->size() < std::size_t(c.min_support)) {
      ++n.fit_failed;
      continue;
    }
    // Remove upper samples from the first RANSAC pass to favor low surfaces.
    // A second full-patch pass retains sloping floors with a larger height
    // span.
    std::vector<float> heights;
    for (const auto &p : *patch)
      heights.push_back(p.z);
    const auto mid = heights.begin() + heights.size() * 3 / 5;
    std::nth_element(heights.begin(), mid, heights.end());
    Cloud::Ptr low(new Cloud);
    for (const auto &p : *patch)
      if (p.z <= *mid + c.fit_distance)
        low->push_back(p);
    bool found = false;
    Plane best;
    double lowest = std::numeric_limits<double>::infinity();
    for (const auto &input : std::array<Cloud::Ptr, 2>{low, patch}) {
      if (input->size() < std::size_t(c.min_support))
        continue;
      pcl::SACSegmentation<Point> seg(false);
      seg.setOptimizeCoefficients(true);
      seg.setModelType(pcl::SACMODEL_PERPENDICULAR_PLANE);
      seg.setMethodType(pcl::SAC_RANSAC);
      seg.setAxis(Eigen::Vector3f::UnitZ());
      seg.setEpsAngle(c.max_slope_deg * pi / 180);
      seg.setDistanceThreshold(c.fit_distance);
      seg.setMaxIterations(c.ransac_iterations);
      seg.setInputCloud(input);
      pcl::PointIndices inliers;
      pcl::ModelCoefficients coefficients;
      // No-model is an expected local result, reported in our counters rather
      // than as thousands of PCL errors. Other loading/writing errors stay
      // visible.
      const auto verbosity = pcl::console::getVerbosityLevel();
      pcl::console::setVerbosityLevel(pcl::console::L_ALWAYS);
      try {
        seg.segment(inliers, coefficients);
      } catch (...) {
        pcl::console::setVerbosityLevel(verbosity);
        throw;
      }
      pcl::console::setVerbosityLevel(verbosity);
      if (coefficients.values.size() != 4)
        continue;
      Plane candidate;
      for (int j = 0; j < 4; ++j)
        candidate.coeff[j] = coefficients.values[j];
      const double norm = candidate.coeff.head<3>().norm();
      if (!std::isfinite(norm) || norm < 1e-9)
        continue;
      candidate.coeff /= norm;
      if (candidate.coeff[2] < 0)
        candidate.coeff = -candidate.coeff;
      if (candidate.coeff[2] < std::cos(c.max_slope_deg * pi / 180))
        continue;
      std::size_t support = 0, central = 0;
      candidate.minx = candidate.miny = std::numeric_limits<double>::infinity();
      candidate.maxx = candidate.maxy = -candidate.minx;
      for (const auto &p : *patch) {
        const double e =
            std::abs(candidate.coeff[0] * p.x + candidate.coeff[1] * p.y +
                     candidate.coeff[2] * p.z + candidate.coeff[3]);
        if (e > c.fit_distance)
          continue;
        ++support;
        if (single || (p.x >= x0 && p.x < x0 + c.tile_size && p.y >= y0 &&
            p.y < y0 + c.tile_size)) {
          ++central;
          candidate.minx = std::min(candidate.minx, double(p.x));
          candidate.maxx = std::max(candidate.maxx, double(p.x));
          candidate.miny = std::min(candidate.miny, double(p.y));
          candidate.maxy = std::max(candidate.maxy, double(p.y));
        }
      }
      if (support < std::size_t(c.min_support) ||
          double(support) / patch->size() < c.min_ratio || central < 3)
        continue;
      candidate.support = double(central);
      const double cx = single ? (candidate.minx + candidate.maxx) / 2 : x0 + c.tile_size / 2;
      const double cy = single ? (candidate.miny + candidate.maxy) / 2 : y0 + c.tile_size / 2;
      const double z = candidate.z(cx, cy);
      if (z < lowest) {
        best = candidate;
        lowest = z;
        found = true;
      }
    }
    if (found) {
      if (!single) models.emplace(k, best);
      else {
        // One fitted plane for the whole window. The tile lookup only limits
        // application to observed ground support, and does not refit the plane.
        std::map<Key, Plane> observed;
        for (const auto &p : *patch) {
          if (std::abs(best.coeff[0]*p.x + best.coeff[1]*p.y +
                       best.coeff[2]*p.z + best.coeff[3]) > c.fit_distance) continue;
          const auto cell_key = xy(p.x, p.y, c.tile_size);
          auto it = observed.find(cell_key);
          if (it == observed.end()) {
            Plane plane = best;
            plane.support = 0;
            plane.minx = plane.miny = std::numeric_limits<double>::infinity();
            plane.maxx = plane.maxy = -plane.minx;
            it = observed.emplace(cell_key, plane).first;
          }
          auto &plane = it->second;
          ++plane.support;
          plane.minx = std::min(plane.minx, double(p.x));
          plane.maxx = std::max(plane.maxx, double(p.x));
          plane.miny = std::min(plane.miny, double(p.y));
          plane.maxy = std::max(plane.maxy, double(p.y));
        }
        for (const auto &kv : observed)
          if (kv.second.support >= 3) models.emplace(kv);
      }
      ++n.candidate_planes;
    } else
      ++n.fit_failed;
  }
  return models;
}
// Confirm AFTER merging observations across all windows. Retain competing
// heights/normals until confirmation, so a well-supported ceiling cannot
// replace a less frequently observed ground candidate before connectivity is
// checked.
Models confirm_ground(Hypotheses &hypotheses,
                      const std::vector<Eigen::Vector3d> &trajectory,
                      const Config &c, Counters &n) {
  using Node = std::pair<Key, std::size_t>;
  std::queue<Node> queue;
  const int reach = int(std::ceil(c.seed_radius / c.tile_size)) + 1;
  for (const auto &pose : trajectory) {
    const auto center = xy(pose.x(), pose.y(), c.tile_size);
    auto chosen = hypotheses.end();
    std::size_t chosen_index = 0;
    double lowest = std::numeric_limits<double>::infinity();
    for (int dx = -reach; dx <= reach; ++dx)
      for (int dy = -reach; dy <= reach; ++dy) {
        auto it = hypotheses.find({center.x + dx, center.y + dy, 0});
        if (it == hypotheses.end())
          continue;
        const double cx = (it->first.x + .5) * c.tile_size;
        const double cy = (it->first.y + .5) * c.tile_size;
        if (std::hypot(cx - pose.x(), cy - pose.y()) > c.seed_radius)
          continue;
        for (std::size_t j = 0; j < it->second.size(); ++j) {
          const double z = it->second[j].z(pose.x(), pose.y());
          const double h = pose.z() - z;
          if (h < c.sensor_height_min || h > c.sensor_height_max || z >= lowest)
            continue;
          lowest = z;
          chosen = it;
          chosen_index = j;
        }
      }
    if (chosen != hypotheses.end() && !chosen->second[chosen_index].accepted) {
      chosen->second[chosen_index].accepted = true;
      queue.push({chosen->first, chosen_index});
    }
  }
  const std::array<Key, 4> offsets = {Key{1, 0, 0}, Key{-1, 0, 0}, Key{0, 1, 0},
                                      Key{0, -1, 0}};
  while (!queue.empty()) {
    const auto node = queue.front();
    queue.pop();
    const auto k = node.first;
    const auto &a = hypotheses.at(k)[node.second];
    for (const auto &offset : offsets) {
      const Key next{k.x + offset.x, k.y + offset.y, 0};
      auto it = hypotheses.find(next);
      if (it == hypotheses.end())
        continue;
      const double x = (k.x + .5 + offset.x * .5) * c.tile_size;
      const double y = (k.y + .5 + offset.y * .5) * c.tile_size;
      for (std::size_t j = 0; j < it->second.size(); ++j) {
        auto &b = it->second[j];
        if (b.accepted)
          continue;
        const double dot =
            std::clamp(a.coeff.head<3>().dot(b.coeff.head<3>()), -1., 1.);
        if (std::abs(a.z(x, y) - b.z(x, y)) <= c.continuity_height &&
            std::acos(dot) * 180 / pi <= c.continuity_angle_deg) {
          b.accepted = true;
          queue.push({next, j});
        }
      }
    }
  }
  Models result;
  for (const auto &kv : hypotheses) {
    const Plane *best = nullptr;
    for (const auto &plane : kv.second) {
      if (!plane.accepted)
        continue;
      ++n.accepted_planes;
      if (!best || plane.support > best->support)
        best = &plane;
    }
    if (best)
      result.emplace(kv.first, *best);
  }
  return result;
}

struct Grid {
  std::unordered_map<Key, std::uint8_t, Hash> cells;
  void mark(const Point &p, double res, std::uint8_t flag) {
    cells[xy(p.x, p.y, res)] |= flag;
  }
  YAML::Node save(const fs::path &dir, const Config &c,
                  const std::vector<Scan> &scans) const {
    std::int64_t minx = std::numeric_limits<std::int64_t>::max(), miny = minx,
                 maxx = std::numeric_limits<std::int64_t>::min(), maxy = maxx;
    auto include = [&](Key k) {
      minx = std::min(minx, k.x);
      maxx = std::max(maxx, k.x);
      miny = std::min(miny, k.y);
      maxy = std::max(maxy, k.y);
    };
    for (const auto &kv : cells)
      include(kv.first);
    if (cells.empty())
      for (const auto &scan : scans)
        include(xy(scan.position.x(), scan.position.y(), c.grid_resolution));
    const double margin_cells = std::ceil(c.grid_margin / c.grid_resolution);
    if (!std::isfinite(margin_cells) ||
        margin_cells > double(std::numeric_limits<std::int64_t>::max() / 4))
      throw std::runtime_error("grid margin/resolution ratio is too large");
    const auto margin = std::int64_t(margin_cells);
    minx -= margin;
    miny -= margin;
    maxx += margin;
    maxy += margin;
    const auto width = std::uint64_t(maxx - minx + 1),
               height = std::uint64_t(maxy - miny + 1);
    if (width > c.max_grid_cells || height > c.max_grid_cells ||
        height > c.max_grid_cells / width)
      throw std::runtime_error(
          "grid exceeds grid.max_cells; change extent/resolution explicitly");
    std::vector<unsigned char> image(width * height, 205);
    std::size_t occupied = 0, free = 0;
    for (const auto &kv : cells) {
      auto pixel = (height - 1 - std::uint64_t(kv.first.y - miny)) * width +
                   std::uint64_t(kv.first.x - minx);
      if (kv.second & 2) {
        image[pixel] = 0;
        ++occupied;
      } else {
        image[pixel] = 254;
        ++free;
      }
    }
    std::ofstream out(dir / "map.pgm", std::ios::binary);
    out << "P5\n" << width << " " << height << "\n255\n";
    out.write(reinterpret_cast<const char *>(image.data()), image.size());
    if (!out)
      throw std::runtime_error("cannot write map.pgm");
    YAML::Node yaml;
    yaml["image"] = "map.pgm";
    yaml["mode"] = "trinary";
    yaml["resolution"] = c.grid_resolution;
    yaml["origin"].push_back(minx * c.grid_resolution);
    yaml["origin"].push_back(miny * c.grid_resolution);
    yaml["origin"].push_back(0.0);
    yaml["negate"] = 0;
    yaml["occupied_thresh"] = .65;
    yaml["free_thresh"] = .196;
    std::ofstream meta(dir / "map.yaml");
    meta << yaml;
    if (!meta)
      throw std::runtime_error("cannot write map.yaml");
    YAML::Node result;
    result["width"] = width;
    result["height"] = height;
    result["occupied_cells"] = occupied;
    result["free_cells"] = free;
    result["unknown_cells"] = image.size() - occupied - free;
    result["origin"] = yaml["origin"];
    return result;
  }
};
const std::array<std::string, 8> owned = {
    "map_full.pcd", "map_nonground.pcd", "map_obstacles.pcd",   "map.pgm",
    "map.yaml",     "statistics.yaml",   "resolved_config.yaml",
    "cleaned_scan_map"};
// Only replace a previously generated bundle, never an arbitrary directory.
void validate_cleaned_output(const fs::path &path) {
  if (fs::is_symlink(path) || !fs::is_directory(path))
    throw std::runtime_error("refusing to replace non-directory cleaned map");
  const auto manifest_path = path / "manifest.yaml";
  if (fs::is_symlink(manifest_path) || !fs::is_regular_file(manifest_path))
    throw std::runtime_error("cleaned map has no owned manifest");
  const auto manifest = YAML::LoadFile(manifest_path.string());
  if (manifest["generated_by"].as<std::string>("") != "voxel_map_tools/cleaned_scan_map")
    throw std::runtime_error("refusing to overwrite an unowned scan map");
  for (const auto &entry : fs::recursive_directory_iterator(path)) {
    const auto relative = fs::relative(entry.path(), path);
    const bool metadata = relative == "manifest.yaml" || relative == "scans.yaml";
    const bool scan = relative.parent_path() == "scans" &&
                      relative.extension() == ".pcd";
    if (fs::is_symlink(entry.symlink_status()) ||
        (!metadata && !scan && relative != "scans") ||
        (relative == "scans" ? !entry.is_directory() : !entry.is_regular_file()))
      throw std::runtime_error("unexpected entry in cleaned map: " + entry.path().string());
  }
}
struct Staging {
  fs::path path;
  ~Staging() {
    std::error_code ec;
    fs::remove_all(path, ec);
  }
};
void write_yaml(const fs::path &p, const YAML::Node &n) {
  std::ofstream f(p);
  f << n << "\n";
  if (!f)
    throw std::runtime_error("cannot write " + p.string());
}
} // namespace

void Config::validate() const {
  dynamic.validate();
  if (ground_mode != "window_single" && ground_mode != "window_partitioned" &&
      ground_mode != "global_partitioned")
    throw std::invalid_argument("unknown ground.mode");
  if (input_map.empty())
    throw std::invalid_argument("input_map is required");
  for (double v : {full_leaf, nonground_leaf, obstacles_leaf, processing_leaf,
                   radius, tile_size, max_slope_deg, fit_distance, min_ratio,
                   seed_radius, sensor_height_min, sensor_height_max,
                   continuity_height, continuity_angle_deg, remove_height,
                   free_height, obstacle_min, obstacle_max, grid_resolution})
    if (!std::isfinite(v) || v <= 0)
      throw std::invalid_argument(
          "distance/angle/ratio parameters must be finite and positive");
  if (!std::isfinite(halo) || halo < 0 || halo > tile_size ||
      !std::isfinite(grid_margin) || grid_margin < 0 || window_scans < 1 ||
      stride_scans < 1 || stride_scans > window_scans || min_neighbors < 1 ||
      min_support < 3 || ransac_iterations < 1 || min_ratio > 1 ||
      max_slope_deg >= 89 || continuity_angle_deg > 90 ||
      sensor_height_max < sensor_height_min || obstacle_max < obstacle_min ||
      obstacle_min < remove_height || max_grid_cells < 1)
    throw std::invalid_argument("inconsistent processing parameters");
  // A shared boundary is allowed: Grid::save gives occupied evidence priority.
  // Positive-width overlap with the protected/free ground band remains invalid.
  if (seed_radius / tile_size > 1000 || free_height > remove_height ||
      free_height > obstacle_min)
    throw std::invalid_argument(
        "unsafe seed search size or overlapping free/obstacle height bands");
  if (!save_full && !save_nonground && !save_obstacles && !save_grid && !save_cleaned_scans)
    throw std::invalid_argument("select at least one output");
}
YAML::Node Config::yaml() const {
  YAML::Node n;
  n["input_map"] = input_map.string();
  n["output_dir"] = output_dir.string();
#define FIELD(group, key, value) n[group][key] = value
  FIELD("outputs", "save_full", save_full);
  FIELD("outputs", "save_nonground", save_nonground);
  FIELD("outputs", "save_obstacles", save_obstacles);
  FIELD("outputs", "save_grid", save_grid);
  FIELD("outputs", "save_cleaned_scans", save_cleaned_scans);
  FIELD("outputs", "full_leaf_m", full_leaf);
  FIELD("outputs", "nonground_leaf_m", nonground_leaf);
  FIELD("outputs", "obstacles_leaf_m", obstacles_leaf);
  FIELD("window", "scans", window_scans);
  FIELD("window", "stride_scans", stride_scans);
  FIELD("preprocess", "leaf_m", processing_leaf);
  FIELD("preprocess", "radius_filter_enabled", radius_filter);
  FIELD("preprocess", "radius_m", radius);
  FIELD("preprocess", "min_neighbors", min_neighbors);
  FIELD("ground", "mode", ground_mode);
  FIELD("ground", "tile_size_m", tile_size);
  FIELD("ground", "halo_m", halo);
  FIELD("ground", "max_slope_deg", max_slope_deg);
  FIELD("ground", "fit_distance_m", fit_distance);
  FIELD("ground", "min_support", min_support);
  FIELD("ground", "min_inlier_ratio", min_ratio);
  FIELD("ground", "ransac_iterations", ransac_iterations);
  FIELD("ground", "seed_radius_m", seed_radius);
  FIELD("ground", "sensor_height_min_m", sensor_height_min);
  FIELD("ground", "sensor_height_max_m", sensor_height_max);
  FIELD("ground", "continuity_height_m", continuity_height);
  FIELD("ground", "continuity_angle_deg", continuity_angle_deg);
  FIELD("ground", "remove_height_m", remove_height);
  FIELD("ground", "free_height_m", free_height);
  FIELD("obstacles", "min_height_m", obstacle_min);
  FIELD("obstacles", "max_height_m", obstacle_max);
  FIELD("grid", "resolution_m", grid_resolution);
  FIELD("grid", "margin_m", grid_margin);
  FIELD("grid", "max_cells", max_grid_cells);
  FIELD("dynamic_removal", "enabled", dynamic.enabled);
  FIELD("dynamic_removal", "protect_ground", dynamic.protect_ground);
  FIELD("dynamic_removal", "ground_protection_height_m",
        dynamic.ground_protection_height_m.value_or(free_height));
  FIELD("dynamic_removal", "backend", dynamic.backend);
  if (dynamic.backend=="freedom") n["dynamic_removal"]["freedom"]=dynamic.freedom.yaml();
  if (dynamic.backend=="raycast") {
  FIELD("dynamic_removal", "min_free_ratio", dynamic.min_free_ratio);
  FIELD("dynamic_removal", "voxel_m", dynamic.voxel_m);
  FIELD("dynamic_removal", "ray_tolerance_m", dynamic.ray_tolerance_m);
  FIELD("dynamic_removal", "endpoint_margin_m", dynamic.endpoint_margin_m);
  FIELD("dynamic_removal", "min_range_m", dynamic.min_range_m);
  FIELD("dynamic_removal", "max_range_m", dynamic.max_range_m);
  FIELD("dynamic_removal", "time_bin_sec", dynamic.time_bin_sec);
  FIELD("dynamic_removal", "min_free_bins", dynamic.min_free_bins);
  FIELD("dynamic_removal", "min_free_span_sec", dynamic.min_free_span_sec);
  FIELD("dynamic_removal", "occupied_time_margin_sec",
        dynamic.occupied_time_margin_sec);
  FIELD("dynamic_removal", "ray_stride_scans", dynamic.ray_stride_scans);
  FIELD("dynamic_removal", "ray_optimization", dynamic.ray_optimization);
  FIELD("dynamic_removal", "ray_threads", dynamic.ray_threads);
  }
  for (double v : {dynamic.sensor_rotation_imu.x(),dynamic.sensor_rotation_imu.y(),dynamic.sensor_rotation_imu.z(),dynamic.sensor_rotation_imu.w()})
    n["dynamic_removal"]["sensor_rotation_imu_xyzw"].push_back(v);
  for (int i = 0; i < 3; ++i)
    n["dynamic_removal"]["sensor_origin_imu_m"].push_back(
        dynamic.sensor_origin_imu[i]);
#undef FIELD
  return n;
}
Config load_config(const fs::path &path) {
  auto n = YAML::LoadFile(path.string());
  Config c;
  const auto base = fs::absolute(path).parent_path();
  c.input_map = n["input_map"].as<std::string>();
  if (c.input_map.is_relative())
    c.input_map = base / c.input_map;
  auto output = n["output_dir"] ? n["output_dir"].as<std::string>() : "";
  if (!output.empty()) {
    c.output_dir = output;
    if (c.output_dir.is_relative())
      c.output_dir = base / c.output_dir;
  }
#define READ(group, key, value)                                                \
  if (n[group] && n[group][key])                                               \
  c.value = n[group][key].as<decltype(c.value)>()
  READ("outputs", "save_full", save_full);
  READ("outputs", "save_nonground", save_nonground);
  READ("outputs", "save_obstacles", save_obstacles);
  READ("outputs", "save_grid", save_grid);
  READ("outputs", "save_cleaned_scans", save_cleaned_scans);
  READ("outputs", "full_leaf_m", full_leaf);
  READ("outputs", "nonground_leaf_m", nonground_leaf);
  READ("outputs", "obstacles_leaf_m", obstacles_leaf);
  READ("window", "scans", window_scans);
  READ("window", "stride_scans", stride_scans);
  READ("preprocess", "leaf_m", processing_leaf);
  READ("preprocess", "radius_filter_enabled", radius_filter);
  READ("preprocess", "radius_m", radius);
  READ("preprocess", "min_neighbors", min_neighbors);
  READ("ground", "mode", ground_mode);
  READ("ground", "tile_size_m", tile_size);
  READ("ground", "halo_m", halo);
  READ("ground", "max_slope_deg", max_slope_deg);
  READ("ground", "fit_distance_m", fit_distance);
  READ("ground", "min_support", min_support);
  READ("ground", "min_inlier_ratio", min_ratio);
  READ("ground", "ransac_iterations", ransac_iterations);
  READ("ground", "seed_radius_m", seed_radius);
  READ("ground", "sensor_height_min_m", sensor_height_min);
  READ("ground", "sensor_height_max_m", sensor_height_max);
  READ("ground", "continuity_height_m", continuity_height);
  READ("ground", "continuity_angle_deg", continuity_angle_deg);
  READ("ground", "remove_height_m", remove_height);
  READ("ground", "free_height_m", free_height);
  READ("obstacles", "min_height_m", obstacle_min);
  READ("obstacles", "max_height_m", obstacle_max);
  READ("grid", "resolution_m", grid_resolution);
  READ("grid", "margin_m", grid_margin);
  READ("grid", "max_cells", max_grid_cells);
  // Preserve the meaning of historical YAMLs, which predate backend selection.
  if (n["dynamic_removal"] && !n["dynamic_removal"]["backend"])
    c.dynamic.backend="raycast";
  if (const auto d = n["dynamic_removal"]) {
    for (const auto *key : {"freedom_temporal_refinement", "temporal_static_min_bins",
                            "temporal_static_min_span_sec"})
      if (d[key])
        throw std::invalid_argument(std::string("removed dynamic_removal parameter: ") + key);
  }
  READ("dynamic_removal", "backend", dynamic.backend);
  if(n["dynamic_removal"]) c.dynamic.freedom.load(n["dynamic_removal"]["freedom"]);
  READ("dynamic_removal", "enabled", dynamic.enabled);
  READ("dynamic_removal", "protect_ground", dynamic.protect_ground);
  if (n["dynamic_removal"] && n["dynamic_removal"]["ground_protection_height_m"])
    c.dynamic.ground_protection_height_m =
        n["dynamic_removal"]["ground_protection_height_m"].as<double>();
  READ("dynamic_removal", "min_free_ratio", dynamic.min_free_ratio);
  READ("dynamic_removal", "voxel_m", dynamic.voxel_m);
  READ("dynamic_removal", "ray_tolerance_m", dynamic.ray_tolerance_m);
  READ("dynamic_removal", "endpoint_margin_m", dynamic.endpoint_margin_m);
  READ("dynamic_removal", "min_range_m", dynamic.min_range_m);
  READ("dynamic_removal", "max_range_m", dynamic.max_range_m);
  READ("dynamic_removal", "time_bin_sec", dynamic.time_bin_sec);
  READ("dynamic_removal", "min_free_bins", dynamic.min_free_bins);
  READ("dynamic_removal", "min_free_span_sec", dynamic.min_free_span_sec);
  READ("dynamic_removal", "occupied_time_margin_sec",
       dynamic.occupied_time_margin_sec);
  READ("dynamic_removal", "ray_stride_scans", dynamic.ray_stride_scans);
  READ("dynamic_removal", "ray_optimization", dynamic.ray_optimization);
  READ("dynamic_removal", "ray_threads", dynamic.ray_threads);
  if (n["dynamic_removal"] && n["dynamic_removal"]["sensor_origin_imu_m"]) {
    auto v =
        n["dynamic_removal"]["sensor_origin_imu_m"].as<std::vector<double>>();
    if (v.size() != 3)
      throw std::invalid_argument("sensor_origin_imu_m needs three values");
    c.dynamic.sensor_origin_imu = Eigen::Vector3d(v[0], v[1], v[2]);
  }
  if(n["dynamic_removal"] && n["dynamic_removal"]["sensor_rotation_imu_xyzw"]) {
    const auto v=n["dynamic_removal"]["sensor_rotation_imu_xyzw"].as<std::vector<double>>();
    if(v.size()!=4)throw std::invalid_argument("sensor_rotation_imu_xyzw needs four values");
    c.dynamic.sensor_rotation_imu=Eigen::Quaterniond(v[3],v[0],v[1],v[2]);
  }
#undef READ
  c.validate();
  return c;
}
YAML::Node process(const Config &input, bool overwrite) {
  const auto start = std::chrono::steady_clock::now();
  auto phase_start = start;
  YAML::Node timings;
  for (const auto *name : {"input_setup", "dynamic_hits", "dynamic_prepare",
                           "dynamic_rays", "dynamic_freedom", "dynamic_decision", "ground_fit",
                           "ground_confirmation", "full_map", "classification",
                           "save_outputs"})
    timings[name] = 0.;
  auto checkpoint = [&](const char *name) {
    const auto now = std::chrono::steady_clock::now();
    timings[name] = std::chrono::duration<double>(now - phase_start).count();
    phase_start = now;
    std::cout << "timing " << name << "=" << timings[name].as<double>()
              << " s" << std::endl;
  };
  double read_seconds = 0., transform_seconds = 0.;
  std::uint64_t read_count = 0;
  Config c = input;
  c.validate();
  c.input_map = fs::canonical(c.input_map);
  if (c.output_dir.empty())
    c.output_dir = c.input_map / "processed";
  c.output_dir = fs::weakly_canonical(fs::absolute(c.output_dir));
  if (c.output_dir == c.input_map ||
      under(c.output_dir, c.input_map / "scans") ||
      under(c.input_map, c.output_dir))
    throw std::invalid_argument(
        "output_dir must not replace the map package or its scans/ancestors");
  for (const auto &name : owned)
    if (fs::exists(c.output_dir / name) && !overwrite)
      throw std::runtime_error("output exists; use --overwrite explicitly: " +
                               (c.output_dir / name).string());
  if (overwrite && fs::exists(c.output_dir / "cleaned_scan_map"))
    validate_cleaned_output(c.output_dir / "cleaned_scan_map");
  auto scans = read_index(c);
  fs::create_directories(c.output_dir);
  Staging stage{c.output_dir /
                (".voxel_map_tools_tmp_" + std::to_string(getpid()))};
  if (!fs::create_directory(stage.path))
    throw std::runtime_error("staging directory already exists");
  Voxels full(c.full_leaf), nonground(c.nonground_leaf),
      obstacles(c.obstacles_leaf);
  Grid grid;
  Counters count;
  std::map<std::size_t, Cloud::Ptr> cache;
  auto read_world = [&](std::size_t i) {
    const auto read_start = std::chrono::steady_clock::now();
    Cloud raw;
    if (pcl::io::loadPCDFile(scans[i].file.string(), raw) < 0 ||
        raw.size() != scans[i].points)
      throw std::runtime_error("unreadable scan or point-count mismatch: " +
                               scans[i].file.string());
    const auto transform_start = std::chrono::steady_clock::now();
    read_seconds += std::chrono::duration<double>(transform_start-read_start).count();
    ++read_count;
    Cloud::Ptr result(new Cloud);
    result->reserve(raw.size());
    for (const auto &p : raw) {
      if (!std::isfinite(p.x) || !std::isfinite(p.y) || !std::isfinite(p.z))
        continue;
      Eigen::Vector4d v =
          scans[i].transform * Eigen::Vector4d(p.x, p.y, p.z, 1);
      if (!v.allFinite() || v.head<3>().cwiseAbs().maxCoeff() > 1e7)
        throw std::runtime_error("invalid/unsafe transformed coordinate");
      Point q;
      q.x = v.x();
      q.y = v.y();
      q.z = v.z();
      q.intensity = std::isfinite(p.intensity) ? p.intensity : 0;
      result->push_back(q);
    }
    transform_seconds += std::chrono::duration<double>(
        std::chrono::steady_clock::now()-transform_start).count();
    return result;
  };
  checkpoint("input_setup");
  std::unique_ptr<DynamicFilter> dynamic;
  std::unique_ptr<FreedomFilter> freedom;
  std::vector<std::vector<std::uint8_t>> freedom_masks;
  auto read_raw = [&](std::size_t i) {
    Cloud raw;const auto start=std::chrono::steady_clock::now();
    if(pcl::io::loadPCDFile(scans[i].file.string(),raw)<0 || raw.size()!=scans[i].points)
      throw std::runtime_error("unreadable scan during FreeDOM processing");
    read_seconds+=std::chrono::duration<double>(std::chrono::steady_clock::now()-start).count();
    ++read_count;return raw;
  };
  std::uint64_t dynamic_removed_points = 0, raw_finite_points = 0;
  if(c.dynamic.enabled && c.dynamic.backend=="freedom") {
    Eigen::Isometry3d extrinsic=Eigen::Isometry3d::Identity();
    extrinsic.linear()=c.dynamic.sensor_rotation_imu.toRotationMatrix();
    extrinsic.translation()=c.dynamic.sensor_origin_imu;
    freedom=std::make_unique<FreedomFilter>(c.dynamic.freedom,extrinsic);
    for(std::size_t i=0;i<scans.size();++i) {
      raw_finite_points+=freedom->integrate(read_raw(i),scans[i].transform);
      if(i%100==0 || i+1==scans.size())std::cout<<"FreeDOM scans "<<i+1<<"/"<<scans.size()<<std::endl;
    }
    checkpoint("dynamic_freedom");freedom->finish();freedom_masks.reserve(scans.size());
    for(std::size_t i=0;i<scans.size();++i)
      freedom_masks.push_back(freedom->classify(read_raw(i),scans[i].transform));
    checkpoint("dynamic_decision");
    std::cout<<"FreeDOM evidence complete: "<<freedom->statistics()<<std::endl;
  }
  if (c.dynamic.enabled && c.dynamic.backend=="raycast") {
    dynamic.reset(new DynamicFilter(c.dynamic));
    for (std::size_t i = 0; i < scans.size(); ++i) {
      auto cloud = read_world(i);
      raw_finite_points += cloud->size();
      for (const auto &p : *cloud)
        dynamic->hit(Eigen::Vector3d(p.x, p.y, p.z),
                     scans[i].stamp - scans.front().stamp);
      if (i % 100 == 0)
        std::cout << "dynamic hits " << i << "/" << scans.size() << std::endl;
    }
    checkpoint("dynamic_hits");
    dynamic->prepare();
    checkpoint("dynamic_prepare");
    // Hold at most two time bins per worker, with a point cap for very high
    // scan rates. No full-sequence cloud cache and no ray subsampling here.
    std::vector<RayScan> ray_batch;
    std::size_t batch_points = 0, batch_bins = 0;
    std::int64_t previous_bin = -1;
    auto flush_rays = [&] {
      dynamic->ray_scans(ray_batch);
      ray_batch.clear();
      batch_points = batch_bins = 0;
      previous_bin = -1;
    };
    for (std::size_t i = 0; i < scans.size();
         i += std::size_t(c.dynamic.ray_stride_scans)) {
      const double time = scans[i].stamp - scans.front().stamp;
      const auto bin = std::int64_t(std::floor(time / c.dynamic.time_bin_sec));
      const bool new_bin = bin != previous_bin;
      if (!ray_batch.empty() &&
          ((new_bin && batch_bins >= std::size_t(2 * c.dynamic.ray_threads)) ||
           batch_points >= 1000000))
        flush_rays();
      if (bin != previous_bin) ++batch_bins;
      previous_bin = bin;
      RayScan scan;
      scan.time = time;
      scan.origin =
          (scans[i].transform * Eigen::Vector4d(c.dynamic.sensor_origin_imu.x(),
                                                c.dynamic.sensor_origin_imu.y(),
                                                c.dynamic.sensor_origin_imu.z(),
                                                1)).head<3>();
      auto cloud = read_world(i);
      scan.endpoints.reserve(cloud->size());
      for (const auto &p : *cloud)
        scan.endpoints.emplace_back(p.x, p.y, p.z);
      batch_points += scan.endpoints.size();
      ray_batch.push_back(std::move(scan));
      if (i % 100 == 0)
        std::cout << "dynamic rays " << i << "/" << scans.size() << std::endl;
    }
    flush_rays();
    checkpoint("dynamic_rays");
    dynamic->finish();
    checkpoint("dynamic_decision");
    std::cout << "dynamic evidence complete: " << dynamic->statistics()
              << std::endl;
  }
  Models models;
  const bool global_ground = c.ground_mode == "global_partitioned";
  std::vector<Models> window_models;
  // A scan belongs to exactly one core, even when its fitting context overlaps.
  const Models *active_models = &models;
  auto select_models = [&](std::size_t scan) {
    active_models = global_ground || window_models.empty() ? &models : &window_models.at(scan / c.stride_scans);
  };
  std::uint64_t candidate_hash = 14695981039346656037ULL, candidate_points = 0;
  if (freedom) for (const auto &mask : freedom_masks) {
    // Include scan delimiters (lengths) to distinguish different partitions.
    for (int byte = 0; byte < 8; ++byte) {
      candidate_hash ^= (std::uint64_t(mask.size()) >> (byte*8)) & 255;
      candidate_hash *= 1099511628211ULL;
    }
    for (auto value : mask) {
      candidate_hash ^= value;
      candidate_hash *= 1099511628211ULL;
      candidate_points += bool(value);
    }
  }
  bool apply_dynamic = false;
  std::uint64_t protected_in_read = 0, ground_protected_points = 0;
  const double protection_height =
      c.dynamic.ground_protection_height_m.value_or(c.free_height);
  auto remove_dynamic = [&](const Point &p, std::uint64_t *protected_count, bool freedom_candidate=false) {
    const Eigen::Vector3d position(p.x, p.y, p.z);
    const bool raycast_candidate = dynamic && dynamic->removed(position);
    if (!freedom_candidate && !raycast_candidate) return false;
    if (c.dynamic.protect_ground) {
      const auto m = active_models->find(xy(p.x, p.y, c.tile_size));
      if (m != active_models->end() && m->second.supported(p.x, p.y, c.processing_leaf) &&
          std::abs(p.z - m->second.z(p.x, p.y)) <= protection_height + 1e-6) {
        if (protected_count) ++*protected_count;
        return false;
      }
    }
    return true;
  };
  auto world = [&](std::size_t i) {
    auto it = cache.find(i);
    if (it != cache.end())
      return it->second;
    auto result = read_world(i);
    protected_in_read = 0;
    if ((dynamic || freedom) && apply_dynamic) {
      select_models(i);
      std::size_t finite_index=0;
      if(freedom && freedom_masks.at(i).size()!=result->size())throw std::logic_error("FreeDOM finite mask size mismatch");
      auto end =
          std::remove_if(result->begin(), result->end(), [&](const Point &p) {
            const bool candidate=freedom && freedom_masks[i][finite_index++];
            return remove_dynamic(p, &protected_in_read,candidate);
          });
      result->erase(end, result->end());
    }
    cache[i] = result;
    return result;
  };
  const bool need_ground = c.save_nonground || c.save_obstacles ||
                           c.save_grid ||
                           (c.dynamic.enabled && c.dynamic.protect_ground);
  const auto left = std::size_t((c.window_scans - c.stride_scans) / 2),
             right = std::size_t(c.window_scans - c.stride_scans) - left;
  Hypotheses hypotheses;
  // Pass one: local fitting only. Retain compatible observations of each tile
  // so a later sparse/occluded window cannot reintroduce already observed
  // ground.
  for (std::size_t begin = 0; begin < scans.size(); begin += c.stride_scans) {
    const auto end =
        std::min(scans.size(), begin + std::size_t(c.stride_scans));
    const auto context_begin = begin > left ? begin - left : 0;
    const auto context_end = std::min(scans.size(), end + right);
    for (auto it = cache.begin(); it != cache.end();)
      if (it->first < context_begin)
        it = cache.erase(it);
      else
        ++it;
    for (std::size_t i = begin; i < end; ++i) {
      auto cloud = world(i);
      count.input += scans[i].points;
      count.finite += cloud->size();
      count.nonfinite += scans[i].points - cloud->size();
      ++count.core_scans;
      if (c.save_full && !dynamic && !freedom)
        for (const auto &p : *cloud)
          full.add(p);
    }
    if (need_ground) {
      ++count.windows;
      Cloud::Ptr context(new Cloud);
      for (std::size_t i = context_begin; i < context_end; ++i) {
        *context += *world(i);
      }
      auto local = fit_ground_candidates(filter(context, c), c, count);
      if (!global_ground) {
        Hypotheses local_hypotheses;
        for (const auto &kv : local) local_hypotheses[kv.first].push_back(kv.second);
        std::vector<Eigen::Vector3d> local_trajectory;
        for (std::size_t i = context_begin; i < context_end; ++i)
          local_trajectory.push_back(scans[i].position);
        const auto confirmation_start = std::chrono::steady_clock::now();
        window_models.push_back(confirm_ground(local_hypotheses, local_trajectory, c, count));
        timings["ground_confirmation"] = timings["ground_confirmation"].as<double>() +
            std::chrono::duration<double>(std::chrono::steady_clock::now()-confirmation_start).count();
      } else for (const auto &kv : local) {
        auto &clusters = hypotheses[kv.first];
        const auto &observation = kv.second;
        double x = (kv.first.x + .5) * c.tile_size,
               y = (kv.first.y + .5) * c.tile_size;
        bool merged = false;
        for (auto &plane : clusters) {
          double angle = std::acos(std::clamp(plane.coeff.head<3>().dot(
                                                  observation.coeff.head<3>()),
                                              -1.0, 1.0)) *
                         180 / pi;
          if (std::abs(plane.z(x, y) - observation.z(x, y)) >
                  c.continuity_height ||
              angle > c.continuity_angle_deg)
            continue;
          auto coeff = (plane.coeff * plane.support +
                        observation.coeff * observation.support)
                           .eval();
          plane.coeff = coeff / coeff.head<3>().norm();
          plane.support += observation.support;
          plane.minx = std::min(plane.minx, observation.minx);
          plane.maxx = std::max(plane.maxx, observation.maxx);
          plane.miny = std::min(plane.miny, observation.miny);
          plane.maxy = std::max(plane.maxy, observation.maxy);
          merged = true;
          break;
        }
        if (!merged)
          clusters.push_back(observation);
      }
    }
    if (begin == 0 || end == scans.size() || (begin / c.stride_scans) % 10 == 0)
      std::cout << "fit scans " << end << "/" << scans.size()
                << " terrain_tiles=" << hypotheses.size() << std::endl;
  }
  const double local_confirmation_seconds = timings["ground_confirmation"].as<double>();
  checkpoint("ground_fit");
  timings["ground_fit"] = timings["ground_fit"].as<double>() - local_confirmation_seconds;
  std::size_t conflicts = 0;
  for (const auto &kv : hypotheses)
    if (kv.second.size() > 1)
      ++conflicts;
  std::vector<Eigen::Vector3d> trajectory;
  trajectory.reserve(scans.size());
  for (const auto &scan : scans)
    trajectory.push_back(scan.position);
  if (global_ground) models = confirm_ground(hypotheses, trajectory, c, count);
  hypotheses.clear();
  cache.clear();
  checkpoint("ground_confirmation");
  timings["ground_confirmation"] = timings["ground_confirmation"].as<double>() + local_confirmation_seconds;
  if (dynamic || freedom) {
    apply_dynamic = true;
    std::uint64_t retained = 0;
    for (std::size_t i = 0; i < scans.size(); ++i) {
      cache.clear();
      auto cloud = world(i);
      retained += cloud->size();
      ground_protected_points += protected_in_read;
      if (c.save_full)
        for (const auto &p : *cloud)
          full.add(p);
    }
    dynamic_removed_points = raw_finite_points - retained;
    cache.clear();
  }
  checkpoint("full_map");
  std::uint64_t saved_scan_points = 0;
  if (c.save_cleaned_scans) {
    const auto bundle = stage.path / "cleaned_scan_map";
    fs::create_directories(bundle / "scans");
    auto manifest = YAML::LoadFile((c.input_map / "manifest.yaml").string());
    auto index = YAML::LoadFile((c.input_map / "scans.yaml").string());
    const double leaf = manifest["leaf_size_m"].as<double>();
    if (!std::isfinite(leaf) || leaf <= 0)
      throw std::runtime_error("cleaned scan export requires a valid input leaf_size_m");
    for (std::size_t i = 0; i < scans.size(); ++i) {
      select_models(i);
      if (!index[i]["session"] || !index[i]["stamp"] ||
          !std::isfinite(scans[i].stamp) ||
          (i && scans[i].stamp <= scans[i-1].stamp))
        throw std::runtime_error("cleaned scan export requires v4 session and increasing timestamps");
      Cloud raw, cleaned;
      const auto read_start = std::chrono::steady_clock::now();
      if (pcl::io::loadPCDFile(scans[i].file.string(), raw) < 0 || raw.size() != scans[i].points)
        throw std::runtime_error("unreadable scan during cleaned export");
      read_seconds += std::chrono::duration<double>(std::chrono::steady_clock::now()-read_start).count();
      ++read_count;
      Eigen::Vector3d lo = Eigen::Vector3d::Constant(std::numeric_limits<double>::infinity());
      Eigen::Vector3d hi = -lo;
      std::size_t finite_index=0;
      for (auto p : raw) {
        if (!p.getVector3fMap().allFinite()) continue;
        // Use the same rounded world coordinates as read_world(), but save
        // the original local XYZ without an inverse-transform round trip.
        const Eigen::Vector4d v = scans[i].transform * Eigen::Vector4d(p.x,p.y,p.z,1);
        Point world_point; world_point.x=v.x(); world_point.y=v.y(); world_point.z=v.z();
        const bool candidate=freedom && freedom_masks.at(i).at(finite_index++);
        if (remove_dynamic(world_point, nullptr,candidate)) continue;
        if (!std::isfinite(p.intensity)) p.intensity=0;
        cleaned.push_back(p);
        lo=lo.cwiseMin(p.getVector3fMap().cast<double>());
        hi=hi.cwiseMax(p.getVector3fMap().cast<double>());
      }
      // The current localization loader rejects empty scans. Do not silently
      // restore deleted points or renumber poses to conceal that condition.
      if (cleaned.empty())
        throw std::runtime_error("cleaned scan " + std::to_string(i) + " is empty; cannot export a localization-compatible v4 map");
      const auto filename = "scans/" + std::to_string(i) + ".pcd";
      if (pcl::io::savePCDFileBinary((bundle/filename).string(), cleaned) < 0)
        throw std::runtime_error("cannot write cleaned scan");
      index[i]["file"]=filename;
      index[i]["points"]=cleaned.size();
      index[i]["lower"]=YAML::Node(YAML::NodeType::Sequence);
      index[i]["upper"]=YAML::Node(YAML::NodeType::Sequence);
      for (int axis=0; axis<3; ++axis) {
        index[i]["lower"].push_back(lo[axis]); index[i]["upper"].push_back(hi[axis]);
      }
      saved_scan_points += cleaned.size();
      if (i%100==0) std::cout << "export cleaned scans " << i << "/" << scans.size() << std::endl;
    }
    manifest["generated_by"]="voxel_map_tools/cleaned_scan_map";
    manifest["source_map"]=c.input_map.string();
    manifest["processing_config"]=c.yaml();
    write_yaml(bundle/"scans.yaml",index);
    write_yaml(bundle/"manifest.yaml",manifest);
    checkpoint("cleaned_scans");
  }
  // Pass two: each scan contributes classified output exactly once. Models are
  // still local planes, never an all-map plane or extrapolated terrain surface.
  if (need_ground)
    for (std::size_t begin = 0; begin < scans.size(); begin += c.stride_scans) {
      cache.clear();
      const auto end =
          std::min(scans.size(), begin + std::size_t(c.stride_scans));
      Cloud::Ptr core(new Cloud);
      for (std::size_t i = begin; i < end; ++i)
        *core += *world(i);
      auto points = filter(core, c);
      select_models(begin);
      const auto &classification_models = *active_models;
      for (const auto &p : *points) {
        ++count.processed;
        auto it = classification_models.find(xy(p.x, p.y, c.tile_size));
        bool known = it != classification_models.end() &&
                     it->second.supported(p.x, p.y, c.processing_leaf);
        if (!known) {
          ++count.unknown;
          ++count.nonground;
          if (c.save_nonground)
            nonground.add(p);
          continue;
        }
        ++count.known;
        double h = p.z - it->second.z(p.x, p.y);
        if (h > c.remove_height) {
          ++count.nonground;
          if (c.save_nonground)
            nonground.add(p);
        } else if (h < -c.free_height)
          ++count.below;
        else
          ++count.ground;
        if (c.save_grid && std::abs(h) <= c.free_height + 1e-6)
          grid.mark(p, c.grid_resolution, 1);
        if (h >= c.obstacle_min - 1e-6 && h <= c.obstacle_max + 1e-6) {
          ++count.obstacles;
          if (c.save_obstacles)
            obstacles.add(p);
          if (c.save_grid)
            grid.mark(p, c.grid_resolution, 2);
        }
      }
      if (begin == 0 || end == scans.size() ||
          (begin / c.stride_scans) % 10 == 0)
        std::cout << "classify scans " << end << "/" << scans.size()
                  << " ground_coverage="
                  << double(count.known) /
                         std::max<std::uint64_t>(1, count.processed)
                  << std::endl;
    }
  checkpoint("classification");
  if (dynamic || freedom) {
    count.finite = raw_finite_points;
    count.nonfinite = count.input - raw_finite_points;
  }
  if (count.core_scans != scans.size())
    throw std::logic_error("core scans processed more than once");
  if (c.save_full)
    full.save(stage.path / "map_full.pcd");
  if (c.save_nonground)
    nonground.save(stage.path / "map_nonground.pcd");
  if (c.save_obstacles)
    obstacles.save(stage.path / "map_obstacles.pcd");
  YAML::Node stats;
  stats["input_map"] = c.input_map.string();
  stats["output_dir"] = c.output_dir.string();
  stats["scan_count"] = count.core_scans;
#define COUNT(name) stats["counts"][#name] = count.name
  COUNT(input);
  COUNT(finite);
  COUNT(nonfinite);
  COUNT(processed);
  COUNT(known);
  COUNT(unknown);
  COUNT(ground);
  COUNT(below);
  COUNT(nonground);
  COUNT(obstacles);
  COUNT(windows);
  COUNT(tiles);
  COUNT(fit_failed);
  COUNT(candidate_planes);
  COUNT(accepted_planes);
#undef COUNT
  stats["dynamic_removal"]["enabled"] = c.dynamic.enabled;
  stats["dynamic_removal"]["backend"] = c.dynamic.backend;
  stats["dynamic_removal"]["removed_points"] = dynamic_removed_points;
  stats["dynamic_removal"]["ground_protected_points"] = ground_protected_points;
  if (dynamic || freedom) {
    const auto d = freedom ? freedom->statistics() : dynamic->statistics();
    for (const auto &kv : d)
      stats["dynamic_removal"][kv.first.as<std::string>()] = kv.second;
    stats["dynamic_removal"]["sequence_span_sec"] =
        scans.back().stamp - scans.front().stamp;
  }
  if (freedom) {
    stats["dynamic_removal"]["candidate_mask_fnv1a64"] = std::to_string(candidate_hash);
    stats["dynamic_removal"]["candidate_points"] = candidate_points;
  }
  stats["ground_mode"] = c.ground_mode;
  stats["ground_confirmation"] = global_ground ? "global_after_window_aggregation" : "per_window";
  std::set<Key> model_cells;
  std::size_t model_instances = 0;
  if (global_ground) for (const auto &kv : models) model_cells.insert(kv.first);
  else for (const auto &local : window_models) {
    model_instances += local.size();
    for (const auto &kv : local) model_cells.insert(kv.first);
  }
  stats["terrain_model_cells"] = model_cells.size();
  stats["window_model_instances"] = model_instances;
  stats["conflicting_model_cells"] = conflicts;
  stats["ground_model_coverage"] =
      count.processed ? double(count.known) / count.processed : 0;
  stats["output_points"]["full"] = full.size();
  stats["output_points"]["nonground"] = nonground.size();
  stats["output_points"]["obstacles"] = obstacles.size();
  stats["cleaned_scans"]["enabled"] = c.save_cleaned_scans;
  stats["cleaned_scans"]["scan_count"] = c.save_cleaned_scans ? scans.size() : 0;
  stats["cleaned_scans"]["points"] = saved_scan_points;
  if (c.save_grid)
    stats["grid"] = grid.save(stage.path, c, scans);
  checkpoint("save_outputs");
  stats["timings_sec"] = timings;
  // These two sub-times are included in phase timings, not extra phases.
  stats["io"]["pcd_read_sec"] = read_seconds;
  stats["io"]["coordinate_transform_sec"] = transform_seconds;
  stats["io"]["scan_reads"] = read_count;
  struct rusage usage {};
  if (getrusage(RUSAGE_SELF, &usage) == 0) {
    stats["resources"]["cpu_user_sec"] =
        usage.ru_utime.tv_sec + usage.ru_utime.tv_usec * 1e-6;
    stats["resources"]["cpu_system_sec"] =
        usage.ru_stime.tv_sec + usage.ru_stime.tv_usec * 1e-6;
    stats["resources"]["peak_rss_mib"] = usage.ru_maxrss / 1024.;
  }
  stats["elapsed_sec"] =
      std::chrono::duration<double>(std::chrono::steady_clock::now() - start)
          .count();
  stats["warnings"].push_back(
      "Automatic ground estimation is not a traversability guarantee; inspect "
      "models and unknown areas before navigation.");
  if (need_ground && count.accepted_planes == 0)
    stats["warnings"].push_back("No ground model accepted; obstacle output is "
                                "empty and the grid is unknown.");
  write_yaml(stage.path / "resolved_config.yaml", c.yaml());
  write_yaml(stage.path / "statistics.yaml", stats);
  if (overwrite)
    for (const auto &name : owned)
      if (fs::exists(c.output_dir / name)) {
        if (name == "cleaned_scan_map") {
          validate_cleaned_output(c.output_dir / name);
          continue;
        }
        if (!fs::is_regular_file(c.output_dir / name) ||
            fs::is_symlink(c.output_dir / name))
          throw std::runtime_error("refusing to overwrite nonregular output");
      }
  for (const auto &name : owned) {
    if (name == "cleaned_scan_map") {
      if (overwrite && fs::exists(c.output_dir/name))
        fs::rename(c.output_dir/name, stage.path/"previous_cleaned_scan_map");
      if (fs::exists(stage.path/name)) fs::rename(stage.path/name,c.output_dir/name);
      continue;
    }
    if (overwrite && fs::exists(c.output_dir / name))
      fs::remove(c.output_dir / name);
    if (fs::exists(stage.path / name))
      fs::rename(stage.path / name, c.output_dir / name);
  }
  return stats;
}
} // namespace voxel_map_tools
