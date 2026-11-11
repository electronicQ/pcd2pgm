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
    scans.push_back({file, tf, t, row["points"].as<std::size_t>()});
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
struct Counters {
  std::uint64_t input = 0, finite = 0, nonfinite = 0, core_scans = 0,
                processed = 0, known = 0, unknown = 0, ground = 0, below = 0,
                nonground = 0, obstacles = 0;
  std::uint64_t windows = 0, tiles = 0, fit_failed = 0, candidate_planes = 0,
                accepted_planes = 0;
};
Models ground_models(const Cloud::ConstPtr &cloud,
                     const std::vector<Eigen::Vector3d> &trajectory,
                     const Config &c, Counters &n) {
  std::map<Key, std::vector<int>> cells;
  for (std::size_t i = 0; i < cloud->size(); ++i)
    cells[xy((*cloud)[i].x, (*cloud)[i].y, c.tile_size)].push_back(int(i));
  Models models;
  const int neighbors = int(std::ceil(c.halo / c.tile_size));
  for (const auto &cell : cells) {
    ++n.tiles;
    const auto k = cell.first;
    const double x0 = k.x * c.tile_size, y0 = k.y * c.tile_size;
    Cloud::Ptr patch(new Cloud);
    for (int dx = -neighbors; dx <= neighbors; ++dx)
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
        if (p.x >= x0 && p.x < x0 + c.tile_size && p.y >= y0 &&
            p.y < y0 + c.tile_size) {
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
      const double z = candidate.z(x0 + c.tile_size / 2, y0 + c.tile_size / 2);
      if (z < lowest) {
        best = candidate;
        lowest = z;
        found = true;
      }
    }
    if (found) {
      models.emplace(k, best);
      ++n.candidate_planes;
    } else
      ++n.fit_failed;
  }
  std::queue<Key> queue;
  // Select the lowest admissible nearby surface for each trajectory sample,
  // rather than accepting every horizontal tabletop under the sensor.
  for (const auto &pose : trajectory) {
    auto center = xy(pose.x(), pose.y(), c.tile_size);
    int reach = int(std::ceil(c.seed_radius / c.tile_size)) + 1;
    auto chosen = models.end();
    double low = std::numeric_limits<double>::infinity();
    for (int dx = -reach; dx <= reach; ++dx)
      for (int dy = -reach; dy <= reach; ++dy) {
        auto it = models.find({center.x + dx, center.y + dy, 0});
        if (it == models.end())
          continue;
        const double cx = (it->first.x + .5) * c.tile_size,
                     cy = (it->first.y + .5) * c.tile_size;
        if (std::hypot(cx - pose.x(), cy - pose.y()) > c.seed_radius)
          continue;
        double z = it->second.z(pose.x(), pose.y()), h = pose.z() - z;
        if (h < c.sensor_height_min || h > c.sensor_height_max)
          continue;
        if (z < low) {
          low = z;
          chosen = it;
        }
      }
    if (chosen != models.end() && !chosen->second.accepted) {
      chosen->second.accepted = true;
      queue.push(chosen->first);
    }
  }
  const std::array<Key, 4> offsets = {Key{1, 0, 0}, Key{-1, 0, 0}, Key{0, 1, 0},
                                      Key{0, -1, 0}};
  while (!queue.empty()) {
    auto k = queue.front();
    queue.pop();
    const auto &a = models.at(k);
    for (const auto &offset : offsets) {
      Key next{k.x + offset.x, k.y + offset.y, 0};
      auto it = models.find(next);
      if (it == models.end() || it->second.accepted)
        continue;
      auto &b = it->second;
      double x = (k.x + .5 + offset.x * .5) * c.tile_size,
             y = (k.y + .5 + offset.y * .5) * c.tile_size;
      double dot =
          std::clamp(a.coeff.head<3>().dot(b.coeff.head<3>()), -1.0, 1.0);
      if (std::abs(a.z(x, y) - b.z(x, y)) <= c.continuity_height &&
          std::acos(dot) * 180 / pi <= c.continuity_angle_deg) {
        b.accepted = true;
        queue.push(next);
      }
    }
  }
  for (const auto &kv : models)
    if (kv.second.accepted)
      ++n.accepted_planes;
  return models;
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
const std::array<std::string, 7> owned = {
    "map_full.pcd", "map_nonground.pcd", "map_obstacles.pcd",   "map.pgm",
    "map.yaml",     "statistics.yaml",   "resolved_config.yaml"};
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
      obstacle_min <= remove_height || max_grid_cells < 1)
    throw std::invalid_argument("inconsistent processing parameters");
  if (seed_radius / tile_size > 1000 || free_height > remove_height ||
      free_height >= obstacle_min)
    throw std::invalid_argument(
        "unsafe seed search size or overlapping free/obstacle height bands");
  if (!save_full && !save_nonground && !save_obstacles && !save_grid)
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
  FIELD("outputs", "full_leaf_m", full_leaf);
  FIELD("outputs", "nonground_leaf_m", nonground_leaf);
  FIELD("outputs", "obstacles_leaf_m", obstacles_leaf);
  FIELD("window", "scans", window_scans);
  FIELD("window", "stride_scans", stride_scans);
  FIELD("preprocess", "leaf_m", processing_leaf);
  FIELD("preprocess", "radius_filter_enabled", radius_filter);
  FIELD("preprocess", "radius_m", radius);
  FIELD("preprocess", "min_neighbors", min_neighbors);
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
  READ("outputs", "full_leaf_m", full_leaf);
  READ("outputs", "nonground_leaf_m", nonground_leaf);
  READ("outputs", "obstacles_leaf_m", obstacles_leaf);
  READ("window", "scans", window_scans);
  READ("window", "stride_scans", stride_scans);
  READ("preprocess", "leaf_m", processing_leaf);
  READ("preprocess", "radius_filter_enabled", radius_filter);
  READ("preprocess", "radius_m", radius);
  READ("preprocess", "min_neighbors", min_neighbors);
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
#undef READ
  c.validate();
  return c;
}
YAML::Node process(const Config &input, bool overwrite) {
  const auto start = std::chrono::steady_clock::now();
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
  auto world = [&](std::size_t i) {
    auto it = cache.find(i);
    if (it != cache.end())
      return it->second;
    Cloud raw;
    if (pcl::io::loadPCDFile(scans[i].file.string(), raw) < 0 ||
        raw.size() != scans[i].points)
      throw std::runtime_error("unreadable scan or point-count mismatch: " +
                               scans[i].file.string());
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
    cache[i] = result;
    return result;
  };
  const bool need_ground = c.save_nonground || c.save_obstacles || c.save_grid;
  const auto left = std::size_t((c.window_scans - c.stride_scans) / 2),
             right = std::size_t(c.window_scans - c.stride_scans) - left;
  std::map<Key, std::vector<Plane>> hypotheses;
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
      if (c.save_full)
        for (const auto &p : *cloud)
          full.add(p);
    }
    if (need_ground) {
      ++count.windows;
      Cloud::Ptr context(new Cloud);
      std::vector<Eigen::Vector3d> trajectory;
      for (std::size_t i = context_begin; i < context_end; ++i) {
        *context += *world(i);
        trajectory.push_back(scans[i].position);
      }
      auto local = ground_models(filter(context, c), trajectory, c, count);
      for (const auto &kv : local) {
        if (!kv.second.accepted)
          continue;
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
  Models models;
  std::size_t conflicts = 0;
  for (const auto &kv : hypotheses) {
    const auto best = std::max_element(
        kv.second.begin(), kv.second.end(),
        [](const auto &a, const auto &b) { return a.support < b.support; });
    models.emplace(kv.first, *best);
    if (kv.second.size() > 1)
      ++conflicts;
  }
  hypotheses.clear();
  cache.clear();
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
      for (const auto &p : *points) {
        ++count.processed;
        auto it = models.find(xy(p.x, p.y, c.tile_size));
        bool known = it != models.end() &&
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
  stats["terrain_model_cells"] = models.size();
  stats["conflicting_model_cells"] = conflicts;
  stats["ground_model_coverage"] =
      count.processed ? double(count.known) / count.processed : 0;
  stats["output_points"]["full"] = full.size();
  stats["output_points"]["nonground"] = nonground.size();
  stats["output_points"]["obstacles"] = obstacles.size();
  if (c.save_grid)
    stats["grid"] = grid.save(stage.path, c, scans);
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
        if (!fs::is_regular_file(c.output_dir / name) ||
            fs::is_symlink(c.output_dir / name))
          throw std::runtime_error("refusing to overwrite nonregular output");
      }
  for (const auto &name : owned) {
    if (overwrite && fs::exists(c.output_dir / name))
      fs::remove(c.output_dir / name);
    if (fs::exists(stage.path / name))
      fs::rename(stage.path / name, c.output_dir / name);
  }
  return stats;
}
} // namespace voxel_map_tools
