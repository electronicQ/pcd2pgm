#pragma once
#include <Eigen/Core>
#include <cstdint>
#include <memory>
#include <optional>
#include <string>
#include <Eigen/Geometry>
#include "voxel_map_tools/freedom_filter.hpp"
#include <vector>
#include <yaml-cpp/yaml.h>
namespace voxel_map_tools {
struct DynamicOptions {
  std::string backend = "freedom";
  FreedomOptions freedom;
  Eigen::Quaterniond sensor_rotation_imu = Eigen::Quaterniond::Identity();
  bool enabled = false, protect_ground = true;
  // Unset preserves historical configs: use ground.free_height_m.
  std::optional<double> ground_protection_height_m;
  double voxel_m = .15, ray_tolerance_m = .06, endpoint_margin_m = .3;
  double min_range_m = .5, max_range_m = 30., time_bin_sec = 1.;
  double min_free_span_sec = 2., occupied_time_margin_sec = 1.,
         min_free_ratio = .2;
  int min_free_bins = 3, ray_stride_scans = 3;
  bool ray_optimization = true;
  int ray_threads = 4;
  Eigen::Vector3d sensor_origin_imu = Eigen::Vector3d::Zero();
  void validate() const;
};
struct RayScan {
  Eigen::Vector3d origin = Eigen::Vector3d::Zero();
  double time = 0;
  std::vector<Eigen::Vector3d> endpoints;
};
// All hits must be collected before any rays; timestamps are relative seconds.
// A ray certifies only a narrow tube BEFORE its measured return, never behind
// it.
class DynamicFilter {
public:
  explicit DynamicFilter(const DynamicOptions &options);
  ~DynamicFilter();
  void hit(const Eigen::Vector3d &point, double time);
  void prepare();
  // Scalar serial reference path; ray_scans() selects cached/parallel execution.
  void ray(const Eigen::Vector3d &origin, const Eigen::Vector3d &endpoint,
           double time);
  // Bounded chronological batches. Independent time bins run concurrently;
  // workers only read the map, then free votes are merged in time order.
  void ray_scans(const std::vector<RayScan> &scans);
  void finish();
  bool removed(const Eigen::Vector3d &point) const;
  YAML::Node statistics() const;

private:
  struct Impl;
  std::unique_ptr<Impl> impl_;
};
} // namespace voxel_map_tools
