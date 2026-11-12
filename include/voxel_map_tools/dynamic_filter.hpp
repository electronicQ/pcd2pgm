#pragma once
#include <Eigen/Core>
#include <cstdint>
#include <memory>
#include <yaml-cpp/yaml.h>
namespace voxel_map_tools {
struct DynamicOptions {
  bool enabled = false, protect_ground = true;
  double voxel_m = .15, ray_tolerance_m = .06, endpoint_margin_m = .3;
  double min_range_m = .5, max_range_m = 30., time_bin_sec = 1.;
  double min_free_span_sec = 2., occupied_time_margin_sec = 1.,
         min_free_ratio = .2;
  int min_free_bins = 3, ray_stride_scans = 3;
  Eigen::Vector3d sensor_origin_imu = Eigen::Vector3d::Zero();
  void validate() const;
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
  void ray(const Eigen::Vector3d &origin, const Eigen::Vector3d &endpoint,
           double time);
  void finish();
  bool removed(const Eigen::Vector3d &point) const;
  YAML::Node statistics() const;

private:
  struct Impl;
  std::unique_ptr<Impl> impl_;
};
} // namespace voxel_map_tools
