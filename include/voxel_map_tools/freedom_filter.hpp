#pragma once
#include <Eigen/Geometry>
#include <pcl/point_cloud.h>
#include <pcl/point_types.h>
#include <memory>
#include <vector>
#include <cstdint>
#include <yaml-cpp/yaml.h>
namespace voxel_map_tools {
struct FreedomOptions {
  double sub_voxel_m=.1;
  int voxel_depth=2, block_depth=5;
  double sensor_min_range_m=.2, sensor_max_range_m=80;
  double sensor_min_z_m=-20, sensor_max_z_m=20;
  double raycast_max_range_m=80, raycast_min_z_m=-10, raycast_max_z_m=10;
  int counts_to_free=3, counts_to_revert=20, threads=4;
  // 0: current voxel only; otherwise 6/18/26 conservative neighbours.
  int conservative_connectivity=26;
  bool raycast_enhancement=true;
  double horizontal_fov_deg=360, vertical_upper_deg=15, vertical_lower_deg=-15;
  int vertical_lines=16;
  double depth_min_range_m=.2, enhancement_max_range_m=30, enhancement_margin_m=.2;
  int inpaint_size=3, erosion_size=1;
  double min_enhancement_area=0, depth_top_margin=0;
  void validate() const;
  YAML::Node yaml() const;
  void load(const YAML::Node& node);
};
// One sequential FreeDOM instance. Preserves the source scan point order/XYZI.
// classify() returns one byte per FINITE source point, not per output centroid.
class FreedomFilter {
public:
  using Cloud=pcl::PointCloud<pcl::PointXYZI>;
  FreedomFilter(const FreedomOptions&,const Eigen::Isometry3d& imu_from_lidar);
  ~FreedomFilter();
  std::size_t integrate(const Cloud&,const Eigen::Matrix4d& map_from_imu);
  void finish();
  std::vector<std::uint8_t> classify(const Cloud&,const Eigen::Matrix4d& map_from_imu);
  YAML::Node statistics() const;
private:
  struct Impl;
  std::unique_ptr<Impl> impl_;
};
}
