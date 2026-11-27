#include "voxel_map_tools/freedom_filter.hpp"
#include <FreeDOM-ROS2/freedom.h>
#include <cmath>
#include <stdexcept>
#include <chrono>
namespace voxel_map_tools {
void FreedomOptions::validate() const {
  if(conservative_connectivity!=0 && conservative_connectivity!=6 &&
     conservative_connectivity!=18 && conservative_connectivity!=26)
    throw std::invalid_argument("conservative_connectivity must be 0, 6, 18 or 26");
  for(double v:{sub_voxel_m,sensor_min_range_m,sensor_max_range_m,sensor_min_z_m,sensor_max_z_m,
       raycast_max_range_m,raycast_min_z_m,raycast_max_z_m,horizontal_fov_deg,vertical_upper_deg,
       vertical_lower_deg,depth_min_range_m,enhancement_max_range_m,enhancement_margin_m,
       min_enhancement_area,depth_top_margin})
    if(!std::isfinite(v)) throw std::invalid_argument("nonfinite FreeDOM parameter");
  if(sub_voxel_m<.025 || sub_voxel_m>1 || voxel_depth<0 || voxel_depth>4 ||
     block_depth<=voxel_depth || block_depth>6 || sensor_min_range_m<0 ||
     sensor_max_range_m<=sensor_min_range_m || sensor_max_range_m>250 ||
     sensor_min_z_m>=sensor_max_z_m || raycast_max_range_m<=0 ||
     raycast_max_range_m>sensor_max_range_m || raycast_min_z_m>=0 || raycast_max_z_m<=0 ||
     counts_to_free<1 || counts_to_revert<1 || threads<1 || threads>64 ||
     horizontal_fov_deg<=0 || horizontal_fov_deg>360 || vertical_lower_deg<=-90 ||
     vertical_upper_deg>=90 || vertical_upper_deg<=vertical_lower_deg ||
     vertical_lines<2 || vertical_lines>256 || depth_min_range_m<0 ||
     enhancement_max_range_m<=depth_min_range_m || enhancement_max_range_m>raycast_max_range_m ||
     enhancement_margin_m<0 || inpaint_size<1 || inpaint_size>64 || erosion_size<0 ||
     erosion_size>64 || min_enhancement_area<0 || min_enhancement_area>1 ||
     depth_top_margin<0 || depth_top_margin>=1)
    throw std::invalid_argument("inconsistent FreeDOM parameters");
  const double block=sub_voxel_m*std::pow(2,block_depth);
  const double blocks=std::pow(std::ceil(2*(sensor_max_range_m+3*sub_voxel_m*std::pow(2,voxel_depth))/block)+3,2)*
      (std::ceil((sensor_max_z_m-sensor_min_z_m)/block)+5);
  if(blocks>2000000) throw std::invalid_argument("FreeDOM dense local index is too large; increase sub_voxel_m/block_depth or reduce range");
}
YAML::Node FreedomOptions::yaml() const {
  YAML::Node n;
#define F(x) n[#x]=x
  F(sub_voxel_m);F(voxel_depth);F(block_depth);F(sensor_min_range_m);F(sensor_max_range_m);
  F(sensor_min_z_m);F(sensor_max_z_m);F(raycast_max_range_m);F(raycast_min_z_m);F(raycast_max_z_m);
  F(counts_to_free);F(counts_to_revert);F(conservative_connectivity);F(threads);F(raycast_enhancement);F(horizontal_fov_deg);
  F(vertical_upper_deg);F(vertical_lower_deg);F(vertical_lines);F(depth_min_range_m);
  F(enhancement_max_range_m);F(enhancement_margin_m);F(inpaint_size);F(erosion_size);
  F(min_enhancement_area);F(depth_top_margin);
#undef F
  return n;
}
void FreedomOptions::load(const YAML::Node& n) {
  if(!n) return;
  if(!n.IsMap()) throw std::invalid_argument("dynamic_removal.freedom must be a map");
  const auto known=yaml();
  for(const auto& kv:n) if(!known[kv.first.as<std::string>()])
    throw std::invalid_argument("unknown FreeDOM parameter: "+kv.first.as<std::string>());
#define F(x) if(n[#x]) x=n[#x].as<decltype(x)>()
  F(sub_voxel_m);F(voxel_depth);F(block_depth);F(sensor_min_range_m);F(sensor_max_range_m);
  F(sensor_min_z_m);F(sensor_max_z_m);F(raycast_max_range_m);F(raycast_min_z_m);F(raycast_max_z_m);
  F(counts_to_free);F(counts_to_revert);F(conservative_connectivity);F(threads);F(raycast_enhancement);F(horizontal_fov_deg);
  F(vertical_upper_deg);F(vertical_lower_deg);F(vertical_lines);F(depth_min_range_m);
  F(enhancement_max_range_m);F(enhancement_margin_m);F(inpaint_size);F(erosion_size);
  F(min_enhancement_area);F(depth_top_margin);
#undef F
}
struct FreedomFilter::Impl {
  FreedomOptions o;
  Eigen::Isometry3d imu_lidar;
  freedom::FreeDOM core;
  bool finished=false;
  std::uint64_t scans=0, finite=0, in_scope=0, out_scope=0, candidates=0;
  double integrate_seconds=0, classify_seconds=0;
  Impl(const FreedomOptions& options,const Eigen::Isometry3d& tf):o(options),imu_lidar(tf) {
    o.validate();
    freedom::FreeDOM::Config c{};
    c.sensor_min_range=o.sensor_min_range_m;c.sensor_max_range=o.sensor_max_range_m;
    c.sensor_min_z=o.sensor_min_z_m;c.sensor_max_z=o.sensor_max_z_m;
    c.sub_voxel_size=o.sub_voxel_m;c.voxel_depth=o.voxel_depth;c.block_depth=o.block_depth;
    c.enable_local_map=false;c.local_map_range=o.sensor_max_range_m;
    c.local_map_min_z=o.sensor_min_z_m;c.local_map_max_z=o.sensor_max_z_m;
    c.raycast_max_range=o.raycast_max_range_m;c.raycast_min_z=o.raycast_min_z_m;c.raycast_max_z=o.raycast_max_z_m;
    c.counts_to_free=o.counts_to_free;c.counts_to_revert=o.counts_to_revert;
    c.conservative_connectivity=o.conservative_connectivity;c.aggressive_connectivity=124;
    c.enable_raycast_enhancement=o.raycast_enhancement;
    constexpr double rad=3.14159265358979323846/180;
    c.lidar_horizon_fov=o.horizontal_fov_deg*rad;c.lidar_vertical_fov_upper=o.vertical_upper_deg*rad;
    c.lidar_vertical_fov_lower=o.vertical_lower_deg*rad;c.depth_image_vertical_lines=o.vertical_lines;
    c.depth_image_min_range=o.depth_min_range_m;c.max_raycast_enhancement_range=o.enhancement_max_range_m;
    c.raycast_enhancement_depth_margin=o.enhancement_margin_m;c.inpaint_size=o.inpaint_size;
    c.erosion_size=o.erosion_size;c.min_raycast_enhancement_area=o.min_enhancement_area;
    c.depth_image_top_margin=o.depth_top_margin;c.learn_fov=false;c.enable_fov_mask=false;c.num_threads=o.threads;
    core.set_params(c);
    core.set_raycast_enhancement_callback([](const freedom::DepthImage&){});
  }
  Eigen::Isometry3d pose(const Eigen::Matrix4d& tf) const {
    Eigen::Isometry3d p=Eigen::Isometry3d::Identity();p.matrix()=tf;return p*imu_lidar;
  }
  Eigen::Vector3d local(const pcl::PointXYZI& p) const {
    // Match the float source point representation supplied to FreeDOM exactly.
    return (imu_lidar.inverse()*p.getVector3fMap().cast<double>()).cast<float>().cast<double>();
  }
  bool eligible(const Eigen::Vector3d& world,const Eigen::Vector3d& origin) const {
    const auto delta=(world-origin).eval();const double d=delta.squaredNorm();
    return d>=o.sensor_min_range_m*o.sensor_min_range_m && d<=o.sensor_max_range_m*o.sensor_max_range_m &&
      delta.z()>=o.sensor_min_z_m && delta.z()<=o.sensor_max_z_m;
  }
  bool retained(const Eigen::Vector3d& point) const {
    const auto& m=core.final_map();freedom::Index s,v,b;freedom::LinearIndex vi,si;
    m.getSubVoxelIdxFromPoint(point,s);m.getVoxelIdxFromSubVoxelIdx(s,v);m.getBlockIdxFromSubVoxelIdx(s,b);
    auto it=m.get_static_blocks().find(b);if(it==m.get_static_blocks().end())return false;
    m.getLocalVoxelLinearIdxFromVoxelIdx(v,vi);if(!it->second.is_static_voxel_allocated(vi))return false;
    m.getLocalSubVoxelLinearIdxFromSubvoxelIdx(s,si);const auto& voxel=it->second.getStaticVoxel(vi);
    return voxel.scan_in_subvoxel[si]!=freedom::StaticVoxel::NOT_A_SCAN && voxel.dynamic_level[si]==freedom::DynamicLevel::STATIC;
  }
};
FreedomFilter::FreedomFilter(const FreedomOptions& o,const Eigen::Isometry3d& tf):impl_(new Impl(o,tf)) {}
FreedomFilter::~FreedomFilter()=default;
std::size_t FreedomFilter::integrate(const Cloud& raw,const Eigen::Matrix4d& pose) {
  auto& a=*impl_;if(a.finished)throw std::logic_error("FreeDOM integration after finish");
  pcl::PointCloud<pcl::PointXYZ> cloud;cloud.reserve(raw.size());
  for(const auto& p:raw)if(p.getVector3fMap().allFinite()) {
    const auto q=a.local(p);pcl::PointXYZ r;r.getVector3fMap()=q.cast<float>();cloud.push_back(r);
  }
  const auto tf=a.pose(pose);
  for(const auto& p:cloud){const Eigen::Vector3d world=tf*p.getVector3fMap().cast<double>();if(!world.allFinite() || world.cwiseAbs().maxCoeff()>1e7)throw std::runtime_error("invalid FreeDOM world point");}
  auto start=std::chrono::steady_clock::now();if(!cloud.empty())a.core.pointcloud_integrate(cloud,tf);
  a.integrate_seconds+=std::chrono::duration<double>(std::chrono::steady_clock::now()-start).count();
  ++a.scans;a.finite+=cloud.size();return cloud.size();
}
void FreedomFilter::finish(){if(impl_->finished)throw std::logic_error("FreeDOM repeated finish");impl_->finished=true;}
std::vector<std::uint8_t> FreedomFilter::classify(const Cloud& raw,const Eigen::Matrix4d& pose) {
  auto& a=*impl_;if(!a.finished)throw std::logic_error("FreeDOM classification before finish");
  auto start=std::chrono::steady_clock::now();const auto tf=a.pose(pose);std::vector<std::uint8_t> mask;mask.reserve(raw.size());
  for(const auto& p:raw)if(p.getVector3fMap().allFinite()) {
    const Eigen::Vector3d world=tf*a.local(p);bool remove=false;
    if(a.eligible(world,tf.translation())){++a.in_scope;remove=!a.retained(world);if(remove)++a.candidates;}
    else ++a.out_scope;
    mask.push_back(remove);
  }
  a.classify_seconds+=std::chrono::duration<double>(std::chrono::steady_clock::now()-start).count();return mask;
}
YAML::Node FreedomFilter::statistics() const {
  const auto& a=*impl_;YAML::Node n;n["backend"]="freedom";n["processed_scans"]=a.scans;
  n["finite_input_points"]=a.finite;n["in_scope_points"]=a.in_scope;n["out_of_scope_retained_points"]=a.out_scope;
  n["candidate_removed_points"]=a.candidates;n["integration_sec"]=a.integrate_seconds;n["classification_sec"]=a.classify_seconds;
  n["threads"]=a.o.threads;n["sub_voxel_m"]=a.o.sub_voxel_m;n["voxel_m"]=a.o.sub_voxel_m*std::pow(2,a.o.voxel_depth);
  n["conservative_connectivity"]=a.o.conservative_connectivity;
  n["raycast_enhancement"]=a.o.raycast_enhancement;n["mask_semantics"]="final_spatial_static_state; original finite scan points; out-of-scope retained";
  return n;
}
}
