#include "voxel_map_tools/freedom_filter.hpp"
#include <gtest/gtest.h>
#include <limits>
using namespace voxel_map_tools;
namespace {
FreedomOptions options() {
  FreedomOptions o;o.sensor_max_range_m=12;o.raycast_max_range_m=12;
  o.enhancement_max_range_m=10;o.sensor_min_z_m=-5;o.sensor_max_z_m=5;
  o.raycast_enhancement=false;o.threads=1;return o;
}
FreedomFilter::Cloud wall(float x) {
  FreedomFilter::Cloud c;
  for(int y=-12;y<=12;++y)for(int z=-12;z<=12;++z) {
    pcl::PointXYZI p;p.x=x;p.y=y*.1f+.03f;p.z=z*.1f+.03f;p.intensity=42;c.push_back(p);
  }return c;
}
}
TEST(FreedomAdapter, ConfigurationRoundtripAndInvalidInputs) {
  auto o=options();FreedomOptions p;p.load(o.yaml());EXPECT_DOUBLE_EQ(p.sensor_max_range_m,12);
  EXPECT_EQ(p.raycast_enhancement,false);p.validate();
  EXPECT_THROW(p.load(YAML::Load("typo: 3")),std::invalid_argument);
  p.vertical_lines=0;EXPECT_THROW(p.validate(),std::invalid_argument);
  p=o;p.block_depth=0;EXPECT_THROW(p.validate(),std::invalid_argument);
}
TEST(FreedomAdapter, FinalMapKeepsObservedSurfaceAndPreservesFiniteOrder) {
  auto o=options();FreedomFilter f(o,Eigen::Isometry3d::Identity());auto c=wall(-4.03f);
  pcl::PointXYZI invalid;invalid.x=std::numeric_limits<float>::quiet_NaN();c.insert(c.begin(),invalid);
  const auto pose=Eigen::Matrix4d::Identity();
  EXPECT_THROW(f.classify(c,pose),std::logic_error);
  EXPECT_EQ(f.integrate(c,pose),625u);f.finish();
  auto mask=f.classify(c,pose);ASSERT_EQ(mask.size(),625u);
  EXPECT_EQ(std::count(mask.begin(),mask.end(),0),625);
  EXPECT_THROW(f.integrate(c,pose),std::logic_error);
  EXPECT_THROW(f.finish(),std::logic_error);
}
TEST(FreedomAdapter, SensorExtrinsicAndOutsideScopeAreHandledConservatively) {
  auto o=options();Eigen::Isometry3d ext=Eigen::Isometry3d::Identity();
  ext.linear()=Eigen::AngleAxisd(.5,Eigen::Vector3d::UnitZ()).toRotationMatrix();
  ext.translation()<<.3,-.2,.1;
  auto c=wall(4.03f);
  for(auto& p:c)p.getVector3fMap()=(ext*p.getVector3fMap().cast<double>()).cast<float>();
  Eigen::Matrix4d pose=Eigen::Matrix4d::Identity();pose(0,3)=-3.7;pose(1,3)=2.1;
  FreedomFilter f(o,ext);f.integrate(c,pose);f.finish();
  pcl::PointXYZI far;far.x=20;far.y=0;far.z=0;c.push_back(far);
  auto mask=f.classify(c,pose);ASSERT_EQ(mask.size(),626u);
  EXPECT_EQ(std::count(mask.begin(),mask.end(),0),626);
  EXPECT_EQ(f.statistics()["out_of_scope_retained_points"].as<int>(),1);
}
TEST(FreedomAdapter, FutureBackgroundRaysRemoveTemporaryForeground) {
  auto o=options();FreedomFilter f(o,Eigen::Isometry3d::Identity());
  auto foreground=wall(2.03f),background=wall(6.03f);
  for(auto& p:background){p.y*=3;p.z*=3;}
  auto pose=Eigen::Matrix4d::Identity();
  f.integrate(foreground,pose);
  for(int i=0;i<30;++i)f.integrate(background,pose);
  f.finish();auto removed=f.classify(foreground,pose),kept=f.classify(background,pose);
  EXPECT_GT(std::count(removed.begin(),removed.end(),1),500);
  EXPECT_EQ(std::count(kept.begin(),kept.end(),0),625);
}
TEST(FreedomAdapter, SparseAndEmptyScansWithSeveralThreads) {
  auto o=options();o.threads=4;o.raycast_enhancement=true;
  FreedomFilter f(o,Eigen::Isometry3d::Identity());FreedomFilter::Cloud empty,c;
  pcl::PointXYZI p;p.x=4.03;p.y=.03;p.z=.03;p.intensity=12;c.push_back(p);
  EXPECT_EQ(f.integrate(empty,Eigen::Matrix4d::Identity()),0u);
  EXPECT_EQ(f.integrate(c,Eigen::Matrix4d::Identity()),1u);f.finish();
  EXPECT_TRUE(f.classify(empty,Eigen::Matrix4d::Identity()).empty());
  EXPECT_EQ(f.classify(c,Eigen::Matrix4d::Identity()),std::vector<std::uint8_t>{0});
}

TEST(FreedomAdapter, ConservativeConnectivityConfiguration) {
  auto o=options();EXPECT_EQ(o.conservative_connectivity,26);
  for(int n:{0,6,18,26}) {
    o.conservative_connectivity=n;FreedomOptions copy;copy.load(o.yaml());
    copy.validate();EXPECT_EQ(copy.conservative_connectivity,n);
  }
  for(int n:{-1,1,7,27}) {
    o.conservative_connectivity=n;EXPECT_THROW(o.validate(),std::invalid_argument);
  }
  FreedomOptions legacy;legacy.load(YAML::Load("counts_to_free: 1"));
  EXPECT_EQ(legacy.conservative_connectivity,26);
}
TEST(FreedomAdapter, SelfOnlyConfirmsSparseBackgroundWithoutFreeNeighbours) {
  auto o=options();o.counts_to_free=1;
  // Place the sensor inside a voxel, avoiding exact-boundary ray traversal.
  Eigen::Matrix4d pose=Eigen::Matrix4d::Identity();
  pose.block<3,1>(0,3).setConstant(.13);
  FreedomFilter::Cloud foreground,background;
  pcl::PointXYZI p;p.x=2.03f;p.y=.03f;p.z=.03f;p.intensity=42;foreground.push_back(p);
  p.x=6.03f;background.push_back(p);
  for(int n:{26,0}) {
    o.conservative_connectivity=n;FreedomFilter f(o,Eigen::Isometry3d::Identity());
    f.integrate(foreground,pose);
    for(int i=0;i<4;++i)f.integrate(background,pose);
    f.finish();
    EXPECT_EQ(f.classify(foreground,pose),std::vector<std::uint8_t>{static_cast<std::uint8_t>(n==0)});
    EXPECT_EQ(f.classify(background,pose),std::vector<std::uint8_t>{0});
    EXPECT_EQ(f.statistics()["conservative_connectivity"].as<int>(),n);
  }
}

TEST(FreedomAdapter, ZeroDepthKeepsSurfaceAndRejectsNegativeDepth) {
  auto o=options();o.voxel_depth=0;o.conservative_connectivity=6;
  FreedomOptions loaded;loaded.load(o.yaml());EXPECT_NO_THROW(loaded.validate());
  EXPECT_EQ(loaded.voxel_depth,0);
  auto invalid=o;invalid.voxel_depth=-1;EXPECT_THROW(invalid.validate(),std::invalid_argument);
  FreedomFilter f(o,Eigen::Isometry3d::Identity());auto c=wall(-4.03f);
  f.integrate(c,Eigen::Matrix4d::Identity());f.finish();
  const auto mask=f.classify(c,Eigen::Matrix4d::Identity());
  EXPECT_EQ(mask.size(),625u);EXPECT_EQ(std::count(mask.begin(),mask.end(),0),625);
  EXPECT_DOUBLE_EQ(f.statistics()["voxel_m"].as<double>(),.1);
}
TEST(FreedomAdapter, ZeroDepthFutureRaysRemoveForegroundAndKeepBackground) {
  auto o=options();o.voxel_depth=0;o.conservative_connectivity=0;
  FreedomFilter f(o,Eigen::Isometry3d::Identity());
  auto foreground=wall(2.03f),background=wall(6.03f);
  for(auto& p:background){p.y*=3;p.z*=3;}
  const auto pose=Eigen::Matrix4d::Identity();f.integrate(foreground,pose);
  for(int i=0;i<30;++i)f.integrate(background,pose);
  f.finish();const auto removed=f.classify(foreground,pose),kept=f.classify(background,pose);
  EXPECT_GT(std::count(removed.begin(),removed.end(),1),500);
  EXPECT_EQ(std::count(kept.begin(),kept.end(),0),625);
}
