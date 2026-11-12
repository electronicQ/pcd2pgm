#include "voxel_map_tools/dynamic_filter.hpp"
#include <gtest/gtest.h>
using namespace voxel_map_tools;
using V = Eigen::Vector3d;
TEST(DynamicRemoval, StationaryTenSecondsThenLeavesAndFutureRaysRemoveOldHits) {
  DynamicOptions o;
  DynamicFilter f(o);
  for (int i = 0; i <= 100; ++i)
    f.hit(V(2, 0, 0), i * .1);
  f.hit(V(5, 0, 0), 20);
  f.prepare();
  for (double t : {12., 13., 14., 20.})
    f.ray(V(0, 0, 0), V(5, 0, 0), t);
  f.finish();
  EXPECT_TRUE(f.removed(V(2, 0, 0)));
  EXPECT_FALSE(f.removed(V(5, 0, 0)));
}
TEST(DynamicRemoval, OcclusionAndUnobservedSurfaceAreNotFree) {
  DynamicOptions o;
  DynamicFilter f(o);
  f.hit(V(2, 0, 0), 0);
  f.hit(V(2, 1, 0), 0);
  f.prepare();
  for (double t : {12., 13., 14.}) {
    f.ray(V(0, 0, 0), V(1, 0, 0), t);
    f.ray(V(0, 0, 0), V(5, 3, 0), t);
  }
  f.finish();
  EXPECT_FALSE(f.removed(V(2, 0, 0)));
  EXPECT_FALSE(f.removed(V(2, 1, 0)));
}
TEST(DynamicRemoval, SameTimeHitsAndManySameBinRaysCannotDelete) {
  DynamicOptions o;
  DynamicFilter f(o);
  f.hit(V(3, 0, 0), 0);
  for (int i = 0; i < 20; ++i)
    f.hit(V(2, 0, 0), i);
  f.prepare();
  for (int i = 0; i < 20; ++i)
    f.ray(V(0, 0, 0), V(6, 0, 0), i);
  for (int i = 0; i < 100; ++i)
    f.ray(V(0, 0, 0), V(6, 0, 0), 30.1);
  f.finish();
  EXPECT_FALSE(f.removed(V(2, 0, 0)));
  // The second cell has sufficient separated evidence, independently of hits.
  EXPECT_TRUE(f.removed(V(3, 0, 0)));
}
TEST(DynamicRemoval, EndpointGuardThinSurfacesAndNegativeBoundaryRays) {
  DynamicOptions o;
  DynamicFilter f(o);
  f.hit(V(2, 0, 0), 0);
  f.hit(V(-2, 0, 0), 0);
  f.hit(V(-2, .18, 0), 0);
  f.prepare();
  for (double t : {5., 6., 7.}) {
    f.ray(V::Zero(), V(2.1, 0, 0), t);
    f.ray(V::Zero(), V(-5, 0, 0), t);
  }
  f.finish();
  EXPECT_FALSE(f.removed(V(2, 0, 0)));
  EXPECT_TRUE(f.removed(V(-2, 0, 0)));
  EXPECT_FALSE(f.removed(V(-2, .18, 0)));
}
TEST(DynamicRemoval, LongGapRevisitAndFreeBeforeHitAreBothUsed) {
  DynamicOptions o;
  DynamicFilter f(o);
  f.hit(V(2, 0, 0), 20);
  f.hit(V(2, 0, 0), 120);
  f.prepare();
  for (double t : {0., 1., 2., 60., 61., 62.})
    f.ray(V(0, 0, 0), V(5, 0, 0), t);
  f.finish();
  EXPECT_TRUE(f.removed(V(2, 0, 0)));
}
TEST(DynamicRemoval, InvalidOptionsAndPhaseOrderFailClearly) {
  DynamicOptions o;
  o.min_free_bins = 1;
  EXPECT_THROW(o.validate(), std::invalid_argument);
  o = DynamicOptions();
  o.time_bin_sec = 0;
  EXPECT_THROW(o.validate(), std::invalid_argument);
  o = DynamicOptions();
  DynamicFilter f(o);
  EXPECT_THROW(f.ray(V::Zero(), V::Ones(), 0), std::logic_error);
}

TEST(DynamicRemoval, SparseLateEvidenceDoesNotErasePersistentStaticStructure) {
  DynamicOptions o;
  DynamicFilter f(o);
  for (int i = 0; i <= 100; ++i)
    f.hit(V(2, 0, 0), i);
  f.prepare();
  for (double t : {120., 121., 122.})
    f.ray(V::Zero(), V(5, 0, 0), t);
  f.finish();
  EXPECT_FALSE(f.removed(V(2, 0, 0)));
}
