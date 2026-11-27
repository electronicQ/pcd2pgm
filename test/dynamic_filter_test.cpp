#include "voxel_map_tools/dynamic_filter.hpp"
#include <gtest/gtest.h>
#include <limits>
using namespace voxel_map_tools;
using V = Eigen::Vector3d;
TEST(DynamicRemoval, StationaryTenSecondsThenLeavesAndFutureRaysRemoveOldHits) {
  DynamicOptions o; o.backend="raycast";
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
  DynamicOptions o; o.backend="raycast";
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
  DynamicOptions o; o.backend="raycast";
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
  DynamicOptions o; o.backend="raycast";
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
  DynamicOptions o; o.backend="raycast";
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
  DynamicOptions o; o.backend="raycast";
  o.min_free_bins = 1;
  EXPECT_THROW(o.validate(), std::invalid_argument);
  o = DynamicOptions(); o.backend="raycast";
  o.time_bin_sec = 0;
  EXPECT_THROW(o.validate(), std::invalid_argument);
  o = DynamicOptions(); o.backend="raycast";
  DynamicFilter f(o);
  EXPECT_THROW(f.ray(V::Zero(), V::Ones(), 0), std::logic_error);
}

TEST(DynamicRemoval, SparseLateEvidenceDoesNotErasePersistentStaticStructure) {
  DynamicOptions o; o.backend="raycast";
  DynamicFilter f(o);
  for (int i = 0; i <= 100; ++i)
    f.hit(V(2, 0, 0), i);
  f.prepare();
  for (double t : {120., 121., 122.})
    f.ray(V::Zero(), V(5, 0, 0), t);
  f.finish();
  EXPECT_FALSE(f.removed(V(2, 0, 0)));
}

TEST(DynamicRemoval, CachedParallelMatchesReferenceIncludingSplitTimeBins) {
  for (double margin : {0., 1.}) {
    DynamicOptions ref_options;
    ref_options.occupied_time_margin_sec = margin;
    DynamicFilter reference(ref_options);
    std::vector<V> cells;
    for (int sign : {-1, 1})
      for (int y = -4; y <= 4; ++y)
        for (int z = -2; z <= 2; ++z)
          cells.emplace_back(sign * 2., .15 * y, .15 * z);
    auto hits = [&](DynamicFilter &f) {
      for (int t = 0; t < 25; ++t)
        for (std::size_t i = 0; i < cells.size(); ++i)
          if (t == 0 || (i % 3 == 0 && t % 2 == 0)) f.hit(cells[i], t);
      f.prepare();
    };
    hits(reference);
    std::vector<RayScan> scans;
    for (int frame = 0; frame < 160; ++frame) {
      RayScan scan;
      scan.time = frame * .25;
      scan.origin = V(0, (frame % 3 - 1) * .01, 0);
      for (const auto &p : cells) {
        scan.endpoints.push_back(scan.origin + 4 * (p - scan.origin));
        // Duplicate rays must not duplicate independent time-bin votes.
        scan.endpoints.push_back(scan.endpoints.back());
      }
      scan.endpoints.push_back(V::Zero()); // Too short: no free evidence.
      scans.push_back(std::move(scan));
    }
    for (const auto &scan : scans)
      for (const auto &p : scan.endpoints)
        reference.ray(scan.origin, p, scan.time);
    reference.finish();
    ASSERT_GT(reference.statistics()["candidate_dynamic_voxels"].as<int>(), 0);
    for (int threads : {1, 4}) {
      auto options = ref_options;
      options.ray_threads = threads;
      DynamicFilter optimized(options);
      hits(optimized);
      // Seven scans split 1-second bins across calls; also test one large call.
      const auto batch_size = threads == 1 ? scans.size() : std::size_t(7);
      for (std::size_t i = 0; i < scans.size(); i += batch_size) {
        std::vector<RayScan> batch(scans.begin() + i,
            scans.begin() + std::min(scans.size(), i + batch_size));
        optimized.ray_scans(batch);
      }
      optimized.finish();
      for (const auto &p : cells)
        EXPECT_EQ(reference.removed(p), optimized.removed(p));
      for (const auto *name : {"occupied_voxels", "candidate_dynamic_voxels",
                               "tested_rays", "independent_free_bin_votes"})
        EXPECT_EQ(reference.statistics()[name].as<std::uint64_t>(),
                  optimized.statistics()[name].as<std::uint64_t>()) << name;
      EXPECT_GT(optimized.statistics()["completed_block_skips"].as<int>(), 0);
    }
  }
}

TEST(DynamicRemoval, ParallelBatchRejectsBadInputAndKeepsPhaseChecks) {
  DynamicOptions o; o.backend="raycast";
  o.ray_threads = 0;
  EXPECT_THROW(o.validate(), std::invalid_argument);
  o.ray_threads = 65;
  EXPECT_THROW(o.validate(), std::invalid_argument);
  o.ray_threads = 4;
  o.ray_optimization = false;
  EXPECT_THROW(o.validate(), std::invalid_argument);
  o = DynamicOptions(); o.backend="raycast";
  DynamicFilter f(o);
  RayScan scan;
  scan.endpoints.push_back(V(5, 0, 0));
  EXPECT_THROW(f.ray_scans({scan}), std::logic_error);
  f.hit(V(2, 0, 0), 0);
  f.prepare();
  scan.time = 5;
  auto bad = scan;
  bad.time = 4;
  EXPECT_THROW(f.ray_scans({scan, bad}), std::invalid_argument);
  bad = scan;
  bad.endpoints[0].x() = std::numeric_limits<double>::quiet_NaN();
  EXPECT_THROW(f.ray_scans({bad}), std::invalid_argument);
  f.ray_scans({scan});
  f.ray_scans({scan}); // A split/repeated bin still contributes only one vote.
  f.finish();
  EXPECT_EQ(f.statistics()["independent_free_bin_votes"].as<int>(), 1);
  EXPECT_FALSE(f.removed(V(2, 0, 0)));
  EXPECT_THROW(f.ray_scans({scan}), std::logic_error);
}
