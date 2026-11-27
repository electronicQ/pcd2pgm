#include "voxel_map_tools/processor.hpp"
#include <Eigen/Geometry>
#include <atomic>
#include <fstream>
#include <gtest/gtest.h>
#include <pcl/io/pcd_io.h>
#include <unistd.h>
namespace fs = std::filesystem;
using namespace voxel_map_tools;
using Cloud = pcl::PointCloud<pcl::PointXYZI>;
namespace {
std::atomic<int> seq{0};
struct Fixture : testing::Test {
  fs::path root;
  void SetUp() override {
    root = fs::temp_directory_path() /
           ("voxel_map_tools_test_" + std::to_string(getpid()) + "_" +
            std::to_string(seq++));
    fs::create_directories(root / "scans");
  }
  void TearDown() override {
    std::error_code e;
    fs::remove_all(root, e);
  }
  void map(const Cloud &world, int frames = 5) {
    YAML::Node rows;
    for (int i = 0; i < frames; ++i) {
      Eigen::Matrix4f tf = Eigen::Matrix4f::Identity();
      tf.topLeftCorner<3, 3>() =
          Eigen::AngleAxisf(.1f * i, Eigen::Vector3f::UnitZ())
              .toRotationMatrix();
      tf(0, 3) = .1f * i;
      tf(2, 3) = 1.2f;
      Cloud local;
      for (const auto &p : world) {
        Eigen::Vector4f v = tf.inverse() * Eigen::Vector4f(p.x, p.y, p.z, 1);
        pcl::PointXYZI q;
        q.x = v.x();
        q.y = v.y();
        q.z = v.z();
        q.intensity = p.intensity;
        local.push_back(q);
      }
      pcl::io::savePCDFileBinary(
          (root / "scans" / (std::to_string(i) + ".pcd")).string(), local);
      YAML::Node row;
      row["id"] = i;
      row["session"] = 0;
      row["points"] = world.size();
      row["file"] = "scans/" + std::to_string(i) + ".pcd";
      row["stamp"] = double(i);
      Eigen::Quaternionf q(tf.topLeftCorner<3, 3>());
      for (double v : {double(tf(0, 3)), 0.0, 1.2, double(q.x()), double(q.y()),
                       double(q.z()), double(q.w())})
        row["pose"].push_back(v);
      rows.push_back(row);
    }
    std::ofstream(root / "scans.yaml") << rows;
    YAML::Node m;
    m["format"] = "voxel_slam_sc_scans";
    m["version"] = 4;
    m["frame"] = "imu";
    m["scan_count"] = frames;
    m["leaf_size_m"] = .04;
    std::ofstream(root / "manifest.yaml") << m;
  }
  Config config() {
    Config c;
    c.dynamic.backend = "raycast";
    c.input_map = root;
    c.window_scans = 4;
    c.stride_scans = 2;
    c.processing_leaf = .04;
    c.full_leaf = .04;
    c.nonground_leaf = .04;
    c.obstacles_leaf = .02;
    c.min_support = 20;
    return c;
  }
  Cloud read(const std::string &name) {
    Cloud p;
    EXPECT_GE(pcl::io::loadPCDFile((root / "processed" / name).string(), p), 0);
    return p;
  }
};
void add(Cloud &c, double x, double y, double z, float tag) {
  pcl::PointXYZI p;
  p.x = x;
  p.y = y;
  p.z = z;
  p.intensity = tag;
  c.push_back(p);
}
Cloud scene(double slope = 0) {
  Cloud c;
  for (int x = -30; x <= 30; ++x)
    for (int y = -30; y <= 30; ++y)
      add(c, .12 * x, .12 * y, slope * .12 * x, 1);
  add(c, .48, .48, slope * .48 + .30, 30);
  add(c, .96, .48, slope * .96 + 1.50, 150);
  add(c, 1.44, .48, slope * 1.44 + .29, 29);
  add(c, 1.92, .48, slope * 1.92 + 1.51, 151);
  add(c, 2.4, .48, slope * 2.4 + .15, 15);
  add(c, -.48, -.48, slope * -.48 - .3, 9);
  for (int x = 8; x < 16; ++x)
    for (int y = 8; y < 16; ++y)
      add(c, .12 * x, .12 * y, slope * .12 * x + .8, 80);
  for (int x = -15; x < -7; ++x)
    for (int y = 8; y < 16; ++y)
      add(c, .12 * x, .12 * y, 3, 300);
  // Wall cannot be selected as a horizontal ground surface.
  for (int y = -15; y <= 15; ++y)
    for (int z = 1; z <= 18; ++z)
      add(c, 2.9, .12 * y, .12 * z + slope * 2.9, 200);
  // An isolated distant roof has no connected ground seed.
  for (int x = 0; x < 9; ++x)
    for (int y = 0; y < 9; ++y)
      add(c, 20 + .12 * x, 20 + .12 * y, 3, 400);
  return c;
}
bool tag(const Cloud &c, float t) {
  for (const auto &p : c)
    if (std::abs(p.intensity - t) < .1)
      return true;
  return false;
}
TEST_F(Fixture, FlatSceneTransformsWindowsAndObstacleHeightBoundaries) {
  auto world = scene();
  map(world);
  auto c = config();
  auto result = process(c);
  EXPECT_EQ(result["scan_count"].as<int>(), 5);
  EXPECT_EQ(result["counts"]["input"].as<std::size_t>(), world.size() * 5);
  EXPECT_EQ(result["counts"]["windows"].as<int>(), 3);
  EXPECT_GT(result["ground_model_coverage"].as<double>(), .75);
  auto obs = read("map_obstacles.pcd");
  EXPECT_TRUE(tag(obs, 30));
  EXPECT_TRUE(tag(obs, 150));
  EXPECT_TRUE(tag(obs, 80));
  EXPECT_FALSE(tag(obs, 29));
  EXPECT_FALSE(tag(obs, 151));
  EXPECT_FALSE(tag(obs, 15));
  EXPECT_FALSE(tag(obs, 9));
  EXPECT_FALSE(tag(obs, 300));
  EXPECT_FALSE(tag(obs, 400));
  auto ng = read("map_nonground.pcd");
  EXPECT_FALSE(tag(ng, 1));
  EXPECT_FALSE(tag(ng, 9));
  EXPECT_TRUE(tag(ng, 15));
  EXPECT_TRUE(tag(ng, 300));
  EXPECT_TRUE(tag(ng, 400));
  EXPECT_GT(result["counts"]["unknown"].as<int>(), 0);
}
TEST_F(Fixture, SlopeUsesVerticalHeightAndContinuousPatches) {
  map(scene(.2));
  auto result = process(config());
  EXPECT_GT(result["ground_model_coverage"].as<double>(), .75);
  auto ng = read("map_nonground.pcd");
  EXPECT_FALSE(tag(ng, 1));
  auto obs = read("map_obstacles.pcd");
  EXPECT_TRUE(tag(obs, 30));
  EXPECT_TRUE(tag(obs, 150));
  EXPECT_FALSE(tag(obs, 29));
}
TEST_F(Fixture, GridHasCorrectOriginYFlipUnknownAndOccupiedPriority) {
  map(scene());
  auto c = config();
  process(c);
  auto meta = YAML::LoadFile((root / "processed/map.yaml").string());
  EXPECT_EQ(meta["mode"].as<std::string>(), "trinary");
  EXPECT_DOUBLE_EQ(meta["resolution"].as<double>(), .1);
  std::ifstream f(root / "processed/map.pgm", std::ios::binary);
  std::string magic;
  std::size_t w, h;
  int max;
  f >> magic >> w >> h >> max;
  f.get();
  std::vector<unsigned char> image(w * h);
  f.read(reinterpret_cast<char *>(image.data()), image.size());
  ASSERT_TRUE(f.good());
  EXPECT_EQ(magic, "P5");
  EXPECT_EQ(max, 255);
  const auto origin = meta["origin"].as<std::vector<double>>();
  auto pixel = [&](double x, double y) {
    auto ix = std::int64_t(std::floor((x - origin[0]) / .1 + 1e-7));
    auto iy = std::int64_t(std::floor((y - origin[1]) / .1 + 1e-7));
    return image.at((h - 1 - iy) * w + ix);
  };
  EXPECT_EQ(pixel(.48, .48), 0);
  EXPECT_EQ(pixel(-2.04, -2.04), 254);
  EXPECT_EQ(image[0], 205);
  for (int v : {0, 254, 205}) {
    double occ = 1 - double(v) / 255;
    int decoded = occ > .65 ? 100 : occ < .196 ? 0 : -1;
    EXPECT_EQ(decoded, v == 0 ? 100 : v == 254 ? 0 : -1);
  }
}
TEST_F(Fixture, NoGroundRetainsUnknownPointsAndProducesUnknownGrid) {
  Cloud roof;
  for (int x = -20; x < 20; ++x)
    for (int y = -20; y < 20; ++y)
      add(roof, x * .1, y * .1, 3, 300);
  map(roof);
  auto r = process(config());
  EXPECT_EQ(r["counts"]["accepted_planes"].as<int>(), 0);
  EXPECT_EQ(r["output_points"]["obstacles"].as<int>(), 0);
  EXPECT_EQ(r["grid"]["free_cells"].as<int>(), 0);
  EXPECT_EQ(r["grid"]["occupied_cells"].as<int>(), 0);
  EXPECT_GT(r["output_points"]["nonground"].as<int>(), 0);
  EXPECT_TRUE(fs::exists(root / "processed/map_obstacles.pcd"));
}
TEST_F(Fixture, SaveFlagsOverwriteAndFullMapIndependence) {
  auto points = scene();
  add(points, 50, 50, 5, 999);
  map(points);
  auto c = config();
  auto first = process(c);
  std::ofstream(root / "processed/user_file.txt") << "preserve";
  EXPECT_THROW(process(c), std::runtime_error);
  c.radius_filter = true;
  c.save_obstacles = false;
  c.save_grid = false;
  auto second = process(c, true);
  EXPECT_EQ(first["output_points"]["full"].as<std::size_t>(),
            second["output_points"]["full"].as<std::size_t>());
  EXPECT_LT(second["counts"]["processed"].as<std::size_t>(),
            first["counts"]["processed"].as<std::size_t>());
  EXPECT_FALSE(fs::exists(root / "processed/map_obstacles.pcd"));
  EXPECT_FALSE(fs::exists(root / "processed/map.yaml"));
  EXPECT_TRUE(fs::exists(root / "processed/user_file.txt"));
  c.save_full = false;
  c.save_nonground = false;
  c.save_obstacles = true;
  c.save_grid = true;
  c.obstacles_leaf = .4;
  auto third = process(c, true);
  EXPECT_FALSE(fs::exists(root / "processed/map_full.pcd"));
  EXPECT_FALSE(fs::exists(root / "processed/map_nonground.pcd"));
  EXPECT_GT(third["grid"]["occupied_cells"].as<int>(), 0);
}
TEST_F(Fixture, RejectsInvalidInputAndUnsafeOutputsWithoutReplacingResults) {
  map(scene(), 1);
  auto c = config();
  c.output_dir = root;
  EXPECT_THROW(process(c, true), std::invalid_argument);
  c = config();
  c.window_scans = 1;
  c.stride_scans = 2;
  EXPECT_THROW(c.validate(), std::invalid_argument);
  c = config();
  c.max_grid_cells = 1;
  EXPECT_THROW(process(c), std::runtime_error);
  EXPECT_FALSE(fs::exists(root / "processed/statistics.yaml"));
  c = config();
  c.obstacle_min = 2;
  c.obstacle_max = 1;
  EXPECT_THROW(c.validate(), std::invalid_argument);
}
TEST_F(Fixture, ConfigRoundTripAndFullOnlySkipsGround) {
  map(scene(), 1);
  auto c = config();
  c.save_nonground = false;
  c.save_obstacles = false;
  c.save_grid = false;
  std::ofstream(root / "config.yaml") << c.yaml();
  auto loaded = load_config(root / "config.yaml");
  auto r = process(loaded);
  EXPECT_EQ(r["counts"]["windows"].as<int>(), 0);
  EXPECT_TRUE(fs::exists(root / "processed/map_full.pcd"));
  EXPECT_FALSE(fs::exists(root / "processed/map.pgm"));
}
TEST_F(Fixture,
       LaterGroundObservationsResolveEarlierUnknownWithoutDuplicatingFrames) {
  map(scene(), 2);
  Cloud sparse;
  add(sparse, .48, .48, -1.2, 1);
  add(sparse, .96, .48, -1.2, 1);
  pcl::io::savePCDFileBinary((root / "scans/0.pcd").string(), sparse);
  auto index = YAML::LoadFile((root / "scans.yaml").string());
  index[0]["points"] = sparse.size();
  std::ofstream(root / "scans.yaml") << index;
  auto c = config();
  c.window_scans = 1;
  c.stride_scans = 1;
  auto result = process(c);
  EXPECT_EQ(result["scan_count"].as<int>(), 2);
  EXPECT_FALSE(tag(read("map_nonground.pcd"), 1));
}
TEST_F(Fixture, SparseVoxelSamplingWorksAcrossLargeThreeDimensionalExtents) {
  Cloud points;
  for (int i = 0; i < 100; ++i) {
    add(points, .41, .41, .41, 1);
    add(points, 1000.41, 1000.41, 1000.41, 2);
  }
  map(points, 1);
  auto c = config();
  c.save_grid = false;
  c.processing_leaf = .1;
  auto result = process(c);
  EXPECT_EQ(result["counts"]["processed"].as<int>(), 2);
  EXPECT_EQ(result["output_points"]["full"].as<int>(), 2);
}
TEST_F(Fixture, GridIndependentOfAllOutputPcdVoxelSizesAndGridOnlyMode) {
  map(scene(), 2);
  auto c = config();
  auto first = process(c);
  c.full_leaf = .5;
  c.nonground_leaf = .5;
  c.obstacles_leaf = .8;
  auto second = process(c, true);
  EXPECT_EQ(first["grid"]["occupied_cells"].as<int>(),
            second["grid"]["occupied_cells"].as<int>());
  EXPECT_EQ(first["grid"]["free_cells"].as<int>(),
            second["grid"]["free_cells"].as<int>());
  EXPECT_LT(second["output_points"]["obstacles"].as<int>(),
            first["output_points"]["obstacles"].as<int>());
  c.save_full = c.save_nonground = c.save_obstacles = false;
  auto third = process(c, true);
  EXPECT_EQ(third["grid"]["occupied_cells"].as<int>(),
            first["grid"]["occupied_cells"].as<int>());
  EXPECT_TRUE(fs::exists(root / "processed/map.yaml"));
  EXPECT_FALSE(fs::exists(root / "processed/map_full.pcd"));
  EXPECT_FALSE(fs::exists(root / "processed/map_nonground.pcd"));
  EXPECT_FALSE(fs::exists(root / "processed/map_obstacles.pcd"));
}
TEST_F(
    Fixture,
    DynamicLongStationaryObjectIsRemovedFromEveryOutputAfterLaterVisibility) {
  map(scene(), 16);
  auto rows = YAML::LoadFile((root / "scans.yaml").string());
  for (int i = 0; i < 16; ++i) {
    Cloud cloud = scene();
    if (i <= 10)
      add(cloud, 2, 0, .8, 909);
    add(cloud, 5, 0, .2, 919);
    for (auto &p : cloud)
      p.z -= 1.2f;
    pcl::io::savePCDFileBinary(
        (root / "scans" / (std::to_string(i) + ".pcd")).string(), cloud);
    rows[i]["points"] = cloud.size();
    rows[i]["pose"] = std::vector<double>{0, 0, 1.2, 0, 0, 0, 1};
  }
  std::ofstream(root / "scans.yaml") << rows;
  auto c = config();
  auto off = process(c);
  EXPECT_TRUE(tag(read("map_full.pcd"), 909));
  c.dynamic.enabled = true;
  c.dynamic.ray_stride_scans = 1;
  c.dynamic.voxel_m = .08;
  c.dynamic.ray_tolerance_m = .04;
  c.save_cleaned_scans = true;
  auto on = process(c, true);
  EXPECT_GT(on["dynamic_removal"]["removed_points"].as<int>(), 0);
  EXPECT_EQ(on["counts"]["input"].as<int>(), off["counts"]["input"].as<int>());
  EXPECT_EQ(on["counts"]["finite"].as<int>(),
            off["counts"]["finite"].as<int>());
  for (const auto &file :
       {"map_full.pcd", "map_nonground.pcd", "map_obstacles.pcd"})
    EXPECT_FALSE(tag(read(file), 909));
  EXPECT_TRUE(tag(read("map_full.pcd"), 1));
  EXPECT_TRUE(tag(read("map_full.pcd"), 300));
  const auto cleaned_rows = YAML::LoadFile((root / "processed/cleaned_scan_map/scans.yaml").string());
  for (int i=0; i<16; ++i) {
    Cloud cleaned;
    ASSERT_GE(pcl::io::loadPCDFile((root / "processed/cleaned_scan_map/scans" / (std::to_string(i)+".pcd")).string(), cleaned),0);
    EXPECT_FALSE(tag(cleaned,909));
    EXPECT_TRUE(tag(cleaned,1));
    EXPECT_EQ(cleaned_rows[i]["points"].as<std::size_t>(),cleaned.size());
    EXPECT_EQ(YAML::Dump(cleaned_rows[i]["pose"]),YAML::Dump(rows[i]["pose"]));
  }
  std::ofstream(root / "config.yaml") << c.yaml();
  auto loaded = load_config(root / "config.yaml");
  EXPECT_TRUE(loaded.dynamic.enabled);
  EXPECT_TRUE(loaded.dynamic.protect_ground);
  EXPECT_TRUE(loaded.save_cleaned_scans);
  EXPECT_DOUBLE_EQ(loaded.dynamic.voxel_m, .08);
  rows[1]["stamp"] = rows[0]["stamp"].as<double>();
  std::ofstream(root / "scans.yaml") << rows;
  EXPECT_THROW(process(c, true), std::runtime_error);
}
TEST_F(Fixture, ReliableGroundIsRecoveredAfterGrazingFreeRays) {
  map(scene(), 8);
  auto rows = YAML::LoadFile((root / "scans.yaml").string());
  for (int i = 0; i < 8; ++i) {
    Cloud cloud;
    if (i == 0) {
      cloud = scene();
      add(cloud, 2, .06, .09, 929);
    }
    add(cloud, 5, .06, .03, 919);
    for (auto &p : cloud)
      p.z -= 1.2f;
    pcl::io::savePCDFileBinary(
        (root / "scans" / (std::to_string(i) + ".pcd")).string(), cloud);
    rows[i]["points"] = cloud.size();
    rows[i]["pose"] = std::vector<double>{0, 0, 1.2, 0, 0, 0, 1};
  }
  std::ofstream(root / "scans.yaml") << rows;
  auto c = config();
  c.dynamic.enabled = true;
  c.dynamic.ray_stride_scans = 1;
  c.dynamic.sensor_origin_imu = Eigen::Vector3d(0, .06, -1.14);
  c.dynamic.ray_tolerance_m = .08;
  c.dynamic.protect_ground = false;
  auto unprotected = process(c);
  c.dynamic.protect_ground = true;
  auto protected_map = process(c, true);
  EXPECT_GT(
      protected_map["dynamic_removal"]["ground_protected_points"].as<int>(), 0);
  EXPECT_GT(protected_map["output_points"]["full"].as<int>(),
            unprotected["output_points"]["full"].as<int>());
  EXPECT_TRUE(tag(read("map_full.pcd"), 929));
  c.dynamic.ground_protection_height_m = .08;
  const auto narrow = process(c, true);
  EXPECT_FALSE(tag(read("map_full.pcd"), 929));
  EXPECT_LT(narrow["dynamic_removal"]["ground_protected_points"].as<int>(),
            protected_map["dynamic_removal"]["ground_protected_points"].as<int>());
  EXPECT_DOUBLE_EQ(c.free_height, .1);
  std::ofstream(root / "narrow.yaml") << c.yaml();
  const auto loaded = load_config(root / "narrow.yaml");
  ASSERT_TRUE(loaded.dynamic.ground_protection_height_m);
  EXPECT_DOUBLE_EQ(*loaded.dynamic.ground_protection_height_m, .08);
  EXPECT_DOUBLE_EQ(loaded.free_height, .1);
  auto historical = c.yaml();
  historical["dynamic_removal"].remove("ground_protection_height_m");
  std::ofstream(root / "historical.yaml") << historical;
  EXPECT_FALSE(load_config(root / "historical.yaml").dynamic.ground_protection_height_m);
  c.dynamic.ground_protection_height_m = -.01;
  EXPECT_THROW(c.validate(), std::invalid_argument);
}
TEST_F(Fixture,
       LaterTrajectoryConfirmsEarlierIsolatedGroundDespiteDominantCeiling) {
  map(scene(), 3);
  auto rows = YAML::LoadFile((root / "scans.yaml").string());
  for (int i = 0; i < 3; ++i) {
    Cloud world;
    if (i == 0)
      for (int x = 0; x < 16; ++x)
        for (int y = 0; y < 16; ++y)
          add(world, 4.08 + .12 * x, .08 + .12 * y, 0, 1);
    if (i == 1)
      for (int x = 0; x < 32; ++x)
        for (int y = 0; y < 32; ++y)
          add(world, 4.04 + .058 * x, .04 + .058 * y, 3, 300);
    if (i == 2)
      add(world, 5, .5, 0, 1);
    Eigen::Vector3d pose =
        i == 2 ? Eigen::Vector3d(5, .5, 1.2) : Eigen::Vector3d(0, 0, 1.2);
    for (auto &p : world) {
      p.x -= pose.x();
      p.y -= pose.y();
      p.z -= pose.z();
    }
    pcl::io::savePCDFileBinary(
        (root / "scans" / (std::to_string(i) + ".pcd")).string(), world);
    rows[i]["points"] = world.size();
    rows[i]["pose"] =
        std::vector<double>{pose.x(), pose.y(), pose.z(), 0, 0, 0, 1};
  }
  std::ofstream(root / "scans.yaml") << rows;
  auto c = config();
  c.window_scans = c.stride_scans = 1;
  auto result = process(c);
  EXPECT_EQ(result["ground_confirmation"].as<std::string>(),
            "global_after_window_aggregation");
  EXPECT_GT(result["grid"]["free_cells"].as<int>(), 0);
  EXPECT_GT(result["conflicting_model_cells"].as<int>(), 0);
  EXPECT_FALSE(tag(read("map_nonground.pcd"), 1));
  EXPECT_TRUE(tag(read("map_nonground.pcd"), 300));
  EXPECT_EQ(result["output_points"]["obstacles"].as<int>(), 0);
  for (const auto *mode : {"window_single", "window_partitioned"}) {
    c.ground_mode = mode;
    c.output_dir = root / mode;
    auto local = process(c);
    EXPECT_EQ(local["ground_confirmation"].as<std::string>(), "per_window");
    EXPECT_EQ(local["grid"]["free_cells"].as<int>(), 0);
    EXPECT_EQ(local["counts"]["input"].as<int>(), result["counts"]["input"].as<int>());
    EXPECT_EQ(local["scan_count"].as<int>(), 3);
  }
}
TEST_F(Fixture, UnvisitedDisconnectedGroundIsNotFilledByGlobalAggregation) {
  Cloud floor;
  for (int x = 0; x < 16; ++x)
    for (int y = 0; y < 16; ++y)
      add(floor, 10 + .12 * x, 10 + .12 * y, 0, 1);
  map(floor, 2);
  auto c = config();
  c.window_scans = c.stride_scans = 1;
  auto result = process(c);
  EXPECT_EQ(result["counts"]["accepted_planes"].as<int>(), 0);
  EXPECT_EQ(result["grid"]["free_cells"].as<int>(), 0);
  EXPECT_TRUE(tag(read("map_nonground.pcd"), 1));
}
TEST_F(Fixture, ParallelAndReferenceProduceIdenticalMapsAndReportTimings) {
  map(scene(), 12);
  auto c = config();
  c.dynamic.enabled = true;
  c.dynamic.ray_stride_scans = 1;
  c.dynamic.ray_optimization = false;
  c.dynamic.ray_threads = 1;
  c.output_dir = root / "reference";
  const auto reference = process(c);
  c.dynamic.ray_optimization = true;
  c.dynamic.ray_threads = 4;
  c.output_dir = root / "parallel";
  const auto parallel = process(c);
  for (const auto *name : {"map_full.pcd", "map_nonground.pcd",
                           "map_obstacles.pcd", "map.pgm", "map.yaml"}) {
    std::ifstream a(root / "reference" / name, std::ios::binary);
    std::ifstream b(root / "parallel" / name, std::ios::binary);
    EXPECT_EQ(std::string(std::istreambuf_iterator<char>(a), {}),
              std::string(std::istreambuf_iterator<char>(b), {})) << name;
  }
  EXPECT_EQ(reference["counts"]["obstacles"].as<int>(),
            parallel["counts"]["obstacles"].as<int>());
  EXPECT_EQ(parallel["io"]["scan_reads"].as<int>(),
            reference["io"]["scan_reads"].as<int>());
  EXPECT_GT(parallel["timings_sec"]["dynamic_rays"].as<double>(), 0);
  EXPECT_GT(parallel["resources"]["peak_rss_mib"].as<double>(), 0);
  EXPECT_GT(parallel["dynamic_removal"]["ray_threads_used"].as<int>(), 1);
  std::ofstream(root / "config.yaml") << c.yaml();
  const auto loaded = load_config(root / "config.yaml");
  EXPECT_TRUE(loaded.dynamic.ray_optimization);
  EXPECT_EQ(loaded.dynamic.ray_threads, 4);
}
TEST_F(Fixture, ObstacleMinimumMayEqualGroundBandWithOccupiedBoundary) {
  auto cloud = scene();
  add(cloud, .84, .84, .10, 910);
  add(cloud, 1.32, .84, .098, 909);
  map(cloud);
  auto c = config();
  c.obstacle_min = .10;
  ASSERT_NO_THROW(c.validate());
  process(c);
  auto obstacles = read("map_obstacles.pcd");
  EXPECT_TRUE(tag(obstacles, 910));
  EXPECT_FALSE(tag(obstacles, 909));
  auto meta = YAML::LoadFile((root / "processed/map.yaml").string());
  std::ifstream f(root / "processed/map.pgm", std::ios::binary);
  std::string magic;
  std::size_t w, h;
  int max;
  f >> magic >> w >> h >> max;
  f.get();
  std::vector<unsigned char> image(w * h);
  f.read(reinterpret_cast<char *>(image.data()), image.size());
  ASSERT_TRUE(f.good());
  auto origin = meta["origin"].as<std::vector<double>>();
  auto pixel = [&](double x, double y) {
    auto ix = std::int64_t(std::floor((x - origin[0]) / .1 + 1e-7));
    auto iy = std::int64_t(std::floor((y - origin[1]) / .1 + 1e-7));
    return image.at((h - 1 - iy) * w + ix);
  };
  EXPECT_EQ(pixel(.84, .84), 0);
  EXPECT_EQ(pixel(1.32, .84), 254);
  c.obstacle_min = .099;
  EXPECT_THROW(c.validate(), std::invalid_argument);
}
} // namespace

TEST_F(Fixture, CleanedScanOnlyExportPreservesLocalCoordinatesPosesAndMetadata) {
  map(scene(),3);
  auto c=config();
  c.save_full=c.save_nonground=c.save_obstacles=c.save_grid=false;
  c.save_cleaned_scans=true;
  const auto source=YAML::LoadFile((root/"scans.yaml").string());
  auto stats=process(c);
  EXPECT_EQ(stats["cleaned_scans"]["scan_count"].as<int>(),3);
  const auto dir=root/"processed/cleaned_scan_map";
  const auto manifest=YAML::LoadFile((dir/"manifest.yaml").string());
  EXPECT_EQ(manifest["version"].as<int>(),4);
  EXPECT_EQ(manifest["frame"].as<std::string>(),"imu");
  EXPECT_DOUBLE_EQ(manifest["leaf_size_m"].as<double>(),.04);
  const auto rows=YAML::LoadFile((dir/"scans.yaml").string());
  for(int i=0;i<3;++i) {
    Cloud input,output;
    ASSERT_GE(pcl::io::loadPCDFile((root/"scans"/(std::to_string(i)+".pcd")).string(),input),0);
    ASSERT_GE(pcl::io::loadPCDFile((dir/"scans"/(std::to_string(i)+".pcd")).string(),output),0);
    ASSERT_EQ(input.size(),output.size());
    Eigen::Vector3d lo=Eigen::Vector3d::Constant(std::numeric_limits<double>::infinity()),hi=-lo;
    for(std::size_t j=0;j<input.size();++j) {
      EXPECT_FLOAT_EQ(input[j].x,output[j].x); EXPECT_FLOAT_EQ(input[j].y,output[j].y);
      EXPECT_FLOAT_EQ(input[j].z,output[j].z); EXPECT_FLOAT_EQ(input[j].intensity,output[j].intensity);
      lo=lo.cwiseMin(output[j].getVector3fMap().cast<double>());
      hi=hi.cwiseMax(output[j].getVector3fMap().cast<double>());
    }
    EXPECT_EQ(YAML::Dump(rows[i]["pose"]),YAML::Dump(source[i]["pose"]));
    EXPECT_EQ(rows[i]["stamp"].as<double>(),source[i]["stamp"].as<double>());
    EXPECT_EQ(rows[i]["session"].as<int>(),source[i]["session"].as<int>());
    for(int a=0;a<3;++a) {
      EXPECT_DOUBLE_EQ(rows[i]["lower"][a].as<double>(),lo[a]);
      EXPECT_DOUBLE_EQ(rows[i]["upper"][a].as<double>(),hi[a]);
    }
  }
  EXPECT_FALSE(fs::exists(root/"processed/map_full.pcd"));
  EXPECT_THROW(process(c),std::runtime_error);
  EXPECT_NO_THROW(process(c,true));
  // A produced map remains independently readable without source scans.
  Config reread=c; reread.input_map=dir; reread.output_dir=root/"reprocessed";
  reread.save_cleaned_scans=false; reread.save_full=true;
  EXPECT_NO_THROW(process(reread));
  std::ofstream(dir/"user_file.txt")<<"preserve me";
  EXPECT_THROW(process(c,true),std::runtime_error);
  EXPECT_TRUE(fs::exists(dir/"user_file.txt"));
}

TEST_F(Fixture, CleanedExportRejectsUnownedDirectoriesSymlinksAndEmptyScans) {
  map(scene(),1);
  auto c=config(); c.save_cleaned_scans=true;
  const auto dir=root/"processed/cleaned_scan_map";
  fs::create_directories(dir);
  std::ofstream(dir/"user.txt")<<"not tool output";
  EXPECT_THROW(process(c,true),std::runtime_error);
  EXPECT_TRUE(fs::exists(dir/"user.txt"));
  fs::remove_all(dir);
  fs::create_directory_symlink(root/"scans",dir);
  EXPECT_THROW(process(c,true),std::runtime_error);
  fs::remove(dir);
  Cloud cloud; add(cloud,0,0,std::numeric_limits<float>::quiet_NaN(),1);
  pcl::io::savePCDFileBinary((root/"scans/0.pcd").string(),cloud);
  auto rows=YAML::LoadFile((root/"scans.yaml").string()); rows[0]["points"]=1;
  std::ofstream(root/"scans.yaml")<<rows;
  EXPECT_THROW(process(c),std::runtime_error);
  EXPECT_FALSE(fs::exists(dir));
  EXPECT_FALSE(fs::exists(root/"processed/statistics.yaml"));
}

TEST_F(Fixture, FreedomConfigAndCleanedScanBundlePreserveSourcePointIdentity) {
  map(scene(),3);auto c=config();c.dynamic.backend="freedom";c.dynamic.enabled=true;
  c.dynamic.protect_ground=false;c.dynamic.freedom.raycast_enhancement=false;
  c.dynamic.freedom.threads=1;c.save_cleaned_scans=true;
  std::ofstream(root/"config.yaml")<<c.yaml();
  auto loaded=load_config(root/"config.yaml");
  EXPECT_EQ(loaded.dynamic.backend,"freedom");EXPECT_FALSE(loaded.dynamic.freedom.raycast_enhancement);
  auto stats=process(loaded);EXPECT_EQ(stats["dynamic_removal"]["backend"].as<std::string>(),"freedom");
  EXPECT_FALSE(stats["dynamic_removal"]["temporal_refinement"]);
  EXPECT_FALSE(stats["timings_sec"]["temporal_refinement_decision"]);
  EXPECT_DOUBLE_EQ(stats["timings_sec"]["dynamic_rays"].as<double>(),0.);
  auto original=YAML::LoadFile((root/"scans.yaml").string());
  auto result=YAML::LoadFile((root/"processed/cleaned_scan_map/scans.yaml").string());
  ASSERT_EQ(result.size(),original.size());std::uint64_t total=0;
  for(std::size_t i=0;i<result.size();++i) {
    EXPECT_EQ(YAML::Dump(result[i]["pose"]),YAML::Dump(original[i]["pose"]));
    Cloud raw,clean;pcl::io::loadPCDFile((root/original[i]["file"].as<std::string>()).string(),raw);
    pcl::io::loadPCDFile((root/"processed/cleaned_scan_map"/result[i]["file"].as<std::string>()).string(),clean);
    std::size_t j=0;for(const auto& p:clean){while(j<raw.size() && !(p.getVector4fMap()==raw[j].getVector4fMap() && p.intensity==raw[j].intensity))++j;ASSERT_LT(j,raw.size());++j;}
    total+=clean.size();
  }
  EXPECT_EQ(total+stats["dynamic_removal"]["removed_points"].as<std::uint64_t>(),stats["counts"]["finite"].as<std::uint64_t>());
  auto old=c.yaml();old["dynamic_removal"].remove("backend");old["dynamic_removal"].remove("freedom");
  std::ofstream(root/"old.yaml")<<old;EXPECT_EQ(load_config(root/"old.yaml").dynamic.backend,"raycast");
}


TEST_F(Fixture, RemovedRefinementOptionsAreRejectedInsteadOfSilentlyIgnored) {
  map(scene(),3);auto c=config();c.dynamic.backend="freedom";
  for (const auto *key : {"freedom_temporal_refinement", "temporal_static_min_bins",
                          "temporal_static_min_span_sec"}) {
    auto n=c.yaml();n["dynamic_removal"][key]=1;
    std::ofstream(root/"removed.yaml")<<n;
    EXPECT_THROW(load_config(root/"removed.yaml"),std::invalid_argument);
  }
}

TEST_F(Fixture, GroundModesRoundTripCountCoresAndPreserveFullMapWithoutDynamicRemoval) {
  map(scene(), 7);
  auto c = config();
  c.dynamic.enabled = false;
  std::string reference;
  for (const auto *mode : {"global_partitioned", "window_partitioned", "window_single"}) {
    c.ground_mode = mode;
    c.output_dir = root / mode;
    std::ofstream(root / "mode.yaml") << c.yaml();
    const auto loaded = load_config(root / "mode.yaml");
    EXPECT_EQ(loaded.ground_mode, mode);
    const auto stats = process(loaded);
    EXPECT_EQ(stats["scan_count"].as<int>(), 7);
    EXPECT_EQ(stats["counts"]["windows"].as<int>(), 4);
    EXPECT_GT(stats["grid"]["free_cells"].as<int>(), 0);
    EXPECT_GT(stats["counts"]["unknown"].as<int>(), 0);
    EXPECT_EQ(stats["ground_mode"].as<std::string>(), mode);
    std::ifstream file(c.output_dir / "map_full.pcd", std::ios::binary);
    const std::string bytes((std::istreambuf_iterator<char>(file)), {});
    if (reference.empty()) reference = bytes;
    else EXPECT_EQ(bytes, reference);
  }
  c.ground_mode = "invalid";
  EXPECT_THROW(c.validate(), std::invalid_argument);
}
