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
    std::ofstream(root / "manifest.yaml") << m;
  }
  Config config() {
    Config c;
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
} // namespace
