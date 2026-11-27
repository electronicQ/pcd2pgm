#pragma once
#include "voxel_map_tools/dynamic_filter.hpp"
#include <filesystem>
#include <yaml-cpp/yaml.h>
namespace voxel_map_tools {
struct Config {
  DynamicOptions dynamic;
  std::filesystem::path input_map, output_dir;
  bool save_full = true, save_nonground = true, save_obstacles = true,
       save_grid = true, save_cleaned_scans = false;
  double full_leaf = .2, nonground_leaf = .2, obstacles_leaf = .1,
         processing_leaf = .1;
  int window_scans = 20, stride_scans = 10;
  bool radius_filter = false;
  double radius = .3;
  int min_neighbors = 3;
  // window_single / window_partitioned / global_partitioned (default).
  std::string ground_mode = "global_partitioned";
  double tile_size = 2, halo = .5, max_slope_deg = 25, fit_distance = .08;
  int min_support = 30, ransac_iterations = 300;
  double min_ratio = .3, seed_radius = 2, sensor_height_min = .2,
         sensor_height_max = 2.5;
  double continuity_height = .15, continuity_angle_deg = 10;
  double remove_height = .1, free_height = .1, obstacle_min = .3,
         obstacle_max = 1.5;
  double grid_resolution = .1, grid_margin = 1;
  std::size_t max_grid_cells = 100000000;
  void validate() const;
  YAML::Node yaml() const;
};
Config load_config(const std::filesystem::path &path);
YAML::Node process(const Config &config, bool overwrite = false);
} // namespace voxel_map_tools
