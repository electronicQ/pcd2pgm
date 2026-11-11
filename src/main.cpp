#include "voxel_map_tools/processor.hpp"
#include <iostream>
int main(int argc, char **argv) {
  try {
    std::filesystem::path config;
    bool overwrite = false;
    for (int i = 1; i < argc; ++i) {
      const std::string arg = argv[i];
      if (arg == "--help" || arg == "-h") {
        std::cout << "process_map --config FILE [--overwrite]\nOffline v4 map "
                     "processing; parameters are documented in "
                     "config/default.yaml.\n";
        return 0;
      }
      if (arg == "--config" && i + 1 < argc)
        config = argv[++i];
      else if (arg == "--overwrite")
        overwrite = true;
      else
        throw std::invalid_argument("unknown or incomplete argument: " + arg);
    }
    if (config.empty())
      throw std::invalid_argument("--config FILE is required");
    const auto result = voxel_map_tools::process(
        voxel_map_tools::load_config(config), overwrite);
    std::cout << "Completed: " << result["output_dir"].as<std::string>()
              << "\n";
    return 0;
  } catch (const std::exception &e) {
    std::cerr << "map processing failed: " << e.what() << "\n";
    return 1;
  }
}
