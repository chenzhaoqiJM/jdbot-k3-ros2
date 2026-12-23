#include "launch_args.hpp"

#include <unistd.h>
#include <yaml-cpp/yaml.h>

#include <cstdlib>
#include <filesystem>
#include <fstream>
#include <stdexcept>

namespace fs = std::filesystem;

namespace {
// Only adjust the exact three-level P5 format used by Nav2 map_saver_cli.
// Leave continuous grayscale and custom occupancy encodings alone.
bool hasUnknownPixels(const fs::path& path) {
  std::ifstream in(path, std::ios::binary);
  std::string magic;
  int width = 0, height = 0, maxPixel = 0;
  if (!(in >> magic >> width >> height >> maxPixel) || magic != "P5" || maxPixel != 255 ||
      width <= 0 || height <= 0 || in.get() != '\n')
    return false;
  const auto pixels = static_cast<int64_t>(width) * height;
  if (pixels > 16000000) return false;
  bool unknown = false;
  for (int64_t i = 0; i < pixels; i++) {
    int pixel = in.get();
    if (pixel == 205)
      unknown = true;
    else if (pixel != 0 && pixel != 254)
      return false;
  }
  return unknown;
}

fs::path mapForNav2(const fs::path& file) {
  auto params = YAML::LoadFile(file.string());
  auto image = file.parent_path() / params["image"].as<std::string>();
  // 205 maps to occupancy 1-205/255 = 0.196. With the saver default
  // free_thresh of 0.25, the loader would classify all unknown cells as free.
  if (image.extension() != ".pgm" || params["mode"].as<std::string>("trinary") != "trinary" ||
      params["negate"].as<int>(0) != 0 || params["free_thresh"].as<double>(0) < 50.0 / 255 ||
      !hasUnknownPixels(image))
    return file;
  params["free_thresh"] = 0.19;
  params["image"] = fs::absolute(image).string();
  const char* home = std::getenv("HOME");
  if (!home) throw std::runtime_error("HOME unset");
  fs::path cache = fs::path(home) / ".cache" / "jdbot_web";
  fs::create_directories(cache);
  auto path = cache / ("nav-" + std::to_string(getpid()) + ".tmp");
  auto target = cache / "navigation.yaml";
  std::ofstream out(path);
  out.exceptions(std::ios::badbit | std::ios::failbit);
  out << params << '\n';
  out.close();
  fs::rename(path, target);
  return target;
}
}  // namespace

void prepareLaunch(std::vector<std::string>& args) {
  if (args.size() < 4 || args[1] != "launch") return;
  if (args[2] == "jdbot_base_bringup" && args[3] == "start_ydlidar.launch.py") {
    const char* params = std::getenv("JDBOT_LIDAR_PARAMS");
    if (params && *params) args.emplace_back(std::string("params_file:=") + params);
  } else if (args[2] == "jdbot_web" && args[3] == "web_nav.launch.xml" && args.size() >= 5 &&
             args[4].rfind("map:=", 0) == 0) {
    args[4] = "map:=" + mapForNav2(args[4].substr(5)).string();
  }
}
