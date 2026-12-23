#include "map_library.hpp"

#include <minizip/zip.h>
#include <sys/stat.h>
#include <unistd.h>
#include <yaml-cpp/yaml.h>

#include <ament_index_cpp/get_package_prefix.hpp>
#include <ament_index_cpp/get_package_share_directory.hpp>
#include <cmath>
#include <ctime>
#include <fstream>
#include <map>
#include <nlohmann/json.hpp>

namespace fs = std::filesystem;
using json = nlohmann::json;

namespace library {
namespace {
constexpr auto allowed =
    "abcdefghijklmnopqrstuvwxyzABCDEFGHIJKLMNOPQRSTUVWXYZ0123456789_-";
struct Entry {
  fs::path file, image;
  YAML::Node info;
  bool editable;
};
using Catalog = std::map<std::string, Entry>;

Reply error(const std::string& text) {
  return {409, json{{"error", text}}.dump()};
}

// All endpoints, including navigation, resolve opaque keys against this same
// catalog.
Catalog catalog(const fs::path& dir, bool trash) {
  Catalog entries;
  auto add = [&](const fs::path& root, const std::string& prefix) {
    std::error_code ec;
    if (!fs::is_directory(root, ec) || (trash && fs::is_symlink(root))) return;
    const auto base = fs::canonical(root);
    std::map<fs::path, int> references;
    for (const auto& item : fs::directory_iterator(base)) {
      const auto& file = item.path();
      if (file.extension() != ".yaml" || item.is_symlink(ec) ||
          !item.is_regular_file(ec) || item.file_size(ec) > 65536)
        continue;
      auto name = file.stem().string();
      try {
        const auto info = YAML::LoadFile(file.string());
        auto ref = info["image"].as<std::string>();
        auto image = fs::canonical(base / ref);
        if (image.parent_path() != base || !fs::is_regular_file(image))
          continue;
        ++references[image];
        if (name.empty() ||
            name.find_first_not_of(allowed) != std::string::npos ||
            !std::isfinite(info["resolution"].as<double>()) ||
            info["resolution"].as<double>() <= 0 || info["origin"].size() != 3)
          continue;
        for (int i = 0; i < 3; ++i) info["origin"][i].as<double>();
        const bool editable = prefix != "package/" && ref == name + ".pgm" &&
                              image == base / ref &&
                              !fs::is_symlink(base / ref);
        entries.emplace(prefix + name, Entry{file, image, info, editable});
      } catch (const std::exception&) {
        continue;
      }
    }
    for (auto& [key, entry] : entries)
      if (references[entry.image] > 1) entry.editable = false;
  };
  if (trash) {
    add(dir / ".trash", "trash/");
  } else {
    add(dir, "saved/");
    try {
      add(fs::path(ament_index_cpp::get_package_share_directory(
              "jdbot_navigation")) /
              "map",
          "package/");
    } catch (const ament_index_cpp::PackageNotFoundError&) {
    }
  }
  return entries;
}

std::string readBinary(const fs::path& file) {
  std::ifstream in(file, std::ios::binary);
  std::string bytes(fs::file_size(file), '\0');
  if (!in.read(bytes.data(), bytes.size()))
    throw std::runtime_error("Cannot read map");
  return bytes;
}

// Export a portable pair with a relative image reference, even for an installed
// map.
Reply archive(const Entry& entry, const std::string& image) {
  char temp[] = "/tmp/jdbot-map-XXXXXX";
  int fd = mkstemp(temp);
  if (fd < 0) return error("无法创建地图压缩包");
  close(fd);
  struct Cleanup {
    char* path;
    ~Cleanup() { unlink(path); }
  } cleanup{temp};
  auto info = YAML::Clone(entry.info);
  info["image"] = entry.image.filename().string();
  const auto yaml = YAML::Dump(info) + "\n";
  auto zip = zipOpen(temp, APPEND_STATUS_CREATE);
  if (!zip) return error("无法创建地图压缩包");
  auto append = [zip](const fs::path& path, const std::string& data) {
    zip_fileinfo meta{};
    struct stat st{};
    std::tm stamp{};
    if (stat(path.c_str(), &st) == 0 && localtime_r(&st.st_mtime, &stamp)) {
      meta.tmz_date.tm_year = stamp.tm_year + 1900;
      meta.tmz_date.tm_mon = stamp.tm_mon;
      meta.tmz_date.tm_mday = stamp.tm_mday;
      meta.tmz_date.tm_hour = stamp.tm_hour;
      meta.tmz_date.tm_min = stamp.tm_min;
      meta.tmz_date.tm_sec = stamp.tm_sec;
    }
    if (zipOpenNewFileInZip(zip, path.filename().c_str(), &meta, nullptr, 0,
                            nullptr, 0, nullptr, Z_DEFLATED,
                            Z_BEST_SPEED) != ZIP_OK)
      return false;
    int status = zipWriteInFileInZip(zip, data.data(), data.size());
    return zipCloseFileInZip(zip) == ZIP_OK && status == ZIP_OK;
  };
  bool ok = append(entry.file, yaml) && append(entry.image, image);
  if (zipClose(zip, nullptr) != ZIP_OK || !ok) return error("地图打包失败");
  return {200, readBinary(temp), "application/zip"};
}
}  // namespace

std::string checkName(const std::string& name) {
  if (name.empty() || name.size() > 48 || name.front() == '-' ||
      name.find_first_not_of(allowed) != std::string::npos)
    return "地图名限 1–48 个英文字母、数字、下划线或短横线，不能以短横线开头";
  return "";
}

fs::path lookup(const fs::path& dir, const std::string& key) {
  auto entries = catalog(dir, false);
  auto it = entries.find(key);
  return it == entries.end() ? fs::path{} : it->second.file;
}

Reply get(const fs::path& dir, std::string_view path) {
  if (path == "/maps" || path == "/maps/trash") {
    json list = json::array();
    const auto entries = catalog(dir, path == "/maps/trash");
    for (auto it = entries.rbegin(); it != entries.rend(); ++it) {
      const auto& e = it->second;
      struct stat st {};
      if (stat(e.file.c_str(), &st)) continue;
      list.push_back({{"key", it->first},
                      {"name", e.file.filename().string()},
                      {"editable", e.editable},
                      {"resolution", e.info["resolution"].as<double>()},
                      {"origin", e.info["origin"].as<std::vector<double>>()},
                      {"bytes", st.st_size + fs::file_size(e.image)},
                      {"modified", st.st_mtime}});
    }
    return {200, list.dump()};
  }
  bool download = path.substr(0, 10) == "/maps/zip/";
  if (!download && path.substr(0, 12) != "/maps/image/") return {404, "{}"};
  std::string key(path.substr(download ? 10 : 12));
  auto entries = catalog(dir, key.rfind("trash/", 0) == 0);
  if (!entries.count(key)) return error("地图不存在或已更名，请刷新");
  const auto& e = entries.at(key);
  if (e.image.extension() != ".pgm" && e.image.extension() != ".png" &&
      e.image.extension() != ".bmp")
    return error("不支持该地图图像格式");
  if (fs::file_size(e.image) > 16 * 1024 * 1024)
    return error("地图图像超过 16 MB");
  auto image = readBinary(e.image);
  if (download) return archive(e, image);
  return {200, std::move(image), "application/octet-stream"};
}

Reply change(const fs::path& dir, std::string_view action,
             const std::string& key, const std::string& name,
             std::string& lastSaved) {
  const bool restore = action == "/maps/restore",
             trash = action == "/maps/trash";
  auto entries = catalog(dir, restore);
  auto it = entries.find(key);
  if (it == entries.end() || !it->second.editable)
    return error("地图不存在或为只读");
  const auto& e = it->second;
  const auto oldName = e.file.stem().string();
  const auto target = trash || (restore && name.empty()) ? oldName : name;
  if (auto reason = checkName(target); !reason.empty()) return error(reason);
  const auto root = trash ? dir / ".trash" : dir;
  if (trash) {
    fs::create_directory(root);
    if (fs::is_symlink(root)) return error("回收站路径无效");
  }
  const auto file = root / (target + ".yaml"), image = root / (target + ".pgm");
  for (auto& path : {file, image})
    if (fs::symlink_status(path).type() != fs::file_type::not_found)
      return error(trash ? "回收站已有同名地图，请先重命名"
                         : "同名地图已存在，请换一个名字");

  // Publish the new pair without overwriting either destination. Keep the
  // original intact until both links have been made, including the updated YAML
  // on rename.
  std::string yaml;
  if (target != oldName) {
    auto info = YAML::Clone(e.info);
    info["image"] = image.filename().string();
    yaml = YAML::Dump(info) + "\n";
  }
  std::error_code ec;
  fs::create_hard_link(e.image, image, ec);
  if (ec) return error("无法移动地图图像");
  if (target == oldName) {
    fs::create_hard_link(e.file, file, ec);
  } else {
    FILE* out = fopen(file.c_str(), "wx");
    bool ok = false;
    if (out) {
      auto written = fwrite(yaml.data(), 1, yaml.size(), out);
      ok = fclose(out) == 0 && written == yaml.size();
      if (!ok) unlink(file.c_str());
    }
    if (!ok) ec = std::make_error_code(std::errc::io_error);
  }
  if (ec || unlink(e.file.c_str())) {
    if (!ec) unlink(file.c_str());
    unlink(image.c_str());
    return error("地图操作失败，请检查磁盘和文件权限");
  }
  if (unlink(e.image.c_str()))
    return error("地图已移动，原图像未能清理，请检查文件权限");
  if (!restore && fs::path(lastSaved).filename() == e.file.filename())
    lastSaved = trash ? "" : file.string();
  return {200, json{{"key", (trash ? "trash/" : "saved/") + target}}.dump()};
}
}  // namespace library
