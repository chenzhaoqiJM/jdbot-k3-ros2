#pragma once
#include <filesystem>
#include <string>
#include <string_view>

#include "http.hpp"

namespace library {
std::string checkName(const std::string& name);
std::filesystem::path lookup(const std::filesystem::path& dir, const std::string& key);
Reply get(const std::filesystem::path& dir, std::string_view path);
Reply change(const std::filesystem::path& dir, std::string_view action, const std::string& key,
             const std::string& name, std::string& lastSaved);
}  // namespace library
