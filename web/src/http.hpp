#pragma once
#include <functional>
#include <string>
#include <string_view>

struct Reply {
  int status;
  std::string data;
  std::string type = "application/json";
};

using Handler = std::function<Reply(std::string_view, std::string_view, bool)>;
std::string setting(const char* name, const std::string& fallback);
void serve(Handler handler, std::function<void()> start, std::function<bool()> tick);
